//! Runs on kio's simulated clock, which also panics when a loop spins without waiting.

use super::*;
use kio::clock::sim;
use moq_net::frame::Frame;
use moq_net::{Timescale, Timestamp, broadcast, group, track};
use std::cell::{Cell, RefCell};
use std::rc::Rc;

const MS: Duration = Duration::from_millis(1);

fn at(ms: u64) -> Timestamp {
    Timestamp::from_millis(ms).unwrap()
}

fn frame(ms: u64, payload: &'static str) -> Frame {
    Frame::new(at(ms), Bytes::from_static(payload.as_bytes()))
}

fn info() -> track::Info {
    track::Info::default()
        .with_timescale(Timescale::MICRO)
        .with_max_age(None)
}

/// One forwarded topic, with each sample's arrival on the simulated clock.
struct Rig {
    broadcast: broadcast::Producer,
    task: sim::JoinHandle<Result<Stopped, Error>>,
    samples: Rc<RefCell<Vec<(Duration, String)>>>,
    reader: Rc<Cell<bool>>,
}

impl Rig {
    fn new(delivery: Delivery, broadcast: broadcast::Producer) -> Self {
        let consumer = broadcast.consume().track("t").unwrap();
        let samples = Rc::new(RefCell::new(Vec::new()));
        let reader = Rc::new(Cell::new(true));
        let start = kio::clock::now();
        let (sink, present) = (samples.clone(), reader.clone());
        let task = sim::spawn(async move {
            forward(
                "/t",
                &consumer,
                delivery,
                || present.get(),
                |sample| {
                    let text = String::from_utf8(sample.to_vec()).unwrap();
                    sink.borrow_mut().push((start.elapsed(), text));
                },
            )
            .await
        });
        Self {
            broadcast,
            task,
            samples,
            reader,
        }
    }

    /// A rig on a track that exists from the start.
    async fn publishing(delivery: Delivery, info: track::Info) -> (Self, track::Producer) {
        let broadcast = broadcast::Info::new().produce();
        let track = broadcast.create_track("t", info).unwrap();
        let rig = Self::new(delivery, broadcast);
        settle().await;
        (rig, track)
    }

    fn payloads(&self) -> Vec<String> {
        self.samples
            .borrow()
            .iter()
            .map(|(_, payload)| payload.clone())
            .collect()
    }
}

/// Let every task run as far as it can without time passing.
async fn settle() {
    for _ in 0..32 {
        sim::yield_now().await;
    }
}

/// Open a group that stalls after `payload`.
fn open(track: &track::Producer, ms: u64, payload: &'static str) -> group::Producer {
    track.append_group(frame(ms, payload)).unwrap()
}

#[kio::test]
async fn an_expired_first_group_costs_only_itself() {
    let (rig, mut track) = Rig::publishing(Delivery::Fresh, info()).await;
    let _stalled = open(&track, 0, "first");
    settle().await;
    track.write_frame(frame(1_000, "a")).unwrap();
    track.write_frame(frame(3_000, "b")).unwrap();
    settle().await;
    assert_eq!(rig.payloads(), ["first", "a", "b"]);
    // No time passed, so nothing backed off or subscribed again.
    assert!(rig.samples.borrow().iter().all(|(at, _)| at.is_zero()));
}

#[kio::test]
async fn expired_middle_and_consecutive_groups_keep_order_without_duplicates() {
    let (rig, mut track) = Rig::publishing(Delivery::Fresh, info()).await;
    track.write_frame(frame(0, "0")).unwrap();
    settle().await;
    let _one = open(&track, 1_000, "1");
    settle().await;
    // A group ends where its successor starts, and expires one budget past that.
    let _two = open(&track, 3_000, "2");
    let _three = open(&track, 5_000, "3");
    settle().await;
    let _four = open(&track, 7_000, "4");
    settle().await;
    track.write_frame(frame(9_000, "5")).unwrap();
    settle().await;
    track.write_frame(frame(9_010, "6")).unwrap();
    track.write_frame(frame(10_005, "7")).unwrap();
    settle().await;
    assert_eq!(rig.payloads(), ["0", "1", "2", "3", "4", "5", "6", "7"]);
    assert!(rig.samples.borrow().iter().all(|(at, _)| at.is_zero()));
    assert!(!rig.task.is_finished());
}

#[kio::test]
async fn a_declared_skip_does_not_end_a_joined_topic() {
    for delivery in [Delivery::Complete, Delivery::Fresh] {
        let (rig, mut track) = Rig::publishing(delivery, info()).await;
        let group = open(&track, 0, "before");
        settle().await;
        group.skip();
        track.write_frame(frame(1, "after")).unwrap();
        settle().await;
        assert_eq!(rig.payloads(), ["before", "after"], "{delivery:?}");
    }
}

#[kio::test]
async fn evicted_groups_cost_only_themselves() {
    for delivery in [Delivery::Complete, Delivery::Fresh] {
        let (rig, mut track) = Rig::publishing(delivery, info()).await;
        let _first = open(&track, 0, "0");
        settle().await;
        track.evict(0);
        let _second = open(&track, 10, "1");
        settle().await;
        track.evict(10_000);
        track.write_frame(frame(20, "2")).unwrap();
        settle().await;
        assert_eq!(rig.payloads(), ["0", "1", "2"], "{delivery:?}");
        assert!(rig.samples.borrow().iter().all(|(at, _)| at.is_zero()));
    }
}

/// Publish a group each 50 ms whose only frame takes 80 ms to arrive.
async fn publish_overlapping(track: track::Producer, count: u64) -> track::Producer {
    let mut transfers = Vec::new();
    for index in 0..count {
        let mut transfer = track
            .append_frame(moq_net::frame::Info {
                size: 1,
                timestamp: at(index * 50),
            })
            .unwrap();
        transfers.push(sim::spawn(async move {
            kio::clock::sleep(80 * MS).await;
            transfer.write(Bytes::from_static(b"x")).unwrap();
            transfer.finish().unwrap().finish().unwrap();
        }));
        kio::clock::sleep(50 * MS).await;
    }
    for transfer in transfers {
        transfer.await.unwrap();
    }
    settle().await;
    track
}

#[kio::test]
async fn best_effort_transfers_longer_than_the_interval_all_arrive() {
    // A zero budget abandons every group its successor overlaps: the livelock.
    let (_, track) = Rig::publishing(Delivery::Fresh, info()).await;
    let mut latest = track.subscribe(None).ordered();
    let starved = sim::spawn(async move {
        let mut read = 0;
        while let Ok(Some(mut group)) = latest.next_group().await {
            read += usize::from(matches!(group.read_frame().await, Ok(Some(_))));
        }
        read
    });
    let _finished = publish_overlapping(track, 20).await.finish().unwrap();
    assert!(starved.await.unwrap() <= 1);

    for max_age in [None, Some(1_000 * MS), Some(5_000 * MS)] {
        let (rig, track) = Rig::publishing(Delivery::Fresh, info().with_max_age(max_age)).await;
        let _track = publish_overlapping(track, 20).await;
        assert_eq!(rig.payloads().len(), 20, "{max_age:?}");
    }
}

#[kio::test]
async fn the_subscription_follows_qos_and_the_publisher_max_age() {
    let range = |max, order| {
        Subscription::default().with_ranges([Range::from(Start::Live {
            min: Some(Duration::ZERO),
            max,
        })
        .with_order(order)])
    };
    for (delivery, max_age, expected) in [
        (Delivery::Complete, None, range(None, Order::Ascending)),
        (
            Delivery::Fresh,
            None,
            range(Some(STALENESS), Order::Descending),
        ),
        (
            Delivery::Fresh,
            Some(5_000 * MS),
            range(Some(5_000 * MS), Order::Descending),
        ),
    ] {
        let (_rig, track) = Rig::publishing(delivery, info().with_max_age(max_age)).await;
        assert_eq!(track.subscription().unwrap().ranges, expected.ranges);
    }

    let qos = |reliability, durability| {
        Delivery::from_qos(&crate::remote_topic_qos(
            Some(durability),
            Some(reliability),
            None,
        ))
    };
    assert_eq!(qos("best_effort", "volatile"), Delivery::Fresh);
    assert_eq!(qos("reliable", "volatile"), Delivery::Complete);
    assert_eq!(qos("best_effort", "transient_local"), Delivery::Complete);
}

#[kio::test]
async fn a_cancelled_group_subscribes_again_after_the_minimum_backoff() {
    let (rig, mut track) = Rig::publishing(Delivery::Complete, info()).await;
    for round in 0..3u64 {
        let group = open(&track, round * 1_000, "open");
        settle().await;
        // Reads end with `StreamError::Cancel`, which is not a per-group loss.
        group.abort();
        settle().await;
        assert!(!track.demand().wanted(), "backing off");
        // Delivering a frame reset the backoff each round.
        sim::advance(MIN_BACKOFF).await;
        settle().await;
        assert!(track.demand().wanted(), "round {round}");
    }
    track.write_frame(frame(9_000, "after")).unwrap();
    settle().await;
    assert_eq!(rig.payloads(), ["open", "open", "open", "after"]);
}

#[kio::test]
async fn a_restarted_publisher_resumes_with_lower_keys() {
    let (rig, mut track) = Rig::publishing(Delivery::Complete, info()).await;
    track.write_frame(frame(60_000, "old")).unwrap();
    settle().await;
    // Unfinished, so `next_group` ends with `Error::Dropped`.
    drop(track);
    settle().await;
    assert!(!rig.task.is_finished());
    let mut track = rig.broadcast.create_track("t", info()).unwrap();
    track.write_frame(frame(5, "new")).unwrap();
    sim::advance(MIN_BACKOFF).await;
    settle().await;
    track.write_frame(frame(6, "newer")).unwrap();
    settle().await;
    assert_eq!(rig.payloads(), ["old", "new", "newer"]);
}

#[kio::test]
async fn refused_subscriptions_back_off_exponentially_to_the_cap() {
    let errors = [
        Error::Stream(StreamError::NotFound),
        Error::Timeout,
        Error::Stream(StreamError::Unroutable),
        Error::Stream(StreamError::Cancel),
        Error::Dropped,
        // A whole track ended with a group code must wait too, not spin.
        Error::Stream(StreamError::TooFarBehind),
        Error::Stream(StreamError::Old),
        Error::Lagged,
    ];
    let broadcast = broadcast::Info::new().produce();
    let mut requests = broadcast.requests();
    let rig = Rig::new(Delivery::Complete, broadcast);
    let start = kio::clock::now();
    let mut attempts = Vec::new();
    for error in errors {
        let request = requests.requested_track().await.unwrap();
        attempts.push(start.elapsed().as_millis());
        request.reject(error);
    }
    let gaps: Vec<_> = attempts.windows(2).map(|pair| pair[1] - pair[0]).collect();
    assert_eq!(gaps, [100, 200, 400, 800, 1_600, 3_200, 5_000]);

    let mut track = requests.requested_track().await.unwrap().accept(info());
    track.write_frame(frame(0, "up")).unwrap();
    settle().await;
    assert_eq!(rig.payloads(), ["up"]);
}

#[kio::test]
async fn a_finished_track_ends_without_subscribing_again() {
    let (rig, mut track) = Rig::publishing(Delivery::Complete, info()).await;
    track.write_frame(frame(0, "last")).unwrap();
    let demand = track.demand();
    let _finished = track.finish().unwrap();
    settle().await;
    assert!(rig.task.is_finished());
    assert_eq!(rig.payloads(), ["last"]);
    assert_eq!(rig.task.await.unwrap().unwrap(), Stopped::Ended);
    assert!(!demand.wanted());
}

#[kio::test]
async fn terminal_errors_stop_at_the_first_attempt() {
    for error in [
        Error::Stream(StreamError::Unauthorized),
        Error::Stream(StreamError::MalformedTrack),
        Error::Stream(StreamError::NotSupported),
        Error::MalformedTrack,
        Error::ProtocolViolation,
    ] {
        let broadcast = broadcast::Info::new().produce();
        let mut requests = broadcast.requests();
        let rig = Rig::new(Delivery::Fresh, broadcast);
        let expected = error.to_string();
        requests.requested_track().await.unwrap().reject(error);
        settle().await;
        assert!(rig.task.is_finished(), "{expected}");
        assert_eq!(rig.task.await.unwrap().unwrap_err().to_string(), expected);
    }
}

#[test]
fn errors_are_classified_by_what_they_cost() {
    use StreamError::*;
    for error in [Old, Skip, Evicted, DeliveryTimeout, TooFarBehind] {
        assert!(group_lost(&Error::Stream(error)));
    }
    assert!(group_lost(&Error::Lagged));
    for error in [
        Error::Dropped,
        Error::Closed,
        Error::IdleTimeout,
        Error::GoingAway,
        Error::Timeout,
        Error::Transport("reset".into()),
        Error::Session(moq_net::SessionError::Internal),
        Error::Stream(NotFound),
        Error::Stream(Unroutable),
        Error::Stream(Internal),
        Error::Stream(Cancel),
        Error::Stream(GoingAway),
        Error::Stream(ControlTimeout),
    ] {
        assert!(!group_lost(&error) && recoverable(&error), "{error}");
    }
    for error in [
        Error::ProtocolViolation,
        Error::MalformedTrack,
        Error::Stream(Unauthorized),
        Error::Stream(MalformedTrack),
        Error::Stream(NotSupported),
        Error::Stream(App(1)),
    ] {
        assert!(!recoverable(&error), "{error}");
    }
}

#[kio::test]
async fn a_leaving_reader_drops_demand_mid_frame() {
    let (rig, track) = Rig::publishing(Delivery::Complete, info()).await;
    let _stalled = open(&track, 0, "open");
    settle().await;
    assert_eq!(rig.payloads(), ["open"]);
    assert!(track.demand().wanted());
    rig.reader.set(false);
    sim::advance(READER_POLL).await;
    settle().await;
    assert!(!track.demand().wanted());
    assert_eq!(rig.task.await.unwrap().unwrap(), Stopped::Detached);
}

#[kio::test]
async fn a_leaving_reader_ends_a_pending_subscribe_and_a_backoff() {
    for refuse in [false, true] {
        let broadcast = broadcast::Info::new().produce();
        let mut requests = broadcast.requests();
        let rig = Rig::new(Delivery::Complete, broadcast);
        let request = requests.requested_track().await.unwrap();
        let demand = request.demand();
        let held = if refuse {
            request.reject(Error::Timeout);
            None
        } else {
            Some(request)
        };
        rig.reader.set(false);
        sim::advance(READER_POLL).await;
        settle().await;
        assert!(rig.task.is_finished(), "refused: {refuse}");
        assert!(!demand.wanted());
        drop(held);
    }
}

#[kio::test]
async fn cancelling_the_task_drops_demand_mid_frame() {
    let (rig, track) = Rig::publishing(Delivery::Fresh, info()).await;
    let _stalled = open(&track, 0, "open");
    settle().await;
    assert!(track.demand().wanted());
    rig.task.abort();
    settle().await;
    assert!(!track.demand().wanted());
}

/// Refusing a renewed track ends the live subscription itself, so every later
/// `next_group` repeats the error.
#[kio::test]
async fn a_live_track_ended_with_an_error_retries_or_stops_without_spinning() {
    for (error, retries) in [
        (Error::Stream(StreamError::TooFarBehind), true),
        (Error::Stream(StreamError::Evicted), true),
        (Error::Stream(StreamError::Cancel), true),
        (Error::Dropped, true),
        (Error::Stream(StreamError::Unauthorized), false),
        (Error::ProtocolViolation, false),
    ] {
        let name = error.to_string();
        let broadcast = broadcast::Info::new().produce();
        let mut requests = broadcast.requests();
        let rig = Rig::new(Delivery::Complete, broadcast);
        let mut track = requests.requested_track().await.unwrap().accept(info());
        track.write_frame(frame(0, "before")).unwrap();
        settle().await;
        drop(track);
        requests.requested_track().await.unwrap().reject(error);
        settle().await;
        assert_eq!(rig.task.is_finished(), !retries, "{name}");
        if !retries {
            assert_eq!(rig.task.await.unwrap().unwrap_err().to_string(), name);
            continue;
        }
        let refused = kio::clock::now();
        let mut track = requests.requested_track().await.unwrap().accept(info());
        assert_eq!(refused.elapsed(), MIN_BACKOFF, "{name}");
        track.write_frame(frame(1, "after")).unwrap();
        settle().await;
        assert_eq!(rig.payloads(), ["before", "after"], "{name}");
    }
}
