//! Forward one raw topic track into a sample sink, without DDS.

use bytes::Bytes;
use moq_net::track::{Consumer, Order, Range, Start, Subscription};
use moq_net::{Error, Retry, StreamError};
use std::time::Duration;

/// How long a superseded best-effort group stays worth finishing when the publisher
/// keeps groups forever. Zero would abandon every transfer slower than the publish
/// interval, and no limit would wait on a lost group forever. Matches the age
/// `rattle/ros_bridge/src/qos.rt` gives `/pointcloud`.
const STALENESS: Duration = Duration::from_secs(1);
const MIN_BACKOFF: Duration = Duration::from_millis(100);
const MAX_BACKOFF: Duration = Duration::from_secs(5);
const READER_POLL: Duration = Duration::from_millis(100);
const LOG_INTERVAL: Duration = Duration::from_secs(5);

/// What the topic's QoS asks of delivery.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum Delivery {
    /// Every sample from the join onward, in order: reliable or transient_local.
    Complete,
    /// Newest first, shedding groups that fall too far behind: best_effort volatile.
    Fresh,
}

impl Delivery {
    pub(crate) fn from_qos(qos: &rustdds::QosPolicies) -> Self {
        use rustdds::dds::qos::policy::{Durability, Reliability};
        let reliable = matches!(qos.reliability(), Some(Reliability::Reliable { .. }));
        if reliable || qos.durability() == Some(Durability::TransientLocal) {
            Self::Complete
        } else {
            Self::Fresh
        }
    }

    fn subscription(self, staleness: Duration) -> Subscription {
        let (max, order) = match self {
            Self::Complete => (None, Order::Ascending),
            Self::Fresh => (Some(staleness), Order::Descending),
        };
        let start = Start::Live {
            min: Some(Duration::ZERO),
            max,
        };
        Subscription::default().with_ranges([Range::from(start).with_order(order)])
    }
}

/// Why forwarding stopped without an error.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum Stopped {
    /// The publisher finished the track.
    Ended,
    /// The last local reader left.
    Detached,
}

/// Forward `track` into `sink` until it ends, fails for good, or `has_reader` turns false.
///
/// An expired or evicted group costs only that group. A failed track is subscribed again
/// with backoff. Every await races the reader check, so returning drops all upstream demand
/// even while a group is stalled mid-frame.
pub(crate) async fn forward(
    name: &str,
    track: &Consumer,
    delivery: Delivery,
    has_reader: impl Fn() -> bool,
    mut sink: impl FnMut(Bytes),
) -> Result<Stopped, Error> {
    let detached = async {
        while has_reader() {
            kio::clock::sleep(READER_POLL).await;
        }
    };
    tokio::select! {
        result = recover(name, track, delivery, &mut sink) => result.map(|()| Stopped::Ended),
        () = detached => Ok(Stopped::Detached),
    }
}

/// Subscribe again after each recoverable failure. No group is filtered across
/// subscriptions, since a restarted publisher keys its groups from a new clock.
async fn recover(
    name: &str,
    track: &Consumer,
    delivery: Delivery,
    sink: &mut impl FnMut(Bytes),
) -> Result<(), Error> {
    let mut backoff = MIN_BACKOFF;
    let mut logged: Option<kio::clock::Instant> = None;
    loop {
        let result = subscribe(track, delivery, |sample| {
            backoff = MIN_BACKOFF;
            sink(sample);
        })
        .await;
        let error = match result {
            Ok(()) => return Ok(()),
            Err(error) if recoverable(&error) => error,
            Err(error) => return Err(error),
        };
        if logged.is_none_or(|at| at.elapsed() >= LOG_INTERVAL) {
            logged = Some(kio::clock::now());
            eprintln!("moq-ros: joined topic {name} interrupted, retrying: {error}");
        }
        kio::clock::sleep(backoff).await;
        backoff = (backoff * 2).min(MAX_BACKOFF);
    }
}

/// Read one subscription to its end, skipping the groups it loses.
async fn subscribe(
    track: &Consumer,
    delivery: Delivery,
    mut sink: impl FnMut(Bytes),
) -> Result<(), Error> {
    let mut subscriber = track.subscribe(delivery.subscription(STALENESS)).await?;
    if delivery == Delivery::Fresh
        && let Some(max_age) = subscriber.info().max_age
        && max_age != STALENESS
    {
        // This fails only once the track ended, which the first read reports.
        let _ = subscriber.update(delivery.subscription(max_age));
    }
    let mut ordered = subscriber.ordered();
    let mut lost = false;
    loop {
        let mut group = match ordered.next_group().await {
            Ok(Some(group)) => group,
            Ok(None) => return Ok(()),
            // A peer can also end the whole track with one of these codes, which every
            // later read repeats. Only a group in between proves the track is alive.
            Err(error) if group_lost(&error) && !std::mem::replace(&mut lost, true) => continue,
            Err(error) => return Err(error),
        };
        lost = false;
        loop {
            match group.read_frame().await {
                Ok(Some(frame)) => sink(frame.payload),
                Ok(None) => break,
                Err(error) if group_lost(&error) => break,
                Err(error) => return Err(error),
            }
            // kio reads spend no tokio budget, so a flooding peer would starve the
            // reader check and task cancellation.
            tokio::task::consume_budget().await;
        }
    }
}

/// Whether the error costs one group rather than the track.
fn group_lost(error: &Error) -> bool {
    matches!(
        error,
        Error::Lagged
            | Error::Stream(
                StreamError::Old
                    | StreamError::Skip
                    | StreamError::Evicted
                    | StreamError::DeliveryTimeout
                    | StreamError::TooFarBehind
            )
    )
}

/// Whether subscribing again may succeed. Beyond what moq-net retries, a track may not be
/// registered yet, and a track that ended with a group code was only shed.
fn recoverable(error: &Error) -> bool {
    group_lost(error)
        || error.retry() != Retry::Never
        || matches!(error, Error::Timeout | Error::Stream(StreamError::NotFound))
}

#[cfg(test)]
#[path = "topic_forward_test.rs"]
mod test;
