use super::*;
use crate::rpc::proxy::test::{action, move_schemas};

#[tokio::test(start_paused = true)]
async fn reply_released_by_another_reader_needs_no_second_notification() {
    // The sample becomes readable after this task parks, but only the
    // sibling reader receives the GAP notification.
    let parked = Instant::now();
    let mut reader = futures_util::stream::poll_fn(|_| {
        if Instant::now() == parked {
            std::task::Poll::Pending
        } else {
            std::task::Poll::Ready(Some(42))
        }
    });
    tokio::select! {
        biased;
        _ = tokio::time::sleep(MAX_DDS_RPC_WAIT) => panic!("reply stalled until the RPC deadline"),
        reply = next_dds_reply(&mut reader) => assert_eq!(reply, Some(42)),
    }
}

fn sample(id: u8, value: u8) -> Vec<u8> {
    action_payload_with_uuid(&[0, 1, 0, 0, value], &[id; 16]).unwrap()
}

fn route(demux: &FeedbackDemuxer, data: &[u8]) -> usize {
    let mut slot = demux.state.lock().unwrap();
    let live = slot.as_mut().unwrap();
    live.route(data);
    // Independently account for every retained allocation after each input.
    let mut total = 0;
    for q in live.goals.values() {
        assert!(q.frames.len() <= FEEDBACK_DEPTH);
        let actual = q
            .frames
            .iter()
            .map(|(_, data)| data.capacity())
            .sum::<usize>();
        assert_eq!(actual, q.bytes);
        assert!(actual <= MAX_RPC_FRAME_BYTES);
        total += actual;
    }
    assert_eq!(live.bytes, total);
    assert!(total <= FEEDBACK_BUDGET);
    total
}

#[tokio::test]
async fn feedback_only_for_registered_goals_in_arrival_order() {
    let demux = FeedbackDemuxer::new(Box::new(|_| Ok(None)));
    assert_eq!(route(&demux, &sample(1, 9)), 0);
    let a = demux.register([1; 16]).unwrap();
    let b = demux.register([2; 16]).unwrap();
    assert!(matches!(demux.register([1; 16]), Err(Code::Busy)));
    for len in 0..20 {
        assert_eq!(route(&demux, &sample(1, 9)[..len]), 0);
    }
    let mut oversized = sample(1, 0);
    oversized.resize(MAX_RPC_FRAME_BYTES + 1, 0);
    assert_eq!(route(&demux, &oversized), 0);
    assert_eq!(route(&demux, &sample(3, 0)), 0);
    for (i, j) in [(1, 8), (2, 7), (3, 7), (4, 9)] {
        route(&demux, &sample(1, i));
        route(&demux, &sample(2, j));
    }
    for (i, j) in [(1, 8), (2, 7), (3, 7), (4, 9)] {
        assert_eq!(a.take().unwrap(), [0, 1, 0, 0, i]);
        assert_eq!(b.take().unwrap(), [0, 1, 0, 0, j]);
    }
    assert_eq!(a.take(), None);
    assert_eq!(b.take(), None);
    route(&demux, &sample(2, 10));
    drop((a, b));
    assert_eq!(route(&demux, &sample(1, 5)), 0);
    assert_eq!(route(&demux, &sample(2, 11)), 0);
    assert!(
        demux
            .state
            .lock()
            .unwrap()
            .as_ref()
            .unwrap()
            .goals
            .is_empty()
    );
}

#[tokio::test]
async fn stalled_goals_evict_oldest_without_blocking_a_sibling() {
    let demux = FeedbackDemuxer::new(Box::new(|_| Ok(None)));
    let goals = (0..MAX_RPC_CONCURRENCY)
        .map(|i| demux.register([i as u8; 16]).unwrap())
        .collect::<Vec<_>>();
    assert!(matches!(demux.register([255; 16]), Err(Code::Busy)));
    for i in 0..=FEEDBACK_DEPTH {
        route(&demux, &sample(0, i as u8));
    }
    for i in 1..=FEEDBACK_DEPTH {
        assert_eq!(goals[0].take().unwrap()[4], i as u8);
    }
    let mut large = sample(0, 0);
    large.resize(MAX_RPC_FRAME_BYTES, 0);
    for id in 0..goals.len() - 1 {
        large[4..20].fill(id as u8);
        for value in 1..=2 {
            large[20] = value;
            assert_eq!(
                route(&demux, &large),
                (id + 1).min(4) * (MAX_RPC_FRAME_BYTES - 16)
            );
        }
        let last = goals.len() - 1;
        route(&demux, &sample(last as u8, 42));
        assert_eq!(goals[last].take().unwrap(), [0, 1, 0, 0, 42]);
    }
    assert!(goals[0].take().is_none());
    let newest = &goals[goals.len() - 2];
    assert_eq!(newest.take().unwrap()[4], 2);
    assert!(newest.take().is_none());
    drop(goals);
    assert_eq!(route(&demux, &large), 0);
    assert!(demux.register([255; 16]).is_ok());
}

#[tokio::test]
async fn catalog_diff_preserves_registrations_and_closes_retired_readers() {
    let dds = moq_ros_dds::open_rtps_participant(&moq_ros_dds::DdsConfig {
        domain_id: 103,
        localhost_only: true,
        ..Default::default()
    })
    .unwrap();
    let dispatch = Dispatch::new(dds);
    let mut action = action();
    let types = move_schemas()
        .catalog_rpc_types_for(std::slice::from_ref(&action.result_type))
        .unwrap();
    let path = action_track_path("", &action.name).unwrap();
    let current = || dispatch.endpoints.lock().unwrap()[&path].clone();
    fn feedback(endpoint: &Endpoint) -> &FeedbackDemuxer {
        match endpoint {
            Endpoint::Action(a) => a.feedback.as_ref().unwrap(),
            _ => unreachable!(),
        }
    }
    dispatch
        .replace(&[], std::slice::from_ref(&action), &[], &types)
        .unwrap();
    let old = current();
    let active = feedback(&old).register([1; 16]).unwrap();
    let topic = CatalogTopic {
        name: "/lamp".into(),
        type_name: "demo/msg/Lamp".into(),
        type_hash: action.goal_hash.clone(),
        qos_profile: "reliable".into(),
        publishable: false,
    };
    dispatch
        .replace(&[], std::slice::from_ref(&action), &[topic], &types)
        .unwrap();
    assert!(Arc::ptr_eq(&old, &current()));
    route(feedback(&old), &sample(1, 1));
    assert_eq!(active.take().unwrap()[4], 1);
    route(feedback(&old), &sample(1, 2));
    action.feedback_hash.replace_range(7..8, "1");
    dispatch
        .replace(&[], std::slice::from_ref(&action), &[], &types)
        .unwrap();
    assert_eq!(active.take(), None);
    assert!(feedback(&old).state.lock().unwrap().is_none());
    let failed = current();
    feedback(&failed).close();
    dispatch
        .replace(&[], std::slice::from_ref(&action), &[], &types)
        .unwrap();
    let changed = current();
    assert!(feedback(&changed).is_live());
    dispatch.replace(&[], &[action], &[], &[]).unwrap();
    assert!(feedback(&changed).state.lock().unwrap().is_none());
    let missing_codec = current();
    dispatch.replace(&[], &[], &[], &[]).unwrap();
    assert!(feedback(&missing_codec).state.lock().unwrap().is_none());
    drop(active);
    for endpoint in [old, failed, changed, missing_codec] {
        let Some(Endpoint::Action(mut retired)) = Arc::into_inner(endpoint) else {
            panic!("retired endpoint still shared")
        };
        assert!(
            (&mut retired.feedback.as_mut().unwrap().pump)
                .await
                .unwrap_err()
                .is_cancelled()
        );
    }
}

#[test]
fn feedback_cache_matches_the_raw_sample_budget() {
    use rustdds::dds::qos::policy::{Durability, History};
    let qos = feedback_qos();
    let limits = qos.resource_limits().unwrap();
    let depth = limits.max_samples;
    assert_eq!(depth as usize * MAX_RPC_FRAME_BYTES, FEEDBACK_BUDGET);
    assert_eq!(limits.max_samples_per_instance, depth);
    assert_eq!(qos.history(), Some(History::KeepLast { depth }));
    assert_eq!(qos.durability(), Some(Durability::Volatile));
}

#[tokio::test]
async fn terminal_flush_reaches_the_tail_of_a_full_inbox_and_stops() {
    let mut reads = 0;
    let limit = moq_ros_dds::MAX_CATALOG_ENTRIES;
    let demux = FeedbackDemuxer::new(Box::new(move |_| {
        reads += 1;
        Ok(Some(if reads == 1 {
            Vec::new() // skipped DDS decode error
        } else if reads <= limit - 4 {
            sample(2, 0)
        } else {
            sample(1, (reads - (limit - 4)) as u8)
        }))
    }));
    let goal = demux.register([1; 16]).unwrap();
    let _sibling = demux.register([2; 16]).unwrap();
    // The result is already available before the pump's first turn.
    goal.flush();
    for value in 1..=4 {
        assert_eq!(goal.take().unwrap()[4], value);
    }
    assert!(goal.take().is_none());
}
