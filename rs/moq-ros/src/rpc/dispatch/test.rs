use super::*;
use crate::rpc::proxy::test::{action, move_schemas};

#[tokio::test(flavor = "multi_thread")]
async fn stalled_zenoh_topic_rpc_does_not_block_estop() {
    use moq_ros_dds::{CommandKind, CommandMessage, LiveCommandBridge, SchemaCatalog};
    use tokio::net::{TcpSocket, TcpStream};

    let router = zenoh::open(
        zenoh::Config::from_json5(
            r#"{mode:"router",listen:{endpoints:["tcp/127.0.0.1:0"]},
            scouting:{multicast:{enabled:false},gossip:{enabled:false}}}"#,
        )
        .unwrap(),
    )
    .await
    .unwrap();
    let locator = router.info().locators().await[0].to_string();
    let mut schemas = SchemaCatalog::new();
    let ty = "std_msgs/msg/String";
    let hash = schemas
        .insert_msg(ty, "string data")
        .unwrap()
        .type_hash
        .clone();
    let wire = "std_msgs::msg::dds_::String_";
    let token = format!(
        "@ros2_lv/0/{}/0/1/MS/%/%/native/%lamp/{wire}/{hash}/::,32:,:,:,,",
        router.zid()
    );
    let _token = router.liveliness().declare_token(token).await.unwrap();
    let _sub = router
        .declare_subscriber(format!("0/lamp/{wire}/{hash}"))
        .await
        .unwrap();

    // Forward a real session only through discovery. Then keep both sockets
    // open without reading even one more byte from the bridge.
    let socket = TcpSocket::new_v4().unwrap();
    socket.set_recv_buffer_size(u16::MAX.into()).unwrap();
    socket.bind(([127, 0, 0, 1], 0).into()).unwrap();
    let proxy = socket.listen(1).unwrap();
    let port = proxy.local_addr().unwrap().port();
    let connect = async {
        let graph = z::Graph::open(0, &schemas, port, false)
            .await
            .unwrap()
            .unwrap();
        let traffic = graph.publisher("/lamp", ty, Default::default()).unwrap();
        traffic.wait_matched().await.unwrap();
        while !graph.has_reader("/lamp", ty) {
            tokio::task::yield_now().await;
        }
        (graph, traffic)
    };
    let (pause, paused) = tokio::sync::oneshot::channel();
    let forward = tokio::spawn(async move {
        let (mut client, _) = proxy.accept().await.unwrap();
        let mut peer = TcpStream::connect(locator.strip_prefix("tcp/").unwrap())
            .await
            .unwrap();
        tokio::select! {
            result = tokio::io::copy_bidirectional(&mut client, &mut peer) => panic!("{result:?}"),
            _ = paused => (client, peer),
        }
    });
    let (graph, traffic) = tokio::time::timeout(MAX_DDS_RPC_WAIT, connect)
        .await
        .unwrap();
    pause.send(()).unwrap();
    let stalled = forward.await.unwrap();
    // Fill the TCP window and the transport's default data queue before
    // submitting a fragmented RPC. Best-effort traffic can drop here.
    traffic
        .write(vec![0; moq_ros_dds::dds::MAX_RAW_CDR_BYTES])
        .unwrap();

    let dispatch = Dispatch::new(RpcGraph::Zenoh(graph));
    let topic = CatalogTopic {
        name: "/lamp".into(),
        type_name: ty.into(),
        type_hash: hash.clone(),
        qos_profile: "reliable".into(),
        publishable: true,
    };
    dispatch.replace(&[], &[], &[topic], &[]).unwrap();
    let mut bridge = LiveCommandBridge::new(Default::default());
    let gate = FenceGate::new(crate::rpc_lease_snapshot(bridge.lease(), "r"));
    let fence = CausalFence::new("r", gate.snapshot().lease_epoch).unwrap();
    let mut frame = RpcFrame::new(RpcKind::TopicPublish, hash, fence, vec![]).unwrap();
    // Fill the MRPC body to its wire limit, including a valid CDR string.
    let size = MAX_RPC_FRAME_BYTES + 4 - frame.encode().unwrap().len();
    frame.payload = vec![0, 1, 0, 0];
    frame.payload.extend(((size - 8) as u32).to_le_bytes());
    frame.payload.resize(size - 1, b'x');
    frame.payload.push(0);
    assert_eq!(frame.encode().unwrap().len(), MAX_RPC_FRAME_BYTES + 4);
    let request = RpcRequest {
        path: publish_track_path("", "/lamp").unwrap(),
        operator_id: "pilot".into(),
        frame,
    };
    let (entered, locked) = std::sync::mpsc::sync_channel(0);
    let mut rpc_gate = gate.clone();
    rpc_gate.before_enqueue = Some(entered);
    let (tx, mut rx) = mpsc::channel(1);
    let stop = CommandMessage::from_relay_path(".ros/cmd/pilot", CommandKind::Estop, []).unwrap();
    let put = tokio::spawn(dispatch.handler(rpc_gate)(request, tx, Arc::default()));
    // Rendezvous under the final fence, before the synchronous put.
    locked.recv_timeout(MAX_DDS_RPC_WAIT).unwrap();
    let start = std::time::Instant::now();
    gate.transition(|| {
        assert!(bridge.apply(&stop, 1).unwrap().accepted);
        ((), crate::rpc_lease_snapshot(bridge.lease(), "r"))
    });
    let elapsed = start.elapsed();
    eprintln!("E-stop waited {elapsed:?}");
    drop(stalled);
    assert!(gate.snapshot().estop);
    // Zenoh 1.10.2: wait_before_drop + max_wait_before_drop_fragments.
    assert!(
        elapsed < Duration::from_millis(1 + 50),
        "E-stop waited {elapsed:?}"
    );
    put.await.unwrap().unwrap();
    assert_eq!(rx.recv().await.unwrap().status.unwrap().code, Code::Ok);
}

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
    let live = slot.live.as_mut().unwrap();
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
    drop(a);
    assert_eq!(route(&demux, &sample(1, 5)), 5);
    drop(b);
    assert!(!demux.is_live());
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
}

#[tokio::test]
async fn catalog_diff_preserves_registrations_and_closes_retired_readers() {
    let domain = crate::test_dds::claim_dds_domain();
    let dds = moq_ros_dds::open_rtps_participant(&domain.dds_config()).unwrap();
    let dispatch = Dispatch::new(dds);
    let mut action = action();
    let types = move_schemas()
        .catalog_rpc_types_for(std::slice::from_ref(&action.result_type))
        .unwrap();
    action.result_hash = types
        .iter()
        .find(|entry| entry.type_name == action.result_type)
        .unwrap()
        .type_hash
        .clone();
    let path = action_track_path("", &action.name).unwrap();
    let current = || dispatch.endpoints.lock().unwrap()[&path].clone();
    fn feedback(endpoint: &Endpoint) -> &FeedbackDemuxer {
        match endpoint {
            Endpoint::Action(a) => &a.feedback,
            _ => unreachable!(),
        }
    }
    dispatch
        .replace(&[], std::slice::from_ref(&action), &[], &types)
        .unwrap();
    let old = current();
    // Lazy open: no local feedback reader or pump exists before the first ActionGoal.
    assert!(!feedback(&old).is_live());
    let active = feedback(&old).register([1; 16]).unwrap();
    assert!(feedback(&old).is_live());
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
    assert!(feedback(&old).is_closed());
    assert!(!feedback(&old).is_live());
    let failed = current();
    feedback(&failed).close();
    dispatch
        .replace(&[], std::slice::from_ref(&action), &[], &types)
        .unwrap();
    let changed = current();
    assert!(!feedback(&changed).is_closed());
    assert!(!feedback(&changed).is_live());
    dispatch.replace(&[], &[action], &[], &[]).unwrap();
    assert!(feedback(&changed).is_closed());
    let missing_codec = current();
    dispatch.replace(&[], &[], &[], &[]).unwrap();
    assert!(feedback(&missing_codec).is_closed());
    drop(active);
    for endpoint in [old, failed, changed, missing_codec] {
        let Some(Endpoint::Action(retired)) = Arc::into_inner(endpoint) else {
            panic!("retired endpoint still shared")
        };
        assert!(retired.feedback.is_closed());
        assert!(retired.feedback.state.lock().unwrap().pump.is_none());
    }
}

#[test]
fn feedback_cache_matches_the_raw_sample_budget() {
    use rustdds::dds::qos::policy::{Durability, History};
    let qos = feedback_qos();
    let limits = qos.resource_limits().unwrap();
    let depth = limits.max_samples;
    assert_eq!(depth, FEEDBACK_DEPTH as i32);
    assert!(depth as usize >= MAX_RPC_CONCURRENCY);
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

#[tokio::test(flavor = "multi_thread")]
async fn service_request_aborts_immediately_on_shutdown() {
    use moq_ros_dds::LiveCommandBridge;

    let domain = crate::test_dds::claim_dds_domain();
    let dds = moq_ros_dds::open_rtps_participant(&domain.dds_config()).unwrap();
    let dispatch = Dispatch::new(dds);
    let schemas = move_schemas();
    let service = CatalogService {
        name: "/ping".into(),
        ..schemas.services()[0].clone()
    };
    let path = service_track_path("", &service.name).unwrap();
    dispatch
        .replace(std::slice::from_ref(&service), &[], &[], &[])
        .unwrap();
    let bridge = LiveCommandBridge::new(Default::default());
    let gate = FenceGate::new(crate::rpc_lease_snapshot(bridge.lease(), "r"));
    let fence = CausalFence::new("r", gate.snapshot().lease_epoch).unwrap();
    let frame = RpcFrame::new(
        RpcKind::ServiceRequest,
        service.request_hash.clone(),
        fence,
        vec![0, 1, 0, 0, 1],
    )
    .unwrap();
    let request = RpcRequest {
        path,
        operator_id: "pilot".into(),
        frame,
    };
    let control = Arc::new(RpcControl::default());
    let shutdown = control.shutdown.clone();
    let (tx, mut rx) = mpsc::channel(1);
    let started = std::time::Instant::now();
    let task = tokio::spawn(dispatch.handler(gate)(request, tx, control));
    tokio::time::sleep(Duration::from_millis(50)).await;
    shutdown.cancel();
    task.await.unwrap().unwrap();
    let response = rx.recv().await.unwrap();
    assert_eq!(response.status.unwrap().code, Code::Cancelled);
    assert!(
        started.elapsed() < Duration::from_secs(1),
        "ServiceRequest blocked shutdown for {:?}",
        started.elapsed()
    );
}

#[tokio::test]
async fn feedback_demuxer_is_lazy_and_self_heals_after_reader_error() {
    use std::sync::atomic::AtomicUsize;

    let opens = Arc::new(AtomicUsize::new(0));
    let opens_clone = opens.clone();
    let demux = FeedbackDemuxer::from_opener(Arc::new(move || {
        let generation = opens_clone.fetch_add(1, Ordering::AcqRel) + 1;
        let mut yielded = false;
        Ok(Box::new(move |_| {
            if generation == 1 {
                Err(session_error("simulated reader drop"))
            } else if !yielded {
                yielded = true;
                Ok(Some(sample(2, 99)))
            } else {
                Ok(None)
            }
        }))
    }));
    // Lazy: zero opens and not live before the first ActionGoal registers.
    assert_eq!(opens.load(Ordering::Acquire), 0);
    assert!(!demux.is_live());

    // First registration opens generation 1, which fails and drops live state.
    let first = demux.register([1; 16]).unwrap();
    assert_eq!(opens.load(Ordering::Acquire), 1);
    first.flush();
    assert!(!demux.is_live());
    assert!(!demux.is_closed());
    drop(first);

    // Next registration self-heals automatically without Dispatch::replace.
    let second = demux.register([2; 16]).unwrap();
    assert_eq!(opens.load(Ordering::Acquire), 2);
    assert!(demux.is_live());
    second.flush();
    assert_eq!(second.take().unwrap(), [0, 1, 0, 0, 99]);

    // The last goal closes the reader, and the next one opens it again.
    let third = demux.register([3; 16]).unwrap();
    drop(second);
    assert!(demux.is_live());
    drop(third);
    assert!(!demux.is_live());
    assert_eq!(opens.load(Ordering::Acquire), 2);
    let _fourth = demux.register([4; 16]).unwrap();
    assert_eq!(opens.load(Ordering::Acquire), 3);
}

#[tokio::test(flavor = "multi_thread")]
async fn dds_feedback_burst_exceeding_four_samples_delivers_all_concurrent_goals() {
    let domain = crate::test_dds::claim_dds_domain();
    let config = domain.dds_config();
    let bridge = moq_ros_dds::open_rtps_participant(&config).unwrap();
    let server = moq_ros_dds::open_rtps_participant(&config).unwrap();
    let act = action();
    let demux = FeedbackDemuxer::lazy(RpcGraph::Dds(bridge, None), act.clone());
    let qos = feedback_qos();
    assert!(
        matches!(
            qos.history(),
            Some(rustdds::dds::qos::policy::History::KeepLast { depth })
                if depth >= FEEDBACK_DEPTH as i32
        ),
        "feedback_qos history depth must fit concurrent goals: {:?}",
        qos.history()
    );
    assert!(
        qos.resource_limits()
            .is_some_and(|limits| limits.max_samples >= FEEDBACK_DEPTH as i32),
        "feedback_qos max_samples must fit concurrent goals: {:?}",
        qos.resource_limits()
    );
    let topic = server
        .create_topic(
            format!("rt{}/_action/feedback", act.name),
            dds_action_type_name(&act.feedback_type, "_FeedbackMessage").unwrap(),
            &qos,
            rustdds::TopicKind::NoKey,
        )
        .unwrap();
    let writer = server
        .create_publisher(&qos)
        .unwrap()
        .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&topic, Some(qos))
        .unwrap();

    // Register 8 concurrent goals; first registration lazily opens the DDS feedback reader.
    let goals: Vec<_> = (1u8..=8)
        .map(|id| demux.register([id; 16]).unwrap())
        .collect();
    let mut status = writer.as_async_status_stream();
    tokio::time::timeout(Duration::from_secs(5), async {
        while let Some(event) = status.next().await {
            if let DataWriterStatus::PublicationMatched { current, .. } = event
                && current.count() > 0
            {
                break;
            }
        }
    })
    .await
    .expect("DDS feedback writer never matched lazy demuxer reader");

    // Publish a burst of 16 samples (2 per goal, well above the old 4-sample topic limit).
    for seq in 1u8..=2 {
        for id in 1u8..=8 {
            writer.write(sample(id, id * 10 + seq), None).unwrap();
        }
    }
    tokio::time::timeout(Duration::from_secs(5), async {
        for (idx, goal) in goals.iter().enumerate() {
            let id = (idx + 1) as u8;
            for seq in 1u8..=2 {
                let frame = goal.next().await;
                assert_eq!(&frame[..5], &[0, 1, 0, 0, id * 10 + seq]);
            }
        }
    })
    .await
    .expect("burst of 16 feedback samples across 8 goals dropped samples");
}
