use super::*;

#[tokio::test]
async fn missing_lease_group_is_an_explicit_history_gap() {
    let origin = moq_tokio::origin::spawn();
    let route = origin.route("ros", Default::default()).unwrap();
    let track = route
        .broadcast()
        .create_track(
            "lease",
            track::Info::default()
                .with_timescale(moq_net::Timescale::MICRO)
                .with_max_age(None),
        )
        .unwrap();
    let mut producer = crate::snapshot_producer(track.clone());
    let lease = moq_ros_dds::LiveCommandBridge::new(Default::default()).lease();
    for n in 1..=3 {
        let mut snapshot = crate::rpc_lease_snapshot(lease.clone(), "test");
        snapshot.lease_epoch = n;
        producer
            .update(
                &json!(snapshot),
                moq_net::Timestamp::from_micros(n * 1000).unwrap(),
            )
            .unwrap();
    }
    track.evict(2000);
    let robot = Robot {
        remote: origin.consume(),
        prefix: String::new(),
        ros: route.broadcast().consume(),
    };
    let data = robot
        .read("lease_status", &json!({"from":1000}))
        .await
        .unwrap()
        .data;
    assert_eq!(data["fence_reason"], "HISTORICAL");
    // An eviction before subscription is a missing group. MoQ reports
    // Evicted only to subscribers that already held the group.
    assert_eq!(
        data["gaps"],
        json!([{"code":"SUBSCRIBE_DROP","range":"2000..2001"}])
    );
    assert_eq!(data["samples"][0]["data"]["lease_epoch"], 1);
    assert_eq!(data["samples"][1]["data"]["lease_epoch"], 3);
}

#[test]
fn delayed_claim_after_handback_cannot_move_the_robot() {
    let mut reducer = moq_ros_dds::LiveCommandBridge::new(Default::default());
    let command = |operator: &str, kind, epoch| {
        let wire =
            json!({"kind":kind,"expected_lease_epoch":epoch,"expected_broadcast_identity":"run"});
        crate::decode_command(
            wire.to_string().as_bytes(),
            &format!(".ros/cmd/{operator}"),
            "run",
        )
        .unwrap()
    };
    let old = reducer.lease().lease_epoch;
    let pending = command("rank-1/agent", "claim", old);
    assert!(
        reducer
            .apply(&command("rank-10/operator", "claim", old), 1)
            .unwrap()
            .accepted
    );
    let release = reducer
        .apply(&command("rank-10/operator", "release", old + 1), 2)
        .unwrap();
    assert!(release.emitted_zero_twist);
    let denied = reducer.apply(&pending, 3).unwrap();
    assert!(!denied.accepted);
    assert_eq!(denied.state.lease_epoch, old + 2);
    assert_eq!(denied.state.owner, 0);
}

#[tokio::test]
async fn observation_in_transition_millisecond_needs_proven_order() {
    let origin = moq_tokio::origin::spawn();
    let identity = moq_net::Identity::random();
    let route = origin
        .route(
            "ros",
            origin::RouteOptions::default().with_identity(identity.clone(), 0),
        )
        .unwrap();
    let track = route
        .broadcast()
        .create_track(
            "lease",
            track::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    let mut producer = crate::snapshot_producer(track);
    let mut lease = crate::rpc_lease_snapshot(
        moq_ros_dds::LiveCommandBridge::new(Default::default()).lease(),
        identity.as_str(),
    );
    lease.lease_epoch = 1;
    lease.changed_at = 3;
    producer
        .update(
            &json!(lease),
            moq_net::Timestamp::from_micros(3500).unwrap(),
        )
        .unwrap();
    let robot = Robot {
        remote: origin.consume(),
        prefix: String::new(),
        ros: origin.consume().request("ros", None).await.unwrap(),
    };
    let mut old = json!({});
    robot.observe(&mut old, &lease, Some(3499)).await.unwrap();
    assert_eq!(old["fence_reason"], "PREDATES_LEASE_TRANSITION");
    let mut current = json!({});
    robot
        .observe(&mut current, &lease, Some(3500))
        .await
        .unwrap();
    assert_eq!(current["fence"], fence::token(&lease));
}

/// A relay can list a camera track that `up` retired when its last viewer left.
#[tokio::test(flavor = "multi_thread")]
async fn a_camera_viewer_moves_past_a_retired_track() {
    let mut broadcast = moq_net::broadcast::Info::new().produce();
    let consumer = broadcast.consume();
    let mut catalog = moq_mux::catalog::Producer::<crate::RosCatalogExt>::new(
        &mut broadcast,
        moq_mux::catalog::Config::default()
            .with_catalog(hang::catalog::Catalog::<crate::RosCatalogExt>::default()),
    )
    .unwrap();
    let mut list = |name: &str| {
        let config = hang::catalog::VideoConfig::new(hang::catalog::VideoCodec::VP8);
        let mut guard = catalog.modify(None).unwrap();
        guard.video.renditions = [(name.to_owned(), config)].into();
        guard.commit().unwrap();
    };
    let source = moq_ros_dds::CatalogCamera {
        name: "/front".into(),
        track: "cam".into(),
        source_kind: Some("topic".into()),
        source: Some("/front".into()),
    };
    list("video");
    let selection = crate::open_camera_catalog(&consumer, &source, None)
        .await
        .unwrap();
    assert_eq!(selection.as_ref().unwrap().0.name, "video");
    let _track = broadcast.create_track("video.g2", None).unwrap();
    list("video.g2");
    let subscribed = resources::subscribe_camera(&consumer, &source, selection, None);
    let limit = std::time::Duration::from_secs(10);
    let (selected, ..) = tokio::time::timeout(limit, subscribed)
        .await
        .unwrap()
        .unwrap();
    assert_eq!(selected.name, "video.g2");
}

/// These tests serve local routes, so drop the dial before it runs. A resource
/// watch ends with the dial, so a test of one holds on to it instead.
pub(super) fn bridge() -> Arc<Bridge> {
    dialing_bridge().0
}

pub(super) fn dialing_bridge() -> (Arc<Bridge>, impl Sized) {
    // A relay that never answers keeps the dial waiting.
    let relay = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let url = format!("tcp://{}/bot", relay.local_addr().unwrap());
    let options = Options::parse(
        RelayUrl::parse(&url).unwrap(),
        ["--allow-teleop", "--command-path", ".ros/cmd/rank-1/agent"]
            .into_iter()
            .map(str::to_owned),
    )
    .unwrap();
    let outbound = moq_tokio::origin::spawn();
    let connection = moq_tokio::connect::Config::default()
        .init(Default::default())
        .unwrap()
        .connect(url::Url::parse(options.url.as_str()).unwrap());
    let bridge = Arc::new(Bridge {
        monitor: connection.monitor(),
        options,
        remote: outbound.consume(),
        outbound,
        rpc: None,
        tools: vec![],
        shutdown: CancellationToken::new(),
        operations: Semaphore::new(LIMIT),
        subscriptions: Arc::new(Semaphore::new(LIMIT)),
        motion: Mutex::default(),
        commands: Mutex::default(),
    });
    (bridge, (connection, relay))
}

#[tokio::test]
async fn clear_rechecks_the_lease_after_waiting_for_command_demand() {
    let bridge = bridge();
    let identity = moq_net::Identity::random();
    let ros = bridge
        .outbound
        .route(
            "ros",
            origin::RouteOptions::default().with_identity(identity.clone(), 0),
        )
        .unwrap();
    let track = ros
        .broadcast()
        .create_track(
            "lease",
            track::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    let mut producer = crate::snapshot_producer(track);
    let mut lease = crate::rpc_lease_snapshot(
        moq_ros_dds::LiveCommandBridge::new(Default::default()).lease(),
        identity.as_str(),
    );
    lease.estop = true;
    lease.estop_rank = 1;
    producer
        .update(&json!(lease), moq_net::Timestamp::from_micros(1).unwrap())
        .unwrap();
    let robot = bridge.robot(String::new()).await.unwrap();
    let args = json!({"action":"clear","fence":fence::token(&lease)});
    let mut announced = bridge.remote.clone().with_hidden(true).announced();
    let control = fence::control(&bridge, &robot, &args, false);
    tokio::pin!(control);
    let path = ".ros/cmd/rank-1/agent";
    loop {
        tokio::select! {
            result = &mut control => panic!("control before demand: {result:?}"),
            event = announced.next() => if let moq_net::announce::Event::Present(a) = event.unwrap()
                && a.prefix.as_str() == path { break }
        }
    }
    lease.lease_epoch += 1;
    producer
        .update(&json!(lease), moq_net::Timestamp::from_micros(2).unwrap())
        .unwrap();
    let command = bridge
        .remote
        .request(path, None)
        .await
        .unwrap()
        .track("lease")
        .unwrap();
    let mut subscription = command.subscribe(None).await.unwrap().ordered();
    tokio::select! {
        result = control => assert_eq!(fence::error_data(&result.unwrap_err())["code"],"STALE_FENCE"),
        item = subscription.next_group() => panic!("stale clear was dispatched: {}", item.is_ok()),
    }
}

#[tokio::test(start_paused = true)]
async fn sequential_teleop_cmd_reuses_commands_and_emits_heartbeats() {
    let bridge = bridge();
    let identity = moq_net::Identity::random();
    let ros = bridge
        .outbound
        .route(
            "ros",
            origin::RouteOptions::default().with_identity(identity.clone(), 0),
        )
        .unwrap();
    let lease_track = ros
        .broadcast()
        .create_track(
            "lease",
            track::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    let mut lease_producer = crate::snapshot_producer(lease_track);
    let ttl_ms = 300u64;
    let mut reducer = moq_ros_dds::LiveCommandBridge::new(moq_ros_dds::BridgeConfig {
        lease_ttl_ms: ttl_ms,
        ..Default::default()
    });
    let mut seq = 1u64;
    let id_str = identity.as_str().to_owned();
    let initial = crate::rpc_lease_snapshot(reducer.lease(), &id_str);
    lease_producer
        .update(
            &json!(initial),
            moq_net::Timestamp::from_micros(seq).unwrap(),
        )
        .unwrap();
    seq += 1;

    let path = ".ros/cmd/rank-1/agent";
    let remote = bridge.remote.clone().with_hidden(true);
    let id_str2 = identity.as_str().to_owned();
    let heartbeats = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let hb_count = heartbeats.clone();
    let driver = tokio::spawn(async move {
        let mut announced = remote.announced();
        loop {
            if let Some(moq_net::announce::Event::Present(a)) = announced.next().await
                && a.prefix.as_str() == path
            {
                break;
            }
        }
        let cmd_broadcast = remote.request(path, None).await.unwrap();
        let mut sub = cmd_broadcast
            .track("lease")
            .unwrap()
            .subscribe(None)
            .await
            .unwrap()
            .ordered();
        // Keep cmd_vel subscribed across both sequential teleop_cmd calls.
        let mut vel = cmd_broadcast.datagrams("cmd_vel").unwrap();
        let start = tokio::time::Instant::now();
        let mut tick = tokio::time::interval(Duration::from_millis(20));
        let mut last_epoch = reducer.lease().lease_epoch;
        loop {
            let now_ms = start.elapsed().as_millis() as u64;
            tokio::select! {
                _ = tick.tick() => {
                    let result = reducer.tick(now_ms);
                    if result.state.lease_epoch != last_epoch {
                        last_epoch = result.state.lease_epoch;
                        let snapshot = crate::rpc_lease_snapshot(result.state, &id_str2);
                        lease_producer
                            .update(&json!(snapshot), moq_net::Timestamp::from_micros(seq).unwrap())
                            .unwrap();
                        seq += 1;
                    }
                }
                _ = vel.recv() => {}
                group = sub.next_group() => {
                    let Ok(Some(mut group)) = group else { break };
                    while let Ok(Some(frame)) = group.read_frame().await {
                        let cmd = crate::decode_command(&frame.payload, path, &id_str2).unwrap();
                        if cmd.kind == CommandKind::Heartbeat {
                            hb_count.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                        }
                        let result = reducer.apply(&cmd, start.elapsed().as_millis() as u64).unwrap();
                        if result.state.lease_epoch != last_epoch {
                            last_epoch = result.state.lease_epoch;
                            let snapshot = crate::rpc_lease_snapshot(result.state, &id_str2);
                            lease_producer
                                .update(&json!(snapshot), moq_net::Timestamp::from_micros(seq).unwrap())
                                .unwrap();
                            seq += 1;
                        }
                    }
                }
            }
        }
    });

    let robot = bridge.robot(String::new()).await.unwrap();
    // First teleop_cmd runs longer than ttl_ms (400 ms > 300 ms), requiring heartbeats.
    let args1 = json!({
        "linear": 0.2,
        "angular": 0.0,
        "duration_ms": 400,
        "fence": fence::token(&initial)
    });
    let first = tokio::time::timeout(
        Duration::from_secs(5),
        fence::control(&bridge, &robot, &args1, true),
    )
    .await
    .expect("first teleop_cmd timed out")
    .unwrap();
    assert_eq!(first["lease"]["owner"], 0);
    assert_eq!(first["lease"]["estop"], false);
    assert!(
        heartbeats.load(std::sync::atomic::Ordering::SeqCst) >= 2,
        "expected heartbeats during motion, saw {}",
        heartbeats.load(std::sync::atomic::Ordering::SeqCst)
    );

    // Second sequential teleop_cmd reuses bridge.commands while velocity.priority().is_some() is already true.
    let args2 = json!({
        "linear": -0.2,
        "angular": 0.0,
        "duration_ms": 100,
        "fence": first["fence"]
    });
    let second = tokio::time::timeout(
        Duration::from_secs(5),
        fence::control(&bridge, &robot, &args2, true),
    )
    .await
    .expect("second teleop_cmd hung waiting on velocity.priority_changed()")
    .unwrap();
    assert_eq!(second["lease"]["owner"], 0);
    assert_eq!(second["lease"]["estop"], false);
    driver.abort();
}

#[tokio::test(start_paused = true)]
async fn an_idle_fleet_command_path_is_dropped_unless_its_stop_is_unanswered() {
    let bridge = bridge();
    let path = ".ros/cmd/rank-1/agent";
    let open = |robot| fence::commands(&bridge, robot, path).unwrap();
    let stopped = open("stopped");
    let time = stopped.control("estop", "run", None, None).unwrap();
    let busy = open("busy");
    drop((open("idle"), stopped));
    let listed = || {
        let mut robots: Vec<_> = bridge.commands.lock().keys().cloned().collect();
        robots.sort();
        robots
    };
    tokio::time::advance(crate::MAX_DDS_ACTION_WAIT - Duration::from_secs(1)).await;
    drop(open("recent"));
    assert_eq!(listed(), ["busy", "idle", "recent", "stopped"]);
    tokio::time::advance(Duration::from_secs(1)).await;
    drop(open("next"));
    assert_eq!(listed(), ["busy", "next", "recent", "stopped"]);
    drop(busy);
    // `open` marks a path as used, so reach the stopped one directly.
    let stopped = bridge.commands.lock()["stopped"].clone();
    stopped.answered_stop(time, "run").unwrap();
    drop(stopped);
    drop(open("last"));
    assert_eq!(listed(), ["last", "next", "recent"]);
    // The robot can return to a path that was dropped.
    drop(open("idle"));
}

/// A robot that returns reads only the latest command, so a movement that ends
/// after a stop must leave the stop there.
#[tokio::test(start_paused = true)]
async fn a_movement_never_replaces_a_stop_the_robot_has_not_echoed() {
    let bridge = bridge();
    let identity = moq_net::Identity::random();
    let ros = bridge
        .outbound
        .route(
            "ros",
            origin::RouteOptions::default().with_identity(identity.clone(), 0),
        )
        .unwrap();
    let info = track::Info::default().with_timescale(moq_net::Timescale::MICRO);
    let track = ros.broadcast().create_track("lease", info).unwrap();
    let mut producer = crate::snapshot_producer(track);
    let state = moq_ros_dds::LiveCommandBridge::new(Default::default()).lease();
    let mut lease = crate::rpc_lease_snapshot(state, identity.as_str());
    let at = |n| moq_net::Timestamp::from_micros(n).unwrap();
    producer.update(&json!(lease), at(1)).unwrap();
    let robot = bridge.robot(String::new()).await.unwrap();
    let args = json!({"linear":0.1,"angular":0.0,"duration_ms":2000,"fence":fence::token(&lease)});

    let path = ".ros/cmd/rank-1/agent";
    let commands = fence::commands(&bridge, "", path).unwrap();
    let watched = bridge.remote.request(path, None).await.unwrap();
    let mut reader = watched
        .track("lease")
        .unwrap()
        .subscribe(crate::command_subscription())
        .await
        .unwrap()
        .ordered();
    let mut velocity = watched.datagrams("cmd_vel").unwrap();
    let movement = fence::control(&bridge, &robot, &args, true);
    let mut kinds = vec![];
    let operator = async {
        loop {
            let mut group = tokio::select! {
                group = reader.next_group() => group.unwrap().unwrap(),
                _ = velocity.recv() => continue,
            };
            let frame = group.read_frame().await.unwrap().unwrap();
            let command = crate::decode_command(&frame.payload, path, identity.as_str()).unwrap();
            match command.kind {
                CommandKind::Claim => {
                    lease.lease_epoch += 1;
                    lease.owner = moq_ros_dds::operator_key(&command.operator);
                    lease.rank = command.rank;
                    producer.update(&json!(lease), at(2)).unwrap();
                }
                // The robot never echoes this stop.
                CommandKind::Heartbeat if !kinds.contains(&CommandKind::Estop) => {
                    let sent = commands.control("estop", identity.as_str(), None, None);
                    sent.unwrap();
                }
                _ => {}
            }
            kinds.push(command.kind);
        }
    };
    tokio::select! {
        result = movement => panic!("the movement saw an echo: {result:?}"),
        () = operator => {}
        // Past the movement's duration, when it releases its claim.
        () = tokio::time::sleep(Duration::from_secs(4)) => {}
    }
    use CommandKind::*;
    assert_eq!(kinds, [Claim, Heartbeat, Estop]);
}
