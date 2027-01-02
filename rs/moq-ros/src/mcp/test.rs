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
    let subscribed = resources::subscribe_camera(&consumer, &source, selection);
    let limit = std::time::Duration::from_secs(10);
    let (selected, ..) = tokio::time::timeout(limit, subscribed)
        .await
        .unwrap()
        .unwrap();
    assert_eq!(selected.name, "video.g2");
}

pub(super) fn bridge() -> Arc<Bridge> {
    let options = Options::parse(
        RelayUrl::parse("tcp://localhost/bot").unwrap(),
        ["--allow-teleop", "--command-path", ".ros/cmd/rank-1/agent"]
            .into_iter()
            .map(str::to_owned),
    )
    .unwrap();
    let outbound = moq_tokio::origin::spawn();
    // These tests serve local routes, so drop the dial before it runs.
    let monitor = moq_tokio::connect::Config::default()
        .init(Default::default())
        .unwrap()
        .connect(url::Url::parse(options.url.as_str()).unwrap())
        .monitor();
    Arc::new(Bridge {
        monitor,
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
    })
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

#[test]
fn unix_url_command_path_uses_path_query_not_socket_path() {
    let url = crate::RelayUrl::parse("unix:///run/kixel/relay.sock?path=/bot").unwrap();
    let ok = Options::parse(
        url.clone(),
        [
            "--allow-teleop",
            "--command-path",
            "bot/.ros/cmd/rank-1/agent",
        ]
        .into_iter()
        .map(str::to_owned),
    )
    .expect("unix ?path=/bot prefix should validate");
    assert_eq!(
        ok.command.as_ref().unwrap().path.as_str(),
        ".ros/cmd/rank-1/agent"
    );

    let err = Options::parse(
        url,
        [
            "--allow-teleop",
            "--command-path",
            "run/kixel/relay.sock/.ros/cmd/rank-1/agent",
        ]
        .into_iter()
        .map(str::to_owned),
    )
    .unwrap_err();
    assert!(
        err.to_string().contains("command path outside robot URL"),
        "unexpected error: {err}"
    );
}
