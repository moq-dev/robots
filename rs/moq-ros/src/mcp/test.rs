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
