use super::*;
use moq_net::{Timescale, Timestamp};

#[tokio::test]
async fn watch_waits_for_topic_discovery_only_on_rebind() {
    let origin = moq_tokio::origin::spawn();
    let route = origin.route("ros", Default::default()).unwrap();
    let robot = || Robot {
        remote: origin.consume(),
        prefix: String::new(),
        ros: route.broadcast().consume(),
    };
    let info = track::Info::default().with_timescale(Timescale::MICRO);
    let mut catalogs = crate::snapshot_producer(
        route
            .broadcast()
            .create_track("catalog", info.clone())
            .unwrap(),
    );
    let mut doc: Value = serde_json::from_str(include_str!(
        "../../../../../tests/fixtures/ros_catalog/valid.json"
    ))
    .unwrap();
    let topics = doc["topics"].take();
    doc["topics"] = json!([]);
    catalogs
        .update(&doc, Timestamp::from_micros(1).unwrap())
        .unwrap();
    let args = json!({"topic":"/chatter"});
    assert!(
        robot()
            .subscribe("topic_sample", &args, false)
            .await
            .is_err()
    );

    let watch = robot().subscribe("topic_sample", &args, true);
    tokio::pin!(watch);
    assert!(futures_util::poll!(&mut watch).is_pending());
    let topic = route
        .broadcast()
        .create_track("t/%2Fchatter", info)
        .unwrap();
    doc["topics"] = topics;
    catalogs
        .update(&doc, Timestamp::from_micros(2).unwrap())
        .unwrap();
    let _watch = watch.await.unwrap();
    assert!(topic.demand().wanted());
}

#[tokio::test]
async fn a_lazy_topic_retries_only_missing_tracks() {
    use moq_net::{Error, StreamError};
    let ros = broadcast::Info::new().produce();
    let mut requests = ros.requests();
    let consumer = ros.consume();
    let watch = subscribe_topic(&consumer, "topic");
    tokio::pin!(watch);
    assert!(futures_util::poll!(&mut watch).is_pending());
    let request = requests.requested_track().await.unwrap();
    request.reject(Error::Stream(StreamError::NotFound));
    assert!(futures_util::poll!(&mut watch).is_pending());
    let topic = ros.create_track("topic", None).unwrap();
    let _subscriber = watch.await.unwrap();
    assert!(topic.demand().wanted());

    let denied = subscribe_topic(&consumer, "private");
    tokio::pin!(denied);
    assert!(futures_util::poll!(&mut denied).is_pending());
    let request = requests.requested_track().await.unwrap();
    request.reject(Error::Stream(StreamError::Unauthorized));
    assert!(matches!(
        futures_util::poll!(&mut denied),
        std::task::Poll::Ready(Err(Error::Stream(StreamError::Unauthorized)))
    ));
}

#[tokio::test]
async fn per_session_subscription_cap_isolates_sessions() {
    let (bridge, _dial) = crate::mcp::test::dialing_bridge();
    let route = bridge.outbound.route("ros", Default::default()).unwrap();
    let info = track::Info::default().with_timescale(Timescale::MICRO);
    let mut catalogs = crate::snapshot_producer(
        route
            .broadcast()
            .create_track("catalog", info.clone())
            .unwrap(),
    );
    let mut doc: Value = serde_json::from_str(include_str!(
        "../../../../../tests/fixtures/ros_catalog/valid.json"
    ))
    .unwrap();
    let template = doc["topics"][0].clone();
    let mut topics = Vec::new();
    let mut _tracks = Vec::new();
    for i in 0..34 {
        let name = format!("/t{i}");
        let mut t = template.clone();
        t["name"] = json!(name);
        topics.push(t);
        _tracks.push(
            route
                .broadcast()
                .create_track(crate::topic_track_name(&name), info.clone())
                .unwrap(),
        );
    }
    doc["topics"] = json!(topics);
    catalogs
        .update(&doc, Timestamp::from_micros(1).unwrap())
        .unwrap();

    let (session_a, _rx_a) = Session::new(bridge.clone(), crate::mcp::PER_SESSION);
    let (session_b, _rx_b) = Session::new(bridge.clone(), crate::mcp::PER_SESSION);
    // Subscribing again to the same resource takes no second slot.
    for i in (0..32).chain([0]) {
        let uri = format!("ros://robot/topic/%2Ft{i}");
        session_a
            .resource("resources/subscribe", &json!({"uri": uri}))
            .await
            .unwrap();
    }
    // Session A hits its per-session cap of 32 and cannot exhaust global capacity for Session B.
    let err = session_a
        .resource(
            "resources/subscribe",
            &json!({"uri": "ros://robot/topic/%2Ft32"}),
        )
        .await
        .unwrap_err();
    assert!(
        err.to_string().contains("session subscription limit"),
        "expected per-session subscription limit error, got: {err}"
    );
    // Session B can still subscribe independently.
    session_b
        .resource(
            "resources/subscribe",
            &json!({"uri": "ros://robot/topic/%2Ft32"}),
        )
        .await
        .unwrap();
    // Unsubscribing one slot in Session A immediately frees capacity for a new subscription.
    session_a
        .resource(
            "resources/unsubscribe",
            &json!({"uri": "ros://robot/topic/%2Ft0"}),
        )
        .await
        .unwrap();
    session_a
        .resource(
            "resources/subscribe",
            &json!({"uri": "ros://robot/topic/%2Ft33"}),
        )
        .await
        .unwrap();
    session_a.close();
    session_b.close();
}

#[tokio::test]
async fn a_sample_counts_an_undecodable_frame_without_reading_it() {
    let info = track::Info::default().with_timescale(Timescale::MICRO);
    sample_oversized(info, |topic, at, size| {
        // Declare a frame without ever writing its body, so reading it would hang.
        let frame = moq_net::frame::Info {
            timestamp: at,
            size: size as u64,
        };
        Some(topic.append_frame(frame).unwrap())
    })
    .await;
}

/// moq-net inflates a whole frame of at most 32 MiB before it reports the size.
#[tokio::test]
async fn a_sample_counts_an_undecodable_compressed_frame() {
    let info = track::Info::default()
        .with_timescale(Timescale::MICRO)
        .with_compression(track::Compression::Deflate);
    sample_oversized(info, |topic, at, size| {
        let frame = moq_net::frame::Frame::new(at, vec![0; size]);
        topic.write_frame(frame).unwrap();
        None
    })
    .await;
}

async fn sample_oversized(
    topic_info: track::Info,
    write: impl FnOnce(&mut track::Producer, Timestamp, usize) -> Option<moq_net::frame::Producer>,
) {
    let origin = moq_tokio::origin::spawn();
    let identity = moq_net::Identity::random();
    let route = origin
        .route(
            "ros",
            origin::RouteOptions::default().with_identity(identity.clone(), 0),
        )
        .unwrap();
    let info = track::Info::default().with_timescale(Timescale::MICRO);
    let mut catalogs = crate::snapshot_producer(
        route
            .broadcast()
            .create_track("catalog", info.clone())
            .unwrap(),
    );
    let doc: Value = serde_json::from_str(
        &include_str!("../../../../../tests/fixtures/ros_catalog/valid.json").replace(
            "RIHS01_0000000000000000000000000000000000000000000000000000000000000000",
            "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18",
        ),
    )
    .unwrap();
    catalogs
        .update(&doc, Timestamp::from_micros(1).unwrap())
        .unwrap();
    let mut leases = crate::snapshot_producer(
        route
            .broadcast()
            .create_track("lease", info.clone())
            .unwrap(),
    );
    let lease = crate::rpc_lease_snapshot(
        moq_ros_dds::LiveCommandBridge::new(Default::default()).lease(),
        identity.as_str(),
    );
    leases
        .update(&json!(lease), Timestamp::from_micros(1).unwrap())
        .unwrap();
    let mut topic = route
        .broadcast()
        .create_track("t/%2Fchatter", topic_info)
        .unwrap();
    let _pending = write(
        &mut topic,
        Timestamp::from_micros(2).unwrap(),
        moq_ros_rattle::MAX_DECODE_BYTES + 1,
    );
    let robot = Robot {
        remote: origin.consume(),
        prefix: String::new(),
        ros: origin.consume().request("ros", None).await.unwrap(),
    };
    let output = robot
        .read("topic_sample", &json!({"topic": "/chatter"}))
        .await
        .unwrap()
        .data;
    assert_eq!(output["samples"], json!([]));
    assert_eq!(output["omitted_frames"], 1);
    assert_eq!(output["truncated"], true);
}

#[tokio::test]
async fn subscribing_again_restarts_a_watch_whose_track_ended() {
    let (bridge, _dial) = crate::mcp::test::dialing_bridge();
    let route = bridge.outbound.route("ros", Default::default()).unwrap();
    let info = track::Info::default().with_timescale(Timescale::MICRO);
    let mut catalogs = crate::snapshot_producer(
        route
            .broadcast()
            .create_track("catalog", info.clone())
            .unwrap(),
    );
    let doc: Value = serde_json::from_str(include_str!(
        "../../../../../tests/fixtures/ros_catalog/valid.json"
    ))
    .unwrap();
    catalogs
        .update(&doc, Timestamp::from_micros(1).unwrap())
        .unwrap();
    let track = || {
        let name = crate::topic_track_name("/chatter");
        route.broadcast().create_track(name, info.clone()).unwrap()
    };
    // One slot is enough, since the second subscribe takes over the first's.
    let (session, mut events) = Session::new(bridge.clone(), 1);
    let params = json!({"uri": "ros://robot/topic/%2Fchatter"});
    let subscribe = || session.resource("resources/subscribe", &params);

    let first = track();
    subscribe().await.unwrap();
    drop(first);
    let mut second = track();
    subscribe().await.unwrap();
    let frame = moq_net::frame::Frame::new(Timestamp::from_micros(3).unwrap(), vec![0; 8]);
    second.write_frame(frame).unwrap();
    let event = tokio::time::timeout(Duration::from_secs(5), events.recv())
        .await
        .expect("the watch is still dead")
        .unwrap();
    assert_eq!(event["params"], params);
    session.close();
}
