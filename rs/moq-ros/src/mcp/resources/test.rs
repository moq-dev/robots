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
        schemas: crate::schema_store::SchemaStore::new(),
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
