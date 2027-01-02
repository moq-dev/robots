use super::*;

#[test]
fn dimensions_and_frame_limits_are_inclusive() {
    assert!(dimensions(4096, 4096).is_ok());
    for (w, h) in [(4097, 4096), (0, 1), (1, 0), (u32::MAX, u32::MAX)] {
        assert!(dimensions(w, h).is_err());
    }
    let mut frames = MAX_FRAMES;
    for _ in 0..MAX_FRAMES {
        charge(&mut frames, 1).unwrap();
    }
    assert!(charge(&mut frames, 1).is_err());
}

#[tokio::test(start_paused = true)]
async fn strip_charges_padded_bytes_and_stops_on_cancel_or_expiry() {
    let capture = Capture {
        cancel: CancellationToken::new(),
        deadline: Instant::now() + crate::MAX_DDS_RPC_WAIT,
    };
    let image = image::DynamicImage::new_rgb8(32, 32);
    for format in [image::ImageFormat::Png, image::ImageFormat::Jpeg] {
        let mut original = std::io::Cursor::new(vec![]);
        image.write_to(&mut original, format).unwrap();
        let expected = base64::engine::general_purpose::STANDARD.encode(original.into_inner());
        let mut budget = expected.len() * 2 - 1;
        assert_eq!(
            capture.encode(&image, format, &mut budget).unwrap(),
            expected
        );
        assert_eq!(budget, expected.len() - 1);
        assert!(capture.encode(&image, format, &mut budget).is_err());
    }
    capture.check().unwrap();
    capture.cancel.cancel();
    assert!(capture.check().is_err());
    let active = Capture {
        cancel: CancellationToken::new(),
        deadline: capture.deadline,
    };
    tokio::time::advance(crate::MAX_DDS_RPC_WAIT).await;
    assert!(active.check().is_err());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn live_camera_snapshot_opens_exactly_one_video_subscription() {
    use std::sync::atomic::{AtomicUsize, Ordering};
    // Produce one real 32x32 VP8 keyframe packet + catalog config using RawVideoProducer.
    let tmp = moq_net::broadcast::Info::new().produce();
    let mut tmp_broadcast = tmp.clone();
    let tmp_catalog = moq_mux::catalog::Producer::<crate::RosCatalogExt>::new(
        &mut tmp_broadcast,
        moq_mux::catalog::Config::default()
            .with_catalog(hang::catalog::Catalog::<crate::RosCatalogExt>::default()),
    )
    .unwrap();
    let mut encoder = crate::media::RawVideoProducer::new(
        &tmp,
        tmp_catalog,
        "video".into(),
        moq_video::Size {
            width: 32,
            height: 32,
        },
        moq_video::FrameRate::new(30, 1).unwrap(),
        moq_video::encode::Codec::H264,
        moq_net::bandwidth::Allocator::unlimited(),
    )
    .await
    .unwrap();
    let tmp_consumer = tmp.consume();
    let mut sub = tmp_consumer
        .track("video")
        .unwrap()
        .subscribe(None)
        .await
        .unwrap()
        .ordered();
    let image = crate::media::RawImageFrame {
        timestamp_micros: 1000,
        width: 32,
        height: 32,
        step: 32 * 3,
        encoding: "rgb8".into(),
        data: vec![128; 32 * 32 * 3].into(),
    };
    assert!(encoder.write(image).await.unwrap());
    let mut group = sub.next_group().await.unwrap().unwrap();
    let frame = group.read_frame().await.unwrap().unwrap();
    let encoded_bytes = frame.payload;
    let encoded_ts = frame.timestamp;
    let tmp_cat = tmp_consumer
        .track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME)
        .unwrap()
        .subscribe(None)
        .await
        .unwrap()
        .ordered()
        .next_group()
        .await
        .unwrap()
        .unwrap()
        .read_frame()
        .await
        .unwrap()
        .unwrap()
        .payload;
    let parsed_cat: hang::catalog::Catalog<crate::RosCatalogExt> =
        serde_json::from_slice(&tmp_cat).unwrap();
    let video_config = parsed_cat.video.renditions["video"].clone();
    drop(sub);
    encoder.finish().await.unwrap();

    // Serve ROS + camera broadcasts on a local origin and count every "video" track subscription.
    let origin = moq_tokio::origin::spawn();
    let identity = moq_net::Identity::random();
    let ros_route = origin
        .route(
            "ros",
            origin::RouteOptions::default().with_identity(identity.clone(), 0),
        )
        .unwrap();
    let info = track::Info::default().with_timescale(moq_net::Timescale::MICRO);
    let mut catalogs = crate::snapshot_producer(
        ros_route
            .broadcast()
            .create_track("catalog", info.clone())
            .unwrap(),
    );
    let cam_path = crate::media_route_path("/front").unwrap();
    let mut doc: Value = serde_json::from_str(include_str!(
        "../../../../../../tests/fixtures/ros_catalog/valid.json"
    ))
    .unwrap();
    doc["cameras"] = json!([{"name":"/front","track":cam_path,"source_kind":"device"}]);
    catalogs
        .update(&doc, moq_net::Timestamp::from_micros(1).unwrap())
        .unwrap();

    let cam_route = origin
        .route(
            cam_path,
            origin::RouteOptions::default().with_identity(identity, 0),
        )
        .unwrap();
    let mut cam_broadcast = cam_route.broadcast().clone();
    let mut cam_catalog = moq_mux::catalog::Producer::<crate::RosCatalogExt>::new(
        &mut cam_broadcast,
        moq_mux::catalog::Config::default()
            .with_catalog(hang::catalog::Catalog::<crate::RosCatalogExt>::default()),
    )
    .unwrap();
    {
        let mut guard = cam_catalog.modify(None).unwrap();
        guard.video.renditions.insert("video".into(), video_config);
        guard.commit().unwrap();
    }
    let mut requests = cam_route.broadcast().requests();
    let subscriptions = Arc::new(AtomicUsize::new(0));
    let sub_count = subscriptions.clone();
    let server = tokio::spawn(async move {
        while let Ok(request) = requests.requested_track().await {
            if request.name() == "video" {
                let n = sub_count.fetch_add(1, Ordering::SeqCst) + 1;
                let mut track = request.accept(info.clone());
                track
                    .write_frame(moq_net::frame::Frame::new(
                        encoded_ts,
                        encoded_bytes.clone(),
                    ))
                    .unwrap();
                // Finish and drop the track handle so it leaves the broadcast listing while
                // the already-attached subscriber still reads the cached frame. A second
                // subscribe() call then hits requested_track() again and increments sub_count.
                let _ = track.finish();
                if n > 1 {
                    break;
                }
            }
        }
    });

    let robot = Robot {
        prefix: String::new(),
        ros: origin.consume().request("ros", None).await.unwrap(),
        remote: origin.consume(),
    };
    let (output, _) = robot
        .pictures(
            &json!({"camera": "/front"}),
            &Window::new(&json!({})).unwrap(),
            true,
        )
        .await
        .unwrap();
    server.abort();
    assert_eq!(output.images.len(), 1);
    assert_eq!(
        subscriptions.load(Ordering::SeqCst),
        1,
        "live camera_snapshot must open exactly one video track subscription"
    );
}

#[tokio::test]
async fn a_live_picture_survives_a_newer_one_while_it_arrives() {
    let mut broadcast = moq_net::broadcast::Info::new().produce();
    let consumer = broadcast.consume();
    let mut catalog = moq_mux::catalog::Producer::<crate::RosCatalogExt>::new(
        &mut broadcast,
        moq_mux::catalog::Config::default()
            .with_catalog(hang::catalog::Catalog::<crate::RosCatalogExt>::default()),
    )
    .unwrap();
    let config = hang::catalog::VideoConfig::new(hang::catalog::VideoCodec::VP8);
    let mut guard = catalog.modify(None).unwrap();
    guard.video.renditions = [("video".to_owned(), config)].into();
    guard.commit().unwrap();
    let info = track::Info::default()
        .with_timescale(moq_net::Timescale::MICRO)
        .with_max_age(hang::container::MAX_AGE);
    let mut track = broadcast.create_track("video", info).unwrap();
    let source = moq_ros_dds::CatalogCamera {
        name: "/front".into(),
        track: "cam".into(),
        source_kind: Some("device".into()),
        source: None,
    };
    let (_, subscriber) = live_track(&consumer, &source).await.unwrap();
    let mut reader = subscriber.ordered();

    let at = |n| moq_net::Timestamp::from_micros(n).unwrap();
    let first = moq_net::frame::Info {
        timestamp: at(1),
        size: 8,
    };
    let mut first = track.append_frame(first).unwrap();
    first.write(vec![1; 4]).unwrap();
    let mut group = reader.next_group().await.unwrap().unwrap();
    let mut picture = group.next_frame().await.unwrap().unwrap();
    // At 30 fps, several pictures can start while a slow link brings this one.
    for n in 1..=8 {
        let newer = moq_net::frame::Frame::new(at(n * 33_000), vec![2; 8]);
        track.write_frame(newer).unwrap();
    }
    let read = picture.read_all();
    tokio::pin!(read);
    assert!(futures_util::poll!(&mut read).is_pending());
    first.write(vec![1; 4]).unwrap();
    first.finish().unwrap().finish().unwrap();
    assert_eq!(read.await.unwrap(), vec![1; 8]);
}
