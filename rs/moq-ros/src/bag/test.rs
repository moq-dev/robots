use super::*;
use hang::catalog::VideoCodec;
use moq_net::{Timescale, Timestamp, frame::Frame, track::Info};

#[test]
fn invalid_limits_and_windows() {
    let args = |rest: &[&str]| parse_args(rest.iter().copied());
    for bytes in ["0", "-1", "1gb", "18446744073709551615GiB"] {
        assert!(
            args(&[
                "up",
                "tcp://localhost",
                "--ring",
                "1m",
                "--ring-bytes",
                bytes
            ])
            .is_err()
        );
    }
    assert!(args(&["up", "tcp://localhost", "--ring-bytes", "1MiB"]).is_err());
    assert!(args(&["up", "tcp://localhost", "--ring", "0s"]).is_err());
    assert!(
        args(&[
            "dump",
            "tcp://localhost",
            "--from",
            "-1s",
            "--to",
            "-2s",
            "--out",
            "file"
        ])
        .is_err()
    );
    assert!(
        args(&[
            "record",
            "tcp://localhost",
            "--store",
            "file:///tmp/run",
            "--retention",
            "0"
        ])
        .is_err()
    );
}

#[tokio::test]
async fn shared_cache_reclaims_idle_history_and_rejects_oversize_edges() {
    let ring = Ring::parse(Some("30s".into()), Some("1MiB".into()))
        .unwrap()
        .unwrap();
    let (origin, budget) = Budget::origin(Some(ring));
    let budget = budget.unwrap();
    let route = origin.route("ros", Default::default()).unwrap();
    let info = Info::default()
        .with_timescale(Timescale::MICRO)
        .with_max_age(ring.age);
    let mut topic = route.broadcast().create_track("t/a", info.clone()).unwrap();
    let mut second = route.broadcast().create_track("lease", info).unwrap();
    assert!(budget.prepare(1024 * 1024 + 1).is_err());
    let payload = vec![1u8; 128 * 1024];
    for n in 0..64 {
        let track = if n == 0 { &mut second } else { &mut topic };
        track
            .write_frame(Frame::new(
                Timestamp::from_micros(n).unwrap(),
                payload.clone(),
            ))
            .unwrap();
        budget.enforce().unwrap();
        assert!(route.broadcast().info().pool.used() <= 1024 * 1024);
    }
    second
        .write_frame(Frame::new(
            Timestamp::from_micros(100).unwrap(),
            vec![0; 1024 * 1024],
        ))
        .unwrap();
    let pool = &route.broadcast().info().pool;
    assert!(pool.pinned() > 1024 * 1024);
    assert!(budget.enforce().is_err());
    assert_eq!(pool.capacity(), Some(0));
    // Even after exhausting the optional history budget, the origin lives.
    second
        .write_frame(Frame::new(
            Timestamp::from_micros(101).unwrap(),
            b"estop".as_slice(),
        ))
        .unwrap();
    let mut reader = route
        .broadcast()
        .consume()
        .track("lease")
        .unwrap()
        .subscribe(None)
        .await
        .unwrap()
        .ordered();
    let mut group = reader.next_group().await.unwrap().unwrap();
    assert_eq!(
        group.read_frame().await.unwrap().unwrap().payload,
        b"estop".as_slice()
    );
}

// Camera history scans headers before opening a timed payload subscription.
#[tokio::test]
async fn untimed_headers_explain_the_relay_requirement() {
    let media = moq_net::broadcast::Info::new().produce();
    let mut video = media.create_track("video", Info::default()).unwrap();
    video
        .write_frame(Frame::new(Timestamp::unscaled(1), b"frame".as_slice()))
        .unwrap();
    let _video = video.finish().unwrap();
    let error = Headers::open(&media.consume(), "video")
        .await
        .err()
        .unwrap();
    assert!(
        error.to_string().contains("relay supporting moq-lite-07"),
        "{error}"
    );
}

#[tokio::test(start_paused = true)]
async fn the_first_reader_gets_even_a_single_tick_opening_group() {
    let ros = moq_net::broadcast::Info::new().produce();
    let mut requests = ros.requests();
    let track = ros.consume().track("t/events").unwrap();
    let reader = || {
        playback(
            &ros,
            vec!["t/events"],
            vec![],
            moq_tokio::origin::spawn().consume(),
        )
    };
    let topic = reader();
    let mut pending = std::pin::pin!(topic.subscription(&track, None));
    assert!(futures_util::poll!(pending.as_mut()).is_pending());
    let request = requests.requested_track().await.unwrap();
    // Another reader starts the clock while this topic waits for TRACK_INFO.
    topic
        .0
        .start
        .set(Anchor {
            epoch: 0,
            before: None,
            at: tokio::time::Instant::now(),
        })
        .unwrap();
    tokio::time::advance(Duration::from_nanos(1)).await;
    let info = Info::default()
        .with_timescale(Timescale::NANO)
        .with_max_age(None);
    let mut events = request.accept(info);
    for ns in [0, 1] {
        let frame = Frame::new(Timestamp::from_nanos(ns).unwrap(), b"event".as_slice());
        events.write_frame(frame).unwrap();
    }
    let _events = events.finish().unwrap();
    let topic_request = pending.await.unwrap();
    // Both camera consumers select the capture before opening the track.
    let camera = reader();
    let start = camera.position().await.unwrap();
    assert_eq!(start, 0);
    tokio::time::advance(Duration::from_nanos(1)).await;
    let camera_request = camera.subscription(&track, Some(start)).await.unwrap();
    for request in [topic_request, camera_request] {
        let mut groups = track.subscribe(request).await.unwrap().ordered();
        assert_eq!(groups.next_group().await.unwrap().unwrap().start, 0);
        assert_eq!(groups.next_group().await.unwrap().unwrap().start, 1);
    }
}

#[tokio::test]
async fn ring_recovers_at_the_next_camera_keyframe() {
    let ring = Ring::parse(Some("30s".into()), Some("16MiB".into()))
        .unwrap()
        .unwrap();
    let (origin, budget) = Budget::origin(Some(ring));
    let budget = budget.unwrap();
    let route = origin.route("ros", Default::default()).unwrap();
    let pool = &route.broadcast().info().pool;
    let target = pool.capacity().unwrap();
    let info = Info::default()
        .with_timescale(Timescale::MICRO)
        .with_max_age(ring.age);
    let mut topic = route.broadcast().create_track("t/a", info.clone()).unwrap();
    let video = route.broadcast().create_track("video", info).unwrap();
    let frame = |us| Frame::new(Timestamp::from_micros(us).unwrap(), vec![0; 64 * 1024]);
    topic.write_frame(frame(0)).unwrap();
    let mut group = video.append_group(frame(0)).unwrap();
    for us in 1..255 {
        group.write_frame(frame(us)).unwrap();
    }

    // The unfinished group cannot be evicted, but its frames are not pinned.
    assert!(pool.used() > target);
    assert!(pool.pinned() <= target);
    budget.enforce().unwrap();
    assert!(pool.used() > target);
    assert_eq!(pool.capacity(), Some(target));

    group.finish().unwrap();
    let _next = video.append_group(frame(255)).unwrap();
    budget.enforce().unwrap();
    assert!(pool.used() <= target);
    assert_eq!(pool.capacity(), Some(target));
}

#[tokio::test]
async fn late_reader_joins_the_shared_playhead_at_the_preceding_snapshot() {
    let b = moq_net::broadcast::Info::new().produce();
    let mut track = b
        .create_track(
            "state",
            Info::default()
                .with_timescale(Timescale::MICRO)
                .with_max_age(None),
        )
        .unwrap();
    for us in [10, 20_000_000, 60_000_000] {
        track
            .write_frame(Frame::new(
                Timestamp::from_micros(us).unwrap(),
                b"snapshot".as_slice(),
            ))
            .unwrap();
    }
    let clock = playback(&b, vec![], vec![], moq_tokio::origin::spawn().consume());
    let late = clock.clone();
    let at = tokio::time::Instant::now() - Duration::from_secs(30);
    clock
        .0
        .start
        .set(Anchor {
            epoch: 0,
            before: None,
            at,
        })
        .unwrap();
    let state = b.consume().track("state").unwrap();
    let mut reader = state
        .subscribe(late.subscription(&state, None).await.unwrap())
        .await
        .unwrap()
        .ordered();
    assert_eq!(
        reader.next_group().await.unwrap().unwrap().start,
        20_000_000
    );
    assert_eq!(
        reader.next_group().await.unwrap().unwrap().start,
        60_000_000
    );
}

fn playback(
    ros: &moq_net::broadcast::Producer,
    volatile: Vec<&str>,
    cameras: Vec<moq_ros_dds::CatalogCamera>,
    origin: moq_net::origin::Consumer,
) -> Playback {
    Playback::new(Sources {
        ros: ros.consume(),
        volatile: volatile.into_iter().map(Into::into).collect(),
        origin,
        cameras,
        rendition: None,
    })
}

const HOUR: u64 = 3_600_000_000;

fn recorded(
    broadcast: &moq_net::broadcast::Producer,
    name: &str,
    times: &[u64],
) -> moq_net::track::Finished {
    let info = Info::default()
        .with_timescale(Timescale::MICRO)
        .with_max_age(None);
    let mut track = broadcast.create_track(name, info).unwrap();
    for us in times {
        track
            .write_frame(Frame::new(
                Timestamp::from_micros(*us).unwrap(),
                b"sample".as_slice(),
            ))
            .unwrap();
    }
    // Readers can find the track only while its last handle lives.
    track.finish().unwrap()
}

// A misplaced epoch is off by an hour, so the upper bound only has to end well
// before that on a loaded host.
const SOON: Duration = Duration::from_secs(60);

#[tokio::test]
async fn an_old_lease_does_not_delay_the_first_sample_or_picture() {
    let ros = moq_net::broadcast::Info::new().produce();
    let _lease = recorded(&ros, "lease", &[1, 4 * HOUR]);
    let origin = moq_tokio::origin::spawn();
    let route = origin
        .route("cam/front.hang", moq_net::origin::RouteOptions::default())
        .unwrap();
    let mut media = route.broadcast().clone();
    let mut catalog = moq_mux::catalog::Producer::<RosCatalogExt>::new(
        &mut media,
        moq_mux::catalog::Config::default()
            .with_catalog(hang::catalog::Catalog::<RosCatalogExt>::default()),
    )
    .unwrap();
    let mut list = catalog.modify(None).unwrap();
    list.video.renditions.insert(
        "video".into(),
        hang::catalog::VideoConfig::new(VideoCodec::VP8),
    );
    list.commit().unwrap();
    catalog.finish().unwrap();
    let _video = recorded(&media, "video", &[2 * HOUR, 2 * HOUR + 40_000]);
    route.announce().unwrap();
    let camera = moq_ros_dds::CatalogCamera {
        name: "front".into(),
        track: "cam/front.hang".into(),
        source_kind: None,
        source: None,
    };
    let _empty = recorded(&ros, "t/idle", &[]);
    let _scan = recorded(&ros, "t/scan", &[2 * HOUR + 500_000, 2 * HOUR + 10_000_000]);

    let start = |volatile, cameras| playback(&ros, volatile, cameras, origin.consume());
    for (clock, first, epoch) in [
        // Telemetry alone, then a camera that started half a second before it.
        (
            start(vec!["t/idle", "t/scan"], vec![]),
            2 * HOUR + 500_000,
            2 * HOUR + 500_000,
        ),
        (
            start(vec!["t/idle", "t/scan"], vec![camera]),
            2 * HOUR + 500_000,
            2 * HOUR,
        ),
        // Nothing but state still plays from the first lease.
        (start(vec!["t/idle"], vec![]), 1, 1),
    ] {
        clock
            .pace(Timestamp::from_micros(epoch).unwrap())
            .await
            .unwrap();
        let anchor = clock.anchor().await.unwrap();
        assert_eq!(anchor.epoch, epoch * 1000);
        assert!(anchor.at.elapsed() < SOON);
        // Older state is due at once, later samples keep their spacing.
        clock
            .pace(Timestamp::from_micros(1).unwrap())
            .await
            .unwrap();
        assert!(anchor.at.elapsed() < SOON);
        clock
            .pace(Timestamp::from_micros(first).unwrap())
            .await
            .unwrap();
        let elapsed = anchor.at.elapsed();
        let expected = Duration::from_micros(first - epoch);
        assert!(elapsed >= expected && elapsed < expected + SOON);
    }
}

/// Decode `pictures` in recorded milliseconds, `decode` and `convert` ms each,
/// and return the pictures converted with the playhead they were shown at.
fn shown(pictures: &[u64], joined: u64, decode: u64, convert: u64) -> Vec<(u64, u64)> {
    let ms = |ms| Timestamp::from_millis(ms).unwrap();
    let mut now = joined;
    let mut current = Current::new(now * 1_000_000);
    let mut shown = vec![];
    let mut show = |picture: u64, now: &mut u64| {
        *now = picture.max(*now);
        shown.push((picture, *now));
        *now += convert;
        *now * 1_000_000
    };
    for picture in pictures {
        now += decode;
        if let Some(picture) = current.push(ms(*picture), *picture).unwrap() {
            let at = show(picture, &mut now);
            current.shown(at);
        }
    }
    if let Some(picture) = current.finish() {
        show(picture, &mut now);
    }
    assert!(current.finish().is_none());
    shown
}

#[test]
fn late_decoded_reader_converts_only_current_pictures() {
    let pictures: Vec<u64> = (0..1000).map(|n| n * 40).collect();
    // The first reader sees every picture, even with the playhead just past
    // the first one when the decoder opens.
    let all = shown(&pictures, 1, 0, 1);
    assert!(all.iter().map(|(picture, _)| picture).eq(&pictures));

    // A reader joining 30 s in starts at the picture covering the playhead.
    let late = shown(&pictures, 30_010, 0, 1);
    assert!(late.iter().map(|(p, _)| p).eq(&pictures[750..]));
    // Decoding the backlog takes time. Once caught up, every picture is on time.
    let late = shown(&pictures, 30_010, 4, 10);
    assert!(late.len() < 250, "{}", late.len());
    assert!(
        late.iter()
            .rev()
            .take(50)
            .all(|(picture, at)| picture == at)
    );

    // A reader joining after the end still gets the final picture.
    assert_eq!(shown(&pictures, 100_000, 0, 1), [(39_960, 100_000)]);
    // A decoder slower than real time falls behind without going dark.
    let slow = shown(&pictures, 30_010, 60, 10);
    assert!(slow.len() > 1 && slow.windows(2).all(|pair| pair[0].0 < pair[1].0));
    assert_eq!(slow.last().unwrap().0, 39_960);
}

#[tokio::test]
async fn leftovers_from_before_the_recording_do_not_delay_playback() {
    let ros = moq_net::broadcast::Info::new().produce();
    const SECOND: u64 = 1_000_000;
    let _tracks = [
        recorded(&ros, "lease", &[1]),
        // Live tracks keep their newest group, and retention its object.
        recorded(&ros, "t/goal", &[HOUR]),
        recorded(&ros, "t/pose", &[HOUR + 15 * SECOND]),
        recorded(&ros, "t/object", &[2 * HOUR, 2 * HOUR + SECOND, 7 * HOUR]),
        recorded(&ros, "t/scan", &[6 * HOUR, 6 * HOUR + 5 * SECOND]),
        recorded(&ros, "t/sparse", &[HOUR, 2 * HOUR, 3 * HOUR]),
    ];
    for (volatile, epoch) in [
        (vec!["t/goal", "t/object", "t/scan"], 6 * HOUR),
        // Idle topics stopped seconds apart, which is not activity either.
        (vec!["t/goal", "t/pose", "t/scan"], 6 * HOUR),
        // A lone sample is the whole recording.
        (vec!["t/goal"], HOUR),
        // Only the first of a sparse topic can be a leftover.
        (vec!["t/sparse"], 2 * HOUR),
        (vec!["t/goal", "t/sparse"], 2 * HOUR),
    ] {
        let clock = playback(&ros, volatile, vec![], moq_tokio::origin::spawn().consume());
        assert_eq!(clock.anchor().await.unwrap().epoch, epoch * 1000);
    }
}

#[tokio::test]
async fn a_reader_present_from_the_start_gets_the_samples_before_a_silence() {
    let ros = moq_net::broadcast::Info::new().produce();
    let _tracks = [
        recorded(&ros, "t/door", &[HOUR, 2 * HOUR]),
        recorded(&ros, "t/map", &[HOUR, 2 * HOUR]),
    ];
    let clock = playback(
        &ros,
        vec!["t/door"],
        vec![],
        moq_tokio::origin::spawn().consume(),
    );
    let consumer = ros.consume();
    for (name, expected) in [
        ("t/door", vec![HOUR, 2 * HOUR]),
        // A latched topic only needs its state at the playhead.
        ("t/map", vec![2 * HOUR]),
    ] {
        let track = consumer.track(name).unwrap();
        let subscription = clock.subscription(&track, None).await.unwrap();
        let mut groups = track.subscribe(subscription).await.unwrap().ordered();
        let mut times = vec![];
        while let Some(mut group) = groups.next_group().await.unwrap() {
            while let Some(frame) = group.read_frame().await.unwrap() {
                clock.pace(frame.timestamp).await.unwrap();
                times.push(frame.timestamp.as_micros().unwrap() as u64);
            }
        }
        assert_eq!(times, expected, "{name}");
    }
    assert!(clock.anchor().await.unwrap().at.elapsed() < SOON);
}

#[tokio::test]
async fn a_reader_joining_shortly_after_the_start_does_not_rewind() {
    const SECOND: u64 = 1_000_000;
    let ros = moq_net::broadcast::Info::new().produce();
    let mut times = vec![0];
    times.extend((100..120).map(|n| n * SECOND));
    let _scan = recorded(&ros, "t/scan", &times);
    let track = ros.consume().track("t/scan").unwrap();
    // Another reader started playback a second ago, with and without a silence.
    for before in [Some((0, 0)), None] {
        let clock = playback(
            &ros,
            vec!["t/scan"],
            vec![],
            moq_tokio::origin::spawn().consume(),
        );
        let at = tokio::time::Instant::now() - Duration::from_secs(1);
        let epoch = 100 * SECOND * 1000;
        clock.0.start.set(Anchor { epoch, before, at }).unwrap();
        let subscription = clock.subscription(&track, None).await.unwrap();
        let mut groups = track.subscribe(subscription).await.unwrap().ordered();
        let mut next = async || {
            let mut group = groups.next_group().await.unwrap().unwrap();
            let frame = group.read_frame().await.unwrap().unwrap();
            frame.timestamp.as_micros().unwrap() as u64
        };
        if before.is_some() {
            assert_eq!(next().await, 0);
        }
        assert!(next().await >= 101 * SECOND);
    }
}

#[tokio::test]
async fn camera_history_charges_repeated_frame_ids() {
    let mut media = moq_net::broadcast::Info::new().produce();
    let mut catalog = moq_mux::catalog::Producer::<RosCatalogExt>::new(
        &mut media,
        moq_mux::catalog::Config::default()
            .with_catalog(hang::catalog::Catalog::<RosCatalogExt>::default()),
    )
    .unwrap();
    let names: Vec<String> = (0..5).map(|n| format!("{n}.avc3")).collect();
    for name in &names {
        let mut list = catalog.modify(None).unwrap();
        list.ext.ros = Some(RosMediaMetadata {
            frame_id: "f".repeat(MAX_CATALOG_BYTES / 4),
        });
        list.video.renditions.clear();
        list.video.renditions.insert(
            name.clone(),
            hang::catalog::VideoConfig::new(VideoCodec::VP8),
        );
        list.commit().unwrap();
    }
    let _tracks: Vec<_> = names
        .iter()
        .map(|name| recorded(&media, name, &[1]))
        .collect();
    let consumer = media.consume();
    catalog.finish().unwrap();
    let camera = moq_ros_dds::CatalogCamera {
        name: "front".into(),
        track: "cam/front.hang".into(),
        source_kind: None,
        source: None,
    };
    let error = camera_tracks(&consumer, &camera, None).await.err().unwrap();
    assert!(
        error.to_string().contains("exceeds the catalog limit"),
        "{error}"
    );
}

#[tokio::test]
async fn recorded_cameras_keep_the_tracks_of_every_capture() {
    let mut media = moq_net::broadcast::Info::new().produce();
    let mut catalog = moq_mux::catalog::Producer::<RosCatalogExt>::new(
        &mut media,
        moq_mux::catalog::Config::default()
            .with_catalog(hang::catalog::Catalog::<RosCatalogExt>::default()),
    )
    .unwrap();
    // The camera fails for good after its second capture.
    for listed in [
        &["0.avc3", "video/sd"][..],
        &[],
        &["1.avc3", "video/sd-1"],
        &[],
    ] {
        let mut list = catalog.modify(None).unwrap();
        list.video.renditions.clear();
        for name in listed {
            list.video.renditions.insert(
                (*name).into(),
                hang::catalog::VideoConfig::new(VideoCodec::VP8),
            );
        }
        list.commit().unwrap();
    }
    let _tracks = [
        recorded(&media, "1.avc3", &[50, 60]),
        recorded(&media, "0.avc3", &[10, 20]),
        recorded(&media, "video/sd", &[11]),
        recorded(&media, "video/sd-1", &[]),
    ];
    let consumer = media.consume();
    catalog.finish().unwrap();
    let camera = moq_ros_dds::CatalogCamera {
        name: "front".into(),
        track: "cam/front.hang".into(),
        source_kind: None,
        source: None,
    };
    for (rendition, expected) in [
        (None, vec![(10_000, "0.avc3"), (50_000, "1.avc3")]),
        // A track that never stored a frame has nothing to play.
        (Some("sd"), vec![(11_000, "video/sd")]),
    ] {
        let tracks = camera_tracks(&consumer, &camera, rendition).await.unwrap();
        let tracks: Vec<_> = tracks
            .iter()
            .map(|(start, track)| (*start, track.name.as_str()))
            .collect();
        assert_eq!(tracks, expected);
    }
}

#[tokio::test]
async fn live_edges_filling_the_ring_do_not_freeze_topics() {
    let ring = Ring::parse(Some("30s".into()), Some("1MiB".into()))
        .unwrap()
        .unwrap();
    let (origin, budget) = Budget::origin(Some(ring));
    let budget = budget.unwrap();
    let route = origin.route("ros", Default::default()).unwrap();
    let info = Info::default()
        .with_timescale(Timescale::MICRO)
        .with_max_age(ring.age);
    let mut clouds: Vec<_> = (0..4)
        .map(|n| {
            route
                .broadcast()
                .create_track(format!("t/{n}"), info.clone())
                .unwrap()
        })
        .collect();
    // Four live edges of 240 KiB leave no room for a fifth sample beside them.
    let payload = vec![1u8; 240 * 1024];
    for round in 0..3 {
        for cloud in &mut clouds {
            budget.prepare(payload.len() as u64).unwrap();
            cloud
                .write_frame(Frame::new(
                    Timestamp::from_micros(round).unwrap(),
                    payload.clone(),
                ))
                .unwrap();
            budget.enforce().unwrap();
        }
    }
}

#[tokio::test]
async fn ring_follows_primary_tracks_without_demanding_scales() {
    let broadcast = moq_net::broadcast::Info::new().produce();
    let _catalog = broadcast
        .create_track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME, None)
        .unwrap();
    let mut workers = tokio::task::JoinSet::new();
    ring::watch(&mut workers, broadcast.consume())
        .await
        .unwrap();
    for generation in ["", "-1"] {
        let sd = broadcast
            .create_track(format!("video/sd{generation}"), None)
            .unwrap();
        let hd = broadcast
            .create_track(format!("video/hd{generation}"), None)
            .unwrap();
        let primary = broadcast
            .create_track(format!("0{generation}.avc3"), None)
            .unwrap();
        let mut demand = primary.demand();
        while !demand.wanted_changed().await.unwrap() {}
        assert!(!sd.demand().wanted());
        assert!(!hd.demand().wanted());
        let _finished = primary.finish().unwrap();
    }
}
