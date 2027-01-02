use super::mcap::Export;
use super::*;
use futures_util::future::try_join_all;
use moq_net::{Timescale, frame::Frame};

#[tokio::test]
async fn exact_subgroup_nanosecond_windows() {
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let b = broadcast::Info::new().produce();
    let track = b
        .create_track(
            "t/test",
            track::Info::default()
                .with_timescale(Timescale::NANO)
                .with_max_age(None),
        )
        .unwrap();
    let sample = |ts| Frame::new(Timestamp::from_nanos(ts).unwrap(), b"test".as_slice());
    let mut first = track.append_group(sample(12)).unwrap();
    first.write_frame(sample(14)).unwrap();
    first.finish().unwrap();
    let mut latest = track.append_group(sample(20)).unwrap();
    latest.write_frame(sample(21)).unwrap();
    latest.write_frame(sample(30)).unwrap();

    // The last group stays open, as a lease or a paused camera does.
    for (from, to) in [
        (0, 31),
        (12, 14),
        (13, 21),
        (14, 20),
        (15, 19),
        (20, 21),
        (21, 30),
        (31, 40),
    ] {
        let window = Window {
            budget: &budget,
            edge_wait: cli::BASELINE_WAIT,
            backlog: None,
            origin: 100,
            range: Some((100 + from, 100 + to)),
        };
        let mut times = vec![];
        window
            .read(
                &b.consume(),
                "t/test",
                4,
                sync_receive(|_, frame| {
                    let ns = window.stamp(frame.timestamp)?;
                    if window.includes(ns) {
                        times.push(ns);
                    }
                    Ok(())
                }),
            )
            .await
            .unwrap();
        let expected = [112, 114, 120, 121, 130]
            .into_iter()
            .filter(|n| (100 + from..=100 + to).contains(n))
            .collect::<Vec<_>>();
        assert_eq!(times, expected);
    }
    let all = Window {
        budget: &budget,
        edge_wait: cli::BASELINE_WAIT,
        backlog: None,
        origin: 0,
        range: Some((0, 30)),
    };
    assert!(
        all.read(
            &b.consume(),
            "t/test",
            3,
            sync_receive(|_, _| panic!("oversize frame delivered")),
        )
        .await
        .is_err()
    );
}

#[tokio::test]
async fn state_includes_only_the_predecessor_before_the_requested_window() {
    let b = broadcast::Info::new().produce();
    let mut track = b
        .create_track(
            "lease",
            track::Info::default()
                .with_timescale(Timescale::NANO)
                .with_max_age(None),
        )
        .unwrap();
    for ts in [1, 12, 20, 24, 45] {
        track
            .write_frame(Frame::new(
                Timestamp::from_nanos(ts).unwrap(),
                b"test".as_slice(),
            ))
            .unwrap();
    }
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let window = Window {
        budget: &budget,
        edge_wait: cli::BASELINE_WAIT,
        backlog: None,
        origin: 0,
        range: Some((18, 25)),
    };
    let mut state = vec![];
    let mut samples = vec![];
    window
        .read(
            &b.consume(),
            "lease",
            4,
            sync_receive(|_, frame| {
                let ns = window.stamp(frame.timestamp)?;
                if window.state(ns) {
                    state.push(ns);
                }
                if window.includes(ns) {
                    samples.push(ns);
                }
                Ok(())
            }),
        )
        .await
        .unwrap();
    assert_eq!(state, [12, 20, 24]);
    assert_eq!(samples, [20, 24]);
}

#[tokio::test]
async fn an_existing_output_is_refused_before_any_transfer() {
    let file = tempfile::NamedTempFile::new().unwrap();
    // The origin holds no robot, so reaching it would fail differently.
    let origin = moq_tokio::origin::spawn().consume();
    let error = write(origin, None, file.path().into(), None, false)
        .await
        .unwrap_err();
    assert!(error.to_string().ends_with("already exists"), "{error}");
}

#[tokio::test(start_paused = true)]
async fn a_late_edge_is_awaited_only_while_other_payloads_arrive() {
    let b = broadcast::Info::new().produce();
    let info = track::Info::default()
        .with_timescale(Timescale::NANO)
        .with_max_age(None);
    let mut late = b.create_track("t/late", info).unwrap();
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let window = Window {
        budget: &budget,
        edge_wait: Duration::from_millis(50),
        backlog: None,
        origin: 0,
        range: Some((0, 30)),
    };
    let consumer = b.consume();
    let mut samples = 0;
    let transfers = async {
        // One large transfer spans several edge waits. The guard drops
        // without a completion count if retention cuts the read short.
        let busy = budget.acquire(4).await.unwrap();
        let reading = budget.start_read();
        tokio::time::sleep(3 * window.edge_wait).await;
        drop(reading);
        drop(busy);
        // Another track delivers for several waits before the edge shows up.
        for _ in 0..30 {
            tokio::time::sleep(Duration::from_millis(10)).await;
            drop(budget.acquire(4).await.unwrap());
        }
        late.write_frame(Frame::new(
            Timestamp::from_nanos(30).unwrap(),
            b"test".as_slice(),
        ))
        .unwrap();
    };
    let read = window.read(
        &consumer,
        "t/late",
        4,
        sync_receive(|_, _| {
            samples += 1;
            Ok(())
        }),
    );
    let (found, ()) = tokio::join!(read, transfers);
    assert_eq!(found.unwrap(), Read::Complete);
    assert_eq!(samples, 1);

    let _idle = b
        .create_track(
            "t/idle",
            track::Info::default().with_timescale(Timescale::NANO),
        )
        .unwrap();
    assert_eq!(
        window
            .read(&consumer, "t/idle", 4, sync_receive(|_, _| Ok(())))
            .await
            .unwrap(),
        Read::Silent
    );
}

#[tokio::test]
async fn unsupported_cameras_warn_and_leave_the_rest_of_the_export_intact() -> Result<()> {
    let origin = moq_tokio::origin::spawn();
    let camera_info = moq_ros_dds::CatalogCamera {
        name: "front".into(),
        track: "cam/front.hang".into(),
        source_kind: None,
        source: None,
    };
    let route = origin.route(camera_info.track.clone(), Default::default())?;
    let mut media = route.broadcast().clone();
    let mut catalog = moq_mux::catalog::Producer::<RosCatalogExt>::new(
        &mut media,
        moq_mux::catalog::Config::default()
            .with_catalog(hang::catalog::Catalog::<RosCatalogExt>::default()),
    )?;
    let mut snapshot = catalog.modify(Timestamp::from_micros(1_000_000)?)?;
    for (name, codec) in [
        ("left", VideoCodec::VP8),
        ("video/sd", "vp09.00.10.08".parse()?),
    ] {
        snapshot
            .video
            .renditions
            .insert(name.into(), hang::catalog::VideoConfig::new(codec));
    }
    snapshot.commit()?;
    catalog.finish()?;
    route.announce()?;
    let dir = tempfile::tempdir()?;
    let mut export = Export::new(dir.path(), dir.path(), false)?;
    let lease = export.lease()?;
    export.message(lease, 1, b"{}")?;
    let handle = ExportHandle::spawn(export)?;
    let sink = handle.sink();
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let window = Window {
        budget: &budget,
        edge_wait: cli::BASELINE_WAIT,
        backlog: None,
        origin: 0,
        range: None,
    };
    let mut warnings = Vec::new();
    // A live dump must not ask for the scale, even when it is advertised.
    // Reading the finished archive below should still discover both tracks.
    let live = Window {
        range: Some((0, 1_000_000_000)),
        ..window
    };
    camera(&origin.consume(), &camera_info, live, &sink, 4, |msg| {
        warnings.push(msg)
    })
    .await?;
    assert_eq!(warnings.len(), 1);
    assert!(warnings[0].contains("left, unsupported camera codec vp8"));
    warnings.clear();
    camera(&origin.consume(), &camera_info, window, &sink, 1, |msg| {
        warnings.push(msg)
    })
    .await?;
    assert_eq!(warnings.len(), 2);
    assert!(warnings[0].contains("left, unsupported camera codec vp8"));
    assert!(warnings[1].contains("video/sd, unsupported camera codec vp09"));
    drop(sink);
    let file = dir.path().join("incident.mcap");
    handle.finish(file.clone()).await?;
    let bytes = std::fs::read(file)?;
    let messages: Vec<_> = ::mcap::MessageStream::new(&bytes)?.collect::<Result<_, _>>()?;
    assert_eq!(messages.len(), 1);
    assert_eq!(messages[0].channel.topic, "/moq/lease");
    Ok(())
}

#[tokio::test(start_paused = true)]
async fn history_is_kept_when_the_live_edge_is_delayed() -> Result<()> {
    let b = broadcast::Info::new().produce();
    let track = b
        .create_track(
            "t/test",
            track::Info::default().with_timescale(Timescale::NANO),
        )
        .unwrap();
    let _open = track.append_group(Frame::new(Timestamp::from_nanos(5)?, b"history".as_slice()))?;
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let window = Window {
        budget: &budget,
        edge_wait: cli::BASELINE_WAIT,
        backlog: Some(&AtomicBool::new(true)),
        origin: 0,
        range: Some((0, 30)),
    };
    let reader = track.subscribe(history()).ordered();
    let (sent, received) = tokio::sync::oneshot::channel();
    let mut sent = Some(sent);
    let edge = async {
        tokio::time::sleep(3 * window.edge_wait).await;
        assert_eq!(received.await.unwrap(), b"history".as_slice());
        Some(track::Position::new(5, 0))
    };
    assert_eq!(
        window
            .collect(
                reader,
                edge,
                7,
                sync_receive(|_, frame| {
                    sent.take().unwrap().send(frame.payload).unwrap();
                    Ok(())
                }),
            )
            .await?,
        Read::Complete
    );
    Ok(())
}

#[tokio::test(start_paused = true)]
async fn silent_topics_yield_slots_to_queued_topics_during_other_transfers() -> Result<()> {
    let b = broadcast::Info::new().produce();
    let _idle = b
        .create_track(
            "t/idle",
            track::Info::default().with_timescale(Timescale::NANO),
        )
        .unwrap();
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let window = Window {
        budget: &budget,
        edge_wait: cli::BASELINE_WAIT,
        backlog: Some(&AtomicBool::new(true)),
        origin: 0,
        range: Some((0, 30)),
    };
    let traffic = async {
        for _ in 0..10 {
            tokio::time::sleep(window.edge_wait / 2).await;
            drop(budget.acquire(4).await.unwrap());
        }
    };
    let consumer = b.consume();
    tokio::select! {
        result = window.read(&consumer, "t/idle", 4, sync_receive(|_, _| Ok(()))) => assert_eq!(result?, Read::Deferred),
        () = traffic => panic!("idle topic held its slot throughout another transfer"),
    }
    Ok(())
}

#[tokio::test(start_paused = true)]
async fn delayed_topic_resumes_after_admitting_the_next_topic() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let mut export = Export::new(dir.path(), dir.path(), false)?;
    let schema = export.ros("std_msgs/msg/Empty", "", "")?;
    let b = broadcast::Info::new().produce();
    let info = track::Info::default().with_timescale(Timescale::NANO);
    let mut late = b.create_track("late", info.clone()).unwrap();
    let mut next = b.create_track("next", info).unwrap();
    let topics = ["late", "next"]
        .into_iter()
        .map(|name| {
            Ok(Topic {
                name: name.into(),
                channel: export.channel(name, schema)?,
                latched: false,
            })
        })
        .collect::<Result<Vec<_>>>()?;
    let handle = ExportHandle::spawn(export)?;
    let sink = handle.sink();
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let window = Window {
        budget: &budget,
        edge_wait: cli::BASELINE_WAIT,
        backlog: None,
        origin: 0,
        range: Some((0, 30)),
    };
    let consumer = b.consume();
    let frame = |ns| Frame::new(Timestamp::from_nanos(ns).unwrap(), b"test".as_slice());
    let transfers = async {
        let mut demand = next.demand();
        for _ in 0..3 {
            tokio::time::sleep(window.edge_wait / 2).await;
            drop(budget.acquire(4).await.unwrap());
        }
        assert!(demand.wanted_changed().await?);
        next.write_frame(frame(10))?;
        // The first topic is still congested even after the last one starts.
        for _ in 0..3 {
            tokio::time::sleep(window.edge_wait / 2).await;
            drop(budget.acquire(4).await.unwrap());
        }
        late.write_frame(frame(20))?;
        anyhow::Ok(())
    };
    tokio::try_join!(read_topics(&consumer, topics, window, &sink, 1), transfers)?;
    drop(sink);
    let file = dir.path().join("incident.mcap");
    handle.finish(file.clone()).await?;
    let bytes = std::fs::read(file)?;
    let messages: Vec<_> = ::mcap::MessageStream::new(&bytes)?.collect::<Result<_, _>>()?;
    assert_eq!(messages.len(), 2);
    assert_eq!(messages[0].channel.topic, "next");
    assert_eq!(messages[1].channel.topic, "late");
    Ok(())
}

#[tokio::test(start_paused = true)]
async fn slow_large_frame_keeps_quiet_tracks_alive_past_baseline_wait() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let mut export = Export::new(dir.path(), dir.path(), false)?;
    let schema = export.ros("std_msgs/msg/UInt8MultiArray", "uint8[] data", "")?;
    let b = broadcast::Info::new().produce();
    let info = track::Info::default()
        .with_timescale(Timescale::NANO)
        .with_max_age(None);
    let map_track = b.create_track("t/map", info.clone()).unwrap();
    let mut late_track = b.create_track("t/late", info).unwrap();
    let topics = vec![
        Topic {
            name: "t/map".into(),
            channel: export.channel("/map", schema)?,
            latched: false,
        },
        Topic {
            name: "t/late".into(),
            channel: export.channel("/late", schema)?,
            latched: false,
        },
    ];
    let handle = ExportHandle::spawn(export)?;
    let sink = handle.sink();
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let window = Window {
        budget: &budget,
        edge_wait: cli::BASELINE_WAIT,
        backlog: None,
        origin: 0,
        range: Some((0, 100)),
    };
    let consumer = b.consume();

    // Stream a 10 MiB /map frame in 512 KiB chunks over 3.5 * BASELINE_WAIT.
    // The sibling /late topic only publishes after 2.5 * BASELINE_WAIT and must
    // not time out as Silent while /map is actively receiving chunks.
    const TOTAL_BYTES: usize = 10 * 1024 * 1024;
    const CHUNK_BYTES: usize = 512 * 1024;
    const CHUNKS: usize = TOTAL_BYTES / CHUNK_BYTES;
    let producer = async move {
        let mut frame = map_track.append_frame(moq_net::frame::Info {
            size: TOTAL_BYTES as u64,
            timestamp: Timestamp::from_nanos(10)?,
        })?;
        let chunk_delay = (cli::BASELINE_WAIT * 7) / (2 * CHUNKS as u32);
        let mut late_sent = false;
        for idx in 0..CHUNKS {
            let mut chunk = vec![(idx as u8).wrapping_add(1); CHUNK_BYTES];
            if idx == 0 {
                chunk[0..4].copy_from_slice(&[0, 1, 0, 0]);
            }
            frame.write(Bytes::from(chunk))?;
            tokio::time::sleep(chunk_delay).await;
            if !late_sent && idx == (CHUNKS * 3) / 4 {
                late_sent = true;
                late_track.write_frame(Frame::new(
                    Timestamp::from_nanos(20)?,
                    vec![0, 1, 0, 0, 99, 0, 0, 0],
                ))?;
            }
        }
        let group = frame.finish()?;
        group.finish()?;
        anyhow::Ok(())
    };
    tokio::try_join!(read_topics(&consumer, topics, window, &sink, 2), producer)?;
    drop(sink);
    let file = dir.path().join("slow_map.mcap");
    handle.finish(file.clone()).await?;
    let bytes = std::fs::read(file)?;
    let messages: Vec<_> = ::mcap::MessageStream::new(&bytes)?.collect::<Result<_, _>>()?;
    assert_eq!(messages.len(), 2);
    assert_eq!(messages[0].channel.topic, "/map");
    assert_eq!(messages[0].data.len(), TOTAL_BYTES);
    assert_eq!(messages[0].data[0..4], [0, 1, 0, 0]);
    assert_eq!(messages[1].channel.topic, "/late");
    assert_eq!(messages[1].data.as_ref(), &[0, 1, 0, 0, 99, 0, 0, 0]);
    Ok(())
}

// A queued topic must not take the slot of one whose first frame is arriving:
// the partial transfer would be dropped and restarted on every turn.
#[tokio::test(start_paused = true)]
async fn a_topic_keeps_its_slot_while_its_first_frame_arrives() -> Result<()> {
    let b = broadcast::Info::new().produce();
    let info = track::Info::default().with_timescale(Timescale::NANO);
    let track = b.create_track("t/map", info).unwrap();
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let window = Window {
        budget: &budget,
        edge_wait: cli::BASELINE_WAIT,
        backlog: Some(&AtomicBool::new(true)),
        origin: 0,
        range: Some((0, 30)),
    };
    let reader = track.subscribe(history()).ordered();
    let producer = async move {
        let mut frame = track.append_frame(moq_net::frame::Info {
            size: 8,
            timestamp: Timestamp::from_nanos(10)?,
        })?;
        for byte in 0..8u8 {
            frame.write(Bytes::from(vec![byte]))?;
            tokio::time::sleep(cli::BASELINE_WAIT / 2).await;
        }
        frame.finish()?.finish()?;
        let _ = track.finish()?;
        anyhow::Ok(())
    };
    let mut received = Vec::new();
    let receive = sync_receive(|_, frame| {
        received.push(frame.payload);
        Ok(())
    });
    let (read, ()) = tokio::try_join!(
        window.collect(reader, std::future::pending(), 8, receive),
        producer
    )?;
    assert_eq!(read, Read::Complete);
    assert_eq!(received, [Bytes::from_static(&[0, 1, 2, 3, 4, 5, 6, 7])]);
    Ok(())
}

// A frame that is lost on the way ends its arrival like a delivered one, so a
// topic with nothing else to read cannot hold the whole dump open.
#[tokio::test(start_paused = true)]
async fn a_topic_can_go_quiet_again_once_its_frame_is_lost() {
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let window = Window {
        budget: &budget,
        edge_wait: cli::BASELINE_WAIT,
        backlog: Some(&AtomicBool::new(true)),
        origin: 0,
        range: Some((0, 30)),
    };
    let own = AtomicBool::new(false);
    let arrival = Arrival::new(&budget, &own);
    let quiet = window.quiet(&own);
    tokio::pin!(quiet);
    let waited = tokio::time::timeout(5 * cli::BASELINE_WAIT, &mut quiet).await;
    assert!(waited.is_err(), "yielded while its own frame was arriving");
    drop(arrival);
    let state = tokio::time::timeout(5 * cli::BASELINE_WAIT, quiet).await;
    assert_ne!(state.unwrap(), Read::Complete);
}

// Bridged topics are compressed, and moq-net only hands a compressed frame over
// once all of it has arrived. A slow one must still keep other topics waiting.
#[tokio::test]
async fn a_slow_compressed_frame_keeps_quiet_topics_waiting() -> Result<()> {
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    const MAP: usize = 256 * 1024;
    // About 2.5 s for the map, well past `BASELINE_WAIT`.
    const STEP: usize = 4 * 1024;
    const PAUSE: Duration = Duration::from_millis(40);

    let origin = moq_tokio::origin::spawn();
    let route = origin.route("ros", Default::default())?;
    let b = route.broadcast();
    let info = track::Info::default()
        .with_timescale(Timescale::NANO)
        .with_max_age(None)
        .with_compression(track::Compression::Deflate);
    let mut map = b.create_track("t/map", info.clone()).unwrap();
    let mut late = b.create_track("t/late", info).unwrap();
    // Random bytes do not compress, so all of them cross the link.
    let mut payload = vec![0; MAP];
    getrandom::fill(&mut payload).unwrap();
    map.write_frame(Frame::new(Timestamp::from_nanos(10)?, payload.clone()))?;
    let _map = map.finish()?;
    route.announce()?;

    let mut config = moq_tokio::listen::Config::default();
    config.tcp.bind = Some("127.0.0.1:0".parse()?);
    let mut server = moq_tokio::server::Config::default();
    server.listen = config;
    let mut listener = server.init()?.listen().await?;
    let upstream = listener.tcp_local_addr().unwrap();
    let slow = tokio::net::TcpListener::bind("127.0.0.1:0").await?;
    let url: Url = format!("tcp://{}", slow.local_addr()?).parse()?;
    let _serve = tokio_util::task::AbortOnDropHandle::new(tokio::spawn(async move {
        let request = listener.accept().await.unwrap();
        let session = request.with_publisher(origin.consume()).ok().await.unwrap();
        let _ = session.closed().await;
    }));
    let _link = tokio_util::task::AbortOnDropHandle::new(tokio::spawn(async move {
        let (client, _) = slow.accept().await.unwrap();
        let server = tokio::net::TcpStream::connect(upstream).await.unwrap();
        let (mut from_client, mut to_client) = client.into_split();
        let (mut from_server, mut to_server) = server.into_split();
        let up = tokio::io::copy(&mut from_client, &mut to_server);
        let down = async {
            let mut buf = vec![0; STEP];
            while let Ok(n @ 1..) = from_server.read(&mut buf).await {
                to_client.write_all(&buf[..n]).await?;
                if n == STEP {
                    tokio::time::sleep(PAUSE).await;
                }
            }
            std::io::Result::Ok(())
        };
        let _ = tokio::join!(up, down);
    }));

    let subscriber = moq_tokio::origin::spawn();
    let _connection = moq_tokio::connect::Config::default()
        .init(Default::default())?
        .with_subscriber(subscriber.clone())
        .with_reconnect(false)
        .connect(url)
        .await?;
    let ros = subscriber.consume().request("ros", None).await?;
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let window = Window {
        budget: &budget,
        edge_wait: cli::BASELINE_WAIT,
        backlog: None,
        origin: 0,
        range: Some((0, 100)),
    };
    let began = std::time::Instant::now();
    let maps = window.read(
        &ros,
        "t/map",
        MAP,
        sync_receive(|_, frame| {
            assert!(frame.payload == payload);
            assert!(began.elapsed() > 2 * cli::BASELINE_WAIT, "link too fast");
            // The quiet topic only speaks once the map is through.
            late.write_frame(Frame::new(
                Timestamp::from_nanos(20).unwrap(),
                b"late".as_slice(),
            ))?;
            Ok(())
        }),
    );
    let mut heard = Vec::new();
    let lates = window.read(
        &ros,
        "t/late",
        MAP,
        sync_receive(|_, frame| {
            heard.push(frame.payload);
            Ok(())
        }),
    );
    let (maps, lates) = tokio::try_join!(maps, lates)?;
    assert_eq!((maps, lates), (Read::Complete, Read::Complete));
    assert_eq!(heard, [Bytes::from_static(b"late")]);
    Ok(())
}

// Each group read needs its whole archive object in the replay cache, so stored
// topics read together would evict and download each other's again and again.
#[tokio::test]
async fn stored_topics_are_read_one_at_a_time() -> Result<()> {
    let origin = moq_tokio::origin::spawn();
    let mut schemas = moq_ros_dds::SchemaCatalog::new();
    schemas.insert_msg("std_msgs/msg/UInt32", "uint32 data\n")?;
    let types = schemas.catalog_types_for(["std_msgs/msg/UInt32"])?;
    let mut doc = crate::initial_catalog(None, Vec::new());
    doc.clock = Some(moq_ros_dds::CatalogClock { unix_origin_us: 0 });
    for name in ["/first", "/second"] {
        doc.topics.push(moq_ros_dds::CatalogTopic {
            name: name.into(),
            type_name: types[0].type_name.clone(),
            type_hash: types[0].type_hash.clone(),
            qos_profile: "volatile".into(),
            publishable: false,
        });
    }
    doc.types = types;
    let route = origin.route("ros", Default::default())?;
    let b = route.broadcast();
    let info = track::Info::default()
        .with_timescale(Timescale::NANO)
        .with_max_age(None);
    let at = |ns| Timestamp::from_nanos(ns).unwrap();
    let mut catalog = b.create_track("catalog", info.clone()).unwrap();
    catalog.write_frame(Frame::new(at(1), serde_json::to_vec(&doc)?))?;
    let _catalog = catalog.finish()?;
    let mut lease = b.create_track("lease", info.clone()).unwrap();
    lease.write_frame(Frame::new(
        at(1),
        serde_json::to_vec(&serde_json::json!({
            "broadcast_identity": "robot", "lease_epoch": 0, "owner": 0, "rank": 0,
            "estop": false, "estop_rank": 0, "changed_at": 0, "ttl_ms": 1000
        }))?,
    ))?;
    let _lease = lease.finish()?;
    let sample = [0, 1, 0, 0, 7, 0, 0, 0].as_slice();
    let mut tracks = Vec::new();
    for name in ["/first", "/second"] {
        let mut track = b
            .create_track(topic_track_name(name), info.clone())
            .unwrap();
        track.write_frame(Frame::new(at(2), sample))?;
        tracks.push(track);
    }
    route.announce()?;
    let second = tracks.pop().unwrap();
    let first = tracks.pop().unwrap();
    let dir = tempfile::tempdir()?;
    let out = dir.path().join("stored.mcap");
    let feed = async {
        let mut demand = first.demand();
        while !demand.wanted_changed().await? {}
        // The first topic is still open, so the second must not be asked for.
        tokio::time::sleep(Duration::from_millis(200)).await;
        assert!(!second.demand().wanted(), "both topics were read together");
        anyhow::Ok((first.finish()?, second.finish()?))
    };
    let (_, _tracks) = tokio::try_join!(
        write(origin.consume(), None, out.clone(), None, false),
        feed
    )?;
    let bytes = std::fs::read(&out)?;
    assert_eq!(::mcap::MessageStream::new(&bytes)?.count(), 3);
    Ok(())
}

#[tokio::test]
async fn concurrent_tracks_and_large_frames_respect_assembly_budget() -> Result<()> {
    // Part A: prove concurrent tracks genuinely overlap frame reads instead of
    // serializing behind a single global mutex. All 32 tracks must read chunk 1
    // before any track receives chunk 2; serialized reads would deadlock here.
    {
        const TRACKS: usize = 32;
        const CHUNK_LEN: usize = 16 * 1024;
        let b = broadcast::Info::new().produce();
        let info = track::Info::default()
            .with_timescale(Timescale::NANO)
            .with_max_age(None);
        let mut producers = Vec::with_capacity(TRACKS);
        for i in 0..TRACKS {
            producers.push(b.create_track(format!("t/c{i:02}"), info.clone()).unwrap());
        }
        let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
        let window = Window {
            budget: &budget,
            edge_wait: cli::BASELINE_WAIT,
            backlog: None,
            origin: 0,
            range: None,
        };
        let consumer = b.consume();
        let dir = tempfile::tempdir()?;
        let mut export = Export::new(dir.path(), dir.path(), false)?;
        let schema = export.ros("std_msgs/msg/UInt8MultiArray", "uint8[] data", "")?;
        let topics: Vec<_> = (0..TRACKS)
            .map(|i| {
                Ok(Topic {
                    name: format!("t/c{i:02}"),
                    channel: export.channel(&format!("/c{i:02}"), schema)?,
                    latched: false,
                })
            })
            .collect::<Result<_>>()?;
        let handle = ExportHandle::spawn(export)?;
        let sink = handle.sink();

        let progress_watch = Arc::clone(&budget);
        let barrier = Arc::new(tokio::sync::Barrier::new(TRACKS + 1));
        let producer = async move {
            let writers = try_join_all(producers.into_iter().enumerate().map(|(i, tr)| {
                let barrier = Arc::clone(&barrier);
                async move {
                    let mut f = tr.append_frame(moq_net::frame::Info {
                        size: (2 * CHUNK_LEN) as u64,
                        timestamp: Timestamp::from_nanos(10 + i as u64)?,
                    })?;
                    let mut first = vec![i as u8; CHUNK_LEN];
                    first[0..4].copy_from_slice(&[0, 1, 0, 0]);
                    f.write(Bytes::from(first))?;
                    barrier.wait().await;
                    f.write(Bytes::from(vec![(i as u8).wrapping_add(1); CHUNK_LEN]))?;
                    let g = f.finish()?;
                    g.finish()?;
                    let _ = tr.finish()?;
                    anyhow::Ok(())
                }
            }));
            let watch = async {
                // Wait until every one of the 32 tracks is concurrently inside read_frame.
                tokio::time::timeout(Duration::from_secs(5), async {
                    while progress_watch.in_flight.load(Ordering::Acquire) < TRACKS {
                        tokio::task::yield_now().await;
                    }
                })
                .await
                .context("reads did not overlap concurrently across all 32 tracks")?;
                barrier.wait().await;
                anyhow::Ok(())
            };
            tokio::try_join!(writers, watch)?;
            anyhow::Ok(())
        };
        tokio::try_join!(
            read_topics(&consumer, topics, window, &sink, TRACKS),
            producer
        )?;
        drop(sink);
        let file = dir.path().join("overlap.mcap");
        handle.finish(file.clone()).await?;
        let bytes = std::fs::read(file)?;
        let count = ::mcap::MessageStream::new(&bytes)?.count();
        assert_eq!(count, TRACKS);
    }

    // Part B: 32 concurrent tracks x 512 KiB + one full-budget 4 MiB frame
    // (= 20 MiB > 5x a 4 MiB AssemblyBudget) stay strictly within budget
    // without deadlock while exercising multi-track spills and full-budget FIFO
    // admission.
    {
        const BUDGET: usize = 4 * 1024 * 1024;
        const TRACKS: usize = 32;
        const LARGE_FRAME: usize = 512 * 1024;
        let b = broadcast::Info::new().produce();
        let info = track::Info::default()
            .with_timescale(Timescale::NANO)
            .with_max_age(None);
        let dir = tempfile::tempdir()?;
        let mut export = Export::new(dir.path(), dir.path(), false)?;
        let schema = export.ros("std_msgs/msg/UInt8MultiArray", "uint8[] data", "")?;
        let mut topics = Vec::with_capacity(TRACKS + 1);
        let mut payload = vec![0x5Au8; LARGE_FRAME];
        payload[0..4].copy_from_slice(&[0, 1, 0, 0]);
        let shared = Bytes::from(payload);
        let mut finished = Vec::with_capacity(TRACKS + 1);
        for i in 0..TRACKS {
            let name = format!("t/big{i:02}");
            let mut tr = b.create_track(name.as_str(), info.clone()).unwrap();
            tr.write_frame(Frame::new(
                Timestamp::from_nanos(100 + i as u64)?,
                shared.clone(),
            ))?;
            finished.push(tr.finish()?);
            topics.push(Topic {
                name,
                channel: export.channel(&format!("/big{i:02}"), schema)?,
                latched: false,
            });
        }
        let mut full_payload = vec![0xA5u8; BUDGET];
        full_payload[0..4].copy_from_slice(&[0, 1, 0, 0]);
        let mut full_tr = b.create_track("t/full4m", info).unwrap();
        full_tr.write_frame(Frame::new(
            Timestamp::from_nanos(500)?,
            Bytes::from(full_payload),
        ))?;
        finished.push(full_tr.finish()?);
        topics.push(Topic {
            name: "t/full4m".into(),
            channel: export.channel("/full4m", schema)?,
            latched: false,
        });

        let budget = AssemblyBudget::new(BUDGET);
        let peak_reserved = Arc::new(AtomicUsize::new(0));
        let stop_monitor = Arc::new(AtomicBool::new(false));
        let monitor = {
            let budget = Arc::clone(&budget);
            let peak = Arc::clone(&peak_reserved);
            let stop = Arc::clone(&stop_monitor);
            tokio::spawn(async move {
                while !stop.load(Ordering::Relaxed) {
                    let used = budget
                        .capacity
                        .saturating_sub(budget.permits.available_permits());
                    peak.fetch_max(used, Ordering::Relaxed);
                    tokio::task::yield_now().await;
                }
            })
        };

        let window = Window {
            budget: &budget,
            edge_wait: cli::BASELINE_WAIT,
            backlog: None,
            origin: 0,
            range: None,
        };
        let handle = ExportHandle::spawn(export)?;
        let sink = handle.sink();
        read_topics(&b.consume(), topics, window, &sink, TRACKS + 1).await?;
        drop(sink);
        let file = dir.path().join("bounded.mcap");
        handle.finish(file.clone()).await?;
        stop_monitor.store(true, Ordering::Relaxed);
        monitor.await?;

        assert!(
            peak_reserved.load(Ordering::Relaxed) <= BUDGET,
            "reserved assembly bytes exceeded budget"
        );
        assert_eq!(budget.permits.available_permits(), BUDGET);
        assert!(!budget.is_busy());

        let bytes = std::fs::read(file)?;
        let messages: Vec<_> = ::mcap::MessageStream::new(&bytes)?.collect::<Result<_, _>>()?;
        assert_eq!(messages.len(), TRACKS + 1);
        assert_eq!(messages.last().unwrap().data.len(), BUDGET);
        drop(finished);
    }

    // Part C: full 64 MiB ASSEMBLY_BUDGET_BYTES worst-case concurrency (32 x 16 MiB
    // plus one full 64 MiB bulk frame = 576 MiB total) never exceeds 64 MiB in
    // flight and never deadlocks.
    {
        let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
        let active = Arc::new(AtomicUsize::new(0));
        let peak = Arc::new(AtomicUsize::new(0));
        let sizes = std::iter::repeat_n(16 * 1024 * 1024u64, 32)
            .chain(std::iter::once(media::MAX_MEDIA_BYTES as u64));
        try_join_all(sizes.map(|size| {
            let budget = Arc::clone(&budget);
            let active = Arc::clone(&active);
            let peak = Arc::clone(&peak);
            async move {
                let charge = budget.charge(size) as usize;
                let permit = budget.acquire(size).await?;
                let now = active.fetch_add(charge, Ordering::AcqRel) + charge;
                peak.fetch_max(now, Ordering::Relaxed);
                tokio::task::yield_now().await;
                active.fetch_sub(charge, Ordering::AcqRel);
                drop(permit);
                anyhow::Ok(())
            }
        }))
        .await?;
        assert!(peak.load(Ordering::Relaxed) <= ASSEMBLY_BUDGET_BYTES);
        assert_eq!(budget.permits.available_permits(), ASSEMBLY_BUDGET_BYTES);
        assert!(!budget.is_busy());
    }
    Ok(())
}

#[tokio::test]
async fn offline_multi_camera_export_is_byte_for_byte_deterministic() -> Result<()> {
    let origin = moq_tokio::origin::spawn();
    let cameras: Vec<moq_ros_dds::CatalogCamera> = (0..4)
        .map(|i| moq_ros_dds::CatalogCamera {
            name: format!("cam{i}"),
            track: format!("cam/cam{i}.hang"),
            source_kind: None,
            source: None,
        })
        .collect();
    let mut schemas = moq_ros_dds::SchemaCatalog::new();
    schemas.insert_msg("std_msgs/msg/UInt32", "uint32 data\n")?;
    let types = schemas.catalog_types_for(["std_msgs/msg/UInt32"])?;
    let hash = types[0].type_hash.clone();
    let doc = CatalogDocument {
        version: 1,
        clock: Some(moq_ros_dds::CatalogClock {
            unix_origin_us: 1_700_000_000_000_000,
        }),
        types,
        topics: (0..4)
            .map(|i| moq_ros_dds::CatalogTopic {
                name: format!("/topic_{i}"),
                type_name: "std_msgs/msg/UInt32".into(),
                type_hash: hash.clone(),
                qos_profile: "reliable/volatile".into(),
                publishable: false,
            })
            .collect(),
        services: vec![],
        actions: vec![],
        cameras: cameras.clone(),
        audio: vec![],
        qos_profiles: vec!["reliable/volatile".into()],
    };
    let info = track::Info::default()
        .with_timescale(Timescale::MICRO)
        .with_max_age(None);
    let mut routes = Vec::new();
    let mut finished = Vec::new();

    let ros_route = origin.route("ros", Default::default())?;
    let ros = ros_route.broadcast();
    let mut cat = ros.create_track("catalog", info.clone()).unwrap();
    cat.write_frame(Frame::new(
        Timestamp::from_micros(1)?,
        Bytes::from(doc.to_json_bytes()?),
    ))?;
    finished.push(cat.finish()?);
    let mut lease = ros.create_track("lease", info.clone()).unwrap();
    lease.write_frame(Frame::new(
        Timestamp::from_micros(1)?,
        serde_json::to_vec(&serde_json::json!({
            "broadcast_identity": "det-robot",
            "lease_epoch": 1,
            "owner": 0,
            "rank": 0,
            "estop": false,
            "estop_rank": 0,
            "changed_at": 1,
            "ttl_ms": 2000
        }))?,
    ))?;
    finished.push(lease.finish()?);
    for i in 0..4u32 {
        let name = topic_track_name(&format!("/topic_{i}"));
        let mut tr = ros.create_track(name.as_str(), info.clone()).unwrap();
        for s in 0..10u32 {
            let mut payload = [0, 1, 0, 0, 0, 0, 0, 0];
            payload[4..8].copy_from_slice(&(i * 100 + s).to_le_bytes());
            tr.write_frame(Frame::new(
                Timestamp::from_micros(1_000 + u64::from(s) * 500 + u64::from(i))?,
                payload.as_slice(),
            ))?;
        }
        finished.push(tr.finish()?);
    }
    ros_route.announce()?;
    routes.push(ros_route);

    let codec: VideoCodec = "avc1.640028".parse()?;
    for (c_idx, cam) in cameras.iter().enumerate() {
        let cam_route = origin.route(cam.track.clone(), Default::default())?;
        let mut media = cam_route.broadcast().clone();
        let mut hang_cat = moq_mux::catalog::Producer::<RosCatalogExt>::new(
            &mut media,
            moq_mux::catalog::Config::default()
                .with_catalog(hang::catalog::Catalog::<RosCatalogExt>::default()),
        )?;
        let mut snap = hang_cat.modify(Timestamp::from_micros(1)?)?;
        snap.ext.ros = Some(RosMediaMetadata {
            frame_id: format!("cam{c_idx}_frame"),
        });
        for rendition in ["0.avc3", "video/sd"] {
            let mut vcfg = hang::catalog::VideoConfig::new(codec.clone());
            vcfg.container = hang::catalog::Container::Raw;
            snap.video.renditions.insert(rendition.into(), vcfg);
        }
        snap.commit()?;
        hang_cat.finish()?;
        for (r_idx, rendition) in ["0.avc3", "video/sd"].into_iter().enumerate() {
            let mut vtr = media.create_track(rendition, info.clone()).unwrap();
            for f in 0..8u64 {
                let mut frame = vec![0, 0, 0, 1, 0x65];
                frame.extend_from_slice(
                    &((c_idx as u64) * 100 + (r_idx as u64) * 10 + f).to_le_bytes(),
                );
                vtr.write_frame(Frame::new(
                    Timestamp::from_micros(2_000 + f * 33_333 + (c_idx as u64) * 100)?,
                    Bytes::from(frame),
                ))?;
            }
            finished.push(vtr.finish()?);
        }
        cam_route.announce()?;
        routes.push(cam_route);
    }

    let dir = tempfile::tempdir()?;
    for zstd in [false, true] {
        let out_a = dir.path().join(format!("a_{zstd}.mcap"));
        let out_b = dir.path().join(format!("b_{zstd}.mcap"));
        write(origin.consume(), None, out_a.clone(), None, zstd).await?;
        write(origin.consume(), None, out_b.clone(), None, zstd).await?;
        let bytes_a = std::fs::read(&out_a)?;
        let bytes_b = std::fs::read(&out_b)?;
        assert_eq!(
            bytes_a, bytes_b,
            "non-deterministic MCAP output (zstd={zstd})"
        );
        let messages: Vec<_> = ::mcap::MessageStream::new(&bytes_a)?.collect::<Result<_, _>>()?;
        // 1 lease + 4*10 ROS samples + 4 cameras * 2 renditions * 8 frames = 105
        assert_eq!(messages.len(), 1 + 40 + 64);
    }
    drop((finished, routes));
    Ok(())
}

#[tokio::test]
async fn failed_reader_aborts_worker_and_cleans_scratch() -> Result<()> {
    let origin = moq_tokio::origin::spawn();
    let doc = CatalogDocument {
        version: 1,
        clock: Some(moq_ros_dds::CatalogClock {
            unix_origin_us: 1_700_000_000_000_000,
        }),
        types: vec![],
        topics: vec![],
        services: vec![],
        actions: vec![],
        cameras: vec![],
        audio: vec![],
        qos_profiles: vec![],
    };
    let info = track::Info::default()
        .with_timescale(Timescale::MICRO)
        .with_max_age(None);
    let ros_route = origin.route("ros", Default::default())?;
    let ros = ros_route.broadcast();
    let mut cat = ros.create_track("catalog", info.clone()).unwrap();
    cat.write_frame(Frame::new(
        Timestamp::from_micros(1)?,
        Bytes::from(doc.to_json_bytes()?),
    ))?;
    let _cat_done = cat.finish()?;
    let mut lease = ros.create_track("lease", info).unwrap();
    // Invalid lease JSON triggers a reader error while ExportWorker is running.
    lease.write_frame(Frame::new(
        Timestamp::from_micros(1)?,
        b"{not json".as_slice(),
    ))?;
    let _lease_done = lease.finish()?;
    ros_route.announce()?;

    let dir = tempfile::tempdir()?;
    let scratch = dir.path().join("scratch");
    std::fs::create_dir(&scratch)?;
    let out = dir.path().join("aborted.mcap");
    let err = write(
        origin.consume(),
        None,
        out.clone(),
        Some(scratch.clone()),
        false,
    )
    .await
    .unwrap_err();
    assert!(err.to_string().contains("invalid ros/lease"), "{err}");
    assert!(!out.exists(), "aborted export must not publish output");
    assert_eq!(
        std::fs::read_dir(&scratch)?.count(),
        0,
        "aborted export must clean scratch files"
    );
    Ok(())
}

#[tokio::test]
async fn export_writes_idl_char_ros2msg_and_rejects_tampered_hash() -> Result<()> {
    let idl =
        "module demo { struct CharPacket { char code; char tag[2]; sequence<char> body; }; };";
    let canonical =
        moq_ros_dds::ros_schema::idl_canonical_json_text("demo/msg/CharPacket", idl, "").unwrap();
    let hash = moq_ros_dds::ros_schema::hash_idl_text("demo/msg/CharPacket", idl, "").unwrap();
    let entry = moq_ros_dds::CatalogType {
        type_name: "demo/msg/CharPacket".into(),
        type_hash: hash.clone(),
        definition: serde_json::from_str(&canonical)?,
    };
    let codec = cli::catalog_schema(&entry)?;
    let payload = codec.encode(r#"{"code":65,"tag":[66,67],"body":[68,69]}"#)?;

    let publish = |doc: &moq_ros_dds::CatalogDocument, cdr: &[u8]| {
        let origin = moq_tokio::origin::spawn();
        let route = origin.route("ros", Default::default())?;
        let b = route.broadcast().clone();
        let info = track::Info::default()
            .with_timescale(Timescale::NANO)
            .with_max_age(None);
        let mut catalog = b.create_track("catalog", info.clone()).unwrap();
        catalog.write_frame(Frame::new(
            Timestamp::from_nanos(10)?,
            serde_json::to_vec(doc)?,
        ))?;
        let _catalog = catalog.finish()?;
        let mut lease = b.create_track("lease", info.clone()).unwrap();
        let lease_doc = serde_json::json!({
            "broadcast_identity": "test-robot",
            "lease_epoch": 0,
            "owner": 0,
            "rank": 0,
            "estop": false,
            "estop_rank": 0,
            "changed_at": 0,
            "ttl_ms": 1000
        });
        lease.write_frame(Frame::new(
            Timestamp::from_nanos(10)?,
            serde_json::to_vec(&lease_doc)?,
        ))?;
        let _lease = lease.finish()?;
        let mut topic = b
            .create_track(topic_track_name("/char_packet"), info)
            .unwrap();
        topic.write_frame(Frame::new(Timestamp::from_nanos(20)?, cdr.to_vec()))?;
        let _topic = topic.finish()?;
        route.announce()?;
        anyhow::Ok((origin, route))
    };

    let mut doc = crate::initial_catalog(None, Vec::new());
    doc.clock = Some(moq_ros_dds::CatalogClock { unix_origin_us: 0 });
    doc.types.push(entry);
    doc.topics.push(moq_ros_dds::CatalogTopic {
        name: "/char_packet".into(),
        type_name: "demo/msg/CharPacket".into(),
        type_hash: hash,
        qos_profile: "volatile".into(),
        publishable: false,
    });

    let dir = tempfile::tempdir()?;
    let out = dir.path().join("idl-char.mcap");
    let (origin, _route) = publish(&doc, &payload)?;
    write(origin.consume(), None, out.clone(), None, false).await?;
    let bytes = std::fs::read(&out)?;
    let messages: Vec<_> = ::mcap::MessageStream::new(&bytes)?.collect::<Result<_, _>>()?;
    let topic_msg = messages
        .iter()
        .find(|m| m.channel.topic == "/char_packet")
        .context("missing exported topic")?;
    let schema = topic_msg.channel.schema.as_ref().unwrap();
    assert_eq!(schema.name, "demo/msg/CharPacket");
    assert_eq!(schema.encoding, "ros2msg");
    assert_eq!(&*schema.data, b"char code\nchar[2] tag\nchar[] body\n");
    assert_eq!(
        codec.decode(&topic_msg.data).unwrap(),
        r#"{"code":65,"tag":[66,67],"body":[68,69]}"#
    );

    // Tampering the type_hash in the catalog (e.g. substituting the `.msg` char hash) must fail export.
    let mut tampered = doc;
    let fake_hash = format!("RIHS01_{}", "0".repeat(64));
    tampered.types[0].type_hash = fake_hash.clone();
    tampered.topics[0].type_hash = fake_hash;
    let bad_out = dir.path().join("tampered.mcap");
    let (origin, _route) = publish(&tampered, &payload)?;
    let err = write(origin.consume(), None, bad_out.clone(), None, false)
        .await
        .unwrap_err();
    assert!(err.to_string().contains("RIHS01"), "{err}");
    assert!(!bad_out.exists());
    Ok(())
}
