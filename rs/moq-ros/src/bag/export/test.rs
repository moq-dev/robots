use super::*;
use moq_net::{Timescale, frame::Frame};

#[tokio::test]
async fn exact_subgroup_nanosecond_windows() {
    let payload = tokio::sync::Mutex::new(0);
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
            payload: &payload,
            edge_wait: cli::BASELINE_WAIT,
            backlog: None,
            origin: 100,
            range: Some((100 + from, 100 + to)),
        };
        let mut times = vec![];
        window
            .read(&b.consume(), "t/test", 4, |_, frame| {
                let ns = window.stamp(frame.timestamp)?;
                if window.includes(ns) {
                    times.push(ns);
                }
                Ok(())
            })
            .await
            .unwrap();
        let expected = [112, 114, 120, 121, 130]
            .into_iter()
            .filter(|n| (100 + from..=100 + to).contains(n))
            .collect::<Vec<_>>();
        assert_eq!(times, expected);
    }
    let all = Window {
        payload: &payload,
        edge_wait: cli::BASELINE_WAIT,
        backlog: None,
        origin: 0,
        range: Some((0, 30)),
    };
    assert!(
        all.read(&b.consume(), "t/test", 3, |_, _| panic!(
            "oversize frame delivered"
        ))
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
    let payload = tokio::sync::Mutex::new(0);
    let window = Window {
        payload: &payload,
        edge_wait: cli::BASELINE_WAIT,
        backlog: None,
        origin: 0,
        range: Some((18, 25)),
    };
    let mut state = vec![];
    let mut samples = vec![];
    window
        .read(&b.consume(), "lease", 4, |_, frame| {
            let ns = window.stamp(frame.timestamp)?;
            if window.state(ns) {
                state.push(ns);
            }
            if window.includes(ns) {
                samples.push(ns);
            }
            Ok(())
        })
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
    let payload = tokio::sync::Mutex::new(0);
    let window = Window {
        payload: &payload,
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
        let busy = window.assembling().await;
        tokio::time::sleep(3 * window.edge_wait).await;
        drop(busy);
        // Another track delivers for several waits before the edge shows up.
        for _ in 0..30 {
            tokio::time::sleep(Duration::from_millis(10)).await;
            drop(window.assembling().await);
        }
        late.write_frame(Frame::new(
            Timestamp::from_nanos(30).unwrap(),
            b"test".as_slice(),
        ))
        .unwrap();
    };
    let read = window.read(&consumer, "t/late", 4, |_, _| {
        samples += 1;
        Ok(())
    });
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
            .read(&consumer, "t/idle", 4, |_, _| Ok(()))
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
    let export = Mutex::new(export);
    let payload = tokio::sync::Mutex::new(0);
    let window = Window {
        payload: &payload,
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
    camera(&origin.consume(), &camera_info, live, &export, |msg| {
        warnings.push(msg)
    })
    .await?;
    assert_eq!(warnings.len(), 1);
    assert!(warnings[0].contains("left, unsupported camera codec vp8"));
    warnings.clear();
    camera(&origin.consume(), &camera_info, window, &export, |msg| {
        warnings.push(msg)
    })
    .await?;
    assert_eq!(warnings.len(), 2);
    assert!(warnings[0].contains("left, unsupported camera codec vp8"));
    assert!(warnings[1].contains("video/sd, unsupported camera codec vp09"));
    let file = dir.path().join("incident.mcap");
    export.into_inner().unwrap().finish(&file)?;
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
    let payload = tokio::sync::Mutex::new(0);
    let window = Window {
        payload: &payload,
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
            .collect(reader, edge, 7, |_, frame| {
                sent.take().unwrap().send(frame.payload).unwrap();
                Ok(())
            })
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
    let payload = tokio::sync::Mutex::new(0);
    let window = Window {
        payload: &payload,
        edge_wait: cli::BASELINE_WAIT,
        backlog: Some(&AtomicBool::new(true)),
        origin: 0,
        range: Some((0, 30)),
    };
    let traffic = async {
        for _ in 0..10 {
            tokio::time::sleep(window.edge_wait / 2).await;
            drop(window.assembling().await);
        }
    };
    let consumer = b.consume();
    tokio::select! {
        result = window.read(&consumer, "t/idle", 4, |_, _| Ok(())) => assert_eq!(result?, Read::Deferred),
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
    let export = Mutex::new(export);
    let payload = tokio::sync::Mutex::new(0);
    let window = Window {
        payload: &payload,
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
            drop(window.assembling().await);
        }
        assert!(demand.wanted_changed().await?);
        next.write_frame(frame(10))?;
        // The first topic is still congested even after the last one starts.
        for _ in 0..3 {
            tokio::time::sleep(window.edge_wait / 2).await;
            drop(window.assembling().await);
        }
        late.write_frame(frame(20))?;
        anyhow::Ok(())
    };
    tokio::try_join!(
        read_topics(&consumer, topics, window, &export, 1),
        transfers
    )?;
    let file = dir.path().join("incident.mcap");
    export.into_inner().unwrap().finish(&file)?;
    let bytes = std::fs::read(file)?;
    let messages: Vec<_> = ::mcap::MessageStream::new(&bytes)?.collect::<Result<_, _>>()?;
    assert_eq!(messages.len(), 2);
    assert_eq!(messages[0].channel.topic, "next");
    assert_eq!(messages[1].channel.topic, "late");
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
    let type_doc = moq_ros_dds::TypeDocument::from_catalog_type(entry.clone());
    let codec = cli::catalog_schema(&entry)?;
    let payload = codec.encode(r#"{"code":65,"tag":[66,67],"body":[68,69]}"#)?;

    let publish =
        |doc: &moq_ros_dds::CatalogDocument, schema_doc: &moq_ros_dds::TypeDocument, cdr: &[u8]| {
            let origin = moq_tokio::origin::spawn();
            let route = origin.route("ros", Default::default())?;
            let b = route.broadcast().clone();
            let info = track::Info::default()
                .with_timescale(Timescale::NANO)
                .with_max_age(None);
            let schema_info = track::Info::default()
                .with_timescale(Timescale::MICRO)
                .with_max_age(None);
            let mut clock = crate::MonotonicTimestamp::default();
            let schema_track = crate::schema_store::publish_type_document_track(
                &b,
                &schema_info,
                &mut clock,
                schema_doc,
            )?
            .unwrap();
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
            anyhow::Ok((origin, route, schema_track))
        };

    let mut doc = crate::initial_catalog(None, Vec::new());
    doc.clock = Some(moq_ros_dds::CatalogClock { unix_origin_us: 0 });
    doc.topics.push(moq_ros_dds::CatalogTopic {
        name: "/char_packet".into(),
        type_name: "demo/msg/CharPacket".into(),
        type_hash: hash,
        qos_profile: "volatile".into(),
        publishable: false,
    });

    let dir = tempfile::tempdir()?;
    let out = dir.path().join("idl-char.mcap");
    let (origin, _route, _schema) = publish(&doc, &type_doc, &payload)?;
    write_with_schemas(
        origin.consume(),
        None,
        out.clone(),
        None,
        false,
        &crate::schema_store::SchemaStore::new(),
    )
    .await?;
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

    // Tampering the type_hash on `schema/<RIHS01>` (even to a structurally valid hash) must fail export.
    let mut tampered = doc.clone();
    let fake_hash = format!("RIHS01_{}", "0".repeat(64));
    let mut tampered_type = type_doc.clone();
    tampered_type.type_hash = fake_hash.clone();
    tampered.topics[0].type_hash = fake_hash;
    let bad_out = dir.path().join("tampered.mcap");
    let (origin, _route, _schema) = publish(&tampered, &tampered_type, &payload)?;
    let err = write_with_schemas(
        origin.consume(),
        None,
        bad_out.clone(),
        None,
        false,
        &crate::schema_store::SchemaStore::new(),
    )
    .await
    .unwrap_err();
    assert!(err.to_string().contains("RIHS01"), "{err}");
    assert!(!bad_out.exists());

    // A missing or empty schema track (e.g. an interrupted recording whose catalog or track
    // `.info` landed before the schema object flushed) skips only that topic while preserving
    // `/moq/lease` and other valid topics.
    let mut partial = doc;
    let empty_hash = format!("RIHS01_{}", "e".repeat(64));
    partial.topics.push(moq_ros_dds::CatalogTopic {
        name: "/unflushed".into(),
        type_name: "demo/msg/Missing".into(),
        type_hash: format!("RIHS01_{}", "f".repeat(64)),
        qos_profile: "volatile".into(),
        publishable: false,
    });
    partial.topics.push(moq_ros_dds::CatalogTopic {
        name: "/empty_schema".into(),
        type_name: "demo/msg/EmptyTrack".into(),
        type_hash: empty_hash.clone(),
        qos_profile: "volatile".into(),
        publishable: false,
    });
    let partial_out = dir.path().join("partial.mcap");
    let (origin, route, _schema) = publish(&partial, &type_doc, &payload)?;
    let empty_track_name = moq_ros_dds::ros_bridge::schema_track_name(empty_hash.as_bytes());
    let empty_track = route
        .broadcast()
        .create_track(
            empty_track_name.as_str(),
            track::Info::default()
                .with_timescale(Timescale::MICRO)
                .with_max_age(None),
        )
        .unwrap();
    let _empty_finished = empty_track.finish()?;
    write_with_schemas(
        origin.consume(),
        None,
        partial_out.clone(),
        None,
        false,
        &crate::schema_store::SchemaStore::new(),
    )
    .await?;
    let bytes = std::fs::read(&partial_out)?;
    let topics: BTreeSet<String> = ::mcap::MessageStream::new(&bytes)?
        .collect::<Result<Vec<_>, _>>()?
        .into_iter()
        .map(|m| m.channel.topic.clone())
        .collect();
    assert!(topics.contains("/moq/lease"));
    assert!(topics.contains("/char_packet"));
    assert!(!topics.contains("/unflushed"));
    assert!(!topics.contains("/empty_schema"));
    Ok(())
}
