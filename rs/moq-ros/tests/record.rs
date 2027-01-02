//! Process-level flight recorder test. Set MOQ_TEST_RELAY to a standalone
//! moq-relay TCP URL to exercise the same flow through the deployed relay.
#![cfg(unix)]

use futures_util::StreamExt;
use moq_ros_dds::{RawCdrAdapter, dds_topic_name, dds_type_name, open_rtps_participant};
use moq_ros_rattle::CompiledSchema;
use rustdds::{StatusEvented, dds::statusevents::DataWriterStatus};
use serde_json::{Value, json};
use std::{collections::BTreeMap, fs, path::Path, process::Command, time::Duration};

// A 32x32 black frame, x264 Annex B SPS, PPS and IDR (SEI removed).
const H264: &[u8] = &[
    0, 0, 0, 1, 0x67, 0x64, 0, 10, 0xac, 0xd9, 0x49, 0x6c, 4, 0x40, 0, 0, 3, 0, 0x40, 0, 0, 0x0c,
    0x83, 0xc4, 0x89, 0x65, 0x80, 0, 0, 0, 1, 0x68, 0xeb, 0xe3, 0xcb, 0x22, 0xc0, 0, 0, 1, 0x65,
    0x88, 0x84, 0, 0x2b, 0xff, 0xfe, 0xf6, 0x73, 0x7c, 10, 0x6b, 0x6d, 0xb0, 0x95, 0x2c, 0x55,
    0x98, 0xff,
];

#[path = "common/dds.rs"]
mod dds;
#[path = "common/process.rs"]
mod process;
use process::Process;

fn start(domain: u32, args: &[&str]) -> Process {
    Process(
        Command::new(env!("CARGO_BIN_EXE_moq-ros"))
            .args(args)
            .env("ROS_DOMAIN_ID", domain.to_string())
            .env("ROS_LOCALHOST_ONLY", "1")
            .env_remove("AMENT_PREFIX_PATH")
            .env_remove("MOQ_TOKEN")
            .spawn()
            .unwrap(),
    )
}

async fn connect(
    url: &str,
    commands: moq_net::origin::Producer,
) -> (moq_tokio::Connection, moq_net::broadcast::Consumer) {
    let origin = moq_tokio::origin::spawn();
    let connection = moq_tokio::connect::Config::default()
        .init(Default::default())
        .unwrap()
        .with_publisher(commands.consume())
        .with_subscriber(origin.clone())
        .connect(url.parse::<url::Url>().unwrap())
        .await
        .unwrap();
    let robot = origin
        .consume()
        .follow("ros", None)
        .unwrap()
        .available()
        .await
        .unwrap()
        .unwrap();
    (connection, robot)
}

fn video_schema() -> CompiledSchema {
    CompiledSchema::new(
        "foxglove_msgs/msg/CompressedVideo",
        "builtin_interfaces/Time timestamp\nstring frame_id\nuint8[] data\nstring format",
        "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec",
    )
    .unwrap()
}

fn next_tick() -> Vec<u8> {
    vec![0, 1, 0, 0, 43, 0, 0, 0]
}

fn verify(
    file: &Path,
    samples: &BTreeMap<&str, Vec<u8>>,
    lease: &[(u64, Value)],
) -> Vec<(u64, String, Vec<u8>)> {
    let bytes = fs::read(file).unwrap();
    let mut messages = vec![];
    let mut leases: Vec<(u64, Value)> = vec![];
    let mut videos = 0;
    let mut topics = BTreeMap::new();
    let mut ticks = vec![];
    let mut sequences = BTreeMap::new();
    for message in mcap::MessageStream::new(&bytes).unwrap() {
        let message = message.unwrap();
        let channel = &message.channel;
        let seq = sequences.entry(channel.id).or_insert(0u32);
        *seq += 1;
        assert_eq!(message.sequence, *seq);
        let name = &channel.topic;
        assert_eq!(message.log_time, message.publish_time);
        messages.push((message.log_time, name.clone(), message.data.to_vec()));
        if name == "/moq/lease" {
            assert_eq!(channel.message_encoding, "json");
            leases.push((
                message.log_time,
                serde_json::from_slice(&message.data).unwrap(),
            ));
            continue;
        }
        let schema = channel.schema.as_ref().unwrap();
        assert_eq!(schema.encoding, "ros2msg");
        assert_eq!(channel.message_encoding, "cdr");
        match name.as_str() {
            "/ticks" | "/tf_static" | "/front" => {
                let expected = match name.as_str() {
                    "/ticks" => "std_msgs/msg/UInt32",
                    "/front" => "foxglove_msgs/msg/CompressedVideo",
                    _ => "tf2_msgs/msg/TFMessage",
                };
                assert_eq!(schema.name, expected);
                if name == "/ticks" {
                    ticks.push(message.data.to_vec());
                } else {
                    topics.insert(name.clone(), message.data.to_vec());
                }
            }
            _ => {
                assert!(
                    name.starts_with("/cam/") && name.ends_with("/video"),
                    "{name}"
                );
                assert_eq!(schema.name, "foxglove_msgs/msg/CompressedVideo");
                let decoded: Value =
                    serde_json::from_str(&video_schema().decode(&message.data).unwrap()).unwrap();
                assert_eq!(decoded["frame_id"], "lens");
                assert_eq!(decoded["format"], "h264");
                let data: Vec<u8> = serde_json::from_value(decoded["data"].clone()).unwrap();
                assert!(data.ends_with(&H264[39..]));
                assert_eq!(
                    decoded["timestamp"]["sec"],
                    message.log_time / 1_000_000_000
                );
                assert_eq!(
                    decoded["timestamp"]["nanosec"],
                    message.log_time % 1_000_000_000
                );
                videos += 1;
            }
        }
    }
    assert_eq!(leases, lease);
    assert_eq!(videos, 1);
    for (name, data) in samples {
        if *name == "/ticks" {
            assert_eq!(ticks, [data.clone(), next_tick()]);
        } else {
            assert_eq!(topics[*name], *data);
        }
    }
    assert_eq!(messages.len(), samples.len() + 1 + lease.len() + videos);
    assert!(messages.windows(2).all(|w| w[0].0 <= w[1].0));
    messages
}

// One directory per archived track, one numeric object key per flush.
// A busy catalog must never stand in for a late video frame or ROS sample.
fn flushed_tracks(dir: &Path) -> usize {
    let Ok(entries) = fs::read_dir(dir) else {
        return 0;
    };
    let mut count = 0;
    for entry in entries.flatten() {
        if entry.path().is_dir() {
            count += flushed_tracks(&entry.path());
        } else if entry
            .file_name()
            .to_string_lossy()
            .starts_with(|c: char| c.is_ascii_digit())
        {
            return 1;
        }
    }
    count
}

fn flushed_schema_tracks(ros_dir: &Path) -> usize {
    let Ok(entries) = fs::read_dir(ros_dir) else {
        return 0;
    };
    let mut count = 0;
    for entry in entries.flatten() {
        let name = entry.file_name();
        if entry.path().is_dir()
            && name.to_string_lossy().starts_with("schema%2F")
            && flushed_tracks(&entry.path()) > 0
        {
            count += 1;
        }
    }
    count
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn flight_recorder() {
    // The ring itself sets the deadline for retrieving the initial state.
    tokio::time::timeout(Duration::from_secs(30), round_trip())
        .await
        .unwrap();
}

async fn round_trip() {
    let domain = dds::claim_dds_domain();
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path();
    for (ty, msg) in [
        ("std_msgs/msg/UInt32", "uint32 data"),
        (
            "tf2_msgs/msg/TFMessage",
            "geometry_msgs/TransformStamped[] transforms",
        ),
        (
            "geometry_msgs/msg/TransformStamped",
            "std_msgs/Header header\nstring child_frame_id\ngeometry_msgs/Transform transform",
        ),
        (
            "geometry_msgs/msg/Transform",
            "geometry_msgs/Vector3 translation\ngeometry_msgs/Quaternion rotation",
        ),
        (
            "geometry_msgs/msg/Vector3",
            "float64 x\nfloat64 y\nfloat64 z",
        ),
        (
            "geometry_msgs/msg/Quaternion",
            "float64 x\nfloat64 y\nfloat64 z\nfloat64 w",
        ),
        (
            "std_msgs/msg/Header",
            "builtin_interfaces/Time stamp\nstring frame_id",
        ),
        ("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec"),
        (
            "foxglove_msgs/msg/CompressedVideo",
            "builtin_interfaces/Time timestamp\nstring frame_id\nuint8[] data\nstring format",
        ),
    ] {
        let path = dir.join(ty).with_extension("msg");
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, msg).unwrap();
    }
    let (_relay, relay_url) = match std::env::var("MOQ_TEST_RELAY") {
        Ok(url) => (None, url),
        Err(_) => {
            let (relay, addr) = process::relay().await;
            (Some(relay), format!("tcp://{addr}"))
        }
    };
    let url = format!("{relay_url}/live");
    let up = start(
        domain.id(),
        &[
            "up",
            &url,
            "--ring",
            "30s",
            "--msg-path",
            dir.to_str().unwrap(),
        ],
    );
    let dds = open_rtps_participant(&domain.dds_config()).unwrap();
    let publisher = dds.create_publisher(&Default::default()).unwrap();
    let mut writers = vec![];
    let mut samples = BTreeMap::new();
    let frame = json!({
        "timestamp": {"sec": 0, "nanosec": 0},
        "frame_id": "lens", "format": "h264",
        "data": {"offset": 0, "length": H264.len()}
    });
    let mut video = video_schema()
        .encode_with_blobs(&frame.to_string(), H264)
        .unwrap();
    // Supply the alignment bytes RTPS puts on the wire so exact equality includes them.
    video.resize(video.len().next_multiple_of(4), 0);
    for (name, ty, data) in [
        (
            "/ticks",
            "std_msgs/msg/UInt32",
            vec![0, 1, 0, 0, 42, 0, 0, 0],
        ),
        (
            "/tf_static",
            "tf2_msgs/msg/TFMessage",
            vec![0, 1, 0, 0, 0, 0, 0, 0],
        ),
        ("/front", "foxglove_msgs/msg/CompressedVideo", video),
        ("/idle", "std_msgs/msg/UInt32", vec![]),
    ] {
        let mut qos = rustdds::QosPolicyBuilder::new()
            .reliable(Duration::from_millis(100).into())
            .history(rustdds::dds::qos::policy::History::KeepLast { depth: 2 });
        if name == "/tf_static" {
            qos = qos.durability(rustdds::dds::qos::policy::Durability::TransientLocal)
        }
        let qos = qos.build();
        let topic = dds
            .create_topic(
                dds_topic_name(name).unwrap(),
                dds_type_name(ty).unwrap(),
                &qos,
                rustdds::TopicKind::NoKey,
            )
            .unwrap();
        let writer = publisher
            .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos))
            .unwrap();
        writers.push((writer, name));
        if name != "/idle" {
            samples.insert(name, data);
        }
    }
    for (writer, name) in &writers {
        let mut status = writer.as_async_status_stream();
        loop {
            if let DataWriterStatus::PublicationMatched { current, .. } =
                status.next().await.unwrap()
                && current.count() > 0
            {
                break;
            }
        }
        if *name == "/idle" {
            continue;
        }
        writer.write(samples[name].clone(), None).unwrap();
        eprintln!("sent {name} with zero relay viewers");
    }

    let commands = moq_tokio::origin::spawn();
    let (_conn, ros) = connect(&url, commands.clone()).await;
    // Confirm the first, viewer-free publication before sending the second.
    // This separates DDS history pressure from recorder history retention.
    let track = moq_ros_dds::ros_bridge::track_path(b"", b"/ticks");
    let mut ticks = ros
        .track(track.strip_prefix("ros/").unwrap())
        .unwrap()
        .subscribe(None)
        .await
        .unwrap()
        .ordered();
    let first_tick = ticks
        .next_group()
        .await
        .unwrap()
        .unwrap()
        .read_frame()
        .await
        .unwrap()
        .unwrap();
    assert_eq!(first_tick.payload, samples["/ticks"]);
    writers
        .iter()
        .find(|(_, name)| *name == "/ticks")
        .unwrap()
        .0
        .write(next_tick(), None)
        .unwrap();
    let second_tick = ticks
        .next_group()
        .await
        .unwrap()
        .unwrap()
        .read_frame()
        .await
        .unwrap()
        .unwrap();
    assert_eq!(second_tick.payload, next_tick());
    drop(ticks);
    let mut lease =
        moq_json::snapshot::Consumer::<Value>::new(ros.track("lease").unwrap(), Default::default());
    let first = lease.next().await.unwrap().unwrap();
    let live_id = ros.info().identity.as_ref().unwrap();
    assert!(!live_id.is_minted());
    assert_eq!(first.value["broadcast_identity"], live_id.as_str());
    let mut catalog = moq_json::snapshot::Consumer::<Value>::new(
        ros.track("catalog").unwrap(),
        Default::default(),
    );
    let clock = catalog.next().await.unwrap().unwrap().value["clock"]["unix_origin_us"]
        .as_u64()
        .unwrap()
        * 1000;
    let mut expected = vec![(clock + first.at.as_nanos().unwrap() as u64, first.value)];
    let route = commands
        .route(".ros/cmd/rank-3/recorder", Default::default())
        .unwrap();
    let mut control = route
        .broadcast()
        .create_track(
            "lease",
            moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO),
        )
        .unwrap();
    for (n, kind) in ["claim", "estop"].into_iter().enumerate() {
        control
            .write_frame(moq_net::frame::Frame::new(
                moq_net::Timestamp::from_micros(n as u64 + 1).unwrap(),
                serde_json::to_vec(&json!({"kind":kind})).unwrap(),
            ))
            .unwrap();
        let event = lease.next().await.unwrap().unwrap();
        assert_eq!(event.value["estop"], kind == "estop");
        if kind == "claim" {
            assert_ne!(event.value["owner"], 0);
        }
        expected.push((clock + event.at.as_nanos().unwrap() as u64, event.value));
    }
    let times = [first_tick.timestamp.value(), second_tick.timestamp.value()];
    inspect_mcp(&url, false, &times);
    let dump = dir.join("dump.mcap");
    eprintln!("dumping history");
    let mut process = start(
        domain.id(),
        &[
            "dump",
            &url,
            "--from",
            "-30s",
            "--to",
            "now",
            "--out",
            dump.to_str().unwrap(),
        ],
    );
    let mut tick = tokio::time::interval(Duration::from_millis(20));
    while process.0.try_wait().unwrap().is_none() {
        tick.tick().await;
    }
    assert!(process.0.wait().unwrap().success());
    let dumped = verify(&dump, &samples, &expected);
    let root = dir.join("recording");
    let store = url::Url::from_directory_path(&root).unwrap();
    let mut record = start(
        domain.id(),
        &[
            "record",
            &url,
            "--store",
            store.as_str(),
            "--retention",
            "60s",
        ],
    );
    // Wait for the archive's own flush of every ROS topic, schema track, catalog,
    // lease, and camera track before requesting a clean shutdown. No assumptions
    // about object upload latency. Three topics plus three unique `schema/<RIHS01>`
    // tracks plus catalog and lease. The mux emits Hang and MSF catalogs alongside
    // the single video track.
    while flushed_tracks(&root.join("ros")) < samples.len() + 2 + 3
        || flushed_schema_tracks(&root.join("ros")) < 3
        || flushed_tracks(&root.join("cam")) < 3
    {
        assert!(record.0.try_wait().unwrap().is_none());
        tick.tick().await;
    }
    assert!(
        Command::new("kill")
            .args(["-TERM", &record.0.id().to_string()])
            .status()
            .unwrap()
            .success()
    );
    while record.0.try_wait().unwrap().is_none() {
        tick.tick().await;
    }
    assert!(record.0.wait().unwrap().success());
    drop(up);
    // SIGTERM should seal the store. A crash after the last flush but
    // before writing this marker must also leave recoverable history.
    let marker = root.join("ros/.end");
    assert!(marker.exists());
    fs::remove_file(marker).unwrap();
    let export = dir.join("export.mcap");
    let scratch = dir.join("scratch");
    fs::create_dir(&scratch).unwrap();
    let mut exporting = start(
        domain.id(),
        &[
            "export",
            "mcap",
            store.as_str(),
            "--out",
            export.to_str().unwrap(),
            "--scratch-dir",
            scratch.to_str().unwrap(),
            "--zstd",
        ],
    );
    while exporting.0.try_wait().unwrap().is_none() {
        tick.tick().await;
    }
    assert!(exporting.0.wait().unwrap().success());
    assert_eq!(verify(&export, &samples, &expected), dumped);
    assert_eq!(scratch.read_dir().unwrap().count(), 0);
    let replay_url = format!("{relay_url}/replay");
    let _replay = start(
        domain.id(),
        &["replay", store.as_str(), "--url", &replay_url],
    );
    let (_replay_conn, recorded) = connect(&replay_url, moq_tokio::origin::spawn()).await;
    let replay_id = recorded.info().identity.as_ref().unwrap();
    assert!(!replay_id.is_minted());
    assert_ne!(replay_id, live_id);
    let mut reader = recorded
        .track("lease")
        .unwrap()
        .subscribe(
            moq_net::track::Subscription::default()
                .with_ranges([moq_net::track::Start::Time(0).into()]),
        )
        .await
        .unwrap()
        .ordered();
    let mut history = vec![];
    while let Some(mut group) = reader.next_group().await.unwrap() {
        while let Some(frame) = group.read_frame().await.unwrap() {
            history.push((
                clock + frame.timestamp.as_nanos().unwrap() as u64,
                serde_json::from_slice::<Value>(&frame.payload).unwrap(),
            ));
        }
    }
    assert_eq!(history, expected);
    inspect_mcp(&replay_url, true, &times);

    let qos = rustdds::QosPolicyBuilder::new()
        .history(rustdds::dds::qos::policy::History::KeepLast { depth: 2 })
        .build();
    let topic = dds
        .create_topic(
            dds_topic_name("/past/ticks").unwrap(),
            dds_type_name("std_msgs/msg/UInt32").unwrap(),
            &qos,
            rustdds::TopicKind::NoKey,
        )
        .unwrap();
    let subscriber = dds.create_subscriber(&Default::default()).unwrap();
    let mut stream = subscriber
        .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos))
        .unwrap()
        .async_sample_stream();
    let _join = start(
        domain.id(),
        &[
            "join",
            &replay_url,
            "--prefix",
            "/past",
            "--msg-path",
            dir.to_str().unwrap(),
        ],
    );
    for data in [samples["/ticks"].clone(), next_tick()] {
        assert_eq!(stream.next().await.unwrap().unwrap().into_value(), data);
    }
    foxglove(&replay_url, domain.id(), &dumped).await;
}

/// A stock Foxglove client plays the recording through the bridge. Writes are
/// allowed to check that the ended lease does not cut the client off either.
async fn foxglove(url: &str, domain: u32, recorded: &[(u64, String, Vec<u8>)]) {
    use futures_util::SinkExt;
    use tokio_tungstenite::tungstenite::{Message, client::IntoClientRequest};
    let address = std::net::TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .to_string();
    let _bridge = start(
        domain,
        &["foxglove", url, "--listen", &address, "--allow-write"],
    );
    while tokio::net::TcpStream::connect(&address).await.is_err() {
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    let mut request = format!("ws://{address}").into_client_request().unwrap();
    request
        .headers_mut()
        .insert("Sec-WebSocket-Protocol", "foxglove.sdk.v1".parse().unwrap());
    let (mut socket, _) = tokio_tungstenite::connect_async(request).await.unwrap();
    let wanted = ["/ticks", "/tf_static", "/cam/front/video"];
    let expected = |name: &str| -> Vec<(u64, Vec<u8>)> {
        recorded
            .iter()
            .filter(|(_, topic, _)| {
                topic == name || (name.starts_with("/cam") && topic.starts_with("/cam/"))
            })
            .map(|(time, _, data)| (*time, data.clone()))
            .collect()
    };
    let mut received: BTreeMap<u32, Vec<(u64, Vec<u8>)>> = BTreeMap::new();
    let mut read_only = false;
    // A panel opened before the bridge learns that the recording ended may show
    // its newest sample first, so compare how each one finished.
    while !read_only
        || received.len() < wanted.len()
        || (0u32..)
            .zip(wanted)
            .any(|(id, name)| !received[&id].ends_with(&expected(name)))
    {
        match socket.next().await.unwrap().unwrap() {
            Message::Text(text) => {
                let message: Value = serde_json::from_str(&text).unwrap();
                eprintln!("foxglove {}", message["op"]);
                match message["op"].as_str().unwrap() {
                    "advertise" => {
                        let subscriptions: Vec<_> = (0u32..)
                            .zip(wanted)
                            .map(|(id, name)| {
                                let channel = message["channels"]
                                    .as_array()
                                    .unwrap()
                                    .iter()
                                    .find(|channel| {
                                        let topic = channel["topic"].as_str().unwrap();
                                        topic == name
                                            || (name.starts_with("/cam")
                                                && topic.ends_with("/compressed_video"))
                                    })
                                    .unwrap_or_else(|| panic!("{name} in {message}"));
                                json!({"id": id, "channelId": channel["id"]})
                            })
                            .collect();
                        let subscribe = json!({"op":"subscribe","subscriptions":subscriptions});
                        socket
                            .send(Message::Text(subscribe.to_string().into()))
                            .await
                            .unwrap();
                    }
                    "serverInfo" => {
                        assert_eq!(message["capabilities"], json!([]));
                        read_only = true;
                    }
                    "advertiseServices" => panic!("replay advertised services"),
                    "status" => assert_eq!(message["level"], 1, "{message}"),
                    _ => {}
                }
            }
            Message::Binary(data) => {
                let id = u32::from_le_bytes(data[1..5].try_into().unwrap());
                let time = u64::from_le_bytes(data[5..13].try_into().unwrap());
                received
                    .entry(id)
                    .or_default()
                    .push((time, data[13..].to_vec()));
            }
            Message::Ping(_) => socket.flush().await.unwrap(),
            message => panic!("the bridge closed the recording: {message:?}"),
        }
    }
}

/// Check the same clock samples on a live ring and the replay of that ring.
fn inspect_mcp(url: &str, replay: bool, times: &[u64]) {
    use std::io::{BufRead, BufReader, Write};
    use std::process::Stdio;
    let mut process = Process(
        Command::new(env!("CARGO_BIN_EXE_moq-ros"))
            .args(["mcp", url])
            .env_remove("MOQ_TOKEN")
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap(),
    );
    let mut stdout = BufReader::new(process.0.stdout.take().unwrap());
    let mut stdin = process.0.stdin.take().unwrap();
    let mut rpc = |method: &str, params: Value| {
        writeln!(
            stdin,
            "{}",
            json!({"jsonrpc":"2.0","id":1,"method":method,"params":params})
        )
        .unwrap();
        let mut line = String::new();
        stdout.read_line(&mut line).unwrap();
        let mut reply: Value = serde_json::from_str(&line).unwrap();
        assert_eq!(reply["id"], 1, "{reply}");
        assert!(reply.get("error").is_none(), "{reply}");
        reply["result"].take()
    };
    assert_eq!(
        rpc("initialize", json!({}))["capabilities"]["resources"]["subscribe"],
        true
    );
    let tools = rpc("tools/list", json!({}));
    assert_eq!(tools["tools"].as_array().unwrap().len(), 7);
    for name in [
        "teleop_cmd",
        "estop",
        "service_call",
        "action_start",
        "action_status",
        "action_cancel",
        "topic_publish",
    ] {
        assert!(
            tools["tools"]
                .as_array()
                .unwrap()
                .iter()
                .all(|t| t["name"] != name)
        );
        assert_eq!(rpc("tools/call", json!({"name":name}))["isError"], true);
    }
    assert_eq!(
        rpc("resources/list", json!({}))["resources"]
            .as_array()
            .unwrap()
            .len(),
        2
    );
    let escaped = moq_ros_dds::ros_bridge::escape_topic(b"/ticks");
    let resource = rpc(
        "resources/read",
        json!({"uri":format!("ros://robot/topic/{escaped}")}),
    );
    let data: Value =
        serde_json::from_str(resource["contents"][0]["text"].as_str().unwrap()).unwrap();
    let reason = if replay {
        "HISTORICAL"
    } else {
        "PREDATES_LEASE_TRANSITION"
    };
    assert_eq!(data["fence_reason"], reason, "{data}");
    let mut call = |name: &str, args: Value| {
        let result = rpc("tools/call", json!({"name":name,"arguments":args}));
        assert_ne!(result["isError"], true, "{name} {args} failed {result}");
        result
    };
    let info = call("topic_info", json!({"name":"/ticks"}));
    assert!(info["structuredContent"]["json_schema"]["properties"]["data"].is_object());
    let history = call("topic_history", json!({"topic":"/ticks","from":0}));
    let data = &history["structuredContent"];
    assert_eq!(data["fence_reason"], "HISTORICAL");
    assert_eq!(data["samples"].as_array().unwrap().len(), 2, "{data}");
    for (i, t) in times.iter().enumerate() {
        assert_eq!(data["samples"][i]["media_ts"], *t);
        assert_eq!(data["samples"][i]["data"]["data"], 42 + i);
    }
    let leases = call("lease_status", json!({"from":0}));
    let transitions = &leases["structuredContent"]["samples"];
    assert_eq!(transitions.as_array().unwrap().len(), 3, "{leases}");
    assert_eq!(transitions[2]["data"]["estop"], true);
    let stamp = transitions[2]["media_ts"].as_u64().unwrap();
    let latest = call("camera_snapshot", json!({"camera":"/front"}));
    assert_eq!(latest["structuredContent"]["fence_reason"], reason);
    assert_eq!(latest["content"][1]["mimeType"], "image/jpeg");
    let camera_ts = latest["structuredContent"]["media_ts"].as_u64().unwrap();
    assert!(camera_ts < stamp);
    let strip = call(
        "camera_snapshot",
        json!({"camera":"/front","from":camera_ts,"to":stamp,"max_frames":8,"format":"png","max_width":16}),
    );
    assert_eq!(strip["content"][1]["mimeType"], "image/png");
    assert_eq!(strip["structuredContent"]["frames"][0]["width"], 16);
    assert_eq!(strip["structuredContent"]["media_ts"], camera_ts);
    assert_eq!(strip["structuredContent"]["fence_reason"], "HISTORICAL");
    drop(stdin);
    assert!(process.0.wait().unwrap().success());
}
