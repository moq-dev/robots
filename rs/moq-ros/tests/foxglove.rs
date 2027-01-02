//! Run with MOQ_RELAY_BIN pointing at moq-relay 0.22.6. The ROS peer is
//! RustDDS so this exercises the actual CLI without a ROS installation.
use futures_util::{SinkExt, StreamExt};
use moq_ros_dds::{DdsConfig, RawCdrAdapter, SchemaCatalog, open_rtps_participant, rpc::RpcCdr};
use moq_ros_rattle::CompiledSchema;
use rustdds::dds::statusevents::{DataWriterStatus, StatusEvented};
use serde_json::{Value, json};
use std::{process::Command, time::Duration};
use tokio_tungstenite::{
    MaybeTlsStream, WebSocketStream, connect_async,
    tungstenite::{Error, Message, client::IntoClientRequest},
};

const BIN: &str = env!("CARGO_BIN_EXE_moq-ros");
const SCHEMAS: &str = "../../tests/fixtures/ros_schema/jazzy/official";
type Socket = WebSocketStream<MaybeTlsStream<tokio::net::TcpStream>>;
type Publisher = rustdds::no_key::DataWriter<Vec<u8>, RawCdrAdapter>;

#[path = "common/process.rs"]
mod process;
use process::{Process, start};

async fn bridge(url: &str, args: &[&str]) -> (Process, String) {
    let (child, address) = start(
        Command::new(BIN)
            .args(["foxglove", url, "--listen", "127.0.0.1:0"])
            .args(args),
        "foxglove listening",
    )
    .await;
    (child, format!("ws://{address}"))
}

async fn connect(url: &str, protocol: &str, origin: &str) -> Result<Socket, Error> {
    let mut request = url.into_client_request()?;
    request
        .headers_mut()
        .insert("Sec-WebSocket-Protocol", protocol.parse().unwrap());
    if !origin.is_empty() {
        request
            .headers_mut()
            .insert("Origin", origin.parse().unwrap());
    }
    let (socket, headers) = connect_async(request).await?;
    assert_eq!(headers.headers()["Sec-WebSocket-Protocol"], protocol);
    Ok(socket)
}

async fn receive(socket: &mut Socket) -> Message {
    loop {
        match socket.next().await.unwrap().unwrap() {
            Message::Ping(_) => socket.flush().await.unwrap(),
            msg => return msg,
        }
    }
}
async fn control(socket: &mut Socket) -> Value {
    let msg = receive(socket).await;
    let value: Value = serde_json::from_str(msg.to_text().unwrap()).unwrap();
    eprintln!("control {}", value["op"]);
    value
}

async fn send(socket: &mut Socket, value: Value) {
    socket
        .send(Message::Text(value.to_string().into()))
        .await
        .unwrap();
}

async fn matched(writer: &Publisher, expected: i32) {
    let mut events = writer.as_async_status_stream();
    while let Some(event) = events.next().await {
        if let DataWriterStatus::PublicationMatched { current, .. } = event {
            assert_eq!(current.count(), expected);
            return;
        }
    }
    panic!("DDS writer closed");
}

fn call(id: u32) -> Message {
    Message::Binary(
        [
            &[2][..],
            &id.to_le_bytes(),
            &7u32.to_le_bytes(),
            &3u32.to_le_bytes(),
            b"cdr",
            &[0, 1, 0, 0, 1],
        ]
        .concat()
        .into(),
    )
}

fn advertise(topic: &str, schema: &str) -> Value {
    json!({"op":"advertise","channels":[{"id":9,"topic":topic,"encoding":"cdr","schemaName":schema}]})
}
fn publish(cdr: &[u8]) -> Message {
    Message::Binary([&[1, 9, 0, 0, 0][..], cdr].concat().into())
}

async fn read_only(
    url: &str,
    protocol: &str,
    prefix: &str,
    chatter: &Publisher,
    camera: &Publisher,
) {
    let raw_name = format!("/{prefix}/chatter");
    let video_name = format!("/{prefix}/image/compressed_video");
    for origin in [
        "https://app.foxglove.dev.attacker.invalid",
        "null",
        "file://",
    ] {
        let error = connect(url, protocol, origin).await.unwrap_err();
        assert!(matches!(error,Error::Http(response) if response.status()==403));
    }
    for origin in ["", "foxglove://studio", "lichtblick://studio"] {
        let mut desktop = connect(url, protocol, origin).await.unwrap();
        assert_eq!(control(&mut desktop).await["op"], "serverInfo");
        desktop.close(None).await.unwrap();
    }
    let mut socket = connect(
        url,
        protocol,
        if protocol == "foxglove.sdk.v1" {
            "https://app.foxglove.dev"
        } else {
            "https://lichtblick-suite.github.io"
        },
    )
    .await
    .unwrap();
    let info = control(&mut socket).await;
    assert_eq!(info["op"], "serverInfo");
    assert_eq!(info["capabilities"], json!([]));
    let (mut raw, mut video) = (None, None);
    while raw.is_none() || video.is_none() {
        let message = control(&mut socket).await;
        assert_eq!(message["op"], "advertise");
        for channel in message["channels"].as_array().unwrap() {
            assert_eq!(channel["encoding"], "cdr");
            assert_eq!(channel["schemaEncoding"], "ros2msg");
            match channel["topic"].as_str().unwrap() {
                name if name == raw_name => {
                    assert_eq!(channel["schema"], "string data\n");
                    raw = channel["id"].as_u64();
                }
                name if name == video_name => {
                    assert_eq!(channel["schemaName"], "foxglove_msgs/msg/CompressedVideo");
                    assert!(
                        channel["schema"]
                            .as_str()
                            .unwrap()
                            .contains("MSG: builtin_interfaces/msg/Time")
                    );
                    video = channel["id"].as_u64();
                }
                _ => {}
            }
        }
    }
    let cdr = b"\0\x01\0\0\x04\0\0\0hi!\0";
    send(&mut socket, advertise(&raw_name, "std_msgs/msg/String")).await;
    socket.send(publish(cdr)).await.unwrap();
    socket.send(call(1)).await.unwrap();
    for _ in 0..2 {
        let status = control(&mut socket).await;
        assert_eq!(status["op"], "status");
        assert_eq!(status["level"], 2);
        assert!(status["message"].as_str().unwrap().contains("read-only"));
    }
    let failure = control(&mut socket).await;
    assert_eq!(failure["op"], "serviceCallFailure");
    assert_eq!(failure["serviceId"], 1);
    assert_eq!(failure["callId"], 7);
    assert!(failure["message"].as_str().unwrap().contains("read-only"));
    for writer in [chatter, camera] {
        assert!(
            writer.try_recv_status().is_none(),
            "unexpected upstream demand"
        );
    }
    send(
        &mut socket,
        json!({"op":"subscribe","subscriptions":[{"id":42,"channelId":raw}]}),
    )
    .await;
    matched(chatter, 1).await;
    assert!(camera.try_recv_status().is_none());
    chatter.write(cdr.to_vec(), None).unwrap();
    let result = receive(&mut socket).await.into_data();
    assert_eq!(&result[..5], &[1, 42, 0, 0, 0]);
    assert_eq!(&result[13..], cdr);
    assert!(u64::from_le_bytes(result[5..13].try_into().unwrap()) > 1_000_000_000_000_000_000);
    send(
        &mut socket,
        json!({"op":"unsubscribe","subscriptionIds":[42]}),
    )
    .await;
    matched(chatter, 0).await;
    send(
        &mut socket,
        json!({"op":"subscribe","subscriptions":[{"id":42,"channelId":video}]}),
    )
    .await;
    matched(camera, 1).await;
    let schema = SchemaCatalog::from_prefixes([SCHEMAS])
        .unwrap()
        .compiled("sensor_msgs/msg/Image")
        .unwrap();
    // Force a new encoder generation without closing the panel.
    for width in [320, 640] {
        eprintln!("camera width {width}");
        let data = vec![90; width * 240 * 3];
        let meta = json!({"header":{"stamp":{"sec":1,"nanosec":0},"frame_id":"lens"},"height":240,"width":width,
        "encoding":"rgb8","is_bigendian":0,"step":width * 3,"data":{"offset":0,"length":data.len()}});
        camera
            .write(
                schema.encode_with_blobs(&meta.to_string(), &data).unwrap(),
                None,
            )
            .unwrap();
        let result = receive(&mut socket).await.into_data();
        assert_eq!(&result[..5], &[1, 42, 0, 0, 0]);
        let video = CompiledSchema::new(
            "foxglove_msgs/msg/CompressedVideo",
            "builtin_interfaces/Time timestamp\nstring frame_id\nuint8[] data\nstring format",
            "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec",
        )
        .unwrap();
        let cdr = &result[13..];
        let meta: Value = serde_json::from_str(&video.decode_metadata(cdr).unwrap()).unwrap();
        assert_eq!(meta["frame_id"], "lens");
        assert_eq!(meta["format"], "h264");
        let offset = meta["data"]["offset"].as_u64().unwrap() as usize;
        let payload = &cdr[offset..offset + meta["data"]["length"].as_u64().unwrap() as usize];
        // Annex B parameter sets and an IDR in the first access unit.
        for nal in [7, 8, 5] {
            assert!(
                payload
                    .windows(4)
                    .any(|p| p[..3] == [0, 0, 1] && p[3] & 31 == nal),
                "missing H.264 NAL {nal}"
            );
        }
    }
    send(
        &mut socket,
        json!({"op":"unsubscribe","subscriptionIds":[42]}),
    )
    .await;
    matched(camera, 0).await;
    socket.close(None).await.unwrap();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
#[ignore = "requires moq-relay 0.22.6 on PATH or MOQ_RELAY_BIN"]
async fn live_foxglove_contract() {
    tokio::time::timeout(Duration::from_secs(60), contract())
        .await
        .expect("live ROS bridge stalled");
}

async fn robot(url: &str) -> Process {
    let config = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(
        config.path(),
        r#"include_prefixes = ["/"]
           publish_topics = ["/", "/command", "/robot/cmd_vel", "/steering"]"#,
    )
    .unwrap();
    let (up, _) = start(
        Command::new(BIN)
            .args(["up", url, "--rmw", "dds", "--msg-path", SCHEMAS, "--config"])
            .arg(config.path())
            .env("ROS_DOMAIN_ID", "94")
            .env("ROS_LOCALHOST_ONLY", "1"),
        "up connected",
    )
    .await;
    up
}

async fn contract() {
    let (_relay, addr) = process::relay().await;
    let url = format!("tcp://{addr}");
    let node = open_rtps_participant(&DdsConfig {
        domain_id: 94,
        localhost_only: true,
        ..Default::default()
    })
    .unwrap();
    let qos = rustdds::QosPolicyBuilder::new()
        .reliable(Duration::from_millis(100).into())
        .history(rustdds::dds::qos::policy::History::KeepLast { depth: 8 })
        .build();
    let topic = |name: &str, ty: &str| {
        node.create_topic(name.into(), ty.into(), &qos, rustdds::TopicKind::NoKey)
            .unwrap()
    };
    let publisher = node.create_publisher(&qos).unwrap();
    let subscriber = node.create_subscriber(&qos).unwrap();
    // A second subscriber to the same track can receive the previous
    // panel's retained GOP. Give each protocol its own cold sources.
    let sources = [
        ("foxglove.sdk.v1", "sdk"),
        ("foxglove.websocket.v1", "legacy"),
    ]
    .map(|(protocol, prefix)| {
        let writer = |name, ty| {
            publisher
                .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(
                    &topic(&format!("rt/{prefix}/{name}"), ty),
                    Some(qos.clone()),
                )
                .unwrap()
        };
        (
            protocol,
            prefix,
            writer("chatter", "std_msgs::msg::dds_::String_"),
            writer("image", "sensor_msgs::msg::dds_::Image_"),
        )
    });
    let mut commands = subscriber
        .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(
            &topic("rt/command", "std_msgs::msg::dds_::String_"),
            Some(qos.clone()),
        )
        .unwrap()
        .async_bare_sample_stream();
    let _namespaced = subscriber
        .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(
            &topic("rt/robot/cmd_vel", "std_msgs::msg::dds_::String_"),
            Some(qos.clone()),
        )
        .unwrap();
    let _steering = subscriber
        .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(
            &topic("rt/steering", "geometry_msgs::msg::dds_::Twist_"),
            Some(qos.clone()),
        )
        .unwrap();
    let mut twists = subscriber
        .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(
            &topic("rt/cmd_vel", "geometry_msgs::msg::dds_::Twist_"),
            Some(qos.clone()),
        )
        .unwrap()
        .async_bare_sample_stream();
    let mut requests = subscriber
        .create_datareader_no_key::<Vec<u8>, RpcCdr>(
            &topic("rq/setRequest", "std_srvs::srv::dds_::SetBool_Request_"),
            Some(qos.clone()),
        )
        .unwrap()
        .async_sample_stream();
    let replies = publisher
        .create_datawriter_no_key::<Vec<u8>, RpcCdr>(
            &topic("rr/setReply", "std_srvs::srv::dds_::SetBool_Response_"),
            Some(qos.clone()),
        )
        .unwrap();
    let up = robot(&url).await;
    let (_read, url_read) = bridge(&url, &[]).await;
    let (_write, url_write) = bridge(
        &url,
        &[
            "--allow-write",
            "--allow-origin",
            "https://example.org",
            "--command-path",
            ".ros/cmd/console",
        ],
    )
    .await;
    let (mut teleop, url_teleop) = bridge(
        &url,
        &["--allow-teleop", "--command-path", ".ros/cmd/driver"],
    )
    .await;
    let inbound = moq_tokio::origin::spawn();
    let remote = inbound.consume();
    let _connection = moq_tokio::connect::Config::default()
        .init(Default::default())
        .unwrap()
        .with_subscriber(inbound)
        .connect(url.parse::<url::Url>().unwrap())
        .await
        .unwrap();
    let ros = remote.request("ros", None).await.unwrap();
    let mut leases = moq_json::snapshot::Consumer::<moq_ros::rpc::LeaseSnapshot>::new(
        ros.track("lease").unwrap(),
        Default::default(),
    );
    let mut lease = leases.next().await.unwrap().unwrap().value;
    for &(protocol, prefix, ref chatter, ref camera) in &sources {
        eprintln!("Testing {protocol}");
        read_only(&url_read, protocol, prefix, chatter, camera).await;
        let mut ws = connect(&url_write, protocol, "https://example.org")
            .await
            .unwrap();
        assert_eq!(
            control(&mut ws).await["capabilities"],
            json!(["services", "clientPublish"])
        );
        let mut command_available = false;
        let mut service = None;
        while !command_available || service.is_none() {
            let ad = control(&mut ws).await;
            match ad["op"].as_str().unwrap() {
                "advertise" => {
                    command_available |= ad["channels"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .any(|c| c["topic"] == "/command")
                }
                "advertiseServices" => {
                    for s in ad["services"].as_array().unwrap() {
                        if s["name"] == "/set" {
                            service = s["id"].as_u64();
                        }
                    }
                }
                _ => panic!("unexpected {ad}"),
            }
        }
        let service = service.unwrap() as u32;
        ws.send(call(service)).await.unwrap();
        let request = tokio::select! {
            msg = receive(&mut ws) => panic!("service call failed {msg:?}"),
            request = requests.next()=>request.unwrap().unwrap(),
        };
        // RTPS pads the five-byte SetBool request to the next word.
        assert_eq!(request.value(), &[0, 1, 0, 0, 1, 0, 0, 0]);
        let options = rustdds::WriteOptionsBuilder::new()
            .related_sample_identity(request.sample_info().sample_identity())
            .build();
        let reply = b"\0\x01\0\0\x01\0\0\0\x04\0\0\0ok!\0";
        replies.write_with_options(reply.to_vec(), options).unwrap();
        let response = receive(&mut ws).await.into_data();
        assert_eq!(response[0], 3);
        assert_eq!(&response[1..16], &call(service).into_data()[1..16]);
        assert_eq!(&response[16..], reply);
        let twist_name = if protocol == "foxglove.websocket.v1" {
            "geometry_msgs/Twist"
        } else {
            "geometry_msgs/msg/Twist"
        };
        for (name, ty, reason) in [
            ("/cmd_vel", twist_name, "motion requires"),
            ("/robot/cmd_vel", "std_msgs/msg/String", "motion requires"),
            ("/steering", twist_name, "motion requires"),
            ("/sdk/chatter", "std_msgs/msg/String", "TopicNotPublishable"),
        ] {
            send(&mut ws, advertise(name, ty)).await;
            let error = control(&mut ws).await;
            assert_eq!(error["level"], 2, "{error}");
            assert!(
                error["message"].as_str().unwrap().contains(reason),
                "{error}"
            );
        }
        send(&mut ws, advertise("/command", "std_msgs/msg/String")).await;
        // Both frames can arrive before the new DDS writer has matched.
        let burst = [b"\0\x01\0\0\x04\0\0\0go!\0", b"\0\x01\0\0\x04\0\0\0end\0"];
        for command in burst {
            ws.feed(publish(command)).await.unwrap();
        }
        ws.flush().await.unwrap();
        for command in burst {
            tokio::select! {
                msg = receive(&mut ws) => panic!("publication failed {msg:?}"),
                sample = commands.next() => assert_eq!(sample.unwrap().unwrap(),command),
            }
        }
        ws.close(None).await.unwrap();

        let mut ws = connect(&url_teleop, protocol, "https://app.foxglove.dev")
            .await
            .unwrap();
        for op in ["serverInfo", "advertise", "advertiseServices"] {
            assert_eq!(control(&mut ws).await["op"], op);
        }
        send(&mut ws, advertise("/cmd_vel", twist_name)).await;
        let mut twist = moq_ros_dds::zero_twist_payload();
        twist[4..12].copy_from_slice(&0.25f64.to_le_bytes());
        ws.send(publish(&twist)).await.unwrap();
        let old = lease.lease_epoch;
        while lease.lease_epoch == old {
            tokio::select! {
                msg = receive(&mut ws) => panic!("motion failed {msg:?}"),
                snapshot = leases.next()=>lease=snapshot.unwrap().unwrap().value,
            }
        }
        assert_eq!(lease.owner, moq_ros_dds::operator_key("driver"));
        assert!(!lease.estop);
        assert_eq!(twists.next().await.unwrap().unwrap(), twist);
        // A recreated panel claims again without waiting for the release echo.
        send(&mut ws, json!({"op":"unadvertise","channelIds":[9]})).await;
        send(&mut ws, advertise("/cmd_vel", twist_name)).await;
        ws.send(publish(&twist)).await.unwrap();
        assert_eq!(
            twists.next().await.unwrap().unwrap(),
            moq_ros_dds::zero_twist_payload()
        );
        assert_eq!(twists.next().await.unwrap().unwrap(), twist);
        let granted = lease.lease_epoch + 2;
        while lease.lease_epoch < granted {
            lease = leases.next().await.unwrap().unwrap().value;
        }
        assert_eq!(lease.owner, moq_ros_dds::operator_key("driver"));
        // A WebSocket ping follows the first heartbeat. Answer it before
        // simulating an abrupt desktop disconnect without a close handshake.
        assert!(matches!(
            ws.next().await.unwrap().unwrap(),
            Message::Ping(_)
        ));
        ws.flush().await.unwrap();
        if cfg!(unix) && protocol == "foxglove.websocket.v1" {
            assert!(
                Command::new("kill")
                    .args(["-TERM", &teleop.0.id().to_string()])
                    .status()
                    .unwrap()
                    .success()
            );
            assert!(teleop.0.wait().unwrap().success());
        } else {
            drop(ws);
        }
        while lease.owner != 0 {
            lease = leases.next().await.unwrap().unwrap().value;
        }
        assert!(!lease.estop, "release must precede dead-man timeout");
        assert_eq!(
            twists.next().await.unwrap().unwrap(),
            moq_ros_dds::zero_twist_payload()
        );
    }

    // A claim that a higher rank refused must not spoil the ones after it.
    {
        let driver = moq_ros_dds::operator_key("driver");
        let holder = moq_ros_dds::operator_key("holder");
        let (_bridge, address) = bridge(
            &url,
            &["--allow-teleop", "--command-path", ".ros/cmd/driver"],
        )
        .await;
        let zero = json!({"x":0.0,"y":0.0,"z":0.0});
        let still = json!({"linear":zero,"angular":zero}).to_string();
        let mut higher = Process(
            Command::new(BIN)
                .args(["topic", "pub", &url, "/cmd_vel"])
                .args(["geometry_msgs/msg/Twist", &still, "--rate", "5", "--lease"])
                .args(["--command-path", ".ros/cmd/rank-9/holder"])
                .args(["--msg-path", SCHEMAS])
                .spawn()
                .unwrap(),
        );
        while lease.owner != holder {
            assert!(higher.0.try_wait().unwrap().is_none(), "holder exited");
            lease = leases.next().await.unwrap().unwrap().value;
        }
        let mut ws = connect(&address, "foxglove.sdk.v1", "https://app.foxglove.dev")
            .await
            .unwrap();
        for op in ["serverInfo", "advertise", "advertiseServices"] {
            assert_eq!(control(&mut ws).await["op"], op);
        }
        let claim = advertise("/cmd_vel", "geometry_msgs/msg/Twist");
        let retract = json!({"op":"unadvertise","channelIds":[9]});
        // The bridge refuses by itself until the robot listens to its path. The
        // pong follows any refusal, so without one the claim reached the robot.
        loop {
            send(&mut ws, claim.clone()).await;
            send(&mut ws, retract.clone()).await;
            ws.send(Message::Ping(Default::default())).await.unwrap();
            if matches!(receive(&mut ws).await, Message::Pong(_)) {
                break;
            }
            assert!(matches!(receive(&mut ws).await, Message::Pong(_)));
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        assert!(
            Command::new("kill")
                .args(["-TERM", &higher.0.id().to_string()])
                .status()
                .unwrap()
                .success()
        );
        higher.0.wait().unwrap();
        while lease.owner != 0 {
            lease = leases.next().await.unwrap().unwrap().value;
        }
        assert!(!lease.estop);
        // The bridge can learn of the free lease after this test does, so a
        // claim may still be refused, but never more than a few.
        for attempt in 0.. {
            assert!(attempt < 5, "motion stays locked out");
            send(&mut ws, claim.clone()).await;
            let granted = async {
                while lease.owner != driver {
                    lease = leases.next().await.unwrap().unwrap().value;
                }
            };
            if tokio::time::timeout(Duration::from_secs(1), granted)
                .await
                .is_ok()
            {
                break;
            }
            send(&mut ws, retract.clone()).await;
        }
        ws.close(None).await.unwrap();
        while lease.owner != 0 {
            lease = leases.next().await.unwrap().unwrap().value;
        }
    }

    // The next reader sample after restart must be fresh. RPC publication
    // never writes a retained command that another incarnation can repeat.
    // Overlap the two robot lifetimes, as when a crashed QUIC connection
    // remains announced until the idle timeout.
    let _restarted = robot(&url).await;
    drop(up);
    ros.closed().await;
    let mut ws = connect(&url_write, "foxglove.sdk.v1", "https://example.org")
        .await
        .unwrap();
    assert_eq!(control(&mut ws).await["op"], "serverInfo");
    loop {
        let ad = control(&mut ws).await;
        if ad["op"] == "advertise"
            && ad["channels"]
                .as_array()
                .unwrap()
                .iter()
                .any(|c| c["topic"] == "/command")
        {
            break;
        }
    }
    send(&mut ws, advertise("/command", "std_msgs/msg/String")).await;
    let new = b"\0\x01\0\0\x04\0\0\0new\0";
    ws.send(publish(new)).await.unwrap();
    assert_eq!(commands.next().await.unwrap().unwrap(), new);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn relay_restart_retires_the_panel_and_serves_topics_and_video_again() {
    tokio::time::timeout(Duration::from_secs(60), restart())
        .await
        .unwrap();
}

async fn restart() {
    let (relay, addr) = process::relay().await;
    let url = format!("tcp://{addr}");
    let node = open_rtps_participant(&DdsConfig {
        domain_id: 222,
        localhost_only: true,
        ..Default::default()
    })
    .unwrap();
    let qos = rustdds::QosPolicyBuilder::new()
        .reliable(Duration::from_millis(100).into())
        .build();
    let publisher = node.create_publisher(&qos).unwrap();
    let writer = |name: &str, ty: &str| {
        let topic = node
            .create_topic(
                format!("rt/restart/{name}"),
                moq_ros_dds::dds_type_name(ty).unwrap(),
                &qos,
                rustdds::TopicKind::NoKey,
            )
            .unwrap();
        publisher
            .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos.clone()))
            .unwrap()
    };
    let chatter = writer("chatter", "std_msgs/msg/String");
    let camera = writer("image", "sensor_msgs/msg/Image");
    let (_up, _) = start(
        Command::new(BIN)
            .args(["up", &url, "--rmw", "dds", "--msg-path", SCHEMAS])
            .env("ROS_DOMAIN_ID", "222")
            .env("ROS_LOCALHOST_ONLY", "1"),
        "up connected",
    )
    .await;
    let (_bridge, address) = bridge(&url, &[]).await;
    let protocol = "foxglove.sdk.v1";
    let mut panel = connect(&address, protocol, "").await.unwrap();
    assert_eq!(control(&mut panel).await["op"], "serverInfo");
    loop {
        let ad = control(&mut panel).await;
        if let Some(channel) = ad["channels"]
            .as_array()
            .unwrap()
            .iter()
            .find(|c| c["topic"] == "/restart/chatter")
        {
            send(
                &mut panel,
                json!({"op":"subscribe","subscriptions":[{"id":42,"channelId":channel["id"]}]}),
            )
            .await;
            break;
        }
    }
    matched(&chatter, 1).await;
    drop(relay);
    matched(&chatter, 0).await;
    while let Some(Ok(message)) = panel.next().await {
        if message.is_close() {
            break;
        }
    }
    let (_relay, _) = process::relay_at(&addr).await;
    read_only(&address, protocol, "restart", &chatter, &camera).await;
}
