#[path = "mcp/http.rs"]
mod http;
#[path = "../../moq-ros-dds/examples/ros_peer/node.rs"]
mod node;
// Test lazy upstream demand at the DDS writers. A latched writer stays
// matched by design. Ordinary topics and cameras must lose their readers.
#[path = "common/process.rs"]
mod process;
use futures_util::StreamExt;
use moq_ros_dds::{DdsConfig, RawCdrAdapter, SchemaCatalog, open_rtps_participant};
use process::{Process, start};
use rustdds::{StatusEvented, dds::statusevents::DataWriterStatus};
use serde_json::{Value, json};
use std::{
    io::{BufRead, BufReader, Write},
    process::{Command, Stdio},
    time::Duration,
};

const BIN: &str = env!("CARGO_BIN_EXE_moq-ros");
const SCHEMAS: &str = "../../tests/fixtures/ros_schema/jazzy/official";
type Writer = rustdds::no_key::DataWriter<Vec<u8>, RawCdrAdapter>;

struct Client {
    process: Process,
    messages: tokio::sync::mpsc::Receiver<Value>,
}
impl Client {
    async fn open(url: &str) -> Self {
        let mut process = Process(
            Command::new(BIN)
                .args([
                    "mcp",
                    url,
                    "--allow-teleop",
                    "--command-path",
                    "bot/.ros/cmd/rank-1/agent",
                ])
                .env_remove("MOQ_TOKEN")
                .stdin(Stdio::piped())
                .stdout(Stdio::piped())
                .spawn()
                .unwrap(),
        );
        let out = process.0.stdout.take().unwrap();
        let (tx, messages) = tokio::sync::mpsc::channel(8);
        std::thread::spawn(move || {
            for line in BufReader::new(out).lines() {
                if tx
                    .blocking_send(serde_json::from_str(&line.unwrap()).unwrap())
                    .is_err()
                {
                    break;
                }
            }
        });
        let mut client = Self { process, messages };
        client.send(0, "initialize", json!({}));
        client.receive(0).await;
        client
    }
    fn send(&mut self, id: u32, method: &str, params: Value) {
        writeln!(
            self.process.0.stdin.as_mut().unwrap(),
            "{}",
            json!({"jsonrpc":"2.0","id":id,"method":method,"params":params})
        )
        .unwrap();
    }
    fn tool(&mut self, id: u32, name: &str, args: Value) {
        self.send(id, "tools/call", json!({"name":name,"arguments":args}));
    }
    async fn receive(&mut self, id: u32) -> Value {
        let mut message = self.messages.recv().await.unwrap();
        assert_eq!(message["id"], id, "{message}");
        assert!(
            message["error"].is_null() && message["result"]["isError"] != true,
            "{message}"
        );
        message["result"].take()
    }
}
async fn matched(writer: &Writer, n: i32) {
    let mut events = writer.as_async_status_stream();
    while let Some(event) = events.next().await {
        if let DataWriterStatus::PublicationMatched { current, .. } = event {
            assert_eq!(current.count(), n);
            return;
        }
    }
    panic!("writer closed")
}

// A DDS write can return before up republishes the retained group. Observe
// each replacement at the relay before asking MCP for the latest snapshot.
async fn watch_tf(url: &str) -> (moq_tokio::Connection, moq_net::track::Ordered) {
    let origin = moq_tokio::origin::spawn();
    let connection = moq_tokio::connect::Config::default()
        .init(Default::default())
        .unwrap()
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
    let track = robot.track("t/%2Ftf_static").unwrap();
    (connection, track.subscribe(None).await.unwrap().ordered())
}

async fn snapshot(groups: &mut moq_net::track::Ordered, frames: usize) {
    let mut group = groups.next_group().await.unwrap().unwrap();
    for _ in 0..frames {
        group.read_frame().await.unwrap().unwrap();
    }
    assert!(group.read_frame().await.unwrap().is_none());
}

#[test]
fn scope_and_loopback() {
    for invalid in [
        vec!["--listen", "0.0.0.0:8080"],
        vec!["--listen", "[::]:8080"],
        vec![
            "--fleet",
            "--allow-teleop",
            "--command-path",
            ".ros/cmd/bad",
        ],
        vec!["--fleet", "--allow-teleop"],
        vec!["--allow-teleop", "--command-suffix", "rank-1/bad"],
        vec!["--allow-teleop", "--command-path", "other/.ros/cmd/bad"],
    ] {
        assert!(
            moq_ros::parse_args(["mcp", "tcp://localhost/bot"].into_iter().chain(invalid)).is_err()
        );
    }
    assert!(moq_ros::parse_args(["mcp", "tcp://localhost", "--listen", "[::1]:8766"]).is_ok());
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn samples_and_commands() {
    tokio::time::timeout(Duration::from_secs(30), live())
        .await
        .unwrap();
}
async fn live() {
    let (_relay, addr) = process::relay().await;
    let url = format!("tcp://{addr}/bot");
    let node = open_rtps_participant(&DdsConfig {
        domain_id: 101,
        localhost_only: true,
        ..Default::default()
    })
    .unwrap();
    let schemas = SchemaCatalog::from_prefixes([SCHEMAS]).unwrap();
    let qos = rustdds::QosPolicyBuilder::new()
        .reliable(Duration::from_millis(100).into())
        .build();
    let publisher = node.create_publisher(&qos).unwrap();
    let subscriber = node.create_subscriber(&qos).unwrap();
    let create = |name: &str, ty: &str, latched: bool| {
        let mut builder =
            rustdds::QosPolicyBuilder::new().reliable(Duration::from_millis(100).into());
        if latched {
            builder = builder.durability(rustdds::dds::qos::policy::Durability::TransientLocal)
        }
        let qos = builder.build();
        let topic = node
            .create_topic(
                format!("rt/{name}"),
                moq_ros_dds::dds_type_name(ty).unwrap(),
                &qos,
                rustdds::TopicKind::NoKey,
            )
            .unwrap();
        publisher
            .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos))
            .unwrap()
    };
    let chatter = create("chatter", "std_msgs/msg/String", false);
    let _velocity = create("robot/cmd_vel", "std_msgs/msg/String", false);
    let _steering = create("steering", "geometry_msgs/msg/Twist", false);
    let observed = create("observed", "std_msgs/msg/String", false);
    let image = create("image", "sensor_msgs/msg/Image", false);
    let resize = create("resize", "sensor_msgs/msg/Image", false);
    let tf = [0, 1].map(|_| create("tf_static", "tf2_msgs/msg/TFMessage", true));
    let target = node
        .create_topic(
            "rt/command".into(),
            "std_msgs::msg::dds_::String_".into(),
            &qos,
            rustdds::TopicKind::NoKey,
        )
        .unwrap();
    let mut commands = subscriber
        .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(&target, Some(qos.clone()))
        .unwrap()
        .async_bare_sample_stream();
    let config = tempfile::NamedTempFile::new().unwrap();
    std::fs::write(
        config.path(),
        r#"include_prefixes = ["/"]
           publish_topics = ["/", "/command", "/robot/cmd_vel", "/steering"]"#,
    )
    .unwrap();
    let (_up, _) = start(
        Command::new(BIN)
            .args([
                "up",
                &url,
                "--msg-path",
                SCHEMAS,
                "--config",
                config.path().to_str().unwrap(),
            ])
            .env("ROS_DOMAIN_ID", "101")
            .env("ROS_LOCALHOST_ONLY", "1"),
        "up connected",
    )
    .await;
    let mut client = Client::open(&url).await;
    let empty = schemas
        .compiled("tf2_msgs/msg/TFMessage")
        .unwrap()
        .encode(r#"{"transforms":[]}"#)
        .unwrap();
    for writer in &tf {
        matched(writer, 1).await;
    }
    let catalog = json!({"uri":"ros://robot/catalog"});
    client.send(1, "resources/subscribe", catalog.clone());
    // Catalog discovery can publish a change before the subscribe response.
    loop {
        let msg = client.messages.recv().await.unwrap();
        if msg["id"] == 1 {
            assert!(msg.get("error").is_none(), "{msg}");
            break;
        }
    }
    loop {
        client.tool(2, "topic_list", json!({}));
        let doc = loop {
            let mut msg = client.messages.recv().await.unwrap();
            if msg["id"] == 2 {
                break msg["result"]["structuredContent"].take();
            }
        };
        let topics = doc["topics"].as_array().unwrap();
        if topics.iter().any(|t| t["name"] == "/observed")
            && topics
                .iter()
                .any(|t| t["name"] == "/command" && t["publishable"] == true)
            && topics.iter().any(|t| t["name"] == "/chatter")
            && topics.iter().any(|t| t["name"] == "/robot/cmd_vel")
            && topics.iter().any(|t| t["name"] == "/steering")
            && doc["cameras"].as_array().unwrap().len() == 2
        {
            break;
        }
        assert_eq!(
            client.messages.recv().await.unwrap()["method"],
            "notifications/resources/updated"
        );
    }
    client.send(3, "resources/unsubscribe", catalog);
    while client.messages.recv().await.unwrap()["id"] != 3 {}
    for writer in [&chatter, &image] {
        while let Some(status) = writer.try_recv_status() {
            assert!(!matches!(
                status,
                DataWriterStatus::PublicationMatched { .. }
            ))
        }
    }
    client.tool(17, "topic_info", json!({"name":"/tf_static"}));
    let info = client.receive(17).await;
    let schema = &info["structuredContent"]["json_schema"];
    assert_eq!(schema["required"], json!(["transforms"]));
    assert_eq!(
        schema["$defs"]["std_msgs/msg/Header"]["required"],
        json!(["stamp", "frame_id"])
    );
    let validator = jsonschema::validator_for(schema).unwrap();
    assert!(validator.is_valid(&json!({"transforms":[]})));
    assert!(!validator.is_valid(&json!({})));
    assert!(!validator.is_valid(&json!({"transforms":[{}]})));

    let (_connection, mut groups) = watch_tf(&url).await;
    for (i, writer) in tf.iter().enumerate() {
        writer.write(empty.clone(), None).unwrap();
        snapshot(&mut groups, i + 1).await;
    }
    client.tool(4, "topic_sample", json!({"topic":"/tf_static"}));
    let batch = client.receive(4).await;
    assert_eq!(batch["structuredContent"]["returned_frames"], 2, "{batch}");
    client.tool(
        5,
        "topic_sample",
        json!({"topic":"/tf_static","max_bytes":8}),
    );
    let truncated = client.receive(5).await;
    assert_eq!(truncated["structuredContent"]["omitted_frames"], 2);
    assert_eq!(truncated["structuredContent"]["truncated"], true);
    let string = schemas.compiled("std_msgs/msg/String").unwrap();
    let mut sample = string.encode(r#"{"data":"hello"}"#).unwrap();
    let uri = json!({"uri":"ros://robot/topic/%2Fchatter"});
    client.send(6, "resources/subscribe", uri.clone());
    client.receive(6).await;
    matched(&chatter, 1).await;
    chatter.write(sample.clone(), None).unwrap();
    assert_eq!(client.messages.recv().await.unwrap()["params"], uri);
    client.send(7, "resources/unsubscribe", uri);
    client.receive(7).await;
    matched(&chatter, 0).await;
    client.tool(8, "topic_sample", json!({"topic":"/observed","count":2}));
    matched(&observed, 1).await;
    client.tool(9, "estop", json!({"action":"assert"}));
    let stop = client.receive(9).await;
    for _ in 0..2 {
        observed.write(sample.clone(), None).unwrap();
    }
    let read = client.receive(8).await;
    assert_eq!(
        read["structuredContent"]["fence_reason"],
        "LEASE_CHANGED_DURING_READ"
    );
    matched(&observed, 0).await;
    client.tool(
        10,
        "estop",
        json!({"action":"clear","fence":stop["structuredContent"]["fence"]}),
    );
    let clear = client.receive(10).await;
    let zero = json!({"x":0,"y":0,"z":0});
    for (topic, message) in [
        ("/robot/cmd_vel", json!({"data":"hello"})),
        ("/steering", json!({"linear":zero,"angular":zero})),
    ] {
        client.tool(
            17,
            "topic_publish",
            json!({"topic":topic,"message_json":message,"fence":clear["structuredContent"]["fence"]}),
        );
        let reply = client.messages.recv().await.unwrap();
        assert_eq!(reply["id"], 17, "{reply}");
        let denied = &reply["result"]["structuredContent"];
        assert_eq!(denied["code"], "TOPIC_NOT_PUBLISHABLE", "{reply}");
        // An untrusted status came from the robot, past MCP's local checks.
        assert_eq!(denied["untrusted"], true, "{reply}");
    }
    client.tool(11,"topic_publish",json!({"topic":"/command","message_json":{"data":"hello"},"fence":clear["structuredContent"]["fence"]}));
    assert_eq!(client.receive(11).await["structuredContent"]["ack"], true);
    sample.resize(sample.len().next_multiple_of(4), 0); // RTPS alignment
    assert_eq!(commands.next().await.unwrap().unwrap(), sample);
    client.tool(12, "camera_snapshot", json!({"camera":"/image"}));
    matched(&image, 1).await;
    let schema = schemas.compiled("sensor_msgs/msg/Image").unwrap();
    let frame = |width: usize| {
        schema
            .encode(
                &json!({
                    "header":{"stamp":{"sec":0,"nanosec":0},"frame_id":"lens"},
                    "height":32, "width":width, "encoding":"rgb8", "is_bigendian":0,
                    "step":width * 3, "data":vec![0;32 * width * 3]
                })
                .to_string(),
            )
            .unwrap()
    };
    image.write(frame(32), None).unwrap();
    let shot = client.receive(12).await;
    assert!(shot["structuredContent"]["fence"].is_object(), "{shot}");
    matched(&image, 0).await;

    // One new writer cannot make the other writer's old sample current.
    tf[0].write(empty, None).unwrap();
    snapshot(&mut groups, 2).await;
    client.tool(13, "topic_sample", json!({"topic":"/tf_static"}));
    let batch = client.receive(13).await;
    assert_eq!(batch["structuredContent"]["returned_frames"], 2);
    assert_eq!(batch["structuredContent"]["fence"], Value::Null);
    assert_eq!(
        batch["structuredContent"]["fence_reason"],
        "PREDATES_LEASE_TRANSITION"
    );

    let uri = json!({"uri":"ros://robot/cam/%2Fresize"});
    client.send(14, "resources/subscribe", uri.clone());
    matched(&resize, 1).await;
    resize.write(frame(32), None).unwrap();
    let first = client.messages.recv().await.unwrap();
    let second = client.messages.recv().await.unwrap();
    let (response, notification) = if first["id"] == 14 {
        (first, second)
    } else {
        (second, first)
    };
    assert_eq!(response["result"], json!({}), "{response}");
    assert_eq!(notification["params"], uri);
    resize.write(frame(64), None).unwrap();
    assert_eq!(client.messages.recv().await.unwrap()["params"], uri);
    client.send(15, "resources/read", uri.clone());
    let read = client.receive(15).await;
    let info: Value = serde_json::from_str(read["contents"][0]["text"].as_str().unwrap()).unwrap();
    assert_eq!(info["frames"][0]["width"], 64);
    client.send(16, "resources/unsubscribe", uri);
    client.receive(16).await;
    matched(&resize, 0).await;

    // Keep stdin open during SIGTERM. A pending Tokio stdin read used to
    // prevent the runtime from exiting even after the bridge drained.
    #[cfg(unix)]
    {
        assert!(
            Command::new("kill")
                .args(["-TERM", &client.process.0.id().to_string()])
                .status()
                .unwrap()
                .success()
        );
        assert!(client.process.0.stdin.is_some());
        assert!(client.messages.recv().await.is_none());
        assert!(client.process.0.wait().unwrap().success());
    }
}

#[path = "mcp/restart.rs"]
mod restart;
