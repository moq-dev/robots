//! Drive the real Streamable HTTP binary, relay and loopback DDS robot.
use super::{BIN, Process, SCHEMAS, dds, node, process, start};
use futures_util::{StreamExt, stream::BoxStream};
use moq_ros_dds::SchemaCatalog;
use reqwest::{Client, Method, RequestBuilder, Response, StatusCode};
use serde_json::{Value, json};
use std::{process::Command, time::Duration};
use tokio::io::{AsyncReadExt, AsyncWriteExt};

const SESSION: &str = "mcp-session-id";
const ORIGIN: &str = "https://example.org";
const PEER: &str = "../../tests/fixtures/ros_peer";

fn rpc(method: &str, params: Value) -> Value {
    json!({"jsonrpc":"2.0", "id":1, "method":method, "params":params})
}

struct Server {
    _process: Process,
    endpoint: String,
    client: Client,
}

impl Server {
    async fn start(addr: &str) -> Self {
        let (process, http) = start(
            Command::new(BIN).args([
                "mcp",
                &format!("tcp://{addr}/"),
                "--fleet",
                "--listen",
                "127.0.0.1:0",
                "--allow-origin",
                ORIGIN,
                "--allow-teleop",
                "--command-suffix",
                "rank-1/agent",
            ]),
            "mcp listening",
        )
        .await;
        Self {
            _process: process,
            endpoint: format!("http://{http}/mcp"),
            client: Client::builder().no_proxy().build().unwrap(),
        }
    }
    fn init(&self) -> RequestBuilder {
        self.client.post(&self.endpoint).header("origin",ORIGIN)
            .json(&rpc("initialize",json!({"protocolVersion":"2025-11-25","clientInfo":{"name":"test","version":"1"},"capabilities":{}})))
    }
    async fn open(&self) -> Session<'_> {
        let response = self.init().send().await.unwrap();
        assert_eq!(response.status(), StatusCode::OK);
        assert_eq!(response.headers()["access-control-allow-origin"], ORIGIN);
        let id = response.headers()[SESSION].to_str().unwrap().to_owned();
        let body: Value = response.json().await.unwrap();
        assert_eq!(body["result"]["protocolVersion"], "2025-11-25");
        Session { server: self, id }
    }
}

struct Session<'a> {
    server: &'a Server,
    id: String,
}

type Events = BoxStream<'static, Value>;

fn events(mut response: Response) -> Events {
    assert_eq!(response.status(), StatusCode::OK);
    assert!(
        response.headers()["content-type"]
            .to_str()
            .unwrap()
            .starts_with("text/event-stream")
    );
    async_stream::stream! {
        let mut pending = vec![];
        while let Some(chunk) = response.chunk().await.unwrap() {
            pending.extend_from_slice(&chunk);
            while let Some(end) = pending.iter().position(|b| *b == b'\n') {
                if let Some(data) = pending[..end].strip_prefix(b"data:") {
                    yield serde_json::from_slice(data).unwrap();
                }
                pending.drain(..=end);
            }
        }
        assert!(pending.is_empty());
    }
    .boxed()
}

impl Session<'_> {
    fn request(&self, method: Method) -> RequestBuilder {
        self.server
            .client
            .request(method, &self.server.endpoint)
            .header("origin", ORIGIN)
            .header(SESSION, &self.id)
            .header("accept", "application/json, text/event-stream")
    }
    async fn close(&self) {
        assert_eq!(
            self.request(Method::DELETE).send().await.unwrap().status(),
            StatusCode::NO_CONTENT
        );
    }
    async fn stream(&self) -> Events {
        events(self.request(Method::GET).send().await.unwrap())
    }
    async fn post(&self, method: &str, params: Value) -> Response {
        self.request(Method::POST)
            .json(&rpc(method, params))
            .send()
            .await
            .unwrap()
    }
    async fn result(&self, method: &str, params: Value) -> Value {
        let mut body: Value = self
            .post(method, params)
            .await
            .error_for_status()
            .unwrap()
            .json()
            .await
            .unwrap();
        assert!(body["result"].is_object(), "{body}");
        body["result"].take()
    }
    async fn progress(&self, name: &str, mut args: Value) -> Events {
        args["robot"] = json!("bot");
        events(
            self.post(
                "tools/call",
                json!({"name":name,"arguments":args,"_meta":{"progressToken":"count"}}),
            )
            .await,
        )
    }
    async fn call(&self, name: &str, mut args: Value, code: Option<&str>) -> Value {
        args["robot"] = json!("bot");
        let mut result = self
            .result("tools/call", json!({"name":name,"arguments":args}))
            .await;
        assert_eq!(
            result["isError"] == true,
            code.is_some(),
            "{name}: {result}"
        );
        let data = result["structuredContent"].take();
        assert_eq!(data["code"].as_str(), code, "{name}: {data}");
        data
    }
    async fn tool(&self, name: &str, args: Value) -> Value {
        self.call(name, args, None).await
    }
    async fn denied(&self, name: &str, args: &Value, code: &str) -> Value {
        self.call(name, args.clone(), Some(code)).await
    }
    async fn subscribe(&self, name: &str) {
        self.result(
            "resources/subscribe",
            json!({"uri":format!("ros://bot/{name}")}),
        )
        .await;
    }
    async fn ready(&self, updates: &mut Events) {
        self.subscribe("catalog").await;
        loop {
            notification(updates, "catalog").await;
            let catalog = self.tool("topic_list", json!({})).await;
            let has = |kind: &str, name: &str| {
                catalog[kind]
                    .as_array()
                    .unwrap()
                    .iter()
                    .any(|item| item["name"] == name)
            };
            if has("actions", "/count") && has("services", "/arm") && has("topics", "/chatter") {
                break;
            }
        }
        self.result("resources/unsubscribe", json!({"uri":"ros://bot/catalog"}))
            .await;
        self.subscribe("lease").await;
    }
    async fn lease(&self) -> Value {
        self.tool("lease_status", json!({})).await
    }
    async fn epoch(&self, updates: &mut Events, expected: u64) -> Value {
        loop {
            let lease = self.lease().await;
            let epoch = lease["lease_epoch"].as_u64().unwrap();
            assert!(epoch <= expected, "{lease}");
            if epoch == expected && lease["fence"].is_object() {
                return lease;
            }
            notification(updates, "lease").await;
        }
    }
}

async fn notification(updates: &mut Events, resource: &str) {
    loop {
        let event = updates.next().await.unwrap();
        assert_eq!(event["method"], "notifications/resources/updated");
        if event["params"]["uri"] == format!("ros://bot/{resource}") {
            return;
        }
    }
}

#[tokio::test]
async fn http_admission() {
    let (_relay, addr) = process::relay().await;
    let server = Server::start(&addr).await;
    let endpoint = &server.endpoint;
    for (name, value) in [
        ("origin", "https://bad.example"),
        ("host", "bad.example"),
        ("host", "localhost:0"),
        ("sec-fetch-mode", "no-cors"),
        ("sec-fetch-mode", "navigate"),
        ("sec-fetch-dest", "empty"),
        ("sec-fetch-site", "same-origin"),
    ] {
        for method in [Method::GET, Method::POST, Method::DELETE] {
            let response = server
                .client
                .request(method, endpoint)
                .header(name, value)
                .send()
                .await
                .unwrap();
            assert_eq!(response.status(), StatusCode::FORBIDDEN);
        }
    }
    // Node's built-in fetch sets only Sec-Fetch-Mode, even for local POST.
    let node = server
        .client
        .post(endpoint)
        .header("sec-fetch-mode", "cors")
        .json(&rpc("initialize", json!({})))
        .send()
        .await
        .unwrap();
    assert_eq!(node.status(), StatusCode::OK);
    let browser = server
        .client
        .post(endpoint)
        .header("sec-fetch-mode", "cors")
        .header("sec-fetch-site", "cross-site")
        .json(&rpc("initialize", json!({})))
        .send()
        .await
        .unwrap();
    assert_eq!(browser.status(), StatusCode::FORBIDDEN);
    let port = reqwest::Url::parse(endpoint).unwrap().port().unwrap();
    let response = server
        .init()
        .header("host", format!("localhost:{port}"))
        .header("sec-fetch-mode", "cors")
        .send()
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::OK);
    let response = server
        .client
        .post(endpoint)
        .header("content-type", "application/json")
        .body(vec![b' '; 1024 * 1024 + 1])
        .send()
        .await
        .unwrap();
    assert_eq!(response.status(), StatusCode::PAYLOAD_TOO_LARGE);

    let pinned = server.open().await;
    let _stream = pinned.stream().await;
    let oldest = server.open().await;
    for _ in 2..64 {
        server.open().await;
    }
    let extra = server.open().await;
    assert_eq!(
        oldest.post("ping", json!({})).await.status(),
        StatusCode::NOT_FOUND
    );
    assert_eq!(pinned.result("ping", json!({})).await, json!({}));
    extra.close().await;
    assert_eq!(
        extra.post("ping", json!({})).await.status(),
        StatusCode::NOT_FOUND
    );
}

#[tokio::test]
async fn incomplete_body_expires() {
    let (_relay, addr) = process::relay().await;
    let server = Server::start(&addr).await;
    let address = server
        .endpoint
        .trim_start_matches("http://")
        .trim_end_matches("/mcp");
    let mut socket = tokio::net::TcpStream::connect(address).await.unwrap();
    socket.write_all(format!("POST /mcp HTTP/1.1\r\nHost: {address}\r\nContent-Type: application/json\r\nContent-Length: 2\r\n\r\n{{").as_bytes()).await.unwrap();
    let mut response = String::new();
    socket.read_to_string(&mut response).await.unwrap();
    assert!(response.starts_with("HTTP/1.1 408"), "{response}");
    server.open().await.close().await;
}

async fn up(url: &str, domain: u32) -> Process {
    start(
        Command::new(BIN)
            .args(["up", url, "--msg-path", SCHEMAS, "--msg-path", PEER])
            .env("ROS_DOMAIN_ID", domain.to_string())
            .env("ROS_LOCALHOST_ONLY", "1"),
        "up connected",
    )
    .await
    .0
}

struct Peer {
    events: tokio::sync::mpsc::UnboundedReceiver<Value>,
    stop: Option<std::sync::mpsc::Sender<()>>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Drop for Peer {
    fn drop(&mut self) {
        self.stop.take();
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

impl Peer {
    async fn start(domain: u32) -> Self {
        let (send, events) = tokio::sync::mpsc::unbounded_channel();
        let (stop, closed) = std::sync::mpsc::channel();
        let thread = std::thread::spawn(move || {
            let schemas = SchemaCatalog::from_prefixes([SCHEMAS, PEER]).unwrap();
            node::run(domain, schemas, closed, |event| {
                let _ = send.send(event);
            });
        });
        let mut peer = Self {
            events,
            stop: Some(stop),
            thread: Some(thread),
        };
        assert_eq!(peer.events.recv().await.unwrap()["ready"], true);
        peer
    }
    async fn canceled(&mut self, target: i32) {
        while self.events.recv().await.unwrap()["cancel"] != target {}
    }
    async fn velocity(&mut self, speed: f64) {
        while self.events.recv().await.unwrap()["cmd_vel"]["linear"]["x"] != speed {}
    }
}

fn goal(fence: &Value, target: i32) -> Value {
    json!({"action":"/count","goal_json":{"target":target},"fence":fence})
}

fn drive(fence: &Value, ms: u64) -> Value {
    json!({"linear":0.25,"angular":0,"duration_ms":ms,"fence":fence})
}

fn service(fence: &Value, armed: bool) -> Value {
    json!({"service":"/arm","request_json":{"data":armed},"fence":fence})
}

fn action_id(run: &Value) -> Value {
    assert_eq!(run["state"], "running", "{run}");
    assert!(run["action_id"].is_string());
    json!({"action_id":run["action_id"]})
}

async fn canceled(client: &Session<'_>, mut id: Value) {
    id["wait_ms"] = json!(15000);
    assert_eq!(client.tool("action_status", id).await["state"], "canceled");
}

async fn actions(a: &Session<'_>, b: &Session<'_>, fence: &Value) {
    let mut short = goal(fence, 5);
    short["wait_ms"] = json!(15000);
    let mut progress = b.progress("action_start", short).await;
    let first = progress.next().await.unwrap();
    assert_eq!(first["method"], "notifications/progress", "{first}");
    assert_eq!(first["params"]["progressToken"], "count");
    let messages = progress.collect::<Vec<_>>().await;
    let done = &messages.last().unwrap()["result"]["structuredContent"];
    assert_eq!(done["state"], "succeeded");
    assert_eq!(done["result"]["total"], 5);

    let motion = drive(fence, 2000);
    let id = action_id(&a.tool("action_start", goal(fence, 1000000)).await);
    b.denied("action_cancel", &id, "REQUEST_FAILED").await;
    for client in [a, b] {
        client
            .denied("teleop_cmd", &motion, "ACTION_IN_FLIGHT")
            .await;
    }
    a.tool("action_cancel", id.clone()).await;
    canceled(a, id).await;

    // A broken feedback frame, a closed POST and a rejected cancel each
    // leave the interlock held until the robot supplies its terminal result.
    let id = action_id(&a.tool("action_start", goal(fence, i32::MAX)).await);
    let mut wait = id.clone();
    wait["wait_ms"] = json!(15000);
    let mut updates = a.progress("action_status", wait).await;
    assert_eq!(
        updates.next().await.unwrap()["method"],
        "notifications/progress"
    );
    drop(updates);
    assert_eq!(
        a.tool("action_status", id.clone()).await["feedback_error"]["code"],
        "REQUEST_FAILED"
    );
    for expected in ["REJECTED", "OK", "OK"] {
        b.denied("teleop_cmd", &motion, "ACTION_IN_FLIGHT").await;
        let reply = a.tool("action_cancel", id.clone()).await;
        assert_eq!(reply["cancel"]["code"], expected);
        assert_eq!(reply["state"], "running");
    }
    b.denied("teleop_cmd", &motion, "ACTION_IN_FLIGHT").await;
    a.tool("service_call", service(fence, false)).await;
    canceled(a, id).await;
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn fleet_and_fencing() {
    // Same deadline as the former live SDK suite, including DDS discovery
    // twice (a crash and restart) and the two independent MoQ publishers.
    tokio::time::timeout(Duration::from_secs(60), fleet())
        .await
        .unwrap();
}

async fn fleet() {
    let domain = dds::claim_dds_domain();
    let (_relay, addr) = process::relay().await;
    let url = format!("tcp://{addr}/bot");
    let mut peer = Peer::start(domain.id()).await;
    let bridge = up(&url, domain.id()).await;
    let server = Server::start(&addr).await;
    let a = server.open().await;
    let b = server.open().await;
    let missing = a
        .result("tools/call", json!({"name":"lease_status","arguments":{}}))
        .await;
    assert_eq!(missing["isError"], true);
    assert_eq!(missing["structuredContent"]["code"], "REQUEST_FAILED");
    let mut updates = a.stream().await;
    a.ready(&mut updates).await;
    let list = a.result("resources/list", json!({})).await;
    assert!(
        list["resources"]
            .as_array()
            .unwrap()
            .iter()
            .any(|r| r["name"] == "bot lease" && r["_meta"]["untrusted"] == true),
        "{list}"
    );
    let first = a.lease().await;
    let fence = &first["fence"];
    assert!(fence.is_object());
    let epoch = first["lease_epoch"].as_u64().unwrap();
    let publish = json!({"topic":"/chatter","message_json":{"data":"hi"},"fence":fence});
    assert_eq!(
        a.tool("service_call", service(fence, true)).await["response"]["message"],
        "armed"
    );
    let denied = a
        .denied("topic_publish", &publish, "TOPIC_NOT_PUBLISHABLE")
        .await;
    assert_eq!(denied["untrusted"], true);
    let mut expired = service(fence, true);
    expired["fence"]["deadline_ms"] = json!(1);
    a.denied("service_call", &expired, "STALE_FENCE").await;
    actions(&a, &b, fence).await;

    let stream = b.stream().await;
    let other = action_id(&b.tool("action_start", goal(fence, 1000001)).await);
    let mine = action_id(&a.tool("action_start", goal(fence, 1000002)).await);
    assert_ne!(mine, other);
    // Every POST is demonstrably in flight once it emits its first update.
    let mut wait = other.clone();
    wait["wait_ms"] = json!(15000);
    let mut pending = vec![];
    for _ in 0..32 {
        let mut progress = b.progress("action_status", wait.clone()).await;
        assert_eq!(
            progress.next().await.unwrap()["method"],
            "notifications/progress"
        );
        pending.push(progress);
    }
    let busy: Value = b.post("ping", json!({})).await.json().await.unwrap();
    assert_eq!(busy["error"]["message"], "session busy");
    assert_eq!(a.result("ping", json!({})).await, json!({}));
    drop(pending);
    drop(stream);
    peer.canceled(1000001).await;
    assert_eq!(
        a.tool("action_status", mine.clone()).await["state"],
        "running"
    );

    // A separate higher-ranked operator sends only reliable controls.
    // In particular, any zero on DDS after release must come from up.
    let origin = moq_tokio::origin::spawn();
    let inbound = moq_tokio::origin::spawn();
    let mut robots = inbound.consume().follow("ros", None).unwrap();
    let _connection = moq_tokio::connect::Config::default()
        .init(Default::default())
        .unwrap()
        .with_publisher(origin.consume().with_hidden(true))
        .with_subscriber(inbound)
        .connect(url.parse::<url::Url>().unwrap())
        .await
        .unwrap();
    let original = robots.available().await.unwrap().unwrap();
    assert_eq!(
        original.info().identity.as_ref().unwrap().as_str(),
        first["broadcast_identity"]
    );
    let route = origin
        .route(
            ".ros/cmd/rank-10/human",
            moq_net::origin::RouteOptions::hidden(),
        )
        .unwrap();
    let mut track = route
        .broadcast()
        .create_track(
            "lease",
            moq_net::track::Info::default()
                .with_timescale(moq_net::Timescale::MICRO)
                .with_max_age(None),
        )
        .unwrap();
    route.announce().unwrap();
    let mut demand = track.demand();
    while !demand.wanted() {
        demand.wanted_changed().await.unwrap();
    }
    let mut human = |kind: &str, expected: u64, grant: Option<u64>| {
        let command = json!({"kind":kind,"expected_lease_epoch":expected,"grant_id":grant,
            "expected_broadcast_identity":first["broadcast_identity"]});
        track
            .write_frame(moq_net::frame::Frame::new(
                moq_net::Timestamp::from_micros(expected + 1).unwrap(),
                serde_json::to_vec(&command).unwrap(),
            ))
            .unwrap();
    };
    human("claim", epoch, Some(1));
    peer.canceled(1000002).await;
    canceled(&a, mine).await;
    let mutations = [
        ("service_call", service(fence, true)),
        ("action_start", goal(fence, 1000000)),
        ("topic_publish", publish),
        ("teleop_cmd", drive(fence, 2000)),
    ];
    assert_eq!(a.epoch(&mut updates, epoch + 1).await["rank"], 10);
    for (name, args) in &mutations {
        a.denied(name, args, "LEASE_HELD").await;
    }
    while peer.events.try_recv().is_ok() {}
    human("release", epoch + 1, Some(1));
    peer.velocity(0.).await;
    let current = a.epoch(&mut updates, epoch + 2).await;
    for (name, args) in &mutations {
        let rejected = a.denied(name, args, "STALE_FENCE").await;
        assert_eq!(rejected["lease"]["lease_epoch"], epoch + 2);
    }

    let c = server.open().await;
    let moving = drive(&current["fence"], 2000);
    tokio::join!(a.denied("teleop_cmd", &moving, "LEASE_HELD"), async {
        peer.velocity(0.25).await;
        c.denied("action_start", &goal(fence, 1000000), "SESSION_TELEOP_BUSY")
            .await;
        c.denied("teleop_cmd", &moving, "SESSION_TELEOP_BUSY").await;
        c.close().await;
        assert_eq!(a.lease().await["rank"], 1);
        human("claim", epoch + 3, Some(2));
        peer.velocity(0.).await;
    });
    human("estop", epoch + 4, None);
    let stopped = a.epoch(&mut updates, epoch + 5).await;
    a.denied(
        "estop",
        &json!({"action":"clear","fence":stopped["fence"]}),
        "INSUFFICIENT_RANK",
    )
    .await;
    human("clear_estop", epoch + 5, None);
    let clear = a.epoch(&mut updates, epoch + 6).await;
    let id = action_id(&a.tool("action_start", goal(&clear["fence"], 1000003)).await);
    let stopped = a.tool("estop", json!({"action":"assert"})).await;
    peer.canceled(1000003).await;
    a.tool("action_cancel", id.clone()).await;
    canceled(&a, id).await;
    a.denied("service_call", &service(fence, true), "ESTOP_ACTIVE")
        .await;
    let clear = a
        .tool("estop", json!({"action":"clear","fence":stopped["fence"]}))
        .await;
    let released = a.tool("teleop_cmd", drive(&clear["fence"], 100)).await;
    assert_eq!(released["lease"]["owner"], 0);
    peer.velocity(0.25).await;
    peer.velocity(0.).await;
    while peer.events.try_recv().is_ok() {}
    let mut motion = drive(&released["fence"], 2000);
    motion["robot"] = json!("bot");
    let (response, ()) = tokio::join!(
        a.post(
            "tools/call",
            json!({"name":"teleop_cmd","arguments":motion})
        ),
        async {
            peer.velocity(0.25).await;
            a.close().await;
            peer.velocity(0.).await;
        }
    );
    assert_eq!(
        response.json::<Value>().await.unwrap()["error"]["message"],
        "session closed"
    );

    let d = server.open().await;
    let mut updates = d.stream().await;
    d.subscribe("lease").await;
    let before = d
        .epoch(
            &mut updates,
            released["lease"]["lease_epoch"].as_u64().unwrap() + 2,
        )
        .await;
    assert_eq!(before["owner"], 0);
    assert_eq!(before["estop"], false);
    drop(bridge);
    // The process log doesn't tell us when the relay withdrew the old
    // broadcast. A catalog watch bound to that identity ends on withdrawal.
    assert!(robots.available().await.unwrap().is_none());
    let _restart = up(&url, domain.id()).await;
    let restarted = robots.available().await.unwrap().unwrap();
    assert_ne!(restarted.info().identity, original.info().identity);
    d.ready(&mut updates).await;
    let after = d.lease().await;
    assert_ne!(after["broadcast_identity"], before["broadcast_identity"]);
    assert_eq!(
        after["broadcast_identity"],
        restarted.info().identity.as_ref().unwrap().as_str()
    );
    d.denied(
        "service_call",
        &service(&before["fence"], true),
        "ROBOT_RESTARTED",
    )
    .await;
    d.close().await;
}
