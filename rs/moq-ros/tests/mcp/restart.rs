use super::*;

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn relay_restart_rebinds_resources_and_fences_on_the_same_session() {
    tokio::time::timeout(Duration::from_secs(30), restart())
        .await
        .unwrap();
}

async fn restart() {
    let domain = dds::claim_dds_domain();
    let (relay, addr) = process::relay().await;
    let url = format!("tcp://{addr}/bot");
    let (_up, _) = start(
        Command::new(BIN)
            .args(["up", &url, "--rmw", "dds", "--msg-path", SCHEMAS])
            .env("ROS_DOMAIN_ID", domain.id().to_string())
            .env("ROS_LOCALHOST_ONLY", "1"),
        "up connected",
    )
    .await;
    let mut client = Client::open(&url).await;
    client.tool(1, "lease_status", json!({}));
    let first = client.receive(1).await["structuredContent"]["fence"].clone();
    client.tool(2, "estop", json!({"action":"assert"}));
    let stopped = client.receive(2).await["structuredContent"]["fence"].clone();
    assert_ne!(first, stopped);
    let uri = json!({"uri":"ros://robot/lease"});
    client.send(3, "resources/subscribe", uri.clone());
    let a = client.messages.recv().await.unwrap();
    let b = client.messages.recv().await.unwrap();
    let (ack, update) = if a["id"] == 3 { (a, b) } else { (b, a) };
    assert_eq!(ack["result"], json!({}));
    assert_eq!(update["params"], uri);

    drop(relay);
    let (_relay, _) = process::relay_at(&addr).await;
    // No second initialize, subscribe or timed request. The existing watch
    // reports the initial lease of the re-announced robot.
    let update = client.messages.recv().await.unwrap();
    assert_eq!(update["method"], "notifications/resources/updated");
    assert_eq!(update["params"], uri);
    // Independently verify what a late subscriber sees. The retained
    // command must not reassert the answered stop after another clear.
    let inbound = moq_tokio::origin::spawn();
    let _connection = moq_tokio::connect::Config::default()
        .init(Default::default())
        .unwrap()
        .with_subscriber(inbound.clone())
        .connect(url.parse::<url::Url>().unwrap())
        .await
        .unwrap();
    let commands = inbound
        .consume()
        .follow(".ros/cmd/rank-1/agent", None)
        .unwrap()
        .available()
        .await
        .unwrap()
        .unwrap();
    let control = commands
        .track("lease")
        .unwrap()
        .subscribe(None)
        .await
        .unwrap();
    let mut group = control.ordered().next_group().await.unwrap().unwrap();
    let frame = group.read_frame().await.unwrap().unwrap();
    let retained: Value = serde_json::from_slice(&frame.payload).unwrap();
    assert_eq!(retained["kind"], "heartbeat");
    assert_eq!(retained["expected_lease_epoch"], 0);
    client.send(4, "resources/unsubscribe", uri);
    client.receive(4).await;
    client.tool(5, "lease_status", json!({}));
    let current = client.receive(5).await;
    assert_eq!(current["structuredContent"]["fence"], stopped);
    assert_eq!(current["structuredContent"]["estop"], true);
    client.tool(6, "estop", json!({"action":"clear","fence":first}));
    let stale = client.messages.recv().await.unwrap();
    assert_eq!(stale["result"]["structuredContent"]["code"], "STALE_FENCE");
    client.tool(7, "estop", json!({"action":"clear","fence":stopped}));
    let cleared = client.receive(7).await;
    assert_eq!(cleared["structuredContent"]["lease"]["estop"], false);
}
