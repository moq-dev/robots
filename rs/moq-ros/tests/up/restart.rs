//! One robot, two relay processes and two separate operator sessions.
use super::*;
use moq_ros::rpc::LeaseSnapshot;
use moq_ros_dds::CmdVelFrame;
use rustdds::{
    StatusEvented,
    dds::statusevents::{DataReaderStatus, DataWriterStatus},
};
use serde_json::json;

struct Operator {
    _connection: moq_tokio::Connection,
    _route: moq_net::origin::Route,
    commands: moq_net::track::Producer,
    velocity: moq_net::datagram::Producer,
    leases: moq_json::snapshot::Consumer<LeaseSnapshot>,
}

impl Operator {
    async fn open(url: &str) -> Self {
        let origin = moq_tokio::origin::spawn();
        let inbound = moq_tokio::origin::spawn();
        let connection = moq_tokio::connect::Config::default()
            .init(Default::default())
            .unwrap()
            .with_publisher(origin.consume().with_hidden(true))
            .with_subscriber(inbound.clone())
            .connect(url.parse::<url::Url>().unwrap())
            .await
            .unwrap();
        let ros = inbound
            .consume()
            .follow("ros", None)
            .unwrap()
            .available()
            .await
            .unwrap()
            .unwrap();
        let leases =
            moq_json::snapshot::Consumer::new(ros.track("lease").unwrap(), Default::default());
        let route = origin
            .route(
                ".ros/cmd/rank-3/driver",
                moq_net::origin::RouteOptions::hidden(),
            )
            .unwrap();
        let commands = route
            .broadcast()
            .create_track(
                "lease",
                moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO),
            )
            .unwrap();
        let mut velocity = route
            .broadcast()
            .create_datagrams(
                "cmd_vel",
                moq_net::datagram::Info::default().with_timescale(moq_net::Timescale::MICRO),
            )
            .unwrap();
        route.announce().unwrap();
        let mut demand = commands.demand();
        while !demand.wanted() {
            demand.wanted_changed().await.unwrap();
        }
        while velocity.priority().is_none() {
            velocity.priority_changed().await;
        }
        Self {
            _connection: connection,
            _route: route,
            commands,
            velocity,
            leases,
        }
    }

    async fn lease(&mut self) -> LeaseSnapshot {
        self.leases.next().await.unwrap().unwrap().value
    }

    fn send(&mut self, sequence: u64, kind: &str, expected: &LeaseSnapshot) {
        let command = json!({
            "kind":kind, "grant_id":sequence,
            "expected_broadcast_identity":expected.broadcast_identity,
            "expected_lease_epoch":expected.lease_epoch,
        });
        self.commands
            .write_frame(moq_net::frame::Frame::new(
                moq_net::Timestamp::from_micros(sequence).unwrap(),
                serde_json::to_vec(&command).unwrap(),
            ))
            .unwrap();
    }

    async fn drive(&mut self, sequence: u64, expected: &LeaseSnapshot) -> LeaseSnapshot {
        self.send(sequence, "claim", expected);
        let granted = self.lease().await;
        assert_eq!(granted.owner, moq_ros_dds::operator_key("driver"));
        assert_eq!(granted.lease_epoch, expected.lease_epoch + 1);
        assert_eq!(granted.grant_id, sequence);
        assert!(!granted.estop);
        let mut moving = zero_twist_payload();
        moving[4..12].copy_from_slice(&0.25f64.to_le_bytes());
        let frame = CmdVelFrame::new(granted.lease_epoch, granted.grant_id, moving)
            .unwrap()
            .encode()
            .unwrap();
        self.velocity
            .write(moq_net::datagram::Datagram::new(
                moq_net::Timestamp::from_micros(sequence).unwrap(),
                frame,
            ))
            .unwrap();
        granted
    }
}

type Publisher = rustdds::no_key::DataWriter<Vec<u8>, RawCdrAdapter>;

async fn publish_status(node: &rustdds::DomainParticipant) -> Publisher {
    let qos = rustdds::QosPolicyBuilder::new()
        .reliable(Duration::from_millis(100).into())
        .build();
    let topic = node
        .create_topic(
            "rt/status".into(),
            "std_msgs::msg::dds_::String_".into(),
            &qos,
            rustdds::TopicKind::NoKey,
        )
        .unwrap();
    let status = node
        .create_publisher(&qos)
        .unwrap()
        .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos))
        .unwrap();
    let mut events = status.as_async_status_stream();
    loop {
        if let DataWriterStatus::PublicationMatched { current, .. } = events.next().await.unwrap()
            && current.count() > 0
        {
            break;
        }
    }
    status
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn relay_restart_stops_motion_and_preserves_ring() {
    timeout(DEADLINE, restart()).await.unwrap();
}

async fn restart() {
    let domain = dds::claim_dds_domain();
    let (mut relay, addr) = process::relay().await;
    let url = format!("tcp://{addr}");
    let (reader, node) = reader(domain.id(), true);
    let (_up, writer) = start_up(&url, domain.id(), &["--ring", "30s"]).await;
    // The operator sends a single datagram. Wait for this specific DDS
    // writer before driving so the first volatile sample is observable.
    let mut events = reader.as_async_status_stream();
    loop {
        if let DataReaderStatus::SubscriptionMatched {
            writer: id,
            current,
            ..
        } = events.next().await.unwrap()
            && id == writer
            && current.count() > 0
        {
            break;
        }
    }
    let status = publish_status(&node).await;
    let before = b"\x00\x01\0\0\x04\0\0\0one\0".to_vec();
    let offline = b"\x00\x01\0\0\x04\0\0\0two\0".to_vec();
    status.write(before.clone(), None).unwrap();
    assert!(status.async_wait_for_acknowledgments().await.unwrap());
    let mut twists = twists(reader, writer);
    let mut driver = Operator::open(&url).await;
    let initial = driver.lease().await;
    let granted = driver.drive(1, &initial).await;
    let (moving, sample) = twists.next().await.unwrap();
    assert_ne!(sample, zero_twist_payload());

    let loss = Instant::now();
    relay.0.kill().unwrap();
    let (stop, sample) = timeout(PROMPT, twists.next())
        .await
        .expect("kept moving")
        .unwrap();
    let elapsed = loss.elapsed();
    eprintln!("relay kill to DDS zero Twist: {elapsed:?}");
    assert!(elapsed < PROMPT);
    assert_eq!(sample, zero_twist_payload());
    assert_eq!(stop, moving + 1);
    drop(relay);
    drop(driver);
    status.write(offline.clone(), None).unwrap();
    assert!(status.async_wait_for_acknowledgments().await.unwrap());

    let (_relay, _) = process::relay_at(&addr).await;
    let mut driver = Operator::open(&url).await;
    let latched = driver.lease().await;
    assert_eq!(latched.broadcast_identity, granted.broadcast_identity);
    assert_eq!(latched.lease_epoch, granted.lease_epoch + 1);
    assert_eq!(
        (latched.owner, latched.estop, latched.estop_rank),
        (0, true, 3)
    );
    // A rejected command need not produce a snapshot. The ordered clear
    // at that same epoch proves that the preceding claim did not advance it.
    driver.send(2, "claim", &latched);
    driver.send(3, "clear_estop", &latched);
    let clear = driver.lease().await;
    assert!(!clear.estop && clear.owner == 0);
    assert_eq!(clear.lease_epoch, latched.lease_epoch + 1);
    driver.drive(4, &clear).await;
    let (resumed, sample) = twists.next().await.unwrap();
    assert_eq!(resumed, stop + 1);
    assert_ne!(sample, zero_twist_payload());

    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("ring.mcap");
    let mut dump = Process::spawn(
        Command::new(BIN)
            .args(["dump", &url, "--from", "-30s", "--out"])
            .arg(&path),
    );
    let (code, log) = dump.exit().await;
    assert_eq!(code, Some(0), "{log}");
    let bytes = std::fs::read(path).unwrap();
    let history: Vec<_> = mcap::MessageStream::new(&bytes)
        .unwrap()
        .map(Result::unwrap)
        .filter(|m| m.channel.topic == "/status")
        .map(|m| m.data.into_owned())
        .collect();
    assert_eq!(history, [before, offline]);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn relay_restart_ends_the_recording_and_requires_a_fresh_prefix() {
    timeout(DEADLINE, record()).await.unwrap();
}

async fn record() {
    let domain = dds::claim_dds_domain();
    let (relay, addr) = process::relay().await;
    let url = format!("tcp://{addr}");
    let (_up, _) = start_up(&url, domain.id(), &[]).await;
    let dir = tempfile::tempdir().unwrap();
    let archive = dir.path().join("archive");
    let store = url::Url::from_directory_path(&archive).unwrap();
    let recorder =
        || Process::spawn(Command::new(BIN).args(["record", &url, "--store", store.as_str()]));
    let mut recording = recorder();
    recording.until("moq-ros recording").await;
    // The new topic's demand comes from the archive writer alone. By the
    // time it arrives the recorder has both control tracks and a new catalog.
    let node = open_rtps_participant(&domain.dds_config()).unwrap();
    let _probe = publish_status(&node).await;
    recording.until("moq-ros recording").await;
    drop(relay);
    let (_relay, _) = process::relay_at(&addr).await;
    let (code, log) = recording.exit().await;
    assert_eq!(code, Some(2), "{log}");
    let marker = archive.join("ros/.end");
    assert!(marker.exists(), "{log}");
    assert!(log.contains("fresh prefix"), "{log}");

    let path = dir.path().join("export.mcap");
    let (code, log) = Process::spawn(
        Command::new(BIN)
            .args(["export", "mcap", store.as_str(), "--out"])
            .arg(&path),
    )
    .exit()
    .await;
    assert_eq!(code, Some(0), "{log}");
    let bytes = std::fs::read(path).unwrap();
    let leases: Vec<_> = mcap::MessageStream::new(&bytes)
        .unwrap()
        .map(Result::unwrap)
        .filter(|m| m.channel.topic == "/moq/lease")
        .map(|m| serde_json::from_slice::<LeaseSnapshot>(&m.data).unwrap())
        .collect();

    let mut operator = Operator::open(&url).await;
    assert_eq!(leases, [operator.lease().await]);
    for sealed in [true, false] {
        if !sealed {
            std::fs::remove_file(&marker).unwrap();
        }
        let (code, log) = recorder().exit().await;
        assert_eq!(code, Some(2), "{log}");
        assert!(
            log.contains("store already holds a recording of ros"),
            "{log}"
        );
        assert_eq!(marker.exists(), sealed);
    }
}
