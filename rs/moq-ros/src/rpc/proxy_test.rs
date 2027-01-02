use super::*;
use moq_ros_rattle::CompiledSchema;

// Independent CDR fixtures for ROS client and server assertions.
fn action_accepted_response() -> Vec<u8> {
    vec![0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
}

fn action_rejected_response() -> Vec<u8> {
    vec![0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
}

fn action_cancel_response(code: u8, goals: &[Uuid]) -> Vec<u8> {
    let mut response = vec![0, 1, 0, 0, code, 0, 0, 0];
    response.extend_from_slice(&(goals.len() as u32).to_le_bytes());
    for uuid in goals {
        response.extend_from_slice(uuid);
        response.extend_from_slice(&[0; 8]);
    }
    response
}

// A ROS-compatible node in a second participant. Observe each cancellation
// by UUID on the actual DDS CancelGoal request reader before answering it.
pub(in crate::rpc) async fn accept_and_check_cancellation(
    node: &rustdds::DomainParticipant,
    action: &moq_ros_dds::CatalogAction,
) -> (RpcWriter, RpcWriter) {
    async fn receive(reader: &mut RpcReader) -> (rustdds::WriteOptions, Vec<u8>) {
        let mut poll = tokio::time::interval(std::time::Duration::from_millis(2));
        loop {
            if let Some(sample) = reader.take_next_sample().unwrap() {
                let options = rustdds::WriteOptionsBuilder::new()
                    .related_sample_identity(sample.sample_info().sample_identity())
                    .build();
                return (options, sample.into_value());
            }
            poll.tick().await;
        }
    }
    let mut proxy = create_action_proxy(node, action, &action.name).unwrap();
    for i in 0..7 {
        let (reply, goal) = receive(&mut proxy.send_goal_reader).await;
        assert_eq!(goal[20], i);
        let uuid: [u8; 16] = goal[4..20].try_into().unwrap();
        assert_ne!(uuid, [0; 16]);
        proxy
            .send_goal_writer
            .write_with_options(action_accepted_response(), reply)
            .unwrap();
        let (result_reply, result_request) = receive(&mut proxy.get_result_reader).await;
        assert_eq!(&result_request[4..20], &uuid);
        let (reply, cancel) = receive(&mut proxy.cancel_reader).await;
        assert_eq!(cancel[4..20], uuid);
        assert_eq!(&cancel[20..], &[0; 8]);
        proxy
            .cancel_writer
            .write_with_options(
                if i >= 4 {
                    // A zero return code with an empty goals_canceling list
                    // must not acknowledge cancellation of our goal.
                    vec![0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
                } else {
                    action_cancel_response(0, &[uuid])
                },
                reply,
            )
            .unwrap();
        if i >= 5 {
            let (reply, cancel) = receive(&mut proxy.cancel_reader).await;
            assert_eq!(cancel[4..20], uuid);
            proxy
                .cancel_writer
                .write_with_options(action_cancel_response(0, &[uuid]), reply)
                .unwrap();
        }
        let terminal = if i == 4 { 6 } else { 5 };
        proxy
            .get_result_writer
            .write_with_options(vec![0, 1, 0, 0, terminal, 42], result_reply)
            .unwrap();
    }
    // Keep the responder online until the client receives the last reply.
    (proxy.cancel_writer, proxy.get_result_writer)
}

#[test]
fn action_result_response_round_trips_through_full_schema() {
    let codec = ActionResultCodec {
        result: CompiledSchema::new("demo/action/Test_Result", "uint8 value\n", "").unwrap(),
        full: CompiledSchema::new(
            "demo/action/Test_GetResult_Response",
            "int8 status\ndemo/action/Test_Result result\n",
            "demo/action/Test_Result\nuint8 value\n",
        )
        .unwrap(),
    };
    let payload = codec.result.encode("{\"value\":7}").unwrap();
    let response = action_result_response(&payload, &codec, 4).unwrap();
    assert_eq!(
        codec.full.decode(&response).unwrap(),
        "{\"status\":4,\"result\":{\"value\":7}}"
    );
    // A malformed result must not be forwarded as an empty one.
    for malformed in [&[][..], &[0, 1, 0, 0]] {
        let error = action_result_response(malformed, &codec, 4).unwrap_err();
        assert_eq!(error.to_string(), "invalid CDR frame");
    }
}

#[test]
fn simultaneous_owners_never_both_withdraw_during_marker_race() {
    let now = Instant::now();
    let low = GUID::from_bytes([1; 16]);
    let high = GUID::from_bytes([2; 16]);
    let mut winner = Ownership::default();
    let mut loser = Ownership::default();
    for (state, local) in [(&mut winner, low), (&mut loser, high)] {
        state.observe("test", now, local, BTreeSet::new(), &BTreeSet::new());
        assert!(state.serving());
    }
    winner.observe("test", now, low, [high].into(), &BTreeSet::new());
    loser.observe("test", now, high, [low].into(), &BTreeSet::new());
    assert_eq!(winner.phase, Phase::Active);
    assert!(!winner.serving());
    assert_eq!(loser.phase, Phase::Draining);
    winner.observe(
        "test",
        now + MARKER_WINDOW,
        low,
        [high].into(),
        &[high].into(),
    );
    assert!(winner.serving());
    loser.observe("test", now, high, [low].into(), &[low].into());
    assert_eq!(loser.phase, Phase::Draining);
    loser.observe("test", now, high, BTreeSet::new(), &BTreeSet::new());
    assert!(loser.serving());
}

#[test]
fn standby_does_not_preempt_and_native_confirmation_has_a_deadline() {
    let now = Instant::now();
    let low = GUID::from_bytes([1; 16]);
    let high = GUID::from_bytes([2; 16]);
    let mut owner = Ownership::default();
    owner.observe("test", now, low, [high].into(), &[high].into());
    assert_eq!(owner.phase, Phase::Passive);
    for disappeared in [true, false] {
        owner.observe("test", now, low, BTreeSet::new(), &BTreeSet::new());
        assert!(owner.serving());
        owner.observe("test", now, low, [high].into(), &BTreeSet::new());
        assert_eq!(owner.phase, Phase::Active);
        assert!(!owner.serving());
        if disappeared {
            owner.observe(
                "test",
                now + DISCOVERY_POLL,
                low,
                BTreeSet::new(),
                &BTreeSet::new(),
            );
            assert!(owner.serving());
        }
    }
    owner.observe(
        "test",
        now + MARKER_WINDOW,
        low,
        [high].into(),
        &BTreeSet::new(),
    );
    assert_eq!(owner.phase, Phase::Draining);
}

#[test]
fn empty_action_results_have_a_default() {
    const EMPTY: &str = "std_msgs/msg/Empty\n";
    for (definition, references, frame, json) in [
        (
            "",
            "",
            &[0, 1, 0, 0, 0, 0, 0, 0][..],
            r#"{"status":6,"result":{}}"#,
        ),
        (
            "std_msgs/msg/Empty result\n",
            EMPTY,
            &[0, 1, 0, 0, 0],
            r#"{"status":6,"result":{"result":{}}}"#,
        ),
        (
            "byte structure_needs_at_least_one_member\n",
            "",
            &[0, 1, 0, 0, 0, 0, 0, 0],
            r#"{"status":6,"result":{}}"#,
        ),
        (
            "string structure_needs_at_least_one_member\n",
            "",
            &[0, 1, 0, 0, 1, 0, 0, 0, 0],
            r#"{"status":6,"result":{"structure_needs_at_least_one_member":""}}"#,
        ),
    ] {
        let name = "demo/action/Test_Result";
        let canonical = moq_ros_dds::ros_schema::canonical_json_with_references_text(
            name, definition, references,
        );
        let type_hash = moq_ros_rattle::ros_cdr::hash_type_description(&canonical).unwrap();
        let types = [moq_ros_dds::CatalogType {
            type_name: name.into(),
            type_hash: type_hash.clone(),
            definition: serde_json::from_str(&canonical).unwrap(),
        }];
        let action = moq_ros_dds::CatalogAction {
            name: "/test".into(),
            goal_type: "demo/action/Test_Goal".into(),
            result_type: name.into(),
            feedback_type: "demo/action/Test_Feedback".into(),
            goal_hash: String::new(),
            result_hash: type_hash,
            feedback_hash: String::new(),
        };
        let codec = ActionResultCodec::compile(&types, &action).unwrap();
        let payload = action_result_default_payload(&types, &action, &codec).unwrap();
        assert_eq!(payload, frame);
        let response = action_result_response(&payload, &codec, 6).unwrap();
        assert_eq!(codec.full.decode(&response).unwrap(), json);
    }

    // IDL char (type_id = 13) action results verify, compile, and build default payloads,
    // while tampered result_hash values fail closed.
    let idl = "module demo { struct Char_Result { char status_char; char tag[2]; }; };";
    let name = "demo/action/Char_Result";
    let canonical = moq_ros_dds::ros_schema::idl_canonical_json_text(name, idl, "").unwrap();
    let hash = moq_ros_dds::ros_schema::hash_idl_text(name, idl, "").unwrap();
    let types = [moq_ros_dds::CatalogType {
        type_name: name.into(),
        type_hash: hash.clone(),
        definition: serde_json::from_str(&canonical).unwrap(),
    }];
    let action = moq_ros_dds::CatalogAction {
        name: "/char".into(),
        goal_type: "demo/action/Char_Goal".into(),
        result_type: name.into(),
        feedback_type: "demo/action/Char_Feedback".into(),
        goal_hash: String::new(),
        result_hash: hash,
        feedback_hash: String::new(),
    };
    let codec = ActionResultCodec::compile(&types, &action).unwrap();
    let payload = action_result_default_payload(&types, &action, &codec).unwrap();
    assert_eq!(
        codec.result.decode(&payload).unwrap(),
        r#"{"status_char":0,"tag":[0,0]}"#
    );
    let response = action_result_response(&payload, &codec, 4).unwrap();
    assert_eq!(
        codec.full.decode(&response).unwrap(),
        r#"{"status":4,"result":{"status_char":0,"tag":[0,0]}}"#
    );
    let mut tampered = types.clone();
    tampered[0].type_hash = format!("RIHS01_{}", "0".repeat(64));
    assert!(ActionResultCodec::compile(&tampered, &action).is_err());
    let mut tampered_action = action;
    tampered_action.result_hash = format!("RIHS01_{}", "0".repeat(64));
    assert!(ActionResultCodec::compile(&tampered, &tampered_action).is_err());
}

// Exercise the actual RustDDS server loops. Control the remote completion at
// the transport boundary so the two discovery races have deterministic order.
use rpc::{RpcCall, RpcError, RpcFrame, RpcKind, RpcStatus};
use tokio::time::timeout;

const HASH: &str = "RIHS01_0000000000000000000000000000000000000000000000000000000000000000";

#[derive(Clone, Default)]
struct Robot {
    calls: Arc<std::sync::atomic::AtomicUsize>,
    finish: Arc<tokio::sync::Notify>,
}

impl RpcTransport for Robot {
    fn dial(&self, _: &str, mut frame: RpcFrame) -> Result<RpcCall, RpcError> {
        self.calls.fetch_add(1, Ordering::SeqCst);
        let finish = self.finish.clone();
        Ok(RpcCall::spawn(move |tx, mut cancel| async move {
            if frame.kind == RpcKind::ServiceRequest {
                frame.kind = RpcKind::ServiceResponse;
            } else {
                frame.kind = RpcKind::ActionAccepted;
                tx.send(frame.clone()).await.map_err(|_| RpcError::Closed)?;
                frame.kind = RpcKind::ActionFeedback;
                tx.send(frame.clone()).await.map_err(|_| RpcError::Closed)?;
                cancel.recv().await.ok_or(RpcError::Closed)?;
                frame.kind = RpcKind::ActionCancel;
                frame.status = Some(RpcStatus::ok());
                tx.send(frame.clone()).await.map_err(|_| RpcError::Closed)?;
                frame.kind = RpcKind::ActionResult;
                frame.status = Some(RpcStatus::error(
                    rpc::RpcStatusCode::Cancelled,
                    "cancelled",
                    None,
                ));
            }
            finish.notified().await;
            tx.send(frame).await.map_err(|_| RpcError::Closed)
        }))
    }
}

fn lease() -> Lease {
    Arc::new(std::sync::Mutex::new(Some(rpc::LeaseSnapshot {
        broadcast_identity: "test".into(),
        lease_epoch: 1,
        owner: 0,
        rank: 0,
        estop_rank: 0,
        changed_at: 0,
        ttl_ms: 0,
        estop: false,
    })))
}

fn participant(domain_id: u32) -> DomainParticipant {
    moq_ros_dds::open_rtps_participant(&DdsConfig {
        domain_id,
        localhost_only: true,
        ..Default::default()
    })
    .unwrap()
}

fn marker(node: &DomainParticipant) -> Marker {
    let topic = create_raw_topic(
        node,
        BRIDGE_MARKER_DDS_TOPIC.into(),
        BRIDGE_MARKER_DDS_TYPE.into(),
        &bridge_marker_qos(),
    )
    .unwrap();
    let writer = node
        .create_publisher(&topic_qos())
        .unwrap()
        .create_datawriter_no_key(&topic, Some(bridge_marker_qos()))
        .unwrap();
    Arc::new(tokio::sync::Mutex::new(writer))
}

pub(in crate::rpc) fn action() -> moq_ros_dds::CatalogAction {
    moq_ros_dds::CatalogAction {
        name: format!("/move_{}", std::process::id()),
        goal_type: "demo/action/Move_Goal".into(),
        feedback_type: "demo/action/Move_Feedback".into(),
        result_type: "demo/action/Move_Result".into(),
        goal_hash: HASH.into(),
        result_hash: HASH.into(),
        feedback_hash: HASH.into(),
    }
}

fn result_spec<R>(retain: R) -> ActionResultSpec<R> {
    ActionResultSpec {
        retain,
        codec: ActionResultCodec {
            result: CompiledSchema::new("demo/action/Move_Result", "uint8 value\n", "").unwrap(),
            full: CompiledSchema::new(
                "demo/action/Move_GetResult_Response",
                "int8 status\ndemo/action/Move_Result result\n",
                "demo/action/Move_Result\nuint8 value\n",
            )
            .unwrap(),
        },
        default_payload: vec![0, 1, 0, 0, 0],
    }
}

fn discovery(node: &DomainParticipant) -> Discovery {
    let (discovery, monitor) = Discovery::new(node.clone());
    tokio::spawn(monitor);
    discovery
}

fn join(node: &DomainParticipant, robot: &Robot) -> tokio::task::JoinHandle<Result<(), CliError>> {
    join_retaining(node, robot, || tokio::time::sleep(MAX_DDS_RPC_WAIT))
}

fn join_retaining<F: Future<Output = ()> + Send + 'static>(
    node: &DomainParticipant,
    robot: &Robot,
    retain: impl Fn() -> F + Send + Sync + 'static,
) -> tokio::task::JoinHandle<Result<(), CliError>> {
    tokio::spawn(forward_local_action_proxy(
        discovery(node),
        robot.clone(),
        String::new(),
        action(),
        result_spec(retain),
        lease(),
        marker(node),
    ))
}

#[track_caller]
fn until(mut condition: impl FnMut() -> bool) -> impl Future<Output = ()> {
    let caller = std::panic::Location::caller();
    async move {
        let mut poll = tokio::time::interval(Duration::from_millis(2));
        timeout(MAX_DDS_RPC_WAIT, async {
            while !condition() {
                poll.tick().await;
            }
        })
        .await
        .unwrap_or_else(|_| panic!("DDS condition never met at {caller}"));
    }
}

/// Freezes an endpoint's confirmation clock and reports each ownership decision.
#[derive(Clone)]
pub(super) struct Probe {
    now: Arc<std::sync::Mutex<Instant>>,
    seen: Arc<tokio::sync::watch::Sender<Seen>>,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
struct Seen {
    phase: Phase,
    peers: usize,
    held: usize,
}

impl Probe {
    fn new() -> Self {
        Self {
            now: Arc::new(std::sync::Mutex::new(Instant::now())),
            seen: Default::default(),
        }
    }

    pub(super) fn now(&self) -> Instant {
        *self.now.lock().unwrap()
    }

    pub(super) fn record(&self, owner: &Ownership, held: usize) {
        self.seen.send_replace(Seen {
            phase: owner.phase,
            peers: owner.peers.len(),
            held,
        });
    }

    /// Expire the window of every writer being confirmed.
    fn confirm(&self) {
        *self.now.lock().unwrap() += MARKER_WINDOW;
    }

    #[track_caller]
    fn reached(&self, phase: Phase, peers: usize, held: usize) -> impl Future<Output = ()> {
        let caller = std::panic::Location::caller();
        let want = Seen { phase, peers, held };
        let mut seen = self.seen.subscribe();
        async move {
            let reached = timeout(MAX_DDS_RPC_WAIT, seen.wait_for(|s| *s == want))
                .await
                .is_ok_and(|s| s.is_ok());
            assert!(
                reached,
                "endpoint never reached {want:?} at {caller}, last {:?}",
                *seen.borrow()
            );
        }
    }
}

fn writers(node: &DomainParticipant, name: &str) -> Vec<GUID> {
    node.discovered_writers()
        .into_iter()
        .map(|w| w.publication_topic_data)
        .filter(|t| t.topic_name == name)
        .map(|t| t.key.from_prefix(node.guid().entity_id))
        .collect()
}

fn readers(node: &DomainParticipant, name: &str) -> Vec<GUID> {
    node.discovered_readers()
        .into_iter()
        .map(|r| r.subscription_topic_data)
        .filter(|t| t.topic_name() == name)
        .map(|t| t.key().from_prefix(node.guid().entity_id))
        .collect()
}

fn reader(node: &DomainParticipant, name: String, ty: &str) -> RpcReader {
    let qos = rpc_qos();
    let topic = create_raw_topic(node, name, ty.into(), &qos).unwrap();
    node.create_subscriber(&topic_qos())
        .unwrap()
        .create_datareader_no_key(&topic, Some(qos))
        .unwrap()
}

fn writer(node: &DomainParticipant, name: String, ty: &str) -> RpcWriter {
    let qos = rpc_qos();
    let topic = create_raw_topic(node, name, ty.into(), &qos).unwrap();
    node.create_publisher(&topic_qos())
        .unwrap()
        .create_datawriter_no_key(&topic, Some(qos))
        .unwrap()
}

struct Client {
    tx: RpcWriter,
    rx: RpcReader,
}

impl Client {
    fn new(node: &DomainParticipant, name: &str, ty: &str) -> Self {
        Self {
            tx: writer(node, format!("rq{name}Request"), &format!("{ty}_Request_")),
            rx: reader(node, format!("rr{name}Reply"), &format!("{ty}_Response_")),
        }
    }

    async fn matched(&self, count: i32) {
        self.match_counts(count, count).await;
    }

    async fn match_counts(&self, request_count: i32, reply_count: i32) {
        use rustdds::dds::statusevents::DataReaderStatus;
        let (mut requests, mut replies) = (None, None);
        until(|| {
            while let Some(status) = self.tx.try_recv_status() {
                if let DataWriterStatus::PublicationMatched { current, .. } = status {
                    requests = Some(current.count());
                }
            }
            while let Some(status) = self.rx.try_recv_status() {
                if let DataReaderStatus::SubscriptionMatched { current, .. } = status {
                    replies = Some(current.count());
                }
            }
            requests == Some(request_count) && replies == Some(reply_count)
        })
        .await;
    }

    fn send(&self, data: Vec<u8>) -> RequestId {
        RequestId {
            identity: self
                .tx
                .write_with_options(data, Default::default())
                .unwrap(),
            header: None,
        }
    }

    async fn expect(&mut self, id: RequestId, owner: GUID, data: &[u8]) {
        let sample = receive(&mut self.rx).await;
        assert_eq!(
            sample.sample_info().sample_identity().writer_guid.prefix,
            owner.prefix
        );
        let mut expected = data.to_vec();
        expected.resize(data.len().next_multiple_of(4), 0);
        assert_eq!(
            sample.sample_info().related_sample_identity(),
            Some(id.identity),
            "expected {expected:?}, got {sample:?}"
        );
        assert_eq!(id.response(sample).unwrap(), expected);
    }
}

async fn receive(reader: &mut RpcReader) -> rustdds::no_key::DataSample<Vec<u8>> {
    let mut sample = None;
    until(|| {
        sample = reader.take_next_sample().unwrap();
        sample.is_some()
    })
    .await;
    sample.unwrap()
}

struct ActionClient {
    goal: Client,
    result: Client,
    cancel: Client,
    feedback: RpcReader,
}

impl ActionClient {
    fn new(node: &DomainParticipant) -> Self {
        let base = format!("{}/_action", action().name);
        Self {
            goal: Client::new(
                node,
                &format!("{base}/send_goal"),
                "demo::action::dds_::Move_SendGoal",
            ),
            result: Client::new(
                node,
                &format!("{base}/get_result"),
                "demo::action::dds_::Move_GetResult",
            ),
            cancel: Client::new(
                node,
                &format!("{base}/cancel_goal"),
                "action_msgs::srv::dds_::CancelGoal",
            ),
            feedback: reader(
                node,
                format!("rt{base}/feedback"),
                "demo::action::dds_::Move_FeedbackMessage_",
            ),
        }
    }

    async fn matched(&self, count: i32) {
        tokio::join!(
            self.goal.matched(count),
            self.result.matched(count),
            self.cancel.matched(count)
        );
    }

    async fn start(&mut self, owner: GUID, uuid: Uuid) {
        let goal = action_payload_with_uuid(&[0, 1, 0, 0, 42], &uuid).unwrap();
        let id = self.goal.send(goal.clone());
        self.goal
            .expect(id, owner, &action_accepted_response())
            .await;
        let mut padded = goal;
        padded.resize(padded.len().next_multiple_of(4), 0);
        assert_eq!(receive(&mut self.feedback).await.into_value(), padded);
    }

    async fn cancel(&mut self, owner: GUID, uuid: Uuid, code: u8) {
        let id = self.cancel.send(rpc::action_cancel_request(&uuid));
        let targets = if code == 0 && uuid != [0; 16] {
            vec![uuid]
        } else {
            vec![]
        };
        self.cancel
            .expect(id, owner, &action_cancel_response(code, &targets))
            .await;
    }

    async fn unknown(&mut self, owner: GUID, uuid: Uuid) {
        let id = self.result.send(rpc::action_uuid_request(&uuid));
        self.result.expect(id, owner, &[0, 1, 0, 0, 0, 0]).await;
        self.cancel(owner, uuid, 2).await;
        self.cancel(owner, [0; 16], 0).await;
    }

    async fn finish_draining(&mut self, owner: GUID, uuid: Uuid, robot: &Robot) {
        let id = self.result.send(rpc::action_uuid_request(&uuid));
        self.cancel(owner, uuid, 0).await;
        self.cancel(owner, uuid, 0).await;
        robot.finish.notify_one();
        self.result.expect(id, owner, &[0, 1, 0, 0, 5, 42]).await;
    }

    async fn finish(&mut self, owner: GUID, uuid: Uuid, robot: &Robot) {
        self.finish_draining(owner, uuid, robot).await;
        self.cancel(owner, uuid, 3).await;
    }
}

#[tokio::test]
async fn sequential_join_mid_goal_stays_passive_then_promotes() {
    let domain = crate::test_dds::claim_dds_domain();
    let (node, first, second) = (
        participant(domain.id()),
        participant(domain.id()),
        participant(domain.id()),
    );
    let robot = Robot::default();
    let mut client = ActionClient::new(&node);
    let owner = join(&first, &robot);
    client.matched(1).await;
    let uuid = [7; 16];
    client.start(first.guid(), uuid).await;
    let standby = join(&second, &robot);
    let status = format!("rt{}/_action/status", action().name);
    until(|| writers(&second, &status) == [first.guid()]).await;
    // Observe through the whole discovery settle window, including promotion.
    let end = Instant::now() + MARKER_WINDOW + DISCOVERY_POLL;
    until(|| {
        assert_eq!(writers(&node, &status), [first.guid()]);
        Instant::now() >= end
    })
    .await;
    client.finish(first.guid(), uuid, &robot).await;
    client.unknown(first.guid(), [9; 16]).await;
    owner.abort();
    let _ = owner.await;
    until(|| writers(&node, &status) == [second.guid()]).await;
    client.matched(1).await;
    client.unknown(second.guid(), uuid).await;
    client.start(second.guid(), [8; 16]).await;
    client.finish(second.guid(), [8; 16], &robot).await;
    assert_eq!(robot.calls.load(Ordering::SeqCst), 2);
    standby.abort();
}

#[tokio::test]
async fn collision_preserves_draining_goal_and_only_winner_admits_new_goals() {
    let domain = crate::test_dds::claim_dds_domain();
    let node = participant(domain.id());
    let mut joins = [participant(domain.id()), participant(domain.id())];
    joins.sort_by_key(|p| p.guid());
    let [low, high] = joins;
    let robot = Robot::default();
    let mut client = ActionClient::new(&node);
    let action = action();
    let reply = format!("rr{}/_action/send_goalReply", action.name);
    let status = format!("rt{}/_action/status", action.name);
    // Both pass the vacant-topic check before either binds. Stall the lower
    // participant between check and bind until the other accepts its goal.
    let mut endpoint = Endpoint::new(discovery(&low), reply.clone());
    let low_marker = marker(&low);
    timeout(MAX_DDS_RPC_WAIT, endpoint.promote())
        .await
        .unwrap()
        .unwrap();
    // Draining must finish even if retention never elapses.
    let high_task = join_retaining(&high, &robot, std::future::pending);
    client.matched(1).await;
    client.start(high.guid(), [1; 16]).await;
    let proxy = create_action_proxy(&low, &action, &action.name).unwrap();
    let status_topic = proxy.status_writer.topic().clone();
    let spec = result_spec(|| tokio::time::sleep(MAX_DDS_RPC_WAIT));
    let fence = lease();
    let serve = serve_action(
        &mut endpoint,
        proxy,
        &robot,
        &action,
        &spec,
        &fence,
        &low_marker,
    );
    let exercise = async {
        client.matched(2).await;
        until(|| writers(&high, &reply) == [low.guid()] && writers(&low, &reply) == [high.guid()])
            .await;
        client.start(low.guid(), [2; 16]).await;
        // The winner must learn which goals the loser owns before it withdraws,
        // or it would answer for them. Matching alone does not deliver the
        // status, so wait for it on a reader that joins after the winner's.
        until(|| readers(&high, &status) == [low.guid()]).await;
        let mut witness = Overlap::new(&low, &status_topic).unwrap();
        let peers = BTreeSet::from([high.guid()]);
        until(|| {
            witness.observe(low.guid(), &peers);
            witness
                .statuses
                .values()
                .any(|s| s.owns(Control::Result([1; 16])))
        })
        .await;
        // Any request makes the winner read its pending statuses, so send a
        // duplicate goal. It is rejected without reaching the robot.
        let goal = action_payload_with_uuid(&[0, 1, 0, 0, 42], &[2; 16]).unwrap();
        let id = client.goal.send(goal);
        client
            .goal
            .expect(id, low.guid(), &action_rejected_response())
            .await;
        client.finish_draining(high.guid(), [1; 16], &robot).await;
        // Any delayed UNKNOWN from the winner would be the next sample.
        until(|| writers(&node, &reply) == [low.guid()] && writers(&low, &reply).is_empty()).await;
        client.finish(low.guid(), [2; 16], &robot).await;
        client.unknown(low.guid(), [1; 16]).await;
        assert_eq!(robot.calls.load(Ordering::SeqCst), 2);
        assert!(!high_task.is_finished());
        high_task.abort();
    };
    tokio::select! {
        result = serve => panic!("winner withdrew: {result:?}"),
        _ = exercise => {}
    }
}

#[tokio::test]
async fn draining_proxy_flushes_terminal_reply_without_waiting_for_retention() {
    let domain = crate::test_dds::claim_dds_domain();
    let node = participant(domain.id());
    let mut pair = [participant(domain.id()), participant(domain.id())];
    pair.sort_by_key(|p| p.guid());
    let [peer, bridge] = pair;
    let action = action();
    let reply = format!("rr{}/_action/send_goalReply", action.name);
    let robot = Robot::default();
    let mut client = ActionClient::new(&node);
    let mut endpoint = Endpoint::new(discovery(&bridge), reply.clone());
    let bridge_marker = marker(&bridge);
    endpoint.promote().await.unwrap();
    let proxy = create_action_proxy(&bridge, &action, &action.name).unwrap();
    let terminal = tokio::sync::Notify::new();
    let spec = result_spec(|| {
        terminal.notify_one();
        std::future::pending()
    });
    let fence = lease();
    let serve = async {
        serve_action(
            &mut endpoint,
            proxy,
            &robot,
            &action,
            &spec,
            &fence,
            &bridge_marker,
        )
        .await
        .unwrap();
        Instant::now()
    };
    let exercise = async {
        client.matched(1).await;
        client.start(bridge.guid(), [1; 16]).await;
        let other = writer(
            &peer,
            reply.clone(),
            "demo::action::dds_::Move_SendGoal_Response_",
        );
        until(|| writers(&bridge, &reply) == [peer.guid()]).await;
        // Each request refreshes ownership, so this cancellation starts the drain.
        client.cancel(bridge.guid(), [1; 16], 0).await;
        let started = Instant::now();
        robot.finish.notify_one();
        // GetResult reaches the reader after the last remote call has
        // completed. The draining proxy still owns this UUID.
        terminal.notified().await;
        let result = client.result.send(rpc::action_uuid_request(&[1; 16]));
        client
            .result
            .expect(result, bridge.guid(), &[0, 1, 0, 0, 5, 42])
            .await;
        until(|| writers(&node, &reply) == [peer.guid()]).await;
        (started, other)
    };
    let (withdrew, (started, _other)) = tokio::join!(serve, exercise);
    assert!(
        withdrew - started < REPLY_FLUSH,
        "acknowledged responses should not hit the flush timeout"
    );
}

#[tokio::test]
async fn native_action_preempts_then_leaves_during_drain() {
    let domain = crate::test_dds::claim_dds_domain();
    let node = participant(domain.id());
    let mut pair = [participant(domain.id()), participant(domain.id())];
    pair.sort_by_key(|p| p.guid());
    let [bridge, native] = pair;
    let action = action();
    let reply_topic = format!("rr{}/_action/send_goalReply", action.name);
    let server = create_action_proxy(&native, &action, &action.name).unwrap();
    let robot = Robot::default();
    // Discover the native server first, so the bridge cannot miss it.
    until(|| writers(&bridge, &reply_topic) == [native.guid()]).await;
    let probe = Probe::new();
    let task = tokio::spawn({
        let (bridge, robot, probe) = (bridge.clone(), robot.clone(), probe.clone());
        let (reply, action) = (reply_topic.clone(), action.clone());
        async move {
            let mut endpoint = Endpoint::new(discovery(&bridge), reply);
            endpoint.probe = Some(probe);
            run_action(
                &mut endpoint,
                &action.name,
                &robot,
                &action,
                &result_spec(|| tokio::time::sleep(MAX_DDS_RPC_WAIT)),
                &lease(),
                &marker(&bridge),
            )
            .await
        }
    });
    probe.reached(Phase::Passive, 1, 0).await;
    assert!(writers(&native, &reply_topic).is_empty());
    drop(server);
    let mut client = ActionClient::new(&node);
    client.matched(1).await;
    client.start(bridge.guid(), [3; 16]).await;
    let mut server = create_action_proxy(&native, &action, &action.name).unwrap();
    client.matched(2).await;
    until(|| writers(&bridge, &reply_topic) == [native.guid()]).await;
    let goal = action_payload_with_uuid(&[0, 1, 0, 0, 42], &[4; 16]).unwrap();
    let id = client.goal.send(goal);
    let request = receive(&mut server.send_goal_reader).await;
    assert_eq!(request.sample_info().sample_identity(), id.identity);
    reply(&server.send_goal_writer, id, action_rejected_response());
    client
        .goal
        .expect(id, native.guid(), &action_rejected_response())
        .await;
    // The bridge holds its copy of the goal until it confirms the server.
    probe.reached(Phase::Active, 1, 1).await;
    probe.confirm();
    probe.reached(Phase::Draining, 1, 0).await;
    assert_eq!(robot.calls.load(Ordering::SeqCst), 1);
    drop(server);
    until(|| writers(&bridge, &reply_topic).is_empty()).await;
    // Do not finish the first goal until the same live proxy accepts the next.
    client.start(bridge.guid(), [5; 16]).await;
    client.finish(bridge.guid(), [3; 16], &robot).await;
    client.finish(bridge.guid(), [5; 16], &robot).await;
    assert_eq!(robot.calls.load(Ordering::SeqCst), 2);
    task.abort();
}

#[tokio::test]
async fn service_holds_for_marker_and_flushes_accepted_call_before_withdrawal() {
    let domain = crate::test_dds::claim_dds_domain();
    let node = participant(domain.id());
    let mut pair = [participant(domain.id()), participant(domain.id())];
    pair.sort_by_key(|p| p.guid());
    let [bridge, peer] = pair;
    let name = format!("/set_{}", std::process::id());
    let definition = moq_ros_dds::CatalogService {
        name: name.clone(),
        request_type: "demo/srv/Set_Request".into(),
        response_type: "demo/srv/Set_Response".into(),
        request_hash: HASH.into(),
        response_hash: HASH.into(),
    };
    let reply_topic = format!("rr{name}Reply");
    let robot = Robot::default();
    let probe = Probe::new();
    let task = tokio::spawn({
        let (bridge, robot, probe) = (bridge.clone(), robot.clone(), probe.clone());
        let reply = reply_topic.clone();
        async move {
            let mut endpoint = Endpoint::new(discovery(&bridge), reply);
            endpoint.probe = Some(probe);
            run_service(
                &mut endpoint,
                &definition.name,
                &robot,
                &definition,
                &lease(),
                &marker(&bridge),
            )
            .await
        }
    });
    let mut client = Client::new(&node, &name, "demo::srv::dds_::Set");
    client.matched(1).await;
    let other = writer(&peer, reply_topic.clone(), "demo::srv::dds_::Set_Response_");
    until(|| writers(&bridge, &reply_topic) == [peer.guid()]).await;
    let data = vec![0, 1, 0, 0, 42, 0, 0, 0];
    let first = client.send(data.clone());
    // A delayed marker releases the held request, without mutual withdrawal.
    probe.reached(Phase::Active, 1, 1).await;
    assert_eq!(robot.calls.load(Ordering::SeqCst), 0);
    let delayed = marker(&peer);
    until(|| robot.calls.load(Ordering::SeqCst) == 1).await;
    drop(delayed);
    // The unmarked writer now has native precedence. Keep the first
    // remote call open through confirmation, then verify its final reply.
    until(|| writers(&bridge, BRIDGE_MARKER_DDS_TOPIC).is_empty()).await;
    client.send(data.clone());
    probe.reached(Phase::Active, 1, 1).await;
    probe.confirm();
    probe.reached(Phase::Draining, 1, 0).await;
    robot.finish.notify_one();
    client.expect(first, bridge.guid(), &data).await;
    until(|| writers(&node, &reply_topic) == [peer.guid()]).await;
    // RustDDS uses a four-event status channel. Observe the unmatch
    // before removing the competitor so the re-match cannot be lost.
    client.match_counts(0, 1).await;
    assert_eq!(robot.calls.load(Ordering::SeqCst), 1);
    drop(other);
    until(|| writers(&node, &reply_topic) == [bridge.guid()]).await;
    client.matched(1).await;
    let next = client.send(data.clone());
    until(|| robot.calls.load(Ordering::SeqCst) == 2).await;
    robot.finish.notify_one();
    client.expect(next, bridge.guid(), &data).await;
    assert_eq!(robot.calls.load(Ordering::SeqCst), 2);
    task.abort();
}

#[tokio::test]
async fn cached_unsupported_encoding_does_not_block_promotion() {
    // RpcCdr only accepts little-endian requests. Populate the participant's
    // shared cache with a real incompatible sample before replacing its reader.
    struct BigEndian;
    impl rustdds::no_key::SerializerAdapter<u32> for BigEndian {
        type Error = std::convert::Infallible;
        fn output_encoding() -> rustdds::RepresentationIdentifier {
            rustdds::RepresentationIdentifier::CDR_BE
        }
        fn to_bytes(value: &u32) -> Result<Bytes, Self::Error> {
            Ok(Bytes::copy_from_slice(&value.to_be_bytes()))
        }
    }
    let domain = crate::test_dds::claim_dds_domain();
    let (node, bridge) = (participant(domain.id()), participant(domain.id()));
    let name = format!("rq/set_{}Request", std::process::id());
    let ty = "demo::srv::dds_::Set_Request_";
    let qos = rpc_qos();
    let topic = create_raw_topic(&node, name.clone(), ty.into(), &qos).unwrap();
    let tx = node
        .create_publisher(&topic_qos())
        .unwrap()
        .create_datawriter_no_key::<u32, BigEndian>(&topic, Some(qos.clone()))
        .unwrap();
    let mut rx = reader(&bridge, name.clone(), ty);
    until(|| {
        matches!(
            tx.try_recv_status(),
            Some(DataWriterStatus::PublicationMatched { .. })
        )
    })
    .await;
    tx.write(42, None).unwrap();
    until(|| {
        matches!(
            rx.take_next_sample(),
            Err(rustdds::dds::result::ReadError::Deserialization { .. })
        )
    })
    .await;
    drop(rx);
    let topic = create_raw_topic(&bridge, name, ty.into(), &qos).unwrap();
    let sub = bridge.create_subscriber(&topic_qos()).unwrap();
    let mut fresh = request_reader(&sub, &topic, &qos).unwrap();
    assert!(fresh.take_next_sample().unwrap().is_none());
}

/// Refuse goals at once. A rejection proves that the proxy loop took a turn.
struct Offline;
impl RpcTransport for Offline {
    fn dial(&self, _: &str, _: RpcFrame) -> Result<RpcCall, RpcError> {
        Err(RpcError::Closed)
    }
}

pub(in crate::rpc) fn move_schemas() -> SchemaCatalog {
    let root = tempfile::tempdir().unwrap();
    for (path, definition) in [
        (
            "demo/action/Move.action",
            "uint8 value\n---\nuint8 value\n---\nuint8 value\n",
        ),
        (
            "action_msgs/srv/CancelGoal.srv",
            "GoalInfo goal_info\n---\nint8 return_code\nGoalInfo[] goals_canceling\n",
        ),
        (
            "action_msgs/msg/GoalInfo.msg",
            "unique_identifier_msgs/UUID goal_id\nbuiltin_interfaces/Time stamp\n",
        ),
        (
            "action_msgs/msg/GoalStatus.msg",
            "GoalInfo goal_info\nint8 status\n",
        ),
        (
            "action_msgs/msg/GoalStatusArray.msg",
            "GoalStatus[] status_list\n",
        ),
        ("unique_identifier_msgs/msg/UUID.msg", "uint8[16] uuid\n"),
        (
            "builtin_interfaces/msg/Time.msg",
            "int32 sec\nuint32 nanosec\n",
        ),
        (
            "service_msgs/msg/ServiceEventInfo.msg",
            "uint8 event_type\nbuiltin_interfaces/Time stamp\nuint8[16] client_gid\nint64 sequence_number\n",
        ),
    ] {
        let path = root.path().join(path);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(path, definition).unwrap();
    }
    SchemaCatalog::from_prefixes([root.path()]).unwrap()
}

/// A native client of one action endpoint on a raw Zenoh session.
struct NativeClient<'a> {
    session: &'a zenoh::Session,
    key: String,
    gid: [u8; 16],
    _token: zenoh::liveliness::LivelinessToken,
}
impl<'a> NativeClient<'a> {
    /// Derive the client from the liveliness token of the server it calls.
    async fn new(session: &'a zenoh::Session, server: &str) -> Self {
        let token = server
            .replace("/SS/", "/SC/")
            .replace("/moq_ros_bridge/", "/native/");
        let chunks: Vec<_> = token.split('/').collect();
        let (domain, name, ty, hash) = (chunks[1], chunks[9], chunks[10], chunks[11]);
        Self {
            session,
            key: format!("{domain}{}/{ty}/{hash}", name.replace('%', "/")),
            gid: xxhash_rust::xxh3::xxh3_128(token.as_bytes()).to_le_bytes(),
            _token: session.liveliness().declare_token(token).await.unwrap(),
        }
    }

    async fn call(&self, uuid: Uuid) -> zenoh::handlers::FifoChannelHandler<zenoh::query::Reply> {
        let mut header = 1i64.to_le_bytes().to_vec();
        header.extend(0i64.to_le_bytes());
        header.push(16);
        header.extend(self.gid);
        let mut data = vec![0, 1, 0, 0];
        data.extend(uuid);
        data.push(0);
        self.session
            .get(&self.key)
            .target(zenoh::query::QueryTarget::AllComplete)
            .payload(data)
            .attachment(header)
            .timeout(Duration::from_secs(60))
            .await
            .unwrap()
    }
}

async fn response(
    reply: zenoh::handlers::FifoChannelHandler<zenoh::query::Reply>,
) -> Option<Vec<u8>> {
    let reply = reply.recv_async().await.ok()?.into_result().unwrap();
    Some(reply.payload().to_bytes().into_owned())
}

#[tokio::test(flavor = "multi_thread")]
async fn zenoh_controls_wait_for_a_peer_check_slot_instead_of_being_dropped() {
    let config = zenoh::Config::from_json5(
        r#"{mode:"router",listen:{endpoints:["tcp/127.0.0.1:0"]},
            scouting:{multicast:{enabled:false},gossip:{enabled:false}}}"#,
    )
    .unwrap();
    let router = zenoh::open(config).await.unwrap();
    let locator = router.info().locators().await[0].to_string();
    let port = locator.rsplit(':').next().unwrap().parse().unwrap();
    // A peer bridge which holds every status query keeps its check pending.
    let peer = router.declare_queryable("0/**/@adv/**").await.unwrap();
    let graph = z::Graph::open(0, &move_schemas(), port, false)
        .await
        .unwrap()
        .unwrap();
    let proxy = tokio::spawn(async move {
        let spec = result_spec(std::future::pending::<()>);
        zenoh_action(&graph, &Offline, "", &action(), &spec, &lease()).await
    });

    // The proxy declares feedback last, but historical liveliness samples can arrive in any order.
    let tokens = router
        .liveliness()
        .declare_subscriber("@ros2_lv/0/**")
        .history(true)
        .await
        .unwrap();
    let required = ["send_goal", "get_result", "feedback"];
    let mut endpoints = BTreeMap::new();
    while endpoints.len() < required.len() {
        let token = tokens.recv_async().await.unwrap();
        let token = token.key_expr().to_string();
        for op in required {
            if token.contains(&format!("%_action%{op}/")) {
                endpoints.insert(op, token.clone());
            }
        }
    }
    let result = &endpoints["get_result"];
    let zid = result.split('/').nth(2).unwrap();
    // The lowest session ID is elected, so the highest is always a standby.
    let _standby = router
        .liveliness()
        .declare_token(result.replace(zid, &"f".repeat(32)))
        .await
        .unwrap();
    let goals = NativeClient::new(&router, &endpoints["send_goal"]).await;
    let results = NativeClient::new(&router, result).await;

    let mut replies = Vec::new();
    let mut held = Vec::new();
    for i in 0..rpc::MAX_RPC_CONCURRENCY {
        replies.push(results.call([i as u8; 16]).await);
        held.push(peer.recv_async().await.unwrap());
    }
    replies.push(results.call([255; 16]).await);
    // Each rejection is another turn of the proxy loop, which picks among the
    // ready inputs at random. Goals keep flowing and the extra control waits.
    for i in 0..32 {
        let reply = response(goals.call([i; 16]).await).await;
        assert_eq!(reply, Some(action_rejected_response()));
    }
    assert!(peer.try_recv().unwrap().is_none());
    assert!(!proxy.is_finished());

    drop((held, peer));
    let spec = result_spec(());
    let unknown = action_result_response(&spec.default_payload, &spec.codec, 0).unwrap();
    for (i, reply) in replies.into_iter().enumerate() {
        assert_eq!(response(reply).await, Some(unknown.clone()), "request {i}");
    }
    proxy.abort();
}

/// Act as a native action server for Dispatch. Publish the whole burst
/// before the client can even observe acceptance.
pub(in crate::rpc) async fn immediate_feedback(
    node: &DomainParticipant,
    burst: u8,
    finish: Option<tokio::sync::oneshot::Receiver<()>>,
) -> RpcWriter {
    let mut server = create_action_proxy(node, &action(), &action().name).unwrap();
    let (id, goal) = RequestId::from_request(receive(&mut server.send_goal_reader).await).unwrap();
    let uuid = goal[4..20].try_into().unwrap();
    for value in 1..=burst {
        let data = action_payload_with_uuid(&[0, 1, 0, 0, value], &uuid).unwrap();
        server.feedback_writer.write(data, None).unwrap();
    }
    reply(&server.send_goal_writer, id, action_accepted_response());
    let (id, request) =
        RequestId::from_request(receive(&mut server.get_result_reader).await).unwrap();
    assert_eq!(&request[4..20], &uuid);
    if let Some(finish) = finish {
        finish.await.unwrap();
    }
    assert!(server.cancel_reader.take_next_sample().unwrap().is_none());
    reply(&server.get_result_writer, id, vec![0, 1, 0, 0, 4, 42]);
    server.get_result_writer
}

#[tokio::test]
async fn joined_services_share_discovery_until_generation_shutdown() {
    let domain = crate::test_dds::claim_dds_domain();
    let bridge = participant(domain.id());
    let node = participant(domain.id());
    let origin = moq_tokio::origin::spawn();
    let transport =
        rpc::MoqSocketTransport::new(origin.clone(), origin.consume(), "operator").unwrap();
    let mut proxies = Proxies::new(
        RpcGraph::Dds(bridge.clone(), Some(marker(&bridge))),
        transport,
        String::new(),
        &move_schemas(),
    );
    let mut catalog = CatalogDocument {
        version: 1,
        clock: None,
        topics: vec![],
        types: vec![],
        actions: vec![],
        cameras: vec![],
        audio: vec![],
        qos_profiles: vec![],
        services: ["/first", "/second"]
            .into_iter()
            .map(|name| moq_ros_dds::CatalogService {
                name: name.into(),
                request_type: "demo/srv/Set_Request".into(),
                response_type: "demo/srv/Set_Response".into(),
                request_hash: HASH.into(),
                response_hash: HASH.into(),
            })
            .collect(),
    };
    proxies.update(&catalog).unwrap();
    let ProxyGraph::Dds(discovery, _) = &proxies.graph else {
        unreachable!()
    };
    let mut snapshots = discovery.writers.clone();
    until(|| {
        writers(&node, "rr/firstReply") == [bridge.guid()]
            && writers(&node, "rr/secondReply") == [bridge.guid()]
    })
    .await;
    assert_eq!(proxies.tasks.len(), 3); // one monitor plus both endpoints
    catalog.services.clear();
    proxies.update(&catalog).unwrap();
    until(|| {
        writers(&node, "rr/firstReply").is_empty() && writers(&node, "rr/secondReply").is_empty()
    })
    .await;
    proxies.shutdown().await;
    snapshots.borrow_and_update();
    assert!(snapshots.changed().await.is_err());
}

pub(in crate::rpc) async fn observe_disconnect_cancel(
    node: &DomainParticipant,
    permits: &tokio::sync::Semaphore,
) {
    let mut requests = reader(
        node,
        "rq/during_goalRequest".into(),
        "demo::srv::dds_::Set_Request_",
    );
    let responses = writer(
        node,
        "rr/during_goalReply".into(),
        "demo::srv::dds_::Set_Response_",
    );
    let def = action();
    let mut proxy = create_action_proxy(node, &def, &def.name).unwrap();
    let (id, goal) = RequestId::from_request(receive(&mut proxy.send_goal_reader).await).unwrap();
    let uuid = goal[4..20].try_into().unwrap();
    reply(&proxy.send_goal_writer, id, action_accepted_response());
    let (result_id, _) =
        RequestId::from_request(receive(&mut proxy.get_result_reader).await).unwrap();
    let (service_id, data) = RequestId::from_request(receive(&mut requests).await).unwrap();
    assert_eq!(permits.available_permits(), rpc::MAX_RPC_CONCURRENCY - 2);
    reply(&responses, service_id, data);
    let (id, data) = RequestId::from_request(receive(&mut proxy.cancel_reader).await).unwrap();
    assert_eq!(data, rpc::action_cancel_request(&uuid));
    // The socket has already gone away, but the ROS exchange is in flight.
    assert_eq!(permits.available_permits(), rpc::MAX_RPC_CONCURRENCY - 1);
    reply(&proxy.cancel_writer, id, action_cancel_response(0, &[uuid]));
    reply(&proxy.get_result_writer, result_id, vec![0, 1, 0, 0, 5, 42]);
    until(|| permits.available_permits() == rpc::MAX_RPC_CONCURRENCY).await;
}

#[test]
fn control_schemas_preserve_ros_layout_and_bound_cancel_lists() {
    assert_eq!(
        send_goal_response(true).unwrap(),
        action_accepted_response()
    );
    assert_eq!(
        send_goal_response(false).unwrap(),
        action_rejected_response()
    );
    let ids = [[1; 16], [2; 16]];
    let cancel = action_cancel_response(0, &ids);
    assert_eq!(super::action_cancel_response(0, &ids).unwrap(), cancel);
    let codec = rpc::CANCEL_GOAL.as_ref().unwrap();
    assert!(codec.decode(&cancel[..cancel.len() - 1]).is_err());
    assert!(
        codec
            .decode(&action_cancel_response(
                0,
                &[[0; 16]; rpc::MAX_RPC_CONCURRENCY + 1]
            ))
            .is_err()
    );

    let status = GoalStatusArray {
        status_list: ids
            .into_iter()
            .map(|uuid| GoalStatus {
                info: rpc::GoalInfo::new(uuid),
                status: 2,
            })
            .collect(),
    };
    // The second UUID follows status without alignment. Only its stamp pads.
    let expected = [
        &[0, 1, 0, 0, 2, 0, 0, 0][..],
        &ids[0],
        &[0; 8],
        &[2],
        &ids[1],
        &[0; 11],
        &[2],
    ]
    .concat();
    assert_eq!(
        encode_control(&GoalStatusArray::codec().unwrap(), &status).unwrap(),
        expected
    );
}

pub(in crate::rpc) async fn accept_during_shutdown(
    node: &DomainParticipant,
    received: tokio::sync::oneshot::Sender<()>,
    shutdown: tokio_util::sync::CancellationToken,
) -> impl Sized {
    let def = action();
    let mut proxy = create_action_proxy(node, &def, &def.name).unwrap();
    let (id, goal) = RequestId::from_request(receive(&mut proxy.send_goal_reader).await).unwrap();
    let uuid = goal[4..20].try_into().unwrap();
    received.send(()).unwrap();
    shutdown.cancelled().await;
    reply(&proxy.send_goal_writer, id, action_accepted_response());
    let (cancel, data) = RequestId::from_request(receive(&mut proxy.cancel_reader).await).unwrap();
    assert_eq!(data, rpc::action_cancel_request(&uuid));
    reply(
        &proxy.cancel_writer,
        cancel,
        action_cancel_response(0, &[uuid]),
    );
    // Keep writers alive for delivery, but deliberately withhold GetResult.
    proxy
}

#[tokio::test(flavor = "multi_thread")]
async fn zenoh_service_and_action_exit_cleanly_when_session_closes() {
    let config = zenoh::Config::from_json5(
        r#"{mode:"router",listen:{endpoints:["tcp/127.0.0.1:0"]},
            scouting:{multicast:{enabled:false},gossip:{enabled:false}}}"#,
    )
    .unwrap();
    let router = zenoh::open(config).await.unwrap();
    let locator = router.info().locators().await[0].to_string();
    let port = locator.rsplit(':').next().unwrap().parse().unwrap();
    let schemas = move_schemas();
    let srv_def = moq_ros_dds::CatalogService {
        name: "/cancel_test".into(),
        ..schemas.services()[0].clone()
    };
    let tokens = router
        .liveliness()
        .declare_subscriber("@ros2_lv/0/**")
        .history(true)
        .await
        .unwrap();
    let graph = z::Graph::open(0, &schemas, port, false)
        .await
        .unwrap()
        .unwrap();
    let srv_graph = graph.clone();
    let act_graph = graph.clone();
    let srv_task =
        tokio::spawn(async move { zenoh_service(&srv_graph, Offline, "", srv_def, lease()).await });
    let act_task = tokio::spawn(async move {
        let spec = result_spec(std::future::pending::<()>);
        zenoh_action(&act_graph, &Offline, "", &action(), &spec, &lease()).await
    });

    // Wait until both proxies have declared their queryables and parked in select!.
    let mut seen_srv = false;
    let mut seen_act = false;
    tokio::time::timeout(Duration::from_secs(5), async {
        while !(seen_srv && seen_act) {
            let token = tokens.recv_async().await.unwrap();
            let key = token.key_expr().as_str();
            if key.contains("%cancel_test/") {
                seen_srv = true;
            }
            // The last endpoint that an action proxy declares.
            if key.contains("%_action%feedback/") {
                seen_act = true;
            }
        }
    })
    .await
    .unwrap();

    // Closing the Zenoh session closes every queryable stream; neither proxy may panic.
    graph.close().await;
    let srv_result = tokio::time::timeout(Duration::from_secs(5), srv_task)
        .await
        .expect("zenoh_service did not exit on close")
        .expect("zenoh_service panicked on close");
    assert!(srv_result.is_ok(), "{srv_result:?}");
    let act_result = tokio::time::timeout(Duration::from_secs(5), act_task)
        .await
        .expect("zenoh_action did not exit on close")
        .expect("zenoh_action panicked on close");
    assert!(
        act_result.is_ok()
            || act_result
                .as_ref()
                .is_err_and(|e| e.to_string().contains("Zenoh server stopped")),
        "{act_result:?}"
    );
}
