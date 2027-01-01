//! DDS servers for remote Services and Actions. Open a socket only on demand.
use super::{
    RpcTransport, action_payload_with_uuid, codec::*, dds_action_type_name, dds_service_type_name,
};
use crate::*;
use moq_ros_dds::rpc::{Reader as RpcReader, RequestId, RpcCdr, Writer as RpcWriter};

use futures_util::{StreamExt, stream::FuturesUnordered};
use rustdds::{DomainParticipant, GUID};
use std::time::Duration;
use tokio::time::Instant;

type Marker = Arc<tokio::sync::Mutex<RawCdrWriter>>;
type Lease = Arc<std::sync::Mutex<Option<rpc::LeaseSnapshot>>>;

struct Proxy<T> {
    definition: T,
    task: tokio::task::JoinHandle<()>,
}

fn spawn_proxy(
    name: &str,
    work: impl Future<Output = Result<(), CliError>> + Send + 'static,
) -> tokio::task::JoinHandle<()> {
    let name = name.to_owned();
    tokio::spawn(async move {
        if let Err(error) = work.await {
            eprintln!("moq-ros: DDS proxy {name} stopped: {error}");
        }
    })
}

impl<T> Drop for Proxy<T> {
    fn drop(&mut self) {
        self.task.abort();
    }
}

pub(crate) struct Proxies {
    participant: rustdds::DomainParticipant,
    transport: rpc::MoqSocketTransport,
    prefix: String,
    lease: Lease,
    marker: Marker,
    services: BTreeMap<String, Proxy<moq_ros_dds::CatalogService>>,
    actions: BTreeMap<String, Proxy<moq_ros_dds::CatalogAction>>,
}

impl Proxies {
    pub(crate) fn new(
        participant: rustdds::DomainParticipant,
        transport: rpc::MoqSocketTransport,
        prefix: String,
        marker: Marker,
    ) -> Self {
        Self {
            participant,
            transport,
            prefix,
            lease: Default::default(),
            marker,
            services: Default::default(),
            actions: Default::default(),
        }
    }

    pub(crate) fn lease(&self, lease: rpc::LeaseSnapshot) -> Result<(), CliError> {
        *self.lease.lock().map_err(session_error)? = Some(lease);
        Ok(())
    }

    pub(crate) fn update(&mut self, catalog: &CatalogDocument) -> Result<(), CliError> {
        // Replace withdrawn or changed definitions before adding new endpoints.
        // Dropping an active proxy also resets its remote socket.
        let services: BTreeMap<_, _> = catalog.services.iter().map(|s| (&s.name, s)).collect();
        let actions: BTreeMap<_, _> = catalog.actions.iter().map(|a| (&a.name, a)).collect();
        self.services
            .retain(|name, p| !p.task.is_finished() && services.get(name) == Some(&&p.definition));
        self.actions
            .retain(|name, p| !p.task.is_finished() && actions.get(name) == Some(&&p.definition));
        for (name, service) in services {
            if self.services.contains_key(name) {
                continue;
            }
            let task = spawn_proxy(
                name,
                forward_local_service_proxy(
                    self.participant.clone(),
                    self.transport.clone(),
                    self.prefix.clone(),
                    service.clone(),
                    self.lease.clone(),
                    self.marker.clone(),
                ),
            );
            self.services.insert(
                name.clone(),
                Proxy {
                    definition: service.clone(),
                    task,
                },
            );
        }
        for (name, action) in actions {
            if self.actions.contains_key(name) {
                continue;
            }
            let spec = action_result_codec(&catalog.types, action).and_then(|codec| {
                let default_payload =
                    action_result_default_payload(&catalog.types, action, &codec)?;
                Ok(ActionResultSpec {
                    codec,
                    default_payload,
                    retain: || tokio::time::sleep(MAX_DDS_RPC_WAIT),
                })
            });
            let spec = match spec {
                Ok(spec) => spec,
                Err(error) => {
                    eprintln!("moq-ros: skipping unsupported action {name}: {error}");
                    continue;
                }
            };
            let task = spawn_proxy(
                name,
                forward_local_action_proxy(
                    self.participant.clone(),
                    self.transport.clone(),
                    self.prefix.clone(),
                    action.clone(),
                    spec,
                    self.lease.clone(),
                    self.marker.clone(),
                ),
            );
            self.actions.insert(
                name.clone(),
                Proxy {
                    definition: action.clone(),
                    task,
                },
            );
        }
        Ok(())
    }
}

struct LocalActionProxy {
    send_goal_reader: RpcReader,
    send_goal_writer: RpcWriter,
    feedback_writer: RpcWriter,
    get_result_reader: RpcReader,
    get_result_writer: RpcWriter,
    cancel_reader: RpcReader,
    cancel_writer: RpcWriter,
    status_writer: RpcWriter,
}

fn create_raw_topic(
    participant: &rustdds::DomainParticipant,
    name: String,
    type_name: String,
    qos: &rustdds::QosPolicies,
) -> Result<rustdds::Topic, CliError> {
    participant
        .create_topic(name, type_name, qos, rustdds::TopicKind::NoKey)
        .map_err(session_error)
}

// RustDDS only skips pre-match sequence numbers for an explicit
// Volatile policy. Replaying an earlier RPC on promotion is unsafe.
fn rpc_qos() -> rustdds::QosPolicies {
    remote_topic_qos(Some("volatile"), Some("reliable"), Some(64)).modify_by(
        &rustdds::QosPolicyBuilder::new()
            .durability(rustdds::dds::qos::policy::Durability::Volatile)
            .build(),
    )
}

// RustDDS keeps a participant-wide topic cache even after the last reader
// drops. Advance a new reader past that cache before advertising any replies,
// or re-promotion would execute requests from the previous binding again.
fn request_reader(
    subscriber: &rustdds::Subscriber,
    topic: &rustdds::Topic,
    qos: &rustdds::QosPolicies,
) -> Result<RpcReader, CliError> {
    let mut reader = subscriber
        .create_datareader_no_key::<Vec<u8>, RpcCdr>(topic, Some(qos.clone()))
        .map_err(session_error)?;
    // RustDDS advances its read cursor even on a deserialization error.
    // Skip those individual samples, allowing at most a full cache of bad
    // frames so a continuous publisher cannot pin this task in setup.
    let limit = qos
        .resource_limits()
        .ok_or_else(|| session_error("unbounded RPC reader"))?
        .max_samples;
    for _ in 0..=limit {
        match reader.take(rpc::MAX_RPC_CONCURRENCY, rustdds::ReadCondition::any()) {
            Ok(_) => return Ok(reader),
            Err(rustdds::dds::result::ReadError::Deserialization { .. }) => continue,
            Err(error) => return Err(session_error(error)),
        }
    }
    Err(session_error(
        "DDS request cache exceeded its resource limit",
    ))
}

fn create_action_proxy(
    participant: &rustdds::DomainParticipant,
    definition: &moq_ros_dds::CatalogAction,
    local: &str,
) -> Result<LocalActionProxy, CliError> {
    let qos = rpc_qos();
    let subscriber = participant
        .create_subscriber(&topic_qos())
        .map_err(session_error)?;
    let publisher = participant
        .create_publisher(&topic_qos())
        .map_err(session_error)?;
    let send_goal = create_raw_topic(
        participant,
        format!("rq{local}/_action/send_goalRequest"),
        dds_action_type_name(&definition.goal_type, "_SendGoal_Request")
            .ok_or_else(|| CliError::Session("remote action goal type is invalid".into()))?,
        &qos,
    )?;
    let send_goal_reply = create_raw_topic(
        participant,
        format!("rr{local}/_action/send_goalReply"),
        dds_action_type_name(&definition.goal_type, "_SendGoal_Response").ok_or_else(|| {
            CliError::Session("remote action goal response type is invalid".into())
        })?,
        &qos,
    )?;
    let feedback = create_raw_topic(
        participant,
        format!("rt{local}/_action/feedback"),
        dds_action_type_name(&definition.feedback_type, "_FeedbackMessage")
            .ok_or_else(|| CliError::Session("remote action feedback type is invalid".into()))?,
        &qos,
    )?;
    let get_result = create_raw_topic(
        participant,
        format!("rq{local}/_action/get_resultRequest"),
        dds_action_type_name(&definition.result_type, "_GetResult_Request").ok_or_else(|| {
            CliError::Session("remote action result request type is invalid".into())
        })?,
        &qos,
    )?;
    let get_result_reply = create_raw_topic(
        participant,
        format!("rr{local}/_action/get_resultReply"),
        dds_action_type_name(&definition.result_type, "_GetResult_Response").ok_or_else(|| {
            CliError::Session("remote action result response type is invalid".into())
        })?,
        &qos,
    )?;
    let cancel = create_raw_topic(
        participant,
        format!("rq{local}/_action/cancel_goalRequest"),
        "action_msgs::srv::dds_::CancelGoal_Request_".to_owned(),
        &qos,
    )?;
    let cancel_reply = create_raw_topic(
        participant,
        format!("rr{local}/_action/cancel_goalReply"),
        "action_msgs::srv::dds_::CancelGoal_Response_".to_owned(),
        &qos,
    )?;
    let status_qos = remote_topic_qos(Some("transient_local"), Some("reliable"), Some(1));
    let status = create_raw_topic(
        participant,
        format!("rt{local}/_action/status"),
        "action_msgs::msg::dds_::GoalStatusArray_".to_owned(),
        &status_qos,
    )?;
    Ok(LocalActionProxy {
        send_goal_reader: request_reader(&subscriber, &send_goal, &qos)?,
        get_result_reader: request_reader(&subscriber, &get_result, &qos)?,
        cancel_reader: request_reader(&subscriber, &cancel, &qos)?,
        send_goal_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&send_goal_reply, Some(qos.clone()))
            .map_err(session_error)?,
        feedback_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&feedback, Some(qos.clone()))
            .map_err(session_error)?,
        get_result_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&get_result_reply, Some(qos.clone()))
            .map_err(session_error)?,
        cancel_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&cancel_reply, Some(qos.clone()))
            .map_err(session_error)?,
        status_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&status, Some(status_qos))
            .map_err(session_error)?,
    })
}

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

fn action_result_response(
    payload: &[u8],
    codec: &ActionResultCodec,
    status: i8,
) -> Result<Vec<u8>, CliError> {
    let decoded = codec.result.decode(payload).map_err(session_error)?;
    let value: serde_json::Value = serde_json::from_str(&decoded).map_err(session_error)?;
    let response = serde_json::json!({"status": status, "result": value});
    codec
        .full
        .encode(&response.to_string())
        .map_err(session_error)
}

type Uuid = [u8; 16];

struct Goal {
    request: RequestId,
    cancel: tokio::sync::mpsc::Sender<()>,
    status: u8,
    waiting: BTreeSet<RequestId>,
    result: Option<Vec<u8>>,
}

#[derive(Default)]
struct Cancellation {
    pending: BTreeSet<Uuid>,
    accepted: Vec<Uuid>,
}

fn publish_status(writer: &RpcWriter, goals: &BTreeMap<Uuid, Goal>) {
    let mut data = vec![0, 1, 0, 0, 0, 0, 0, 0];
    let mut count = 0u32;
    for (uuid, goal) in goals {
        if goal.status == 0 {
            continue;
        }
        // The UUID starts with an octet array (alignment 1). Only its
        // following Time is 4-byte aligned, including after a prior status.
        data.extend_from_slice(uuid);
        data.resize(data.len().next_multiple_of(4) + 8, 0);
        data.push(goal.status);
        count += 1;
    }
    data[4..8].copy_from_slice(&count.to_le_bytes());
    if let Err(error) = writer.write(data, None) {
        eprintln!("moq-ros: DDS status publish failed: {error}");
    }
}

fn reply(writer: &RpcWriter, id: RequestId, value: Vec<u8>) {
    let options = rustdds::WriteOptionsBuilder::new()
        .related_sample_identity(id.identity)
        .build();
    let Ok(value) = id.encapsulate(value) else {
        eprintln!("moq-ros: invalid DDS reply payload");
        return;
    };
    if let Err(error) = writer.write_with_options(value, options) {
        eprintln!("moq-ros: DDS RPC reply failed: {error}");
    }
}

fn finish_cancellation(
    writer: &RpcWriter,
    requests: &mut BTreeMap<RequestId, Cancellation>,
    uuid: Uuid,
    accepted: bool,
) {
    for (id, request) in requests.iter_mut() {
        if request.pending.remove(&uuid) && accepted {
            request.accepted.push(uuid);
        }
        if request.pending.is_empty() {
            let data =
                action_cancel_response(u8::from(request.accepted.is_empty()), &request.accepted);
            reply(writer, *id, data);
        }
    }
    requests.retain(|_, request| !request.pending.is_empty());
}

fn request_frame(
    lease: &Lease,
    kind: rpc::RpcKind,
    hash: &str,
    payload: Vec<u8>,
) -> Result<rpc::RpcFrame, CliError> {
    let current = lease.lock().map_err(session_error)?;
    let lease = current
        .as_ref()
        .ok_or_else(|| session_error("missing lease"))?;
    let fence = rpc::CausalFence::new(&lease.broadcast_identity, lease.lease_epoch)
        .map_err(session_error)?;
    rpc::RpcFrame::new(kind, hash, fence, payload).map_err(session_error)
}

async fn advance(
    uuid: Uuid,
    mut call: rpc::RpcCall,
) -> (
    Uuid,
    rpc::RpcCall,
    Result<Option<rpc::RpcFrame>, rpc::RpcError>,
) {
    let event = call.next().await;
    (uuid, call, event)
}

// Allow SEDP to deliver the marker separately from the reply writer. Sample
// discovery twice per confirmation window, including during startup.
const MARKER_WINDOW: Duration = Duration::from_millis(200);
const DISCOVERY_POLL: Duration = MARKER_WINDOW.checked_div(2).unwrap();

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
enum Phase {
    #[default]
    Passive,
    Active,
    Draining,
}

#[derive(Default)]
struct Ownership {
    phase: Phase,
    // A new unmarked writer must not restart another writer's deadline.
    confirming: BTreeMap<GUID, Instant>,
    peers: BTreeSet<GUID>,
    warned: bool,
}

impl Ownership {
    fn observe(
        &mut self,
        reply: &str,
        now: Instant,
        local: GUID,
        peers: BTreeSet<GUID>,
        bridges: &BTreeSet<GUID>,
    ) {
        self.confirming
            .retain(|id, _| peers.contains(id) && !bridges.contains(id));
        let mut contested = false;
        let mut yield_to = None;
        for &peer in &peers {
            let bridge = bridges.contains(&peer);
            let native =
                !bridge && now >= *self.confirming.entry(peer).or_insert(now + MARKER_WINDOW);
            if self.phase == Phase::Passive || peer < local || native {
                contested = true;
                // A lower GUID wins immediately, but wait to label it until
                // its marker arrives or the confirmation window elapses.
                if native {
                    yield_to = Some("native server");
                } else if bridge {
                    yield_to.get_or_insert("peer bridge");
                }
            }
        }
        self.peers = peers;
        if contested {
            if self.phase == Phase::Active {
                self.phase = Phase::Draining;
            }
            if !self.warned
                && let Some(reason) = yield_to
            {
                self.warned = true;
                eprintln!("moq-ros: DDS proxy {reply} yielding to {reason}");
            }
        } else {
            self.phase = Phase::Active;
            self.warned = false;
        }
    }

    fn serving(&self) -> bool {
        self.phase == Phase::Active && self.confirming.is_empty()
    }
}

// RustDDS exposes GUID but keeps the GuidPrefix type private. Compare the
// participant GUIDs (same entity id), never the individual writer ids.
struct Endpoint<'a> {
    participant: &'a DomainParticipant,
    reply: String,
    owner: Ownership,
    poll: tokio::time::Interval,
    held: VecDeque<(RequestId, Vec<u8>)>,
    #[cfg(test)]
    probe: Option<test::Probe>,
}

impl<'a> Endpoint<'a> {
    fn new(participant: &'a DomainParticipant, reply: String) -> Self {
        let mut poll = tokio::time::interval_at(Instant::now() + MARKER_WINDOW, DISCOVERY_POLL);
        poll.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        Self {
            participant,
            reply,
            owner: Ownership::default(),
            poll,
            held: VecDeque::new(),
            #[cfg(test)]
            probe: None,
        }
    }

    fn now(&self) -> Instant {
        #[cfg(test)]
        if let Some(probe) = &self.probe {
            return probe.now();
        }
        Instant::now()
    }

    // Take one consistent discovery snapshot for both election and filtering
    // requests originating from an up/join participant in any namespace.
    fn refresh(&mut self, request: Option<RequestId>) -> bool {
        let local = self.participant.guid();
        let mut bridges = BTreeSet::new();
        let mut peers = BTreeSet::new();
        for writer in self.participant.discovered_writers() {
            let topic = writer.publication_topic_data;
            let peer = topic.key.from_prefix(local.entity_id);
            if topic.topic_name == BRIDGE_MARKER_DDS_TOPIC {
                bridges.insert(peer);
            } else if topic.topic_name == self.reply && peer != local {
                peers.insert(peer);
            }
        }
        let now = self.now();
        self.owner.observe(&self.reply, now, local, peers, &bridges);
        if self.owner.phase == Phase::Draining {
            self.held.clear();
        }
        #[cfg(test)]
        if let Some(probe) = &self.probe {
            probe.record(&self.owner, self.held.len());
        }
        request.is_none_or(|id| {
            id.identity.writer_guid.prefix != local.prefix
                && !bridges.contains(&id.identity.writer_guid.from_prefix(local.entity_id))
        })
    }

    async fn promote(&mut self) {
        self.owner.phase = Phase::Passive;
        loop {
            self.poll.tick().await;
            self.refresh(None);
            if self.owner.phase == Phase::Active {
                return;
            }
        }
    }

    // Also drive discovery while idle or at capacity. Never reuse an election
    // from a previous tick, even when replaying work held for confirmation.
    async fn next(
        &mut self,
        requests: &mut rustdds::no_key::DataReaderStream<Vec<u8>, RpcCdr>,
        capacity: bool,
    ) -> Option<(RequestId, Vec<u8>)> {
        let (id, data) = if capacity && self.owner.serving() && !self.held.is_empty() {
            self.held.pop_front()?
        } else {
            tokio::select! {
                _ = self.poll.tick() => {
                    self.refresh(None);
                    return None;
                }
                Some(sample) = requests.next(), if capacity && self.held.len() < rpc::MAX_RPC_CONCURRENCY => {
                    decode_request(sample)?
                }
            }
        };
        if !self.refresh(Some(id)) || self.owner.phase == Phase::Draining {
            return None;
        }
        if !self.owner.serving() {
            self.held.push_back((id, data));
            return None;
        }
        Some((id, data))
    }
}

fn decode_request(
    sample: Result<rustdds::no_key::DataSample<Vec<u8>>, impl fmt::Display>,
) -> Option<(RequestId, Vec<u8>)> {
    match sample {
        Ok(sample) => RequestId::from_request(sample),
        Err(error) => {
            eprintln!("moq-ros: invalid DDS request: {error}");
            None
        }
    }
}

#[derive(Clone, Copy)]
enum Control {
    Result(Uuid),
    Cancel(Uuid),
}

impl Control {
    fn unowned(self, id: RequestId, result: &RpcWriter, cancel: &RpcWriter, unknown: &[u8]) {
        match self {
            Self::Result(_) => reply(result, id, unknown.to_vec()),
            Self::Cancel(uuid) => {
                let code = if uuid == [0; 16] { 0 } else { 2 };
                reply(cancel, id, action_cancel_response(code, &[]));
            }
        }
    }
}

#[derive(Deserialize)]
struct GoalStatusArray {
    status_list: Vec<GoalStatus>,
}

#[derive(Deserialize)]
struct GoalStatus {
    uuid: Uuid,
    status: u8,
}

// Only the winner subscribes, and only during a collision. Keep the latest
// snapshot per draining participant, including samples preceding a request.
struct Overlap {
    reader: RpcReader,
    codec: moq_ros_rattle::CompiledSchema,
    statuses: BTreeMap<GUID, GoalStatusArray>,
    held: BTreeMap<RequestId, (Control, Instant)>,
}

impl Overlap {
    fn new(participant: &DomainParticipant, status: &rustdds::Topic) -> Result<Self, CliError> {
        let reader = participant
            .create_subscriber(&topic_qos())
            .map_err(session_error)?
            .create_datareader_no_key::<Vec<u8>, RpcCdr>(
                status,
                Some(remote_topic_qos(
                    Some("transient_local"),
                    Some("reliable"),
                    Some(rpc::MAX_RPC_CONCURRENCY as u64),
                )),
            )
            .map_err(session_error)?;
        // Flatten the fixed-size GoalInfo fields. The bound matches the
        // maximum number of concurrent and retained goals on a peer.
        let codec = moq_ros_rattle::CompiledSchema::new(
            "action_msgs/msg/GoalStatusArray",
            &format!(
                "action_msgs/GoalStatus[<={}] status_list\n",
                rpc::MAX_RPC_CONCURRENCY
            ),
            "action_msgs/msg/GoalStatus\nuint8[16] uuid\nint32 sec\nuint32 nanosec\nuint8 status\n",
        )
        .map_err(session_error)?;
        Ok(Self {
            reader,
            codec,
            statuses: BTreeMap::new(),
            held: BTreeMap::new(),
        })
    }

    fn observe(&mut self, local: GUID, peers: &BTreeSet<GUID>) {
        for _ in 0..rpc::MAX_RPC_CONCURRENCY {
            let Ok(Some(sample)) = self.reader.take_next_sample() else {
                break;
            };
            let writer = sample.sample_info().sample_identity().writer_guid;
            let peer = writer.from_prefix(local.entity_id);
            if peer <= local || !peers.contains(&peer) {
                continue;
            }
            let Ok(json) = self.codec.decode(&sample.into_value()) else {
                continue;
            };
            let Ok(status) = serde_json::from_str::<GoalStatusArray>(&json) else {
                continue;
            };
            self.held.retain(|_, (request, _)| !status.owns(*request));
            self.statuses.insert(peer, status);
        }
    }

    fn hold(&mut self, id: RequestId, request: Control) {
        if self.held.len() < rpc::MAX_RPC_CONCURRENCY
            && !self.statuses.values().any(|s| s.owns(request))
        {
            self.held
                .insert(id, (request, Instant::now() + MAX_DDS_RPC_WAIT));
        }
    }
}

impl GoalStatusArray {
    fn owns(&self, request: Control) -> bool {
        self.status_list.iter().any(|goal| match request {
            Control::Cancel(uuid) if uuid == [0; 16] => matches!(goal.status, 1..=3),
            Control::Result(uuid) | Control::Cancel(uuid) => goal.uuid == uuid,
        })
    }
}

fn cancel_goals(
    writer: &RpcWriter,
    id: RequestId,
    target: Uuid,
    goals: &BTreeMap<Uuid, Goal>,
    cancellations: &mut BTreeMap<RequestId, Cancellation>,
) -> bool {
    let all = target == [0; 16];
    let mut request = Cancellation::default();
    for (uuid, goal) in goals {
        if !all && *uuid != target {
            continue;
        }
        match goal.status {
            3 => request.accepted.push(*uuid),
            2 if cancellations.len() < rpc::MAX_RPC_CONCURRENCY
                && (cancellations.values().any(|r| r.pending.contains(uuid))
                    || goal.cancel.try_send(()).is_ok()) =>
            {
                request.pending.insert(*uuid);
            }
            4..=6 if !all => {
                reply(writer, id, action_cancel_response(3, &[]));
                return true;
            }
            _ => {}
        }
    }
    if !request.pending.is_empty() {
        cancellations.insert(id, request);
    } else if !request.accepted.is_empty() {
        reply(writer, id, action_cancel_response(0, &request.accepted));
    } else if (!all && goals.contains_key(&target))
        || (all && goals.values().any(|g| g.status == 2))
    {
        reply(writer, id, action_cancel_response(1, &[]));
    } else {
        return false;
    }
    true
}

async fn forward_local_action_proxy<F: Future<Output = ()>>(
    participant: rustdds::DomainParticipant,
    transport: impl RpcTransport,
    prefix: String,
    definition: moq_ros_dds::CatalogAction,
    result_spec: ActionResultSpec<impl Fn() -> F>,
    lease: Lease,
    marker: Marker,
) -> Result<(), CliError> {
    let local = local_topic_name(&prefix, &definition.name)
        .ok_or_else(|| CliError::Session("remote action has an invalid local name".into()))?;
    let mut endpoint = Endpoint::new(&participant, format!("rr{local}/_action/send_goalReply"));
    run_action(
        &mut endpoint,
        &local,
        &transport,
        &definition,
        &result_spec,
        &lease,
        &marker,
    )
    .await
}

async fn run_action<F: Future<Output = ()>>(
    endpoint: &mut Endpoint<'_>,
    local: &str,
    transport: &impl RpcTransport,
    definition: &moq_ros_dds::CatalogAction,
    result_spec: &ActionResultSpec<impl Fn() -> F>,
    lease: &Lease,
    marker: &Marker,
) -> Result<(), CliError> {
    loop {
        endpoint.promote().await;
        let proxy = create_action_proxy(endpoint.participant, definition, local)?;
        serve_action(
            endpoint,
            proxy,
            transport,
            definition,
            result_spec,
            lease,
            marker,
        )
        .await?;
    }
}

async fn serve_action<F: Future<Output = ()>>(
    endpoint: &mut Endpoint<'_>,
    proxy: LocalActionProxy,
    transport: &impl RpcTransport,
    definition: &moq_ros_dds::CatalogAction,
    result_spec: &ActionResultSpec<impl Fn() -> F>,
    lease: &Lease,
    marker: &Marker,
) -> Result<(), CliError> {
    let path = rpc::action_track_path("", &definition.name).map_err(session_error)?;
    for writer in [
        &proxy.send_goal_writer,
        &proxy.get_result_writer,
        &proxy.cancel_writer,
        &proxy.feedback_writer,
        &proxy.status_writer,
    ] {
        marker
            .lock()
            .await
            .write(writer_guid_bytes(writer.guid()), None)
            .map_err(session_error)?;
    }
    let mut overlap: Option<Overlap> = None;
    let mut unowned = None;
    let mut send = proxy.send_goal_reader.async_sample_stream();
    let mut controls = futures_util::stream::select(
        proxy
            .cancel_reader
            .async_sample_stream()
            .map(|sample| (Control::Cancel as fn(Uuid) -> Control, sample)),
        proxy
            .get_result_reader
            .async_sample_stream()
            .map(|sample| (Control::Result as fn(Uuid) -> Control, sample)),
    );
    let mut goals = BTreeMap::<Uuid, Goal>::new();
    let mut calls = FuturesUnordered::new();
    // One entry per finished goal, so `goals` bounds it.
    let mut retained = FuturesUnordered::new();
    let mut cancellations = BTreeMap::<RequestId, Cancellation>::new();
    // Encode the fallbacks before serving, so that no goal can end without an answer.
    let default_result =
        |status| action_result_response(&result_spec.default_payload, &result_spec.codec, status);
    let unknown_result = default_result(0)?;
    let aborted_result = default_result(6)?;
    loop {
        if endpoint.owner.phase == Phase::Draining {
            overlap = None;
            if calls.is_empty() && goals.is_empty() {
                return Ok(());
            }
        }
        let peers = &endpoint.owner.peers;
        let collision = endpoint.owner.phase == Phase::Active && !peers.is_empty();
        if collision && overlap.is_none() {
            overlap = Some(Overlap::new(
                endpoint.participant,
                proxy.status_writer.topic(),
            )?);
        }
        if let Some(state) = &mut overlap {
            state.observe(endpoint.participant.guid(), peers);
            state.statuses.retain(|peer, _| peers.contains(peer));
            if let Some((id, request)) = unowned.take() {
                state.hold(id, request);
            }
            state.held.retain(|id, (request, deadline)| {
                if collision && Instant::now() < *deadline {
                    return true;
                }
                request.unowned(
                    *id,
                    &proxy.get_result_writer,
                    &proxy.cancel_writer,
                    &unknown_result,
                );
                false
            });
            if !collision {
                overlap = None;
            }
        }
        tokio::select! {
            request = endpoint.next(&mut send, true) => {
                let Some((id, data)) = request else { continue };
                let Some(uuid) = data.get(4..20).and_then(|d| Uuid::try_from(d).ok()) else {
                    continue;
                };
                let dial = || {
                    let frame = request_frame(
                        lease,
                        rpc::RpcKind::ActionGoal,
                        &definition.goal_hash,
                        super::strip_action_goal_id(&data),
                    )?;
                    transport.dial(&path, frame).map_err(session_error)
                };
                if goals.contains_key(&uuid) || goals.len() >= rpc::MAX_RPC_CONCURRENCY {
                    reply(&proxy.send_goal_writer, id, action_rejected_response());
                    continue;
                }
                let call = match dial() {
                    Ok(c) => c,
                    Err(e) => {
                        eprintln!("moq-ros: could not send goal: {e}");
                        reply(&proxy.send_goal_writer, id, action_rejected_response());
                        continue;
                    }
                };
                goals.insert(
                    uuid,
                    Goal {
                        request: id,
                        cancel: call.cancel.clone(),
                        status: 0,
                        waiting: Default::default(),
                        result: None,
                    },
                );
                calls.push(advance(uuid, call));
            }
            Some((kind, sample)) = controls.next() => {
                let Some((id, data)) = decode_request(sample) else { continue };
                let Some(uuid) = data.get(4..20).and_then(|d| Uuid::try_from(d).ok()) else { continue };
                if !endpoint.refresh(Some(id)) {
                    continue;
                }
                let request = kind(uuid);
                if let Control::Cancel(_) = request {
                    if cancel_goals(&proxy.cancel_writer, id, uuid, &goals, &mut cancellations) {
                        continue;
                    }
                } else if let Some(goal) = goals.get_mut(&uuid) {
                    if let Some(response) = &goal.result {
                        reply(&proxy.get_result_writer, id, response.clone());
                    } else if goal.waiting.len() < rpc::MAX_RPC_CONCURRENCY {
                        goal.waiting.insert(id);
                    } else {
                        reply(&proxy.get_result_writer, id, unknown_result.clone());
                    }
                    continue;
                }
                if endpoint.owner.phase == Phase::Draining {
                    continue;
                }
                if endpoint.owner.peers.is_empty() {
                    request.unowned(id, &proxy.get_result_writer, &proxy.cancel_writer, &unknown_result);
                } else {
                    // Read pending status updates before testing ownership.
                    unowned = Some((id, request));
                }
            }
            Some((uuid, call, event)) = calls.next(), if !calls.is_empty() => {
                let Some(goal) = goals.get_mut(&uuid) else {
                    continue;
                };
                let mut terminal = None;
                match event {
                    Ok(Some(frame)) => match frame.kind {
                        rpc::RpcKind::ActionAccepted if frame.type_hash == definition.result_hash => {
                            goal.status = 2;
                            reply(
                                &proxy.send_goal_writer,
                                goal.request,
                                action_accepted_response(),
                            );
                        }
                        rpc::RpcKind::ActionFeedback if frame.type_hash == definition.feedback_hash => {
                            match action_payload_with_uuid(&frame.payload, &uuid) {
                                Ok(feedback) => {
                                    if let Err(error) = proxy.feedback_writer.write(feedback, None) {
                                        eprintln!("moq-ros: DDS feedback publish failed: {error}");
                                    }
                                }
                                Err(error) => eprintln!("moq-ros: invalid action feedback: {error}"),
                            }
                            calls.push(advance(uuid, call));
                            continue;
                        }
                        rpc::RpcKind::ActionCancel => {
                            let accepted = frame
                                .status
                                .is_some_and(|s| s.code == rpc::RpcStatusCode::Ok);
                            finish_cancellation(
                                &proxy.cancel_writer,
                                &mut cancellations,
                                uuid,
                                accepted,
                            );
                            if accepted {
                                goal.status = 3;
                            }
                        }
                        rpc::RpcKind::ActionResult if frame.type_hash == definition.result_hash => {
                            let code = match frame.status.map(|s| s.code) {
                                Some(rpc::RpcStatusCode::Cancelled) => 5,
                                Some(_) => 6,
                                None => 4,
                            };
                            terminal = Some(
                                match action_result_response(&frame.payload, &result_spec.codec, code) {
                                    Ok(value) => (code as u8, value),
                                    Err(error) => {
                                        eprintln!("moq-ros: invalid action result: {error}");
                                        (6, aborted_result.clone())
                                    }
                                },
                            );
                        }
                        _ => terminal = Some((6, aborted_result.clone())),
                    },
                    Ok(None) | Err(_) => terminal = Some((6, aborted_result.clone())),
                }
                if let Some((status, value)) = terminal {
                    finish_cancellation(&proxy.cancel_writer, &mut cancellations, uuid, false);
                    if goal.status == 0 {
                        reply(
                            &proxy.send_goal_writer,
                            goal.request,
                            action_rejected_response(),
                        );
                        goals.remove(&uuid);
                    } else {
                        goal.status = status;
                        for id in std::mem::take(&mut goal.waiting) {
                            reply(&proxy.get_result_writer, id, value.clone());
                        }
                        goal.result = Some(value);
                        let retention = (result_spec.retain)();
                        retained.push(async move {
                            retention.await;
                            uuid
                        });
                    }
                } else {
                    calls.push(advance(uuid, call));
                }
                publish_status(&proxy.status_writer, &goals);
            }
            Some(uuid) = retained.next(), if !retained.is_empty() => {
                goals.remove(&uuid);
                publish_status(&proxy.status_writer, &goals);
            }
        }
    }
}

async fn forward_local_service_proxy(
    participant: rustdds::DomainParticipant,
    transport: impl RpcTransport,
    prefix: String,
    definition: moq_ros_dds::CatalogService,
    lease: Lease,
    marker: Marker,
) -> Result<(), CliError> {
    let local = local_topic_name(&prefix, &definition.name)
        .ok_or_else(|| CliError::Session("remote service has an invalid local name".into()))?;
    let mut endpoint = Endpoint::new(&participant, format!("rr{local}Reply"));
    run_service(
        &mut endpoint,
        &local,
        &transport,
        &definition,
        &lease,
        &marker,
    )
    .await
}

async fn run_service(
    endpoint: &mut Endpoint<'_>,
    local: &str,
    transport: &impl RpcTransport,
    definition: &moq_ros_dds::CatalogService,
    lease: &Lease,
    marker: &Marker,
) -> Result<(), CliError> {
    loop {
        endpoint.promote().await;
        serve_service(endpoint, local, transport, definition, lease, marker).await?;
    }
}

async fn serve_service(
    endpoint: &mut Endpoint<'_>,
    local: &str,
    transport: &impl RpcTransport,
    definition: &moq_ros_dds::CatalogService,
    lease: &Lease,
    marker: &Marker,
) -> Result<(), CliError> {
    let participant = endpoint.participant;
    let request_name = format!("rq{}Request", local);
    let response_name = format!("rr{}Reply", local);
    let request_type = dds_service_type_name(&definition.request_type, "_Request")
        .ok_or_else(|| CliError::Session("remote service request type is invalid".into()))?;
    let response_type = dds_service_type_name(&definition.response_type, "_Response")
        .ok_or_else(|| CliError::Session("remote service response type is invalid".into()))?;
    let qos = rpc_qos();
    let request_topic = participant
        .create_topic(request_name, request_type, &qos, rustdds::TopicKind::NoKey)
        .map_err(session_error)?;
    let response_topic = participant
        .create_topic(
            response_name,
            response_type,
            &qos,
            rustdds::TopicKind::NoKey,
        )
        .map_err(session_error)?;
    let subscriber = participant
        .create_subscriber(&topic_qos())
        .map_err(session_error)?;
    let publisher = participant
        .create_publisher(&topic_qos())
        .map_err(session_error)?;
    let reader = request_reader(&subscriber, &request_topic, &qos)?;
    let writer = publisher
        .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&response_topic, Some(qos))
        .map_err(session_error)?;
    marker
        .lock()
        .await
        .write(writer_guid_bytes(writer.guid()), None)
        .map_err(session_error)?;
    let path = rpc::service_track_path("", &definition.name).map_err(session_error)?;
    let mut requests = reader.async_sample_stream();
    let mut calls = FuturesUnordered::new();
    let mut replied = false;
    loop {
        if endpoint.owner.phase == Phase::Draining && calls.is_empty() {
            if replied {
                // Use the same bounded RTPS flush as the bridge marker.
                let flush = tokio::time::timeout(
                    Duration::from_secs(2),
                    writer.async_wait_for_acknowledgments(),
                );
                tokio::pin!(flush);
                let mut flushed = false;
                while endpoint.owner.phase == Phase::Draining {
                    tokio::select! {
                        // The competing server may execute these even if it
                        // leaves before the next discovery observation.
                        Some(_) = requests.next() => {}
                        result = &mut flush, if !flushed => {
                            if !matches!(result, Ok(Ok(true))) {
                                eprintln!("moq-ros: DDS reply flush incomplete for {local}");
                            }
                            flushed = true;
                        }
                        _ = endpoint.poll.tick() => {
                            endpoint.refresh(None);
                            // An ACK only means the sample reached the reader cache.
                            // RustDDS forgets its reliable cursor on SEDP disposal,
                            // so confirm withdrawal on discovery after the ACK.
                            if flushed {
                                break;
                            }
                        }
                    }
                }
                if endpoint.owner.phase == Phase::Active {
                    continue;
                }
            }
            return Ok(());
        }
        tokio::select! {
            request = endpoint.next(&mut requests, calls.len() < rpc::MAX_RPC_CONCURRENCY) => {
                let Some((id, data)) = request else { continue };
                let frame = request_frame(
                    lease,
                    rpc::RpcKind::ServiceRequest,
                    &definition.request_hash,
                    data,
                );
                match frame.and_then(|f| transport.dial(&path, f).map_err(session_error)) {
                    Ok(call) => calls.push(async move { (id, call.single().await) }),
                    Err(e) => eprintln!("moq-ros: cannot dial service: {e}"),
                }
            }
            Some((id, response)) = calls.next(), if !calls.is_empty() => {
                match response {
                    Ok(frame)
                        if frame.kind == rpc::RpcKind::ServiceResponse
                            && frame.type_hash == definition.response_hash =>
                    {
                        reply(&writer, id, frame.payload);
                        replied = true;
                    }
                    Ok(frame) => eprintln!("moq-ros: service refused: {:?}", frame.status),
                    Err(e) => eprintln!("moq-ros: service proxy call failed: {e}"),
                }
            }
        }
    }
}

#[cfg(test)]
#[path = "proxy_test.rs"]
pub(super) mod test;
