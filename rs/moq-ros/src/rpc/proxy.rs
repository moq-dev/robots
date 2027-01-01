//! Local servers for remote Services and Actions. Open a socket only on demand.
use super::{
    RpcTransport, action_payload_with_uuid, codec::*, dds_action_type_name, dds_service_type_name,
};
use crate::graph::RpcGraph;
use crate::*;
use moq_ros_dds::rpc::{Reader as RpcReader, RequestId, RpcCdr, Writer as RpcWriter};
use moq_ros_zenoh as z;

use futures_util::{StreamExt, stream::FuturesUnordered};
use rustdds::{DomainParticipant, GUID};
use std::time::Duration;
use tokio::time::Instant;

type Marker = Arc<tokio::sync::Mutex<RawCdrWriter>>;
type Lease = Arc<std::sync::Mutex<Option<rpc::LeaseSnapshot>>>;

struct Proxy<T> {
    definition: T,
    task: tokio::task::AbortHandle,
}

fn spawn_proxy(
    tasks: &mut tokio::task::JoinSet<()>,
    name: &str,
    work: impl Future<Output = Result<(), CliError>> + Send + 'static,
) -> tokio::task::AbortHandle {
    let name = name.to_owned();
    tasks.spawn(async move {
        if let Err(error) = work.await {
            eprintln!("moq-ros: local proxy {name} stopped: {error}");
        }
    })
}

impl<T> Drop for Proxy<T> {
    fn drop(&mut self) {
        self.task.abort();
    }
}

// RpcCall owns the join handle (and consumes its result). Keep the
// cancellation handles until even a dropped call's exchange has stopped.
#[derive(Clone)]
struct ProxyTransport {
    socket: rpc::MoqSocketTransport,
    exchanges: Arc<std::sync::Mutex<Vec<tokio::task::AbortHandle>>>,
}

impl RpcTransport for ProxyTransport {
    fn dial(&self, path: &str, request: rpc::RpcFrame) -> Result<rpc::RpcCall, rpc::RpcError> {
        let mut exchanges = self.exchanges.lock().map_err(|_| rpc::RpcError::Closed)?;
        exchanges.retain(|task| !task.is_finished());
        if exchanges.len() >= rpc::MAX_RPC_CONCURRENCY {
            return Err(rpc::RpcError::Busy);
        }
        let call = self.socket.dial(path, request)?;
        if let Some(task) = &call.task {
            exchanges.push(task.abort_handle());
        }
        Ok(call)
    }
}

pub(crate) struct Proxies {
    tasks: tokio::task::JoinSet<()>,
    graph: RpcGraph,
    local_services: Vec<moq_ros_dds::CatalogService>,
    local_actions: Vec<moq_ros_dds::CatalogAction>,
    transport: ProxyTransport,
    prefix: String,
    lease: Lease,
    services: BTreeMap<String, Proxy<moq_ros_dds::CatalogService>>,
    actions: BTreeMap<String, Proxy<moq_ros_dds::CatalogAction>>,
}

impl Proxies {
    pub(crate) fn new(
        graph: RpcGraph,
        transport: rpc::MoqSocketTransport,
        prefix: String,
        schemas: &SchemaCatalog,
    ) -> Self {
        Self {
            tasks: tokio::task::JoinSet::new(),
            graph,
            local_services: schemas.services(),
            local_actions: schemas.actions(),
            transport: ProxyTransport {
                socket: transport,
                exchanges: Default::default(),
            },
            prefix,
            lease: Default::default(),
            services: Default::default(),
            actions: Default::default(),
        }
    }

    pub(crate) async fn shutdown(mut self) {
        self.tasks.shutdown().await;
        // No proxy can dial again. RpcCall::drop has already requested
        // cancellation. Tokio reports completion only after dropping the
        // exchange future, including its route and shared socket permit.
        let exchanges = std::mem::take(
            &mut *self
                .transport
                .exchanges
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner),
        );
        for task in exchanges {
            while !task.is_finished() {
                tokio::task::yield_now().await;
            }
        }
    }

    pub(crate) fn lease(&self, lease: rpc::LeaseSnapshot) -> Result<(), CliError> {
        *self.lease.lock().map_err(session_error)? = Some(lease);
        Ok(())
    }

    pub(crate) fn update(&mut self, catalog: &CatalogDocument) -> Result<(), CliError> {
        while self.tasks.try_join_next().is_some() {}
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
            let graph = self.graph.clone();
            let transport = self.transport.clone();
            let prefix = self.prefix.clone();
            let lease = self.lease.clone();
            let def = service.clone();
            if matches!(graph, RpcGraph::Zenoh(_))
                && !self.local_services.iter().any(|s| {
                    s.request_type == def.request_type
                        && s.response_type == def.response_type
                        && s.request_hash == def.request_hash
                        && s.response_hash == def.response_hash
                })
            {
                continue;
            }
            let task = spawn_proxy(&mut self.tasks, name, async move {
                match graph {
                    RpcGraph::Dds(p, Some(marker)) => {
                        forward_local_service_proxy(p, transport, prefix, def, lease, marker).await
                    }
                    RpcGraph::Dds(_, None) => Err(session_error("missing bridge marker")),
                    RpcGraph::Zenoh(g) => zenoh_service(&g, transport, &prefix, def, lease).await,
                }
            });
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
            let graph = self.graph.clone();
            let transport = self.transport.clone();
            let prefix = self.prefix.clone();
            let lease = self.lease.clone();
            let def = action.clone();
            if matches!(graph, RpcGraph::Zenoh(_))
                && !self.local_actions.iter().any(|a| {
                    a.goal_type == def.goal_type
                        && a.feedback_type == def.feedback_type
                        && a.result_type == def.result_type
                        && a.goal_hash == def.goal_hash
                        && a.feedback_hash == def.feedback_hash
                        && a.result_hash == def.result_hash
                })
            {
                continue;
            }
            let task = spawn_proxy(&mut self.tasks, name, async move {
                match graph {
                    RpcGraph::Dds(p, Some(marker)) => {
                        forward_local_action_proxy(p, transport, prefix, def, spec, lease, marker)
                            .await
                    }
                    RpcGraph::Dds(_, None) => Err(session_error("missing bridge marker")),
                    RpcGraph::Zenoh(g) => {
                        zenoh_action(&g, &transport, &prefix, &def, &spec, &lease).await
                    }
                }
            });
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

enum Ticket {
    Dds(RequestId, Arc<RpcWriter>),
    Zenoh(z::Request),
}
impl Ticket {
    fn respond(self, data: Vec<u8>) {
        match self {
            Self::Dds(id, writer) => reply(&writer, id, data),
            Self::Zenoh(q) => {
                if let Err(e) = q.reply(data) {
                    eprintln!("moq-ros: Zenoh reply failed: {e}")
                }
            }
        }
    }
}
enum Output {
    Dds(Box<RpcWriter>),
    Zenoh(Box<z::Publisher>),
}
impl Output {
    fn write(&self, data: Vec<u8>) -> Result<(), CliError> {
        match self {
            Self::Dds(w) => w.write(data, None).map_err(session_error),
            Self::Zenoh(w) => w.write(data).map_err(session_error),
        }
    }
}
struct Goal {
    request: Option<Ticket>,
    cancel: tokio::sync::mpsc::Sender<()>,
    status: u8,
    waiting: Vec<Ticket>,
    result: Option<Vec<u8>>,
}

#[derive(Default)]
struct Cancellation {
    pending: BTreeSet<Uuid>,
    accepted: Vec<Uuid>,
}

fn publish_status(writer: &Output, goals: &BTreeMap<Uuid, Goal>) {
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
    if let Err(error) = writer.write(data) {
        eprintln!("moq-ros: status publish failed: {error}");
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

fn finish_cancellation(requests: &mut Vec<(Ticket, Cancellation)>, uuid: Uuid, accepted: bool) {
    let mut i = 0;
    while i < requests.len() {
        let request = &mut requests[i].1;
        if request.pending.remove(&uuid) && accepted {
            request.accepted.push(uuid)
        }
        if request.pending.is_empty() {
            let (ticket, request) = requests.swap_remove(i);
            ticket.respond(action_cancel_response(
                u8::from(request.accepted.is_empty()),
                &request.accepted,
            ));
        } else {
            i += 1
        }
    }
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
    fn unowned(self, ticket: Ticket, unknown: &[u8]) {
        match self {
            Self::Result(_) => ticket.respond(unknown.to_vec()),
            Self::Cancel(uuid) => ticket.respond(action_cancel_response(
                if uuid == [0; 16] { 0 } else { 2 },
                &[],
            )),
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
    held: Vec<(Ticket, Control, Instant)>,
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
        let codec = GoalStatusArray::codec()?;
        Ok(Self {
            reader,
            codec,
            statuses: BTreeMap::new(),
            held: Vec::new(),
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
            self.held.retain(|(_, request, _)| !status.owns(*request));
            self.statuses.insert(peer, status);
        }
    }

    fn hold(&mut self, id: Ticket, request: Control) {
        if self.held.len() < rpc::MAX_RPC_CONCURRENCY
            && !self.statuses.values().any(|s| s.owns(request))
        {
            self.held
                .push((id, request, Instant::now() + MAX_DDS_RPC_WAIT));
        }
    }
}

impl GoalStatusArray {
    fn codec() -> Result<moq_ros_rattle::CompiledSchema, CliError> {
        // Flatten the fixed-size GoalInfo fields. The bound matches the
        // maximum number of concurrent and retained goals on a peer.
        moq_ros_rattle::CompiledSchema::new(
            "action_msgs/msg/GoalStatusArray",
            &format!(
                "action_msgs/GoalStatus[<={}] status_list\n",
                rpc::MAX_RPC_CONCURRENCY
            ),
            "action_msgs/msg/GoalStatus\nuint8[16] uuid\nint32 sec\nuint32 nanosec\nuint8 status\n",
        )
        .map_err(session_error)
    }

    fn owns(&self, request: Control) -> bool {
        self.status_list.iter().any(|goal| match request {
            Control::Cancel(uuid) if uuid == [0; 16] => matches!(goal.status, 1..=3),
            Control::Result(uuid) | Control::Cancel(uuid) => goal.uuid == uuid,
        })
    }
}

fn cancel_goals(
    id: Ticket,
    target: Uuid,
    goals: &BTreeMap<Uuid, Goal>,
    cancellations: &mut Vec<(Ticket, Cancellation)>,
) -> Option<Ticket> {
    let all = target == [0; 16];
    let mut request = Cancellation::default();
    for (uuid, goal) in goals {
        if !all && *uuid != target {
            continue;
        }
        match goal.status {
            3 => request.accepted.push(*uuid),
            2 if cancellations.len() < rpc::MAX_RPC_CONCURRENCY
                && (cancellations.iter().any(|(_, r)| r.pending.contains(uuid))
                    || goal.cancel.try_send(()).is_ok()) =>
            {
                request.pending.insert(*uuid);
            }
            4..=6 if !all => {
                id.respond(action_cancel_response(3, &[]));
                return None;
            }
            _ => {}
        }
    }
    if !request.pending.is_empty() {
        cancellations.push((id, request));
    } else if !request.accepted.is_empty() {
        id.respond(action_cancel_response(0, &request.accepted));
    } else if (!all && goals.contains_key(&target))
        || (all && goals.values().any(|g| g.status == 2))
    {
        id.respond(action_cancel_response(1, &[]));
    } else {
        return Some(id);
    }
    None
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
    let goal = Arc::new(proxy.send_goal_writer);
    let cancel = Arc::new(proxy.cancel_writer);
    let result = Arc::new(proxy.get_result_writer);
    let controls = futures_util::stream::select(
        proxy
            .cancel_reader
            .async_sample_stream()
            .filter_map(move |s| {
                std::future::ready(decode_request(s).map(|(id, data)| {
                    (
                        Control::Cancel as fn(Uuid) -> Control,
                        Ticket::Dds(id, cancel.clone()),
                        data,
                    )
                }))
            }),
        proxy
            .get_result_reader
            .async_sample_stream()
            .filter_map(move |s| {
                std::future::ready(decode_request(s).map(|(id, data)| {
                    (
                        Control::Result as fn(Uuid) -> Control,
                        Ticket::Dds(id, result.clone()),
                        data,
                    )
                }))
            }),
    );
    let mut inputs = ActionInputs::Dds {
        endpoint,
        reader: proxy.send_goal_reader.async_sample_stream(),
        writer: goal,
    };
    drive_action(
        &mut inputs,
        controls,
        Output::Dds(Box::new(proxy.status_writer)),
        Output::Dds(Box::new(proxy.feedback_writer)),
        transport,
        definition,
        result_spec,
        lease,
    )
    .await
}

enum ActionInputs<'a, 'b> {
    Dds {
        endpoint: &'a mut Endpoint<'b>,
        reader: rustdds::no_key::DataReaderStream<Vec<u8>, RpcCdr>,
        writer: Arc<RpcWriter>,
    },
    Zenoh(z::Server),
}
impl ActionInputs<'_, '_> {
    async fn next(&mut self) -> Option<(Ticket, Vec<u8>)> {
        match self {
            Self::Dds {
                endpoint,
                reader,
                writer,
            } => endpoint
                .next(reader, true)
                .await
                .map(|(id, data)| (Ticket::Dds(id, writer.clone()), data)),
            Self::Zenoh(server) => {
                let q = server.next().await?;
                let data = q.data().ok()?;
                Some((Ticket::Zenoh(q), data))
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn drive_action<F: Future<Output = ()>>(
    inputs: &mut ActionInputs<'_, '_>,
    controls: impl futures_util::Stream<Item = (fn(Uuid) -> Control, Ticket, Vec<u8>)>,
    status_writer: Output,
    feedback_writer: Output,
    transport: &impl RpcTransport,
    definition: &moq_ros_dds::CatalogAction,
    result_spec: &ActionResultSpec<impl Fn() -> F>,
    lease: &Lease,
) -> Result<(), CliError> {
    let path = rpc::action_track_path("", &definition.name).map_err(session_error)?;
    tokio::pin!(controls);
    let mut overlap: Option<Overlap> = None;
    let status_codec = GoalStatusArray::codec()?;
    let mut fallbacks = FuturesUnordered::new();
    let mut unowned = None;
    let mut goals = BTreeMap::<Uuid, Goal>::new();
    let mut calls = FuturesUnordered::new();
    // One entry per finished goal, so `goals` bounds it.
    let mut retained = FuturesUnordered::new();
    let mut cancellations = Vec::new();
    // Encode the fallbacks before serving, so that no goal can end without an answer.
    let default_result =
        |status| action_result_response(&result_spec.default_payload, &result_spec.codec, status);
    let unknown_result = default_result(0)?;
    let aborted_result = default_result(6)?;
    loop {
        if let ActionInputs::Dds { endpoint, .. } = inputs
            && let Output::Dds(status) = &status_writer
        {
            if endpoint.owner.phase == Phase::Draining {
                overlap = None;
                if calls.is_empty() && goals.is_empty() {
                    return Ok(());
                }
            }
            let peers = &endpoint.owner.peers;
            let collision = endpoint.owner.phase == Phase::Active && !peers.is_empty();
            if collision && overlap.is_none() {
                overlap = Some(Overlap::new(endpoint.participant, status.topic())?);
            }
            if let Some(state) = &mut overlap {
                state.observe(endpoint.participant.guid(), peers);
                state.statuses.retain(|peer, _| peers.contains(peer));
                if let Some((id, request)) = unowned.take() {
                    state.hold(id, request);
                }
                let mut i = 0;
                while i < state.held.len() {
                    if collision && Instant::now() < state.held[i].2 {
                        i += 1;
                        continue;
                    }
                    let (ticket, request, _) = state.held.swap_remove(i);
                    request.unowned(ticket, &unknown_result);
                }
                if !collision {
                    overlap = None;
                }
            }
        }
        tokio::select! {
            request = inputs.next() => {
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
                    id.respond(action_rejected_response());
                    continue;
                }
                let call = match dial() {
                    Ok(c) => c,
                    Err(e) => {
                        eprintln!("moq-ros: could not send goal: {e}");
                        id.respond(action_rejected_response());
                        continue;
                    }
                };
                goals.insert(
                    uuid,
                    Goal {
                        request: Some(id),
                        cancel: call.cancel.clone(),
                        status: 0,
                        waiting: Default::default(),
                        result: None,
                    },
                );
                calls.push(advance(uuid, call));
            }
            // A full set of peer checks leaves further controls in their bounded
            // queues. Once dequeued, a request must be answered or owned by a peer.
            Some((kind,id,data)) = controls.next(), if fallbacks.len() < rpc::MAX_RPC_CONCURRENCY => {
                let Some(uuid) = data.get(4..20).and_then(|d| Uuid::try_from(d).ok()) else { continue };
                if let ActionInputs::Dds{endpoint,..}=inputs && let Ticket::Dds(key,_)=&id && !endpoint.refresh(Some(*key)) {
                    continue;
                }
                let request = kind(uuid);
                let id=if let Control::Cancel(_) = request {
                    let Some(id)=cancel_goals(id,uuid,&goals,&mut cancellations) else{continue};
                    id
                } else if let Some(goal) = goals.get_mut(&uuid) {
                    if let Some(response) = &goal.result {
                        id.respond(response.clone());
                    } else if goal.waiting.len() < rpc::MAX_RPC_CONCURRENCY {
                        goal.waiting.push(id);
                    } else {
                        id.respond(unknown_result.clone());
                    }
                    continue;
                }else{id};
                if let ActionInputs::Dds{endpoint,..}=inputs {
                    if endpoint.owner.phase==Phase::Draining{continue}
                    if !endpoint.owner.peers.is_empty(){unowned=Some((id,request));continue}
                }
                if let Output::Zenoh(status) = &status_writer {
                    let codec = status_codec.clone();
                    fallbacks.push(async move {
                        let Ticket::Zenoh(query) = &id else { return None };
                        let answer = query.can_answer_unknown(status, MAX_DDS_RPC_WAIT, move |data| {
                            codec.decode(data).ok()
                                .and_then(|json| serde_json::from_str::<GoalStatusArray>(&json).ok())
                                .is_none_or(|snapshot| snapshot.owns(request))
                        }).await;
                        answer.then_some((id, request))
                    });
                    continue;
                }
                request.unowned(id, &unknown_result);
            }
            Some(answer) = fallbacks.next(), if !fallbacks.is_empty() => {
                if let Some((id, request)) = answer {
                    request.unowned(id, &unknown_result);
                }
            }
            Some((uuid, call, event)) = calls.next(), if !calls.is_empty() => {
                let Some(goal) = goals.get_mut(&uuid) else {
                    continue;
                };
                let mut terminal = None;
                let mut accepted = None;
                match event {
                    Ok(Some(frame)) => match frame.kind {
                        rpc::RpcKind::ActionAccepted if frame.type_hash == definition.result_hash => {
                            goal.status = 2;
                            accepted = goal.request.take();
                        }
                        rpc::RpcKind::ActionFeedback if frame.type_hash == definition.feedback_hash => {
                            match action_payload_with_uuid(&frame.payload, &uuid) {
                                Ok(feedback) => {
                                    if let Err(error) = feedback_writer.write(feedback) {
                                        eprintln!("moq-ros: feedback publish failed: {error}");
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
                    finish_cancellation( &mut cancellations, uuid, false);
                    if goal.status == 0 {
                        if let Some(ticket)=goal.request.take(){ticket.respond(action_rejected_response())}
                        goals.remove(&uuid);
                    } else {
                        goal.status = status;
                        for id in std::mem::take(&mut goal.waiting) {
                            id.respond(value.clone());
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
                // Make ownership visible to peer cache queries before a
                // client can request the accepted goal's result.
                publish_status(&status_writer, &goals);
                if let Some(ticket) = accepted {
                    ticket.respond(action_accepted_response());
                }
            }
            Some(uuid) = retained.next(), if !retained.is_empty() => {
                goals.remove(&uuid);
                publish_status(&status_writer, &goals);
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

async fn zenoh_service(
    graph: &z::Graph,
    transport: impl RpcTransport,
    prefix: &str,
    def: moq_ros_dds::CatalogService,
    lease: Lease,
) -> Result<(), CliError> {
    let local =
        local_topic_name(prefix, &def.name).ok_or_else(|| session_error("invalid service name"))?;
    let ty = def
        .request_type
        .strip_suffix("_Request")
        .ok_or_else(|| session_error("invalid service type"))?;
    let mut server = graph
        .server(&local, ty, rpc::MAX_RPC_CONCURRENCY)
        .map_err(session_error)?;
    let path = rpc::service_track_path("", &def.name).map_err(session_error)?;
    let mut calls = FuturesUnordered::new();
    loop {
        tokio::select! {
            Some(q) = server.next(), if calls.len() < rpc::MAX_RPC_CONCURRENCY => {
                let frame = q.data().map_err(session_error).and_then(|data| {
                    request_frame(&lease, rpc::RpcKind::ServiceRequest, &def.request_hash, data)
                });
                match frame.and_then(|f| transport.dial(&path, f).map_err(session_error)) {
                    Ok(call) => calls.push(async move { (q, call.single().await) }),
                    Err(e) => eprintln!("moq-ros: cannot dial service: {e}"),
                }
            }
            Some((q, response)) = calls.next(), if !calls.is_empty() => {
                match response {
                    Ok(frame) if frame.kind == rpc::RpcKind::ServiceResponse
                        && frame.type_hash == def.response_hash =>
                    {
                        Ticket::Zenoh(q).respond(frame.payload);
                    }
                    Ok(frame) => eprintln!("moq-ros: service refused: {:?}", frame.status),
                    Err(e) => eprintln!("moq-ros: service proxy call failed: {e}"),
                }
            }
        }
    }
}

async fn zenoh_action<F: Future<Output = ()>>(
    graph: &z::Graph,
    transport: &impl RpcTransport,
    prefix: &str,
    def: &moq_ros_dds::CatalogAction,
    spec: &ActionResultSpec<impl Fn() -> F>,
    lease: &Lease,
) -> Result<(), CliError> {
    let local =
        local_topic_name(prefix, &def.name).ok_or_else(|| session_error("invalid action name"))?;
    let base = def
        .goal_type
        .strip_suffix("_Goal")
        .ok_or_else(|| session_error("invalid action type"))?;
    let server = |op: &str, ty: &str| {
        graph
            .server(
                &format!("{local}/_action/{op}"),
                ty,
                rpc::MAX_RPC_CONCURRENCY,
            )
            .map_err(session_error)
    };
    let mut inputs = ActionInputs::Zenoh(server("send_goal", &format!("{base}_SendGoal"))?);
    let mut cancel = server("cancel_goal", "action_msgs/srv/CancelGoal")?;
    let mut result = server("get_result", &format!("{base}_GetResult"))?;
    let controls = async_stream::stream! {
        loop {
            let (kind, q) = tokio::select! {
                Some(q) = cancel.next() => (Control::Cancel as fn(Uuid) -> Control, q),
                Some(q) = result.next() => (Control::Result as fn(Uuid) -> Control, q),
            };
            if let Ok(data) = q.data() {
                yield (kind, Ticket::Zenoh(q), data)
            }
        }
    };
    let publisher = |topic: &str, ty: &str, durability| {
        graph
            .publisher(
                &format!("{local}/_action/{topic}"),
                ty,
                moq_ros_dds::DdsQos {
                    reliability: moq_ros_dds::Reliability::Reliable,
                    durability,
                    history_depth: 1,
                },
            )
            .map(|p| Output::Zenoh(Box::new(p)))
            .map_err(session_error)
    };
    let status = publisher(
        "status",
        "action_msgs/msg/GoalStatusArray",
        moq_ros_dds::Durability::TransientLocal,
    )?;
    let feedback = publisher(
        "feedback",
        &format!("{base}_FeedbackMessage"),
        moq_ros_dds::Durability::Volatile,
    )?;
    drive_action(
        &mut inputs,
        controls,
        status,
        feedback,
        transport,
        def,
        spec,
        lease,
    )
    .await
}
