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

#[derive(Clone)]
enum ProxyGraph {
    Dds(Discovery, Option<Marker>),
    Zenoh(z::Graph),
}

pub(crate) struct Proxies {
    tasks: tokio::task::JoinSet<()>,
    graph: ProxyGraph,
    local_services: Vec<moq_ros_dds::CatalogService>,
    local_actions: Vec<moq_ros_dds::CatalogAction>,
    local_action_types: BTreeMap<(String, String), moq_ros_dds::CatalogType>,
    broadcast: Option<moq_net::broadcast::Consumer>,
    schema_store: crate::schema_store::SchemaStore,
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
        broadcast: Option<moq_net::broadcast::Consumer>,
        schema_store: crate::schema_store::SchemaStore,
    ) -> Self {
        let mut tasks = tokio::task::JoinSet::new();
        let graph = match graph {
            RpcGraph::Dds(participant, marker) => {
                let (discovery, monitor) = Discovery::new(participant);
                tasks.spawn(monitor);
                ProxyGraph::Dds(discovery, marker)
            }
            RpcGraph::Zenoh(g) => ProxyGraph::Zenoh(g),
        };
        let local_actions = schemas.actions();
        let local_action_types = crate::schema_store::action_result_types(schemas, &local_actions)
            .into_iter()
            .map(|ty| ((ty.type_name.clone(), ty.type_hash.clone()), ty))
            .collect();
        Self {
            tasks,
            graph,
            local_services: schemas.services(),
            local_actions,
            local_action_types,
            broadcast,
            schema_store,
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
            if matches!(graph, ProxyGraph::Zenoh(_))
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
                    ProxyGraph::Dds(p, Some(marker)) => {
                        forward_local_service_proxy(p, transport, prefix, def, lease, marker).await
                    }
                    ProxyGraph::Dds(_, None) => Err(session_error("missing bridge marker")),
                    ProxyGraph::Zenoh(g) => zenoh_service(&g, transport, &prefix, def, lease).await,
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
            let graph = self.graph.clone();
            let transport = self.transport.clone();
            let prefix = self.prefix.clone();
            let lease = self.lease.clone();
            let def = action.clone();
            if matches!(graph, ProxyGraph::Zenoh(_))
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
            // Prefer local $AMENT_PREFIX_PATH schema when hash matches; otherwise resolve
            // asynchronously from the remote broadcast's `schema/<RIHS01>` track so a slow or
            // bad schema never blocks the join catalog/lease loop.
            let local_result = self
                .local_action_types
                .get(&(def.result_type.clone(), def.result_hash.clone()))
                .cloned();
            let broadcast = self.broadcast.clone();
            let schema_store = self.schema_store.clone();
            let action_name = name.clone();
            let task = spawn_proxy(&mut self.tasks, name, async move {
                let result_type = match local_result {
                    Some(ty) => ty,
                    None => {
                        let Some(broadcast) = broadcast else {
                            eprintln!(
                                "moq-ros: skipping unsupported action {action_name}: action result schema unavailable"
                            );
                            return Ok(());
                        };
                        let mut backoff = Duration::from_millis(250);
                        let mut warned = false;
                        loop {
                            match schema_store
                                .resolve_classified(&broadcast, &def.result_type, &def.result_hash)
                                .await
                            {
                                Ok(resolved) => break resolved.catalog_type(),
                                Err(crate::schema_store::SchemaError::Transient(msg)) => {
                                    if !warned {
                                        eprintln!(
                                            "moq-ros: delaying action {action_name} until schema resolves: {msg}"
                                        );
                                        warned = true;
                                    }
                                    tokio::time::sleep(backoff).await;
                                    backoff = (backoff * 2).min(Duration::from_secs(5));
                                }
                                Err(
                                    crate::schema_store::SchemaError::Invalid(msg)
                                    | crate::schema_store::SchemaError::Absent(msg),
                                ) => {
                                    eprintln!(
                                        "moq-ros: skipping unsupported action {action_name}: {msg}"
                                    );
                                    return Ok(());
                                }
                            }
                        }
                    }
                };
                let types = [result_type];
                let spec = ActionResultCodec::compile(&types, &def).and_then(|codec| {
                    let default_payload = action_result_default_payload(&types, &def, &codec)?;
                    Ok(ActionResultSpec {
                        codec,
                        default_payload,
                        retain: || tokio::time::sleep(MAX_DDS_RPC_WAIT),
                    })
                });
                let spec = match spec {
                    Ok(spec) => spec,
                    Err(error) => {
                        eprintln!("moq-ros: skipping unsupported action {action_name}: {error}");
                        return Ok(());
                    }
                };
                match graph {
                    ProxyGraph::Dds(p, Some(marker)) => {
                        forward_local_action_proxy(p, transport, prefix, def, spec, lease, marker)
                            .await
                    }
                    ProxyGraph::Dds(_, None) => Err(session_error("missing bridge marker")),
                    ProxyGraph::Zenoh(g) => {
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

fn encode_control(
    codec: &super::CompiledSchema,
    value: &impl serde::Serialize,
) -> Result<Vec<u8>, CliError> {
    codec
        .encode(&serde_json::to_string(value).map_err(session_error)?)
        .map_err(session_error)
}

fn send_goal_response(accepted: bool) -> Result<Vec<u8>, CliError> {
    encode_control(
        super::SEND_GOAL.as_ref().map_err(session_error)?,
        &super::SendGoalResponse {
            accepted,
            sec: 0,
            nanosec: 0,
        },
    )
}

fn action_cancel_response(code: i8, goals: &[Uuid]) -> Result<Vec<u8>, CliError> {
    encode_control(
        super::CANCEL_GOAL.as_ref().map_err(session_error)?,
        &super::CancelGoalResponse {
            return_code: code,
            goals_canceling: goals.iter().copied().map(super::GoalInfo::new).collect(),
        },
    )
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
    fn cancel_response(self, code: i8, goals: &[Uuid]) {
        match action_cancel_response(code, goals) {
            Ok(data) => self.respond(data),
            Err(e) => eprintln!("moq-ros: invalid cancellation reply: {e}"),
        }
    }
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
    Dds(Arc<RpcWriter>),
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

fn publish_status(writer: &Output, codec: &super::CompiledSchema, goals: &BTreeMap<Uuid, Goal>) {
    let status_list = goals
        .iter()
        .filter(|(_, goal)| goal.status != 0)
        .map(|(&uuid, goal)| GoalStatus {
            info: super::GoalInfo::new(uuid),
            status: goal.status,
        })
        .collect();
    if let Err(error) =
        encode_control(codec, &GoalStatusArray { status_list }).and_then(|data| writer.write(data))
    {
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
            ticket.cancel_response(i8::from(request.accepted.is_empty()), &request.accepted);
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
const REPLY_FLUSH: Duration = Duration::from_secs(2);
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

// Compare participant GUIDs (the same entity id), never individual
// writer ids. One scan indexes all replies and markers for the generation.
struct Writers {
    scanned: Instant,
    replies: BTreeMap<String, BTreeSet<GUID>>,
    bridges: BTreeSet<GUID>,
}

impl Writers {
    fn scan(participant: &DomainParticipant) -> Self {
        let local = participant.guid();
        let mut snapshot = Self {
            scanned: Instant::now(),
            replies: BTreeMap::new(),
            bridges: BTreeSet::new(),
        };
        for writer in participant.discovered_writers() {
            let topic = writer.publication_topic_data;
            let peer = topic.key.from_prefix(local.entity_id);
            if topic.topic_name == BRIDGE_MARKER_DDS_TOPIC {
                snapshot.bridges.insert(peer);
            } else if peer != local
                && topic.topic_name.starts_with("rr")
                && topic.topic_name.ends_with("Reply")
            {
                snapshot
                    .replies
                    .entry(topic.topic_name)
                    .or_default()
                    .insert(peer);
            }
        }
        snapshot
    }
}

#[derive(Clone)]
struct Discovery {
    participant: DomainParticipant,
    writers: tokio::sync::watch::Receiver<Writers>,
    refresh: Arc<tokio::sync::Notify>,
    completed: tokio::sync::watch::Receiver<Instant>,
}

impl Discovery {
    fn new(participant: DomainParticipant) -> (Self, impl Future<Output = ()> + Send + 'static) {
        let (tx, writers) = tokio::sync::watch::channel(Writers::scan(&participant));
        let (done, completed) = tokio::sync::watch::channel(writers.borrow().scanned);
        let refresh = Arc::new(tokio::sync::Notify::new());
        let discovery = Self {
            participant: participant.clone(),
            writers,
            refresh: refresh.clone(),
            completed,
        };
        (discovery, async move {
            let mut poll =
                tokio::time::interval_at(Instant::now() + DISCOVERY_POLL, DISCOVERY_POLL);
            poll.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            loop {
                let periodic = tokio::select! {
                    _ = tx.closed() => break,
                    _ = poll.tick() => true,
                    _ = refresh.notified() => false,
                };
                let snapshot = Writers::scan(&participant);
                let scanned = snapshot.scanned;
                // Traffic on one endpoint must not wake all idle endpoints.
                // Periodic snapshots still advance marker confirmation.
                tx.send_if_modified(|current| {
                    if periodic
                        || current.replies != snapshot.replies
                        || current.bridges != snapshot.bridges
                    {
                        *current = snapshot;
                        true
                    } else {
                        false
                    }
                });
                done.send_replace(scanned);
            }
        })
    }

    // Concurrent requests share a scan. Never dispatch using a snapshot
    // taken before the request (a native server may just have appeared).
    async fn fresh(&mut self) -> Result<(), CliError> {
        let at = Instant::now();
        self.refresh.notify_one();
        self.completed
            .wait_for(|&scanned| scanned >= at)
            .await
            .map_err(session_error)?;
        Ok(())
    }
}

struct Endpoint {
    discovery: Discovery,
    reply: String,
    owner: Ownership,
    held: VecDeque<(RequestId, Vec<u8>)>,
    #[cfg(test)]
    probe: Option<test::Probe>,
}

impl Endpoint {
    fn new(discovery: Discovery, reply: String) -> Self {
        Self {
            discovery,
            reply,
            owner: Ownership::default(),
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
        let local = self.discovery.participant.guid();
        let now = self.now();
        let snapshot = self.discovery.writers.borrow_and_update();
        let peers = snapshot
            .replies
            .get(&self.reply)
            .cloned()
            .unwrap_or_default();
        let bridges = &snapshot.bridges;
        self.owner.observe(&self.reply, now, local, peers, bridges);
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

    async fn promote(&mut self) -> Result<(), CliError> {
        self.owner.phase = Phase::Passive;
        self.held.clear();
        let ready = Instant::now() + MARKER_WINDOW;
        self.discovery
            .writers
            .wait_for(|s| s.scanned >= ready)
            .await
            .map_err(session_error)?;
        loop {
            self.refresh(None);
            if self.owner.phase == Phase::Active {
                return Ok(());
            }
            self.discovery
                .writers
                .changed()
                .await
                .map_err(session_error)?;
        }
    }

    // Keep dequeued requests in the endpoint across cancellation by a
    // concurrent response/control branch of the caller's select.
    async fn next(
        &mut self,
        requests: &mut rustdds::no_key::DataReaderStream<Vec<u8>, RpcCdr>,
        capacity: bool,
    ) -> Result<Option<(RequestId, Vec<u8>)>, CliError> {
        if !capacity || !self.owner.serving() || self.held.is_empty() {
            tokio::select! {
                changed = self.discovery.writers.changed() => {
                    changed.map_err(session_error)?;
                    self.refresh(None);
                    return Ok(None);
                }
                Some(sample) = requests.next(), if capacity && self.held.len() < rpc::MAX_RPC_CONCURRENCY => {
                    let Some(request) = decode_request(sample) else { return Ok(None) };
                    self.held.push_back(request);
                }
            }
        }
        self.discovery.fresh().await?;
        let Some((id, data)) = self.held.pop_front() else {
            return Ok(None);
        };
        if !self.refresh(Some(id)) || self.owner.phase == Phase::Draining {
            return Ok(None);
        }
        if !self.owner.serving() {
            self.held.push_front((id, data));
            #[cfg(test)]
            if let Some(probe) = &self.probe {
                probe.record(&self.owner, self.held.len());
            }
            return Ok(None);
        }
        Ok(Some((id, data)))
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
            Self::Cancel(uuid) => ticket.cancel_response(if uuid == [0; 16] { 0 } else { 2 }, &[]),
        }
    }
}

#[derive(serde::Serialize, Deserialize)]
struct GoalStatusArray {
    status_list: Vec<GoalStatus>,
}

#[derive(serde::Serialize, Deserialize)]
struct GoalStatus {
    #[serde(flatten)]
    info: super::GoalInfo,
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
            Control::Result(uuid) | Control::Cancel(uuid) => goal.info.uuid == uuid,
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
                id.cancel_response(3, &[]);
                return None;
            }
            _ => {}
        }
    }
    if !request.pending.is_empty() {
        cancellations.push((id, request));
    } else if !request.accepted.is_empty() {
        id.cancel_response(0, &request.accepted);
    } else if (!all && goals.contains_key(&target))
        || (all && goals.values().any(|g| g.status == 2))
    {
        id.cancel_response(1, &[]);
    } else {
        return Some(id);
    }
    None
}

async fn forward_local_action_proxy<F: Future<Output = ()>>(
    discovery: Discovery,
    transport: impl RpcTransport,
    prefix: String,
    definition: moq_ros_dds::CatalogAction,
    result_spec: ActionResultSpec<impl Fn() -> F>,
    lease: Lease,
    marker: Marker,
) -> Result<(), CliError> {
    let local = local_topic_name(&prefix, &definition.name)
        .ok_or_else(|| CliError::Session("remote action has an invalid local name".into()))?;
    let mut endpoint = Endpoint::new(discovery, format!("rr{local}/_action/send_goalReply"));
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
    endpoint: &mut Endpoint,
    local: &str,
    transport: &impl RpcTransport,
    definition: &moq_ros_dds::CatalogAction,
    result_spec: &ActionResultSpec<impl Fn() -> F>,
    lease: &Lease,
    marker: &Marker,
) -> Result<(), CliError> {
    loop {
        endpoint.promote().await?;
        let proxy = create_action_proxy(&endpoint.discovery.participant, definition, local)?;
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
    endpoint: &mut Endpoint,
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
    let status = Arc::new(proxy.status_writer);
    let feedback = Arc::new(proxy.feedback_writer);
    let writers = [
        goal.clone(),
        cancel.clone(),
        result.clone(),
        status.clone(),
        feedback.clone(),
    ];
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
        goal,
        writers,
    };
    drive_action(
        &mut inputs,
        controls,
        Output::Dds(status),
        Output::Dds(feedback),
        transport,
        definition,
        result_spec,
        lease,
    )
    .await
}

type ActionWriters = [Arc<RpcWriter>; 5];
type ActionControl = (fn(Uuid) -> Control, Ticket, Vec<u8>);

// A result may win the select against an already queued GetResult. Keep
// consuming controls for completed goals until the last reply is flushed.
// One absolute deadline covers all writers and every subsequent reply.
async fn drain_action(
    endpoint: &mut Endpoint,
    writers: &ActionWriters,
    mut controls: std::pin::Pin<&mut impl futures_util::Stream<Item = ActionControl>>,
    goals: &BTreeMap<Uuid, Goal>,
) -> Result<(), CliError> {
    let flush = async {
        loop {
            let mut snapshots = endpoint.discovery.writers.clone();
            let acks = async {
                let results = futures_util::future::join_all(
                    writers.iter().map(|w| w.async_wait_for_acknowledgments()),
                )
                .await;
                // As for services, wait for a discovery observation after
                // the ACK before SEDP disposal resets the reader cursor.
                let settle = Instant::now() + DISCOVERY_POLL;
                snapshots
                    .wait_for(|snapshot| snapshot.scanned >= settle)
                    .await
                    .map_err(session_error)?;
                Ok::<_, CliError>(results.iter().all(|ack| matches!(ack, Ok(true))))
            };
            tokio::pin!(acks);
            loop {
                tokio::select! {
                    biased;
                    Some((kind, ticket, data)) = controls.next() => {
                        tokio::task::consume_budget().await;
                        let Some(uuid) = data.get(4..20).and_then(|d| Uuid::try_from(d).ok()) else { continue };
                        let Some(result) = goals.get(&uuid).and_then(|goal| goal.result.as_ref()) else { continue };
                        let Ticket::Dds(id, _) = &ticket else { continue };
                        endpoint.discovery.fresh().await?;
                        if !endpoint.refresh(Some(*id)) { continue; }
                        match kind(uuid) {
                            Control::Result(_) => ticket.respond(result.clone()),
                            Control::Cancel(_) => ticket.cancel_response(3, &[]),
                        }
                        // Include this write in the next ACK target.
                        break;
                    }
                    result = &mut acks => return result,
                }
            }
        }
    };
    if !tokio::time::timeout(REPLY_FLUSH, flush)
        .await
        .unwrap_or(Ok(false))?
    {
        eprintln!(
            "moq-ros: incomplete DDS action flush for {}",
            endpoint.reply
        );
    }
    Ok(())
}

enum ActionInputs<'a> {
    Dds {
        endpoint: &'a mut Endpoint,
        reader: rustdds::no_key::DataReaderStream<Vec<u8>, RpcCdr>,
        goal: Arc<RpcWriter>,
        writers: ActionWriters,
    },
    Zenoh(z::Server),
}
impl ActionInputs<'_> {
    async fn next(&mut self) -> Result<Option<(Ticket, Vec<u8>)>, CliError> {
        match self {
            Self::Dds {
                endpoint,
                reader,
                goal,
                ..
            } => Ok(endpoint
                .next(reader, true)
                .await?
                .map(|(id, data)| (Ticket::Dds(id, goal.clone()), data))),
            Self::Zenoh(server) => {
                let q = server
                    .next()
                    .await
                    .ok_or_else(|| session_error("Zenoh server stopped"))?;
                Ok(q.data().ok().map(|data| (Ticket::Zenoh(q), data)))
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
async fn drive_action<F: Future<Output = ()>>(
    inputs: &mut ActionInputs<'_>,
    controls: impl futures_util::Stream<Item = ActionControl>,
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
    let accepted_response = send_goal_response(true)?;
    let rejected_response = send_goal_response(false)?;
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
        if let ActionInputs::Dds {
            endpoint, writers, ..
        } = inputs
            && let Output::Dds(status) = &status_writer
        {
            if endpoint.owner.phase == Phase::Draining {
                overlap = None;
                if calls.is_empty() {
                    return drain_action(endpoint, writers, controls.as_mut(), &goals).await;
                }
            }
            let peers = &endpoint.owner.peers;
            let collision = endpoint.owner.phase == Phase::Active && !peers.is_empty();
            if collision && overlap.is_none() {
                overlap = Some(Overlap::new(
                    &endpoint.discovery.participant,
                    status.topic(),
                )?);
            }
            if let Some(state) = &mut overlap {
                state.observe(endpoint.discovery.participant.guid(), peers);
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
                let Some((id, data)) = request? else { continue };
                let Some(uuid) = data.get(4..20).and_then(|d| Uuid::try_from(d).ok()) else {
                    continue;
                };
                let dial = || {
                    let frame = request_frame(
                        lease,
                        rpc::RpcKind::ActionGoal,
                        &definition.goal_hash,
                        super::strip_action_goal_id(&data).map_err(session_error)?,
                    )?;
                    transport.dial(&path, frame).map_err(session_error)
                };
                if goals.contains_key(&uuid) || goals.len() >= rpc::MAX_RPC_CONCURRENCY {
                    id.respond(rejected_response.clone());
                    continue;
                }
                let call = match dial() {
                    Ok(c) => c,
                    Err(e) => {
                        eprintln!("moq-ros: could not send goal: {e}");
                        id.respond(rejected_response.clone());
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
                if let ActionInputs::Dds{endpoint,..}=inputs && let Ticket::Dds(key,_)=&id {
                    endpoint.discovery.fresh().await?;
                    if !endpoint.refresh(Some(*key)) { continue; }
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
                        if let Some(ticket)=goal.request.take(){ticket.respond(rejected_response.clone())}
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
                publish_status(&status_writer, &status_codec, &goals);
                if let Some(ticket) = accepted {
                    ticket.respond(accepted_response.clone());
                }
            }
            Some(uuid) = retained.next(), if !retained.is_empty() => {
                goals.remove(&uuid);
                publish_status(&status_writer, &status_codec, &goals);
            }
        }
    }
}

async fn forward_local_service_proxy(
    discovery: Discovery,
    transport: impl RpcTransport,
    prefix: String,
    definition: moq_ros_dds::CatalogService,
    lease: Lease,
    marker: Marker,
) -> Result<(), CliError> {
    let local = local_topic_name(&prefix, &definition.name)
        .ok_or_else(|| CliError::Session("remote service has an invalid local name".into()))?;
    let mut endpoint = Endpoint::new(discovery, format!("rr{local}Reply"));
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
    endpoint: &mut Endpoint,
    local: &str,
    transport: &impl RpcTransport,
    definition: &moq_ros_dds::CatalogService,
    lease: &Lease,
    marker: &Marker,
) -> Result<(), CliError> {
    loop {
        endpoint.promote().await?;
        serve_service(endpoint, local, transport, definition, lease, marker).await?;
    }
}

async fn serve_service(
    endpoint: &mut Endpoint,
    local: &str,
    transport: &impl RpcTransport,
    definition: &moq_ros_dds::CatalogService,
    lease: &Lease,
    marker: &Marker,
) -> Result<(), CliError> {
    let participant = &endpoint.discovery.participant;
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
                let flush =
                    tokio::time::timeout(REPLY_FLUSH, writer.async_wait_for_acknowledgments());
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
                        changed = endpoint.discovery.writers.changed() => {
                            changed.map_err(session_error)?;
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
                let Some((id, data)) = request? else { continue };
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
