//! DDS servers for remote Services and Actions. Open a socket only on demand.
use super::{
    RpcTransport, action_payload_with_uuid, codec::*, dds_action_type_name, dds_service_type_name,
};
use crate::*;
use moq_ros_dds::rpc::{Reader as RpcReader, RequestId, RpcCdr, Writer as RpcWriter};

use futures_util::{StreamExt, stream::FuturesUnordered};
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

fn create_action_proxy(
    participant: &rustdds::DomainParticipant,
    definition: &moq_ros_dds::CatalogAction,
    local: &str,
) -> Result<LocalActionProxy, CliError> {
    let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(64));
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
        send_goal_reader: subscriber
            .create_datareader_no_key::<Vec<u8>, RpcCdr>(&send_goal, Some(qos.clone()))
            .map_err(session_error)?,
        send_goal_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&send_goal_reply, Some(qos.clone()))
            .map_err(session_error)?,
        feedback_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&feedback, Some(qos.clone()))
            .map_err(session_error)?,
        get_result_reader: subscriber
            .create_datareader_no_key::<Vec<u8>, RpcCdr>(&get_result, Some(qos.clone()))
            .map_err(session_error)?,
        get_result_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&get_result_reply, Some(qos.clone()))
            .map_err(session_error)?,
        cancel_reader: subscriber
            .create_datareader_no_key::<Vec<u8>, RpcCdr>(&cancel, Some(qos.clone()))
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

fn action_cancel_response(uuid: Option<&[u8; 16]>) -> Vec<u8> {
    let Some(uuid) = uuid else {
        return vec![0, 1, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0];
    };
    let mut response = vec![0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0];
    response.extend_from_slice(uuid);
    response.extend_from_slice(&[0; 8]);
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
    result: Option<(Vec<u8>, tokio::time::Instant)>,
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
            let mut data = vec![0, 1, 0, 0, u8::from(request.accepted.is_empty()), 0, 0, 0];
            data.extend_from_slice(&(request.accepted.len() as u32).to_le_bytes());
            for target in &request.accepted {
                data.extend_from_slice(target);
                data.extend_from_slice(&[0; 8]);
            }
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

#[derive(Clone, Copy)]
enum RequestRoute {
    New,
    Goal { owned: bool },
}

impl RequestRoute {
    fn yield_to_peer(self, native: bool, lower_guid: bool) -> bool {
        match self {
            // Only elect a proxy for new work. A later join cannot take
            // ownership of an existing goal or answer on its behalf.
            Self::New => native || lower_guid,
            Self::Goal { owned } => !owned,
        }
    }
}

// Only process requests originating in a native ROS node. Every up/join
// participant also owns the bridge marker writer, regardless of its namespace.
fn skip_request(
    participant: &rustdds::DomainParticipant,
    id: RequestId,
    local_reply: &str,
    route: RequestRoute,
) -> bool {
    let writers = participant.discovered_writers();
    let bridges: BTreeSet<_> = writers
        .iter()
        .filter(|w| w.publication_topic_data.topic_name == BRIDGE_MARKER_DDS_TOPIC)
        .map(|w| w.publication_topic_data.key.prefix)
        .collect();
    let local = participant.guid().prefix;
    bridges.contains(&id.identity.writer_guid.prefix)
        || writers.iter().any(|w| {
            let topic = &w.publication_topic_data;
            let peer = topic.key.prefix;
            topic.topic_name == local_reply
                && peer != local
                && route.yield_to_peer(!bridges.contains(&peer), peer < local)
        })
}

async fn forward_local_action_proxy(
    participant: rustdds::DomainParticipant,
    transport: rpc::MoqSocketTransport,
    prefix: String,
    definition: moq_ros_dds::CatalogAction,
    result_spec: ActionResultSpec,
    lease: Lease,
    marker: Marker,
) -> Result<(), CliError> {
    let local = local_topic_name(&prefix, &definition.name)
        .ok_or_else(|| CliError::Session("remote action has an invalid local name".into()))?;
    let path = rpc::action_track_path("", &definition.name).map_err(session_error)?;
    let proxy = create_action_proxy(&participant, &definition, &local)?;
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
    let local_reply = format!("rr{local}/_action/send_goalReply");
    let mut send = proxy.send_goal_reader.async_sample_stream();
    let mut cancel = proxy.cancel_reader.async_sample_stream();
    let mut result = proxy.get_result_reader.async_sample_stream();
    let mut goals = BTreeMap::<Uuid, Goal>::new();
    let mut calls = FuturesUnordered::new();
    let mut cancellations = BTreeMap::<RequestId, Cancellation>::new();
    // Encode the fallbacks before serving, so that no goal can end without an answer.
    let default_result =
        |status| action_result_response(&result_spec.default_payload, &result_spec.codec, status);
    let unknown_result = default_result(0)?;
    let aborted_result = default_result(6)?;
    loop {
        let expiry = goals
            .values()
            .filter_map(|g| g.result.as_ref().map(|r| r.1))
            .min();
        tokio::select! {
            Some(request) = send.next() => {
                let sample = match request {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("moq-ros: invalid SendGoal request: {e}");
                        continue;
                    }
                };
                let Some((id, data)) = RequestId::from_request(sample) else {
                    eprintln!("moq-ros: truncated DDS request header");
                    continue;
                };
                if skip_request(&participant, id, &local_reply, RequestRoute::New) {
                    continue;
                }
                let Some(uuid) = data.get(4..20).and_then(|d| Uuid::try_from(d).ok()) else {
                    continue;
                };
                let dial = || {
                    let frame = request_frame(
                        &lease,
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
            Some(request) = cancel.next() => {
                let sample = match request {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("moq-ros: invalid CancelGoal request: {e}");
                        continue;
                    }
                };
                let Some((id, data)) = RequestId::from_request(sample) else {
                    eprintln!("moq-ros: truncated DDS request header");
                    continue;
                };
                let owned = data.get(4..20).is_some_and(|target| {
                    goals.contains_key(target)
                        || (target == [0; 16] && goals.values().any(|goal| goal.status == 2))
                });
                if skip_request(&participant, id, &local_reply, RequestRoute::Goal { owned }) {
                    continue;
                }
                let mut pending = Cancellation::default();
                if cancellations.len() < rpc::MAX_RPC_CONCURRENCY
                    && let Some(target) = data.get(4..20)
                {
                    for (uuid, goal) in &mut goals {
                        if (target == uuid || target == [0; 16])
                            && goal.status == 2
                            && (cancellations.values().any(|r| r.pending.contains(uuid))
                                || goal.cancel.try_send(()).is_ok())
                        {
                            pending.pending.insert(*uuid);
                        }
                    }
                }
                if pending.pending.is_empty() {
                    reply(&proxy.cancel_writer, id, action_cancel_response(None));
                } else {
                    cancellations.insert(id, pending);
                }
            }
            Some(request) = result.next() => {
                let sample = match request {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("moq-ros: invalid GetResult request: {e}");
                        continue;
                    }
                };
                let Some((id, data)) = RequestId::from_request(sample) else {
                    eprintln!("moq-ros: truncated DDS request header");
                    continue;
                };
                let owned = data.get(4..20).is_some_and(|uuid| goals.contains_key(uuid));
                if skip_request(&participant, id, &local_reply, RequestRoute::Goal { owned }) {
                    continue;
                }
                if let Some(uuid) = data.get(4..20)
                    && let Some(goal) = goals.get_mut(uuid)
                {
                    if let Some((response, _)) = &goal.result {
                        reply(&proxy.get_result_writer, id, response.clone());
                        continue;
                    }
                    if goal.waiting.len() < rpc::MAX_RPC_CONCURRENCY {
                        goal.waiting.insert(id);
                        continue;
                    }
                }
                reply(&proxy.get_result_writer, id, unknown_result.clone());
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
                        goal.result = Some((value, tokio::time::Instant::now() + MAX_DDS_RPC_WAIT));
                    }
                } else {
                    calls.push(advance(uuid, call));
                }
                publish_status(&proxy.status_writer, &goals);
            }
            _ = async {
                if let Some(deadline) = expiry {
                    tokio::time::sleep_until(deadline).await;
                }
            }, if expiry.is_some() => {
                goals.retain(|_, g| {
                    g.result
                        .as_ref()
                        .is_none_or(|r| r.1 > tokio::time::Instant::now())
                });
                publish_status(&proxy.status_writer, &goals);
            }
        }
    }
}

async fn forward_local_service_proxy(
    participant: rustdds::DomainParticipant,
    transport: rpc::MoqSocketTransport,
    prefix: String,
    definition: moq_ros_dds::CatalogService,
    lease: Lease,
    marker: Marker,
) -> Result<(), CliError> {
    let local = local_topic_name(&prefix, &definition.name)
        .ok_or_else(|| CliError::Session("remote service has an invalid local name".into()))?;
    let request_name = format!("rq{}Request", local);
    let response_name = format!("rr{}Reply", local);
    let request_type = dds_service_type_name(&definition.request_type, "_Request")
        .ok_or_else(|| CliError::Session("remote service request type is invalid".into()))?;
    let response_type = dds_service_type_name(&definition.response_type, "_Response")
        .ok_or_else(|| CliError::Session("remote service response type is invalid".into()))?;
    let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(64));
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
    let reader = subscriber
        .create_datareader_no_key::<Vec<u8>, RpcCdr>(&request_topic, Some(qos.clone()))
        .map_err(session_error)?;
    let writer = publisher
        .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&response_topic, Some(qos))
        .map_err(session_error)?;
    marker
        .lock()
        .await
        .write(writer_guid_bytes(writer.guid()), None)
        .map_err(session_error)?;
    let path = rpc::service_track_path("", &definition.name).map_err(session_error)?;
    let local_reply = format!("rr{local}Reply");
    let mut requests = reader.async_sample_stream();
    let mut calls = FuturesUnordered::new();
    loop {
        tokio::select! {
            Some(request) = requests.next(), if calls.len() < rpc::MAX_RPC_CONCURRENCY => {
                let sample = match request {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("moq-ros: invalid service request: {e}");
                        continue;
                    }
                };
                let Some((id, data)) = RequestId::from_request(sample) else {
                    eprintln!("moq-ros: truncated DDS request header");
                    continue;
                };
                if skip_request(&participant, id, &local_reply, RequestRoute::New) {
                    continue;
                }
                let frame = request_frame(
                    &lease,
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
