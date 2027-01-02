//! Robot-side route table and per-call ROS clients. Each request owns its own
//! reader/writer pair, so parallel calls cannot drain one another's replies.
use super::{codec::ActionResultCodec, *};
use crate::graph::RpcGraph;
use crate::{
    CliError, MAX_DDS_ACTION_WAIT, MAX_DDS_RPC_WAIT, dds_type_name, remote_topic_qos,
    session_error, topic_qos,
};
use RpcStatusCode as Code;
use futures_util::StreamExt;
use moq_ros_dds::{
    CatalogAction, CatalogService, CatalogTopic, CatalogType,
    rpc::{Reader, RequestId, RpcCdr, Writer, in_band_header},
};
use moq_ros_zenoh as z;
use rustdds::RTPSEntity;
use rustdds::dds::statusevents::{DataReaderStatus, DataWriterStatus, StatusEvented};
use std::collections::VecDeque;
use std::sync::atomic::Ordering;
use std::task::{Wake, Waker};
use std::time::Duration;
use tokio::time::{Instant, timeout_at};

enum Endpoint {
    Service(CatalogService),
    Action(Box<Action>),
    Topic(CatalogTopic, tokio::sync::Mutex<Option<Box<Publication>>>),
}

struct Action {
    definition: CatalogAction,
    result_type: Option<CatalogType>,
    // One unsupported result type must not stop the other endpoints.
    codec: Result<ActionResultCodec, CliError>,
    feedback: FeedbackDemuxer,
}

#[derive(Clone)]
pub(crate) struct Dispatch {
    graph: RpcGraph,
    endpoints: Arc<Mutex<BTreeMap<String, Arc<Endpoint>>>>,
}

struct Publication {
    writer: Writer,
    matched: BTreeSet<rustdds::GUID>,
}

impl Publication {
    fn connected(
        &mut self,
        participant: &rustdds::DomainParticipant,
        first: Option<DataWriterStatus>,
    ) -> bool {
        for event in first
            .into_iter()
            .chain(std::iter::from_fn(|| self.writer.try_recv_status()))
        {
            if let DataWriterStatus::PublicationMatched {
                reader, current, ..
            } = event
            {
                if current.count() == 0 {
                    self.matched.clear();
                } else if current.count_change() < 0 {
                    self.matched.remove(&reader);
                } else if reader.prefix != self.writer.guid().prefix {
                    self.matched.insert(reader);
                }
            }
        }
        // RustDDS has a bounded status channel. A lost removal event
        // cannot authorize a write to a reader that left discovery.
        if !self.matched.is_empty() {
            let readers = participant.discovered_readers();
            self.matched.retain(|guid| {
                readers
                    .iter()
                    .any(|r| r.subscription_topic_data.key() == *guid)
            });
        }
        !self.matched.is_empty()
    }
}

impl Dispatch {
    pub(crate) fn new(graph: impl Into<RpcGraph>) -> Self {
        Self {
            graph: graph.into(),
            endpoints: Default::default(),
        }
    }

    pub(crate) fn replace(
        &self,
        services: &[CatalogService],
        actions: &[CatalogAction],
        topics: &[CatalogTopic],
        types: &[CatalogType],
    ) -> Result<BTreeSet<String>, CliError> {
        let mut next = BTreeMap::new();
        for service in services {
            next.insert(
                service_track_path("", &service.name).map_err(session_error)?,
                Arc::new(Endpoint::Service(service.clone())),
            );
        }
        // Expose denied paths too so a subscriber receives a typed refusal.
        for topic in topics {
            next.insert(
                publish_track_path("", &topic.name).map_err(session_error)?,
                Arc::new(Endpoint::Topic(topic.clone(), Default::default())),
            );
        }
        let mut current = self.endpoints.lock().map_err(session_error)?;
        for action in actions {
            let path = action_track_path("", &action.name).map_err(session_error)?;
            // The result entry includes the entire closure of referenced descriptions
            // consumed by ActionResultCodec::compile. Unrelated types can change freely.
            let result_type = types
                .iter()
                .find(|t| t.type_name == action.result_type && t.type_hash == action.result_hash);
            let endpoint = if let Some(old) = current.get(&path)
                && let Endpoint::Action(a) = old.as_ref()
                && a.definition == *action
                && a.result_type.as_ref() == result_type
                && !a.feedback.is_closed()
            {
                old.clone()
            } else {
                Arc::new(Endpoint::Action(Box::new(Action {
                    definition: action.clone(),
                    result_type: result_type.cloned(),
                    codec: ActionResultCodec::compile(types, action),
                    feedback: FeedbackDemuxer::lazy(self.graph.clone(), action.clone()),
                })))
            };
            next.insert(path, endpoint);
        }
        // A running handler can keep the old endpoint alive long after
        // it leaves the catalog. Close its subscription here.
        for (path, old) in current.iter() {
            if let Endpoint::Action(a) = old.as_ref()
                && !next.get(path).is_some_and(|new| Arc::ptr_eq(old, new))
            {
                a.feedback.close();
            }
        }
        let paths = next.keys().cloned().collect();
        *current = next;
        Ok(paths)
    }

    pub(crate) fn handler(&self, gate: FenceGate) -> Arc<Handler> {
        let endpoints = self.clone();
        Arc::new(move |request, tx, control| {
            let endpoints = endpoints.clone();
            let gate = gate.clone();
            Box::pin(async move {
                let endpoint = endpoints
                    .endpoints
                    .lock()
                    .map_err(|_| RpcError::Closed)?
                    .get(&request.path)
                    .cloned();
                let call = Call {
                    graph: &endpoints.graph,
                    request,
                    gate: &gate,
                    tx,
                    control,
                };
                let response = match call.dispatch(endpoint.as_deref()).await {
                    Ok(response) => response,
                    Err(code) => call.status(RpcStatus::error(
                        code,
                        status_message(code),
                        Some(gate.snapshot()),
                    )),
                };
                call.tx.send(response).await.map_err(|_| RpcError::Closed)
            })
        })
    }
}

struct Call<'a> {
    graph: &'a RpcGraph,
    request: RpcRequest,
    gate: &'a FenceGate,
    tx: RpcResponseSender,
    control: Arc<RpcControl>,
}

fn dds_error(e: impl fmt::Display) -> Code {
    eprintln!("moq-ros: local RPC failed: {e}");
    Code::Malformed
}

enum Service {
    Dds(Box<DdsService>),
    Zenoh(z::Client),
}

// RustDDS 0.15.1 shares a reliable topic cache across per-call readers.
// A GAP or HEARTBEAT can release replies for all of them but wakes only
// the reader that advanced the marker (rtps/reader.rs). Keep the stream's
// immediate wake path and recheck at the writer's HEARTBEAT_PERIOD_FAST
// (rtps/constant.rs) in case a sibling received the only notification.
async fn next_dds_reply<S: futures_util::Stream + Unpin>(reader: &mut S) -> Option<S::Item> {
    loop {
        if let Ok(sample) = tokio::time::timeout(Duration::from_millis(100), reader.next()).await {
            return sample;
        }
    }
}

impl Service {
    fn send(&mut self, data: Vec<u8>, timeout: Duration) -> Result<(), Code> {
        match self {
            Self::Dds(s) => {
                s.pending = s.control(data)?;
                Ok(())
            }
            Self::Zenoh(s) => s.send(data, timeout).map_err(dds_error),
        }
    }
    async fn response(&mut self, deadline: Instant) -> Result<Vec<u8>, Code> {
        timeout_at(deadline, async {
            match self {
                Self::Dds(s) => {
                    while let Some(sample) = next_dds_reply(&mut s.reader).await {
                        if let Some(data) = s.pending.response(sample.map_err(dds_error)?) {
                            return Ok(data);
                        }
                        // A busy shared reply topic must not starve cancellation.
                        tokio::task::consume_budget().await;
                    }
                    Err(Code::Timeout)
                }
                Self::Zenoh(s) => s.response().await.map_err(|_| Code::Timeout),
            }
        })
        .await
        .map_err(|_| Code::Timeout)?
    }
    async fn cancel_goal(&mut self, uuid: &[u8; 16]) -> Result<bool, Code> {
        self.send(action_cancel_request(uuid), MAX_DDS_RPC_WAIT)?;
        let reply = self.response(Instant::now() + MAX_DDS_RPC_WAIT).await?;
        let codec = CANCEL_GOAL.as_ref().map_err(dds_error)?;
        let response: CancelGoalResponse =
            serde_json::from_str(&codec.decode(&reply).map_err(dds_error)?).map_err(dds_error)?;
        Ok(response.return_code == 0
            && response
                .goals_canceling
                .iter()
                .any(|goal| &goal.uuid == uuid))
    }
}
struct DdsService {
    pending: RequestId,
    writer: Writer,
    reader: rustdds::no_key::DataReaderStream<Vec<u8>, RpcCdr>,
    in_band: bool,
}

impl DdsService {
    fn prepare(&self, payload: Vec<u8>) -> Result<(RequestId, Vec<u8>), Code> {
        let mut id = RequestId::default();
        if self.in_band {
            // A fresh pair also distinguishes subsequent CancelGoal requests
            // using the same writer from late responses to earlier requests.
            let mut token = [0; 16];
            getrandom::fill(&mut token).map_err(dds_error)?;
            id.header = Some(token);
        }
        let data = id.encapsulate(payload).map_err(dds_error)?;
        Ok((id, data))
    }

    fn control(&self, payload: Vec<u8>) -> Result<RequestId, Code> {
        let (mut id, data) = self.prepare(payload)?;
        id.identity = self
            .writer
            .write_with_options(data, rustdds::WriteOptions::default())
            .map_err(dds_error)?;
        Ok(id)
    }
}

impl Call<'_> {
    fn status(&self, status: RpcStatus) -> RpcFrame {
        let f = &self.request.frame;
        RpcFrame::status_with_hash(
            RpcKind::Status,
            f.type_hash.clone(),
            f.fence.clone(),
            status,
        )
    }

    fn frame(&self, kind: RpcKind, hash: &str, data: Vec<u8>) -> Result<RpcFrame, Code> {
        RpcFrame::new(kind, hash, self.request.frame.fence.clone(), data).map_err(dds_error)
    }

    fn participant(&self) -> Result<&rustdds::DomainParticipant, Code> {
        match self.graph {
            RpcGraph::Dds(p, _) => Ok(p),
            _ => Err(Code::TypeMismatch),
        }
    }
    fn topic(&self, name: String, ty: String) -> Result<rustdds::Topic, Code> {
        let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(64));
        self.participant()?
            .create_topic(name, ty, &qos, rustdds::TopicKind::NoKey)
            .map_err(dds_error)
    }

    fn reader(&self, name: String, ty: String) -> Result<Reader, Code> {
        let topic = self.topic(name, ty)?;
        self.participant()?
            .create_subscriber(&topic_qos())
            .map_err(dds_error)?
            .create_datareader_no_key::<Vec<u8>, RpcCdr>(&topic, None)
            .map_err(dds_error)
    }

    fn writer(&self, name: String, ty: String) -> Result<Writer, Code> {
        let topic = self.topic(name, ty)?;
        self.participant()?
            .create_publisher(&topic_qos())
            .map_err(dds_error)?
            .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&topic, None)
            .map_err(dds_error)
    }

    async fn service(
        &self,
        deadline: Instant,
        name: &str,
        request: String,
        reply: String,
    ) -> Result<Service, Code> {
        if let RpcGraph::Zenoh(graph) = self.graph {
            let ty = request
                .strip_suffix("_Request_")
                .ok_or(Code::TypeMismatch)?
                .replace("::dds_::", "/")
                .replace("::", "/");
            return graph
                .client(name, &ty)
                .map(Service::Zenoh)
                .map_err(dds_error);
        }
        // Install the reply reader first to catch even an immediate response.
        let local_prefix = self.participant()?.guid().prefix;
        let reader = self.reader(format!("rr{name}Reply"), reply)?;
        let writer = self.writer(format!("rq{name}Request"), request)?;
        let in_band = timeout_at(deadline, async {
            let mut publications = writer.as_async_status_stream();
            loop {
                if let DataWriterStatus::PublicationMatched {
                    reader, current, ..
                } = publications.next().await.ok_or(Code::Timeout)?
                    && reader.prefix != local_prefix
                    && current.count() > 0
                {
                    break;
                }
            }
            let mut subscriptions = reader.as_async_status_stream();
            loop {
                if let DataReaderStatus::SubscriptionMatched {
                    current, writer, ..
                } = subscriptions.next().await.ok_or(Code::Timeout)?
                    && writer.prefix != local_prefix
                    && current.count() > 0
                {
                    return Ok(in_band_header(writer));
                }
            }
        })
        .await
        .map_err(|_| Code::Timeout)??;
        Ok(Service::Dds(Box::new(DdsService {
            pending: RequestId::default(),
            writer,
            reader: reader.async_sample_stream(),
            in_band,
        })))
    }

    fn fenced(&self, write: impl FnOnce() -> Result<(), Code>) -> Result<(), Code> {
        self.gate
            .dispatch(&self.request.operator_id, &self.request.frame.fence, || {
                if self.control.disconnected.load(Ordering::Acquire)
                    || self.control.cancel.load(Ordering::Acquire)
                    || self.control.shutdown.is_cancelled()
                {
                    return Err(Code::Cancelled);
                }
                write()
            })
            .map_err(|rejection| rejection.code)?
    }

    async fn dispatch(&self, endpoint: Option<&Endpoint>) -> Result<RpcFrame, Code> {
        let frame = &self.request.frame;
        let deadline = Instant::now() + MAX_DDS_RPC_WAIT;
        match (frame.kind, endpoint) {
            (RpcKind::ServiceRequest, Some(Endpoint::Service(s))) => {
                if frame.type_hash != s.request_hash {
                    return Err(Code::TypeMismatch);
                }
                let mut service = tokio::select! {
                    biased;
                    _ = self.control.shutdown.cancelled() => return Err(Code::Cancelled),
                    service = self.service(
                        deadline,
                        &s.name,
                        dds_service_type_name(&s.request_type, "_Request")
                            .ok_or(Code::TypeMismatch)?,
                        dds_service_type_name(&s.response_type, "_Response")
                            .ok_or(Code::TypeMismatch)?,
                    ) => service?,
                };
                self.fenced(|| service.send(frame.payload.clone(), MAX_DDS_RPC_WAIT))?;
                let response = tokio::select! {
                    biased;
                    _ = self.control.shutdown.cancelled() => return Err(Code::Cancelled),
                    response = service.response(deadline) => response?,
                };
                self.frame(RpcKind::ServiceResponse, &s.response_hash, response)
            }
            (RpcKind::TopicPublish, Some(Endpoint::Topic(t, slot)))
                if t.publishable && !crate::motion_topic(&t.name, &t.type_name) =>
            {
                if frame.type_hash != t.type_hash {
                    return Err(Code::TypeMismatch);
                }
                // Match RpcCdr's CDR_LE encapsulation before either middleware sees it.
                if !frame.payload.starts_with(&[0, 1, 0, 0]) {
                    return Err(Code::Malformed);
                }
                // Keep the publisher alive across writes. Destroying a DDS
                // writer also withdraws its keyed history from late readers.
                let mut slot = slot.try_lock().map_err(|_| Code::Busy)?;
                if let RpcGraph::Zenoh(graph) = self.graph {
                    // A transport match alone includes our telemetry reader and
                    // wildcard subscribers. Require a native ROS subscription too.
                    if !graph.has_reader(&t.name, &t.type_name) {
                        return Err(Code::TopicNotPublishable);
                    }
                    let writer = graph
                        .topic_rpc_publisher(&t.name, &t.type_name)
                        .map_err(dds_error)?;
                    timeout_at(deadline, writer.wait_matched())
                        .await
                        .map_err(|_| Code::Timeout)?
                        .map_err(dds_error)?;
                    let payload = frame.payload.clone();
                    self.fenced(|| {
                        if !graph.has_reader(&t.name, &t.type_name)
                            || !writer.matched().map_err(dds_error)?
                        {
                            return Err(Code::TopicNotPublishable);
                        }
                        writer.write(payload).map_err(dds_error)
                    })?;
                    return Ok(self.status(RpcStatus {
                        message: "Zenoh write submitted, subscriber delivery is unacknowledged"
                            .into(),
                        ..RpcStatus::ok()
                    }));
                }
                if slot.is_none() {
                    // Always offer reliable delivery to both kinds of reader,
                    // even when discovery saw a best-effort reader first.
                    let (durability, _, depth) = crate::parse_qos_profile(&t.qos_profile);
                    let qos = remote_topic_qos(durability, Some("reliable"), depth);
                    let topic = self
                        .participant()?
                        .create_topic(
                            format!("rt{}", t.name),
                            dds_type_name(&t.type_name).ok_or(Code::TypeMismatch)?,
                            &qos,
                            rustdds::TopicKind::NoKey,
                        )
                        .map_err(dds_error)?;
                    let writer = self
                        .participant()?
                        .create_publisher(&topic_qos())
                        .map_err(dds_error)?
                        .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&topic, Some(qos))
                        .map_err(dds_error)?;
                    if let RpcGraph::Dds(_, Some(marker)) = self.graph {
                        marker
                            .lock()
                            .await
                            .write(crate::writer_guid_bytes(writer.guid()), None)
                            .map_err(dds_error)?;
                    }
                    *slot = Some(Box::new(Publication {
                        writer,
                        matched: BTreeSet::new(),
                    }));
                }
                let Some(publication) = slot.as_deref_mut() else {
                    return Err(Code::TypeMismatch);
                };
                let mut event = None;
                while !publication.connected(self.participant()?, event) {
                    let next =
                        timeout_at(deadline, publication.writer.as_async_status_stream().next())
                            .await;
                    let Ok(Some(status)) = next else {
                        // Recover lost status events with a new publisher next call.
                        *slot = None;
                        return Err(Code::Timeout);
                    };
                    event = Some(status);
                }
                self.fenced(|| {
                    publication
                        .writer
                        .write_with_options(frame.payload.clone(), rustdds::WriteOptions::default())
                        .map(|_| ())
                        .map_err(dds_error)
                })?;
                let ack = timeout_at(
                    deadline,
                    publication.writer.async_wait_for_acknowledgments(),
                )
                .await;
                if !matches!(ack, Ok(Ok(true))) || !publication.connected(self.participant()?, None)
                {
                    *slot = None;
                    return Err(Code::Timeout);
                }
                Ok(self.status(RpcStatus::ok()))
            }
            (RpcKind::ActionGoal, Some(Endpoint::Action(endpoint))) => {
                if frame.type_hash != endpoint.definition.goal_hash {
                    return Err(Code::TypeMismatch);
                }
                // Refuse before the robot acts on a goal whose result can't be read.
                let codec = endpoint.codec.as_ref().map_err(dds_error)?;
                let (id, cancelled) = self
                    .gate
                    .register_action(
                        &self.request.operator_id,
                        Some(&frame.fence),
                        self.control.wake.clone(),
                    )
                    .map_err(|r| r.code)?;
                let result = self.action(endpoint, codec, &cancelled, deadline).await;
                self.gate.finish_action(id);
                result
            }
            (RpcKind::TopicPublish, _) => Err(Code::TopicNotPublishable),
            (RpcKind::ServiceRequest, _) => Err(Code::UnknownService),
            (RpcKind::ActionGoal, _) => Err(Code::UnknownAction),
            _ => Err(Code::Malformed),
        }
    }

    async fn action(
        &self,
        endpoint: &Action,
        codec: &ActionResultCodec,
        cancelled: &std::sync::atomic::AtomicBool,
        deadline: Instant,
    ) -> Result<RpcFrame, Code> {
        let action = &endpoint.definition;
        let stopped = || {
            cancelled.load(Ordering::Acquire)
                || self.control.disconnected.load(Ordering::Acquire)
                || self.control.shutdown.is_cancelled()
        };
        if stopped() {
            return Err(Code::Cancelled);
        }
        let mut uuid = [0u8; 16];
        getrandom::fill(&mut uuid).map_err(dds_error)?;
        let goal =
            action_payload_with_uuid(&self.request.frame.payload, &uuid).map_err(dds_error)?;
        // Open and register feedback lazily on the first ActionGoal, before
        // service endpoint matching so DDS SEDP can match feedback concurrently.
        let feedback = endpoint.feedback.register(uuid)?;
        let base = format!("{}/_action", action.name);
        let ty = |suffix| dds_action_type_name(&action.goal_type, suffix).ok_or(Code::TypeMismatch);
        let send_name = format!("{base}/send_goal");
        let result_name = format!("{base}/get_result");
        let cancel_name = format!("{base}/cancel_goal");
        let (mut send, mut result, mut cancel) = tokio::select! {
            biased;
            _ = self.control.shutdown.cancelled() => return Err(Code::Cancelled),
            services = async {
                tokio::try_join!(
                    self.service(
                        deadline,
                        &send_name,
                        ty("_SendGoal_Request")?,
                        ty("_SendGoal_Response")?
                    ),
                    self.service(
                        deadline,
                        &result_name,
                        ty("_GetResult_Request")?,
                        ty("_GetResult_Response")?
                    ),
                    self.service(
                        deadline,
                        &cancel_name,
                        "action_msgs::srv::dds_::CancelGoal_Request_".into(),
                        "action_msgs::srv::dds_::CancelGoal_Response_".into()
                    )
                )
            } => services?,
        };
        if stopped() {
            return Err(Code::Cancelled);
        }
        self.fenced(|| send.send(goal, MAX_DDS_RPC_WAIT))?;
        // An early reset must not race ahead of SendGoal on the other DDS
        // writer. Await acceptance first, then cancel even if the socket is gone.
        let mut cancellation_accepted = false;
        let run = async {
            let answer = send.response(Instant::now() + MAX_DDS_RPC_WAIT).await?;
            let schema = SEND_GOAL.as_ref().map_err(dds_error)?;
            let response: SendGoalResponse =
                serde_json::from_str(&schema.decode(&answer).map_err(dds_error)?)
                    .map_err(dds_error)?;
            if !response.accepted {
                return Err(Code::Rejected);
            }
            let accepted = self.frame(RpcKind::ActionAccepted, &action.result_hash, vec![])?;
            let _ = self.tx.send(accepted).await;
            result.send(action_uuid_request(&uuid), MAX_DDS_ACTION_WAIT)?;
            let deadline = Instant::now() + MAX_DDS_ACTION_WAIT;
            let terminal = result.response(deadline);
            tokio::pin!(terminal);
            let mut next_safety_cancel = Instant::now();
            while Instant::now() < deadline {
                let client = self.control.cancel.swap(false, Ordering::AcqRel);
                let forced = stopped() || self.tx.is_closed();
                if !cancellation_accepted
                    && (client || (forced && Instant::now() >= next_safety_cancel))
                {
                    // An explicit refusal does not suppress a later safety
                    // transition. Reassert a latched stop at most once per
                    // DDS response budget until accepted or terminal.
                    if forced {
                        next_safety_cancel = Instant::now() + MAX_DDS_RPC_WAIT;
                    }
                    let code = match cancel.cancel_goal(&uuid).await {
                        Ok(true) => Code::Ok,
                        Ok(false) => Code::Rejected,
                        Err(e) => e,
                    };
                    cancellation_accepted = code == Code::Ok;
                    let ack = RpcFrame::status_with_hash(
                        RpcKind::ActionCancel,
                        action.goal_hash.clone(),
                        self.request.frame.fence.clone(),
                        RpcStatus::error(code, status_message(code), Some(self.gate.snapshot())),
                    );
                    let _ = self.tx.send(ack).await;
                    // DDS acceptance of cancellation is not a terminal status.
                    // Preserve the actual outcome even on a lost cancellation race.
                }
                // A stored notification covers changes between checking the
                // cancellation flags and parking the task. Keep the response
                // future alive across feedback and explicit cancellation.
                let data = tokio::select! {
                    biased;
                    // During process shutdown, wait for ROS to accept the
                    // stop, not for the robot to finish executing it.
                    _ = self.control.shutdown.cancelled(), if cancellation_accepted => return Err(Code::Cancelled),
                    data = &mut terminal => data?,
                    _ = self.control.wake.notified(), if !cancellation_accepted => continue,
                    _ = tokio::time::sleep_until(next_safety_cancel), if forced && !cancellation_accepted => continue,
                    update = feedback.next() => {
                        let f = self.frame(RpcKind::ActionFeedback, &action.feedback_hash, update)?;
                        let _ = self.tx.send(f).await;
                        continue;
                    }
                };
                // Flush at most one queue, even under continuous publication.
                feedback.flush();
                for _ in 0..FEEDBACK_DEPTH {
                    let Some(data) = feedback.take() else { break };
                    let f = self.frame(RpcKind::ActionFeedback, &action.feedback_hash, data)?;
                    if self.tx.send(f).await.is_err() {
                        break;
                    }
                }
                return Ok(data);
            }
            Err(Code::Timeout)
        };
        let data = match run.await {
            Ok(data) => data,
            Err(Code::Rejected) => return Err(Code::Rejected),
            Err(reason) => {
                if !cancellation_accepted && let Err(error) = cancel.cancel_goal(&uuid).await {
                    eprintln!("moq-ros: cleanup cancel_goal failed: {error:?}");
                }
                return Err(reason);
            }
        };
        let value: serde_json::Value =
            serde_json::from_str(&codec.full.decode(&data).map_err(dds_error)?)
                .map_err(dds_error)?;
        let outcome = match value["status"].as_i64() {
            Some(4) => None,
            Some(5) => Some(Code::Cancelled),
            Some(6) => Some(Code::Aborted),
            _ => return Err(Code::Malformed),
        };
        let payload = codec
            .result
            .encode(&value["result"].to_string())
            .map_err(dds_error)?;
        let mut frame = self.frame(RpcKind::ActionResult, &action.result_hash, payload)?;
        frame.status = outcome
            .map(|code| RpcStatus::error(code, status_message(code), Some(self.gate.snapshot())));
        Ok(frame)
    }
}

// Match the RPC reader's KeepLast depth for small updates. A stalled goal
// may keep one maximum frame's worth of CDR, the entire action four.
const FEEDBACK_DEPTH: usize = 64;
const FEEDBACK_BUDGET: usize = 4 * MAX_RPC_FRAME_BYTES;

type FeedbackOpener = Arc<dyn Fn() -> Result<FeedbackReader, CliError> + Send + Sync>;

struct DemuxerState {
    closed: bool,
    live: Option<FeedbackState>,
    pump: Option<tokio::task::JoinHandle<()>>,
}

struct FeedbackDemuxer {
    opener: FeedbackOpener,
    state: Arc<Mutex<DemuxerState>>,
    wake: Arc<tokio::sync::Notify>,
}

// RustDDS consumes a Waker on notification. Use a stored permit so that
// an update arriving between the last take and the wait cannot be missed.
struct FeedbackWake(Arc<tokio::sync::Notify>);

impl Wake for FeedbackWake {
    fn wake(self: Arc<Self>) {
        self.0.notify_one();
    }
}

type FeedbackReader = Box<dyn FnMut(&Waker) -> Result<Option<Vec<u8>>, CliError> + Send>;

struct FeedbackState {
    read: FeedbackReader,
    waker: Waker,
    sequence: u64,
    goals: BTreeMap<[u8; 16], GoalQueue>,
    bytes: usize,
}

struct GoalQueue {
    waiter: Arc<tokio::sync::Notify>,
    frames: VecDeque<(u64, Vec<u8>)>,
    bytes: usize,
}

impl GoalQueue {
    fn pop(&mut self, total: &mut usize) -> Option<Vec<u8>> {
        let (_, frame) = self.frames.pop_front()?;
        self.bytes -= frame.len();
        *total -= frame.len();
        Some(frame)
    }
}

impl FeedbackState {
    fn route(&mut self, sample: &[u8]) {
        if self.goals.is_empty() {
            return;
        }
        let Some((uuid, frame)) = parse_action_feedback(sample) else {
            return;
        };
        let Some(queue) = self.goals.get_mut(&uuid) else {
            return;
        };
        while queue.frames.len() >= FEEDBACK_DEPTH
            || queue.bytes + frame.len() > MAX_RPC_FRAME_BYTES
        {
            queue.pop(&mut self.bytes);
        }
        // Reclaim from the largest backlog first so small, active siblings
        // don't compete with a stalled caller for the last free byte.
        while self.bytes + frame.len() > FEEDBACK_BUDGET {
            let Some(largest) = self.goals.values_mut().max_by_key(|q| {
                // Break ties by age, never by UUID.
                (q.bytes, std::cmp::Reverse(q.frames.front().map(|f| f.0)))
            }) else {
                return;
            };
            largest.pop(&mut self.bytes);
        }
        if let Some(queue) = self.goals.get_mut(&uuid) {
            self.bytes += frame.len();
            queue.bytes += frame.len();
            queue.frames.push_back((self.sequence, frame));
            self.sequence = self.sequence.wrapping_add(1);
            queue.waiter.notify_one();
        }
    }

    // Both backends expose a non-blocking take. Serialize take + route so a
    // terminal flush cannot overtake a sample in the pump. Release the lock
    // between samples and never hold it across a send to the remote caller.
    fn drain(state: &Mutex<DemuxerState>, limit: usize) -> bool {
        for _ in 0..limit {
            let Ok(mut slot) = state.lock() else {
                return false;
            };
            let Some(live) = slot.live.as_mut() else {
                return false;
            };
            match (live.read)(&live.waker) {
                Ok(Some(sample)) => live.route(&sample),
                Ok(None) => return false,
                Err(error) => {
                    eprintln!("moq-ros: action feedback stopped: {error}");
                    slot.live = None;
                    return false;
                }
            }
        }
        true
    }
}

fn feedback_qos() -> rustdds::QosPolicies {
    use rustdds::dds::qos::policy::{Durability, History, ResourceLimits};
    // Accommodate a burst of one feedback sample per concurrent goal
    // (`MAX_RPC_CONCURRENCY == FEEDBACK_DEPTH == 64`) without silent 4-sample
    // evictions in RustDDS's topic cache. `FeedbackState` enforces the
    // `FEEDBACK_BUDGET` byte cap across per-goal queues as samples drain.
    let depth = FEEDBACK_DEPTH as i32;
    rustdds::QosPolicyBuilder::new()
        .reliable(Duration::from_millis(100).into())
        .durability(Durability::Volatile)
        .history(History::KeepLast { depth })
        .resource_limits(ResourceLimits {
            max_samples: depth,
            max_samples_per_instance: depth,
            max_instances: 1,
        })
        .build()
}

fn open_feedback_reader(
    graph: &RpcGraph,
    action: &CatalogAction,
) -> Result<FeedbackReader, CliError> {
    let name = format!("{}/_action/feedback", action.name);
    match graph {
        RpcGraph::Zenoh(graph) => {
            let ty = format!("{}Message", action.feedback_type);
            let mut reader = graph
                .subscribe(
                    &name,
                    &ty,
                    moq_ros_dds::DdsQos {
                        reliability: moq_ros_dds::Reliability::Reliable,
                        history_depth: FEEDBACK_DEPTH as u64,
                        ..Default::default()
                    },
                )
                .map_err(session_error)?;
            Ok(Box::new(move |waker| {
                let mut cx = std::task::Context::from_waker(waker);
                match reader.poll_take(&mut cx) {
                    std::task::Poll::Ready(Some((_, _, data))) => Ok(Some(data)),
                    std::task::Poll::Ready(None) => {
                        Err(session_error("Zenoh feedback inbox closed"))
                    }
                    std::task::Poll::Pending => Ok(None),
                }
            }))
        }
        RpcGraph::Dds(participant, _) => {
            let ty = dds_action_type_name(&action.feedback_type, "_FeedbackMessage")
                .ok_or_else(|| session_error("invalid action feedback type"))?;
            let qos = feedback_qos();
            let topic = participant
                .create_topic(format!("rt{name}"), ty, &qos, rustdds::TopicKind::NoKey)
                .map_err(session_error)?;
            // A regular DataReader fills a second, KeepLast-limited
            // cache before returning even the first sample. Take directly
            // from the topic cache so a burst of small updates reaches
            // the UUID queues without another history eviction.
            let reader = participant
                .create_subscriber(&qos)
                .map_err(session_error)?
                .create_simple_datareader_no_key::<Vec<u8>, RpcCdr>(&topic, Some(qos))
                .map_err(session_error)?;
            Ok(Box::new(move |waker| {
                reader.set_waker(Some(waker.clone()));
                reader.drain_read_notifications();
                match reader.try_take_one() {
                    Ok(sample) => Ok(sample.map(|s| s.sample)),
                    // Count skipped samples against the drain limit.
                    Err(rustdds::dds::result::ReadError::Deserialization { .. }) => {
                        Ok(Some(Vec::new()))
                    }
                    Err(error) => Err(session_error(error)),
                }
            }))
        }
    }
}

impl FeedbackDemuxer {
    /// Create a lazy demuxer that opens no local reader and spawns no pump
    /// task until the first `ActionGoal` registers for feedback.
    fn lazy(graph: RpcGraph, action: CatalogAction) -> Self {
        Self::from_opener(Arc::new(move || open_feedback_reader(&graph, &action)))
    }

    fn from_opener(opener: FeedbackOpener) -> Self {
        Self {
            opener,
            state: Arc::new(Mutex::new(DemuxerState {
                closed: false,
                live: None,
                pump: None,
            })),
            wake: Arc::new(tokio::sync::Notify::new()),
        }
    }

    #[cfg(test)]
    fn new(read: FeedbackReader) -> Self {
        let initial = Mutex::new(Some(read));
        let demux = Self::from_opener(Arc::new(move || {
            initial
                .lock()
                .map_err(session_error)?
                .take()
                .ok_or_else(|| session_error("single-use test reader exhausted"))
        }));
        demux.ensure_live().unwrap();
        demux
    }

    fn spawn_pump(
        state: Arc<Mutex<DemuxerState>>,
        ready: Arc<tokio::sync::Notify>,
    ) -> tokio::task::JoinHandle<()> {
        tokio::spawn(async move {
            loop {
                if FeedbackState::drain(&state, FEEDBACK_DEPTH) {
                    tokio::task::yield_now().await;
                } else if state.lock().is_ok_and(|s| !s.closed && s.live.is_some()) {
                    ready.notified().await;
                } else {
                    break;
                }
            }
        })
    }

    fn ensure_live_locked(&self, slot: &mut DemuxerState) -> Result<(), Code> {
        if slot.closed {
            return Err(Code::UnknownAction);
        }
        if slot.live.is_none() {
            let read = (self.opener)().map_err(dds_error)?;
            if let Some(old_pump) = slot.pump.take() {
                old_pump.abort();
            }
            slot.live = Some(FeedbackState {
                read,
                waker: Waker::from(Arc::new(FeedbackWake(self.wake.clone()))),
                sequence: 0,
                goals: BTreeMap::new(),
                bytes: 0,
            });
            slot.pump = Some(Self::spawn_pump(self.state.clone(), self.wake.clone()));
        }
        Ok(())
    }

    #[cfg(test)]
    fn ensure_live(&self) -> Result<(), Code> {
        let mut slot = self.state.lock().map_err(|_| Code::Busy)?;
        self.ensure_live_locked(&mut slot)
    }

    #[cfg(test)]
    fn is_live(&self) -> bool {
        self.state
            .lock()
            .is_ok_and(|s| !s.closed && s.live.is_some())
    }

    fn is_closed(&self) -> bool {
        self.state.lock().is_ok_and(|s| s.closed)
    }

    fn register(&self, uuid: [u8; 16]) -> Result<Registration<'_>, Code> {
        // Lazily open on first ActionGoal, and automatically self-heal if a
        // previous reader failed (`!is_live()`), under one lock acquisition.
        let mut slot = self.state.lock().map_err(|_| Code::Busy)?;
        self.ensure_live_locked(&mut slot)?;
        let live = slot.live.as_mut().ok_or(Code::UnknownAction)?;
        if live.goals.len() >= MAX_RPC_CONCURRENCY || live.goals.contains_key(&uuid) {
            return Err(Code::Busy);
        }
        if live.goals.is_empty() {
            self.wake.notify_one();
        }
        let waiter = Arc::new(tokio::sync::Notify::new());
        live.goals.insert(
            uuid,
            GoalQueue {
                waiter: waiter.clone(),
                frames: VecDeque::new(),
                bytes: 0,
            },
        );
        Ok(Registration {
            demux: self,
            uuid,
            waiter,
        })
    }

    fn close(&self) {
        if let Ok(mut slot) = self.state.lock() {
            slot.closed = true;
            slot.live = None;
            if let Some(pump) = slot.pump.take() {
                pump.abort();
            }
        }
    }
}

impl Drop for FeedbackDemuxer {
    fn drop(&mut self) {
        self.close();
    }
}

struct Registration<'a> {
    demux: &'a FeedbackDemuxer,
    waiter: Arc<tokio::sync::Notify>,
    uuid: [u8; 16],
}

impl Registration<'_> {
    fn flush(&self) {
        // Zenoh's inbox holds MAX_CATALOG_ENTRIES samples across all
        // publishers, independent of KeepLast. One inbox worth of takes
        // covers the pending prefix even if more arrive during the flush.
        if FeedbackState::drain(&self.demux.state, moq_ros_dds::MAX_CATALOG_ENTRIES) {
            self.demux.wake.notify_one();
        }
    }

    async fn next(&self) -> Vec<u8> {
        loop {
            if let Some(data) = self.take() {
                return data;
            }
            self.waiter.notified().await;
        }
    }

    fn take(&self) -> Option<Vec<u8>> {
        let mut slot = self.demux.state.lock().ok()?;
        let live = slot.live.as_mut()?;
        live.goals.get_mut(&self.uuid)?.pop(&mut live.bytes)
    }
}

impl Drop for Registration<'_> {
    fn drop(&mut self) {
        if let Ok(mut slot) = self.demux.state.lock()
            && let Some(live) = slot.live.as_mut()
            && let Some(queue) = live.goals.remove(&self.uuid)
        {
            live.bytes -= queue.bytes;
            // Read no feedback without a goal. The next one opens it again.
            if live.goals.is_empty() {
                slot.live = None;
                if let Some(pump) = slot.pump.take() {
                    pump.abort();
                }
            }
        }
    }
}

#[cfg(test)]
mod test;
