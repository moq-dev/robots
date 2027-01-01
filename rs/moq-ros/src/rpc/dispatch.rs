//! Robot-side route table and per-call ROS clients. Each request owns its own
//! reader/writer pair, so parallel calls cannot drain one another's replies.
use super::{
    codec::{ActionResultCodec, action_result_codec},
    *,
};
use crate::graph::RpcGraph;
use crate::{
    CliError, MAX_DDS_ACTION_WAIT, MAX_DDS_RPC_WAIT, dds_type_name, remote_topic_qos,
    session_error, topic_qos,
};
use RpcStatusCode as Code;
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
use std::time::{Duration, Instant};

enum Endpoint {
    Service(CatalogService),
    Action(Box<Action>),
    Topic(CatalogTopic, Mutex<Option<Box<Publication>>>),
}

struct Action {
    definition: CatalogAction,
    result_type: Option<CatalogType>,
    // One unsupported result type must not stop the other endpoints.
    codec: Result<ActionResultCodec, CliError>,
    feedback: Result<FeedbackDemuxer, CliError>,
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
    fn connected(&mut self, participant: &rustdds::DomainParticipant) -> bool {
        while let Some(event) = self.writer.try_recv_status() {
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
                Arc::new(Endpoint::Topic(topic.clone(), Mutex::new(None))),
            );
        }
        let mut current = self.endpoints.lock().map_err(session_error)?;
        for action in actions {
            let path = action_track_path("", &action.name).map_err(session_error)?;
            // The result entry includes the entire closure of referenced descriptions
            // consumed by action_result_codec. Unrelated types can change freely.
            let result_type = types.iter().find(|t| t.type_name == action.result_type);
            let endpoint = if let Some(old) = current.get(&path)
                && let Endpoint::Action(a) = old.as_ref()
                && a.definition == *action
                && a.result_type.as_ref() == result_type
                && a.feedback.as_ref().is_ok_and(FeedbackDemuxer::is_live)
            {
                old.clone()
            } else {
                Arc::new(Endpoint::Action(Box::new(Action {
                    definition: action.clone(),
                    result_type: result_type.cloned(),
                    codec: action_result_codec(types, action),
                    feedback: FeedbackDemuxer::open(&self.graph, action),
                })))
            };
            next.insert(path, endpoint);
        }
        // A running handler can keep the old endpoint alive long after
        // it leaves the catalog. Close its subscription here.
        for (path, old) in current.iter() {
            if let Endpoint::Action(a) = old.as_ref()
                && !next.get(path).is_some_and(|new| Arc::ptr_eq(old, new))
                && let Ok(feedback) = &a.feedback
            {
                feedback.close();
            }
        }
        let paths = next.keys().cloned().collect();
        *current = next;
        Ok(paths)
    }

    pub(crate) fn handler(&self, gate: FenceGate) -> Arc<Handler> {
        let endpoints = self.clone();
        Arc::new(move |request, tx, control| {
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
            let response = match call.dispatch(endpoint.as_deref()) {
                Ok(response) => response,
                Err(code) => call.status(RpcStatus::error(
                    code,
                    status_message(code),
                    Some(gate.snapshot()),
                )),
            };
            call.tx
                .blocking_send(response)
                .map_err(|_| RpcError::Closed)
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

fn wait_match(writer: &Writer, deadline: Instant) -> Result<(), Code> {
    while Instant::now() < deadline {
        if let Some(DataWriterStatus::PublicationMatched { current, .. }) = writer.try_recv_status()
            && current.count() > 0
        {
            return Ok(());
        }
        std::thread::park_timeout(Duration::from_millis(2));
    }
    Err(Code::Timeout)
}

enum Service {
    Dds(Box<DdsService>),
    Zenoh(z::Client),
}
impl Service {
    fn ready(&mut self, deadline: Instant) -> Result<(), Code> {
        if let Self::Dds(s) = self {
            s.ready(deadline)?
        }
        Ok(())
    }
    fn send(&mut self, data: Vec<u8>, timeout: Duration) -> Result<(), Code> {
        match self {
            Self::Dds(s) => {
                s.pending = s.control(data)?;
                Ok(())
            }
            Self::Zenoh(s) => s.send(data, timeout).map_err(dds_error),
        }
    }
    fn take(&mut self) -> Result<Option<Vec<u8>>, Code> {
        match self {
            Self::Dds(s) => Ok(s
                .reader
                .take_next_sample()
                .map_err(dds_error)?
                .and_then(|sample| s.pending.response(sample))),
            Self::Zenoh(s) => s.take().map_err(|_| Code::Timeout),
        }
    }
    fn response(&mut self, deadline: Instant) -> Result<Vec<u8>, Code> {
        while Instant::now() < deadline {
            if let Some(data) = self.take()? {
                return Ok(data);
            }
            std::thread::park_timeout(Duration::from_millis(2));
        }
        Err(Code::Timeout)
    }
}
struct DdsService {
    pending: RequestId,
    writer: Writer,
    reader: Reader,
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

    fn ready(&mut self, deadline: Instant) -> Result<(), Code> {
        wait_match(&self.writer, deadline)?;
        while Instant::now() < deadline {
            if let Some(DataReaderStatus::SubscriptionMatched {
                current, writer, ..
            }) = self.reader.try_recv_status()
                && current.count() > 0
            {
                self.in_band = in_band_header(writer);
                return Ok(());
            }
            std::thread::park_timeout(Duration::from_millis(2));
        }
        Err(Code::Timeout)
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

    fn service(&self, name: &str, request: String, reply: String) -> Result<Service, Code> {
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
        let reader = self.reader(format!("rr{name}Reply"), reply)?;
        let writer = self.writer(format!("rq{name}Request"), request)?;
        Ok(Service::Dds(Box::new(DdsService {
            pending: RequestId::default(),
            writer,
            reader,
            in_band: false,
        })))
    }

    fn fenced(&self, write: impl FnOnce() -> Result<(), Code>) -> Result<(), Code> {
        self.gate
            .dispatch(&self.request.operator_id, &self.request.frame.fence, || {
                if self.control.disconnected.load(Ordering::Acquire)
                    || self.control.cancel.load(Ordering::Acquire)
                {
                    return Err(Code::Cancelled);
                }
                write()
            })
            .map_err(|rejection| rejection.code)?
    }

    fn dispatch(&self, endpoint: Option<&Endpoint>) -> Result<RpcFrame, Code> {
        let frame = &self.request.frame;
        let deadline = Instant::now() + MAX_DDS_RPC_WAIT;
        match (frame.kind, endpoint) {
            (RpcKind::ServiceRequest, Some(Endpoint::Service(s))) => {
                if frame.type_hash != s.request_hash {
                    return Err(Code::TypeMismatch);
                }
                let mut service = self.service(
                    &s.name,
                    dds_service_type_name(&s.request_type, "_Request").ok_or(Code::TypeMismatch)?,
                    dds_service_type_name(&s.response_type, "_Response")
                        .ok_or(Code::TypeMismatch)?,
                )?;
                service.ready(deadline)?;
                self.fenced(|| service.send(frame.payload.clone(), MAX_DDS_RPC_WAIT))?;
                self.frame(
                    RpcKind::ServiceResponse,
                    &s.response_hash,
                    service.response(deadline)?,
                )
            }
            (RpcKind::TopicPublish, Some(Endpoint::Topic(t, slot))) if t.publishable => {
                if frame.type_hash != t.type_hash {
                    return Err(Code::TypeMismatch);
                }
                // Keep the publisher alive across writes. Destroying a DDS
                // writer also withdraws its keyed history from late readers.
                let mut slot = slot.try_lock().map_err(|_| Code::Busy)?;
                // Zenoh pub/sub has no subscriber acknowledgement. Never
                // claim an acknowledged publication based on a local enqueue.
                if matches!(self.graph, RpcGraph::Zenoh(_)) {
                    return Err(Code::TopicNotPublishable);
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
                            .blocking_lock()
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
                while !publication.connected(self.participant()?) {
                    if Instant::now() >= deadline {
                        // A lost match event is recovered by discovery on a
                        // fresh writer on the next call. Never repeat a write.
                        *slot = None;
                        return Err(Code::Timeout);
                    }
                    std::thread::park_timeout(Duration::from_millis(2));
                }
                self.fenced(|| {
                    publication
                        .writer
                        .write_with_options(frame.payload.clone(), rustdds::WriteOptions::default())
                        .map(|_| ())
                        .map_err(dds_error)
                })?;
                if !publication
                    .writer
                    .wait_for_acknowledgments(deadline.saturating_duration_since(Instant::now()))
                    .map_err(dds_error)?
                    || !publication.connected(self.participant()?)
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
                    .check_and_register_action(&self.request.operator_id, Some(&frame.fence))
                    .map_err(|r| r.code)?;
                let result = self.action(endpoint, codec, &cancelled, deadline);
                self.gate.finish_action(id);
                result
            }
            (RpcKind::TopicPublish, _) => Err(Code::TopicNotPublishable),
            (RpcKind::ServiceRequest, _) => Err(Code::UnknownService),
            (RpcKind::ActionGoal, _) => Err(Code::UnknownAction),
            _ => Err(Code::Malformed),
        }
    }

    fn action(
        &self,
        endpoint: &Action,
        codec: &ActionResultCodec,
        cancelled: &std::sync::atomic::AtomicBool,
        deadline: Instant,
    ) -> Result<RpcFrame, Code> {
        let action = &endpoint.definition;
        let demux = endpoint.feedback.as_ref().map_err(dds_error)?;
        let base = format!("{}/_action", action.name);
        let ty = |suffix| dds_action_type_name(&action.goal_type, suffix).ok_or(Code::TypeMismatch);
        let mut send = self.service(
            &format!("{base}/send_goal"),
            ty("_SendGoal_Request")?,
            ty("_SendGoal_Response")?,
        )?;
        let mut result = self.service(
            &format!("{base}/get_result"),
            ty("_GetResult_Request")?,
            ty("_GetResult_Response")?,
        )?;
        let mut cancel = self.service(
            &format!("{base}/cancel_goal"),
            "action_msgs::srv::dds_::CancelGoal_Request_".into(),
            "action_msgs::srv::dds_::CancelGoal_Response_".into(),
        )?;
        for service in [&mut send, &mut result, &mut cancel] {
            service.ready(deadline)?;
        }
        let stopped = || {
            cancelled.load(Ordering::Acquire) || self.control.disconnected.load(Ordering::Acquire)
        };
        if stopped() {
            return Err(Code::Cancelled);
        }
        let mut uuid = [0u8; 16];
        getrandom::fill(&mut uuid).map_err(dds_error)?;
        let goal =
            action_payload_with_uuid(&self.request.frame.payload, &uuid).map_err(dds_error)?;
        let feedback = demux.register(uuid)?;
        self.fenced(|| send.send(goal, MAX_DDS_RPC_WAIT))?;
        // An early reset must not race ahead of SendGoal on the other DDS
        // writer. Await acceptance first, then cancel even if the socket is gone.
        let cancel_goal = |service: &mut Service| -> Result<bool, Code> {
            service.send(action_cancel_request(&uuid), MAX_DDS_RPC_WAIT)?;
            let reply = service.response(Instant::now() + MAX_DDS_RPC_WAIT)?;
            // CancelGoal_Response is int8 return_code, alignment, then
            // sequence<GoalInfo>. A zero code alone need not cancel our UUID.
            let count = u32::from_le_bytes(
                reply
                    .get(8..12)
                    .ok_or(Code::Malformed)?
                    .try_into()
                    .map_err(dds_error)?,
            ) as usize;
            let list = reply.get(12..).ok_or(Code::Malformed)?;
            if count != list.len() / 24 || !list.len().is_multiple_of(24) {
                return Err(Code::Malformed);
            }
            Ok(reply[4] == 0
                && list
                    .as_chunks::<24>()
                    .0
                    .iter()
                    .any(|goal| goal[..16] == uuid))
        };
        let mut cancellation_accepted = false;
        let mut next_safety_cancel = Instant::now();
        let mut run = || -> Result<Vec<u8>, Code> {
            let answer = send.response(Instant::now() + MAX_DDS_RPC_WAIT)?;
            if answer.get(4) != Some(&1) {
                return Err(Code::Rejected);
            }
            let accepted = self.frame(RpcKind::ActionAccepted, &action.result_hash, vec![])?;
            let _ = self.tx.blocking_send(accepted);
            result.send(action_uuid_request(&uuid), MAX_DDS_ACTION_WAIT)?;
            let deadline = Instant::now() + MAX_DDS_ACTION_WAIT;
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
                    let code = match cancel_goal(&mut cancel) {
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
                    let _ = self.tx.blocking_send(ack);
                    // DDS acceptance of cancellation is not a terminal status.
                    // Preserve the actual outcome even on a lost cancellation race.
                }
                let terminal = result.take()?;
                if terminal.is_some() {
                    // A result can become readable in the same turn as a burst
                    // of feedback. Pick up that burst before retiring the UUID.
                    feedback.flush();
                }
                // Recheck cancellation between live updates. Once terminal,
                // drain at most one queue even if the publisher keeps writing.
                let limit = if terminal.is_some() {
                    FEEDBACK_DEPTH
                } else {
                    1
                };
                for _ in 0..limit {
                    let Some(data) = feedback.take() else { break };
                    let f = self.frame(RpcKind::ActionFeedback, &action.feedback_hash, data)?;
                    if self.tx.blocking_send(f).is_err() {
                        break;
                    }
                }
                if let Some(data) = terminal {
                    return Ok(data);
                }
                std::thread::park_timeout(Duration::from_millis(2));
            }
            Err(Code::Timeout)
        };
        let data = match run() {
            Ok(data) => data,
            Err(Code::Rejected) => return Err(Code::Rejected),
            Err(reason) => {
                if !cancellation_accepted {
                    cancel_goal(&mut cancel)?;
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

struct FeedbackDemuxer {
    state: Arc<Mutex<Option<FeedbackState>>>,
    wake: Arc<tokio::sync::Notify>,
    pump: tokio::task::JoinHandle<()>,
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
    waiter: std::thread::Thread,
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
            queue.waiter.unpark();
        }
    }

    // Both backends expose a non-blocking take. Serialize take + route so a
    // terminal flush cannot overtake a sample in the pump. Release the lock
    // between samples and never hold it across a send to the remote caller.
    fn drain(state: &Mutex<Option<Self>>, limit: usize) {
        for _ in 0..limit {
            let Ok(mut slot) = state.lock() else { return };
            let Some(live) = slot.as_mut() else { return };
            match (live.read)(&live.waker) {
                Ok(Some(sample)) => live.route(&sample),
                Ok(None) => return,
                Err(error) => {
                    eprintln!("moq-ros: action feedback stopped: {error}");
                    *slot = None;
                    return;
                }
            }
        }
    }
}

impl Drop for FeedbackState {
    fn drop(&mut self) {
        for queue in self.goals.values() {
            queue.waiter.unpark();
        }
    }
}

fn feedback_qos() -> rustdds::QosPolicies {
    use rustdds::dds::qos::policy::{Durability, History, ResourceLimits};
    // RustDDS keeps serialized samples even after take, and can only raise
    // the topic limit. Budget a separate history of four max-size samples
    // at every layer, including when no UUID is registered.
    let depth = (FEEDBACK_BUDGET / MAX_RPC_FRAME_BYTES) as i32;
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

impl FeedbackDemuxer {
    fn open(graph: &RpcGraph, action: &CatalogAction) -> Result<Self, CliError> {
        let name = format!("{}/_action/feedback", action.name);
        let read: FeedbackReader = match graph {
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
                Box::new(move |_| Ok(reader.take().map(|(_, _, data)| data)))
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
                Box::new(move |waker| {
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
                })
            }
        };
        Ok(Self::new(read))
    }

    fn new(read: FeedbackReader) -> Self {
        let wake = Arc::new(tokio::sync::Notify::new());
        let state = Arc::new(Mutex::new(Some(FeedbackState {
            read,
            waker: Waker::from(Arc::new(FeedbackWake(wake.clone()))),
            sequence: 0,
            goals: BTreeMap::new(),
            bytes: 0,
        })));
        let shared = state.clone();
        let ready = wake.clone();
        let pump = tokio::spawn(async move {
            loop {
                FeedbackState::drain(&shared, FEEDBACK_DEPTH);
                let Ok(Some(idle)) = shared
                    .lock()
                    .map(|s| s.as_ref().map(|live| live.goals.is_empty()))
                else {
                    break;
                };
                // DDS wakes on data. For the polling backend use the graph
                // cadence when idle and the service cadence during a call.
                let interval = Duration::from_millis(if idle { 20 } else { 2 });
                tokio::select! {
                    _ = ready.notified() => {}
                    _ = tokio::time::sleep(interval) => {}
                }
            }
        });
        Self { state, wake, pump }
    }

    fn is_live(&self) -> bool {
        self.state.lock().is_ok_and(|s| s.is_some())
    }

    fn register(&self, uuid: [u8; 16]) -> Result<Registration<'_>, Code> {
        let mut slot = self.state.lock().map_err(|_| Code::Busy)?;
        let live = slot.as_mut().ok_or(Code::UnknownAction)?;
        if live.goals.len() >= MAX_RPC_CONCURRENCY || live.goals.contains_key(&uuid) {
            return Err(Code::Busy);
        }
        if live.goals.is_empty() {
            self.wake.notify_one();
        }
        live.goals.insert(
            uuid,
            GoalQueue {
                waiter: std::thread::current(),
                frames: VecDeque::new(),
                bytes: 0,
            },
        );
        Ok(Registration { demux: self, uuid })
    }

    fn close(&self) {
        self.pump.abort();
        if let Ok(mut slot) = self.state.lock() {
            *slot = None;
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
    uuid: [u8; 16],
}

impl Registration<'_> {
    fn flush(&self) {
        // Zenoh's inbox holds MAX_CATALOG_ENTRIES samples across all
        // publishers, independent of KeepLast. One inbox worth of takes
        // covers the pending prefix even if more arrive during the flush.
        FeedbackState::drain(&self.demux.state, moq_ros_dds::MAX_CATALOG_ENTRIES);
    }

    fn take(&self) -> Option<Vec<u8>> {
        let mut slot = self.demux.state.lock().ok()?;
        let live = slot.as_mut()?;
        live.goals.get_mut(&self.uuid)?.pop(&mut live.bytes)
    }
}

impl Drop for Registration<'_> {
    fn drop(&mut self) {
        if let Ok(mut slot) = self.demux.state.lock()
            && let Some(live) = slot.as_mut()
            && let Some(queue) = live.goals.remove(&self.uuid)
        {
            live.bytes -= queue.bytes;
        }
    }
}

#[cfg(test)]
mod test;
