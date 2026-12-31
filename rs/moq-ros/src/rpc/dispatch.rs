//! Robot-side route table and per-call DDS clients. Each request owns its own
//! reader/writer pair, so parallel calls cannot drain one another's replies.
use super::{
    codec::{ActionResultCodec, action_result_codec},
    *,
};
use crate::{
    CliError, MAX_DDS_ACTION_WAIT, MAX_DDS_RPC_WAIT, dds_type_name, remote_topic_qos,
    session_error, topic_qos,
};
use RpcStatusCode as Code;
use moq_ros_dds::{
    CatalogAction, CatalogService, CatalogTopic, CatalogType,
    rpc::{Reader, RpcCdr, Writer},
};
use rustdds::RTPSEntity;
use rustdds::dds::statusevents::{DataReaderStatus, DataWriterStatus, StatusEvented};
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

enum Endpoint {
    Service(CatalogService),
    Action(CatalogAction, ActionResultCodec),
    Topic(CatalogTopic, Mutex<Option<Box<Publication>>>),
}

#[derive(Clone, Default)]
pub(crate) struct Dispatch {
    endpoints: Arc<Mutex<BTreeMap<String, Arc<Endpoint>>>>,
    marker: Option<Arc<Mutex<crate::RawCdrWriter>>>,
}

struct Publication {
    writer: Writer,
    matched: i32,
}

impl Publication {
    fn connected(&mut self) -> bool {
        while let Some(event) = self.writer.try_recv_status() {
            if let DataWriterStatus::PublicationMatched { current, .. } = event {
                self.matched = current.count();
            }
        }
        self.matched > 0
    }
}

impl Dispatch {
    pub(crate) fn new(marker: Arc<Mutex<crate::RawCdrWriter>>) -> Self {
        Self {
            marker: Some(marker),
            ..Default::default()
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
        for action in actions {
            next.insert(
                action_track_path("", &action.name).map_err(session_error)?,
                Arc::new(Endpoint::Action(
                    action.clone(),
                    action_result_codec(types, action)?,
                )),
            );
        }
        // Expose denied paths too so a subscriber receives a typed refusal.
        for topic in topics {
            next.insert(
                publish_track_path("", &topic.name).map_err(session_error)?,
                Arc::new(Endpoint::Topic(topic.clone(), Mutex::new(None))),
            );
        }
        let paths = next.keys().cloned().collect();
        *self.endpoints.lock().map_err(session_error)? = next;
        Ok(paths)
    }

    pub(crate) fn handler(
        &self,
        participant: rustdds::DomainParticipant,
        gate: FenceGate,
    ) -> Arc<Handler> {
        let endpoints = self.clone();
        Arc::new(move |request, tx, disconnected| {
            let endpoint = endpoints
                .endpoints
                .lock()
                .map_err(|_| RpcError::Closed)?
                .get(&request.path)
                .cloned();
            let call = Call {
                participant: &participant,
                marker: endpoints.marker.as_deref(),
                request,
                gate: &gate,
                tx,
                disconnected,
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
    participant: &'a rustdds::DomainParticipant,
    marker: Option<&'a Mutex<crate::RawCdrWriter>>,
    request: RpcRequest,
    gate: &'a FenceGate,
    tx: RpcResponseSender,
    disconnected: RpcDisconnect,
}

fn dds_error(e: impl fmt::Display) -> Code {
    eprintln!("moq-ros: DDS RPC failed: {e}");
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

fn response(
    reader: &mut Reader,
    id: rustdds::SampleIdentity,
    deadline: Instant,
) -> Result<Vec<u8>, Code> {
    while Instant::now() < deadline {
        if let Some(sample) = reader.take_next_sample().map_err(dds_error)?
            && sample.sample_info().related_sample_identity() == Some(id)
        {
            return Ok(sample.into_value());
        }
        std::thread::park_timeout(Duration::from_millis(2));
    }
    Err(Code::Timeout)
}

struct Service {
    writer: Writer,
    reader: Reader,
}

impl Service {
    fn ready(&self, deadline: Instant) -> Result<(), Code> {
        wait_match(&self.writer, deadline)?;
        while Instant::now() < deadline {
            if let Some(DataReaderStatus::SubscriptionMatched { current, .. }) =
                self.reader.try_recv_status()
                && current.count() > 0
            {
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

    fn topic(&self, name: String, ty: String) -> Result<rustdds::Topic, Code> {
        let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(64));
        self.participant
            .create_topic(name, ty, &qos, rustdds::TopicKind::NoKey)
            .map_err(dds_error)
    }

    fn reader(&self, name: String, ty: String) -> Result<Reader, Code> {
        let topic = self.topic(name, ty)?;
        self.participant
            .create_subscriber(&topic_qos())
            .map_err(dds_error)?
            .create_datareader_no_key::<Vec<u8>, RpcCdr>(&topic, None)
            .map_err(dds_error)
    }

    fn writer(&self, name: String, ty: String) -> Result<Writer, Code> {
        let topic = self.topic(name, ty)?;
        self.participant
            .create_publisher(&topic_qos())
            .map_err(dds_error)?
            .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&topic, None)
            .map_err(dds_error)
    }

    fn service(&self, name: &str, request: String, reply: String) -> Result<Service, Code> {
        // Install the reply reader first to catch even an immediate response.
        let reader = self.reader(format!("rr{name}Reply"), reply)?;
        let writer = self.writer(format!("rq{name}Request"), request)?;
        Ok(Service { writer, reader })
    }

    fn write(&self, writer: &Writer, payload: Vec<u8>) -> Result<rustdds::SampleIdentity, Code> {
        self.gate
            .dispatch(&self.request.operator_id, &self.request.frame.fence, || {
                if self.disconnected.load(Ordering::Acquire) {
                    return Err(Code::Cancelled);
                }
                writer
                    .write_with_options(payload, rustdds::WriteOptions::default())
                    .map_err(dds_error)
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
                let id = self.write(&service.writer, frame.payload.clone())?;
                self.frame(
                    RpcKind::ServiceResponse,
                    &s.response_hash,
                    response(&mut service.reader, id, deadline)?,
                )
            }
            (RpcKind::TopicPublish, Some(Endpoint::Topic(t, slot))) if t.publishable => {
                if frame.type_hash != t.type_hash {
                    return Err(Code::TypeMismatch);
                }
                // Keep the publisher alive across writes. Destroying a DDS
                // writer also withdraws its keyed history from late readers.
                let mut slot = slot.try_lock().map_err(|_| Code::Busy)?;
                if slot.is_none() {
                    // The catalog profile already includes configured topic
                    // overrides. Use the same effective policy for injection.
                    let (durability, reliability, depth) = crate::parse_qos_profile(&t.qos_profile);
                    let qos = remote_topic_qos(durability, reliability, depth);
                    let topic = self
                        .participant
                        .create_topic(
                            format!("rt{}", t.name),
                            dds_type_name(&t.type_name).ok_or(Code::TypeMismatch)?,
                            &qos,
                            rustdds::TopicKind::NoKey,
                        )
                        .map_err(dds_error)?;
                    let writer = self
                        .participant
                        .create_publisher(&topic_qos())
                        .map_err(dds_error)?
                        .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&topic, Some(qos))
                        .map_err(dds_error)?;
                    if let Some(marker) = self.marker {
                        marker
                            .lock()
                            .map_err(dds_error)?
                            .write(crate::writer_guid_bytes(writer.guid()), None)
                            .map_err(dds_error)?;
                    }
                    *slot = Some(Box::new(Publication { writer, matched: 0 }));
                }
                let publication = slot.as_mut().ok_or(Code::Timeout)?;
                while !publication.connected() {
                    if Instant::now() >= deadline {
                        return Err(Code::Timeout);
                    }
                    std::thread::park_timeout(Duration::from_millis(2));
                }
                self.write(&publication.writer, frame.payload.clone())?;
                if !publication
                    .writer
                    .wait_for_acknowledgments(deadline.saturating_duration_since(Instant::now()))
                    .map_err(dds_error)?
                    || !publication.connected()
                {
                    return Err(Code::Timeout);
                }
                Ok(self.status(RpcStatus::ok()))
            }
            (RpcKind::ActionGoal, Some(Endpoint::Action(action, codec))) => {
                if frame.type_hash != action.goal_hash {
                    return Err(Code::TypeMismatch);
                }
                let (id, cancelled) = self
                    .gate
                    .check_and_register_action(&self.request.operator_id, Some(&frame.fence))
                    .map_err(|r| r.code)?;
                let result = self.action(action, codec, &cancelled, deadline);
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
        action: &CatalogAction,
        codec: &ActionResultCodec,
        cancelled: &RpcDisconnect,
        deadline: Instant,
    ) -> Result<RpcFrame, Code> {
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
        let mut feedback = self.reader(format!("rt{base}/feedback"), ty("_FeedbackMessage")?)?;
        for service in [&send, &result, &cancel] {
            service.ready(deadline)?;
        }
        let stopped =
            || cancelled.load(Ordering::Acquire) || self.disconnected.load(Ordering::Acquire);
        if stopped() {
            return Err(Code::Cancelled);
        }
        let mut uuid = [0u8; 16];
        getrandom::fill(&mut uuid).map_err(dds_error)?;
        let goal =
            action_payload_with_uuid(&self.request.frame.payload, &uuid).map_err(dds_error)?;
        let goal_id = self.write(&send.writer, goal)?;
        // An early reset must not race ahead of SendGoal on the other DDS
        // writer. Await acceptance first, then cancel even if the socket is gone.
        let cancel_goal = |service: &mut Service| -> Result<bool, Code> {
            let id = service
                .writer
                .write_with_options(
                    action_cancel_request(&uuid),
                    rustdds::WriteOptions::default(),
                )
                .map_err(dds_error)?;
            let reply = response(&mut service.reader, id, Instant::now() + MAX_DDS_RPC_WAIT)?;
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
        let mut cancellation_sent = false;
        let mut run = || -> Result<Vec<u8>, Code> {
            let answer = response(&mut send.reader, goal_id, Instant::now() + MAX_DDS_RPC_WAIT)?;
            if answer.get(4) != Some(&1) {
                return Err(Code::Rejected);
            }
            let accepted = self.frame(RpcKind::ActionAccepted, &action.result_hash, vec![])?;
            let _ = self.tx.blocking_send(accepted);
            let id = result
                .writer
                .write_with_options(action_uuid_request(&uuid), rustdds::WriteOptions::default())
                .map_err(dds_error)?;
            let deadline = Instant::now() + MAX_DDS_ACTION_WAIT;
            while Instant::now() < deadline {
                if !cancellation_sent && (stopped() || self.tx.is_closed()) {
                    cancellation_sent = true;
                    let code = match cancel_goal(&mut cancel) {
                        Ok(true) => Code::Ok,
                        Ok(false) => Code::Rejected,
                        Err(e) => e,
                    };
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
                if let Some(sample) = feedback.take_next_sample().map_err(dds_error)?
                    && !self.tx.is_closed()
                    && let Some(data) = action_feedback_for_uuid(&sample.into_value(), &uuid)
                {
                    let f = self.frame(RpcKind::ActionFeedback, &action.feedback_hash, data)?;
                    let _ = self.tx.blocking_send(f);
                }
                if let Some(sample) = result.reader.take_next_sample().map_err(dds_error)?
                    && sample.sample_info().related_sample_identity() == Some(id)
                {
                    return Ok(sample.into_value());
                }
                std::thread::park_timeout(Duration::from_millis(2));
            }
            Err(Code::Timeout)
        };
        let data = match run() {
            Ok(data) => data,
            Err(Code::Rejected) => return Err(Code::Rejected),
            Err(reason) => {
                if !cancellation_sent {
                    cancel_goal(&mut cancel)?;
                }
                return Err(reason);
            }
        };
        let value: serde_json::Value =
            serde_json::from_str(&codec.full.decode(&data)).map_err(dds_error)?;
        let outcome = match value["status"].as_i64() {
            Some(4) => None,
            Some(5) => Some(Code::Cancelled),
            Some(6) => Some(Code::Aborted),
            _ => return Err(Code::Malformed),
        };
        let payload = codec.result.encode(&value["result"].to_string());
        if payload.is_empty() {
            return Err(Code::Malformed);
        }
        let mut frame = self.frame(RpcKind::ActionResult, &action.result_hash, payload)?;
        frame.status = outcome
            .map(|code| RpcStatus::error(code, status_message(code), Some(self.gate.snapshot())));
        Ok(frame)
    }
}
