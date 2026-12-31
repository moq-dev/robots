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
use rustdds::dds::statusevents::{DataReaderStatus, DataWriterStatus, StatusEvented};
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

enum Endpoint {
    Service(CatalogService),
    Action(CatalogAction, ActionResultCodec),
    Topic(CatalogTopic, Mutex<Option<Box<Writer>>>),
}

#[derive(Clone, Default)]
pub(crate) struct Dispatch(Arc<Mutex<BTreeMap<String, Arc<Endpoint>>>>);

impl Dispatch {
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
        *self.0.lock().map_err(session_error)? = next;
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
                .0
                .lock()
                .map_err(|_| RpcError::Closed)?
                .get(&request.path)
                .cloned();
            let call = Call {
                participant: &participant,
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
                    let writer = self.writer(
                        format!("rt{}", t.name),
                        dds_type_name(&t.type_name).ok_or(Code::TypeMismatch)?,
                    )?;
                    wait_match(&writer, deadline)?;
                    *slot = Some(Box::new(writer));
                }
                let writer = slot.as_ref().ok_or(Code::Timeout)?;
                self.write(writer, frame.payload.clone())?;
                if !writer
                    .wait_for_acknowledgments(MAX_DDS_RPC_WAIT)
                    .map_err(dds_error)?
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
        let mut run = || -> Result<Vec<u8>, Code> {
            let answer = response(&mut send.reader, goal_id, Instant::now() + MAX_DDS_RPC_WAIT)?;
            if answer.get(4) != Some(&1) {
                return Err(Code::Rejected);
            }
            if stopped() {
                return Err(Code::Cancelled);
            }
            let accepted = self.frame(RpcKind::ActionAccepted, &action.result_hash, vec![])?;
            self.tx
                .blocking_send(accepted)
                .map_err(|_| Code::Cancelled)?;
            let id = result
                .writer
                .write_with_options(action_uuid_request(&uuid), rustdds::WriteOptions::default())
                .map_err(dds_error)?;
            let deadline = Instant::now() + MAX_DDS_ACTION_WAIT;
            while Instant::now() < deadline {
                if stopped() {
                    return Err(Code::Cancelled);
                }
                if let Some(sample) = feedback.take_next_sample().map_err(dds_error)?
                    && let Some(data) = action_feedback_for_uuid(&sample.into_value(), &uuid)
                {
                    let f = self.frame(RpcKind::ActionFeedback, &action.feedback_hash, data)?;
                    self.tx.blocking_send(f).map_err(|_| Code::Cancelled)?;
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
                // Cancellation is a safety operation. It must remain possible
                // after lease loss, and its writer must outlive delivery.
                let id = cancel
                    .writer
                    .write_with_options(
                        action_cancel_request(&uuid),
                        rustdds::WriteOptions::default(),
                    )
                    .map_err(dds_error)?;
                let reply = response(&mut cancel.reader, id, Instant::now() + MAX_DDS_RPC_WAIT)?;
                if reply.get(4) != Some(&0) {
                    return Err(Code::Rejected);
                }
                return Err(reason);
            }
        };
        let value: serde_json::Value =
            serde_json::from_str(&codec.full.decode(&data)).map_err(dds_error)?;
        match value["status"].as_i64() {
            Some(4) => {}
            Some(5) => return Err(Code::Cancelled),
            Some(6) => return Err(Code::Aborted),
            _ => return Err(Code::Malformed),
        }
        let payload = codec.result.encode(&value["result"].to_string());
        if payload.is_empty() {
            return Err(Code::Malformed);
        }
        self.frame(RpcKind::ActionResult, &action.result_hash, payload)
    }
}
