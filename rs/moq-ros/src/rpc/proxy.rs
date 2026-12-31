//! DDS servers for remote Services and Actions. Open a socket only on demand.
use super::{
    RpcTransport, action_payload_with_uuid, codec::*, dds_action_type_name, dds_service_type_name,
};
use crate::*;
use moq_ros_dds::rpc::{Reader as RpcReader, RpcCdr, Writer as RpcWriter};

type Lease = Arc<std::sync::Mutex<Option<rpc::LeaseSnapshot>>>;

struct Proxy<T> {
    definition: T,
    task: tokio::task::JoinHandle<Result<(), CliError>>,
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
    services: BTreeMap<String, Proxy<moq_ros_dds::CatalogService>>,
    actions: BTreeMap<String, Proxy<moq_ros_dds::CatalogAction>>,
}

impl Proxies {
    pub(crate) fn new(
        participant: rustdds::DomainParticipant,
        transport: rpc::MoqSocketTransport,
        prefix: String,
    ) -> Self {
        Self {
            participant,
            transport,
            prefix,
            lease: Default::default(),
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
            let task = tokio::spawn(forward_local_service_proxy(
                self.participant.clone(),
                self.transport.clone(),
                self.prefix.clone(),
                service.clone(),
                self.lease.clone(),
            ));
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
            let codec = action_result_codec(&catalog.types, action)?;
            let default_payload = action_result_default_payload(&catalog.types, action, &codec)?;
            let task = tokio::spawn(forward_local_action_proxy(
                self.participant.clone(),
                self.transport.clone(),
                self.prefix.clone(),
                action.clone(),
                ActionResultSpec {
                    codec,
                    default_payload,
                },
                self.lease.clone(),
            ));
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

impl LocalActionProxy {
    fn status(&self, uuid: &[u8; 16], status: u8) -> Result<(), CliError> {
        // action_msgs/GoalStatusArray containing one GoalInfo and status.
        let mut payload = vec![0, 1, 0, 0, 1, 0, 0, 0];
        payload.extend_from_slice(uuid);
        payload.extend_from_slice(&[0; 8]);
        payload.push(status);
        self.status_writer
            .write(payload, None)
            .map_err(session_error)
    }
}

fn action_accepted_response() -> Vec<u8> {
    vec![0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
}

fn action_rejected_response() -> Vec<u8> {
    vec![0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
}

fn action_cancel_response(uuid: Option<&[u8; 16]>) -> Vec<u8> {
    let Some(uuid) = uuid else {
        return vec![0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    };
    let mut response = vec![0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0];
    response.extend_from_slice(uuid);
    response.extend_from_slice(&[0; 8]);
    response
}

fn action_result_response(payload: &[u8], codec: &ActionResultCodec, status: i8) -> Vec<u8> {
    let value = if payload.len() >= 4 {
        let decoded = codec.result.decode(payload);
        serde_json::from_str::<serde_json::Value>(&decoded)
            .unwrap_or_else(|_| serde_json::Value::Object(serde_json::Map::new()))
    } else {
        serde_json::Value::Object(serde_json::Map::new())
    };
    let response = serde_json::json!({"status": status, "result": value});
    codec.full.encode(&response.to_string())
}

async fn forward_local_action_proxy(
    participant: rustdds::DomainParticipant,
    transport: rpc::MoqSocketTransport,
    prefix: String,
    definition: moq_ros_dds::CatalogAction,
    result_spec: ActionResultSpec,
    lease: Lease,
) -> Result<(), CliError> {
    let local = local_topic_name(&prefix, &definition.name)
        .ok_or_else(|| CliError::Session("remote action has an invalid local name".into()))?;
    let mut proxy = create_action_proxy(&participant, &definition, &local)?;
    loop {
        while let Some(sample) = proxy
            .send_goal_reader
            .take_next_sample()
            .map_err(session_error)?
        {
            let goal_request_identity = sample.sample_info().sample_identity();
            let request = sample.into_value();
            if request.len() < 20 {
                continue;
            }
            let mut uuid = [0u8; 16];
            uuid.copy_from_slice(&request[4..20]);
            let mut goal_payload = Vec::with_capacity(request.len() - 16);
            goal_payload.extend_from_slice(&request[..4]);
            goal_payload.extend_from_slice(&request[20..]);
            let Some(current_lease) = lease.lock().ok().and_then(|value| value.clone()) else {
                continue;
            };
            let fence =
                rpc::CausalFence::new(current_lease.broadcast_identity, current_lease.lease_epoch)
                    .map_err(session_error)?;
            let frame = rpc::RpcFrame::new(
                rpc::RpcKind::ActionGoal,
                definition.goal_hash.clone(),
                fence,
                goal_payload,
            )
            .map_err(session_error)?;
            let path = rpc::action_track_path("", &definition.name).map_err(session_error)?;
            let mut call = transport.dial(&path, frame).map_err(session_error)?;
            let mut accepted = false;
            let mut result = None;
            let mut poll = tokio::time::interval(std::time::Duration::from_millis(2));
            loop {
                tokio::select! {
                    response = call.next() => {
                        let frame = match response {
                            Ok(Some(frame)) => frame,
                            Ok(None) => break,
                            Err(error) => {
                                eprintln!("moq-ros: joined action failed: {error}");
                                break;
                            }
                        };
                        match frame.kind {
                            rpc::RpcKind::ActionAccepted if frame.type_hash == definition.result_hash => {
                                accepted = true;
                                proxy.status(&uuid, 2)?;
                                proxy.send_goal_writer.write_with_options(
                                    action_accepted_response(),
                                    rustdds::WriteOptionsBuilder::new().related_sample_identity(goal_request_identity).build(),
                                ).map_err(session_error)?;
                            }
                            rpc::RpcKind::ActionFeedback if accepted && frame.type_hash == definition.feedback_hash => {
                                let feedback = action_payload_with_uuid(&frame.payload, &uuid).map_err(session_error)?;
                                proxy.feedback_writer.write(feedback, None).map_err(session_error)?;
                            }
                            rpc::RpcKind::ActionResult if accepted && frame.type_hash == definition.result_hash => {
                                result = Some((frame.payload, 4));
                            }
                            rpc::RpcKind::Status if frame.status.is_some_and(|s| s.code == rpc::RpcStatusCode::Cancelled) => {
                                result = Some((result_spec.default_payload.clone(), 5));
                            }
                            _ => break,
                        }
                    }
                    _ = poll.tick() => {
                        while let Some(cancel) = proxy.cancel_reader.take_next_sample().map_err(session_error)? {
                            let identity = cancel.sample_info().sample_identity();
                            let data = cancel.into_value();
                            let matches = data.get(4..20).is_some_and(|target| target == uuid || target == [0;16]);
                            if matches { call.cancel(); }
                            proxy.cancel_writer.write_with_options(
                                action_cancel_response(matches.then_some(&uuid)),
                                rustdds::WriteOptionsBuilder::new().related_sample_identity(identity).build(),
                            ).map_err(session_error)?;
                        }
                    }
                }
            }
            if !accepted {
                proxy
                    .send_goal_writer
                    .write_with_options(
                        action_rejected_response(),
                        rustdds::WriteOptionsBuilder::new()
                            .related_sample_identity(goal_request_identity)
                            .build(),
                    )
                    .map_err(session_error)?;
                continue;
            }
            let (payload, status) =
                result.unwrap_or_else(|| (result_spec.default_payload.clone(), 6));
            proxy.status(&uuid, status as u8)?;
            let deadline = Instant::now() + MAX_DDS_RPC_WAIT;
            while Instant::now() < deadline {
                if let Some(request) = proxy
                    .get_result_reader
                    .take_next_sample()
                    .map_err(session_error)?
                {
                    let identity = request.sample_info().sample_identity();
                    if request.into_value().get(4..20) != Some(&uuid[..]) {
                        continue;
                    }
                    proxy
                        .get_result_writer
                        .write_with_options(
                            action_result_response(&payload, &result_spec.codec, status),
                            rustdds::WriteOptionsBuilder::new()
                                .related_sample_identity(identity)
                                .build(),
                        )
                        .map_err(session_error)?;
                    break;
                }
                poll.tick().await;
            }
        }
        while let Some(sample) = proxy
            .cancel_reader
            .take_next_sample()
            .map_err(session_error)?
        {
            proxy
                .cancel_writer
                .write_with_options(
                    action_cancel_response(None),
                    rustdds::WriteOptionsBuilder::new()
                        .related_sample_identity(sample.sample_info().sample_identity())
                        .build(),
                )
                .map_err(session_error)?;
        }
        tokio::time::sleep(std::time::Duration::from_millis(2)).await;
    }
}

async fn forward_local_service_proxy(
    participant: rustdds::DomainParticipant,
    transport: rpc::MoqSocketTransport,
    prefix: String,
    definition: moq_ros_dds::CatalogService,
    lease: Lease,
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
    let mut reader = subscriber
        .create_datareader_no_key::<Vec<u8>, RpcCdr>(&request_topic, Some(qos.clone()))
        .map_err(session_error)?;
    let writer = publisher
        .create_datawriter_no_key::<Vec<u8>, RpcCdr>(&response_topic, Some(qos))
        .map_err(session_error)?;
    loop {
        while let Some(sample) = reader.take_next_sample().map_err(session_error)? {
            let request_identity = sample.sample_info().sample_identity();
            let payload = sample.into_value();
            let Some(lease) = lease.lock().ok().and_then(|value| value.clone()) else {
                continue;
            };
            let fence = rpc::CausalFence::new(lease.broadcast_identity, lease.lease_epoch)
                .map_err(session_error)?;
            let frame = rpc::RpcFrame::new(
                rpc::RpcKind::ServiceRequest,
                definition.request_hash.clone(),
                fence,
                payload,
            )
            .map_err(session_error)?;
            let path = rpc::service_track_path("", &definition.name).map_err(session_error)?;
            let response = match transport
                .dial(&path, frame)
                .map_err(session_error)?
                .single()
                .await
            {
                Ok(frame)
                    if frame.kind == rpc::RpcKind::ServiceResponse
                        && frame.type_hash == definition.response_hash =>
                {
                    frame
                }
                Ok(_) => continue,
                Err(error) => {
                    eprintln!("moq-ros: service proxy call failed: {error}");
                    continue;
                }
            };
            writer
                .write_with_options(
                    response.payload,
                    rustdds::WriteOptionsBuilder::new()
                        .related_sample_identity(request_identity)
                        .build(),
                )
                .map_err(session_error)?;
        }
        tokio::time::sleep(std::time::Duration::from_millis(2)).await;
    }
}

#[cfg(test)]
pub(super) mod test {
    use super::*;
    use moq_ros_rattle::CompiledSchema;
    // A ROS-compatible node in a second participant. Observe each cancellation
    // by UUID on the actual DDS CancelGoal request reader before answering it.
    pub(in crate::rpc) async fn accept_and_check_cancellation(
        node: &rustdds::DomainParticipant,
        action: &moq_ros_dds::CatalogAction,
    ) -> RpcWriter {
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
        for i in 0..4 {
            let (reply, goal) = receive(&mut proxy.send_goal_reader).await;
            assert_eq!(goal[20], i);
            let uuid: [u8; 16] = goal[4..20].try_into().unwrap();
            assert_ne!(uuid, [0; 16]);
            proxy
                .send_goal_writer
                .write_with_options(action_accepted_response(), reply)
                .unwrap();
            let (reply, cancel) = receive(&mut proxy.cancel_reader).await;
            assert_eq!(cancel[4..20], uuid);
            assert_eq!(&cancel[20..], &[0; 8]);
            proxy
                .cancel_writer
                .write_with_options(action_cancel_response(Some(&uuid)), reply)
                .unwrap();
        }
        // Keep the responder online until the client receives the last reply.
        proxy.cancel_writer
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
        let payload = codec.result.encode("{\"value\":7}");
        let response = action_result_response(&payload, &codec, 4);
        assert_eq!(
            codec.full.decode(&response),
            "{\"status\":4,\"result\":{\"value\":7}}"
        );
    }
}
