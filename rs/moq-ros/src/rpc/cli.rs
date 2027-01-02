//! Topic, Service and Action clients require only the robot's catalog and lease.
use super::RpcTransport;
use crate::*;

pub(crate) async fn remote_catalog(
    url: &RelayUrl,
    token: Option<String>,
    token_file: Option<PathBuf>,
    discovered: impl Fn(&CatalogDocument) -> bool,
) -> Result<
    (
        crate::token::RelaySession,
        moq_net::origin::Producer,
        moq_net::origin::Consumer,
        moq_net::broadcast::Consumer,
        CatalogDocument,
        rpc::LeaseSnapshot,
    ),
    CliError,
> {
    let credentials = crate::token::resolve_credentials(token, token_file.as_deref())?;
    let origin = moq_tokio::origin::spawn();
    let subscriber_origin = moq_tokio::origin::spawn();
    let consumer = subscriber_origin.consume();
    let mut client = crate::cli::client_config()
        .init(Default::default())
        .map_err(session_error)?;
    let client_close = client.clone();
    if let Some(credentials) = credentials.clone() {
        client = client.with_credentials(credentials);
    }
    let connection = match client
        .with_publisher(origin.consume().with_hidden(true))
        .with_subscriber(subscriber_origin)
        .connect(Url::parse(url.as_str()).map_err(session_error)?)
        .await
    {
        Ok(connection) => connection,
        Err(error) => {
            client_close.close().await;
            return Err(session_error(error));
        }
    };
    let reloader = match (token_file, credentials) {
        (Some(path), Some(initial)) => {
            crate::token::TokenReloader::spawn(path, connection.tokens(), initial)
        }
        _ => crate::token::TokenReloader::none(),
    };
    let session = crate::token::RelaySession::new(client_close, connection, reloader);
    let fetch = async {
        let broadcast = consumer
            .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
            .await
            .map_err(|error| CliError::Session(format!("ros broadcast request failed: {error}")))?;
        let mut catalog_reader = catalog_snapshots(&broadcast)?;
        let snapshot =
            tokio::time::timeout(std::time::Duration::from_secs(10), catalog_reader.next())
                .await
                .map_err(|_| CliError::Session("timed out waiting for ros/catalog".into()))?
                .map_err(|error| {
                    CliError::Session(format!("ros catalog snapshot failed: {error}"))
                })?
                .ok_or_else(|| CliError::Session("ros/catalog ended before a snapshot".into()))?;
        let mut catalog = decode_remote_catalog(snapshot.value)?;
        // `up` publishes an initial empty catalog before DDS discovery settles.
        // Keep consuming snapshot updates until RPC definitions appear, while
        // retaining the latest document for graphs that genuinely have no RPCs.
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
        while !discovered(&catalog) {
            let remaining = deadline.saturating_duration_since(std::time::Instant::now());
            if remaining.is_zero() {
                break;
            }
            let Ok(snapshot) = tokio::time::timeout(remaining, catalog_reader.next()).await else {
                break;
            };
            let snapshot = snapshot
                .map_err(session_error)?
                .ok_or_else(|| session_error("ros/catalog ended"))?;
            catalog = decode_remote_catalog(snapshot.value)?;
        }
        let mut reader = LeaseReader::new(&broadcast)?;
        let lease = tokio::time::timeout(std::time::Duration::from_secs(10), reader.snapshot())
            .await
            .map_err(|_| CliError::Session("timed out waiting for ros/lease".into()))??
            .value;
        Ok::<_, CliError>((broadcast, catalog, lease))
    }
    .await;
    match fetch {
        Ok((broadcast, catalog, lease)) => {
            Ok((session, origin, consumer, broadcast, catalog, lease))
        }
        Err(error) => {
            session.close().await;
            Err(error)
        }
    }
}

/// Capture the input's fence now. A queued Foxglove write must not adopt a
/// later epoch, even if the previous write waits for a subscriber to appear.
pub(crate) fn publish(
    transport: &rpc::MoqSocketTransport,
    topic: &CatalogTopic,
    lease: &rpc::LeaseSnapshot,
    cdr: Vec<u8>,
) -> Result<impl Future<Output = Result<String, CliError>> + Send + 'static + use<>, CliError> {
    if !topic.publishable || motion_topic(&topic.name, &topic.type_name) {
        return Err(session_error(format!(
            "TopicNotPublishable: {}",
            topic.name
        )));
    }
    let path = rpc::publish_track_path("", &topic.name).map_err(session_error)?;
    let fence = rpc::CausalFence::new(&lease.broadcast_identity, lease.lease_epoch)
        .map_err(session_error)?;
    let frame = rpc::RpcFrame::new(rpc::RpcKind::TopicPublish, &topic.type_hash, fence, cdr)
        .map_err(session_error)?;
    let transport = transport.clone();
    let hash = topic.type_hash.clone();
    Ok(async move {
        let call = transport.dial(&path, frame).map_err(session_error)?;
        let response = call.single().await.map_err(session_error)?;
        let status = response
            .status
            .ok_or_else(|| session_error("missing publication status"))?;
        if status.code != rpc::RpcStatusCode::Ok {
            return Err(session_error(format!(
                "{:?}: {}",
                status.code, status.message
            )));
        }
        if response.kind != rpc::RpcKind::Status || response.type_hash != hash {
            return Err(session_error("invalid publication acknowledgement"));
        }
        Ok(status.message)
    })
}

pub(crate) async fn run_service_list(
    url: RelayUrl,
    token: Option<String>,
    token_file: Option<PathBuf>,
) -> Result<(), CliError> {
    let (session, _origin, _consumer, _broadcast, catalog, _lease) =
        remote_catalog(&url, token, token_file, |c| !c.services.is_empty()).await?;
    let result = serde_json::to_string(&catalog.services)
        .map_err(session_error)
        .map(|text| println!("{text}"));
    session.close().await;
    result
}

pub(crate) async fn run_action_list(
    url: RelayUrl,
    token: Option<String>,
    token_file: Option<PathBuf>,
) -> Result<(), CliError> {
    let (session, _origin, _consumer, _broadcast, catalog, _lease) =
        remote_catalog(&url, token, token_file, |c| !c.actions.is_empty()).await?;
    let result = serde_json::to_string(&catalog.actions)
        .map_err(session_error)
        .map(|text| println!("{text}"));
    session.close().await;
    result
}

pub(crate) async fn run_service_call(
    url: RelayUrl,
    service: String,
    json: Option<String>,
    lease_epoch: Option<u64>,
    token: Option<String>,
    token_file: Option<PathBuf>,
) -> Result<(), CliError> {
    let (session, origin, consumer, _broadcast, catalog, lease) =
        remote_catalog(&url, token, token_file, |c| {
            c.services.iter().any(|s| s.name == service)
        })
        .await?;
    let result = Box::pin(async {
        let definition = catalog
            .services
            .iter()
            .find(|entry| entry.name == service)
            .ok_or_else(|| CliError::Session(format!("unknown service {service}")))?;
        let schema = crate::cli::catalog_type_schema(
            &catalog.types,
            &definition.request_type,
            &definition.request_hash,
        )?;
        let request_json = json.unwrap_or_else(|| "{}".into());
        let payload = schema.encode(&request_json).map_err(|error| {
            CliError::Session(format!("could not encode service request: {error}"))
        })?;
        let fence = rpc::CausalFence::new(
            lease.broadcast_identity.clone(),
            lease_epoch.unwrap_or(lease.lease_epoch),
        )
        .map_err(session_error)?;
        let frame = rpc::RpcFrame::new(
            rpc::RpcKind::ServiceRequest,
            definition.request_hash.clone(),
            fence,
            payload,
        )
        .map_err(session_error)?;
        let path = rpc::service_track_path("", &service).map_err(session_error)?;
        let response = rpc_transport(origin, consumer)?
            .dial(&path, frame)
            .map_err(session_error)?
            .single()
            .await
            .map_err(session_error)?;
        if let Some(status) = response.status {
            return Err(session_error(
                serde_json::to_string(&status).map_err(session_error)?,
            ));
        }
        if response.type_hash != definition.response_hash {
            return Err(session_error("service response RIHS01 mismatch"));
        }
        let schema = crate::cli::catalog_type_schema(
            &catalog.types,
            &definition.response_type,
            &definition.response_hash,
        )?;
        let value = schema.decode(&response.payload).map_err(|error| {
            CliError::Session(format!("could not decode service response: {error}"))
        })?;
        println!("{value}");
        Ok(())
    })
    .await;
    session.close().await;
    result
}

pub(crate) async fn run_action_send_goal(
    url: RelayUrl,
    action: String,
    json: String,
    lease_epoch: Option<u64>,
    token: Option<String>,
    token_file: Option<PathBuf>,
) -> Result<(), CliError> {
    let (session, origin, consumer, _broadcast, catalog, lease) =
        remote_catalog(&url, token, token_file, |c| {
            c.actions.iter().any(|a| a.name == action)
        })
        .await?;
    let result = Box::pin(async {
        let definition = catalog
            .actions
            .iter()
            .find(|entry| entry.name == action)
            .ok_or_else(|| CliError::Session(format!("unknown action {action}")))?;
        let schema = crate::cli::catalog_type_schema(
            &catalog.types,
            &definition.goal_type,
            &definition.goal_hash,
        )?;
        let payload = schema
            .encode(&json)
            .map_err(|error| CliError::Session(format!("could not encode action goal: {error}")))?;
        let fence = rpc::CausalFence::new(
            lease.broadcast_identity.clone(),
            lease_epoch.unwrap_or(lease.lease_epoch),
        )
        .map_err(session_error)?;
        let frame = rpc::RpcFrame::new(
            rpc::RpcKind::ActionGoal,
            definition.goal_hash.clone(),
            fence,
            payload,
        )
        .map_err(session_error)?;
        let path = rpc::action_track_path("", &action).map_err(session_error)?;
        let feedback_schema = crate::cli::catalog_type_schema(
            &catalog.types,
            &definition.feedback_type,
            &definition.feedback_hash,
        )?;
        let result_schema = crate::cli::catalog_type_schema(
            &catalog.types,
            &definition.result_type,
            &definition.result_hash,
        )?;
        let mut call = rpc_transport(origin, consumer)?
            .dial(&path, frame)
            .map_err(session_error)?;
        // Keep the signal registration alive across feedback processing, including
        // the gap between printing a feedback line and reading the next frame.
        let interrupt = tokio::signal::ctrl_c();
        tokio::pin!(interrupt);
        let mut cancelled = false;
        loop {
            tokio::select! {
                biased;
                signal = &mut interrupt => {
                    signal.map_err(session_error)?;
                    if cancelled {
                        return Err(session_error("stopped waiting for cancellation, the goal may still be running"));
                    }
                    call.cancel();
                    cancelled = true;
                    interrupt.set(tokio::signal::ctrl_c());
                }
                response = call.next() => {
                    let Some(frame) = response.map_err(session_error)? else {
                        break;
                    };
                    if frame.kind == rpc::RpcKind::ActionCancel {
                        if let Some(status) = frame.status
                            && status.code != rpc::RpcStatusCode::Ok
                        {
                            eprintln!(
                                "moq-ros: cancellation refused, awaiting goal result: {}",
                                status.message
                            );
                        }
                        continue;
                    }
                    if frame.kind == rpc::RpcKind::Status {
                        return Err(session_error(
                            serde_json::to_string(&frame.status).map_err(session_error)?,
                        ));
                    }
                    let json = match frame.kind {
                        rpc::RpcKind::ActionAccepted if frame.type_hash == definition.result_hash => {
                            continue;
                        }
                        rpc::RpcKind::ActionFeedback if frame.type_hash == definition.feedback_hash => {
                            feedback_schema.decode(&frame.payload)
                        }
                        rpc::RpcKind::ActionResult if frame.type_hash == definition.result_hash => {
                            result_schema.decode(&frame.payload)
                        }
                        _ => return Err(session_error("action response RIHS01 mismatch")),
                    }
                    .map_err(|error| {
                        CliError::Session(format!("could not decode action response: {error}"))
                    })?;
                    println!("{json}");
                    if let Some(status) = frame.status {
                        return Err(session_error(
                            serde_json::to_string(&status).map_err(session_error)?,
                        ));
                    }
                }
            }
        }
        Ok(())
    })
    .await;
    session.close().await;
    result
}
