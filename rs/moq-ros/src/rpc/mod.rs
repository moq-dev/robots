//! Bounded ROS RPC framing and the transport seam used by Services, Actions,
//! and acknowledged topic publication.
//!
//! The framing in this module is deliberately independent of the rendezvous
//! implementation.  The current transport can use a `moq-socket` stream and a
//! future transport can implement [`RpcTransport`] without changing a byte of
//! ROS framing.

use bytes::Bytes;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::future::Future;
use std::pin::Pin;
use std::sync::{Arc, Mutex};

pub const MAX_RPC_FRAME_BYTES: usize = 4 * 1024 * 1024;
pub const MAX_RPC_PATH_BYTES: usize = 4096;
pub const MAX_RPC_ACCEPTED_INCARNATIONS: usize = 1024;
pub const MAX_RPC_CONCURRENCY: usize = 64;
pub const MAX_RPC_FRAMES_PER_CALL: usize = 4096;
const ACTION_CANCEL_MAGIC: &[u8; 8] = b"MCANCL01";
const RPC_RESPONSE_LINGER: std::time::Duration = std::time::Duration::from_secs(5);
const MAGIC: &[u8; 4] = b"MRPC";
const VERSION: u8 = 1;

#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CausalFence {
    pub expected_broadcast_identity: String,
    pub expected_lease_epoch: u64,
}

impl CausalFence {
    pub fn new(identity: impl Into<String>, epoch: u64) -> Result<Self, RpcError> {
        let identity = identity.into();
        if identity.is_empty() || identity.len() > 256 || identity.contains('\0') {
            return Err(RpcError::InvalidFence);
        }
        Ok(Self {
            expected_broadcast_identity: identity,
            expected_lease_epoch: epoch,
        })
    }
}

#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct LeaseSnapshot {
    pub broadcast_identity: String,
    pub lease_epoch: u64,
    pub owner: Option<String>,
    pub estop: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum RpcKind {
    ServiceRequest = 1,
    ServiceResponse = 2,
    ActionGoal = 3,
    ActionAccepted = 4,
    ActionFeedback = 5,
    ActionResult = 6,
    ActionCancel = 7,
    TopicPublish = 8,
    Status = 9,
}

impl RpcKind {
    fn decode(value: u8) -> Result<Self, RpcError> {
        match value {
            1 => Ok(Self::ServiceRequest),
            2 => Ok(Self::ServiceResponse),
            3 => Ok(Self::ActionGoal),
            4 => Ok(Self::ActionAccepted),
            5 => Ok(Self::ActionFeedback),
            6 => Ok(Self::ActionResult),
            7 => Ok(Self::ActionCancel),
            8 => Ok(Self::TopicPublish),
            9 => Ok(Self::Status),
            _ => Err(RpcError::InvalidFrame("unknown frame kind")),
        }
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RpcFrame {
    pub kind: RpcKind,
    pub type_hash: String,
    pub fence: CausalFence,
    pub payload: Vec<u8>,
    pub status: Option<RpcStatus>,
}

#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct RpcStatus {
    pub code: RpcStatusCode,
    pub message: String,
    pub lease: Option<LeaseSnapshot>,
}

impl RpcStatus {
    pub fn ok() -> Self {
        Self {
            code: RpcStatusCode::Ok,
            message: String::new(),
            lease: None,
        }
    }
    pub fn error(
        code: RpcStatusCode,
        message: impl Into<String>,
        lease: Option<LeaseSnapshot>,
    ) -> Self {
        Self {
            code,
            message: message.into(),
            lease,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub enum RpcStatusCode {
    Ok,
    Cancelled,
    UnknownService,
    UnknownAction,
    Timeout,
    Replay,
    MissingFence,
    StaleFence,
    EstopActive,
    LeaseHeld,
    RobotRestarted,
    TopicNotPublishable,
    TypeMismatch,
    Malformed,
}

#[derive(Debug, Clone, Eq, PartialEq)]
pub enum RpcError {
    InvalidPath,
    InvalidFence,
    InvalidHash,
    InvalidFrame(&'static str),
    Truncated,
    TooLarge,
    Replay,
    Busy,
    Closed,
    Transport(String),
}

impl fmt::Display for RpcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidPath => f.write_str("invalid RPC path"),
            Self::InvalidFence => f.write_str("invalid causal fence"),
            Self::InvalidHash => f.write_str("invalid RIHS01 type hash"),
            Self::InvalidFrame(message) => f.write_str(message),
            Self::Truncated => f.write_str("truncated RPC frame"),
            Self::TooLarge => f.write_str("RPC frame exceeds the configured bound"),
            Self::Replay => f.write_str("RPC incarnation was already accepted"),
            Self::Busy => f.write_str("RPC accepted-incarnation set is full"),
            Self::Closed => f.write_str("RPC stream is closed"),
            Self::Transport(message) => f.write_str(message),
        }
    }
}
impl std::error::Error for RpcError {}

fn valid_hash(hash: &str) -> bool {
    hash.len() == 71
        && hash.starts_with("RIHS01_")
        && hash[7..].bytes().all(|b| b.is_ascii_hexdigit())
}
fn put_u16(out: &mut Vec<u8>, value: usize) -> Result<(), RpcError> {
    out.extend_from_slice(
        &u16::try_from(value)
            .map_err(|_| RpcError::TooLarge)?
            .to_be_bytes(),
    );
    Ok(())
}
fn put_u32(out: &mut Vec<u8>, value: usize) -> Result<(), RpcError> {
    out.extend_from_slice(
        &u32::try_from(value)
            .map_err(|_| RpcError::TooLarge)?
            .to_be_bytes(),
    );
    Ok(())
}
fn take<'a>(input: &mut &'a [u8], length: usize) -> Result<&'a [u8], RpcError> {
    if input.len() < length {
        return Err(RpcError::Truncated);
    }
    let (head, tail) = input.split_at(length);
    *input = tail;
    Ok(head)
}
fn take_u16(input: &mut &[u8]) -> Result<usize, RpcError> {
    Ok(u16::from_be_bytes(take(input, 2)?.try_into().unwrap()) as usize)
}
fn take_u32(input: &mut &[u8]) -> Result<usize, RpcError> {
    Ok(u32::from_be_bytes(take(input, 4)?.try_into().unwrap()) as usize)
}

impl RpcFrame {
    pub fn new(
        kind: RpcKind,
        type_hash: impl Into<String>,
        fence: CausalFence,
        payload: Vec<u8>,
    ) -> Result<Self, RpcError> {
        let type_hash = type_hash.into();
        if !valid_hash(&type_hash) {
            return Err(RpcError::InvalidHash);
        }
        if payload.len() > MAX_RPC_FRAME_BYTES {
            return Err(RpcError::TooLarge);
        }
        Ok(Self {
            kind,
            type_hash,
            fence,
            payload,
            status: None,
        })
    }
    pub fn status(kind: RpcKind, fence: CausalFence, status: RpcStatus) -> Self {
        Self::status_with_hash(
            kind,
            "RIHS01_0000000000000000000000000000000000000000000000000000000000000000",
            fence,
            status,
        )
    }
    pub fn status_with_hash(
        kind: RpcKind,
        type_hash: impl Into<String>,
        fence: CausalFence,
        status: RpcStatus,
    ) -> Self {
        Self {
            kind,
            type_hash: type_hash.into(),
            fence,
            payload: Vec::new(),
            status: Some(status),
        }
    }
    pub fn encode(&self) -> Result<Vec<u8>, RpcError> {
        if !valid_hash(&self.type_hash) {
            return Err(RpcError::InvalidHash);
        }
        if self.fence.expected_broadcast_identity.len() > 256
            || self.payload.len() > MAX_RPC_FRAME_BYTES
        {
            return Err(RpcError::TooLarge);
        }
        let mut body = Vec::with_capacity(self.payload.len() + 128);
        body.extend_from_slice(MAGIC);
        body.push(VERSION);
        body.push(self.kind as u8);
        body.push(self.status.is_some() as u8);
        body.push(0);
        put_u16(&mut body, self.type_hash.len())?;
        body.extend_from_slice(self.type_hash.as_bytes());
        put_u16(&mut body, self.fence.expected_broadcast_identity.len())?;
        body.extend_from_slice(self.fence.expected_broadcast_identity.as_bytes());
        body.extend_from_slice(&self.fence.expected_lease_epoch.to_be_bytes());
        put_u32(&mut body, self.payload.len())?;
        body.extend_from_slice(&self.payload);
        let status = serde_json::to_vec(&self.status)
            .map_err(|_| RpcError::InvalidFrame("status encoding failed"))?;
        put_u32(&mut body, status.len())?;
        body.extend_from_slice(&status);
        if body.len() > MAX_RPC_FRAME_BYTES {
            return Err(RpcError::TooLarge);
        }
        let mut output = Vec::with_capacity(body.len() + 4);
        output.extend_from_slice(&(body.len() as u32).to_be_bytes());
        output.extend_from_slice(&body);
        Ok(output)
    }
    pub fn decode(input: &[u8]) -> Result<Self, RpcError> {
        if input.len() < 4 {
            return Err(RpcError::Truncated);
        }
        let length = u32::from_be_bytes(input[..4].try_into().unwrap()) as usize;
        if length > MAX_RPC_FRAME_BYTES || input.len() != length + 4 {
            return Err(RpcError::TooLarge);
        }
        let mut body = &input[4..];
        if take(&mut body, 4)? != MAGIC || take(&mut body, 1)?[0] != VERSION {
            return Err(RpcError::InvalidFrame("unsupported RPC frame"));
        }
        let kind = RpcKind::decode(take(&mut body, 1)?[0])?;
        let has_status = take(&mut body, 1)?[0] != 0;
        let _ = take(&mut body, 1)?;
        let hash_len = take_u16(&mut body)?;
        let hash = String::from_utf8(take(&mut body, hash_len)?.to_vec())
            .map_err(|_| RpcError::InvalidHash)?;
        let identity_len = take_u16(&mut body)?;
        let identity = String::from_utf8(take(&mut body, identity_len)?.to_vec())
            .map_err(|_| RpcError::InvalidFence)?;
        let epoch = u64::from_be_bytes(take(&mut body, 8)?.try_into().unwrap());
        let payload_len = take_u32(&mut body)?;
        let payload = take(&mut body, payload_len)?.to_vec();
        let status_len = take_u32(&mut body)?;
        let status_bytes = take(&mut body, status_len)?;
        if !body.is_empty() {
            return Err(RpcError::InvalidFrame("trailing RPC bytes"));
        }
        let status = if has_status {
            serde_json::from_slice(status_bytes)
                .map_err(|_| RpcError::InvalidFrame("invalid RPC status"))?
        } else {
            None
        };
        Self::new(kind, hash, CausalFence::new(identity, epoch)?, payload).map(|mut frame| {
            frame.status = status;
            frame
        })
    }
}

pub fn escape_path_component(value: &str) -> Result<String, RpcError> {
    if value.is_empty() || value.len() > MAX_RPC_PATH_BYTES || value.contains('\0') {
        return Err(RpcError::InvalidPath);
    }
    let mut out = String::with_capacity(value.len());
    for byte in value.bytes() {
        if byte.is_ascii_alphanumeric() || b"_-".contains(&byte) {
            out.push(byte as char);
        } else {
            out.push_str(&format!("%{byte:02X}"));
        }
    }
    Ok(out)
}
pub fn service_track_path(prefix: &str, service: &str) -> Result<String, RpcError> {
    let path = moq_ros_dds::ros_bridge::service_path(
        prefix.trim_matches('/').as_bytes(),
        service.as_bytes(),
    );
    if path.is_empty() {
        Err(RpcError::InvalidPath)
    } else {
        Ok(path)
    }
}
pub fn action_track_path(prefix: &str, action: &str) -> Result<String, RpcError> {
    let path = moq_ros_dds::ros_bridge::action_path(
        prefix.trim_matches('/').as_bytes(),
        action.as_bytes(),
    );
    if path.is_empty() {
        Err(RpcError::InvalidPath)
    } else {
        Ok(path)
    }
}
pub fn publish_track_path(prefix: &str, topic: &str) -> Result<String, RpcError> {
    let path = moq_ros_dds::ros_bridge::publish_path(
        prefix.trim_matches('/').as_bytes(),
        topic.as_bytes(),
    );
    if path.is_empty() {
        Err(RpcError::InvalidPath)
    } else {
        Ok(path)
    }
}

pub fn action_cancel_payload(dialer: &str, payload: &[u8]) -> Result<Vec<u8>, RpcError> {
    if dialer.is_empty() || dialer.len() > 512 {
        return Err(RpcError::InvalidPath);
    }
    let mut result = Vec::with_capacity(10 + dialer.len() + payload.len());
    result.extend_from_slice(ACTION_CANCEL_MAGIC);
    result.extend_from_slice(&(dialer.len() as u16).to_be_bytes());
    result.extend_from_slice(dialer.as_bytes());
    result.extend_from_slice(payload);
    Ok(result)
}

pub fn action_cancel_target(payload: &[u8]) -> Option<&str> {
    if payload.len() < ACTION_CANCEL_MAGIC.len() + 2
        || &payload[..ACTION_CANCEL_MAGIC.len()] != ACTION_CANCEL_MAGIC
    {
        return None;
    }
    let length = u16::from_be_bytes(payload[8..10].try_into().ok()?) as usize;
    let end = 10usize.checked_add(length)?;
    std::str::from_utf8(payload.get(10..end)?).ok()
}
pub fn server_namespace(path: &str) -> Result<String, RpcError> {
    if path.is_empty()
        || path.len() > MAX_RPC_PATH_BYTES
        || !moq_ros_dds::ros_bridge::check_path(path.as_bytes()).valid
    {
        return Err(RpcError::InvalidPath);
    }
    Ok(format!("{path}/.server"))
}
pub fn client_namespace(path: &str, dialer: &str) -> Result<String, RpcError> {
    if dialer.is_empty() || dialer.len() > 512 || dialer.contains("..") {
        return Err(RpcError::InvalidPath);
    }
    let mut components = dialer.split('/');
    let operator = components.next().unwrap_or_default();
    let nonce = components.next();
    if operator.is_empty()
        || operator.len() > 256
        || nonce.is_some_and(|value| value.is_empty() || value.len() > 128)
        || components.next().is_some()
    {
        return Err(RpcError::InvalidPath);
    }
    Ok(format!("{path}/.client/{dialer}"))
}

#[derive(Clone, Debug, Default)]
pub struct ReplayGuard {
    accepted: BTreeSet<(String, u64)>,
    high_water: BTreeMap<String, u64>,
}
impl ReplayGuard {
    pub fn accept(&mut self, identity: &str, incarnation: u64) -> Result<(), RpcError> {
        let key = (identity.to_owned(), incarnation);
        if self.accepted.contains(&key)
            || self
                .accepted
                .iter()
                .any(|(known, value)| known == identity && *value >= incarnation)
        {
            return Err(RpcError::Replay);
        }
        if !self.high_water.contains_key(identity)
            && self.high_water.len() >= MAX_RPC_ACCEPTED_INCARNATIONS
        {
            let Some((evicted, _)) = self
                .high_water
                .iter()
                .min_by_key(|(_, value)| *value)
                .map(|(identity, value)| (identity.clone(), *value))
            else {
                return Err(RpcError::Busy);
            };
            self.high_water.remove(&evicted);
            self.accepted.retain(|(known, _)| known != &evicted);
        }
        if let Some(previous) = self.high_water.insert(identity.to_owned(), incarnation) {
            self.accepted.remove(&(identity.to_owned(), previous));
        }
        self.accepted.insert(key);
        Ok(())
    }
    pub fn len(&self) -> usize {
        self.accepted.len()
    }
    pub fn is_empty(&self) -> bool {
        self.accepted.is_empty()
    }
}

pub type RpcFuture<'a> = Pin<Box<dyn Future<Output = Result<Vec<RpcFrame>, RpcError>> + Send + 'a>>;
pub trait RpcClient: Send {
    fn send<'a>(&'a mut self, frame: RpcFrame) -> RpcFuture<'a>;
    fn reset(&mut self);
}
pub trait RpcTransport: Send + Sync {
    type Client: RpcClient;
    fn dial(&self, path: &str, dialer: &str, incarnation: u64) -> Result<Self::Client, RpcError>;
}

/// The verified identity attached to a moq-socket callback. A caller is
/// accepted only when its callback is exactly `<path>/.client/<operator>`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RpcDialContext {
    pub server_path: String,
    pub callback_path: String,
    pub dialer: String,
    pub operator_id: String,
    pub incarnation: u64,
}

impl RpcDialContext {
    pub fn new(path: &str, dialer: &str, incarnation: u64) -> Result<Self, RpcError> {
        let server_path = server_namespace(path)?;
        let callback_path = client_namespace(path, dialer)?;
        let operator_component = callback_path
            .strip_prefix(path)
            .and_then(|suffix| suffix.strip_prefix("/.client/"))
            .ok_or(RpcError::InvalidPath)?
            .split('/')
            .next()
            .filter(|value| !value.is_empty())
            .ok_or(RpcError::InvalidPath)?;
        let operator_id = moq_ros_dds::ros_bridge::unescape_topic(operator_component.as_bytes());
        if operator_id.is_empty() {
            return Err(RpcError::InvalidPath);
        }
        if dialer.split('/').next() != Some(operator_component) {
            return Err(RpcError::InvalidPath);
        }
        Ok(Self {
            server_path,
            callback_path,
            dialer: dialer.to_owned(),
            operator_id,
            incarnation,
        })
    }
}

/// A handler invocation as seen by a relay-backed endpoint. The callback path
/// is the trust boundary and is generated by the transport, never by a frame.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RpcRequest {
    pub context: RpcDialContext,
    pub frame: RpcFrame,
}

type ContextRpcHandler = Arc<dyn Fn(RpcRequest) -> Result<Vec<RpcFrame>, RpcError> + Send + Sync>;
pub type RpcResponseSender = tokio::sync::mpsc::Sender<RpcFrame>;
pub type RpcDisconnect = Arc<std::sync::atomic::AtomicBool>;
type ContextRpcStreamHandler =
    dyn Fn(RpcRequest, RpcResponseSender, RpcDisconnect) -> Result<(), RpcError> + Send + Sync;

#[derive(Default)]
struct MoqSocketState {
    handlers: BTreeMap<String, ContextRpcHandler>,
    replay: ReplayGuard,
}

/// Universal `moq-lite-07` transport seam. The deterministic in-process
/// implementation uses the same hidden `.server` and `.client/<dialer>` paths
/// as a relay, so a QUIC-backed implementation can replace it without changing
/// ROS framing or dispatch code.
#[derive(Clone, Default)]
pub struct MoqSocketTransport {
    inner: Arc<Mutex<MoqSocketState>>,
}

impl fmt::Debug for MoqSocketTransport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("MoqSocketTransport").finish_non_exhaustive()
    }
}

impl MoqSocketTransport {
    pub fn register<F>(&self, path: &str, handler: F) -> Result<(), RpcError>
    where
        F: Fn(RpcRequest) -> Result<Vec<RpcFrame>, RpcError> + Send + Sync + 'static,
    {
        let path = server_namespace(path)?;
        self.inner
            .lock()
            .map_err(|_| RpcError::Closed)?
            .handlers
            .insert(path, Arc::new(handler));
        Ok(())
    }

    pub fn callback_path(path: &str, dialer: &str) -> Result<String, RpcError> {
        client_namespace(path, dialer)
    }

    pub fn server_path(path: &str) -> Result<String, RpcError> {
        server_namespace(path)
    }

    pub fn accepted_incarnations(&self) -> Result<usize, RpcError> {
        Ok(self
            .inner
            .lock()
            .map_err(|_| RpcError::Closed)?
            .replay
            .len())
    }
}

pub struct MoqSocketClient {
    context: RpcDialContext,
    handler: ContextRpcHandler,
    closed: bool,
}

impl fmt::Debug for MoqSocketClient {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("MoqSocketClient")
            .field("context", &self.context)
            .field("closed", &self.closed)
            .finish_non_exhaustive()
    }
}

impl MoqSocketClient {
    pub fn context(&self) -> &RpcDialContext {
        &self.context
    }
}

impl RpcClient for MoqSocketClient {
    fn send<'a>(&'a mut self, frame: RpcFrame) -> RpcFuture<'a> {
        Box::pin(async move {
            if self.closed {
                return Err(RpcError::Closed);
            }
            let _ = frame.encode()?;
            (self.handler)(RpcRequest {
                context: self.context.clone(),
                frame,
            })
        })
    }

    fn reset(&mut self) {
        self.closed = true;
    }
}

impl RpcTransport for MoqSocketTransport {
    type Client = MoqSocketClient;

    fn dial(&self, path: &str, dialer: &str, incarnation: u64) -> Result<Self::Client, RpcError> {
        let context = RpcDialContext::new(path, dialer, incarnation)?;
        let mut state = self.inner.lock().map_err(|_| RpcError::Closed)?;
        state.replay.accept(&context.callback_path, incarnation)?;
        let handler = state
            .handlers
            .get(&context.server_path)
            .cloned()
            .ok_or(RpcError::InvalidPath)?;
        Ok(MoqSocketClient {
            context,
            handler,
            closed: false,
        })
    }
}

type ServiceHandler = Arc<dyn Fn(&[u8]) -> Result<Vec<u8>, RpcStatus> + Send + Sync>;
type ActionHandler = Arc<
    dyn Fn(&[u8], Arc<std::sync::atomic::AtomicBool>) -> Result<Vec<Vec<u8>>, RpcStatus>
        + Send
        + Sync,
>;
type TopicHandler = Arc<dyn Fn(&[u8]) -> Result<(), RpcStatus> + Send + Sync>;

/// Bounded robot-side dispatcher shared by service, action, and fenced topic
/// endpoints. The final fence check happens in the transport callback, directly
/// before the user handler is invoked.
#[derive(Clone)]
pub struct RpcServer {
    transport: MoqSocketTransport,
    gate: FenceGate,
    services: Arc<Mutex<BTreeMap<String, ServiceHandler>>>,
    actions: Arc<Mutex<BTreeMap<String, ActionHandler>>>,
    topics: Arc<Mutex<BTreeMap<String, TopicHandler>>>,
    publish_allowlist: PublishAllowlist,
    inflight: Arc<std::sync::atomic::AtomicUsize>,
}

impl fmt::Debug for RpcServer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RpcServer")
            .field("publish_allowlist", &self.publish_allowlist)
            .finish_non_exhaustive()
    }
}

impl RpcServer {
    pub fn new(
        transport: MoqSocketTransport,
        gate: FenceGate,
        publish_allowlist: PublishAllowlist,
    ) -> Self {
        Self {
            transport,
            gate,
            services: Arc::new(Mutex::new(BTreeMap::new())),
            actions: Arc::new(Mutex::new(BTreeMap::new())),
            topics: Arc::new(Mutex::new(BTreeMap::new())),
            publish_allowlist,
            inflight: Arc::new(std::sync::atomic::AtomicUsize::new(0)),
        }
    }

    pub fn gate(&self) -> &FenceGate {
        &self.gate
    }

    pub fn register_service<F>(
        &self,
        service: &str,
        request_hash: &str,
        response_hash: &str,
        handler: F,
    ) -> Result<(), RpcError>
    where
        F: Fn(&[u8]) -> Result<Vec<u8>, RpcStatus> + Send + Sync + 'static,
    {
        let path = service_track_path("", service)?;
        let gate = self.gate.clone();
        let services = self.services.clone();
        let service_name = service.to_owned();
        let request_hash = request_hash.to_owned();
        let response_hash = response_hash.to_owned();
        let inflight = self.inflight.clone();
        services
            .lock()
            .map_err(|_| RpcError::Closed)?
            .insert(service_name.clone(), Arc::new(handler));
        self.transport.register(&path, move |request| {
            let frame = request.frame;
            let fence = Some(&frame.fence);
            if frame.kind != RpcKind::ServiceRequest || frame.type_hash != request_hash {
                return Ok(vec![RpcFrame::status_with_hash(
                    RpcKind::Status,
                    response_hash.clone(),
                    frame.fence,
                    RpcStatus::error(
                        RpcStatusCode::TypeMismatch,
                        "service request hash mismatch",
                        Some(gate.snapshot()),
                    ),
                )]);
            }
            if let Err(rejection) = gate.check(&request.context.operator_id, fence) {
                return Ok(vec![rejection.frame(
                    RpcKind::Status,
                    response_hash.clone(),
                    frame.fence,
                )]);
            }
            let Some(_permit) = RpcPermit::acquire(inflight.clone()) else {
                return Ok(vec![RpcFrame::status_with_hash(
                    RpcKind::Status,
                    response_hash.clone(),
                    frame.fence,
                    RpcStatus::error(
                        RpcStatusCode::Timeout,
                        "RPC concurrency limit",
                        Some(gate.snapshot()),
                    ),
                )]);
            };
            let handler = services
                .lock()
                .map_err(|_| RpcError::Closed)?
                .get(&service_name)
                .cloned()
                .ok_or(RpcError::Closed)?;
            let result = handler(&frame.payload);
            match result {
                Ok(payload) => Ok(vec![RpcFrame::new(
                    RpcKind::ServiceResponse,
                    response_hash.clone(),
                    frame.fence,
                    payload,
                )?]),
                Err(status) => Ok(vec![RpcFrame::status_with_hash(
                    RpcKind::Status,
                    response_hash.clone(),
                    frame.fence,
                    status,
                )]),
            }
        })
    }

    pub fn register_action<F>(
        &self,
        action: &str,
        goal_hash: &str,
        feedback_hash: &str,
        result_hash: &str,
        handler: F,
    ) -> Result<(), RpcError>
    where
        F: Fn(&[u8], Arc<std::sync::atomic::AtomicBool>) -> Result<Vec<Vec<u8>>, RpcStatus>
            + Send
            + Sync
            + 'static,
    {
        let path = action_track_path("", action)?;
        let gate = self.gate.clone();
        let actions = self.actions.clone();
        let action_name = action.to_owned();
        let goal_hash = goal_hash.to_owned();
        let feedback_hash = feedback_hash.to_owned();
        let result_hash = result_hash.to_owned();
        actions
            .lock()
            .map_err(|_| RpcError::Closed)?
            .insert(action_name.clone(), Arc::new(handler));
        self.transport.register(&path, move |request| {
            let frame = request.frame;
            if frame.kind == RpcKind::ActionCancel {
                gate.cancel_actions_for(&request.context.operator_id);
                return Ok(vec![RpcFrame::status_with_hash(
                    RpcKind::Status,
                    result_hash.clone(),
                    frame.fence,
                    RpcStatus::error(
                        RpcStatusCode::Cancelled,
                        "client cancelled",
                        Some(gate.snapshot()),
                    ),
                )]);
            }
            if frame.kind != RpcKind::ActionGoal || frame.type_hash != goal_hash {
                return Ok(vec![RpcFrame::status_with_hash(
                    RpcKind::Status,
                    result_hash.clone(),
                    frame.fence,
                    RpcStatus::error(
                        RpcStatusCode::TypeMismatch,
                        "action goal hash mismatch",
                        Some(gate.snapshot()),
                    ),
                )]);
            }
            let (id, cancelled) = match gate
                .check_and_register_action(&request.context.operator_id, Some(&frame.fence))
            {
                Ok(value) => value,
                Err(rejection) => {
                    return Ok(vec![rejection.frame(
                        RpcKind::Status,
                        result_hash.clone(),
                        frame.fence,
                    )]);
                }
            };
            let handler = actions
                .lock()
                .map_err(|_| RpcError::Closed)?
                .get(&action_name)
                .cloned()
                .ok_or(RpcError::Closed)?;
            let mut output = vec![RpcFrame::new(
                RpcKind::ActionAccepted,
                result_hash.clone(),
                frame.fence.clone(),
                Vec::new(),
            )?];
            match handler(&frame.payload, cancelled) {
                Ok(feedback_and_result) => {
                    let mut values = feedback_and_result.into_iter();
                    if let Some(result) = values.next() {
                        for feedback in values {
                            output.push(RpcFrame::new(
                                RpcKind::ActionFeedback,
                                feedback_hash.clone(),
                                frame.fence.clone(),
                                feedback,
                            )?);
                        }
                        output.push(RpcFrame::new(
                            RpcKind::ActionResult,
                            result_hash.clone(),
                            frame.fence,
                            result,
                        )?);
                    }
                }
                Err(status) => output.push(RpcFrame::status_with_hash(
                    RpcKind::Status,
                    result_hash.clone(),
                    frame.fence,
                    status,
                )),
            }
            gate.finish_action(id);
            Ok(output)
        })
    }

    pub fn register_topic<F>(
        &self,
        topic: &str,
        type_hash: &str,
        handler: F,
    ) -> Result<(), RpcError>
    where
        F: Fn(&[u8]) -> Result<(), RpcStatus> + Send + Sync + 'static,
    {
        let path = publish_track_path("", topic)?;
        let gate = self.gate.clone();
        let topics = self.topics.clone();
        let topic_name = topic.to_owned();
        let type_hash = type_hash.to_owned();
        topics
            .lock()
            .map_err(|_| RpcError::Closed)?
            .insert(topic_name.clone(), Arc::new(handler));
        let allowlist = self.publish_allowlist.clone();
        self.transport.register(&path, move |request| {
            let frame = request.frame;
            if !allowlist.allows(&topic_name) {
                return Ok(vec![RpcFrame::status_with_hash(
                    RpcKind::Status,
                    type_hash.clone(),
                    frame.fence,
                    RpcStatus::error(
                        RpcStatusCode::TopicNotPublishable,
                        "topic is not publishable",
                        Some(gate.snapshot()),
                    ),
                )]);
            }
            if frame.kind != RpcKind::TopicPublish || frame.type_hash != type_hash {
                return Ok(vec![RpcFrame::status_with_hash(
                    RpcKind::Status,
                    type_hash.clone(),
                    frame.fence,
                    RpcStatus::error(
                        RpcStatusCode::TypeMismatch,
                        "topic type hash mismatch",
                        Some(gate.snapshot()),
                    ),
                )]);
            }
            if let Err(rejection) = gate.check(&request.context.operator_id, Some(&frame.fence)) {
                return Ok(vec![rejection.frame(
                    RpcKind::Status,
                    type_hash.clone(),
                    frame.fence,
                )]);
            }
            let handler = topics
                .lock()
                .map_err(|_| RpcError::Closed)?
                .get(&topic_name)
                .cloned()
                .ok_or(RpcError::Closed)?;
            match handler(&frame.payload) {
                Ok(()) => Ok(vec![RpcFrame::status_with_hash(
                    RpcKind::Status,
                    type_hash.clone(),
                    frame.fence,
                    RpcStatus::ok(),
                )]),
                Err(status) => Ok(vec![RpcFrame::status_with_hash(
                    RpcKind::Status,
                    type_hash.clone(),
                    frame.fence,
                    status,
                )]),
            }
        })
    }
}

struct RpcPermit(Arc<std::sync::atomic::AtomicUsize>);

impl RpcPermit {
    fn acquire(counter: Arc<std::sync::atomic::AtomicUsize>) -> Option<Self> {
        let mut current = counter.load(std::sync::atomic::Ordering::Acquire);
        loop {
            if current >= MAX_RPC_CONCURRENCY {
                return None;
            }
            match counter.compare_exchange_weak(
                current,
                current + 1,
                std::sync::atomic::Ordering::AcqRel,
                std::sync::atomic::Ordering::Acquire,
            ) {
                Ok(_) => return Some(Self(counter)),
                Err(next) => current = next,
            }
        }
    }
}

impl Drop for RpcPermit {
    fn drop(&mut self) {
        self.0.fetch_sub(1, std::sync::atomic::Ordering::AcqRel);
    }
}

/// Client-side Service request.  The fence is mandatory by construction.
#[derive(Clone, Debug)]
pub struct ServiceRequest {
    pub service: String,
    pub request_hash: String,
    pub fence: CausalFence,
    pub cdr: Vec<u8>,
}
impl ServiceRequest {
    pub fn frame(&self) -> Result<RpcFrame, RpcError> {
        RpcFrame::new(
            RpcKind::ServiceRequest,
            self.request_hash.clone(),
            self.fence.clone(),
            self.cdr.clone(),
        )
    }
}

/// A bounded action stream.  The transport returns an accepted frame, zero or
/// more feedback frames, and one terminal result or status frame.
#[derive(Clone, Debug)]
pub struct ActionGoal {
    pub action: String,
    pub goal_hash: String,
    pub fence: CausalFence,
    pub cdr: Vec<u8>,
}
impl ActionGoal {
    pub fn frame(&self) -> Result<RpcFrame, RpcError> {
        RpcFrame::new(
            RpcKind::ActionGoal,
            self.goal_hash.clone(),
            self.fence.clone(),
            self.cdr.clone(),
        )
    }
}

#[derive(Clone, Debug)]
pub struct TopicPublishRequest {
    pub topic: String,
    pub type_hash: String,
    pub fence: CausalFence,
    pub cdr: Vec<u8>,
}
impl TopicPublishRequest {
    pub fn frame(&self) -> Result<RpcFrame, RpcError> {
        RpcFrame::new(
            RpcKind::TopicPublish,
            self.type_hash.clone(),
            self.fence.clone(),
            self.cdr.clone(),
        )
    }
}

/// Perform one bounded Service request and map a remote status into a typed
/// error. Callers provide the verified dialer id and a 64-bit incarnation for
/// replay protection.
pub async fn call_service<T: RpcTransport>(
    transport: &T,
    request: ServiceRequest,
    dialer: &str,
    incarnation: u64,
) -> Result<RpcFrame, RpcError> {
    let path = service_track_path("", &request.service)?;
    let mut client = transport.dial(&path, dialer, incarnation)?;
    let mut responses = client.send(request.frame()?).await?;
    let response = responses.pop().ok_or(RpcError::Closed)?;
    if let Some(status) = &response.status
        && status.code != RpcStatusCode::Ok
    {
        return Err(RpcError::Transport(status.message.clone()));
    }
    Ok(response)
}

/// Send an Action goal and return the complete bounded stream. Feedback frames
/// retain their order and the terminal result is required by the reducer.
pub async fn send_action<T: RpcTransport>(
    transport: &T,
    goal: ActionGoal,
    dialer: &str,
    incarnation: u64,
) -> Result<Vec<RpcFrame>, RpcError> {
    let path = action_track_path("", &goal.action)?;
    let mut client = transport.dial(&path, dialer, incarnation)?;
    let frames = client.send(goal.frame()?).await?;
    if frames.is_empty() {
        return Err(RpcError::Closed);
    }
    if frames.iter().any(|frame| {
        frame
            .status
            .as_ref()
            .is_some_and(|status| status.code != RpcStatusCode::Ok)
    }) {
        return Err(RpcError::Transport("remote Action failed".into()));
    }
    Ok(frames)
}

pub async fn publish_topic<T: RpcTransport>(
    transport: &T,
    request: TopicPublishRequest,
    dialer: &str,
    incarnation: u64,
) -> Result<RpcStatus, RpcError> {
    let path = publish_track_path("", &request.topic)?;
    let mut client = transport.dial(&path, dialer, incarnation)?;
    let response = client
        .send(request.frame()?)
        .await?
        .pop()
        .ok_or(RpcError::Closed)?;
    response.status.ok_or(RpcError::InvalidFrame(
        "topic publish did not return a status",
    ))
}

fn socket_track_info() -> moq_net::track::Info {
    moq_net::track::Info::default()
        .with_timescale(moq_net::Timescale::MICRO)
        .with_compression(moq_net::track::Compression::Deflate)
}

fn is_rpc_track_path(path: &str) -> bool {
    let ros = path
        .strip_prefix(".ros/")
        .or_else(|| path.split_once("/.ros/").map(|(_, suffix)| suffix));
    ros.is_some_and(|suffix| {
        suffix.starts_with("srv/") || suffix.starts_with("act/") || suffix.starts_with("pub/")
    })
}

const SOCKET_INCARNATION_MAGIC: &[u8; 8] = b"MRPCINC1";

fn encode_socket_payload(incarnation: u64, frame: RpcFrame) -> Result<Bytes, RpcError> {
    let encoded = frame.encode()?;
    let mut payload = Vec::with_capacity(16 + encoded.len());
    payload.extend_from_slice(SOCKET_INCARNATION_MAGIC);
    payload.extend_from_slice(&incarnation.to_be_bytes());
    payload.extend_from_slice(&encoded);
    if payload.len() > MAX_RPC_FRAME_BYTES + 16 {
        return Err(RpcError::TooLarge);
    }
    Ok(Bytes::from(payload))
}

fn decode_socket_payload(payload: &[u8]) -> Result<(u64, RpcFrame), RpcError> {
    if payload.len() < SOCKET_INCARNATION_MAGIC.len() + 8
        || &payload[..SOCKET_INCARNATION_MAGIC.len()] != SOCKET_INCARNATION_MAGIC
    {
        return Err(RpcError::InvalidFrame("missing moq-socket incarnation"));
    }
    let offset = SOCKET_INCARNATION_MAGIC.len();
    let incarnation = u64::from_be_bytes(
        payload[offset..offset + 8]
            .try_into()
            .map_err(|_| RpcError::Truncated)?,
    );
    Ok((incarnation, RpcFrame::decode(&payload[offset + 8..])?))
}

async fn read_socket_frames(track: moq_net::track::Consumer) -> Result<Vec<RpcFrame>, RpcError> {
    Ok(read_socket_frames_with_incarnation(track)
        .await?
        .into_iter()
        .map(|(_, frame)| frame)
        .collect())
}

async fn read_socket_frames_with_incarnation(
    track: moq_net::track::Consumer,
) -> Result<Vec<(u64, RpcFrame)>, RpcError> {
    let subscription = track
        .subscribe(moq_net::track::Subscription::default())
        .await
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let mut ordered = subscription.ordered();
    let mut frames = Vec::new();
    while let Some(mut group) = ordered
        .next_group()
        .await
        .map_err(|error| RpcError::Transport(error.to_string()))?
    {
        while let Some(frame) = group
            .read_frame()
            .await
            .map_err(|error| RpcError::Transport(error.to_string()))?
        {
            let value = decode_socket_payload(&frame.payload)
                .or_else(|_| RpcFrame::decode(&frame.payload).map(|frame| (0, frame)))?;
            frames.push(value);
            if frames.len() >= MAX_RPC_FRAMES_PER_CALL {
                return Err(RpcError::TooLarge);
            }
        }
    }
    Ok(frames)
}

async fn read_socket_first_frame_with_incarnation(
    track: moq_net::track::Consumer,
) -> Result<(u64, RpcFrame), RpcError> {
    let subscription = track
        .subscribe(moq_net::track::Subscription::default())
        .await
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let mut ordered = subscription.ordered();
    let Some(mut group) = ordered
        .next_group()
        .await
        .map_err(|error| RpcError::Transport(error.to_string()))?
    else {
        return Err(RpcError::Closed);
    };
    let Some(frame) = group
        .read_frame()
        .await
        .map_err(|error| RpcError::Transport(error.to_string()))?
    else {
        return Err(RpcError::Closed);
    };
    decode_socket_payload(&frame.payload)
        .or_else(|_| RpcFrame::decode(&frame.payload).map(|frame| (0, frame)))
}

/// One relay-backed moq-socket call. The request lives on the hidden client
/// callback and the server publishes its response beneath the same callback.
/// This is a reliable framed stream and preserves the callback identity
/// required by [`RpcDialContext`].
pub async fn relay_call(
    origin: &moq_net::origin::Producer,
    consumer: &moq_net::origin::Consumer,
    path: &str,
    dialer: &str,
    incarnation: u64,
    frame: RpcFrame,
) -> Result<Vec<RpcFrame>, RpcError> {
    let context = RpcDialContext::new(path, dialer, incarnation)?;
    let callback = origin
        .route(
            context.callback_path.clone(),
            moq_net::origin::RouteOptions::default(),
        )
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let mut request = callback
        .broadcast()
        .create_track("request", socket_track_info())
        .ok_or(RpcError::Busy)?;
    callback
        .announce()
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let encoded = encode_socket_payload(incarnation, frame)?;
    request
        .write_frame(moq_net::frame::Frame::new(
            moq_net::Timestamp::from_micros(0)
                .map_err(|error| RpcError::Transport(error.to_string()))?,
            encoded,
        ))
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let _ = request
        .finish()
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let response_path = format!("{}/.server", context.callback_path);
    let mut following = consumer
        .follow(response_path, None)
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let response = tokio::time::timeout(std::time::Duration::from_secs(15), following.available())
        .await
        .map_err(|_| RpcError::Transport("RPC response timed out".into()))?
        .map_err(|error| RpcError::Transport(error.to_string()))?
        .ok_or(RpcError::Closed)?;
    read_socket_frames(
        response
            .track("response")
            .map_err(|error| RpcError::Transport(error.to_string()))?,
    )
    .await
}

/// Variant of [`relay_call`] that invokes a callback for each response frame
/// as soon as it is read. The callback runs in the relay task and must stay
/// bounded. This is used by the Action CLI so feedback is visible while a
/// goal is running instead of being buffered until route teardown.
pub async fn relay_call_stream<F>(
    origin: &moq_net::origin::Producer,
    consumer: &moq_net::origin::Consumer,
    path: &str,
    dialer: &str,
    incarnation: u64,
    frame: RpcFrame,
    mut callback: F,
) -> Result<(), RpcError>
where
    F: FnMut(RpcFrame) -> Result<(), RpcError>,
{
    let context = RpcDialContext::new(path, dialer, incarnation)?;
    let callback_route = origin
        .route(
            context.callback_path.clone(),
            moq_net::origin::RouteOptions::default(),
        )
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let mut request = callback_route
        .broadcast()
        .create_track("request", socket_track_info())
        .ok_or(RpcError::Busy)?;
    callback_route
        .announce()
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    request
        .write_frame(moq_net::frame::Frame::new(
            moq_net::Timestamp::from_micros(0)
                .map_err(|error| RpcError::Transport(error.to_string()))?,
            encode_socket_payload(incarnation, frame)?,
        ))
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let _ = request
        .finish()
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let response_path = format!("{}/.server", context.callback_path);
    let mut following = consumer
        .follow(response_path, None)
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let response = tokio::time::timeout(std::time::Duration::from_secs(15), following.available())
        .await
        .map_err(|_| RpcError::Transport("RPC response timed out".into()))?
        .map_err(|error| RpcError::Transport(error.to_string()))?
        .ok_or(RpcError::Closed)?;
    let subscription = response
        .track("response")
        .map_err(|error| RpcError::Transport(error.to_string()))?
        .subscribe(moq_net::track::Subscription::default())
        .await
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let mut ordered = subscription.ordered();
    while let Some(mut group) = ordered
        .next_group()
        .await
        .map_err(|error| RpcError::Transport(error.to_string()))?
    {
        while let Some(frame) = group
            .read_frame()
            .await
            .map_err(|error| RpcError::Transport(error.to_string()))?
        {
            let (_, response) = decode_socket_payload(&frame.payload)
                .or_else(|_| RpcFrame::decode(&frame.payload).map(|frame| (0, frame)))?;
            callback(response)?;
        }
    }
    Ok(())
}

/// Serve hidden client callback routes. The callback path is parsed and
/// checked before any frame is decoded, so an operator id can never be taken
/// from hostile payload data.
pub async fn serve_moq_socket<F>(
    origin: moq_net::origin::Producer,
    consumer: moq_net::origin::Consumer,
    handler: Arc<F>,
) -> Result<(), RpcError>
where
    F: Fn(RpcRequest) -> Result<Vec<RpcFrame>, RpcError> + Send + Sync + 'static,
{
    let stream_handler: Arc<ContextRpcStreamHandler> = Arc::new(
        move |request: RpcRequest, sender: RpcResponseSender, _disconnected| {
            for frame in handler(request)? {
                sender.blocking_send(frame).map_err(|_| RpcError::Closed)?;
            }
            Ok(())
        },
    );
    serve_moq_socket_stream(origin, consumer, stream_handler).await
}

/// Serve callback routes while allowing a handler to publish response frames
/// incrementally. The handler runs in a blocking worker because DDS callbacks
/// are synchronous, while the response stream remains asynchronous and
/// bounded by the channel capacity.
pub async fn serve_moq_socket_stream(
    origin: moq_net::origin::Producer,
    consumer: moq_net::origin::Consumer,
    handler: Arc<ContextRpcStreamHandler>,
) -> Result<(), RpcError> {
    let mut announced = consumer.clone().with_hidden(true).announced();
    let replay = Arc::new(Mutex::new(ReplayGuard::default()));
    let permits = Arc::new(tokio::sync::Semaphore::new(MAX_RPC_CONCURRENCY));
    loop {
        let Some(event) = announced.next().await else {
            return Ok(());
        };
        let callback = match event {
            moq_net::announce::Event::Present(announce) => announce.prefix.to_string(),
            _ => continue,
        };
        let Some((path, dialer)) = callback.rsplit_once("/.client/") else {
            continue;
        };
        if path.is_empty() || dialer.is_empty() || !is_rpc_track_path(path) {
            continue;
        }
        let path = path.to_owned();
        let dialer = dialer.to_owned();
        let replay = replay.clone();
        let origin = origin.clone();
        let consumer = consumer.clone();
        let handler = handler.clone();
        let permits = permits.clone();
        tokio::spawn(async move {
            let Ok(_permit) = permits.acquire_owned().await else {
                return;
            };
            let _ = serve_one_moq_socket_callback(
                &origin, &consumer, callback, &path, &dialer, &handler, replay,
            )
            .await;
        });
    }
}

async fn serve_one_moq_socket_callback(
    origin: &moq_net::origin::Producer,
    consumer: &moq_net::origin::Consumer,
    callback: String,
    path: &str,
    dialer: &str,
    handler: &Arc<ContextRpcStreamHandler>,
    replay: Arc<Mutex<ReplayGuard>>,
) -> Result<(), RpcError> {
    let callback_consumer = tokio::time::timeout(
        std::time::Duration::from_secs(15),
        consumer.request(callback.clone(), None),
    )
    .await
    .map_err(|_| RpcError::Transport("RPC request timed out".into()))?
    .map_err(|error| RpcError::Transport(error.to_string()))?;
    let request_track = callback_consumer
        .track("request")
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let (incarnation, frame) = tokio::time::timeout(
        std::time::Duration::from_secs(15),
        read_socket_first_frame_with_incarnation(request_track),
    )
    .await
    .map_err(|_| RpcError::Transport("RPC request timed out".into()))??;
    if replay
        .lock()
        .map_err(|_| RpcError::Closed)?
        .accept(&callback, incarnation)
        .is_err()
    {
        return Err(RpcError::Replay);
    }
    let context = RpcDialContext::new(path, dialer, incarnation)?;
    let route = origin
        .route(
            format!("{callback}/.server"),
            moq_net::origin::RouteOptions::default(),
        )
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let track = route
        .broadcast()
        .create_track("response", socket_track_info())
        .ok_or(RpcError::Busy)?;
    route
        .announce()
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let (sender, mut receiver) = tokio::sync::mpsc::channel(64);
    let disconnected = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let monitor_disconnected = disconnected.clone();
    let monitor_consumer = consumer.clone().with_hidden(true);
    let monitor_callback = callback.clone();
    let monitor = tokio::spawn(async move {
        let mut announced = monitor_consumer.announced();
        while let Some(event) = announced.next().await {
            if let moq_net::announce::Event::Absent(announce) = event
                && announce.prefix.to_string() == monitor_callback
            {
                monitor_disconnected.store(true, std::sync::atomic::Ordering::Release);
                break;
            }
        }
    });
    let worker = tokio::task::spawn_blocking({
        let handler = handler.clone();
        let disconnected = disconnected.clone();
        move || handler(RpcRequest { context, frame }, sender, disconnected)
    });
    let Some(first) = receiver.recv().await else {
        return Err(RpcError::Closed);
    };
    let mut group = track
        .append_group(moq_net::frame::Frame::new(
            moq_net::Timestamp::from_micros(0)
                .map_err(|error| RpcError::Transport(error.to_string()))?,
            Bytes::from(first.encode()?),
        ))
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    while let Some(response) = receiver.recv().await {
        let encoded = Bytes::from(response.encode()?);
        group
            .write_frame(moq_net::frame::Frame::new(
                moq_net::Timestamp::from_micros(0)
                    .map_err(|error| RpcError::Transport(error.to_string()))?,
                encoded,
            ))
            .map_err(|error| RpcError::Transport(error.to_string()))?;
    }
    worker.await.map_err(|_| RpcError::Closed)??;
    monitor.abort();
    group
        .finish()
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    let _ = track
        .finish()
        .map_err(|error| RpcError::Transport(error.to_string()))?;
    // Keep the route alive briefly after the reliable group is finished.  A
    // relay may deliver the announcement and the first response on separate
    // event-loop turns, and dropping the route immediately retracts it before
    // a slow client can subscribe.
    tokio::time::sleep(RPC_RESPONSE_LINGER).await;
    Ok(())
}

/// Lazily materialized proxy metadata for `moq-ros join`. No remote endpoint
/// is opened until a local DDS client asks for one. Catalog entries are kept
/// by name and every request obtains a fresh fence from the latest lease.
#[derive(Clone, Debug, Default)]
pub struct LazyProxyCatalog {
    prefix: String,
    lease: Option<LeaseSnapshot>,
    services: BTreeMap<String, moq_ros_dds::CatalogService>,
    actions: BTreeMap<String, moq_ros_dds::CatalogAction>,
}

impl LazyProxyCatalog {
    pub fn new(prefix: impl Into<String>) -> Result<Self, RpcError> {
        let prefix = prefix.into();
        if !prefix.starts_with('/') || prefix.contains("..") || prefix.len() > MAX_RPC_PATH_BYTES {
            return Err(RpcError::InvalidPath);
        }
        Ok(Self {
            prefix,
            ..Self::default()
        })
    }

    pub fn update_lease(&mut self, lease: LeaseSnapshot) {
        self.lease = Some(lease);
    }

    pub fn update_catalog(&mut self, catalog: &moq_ros_dds::CatalogDocument) {
        self.services = catalog
            .services
            .iter()
            .cloned()
            .map(|service| (service.name.clone(), service))
            .collect();
        self.actions = catalog
            .actions
            .iter()
            .cloned()
            .map(|action| (action.name.clone(), action))
            .collect();
    }

    pub fn service(&self, name: &str) -> Option<&moq_ros_dds::CatalogService> {
        self.services.get(name)
    }

    pub fn action(&self, name: &str) -> Option<&moq_ros_dds::CatalogAction> {
        self.actions.get(name)
    }

    pub fn services(&self) -> impl Iterator<Item = &moq_ros_dds::CatalogService> {
        self.services.values()
    }

    pub fn actions(&self) -> impl Iterator<Item = &moq_ros_dds::CatalogAction> {
        self.actions.values()
    }

    pub fn local_service_name(&self, remote: &str) -> Option<String> {
        local_proxy_name(&self.prefix, remote)
    }

    pub fn local_action_name(&self, remote: &str) -> Option<String> {
        local_proxy_name(&self.prefix, remote)
    }

    pub fn fence(&self) -> Option<CausalFence> {
        self.lease.as_ref().and_then(|lease| {
            CausalFence::new(lease.broadcast_identity.clone(), lease.lease_epoch).ok()
        })
    }
}

fn local_proxy_name(prefix: &str, remote: &str) -> Option<String> {
    if !remote.starts_with('/') || remote.contains("..") || remote.len() > MAX_RPC_PATH_BYTES {
        return None;
    }
    let prefix = prefix.trim_end_matches('/');
    let value = if prefix.is_empty() || prefix == "/" {
        remote.to_owned()
    } else {
        format!("{prefix}{remote}")
    };
    (value.starts_with('/') && value.len() <= MAX_RPC_PATH_BYTES).then_some(value)
}

/// Robot-side atomic gate shared by all RPC handlers.  Callers should invoke
/// [`FenceGate::check`] immediately before dispatching into DDS.
#[derive(Clone, Debug)]
pub struct FenceGate {
    state: Arc<Mutex<GateState>>,
}
#[derive(Clone, Debug)]
struct GateState {
    snapshot: LeaseSnapshot,
    active_actions: BTreeMap<u64, (String, String, Arc<std::sync::atomic::AtomicBool>)>,
    next_action: u64,
}
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FenceRejection {
    pub code: RpcStatusCode,
    pub lease: LeaseSnapshot,
}

impl FenceRejection {
    pub fn status(&self) -> RpcStatus {
        RpcStatus::error(
            self.code,
            status_message(self.code),
            Some(self.lease.clone()),
        )
    }

    pub fn frame(&self, kind: RpcKind, hash: impl Into<String>, fence: CausalFence) -> RpcFrame {
        RpcFrame::status_with_hash(kind, hash, fence, self.status())
    }
}

fn status_message(code: RpcStatusCode) -> &'static str {
    match code {
        RpcStatusCode::Ok => "ok",
        RpcStatusCode::Cancelled => "cancelled",
        RpcStatusCode::UnknownService => "unknown service",
        RpcStatusCode::UnknownAction => "unknown action",
        RpcStatusCode::Timeout => "RPC timed out",
        RpcStatusCode::Replay => "replayed dial",
        RpcStatusCode::MissingFence => "causal fence is required",
        RpcStatusCode::StaleFence => "causal lease epoch is stale",
        RpcStatusCode::EstopActive => "emergency stop is active",
        RpcStatusCode::LeaseHeld => "lease is held by another operator",
        RpcStatusCode::RobotRestarted => "robot broadcast identity changed",
        RpcStatusCode::TopicNotPublishable => "topic is not publishable",
        RpcStatusCode::TypeMismatch => "ROS type hash does not match",
        RpcStatusCode::Malformed => "malformed RPC frame",
    }
}
fn fence_check(
    snapshot: &LeaseSnapshot,
    dialer: &str,
    fence: Option<&CausalFence>,
) -> Result<(), FenceRejection> {
    let Some(fence) = fence else {
        return Err(FenceRejection {
            code: RpcStatusCode::MissingFence,
            lease: snapshot.clone(),
        });
    };
    if snapshot.estop {
        return Err(FenceRejection {
            code: RpcStatusCode::EstopActive,
            lease: snapshot.clone(),
        });
    }
    let operator = verified_operator(dialer);
    let operator_hash = operator_hash(&operator).to_string();
    if snapshot
        .owner
        .as_deref()
        .is_some_and(|owner| owner != operator && owner != operator_hash)
    {
        return Err(FenceRejection {
            code: RpcStatusCode::LeaseHeld,
            lease: snapshot.clone(),
        });
    }
    if snapshot.broadcast_identity != fence.expected_broadcast_identity {
        return Err(FenceRejection {
            code: RpcStatusCode::RobotRestarted,
            lease: snapshot.clone(),
        });
    }
    if snapshot.lease_epoch != fence.expected_lease_epoch {
        return Err(FenceRejection {
            code: RpcStatusCode::StaleFence,
            lease: snapshot.clone(),
        });
    }
    Ok(())
}

fn operator_hash(operator: &str) -> u64 {
    let mut hash = 1469598103934665603u64;
    for byte in operator.bytes() {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(1099511628211);
    }
    hash.max(1)
}

fn verified_operator(dialer: &str) -> String {
    dialer.to_owned()
}
impl FenceGate {
    pub fn new(snapshot: LeaseSnapshot) -> Self {
        Self {
            state: Arc::new(Mutex::new(GateState {
                snapshot,
                active_actions: BTreeMap::new(),
                next_action: 1,
            })),
        }
    }
    pub fn snapshot(&self) -> LeaseSnapshot {
        self.state.lock().expect("fence gate lock").snapshot.clone()
    }
    pub fn update(&self, snapshot: LeaseSnapshot) {
        let mut state = self.state.lock().expect("fence gate lock");
        let takeover = state.snapshot.owner != snapshot.owner && snapshot.owner.is_some();
        let estop_latched = !state.snapshot.estop && snapshot.estop;
        state.snapshot = snapshot.clone();
        if estop_latched {
            for (_, _, cancelled) in state.active_actions.values() {
                cancelled.store(true, std::sync::atomic::Ordering::Release);
            }
        } else if takeover {
            for (owner, _, cancelled) in state.active_actions.values() {
                if !snapshot
                    .owner
                    .as_deref()
                    .is_some_and(|value| owner_matches(value, &verified_operator(owner)))
                {
                    cancelled.store(true, std::sync::atomic::Ordering::Release);
                }
            }
        }
    }
    pub fn check(&self, dialer: &str, fence: Option<&CausalFence>) -> Result<(), FenceRejection> {
        let state = self.state.lock().expect("fence gate lock");
        fence_check(&state.snapshot, dialer, fence)
    }
    pub fn check_and_register_action(
        &self,
        dialer: &str,
        fence: Option<&CausalFence>,
    ) -> Result<(u64, Arc<std::sync::atomic::AtomicBool>), FenceRejection> {
        self.check_and_register_action_for(dialer, dialer, fence)
    }

    pub fn check_and_register_action_for(
        &self,
        operator: &str,
        action_dialer: &str,
        fence: Option<&CausalFence>,
    ) -> Result<(u64, Arc<std::sync::atomic::AtomicBool>), FenceRejection> {
        let mut state = self.state.lock().expect("fence gate lock");
        let snapshot = state.snapshot.clone();
        fence_check(&snapshot, operator, fence)?;
        if state.active_actions.len() >= MAX_RPC_ACCEPTED_INCARNATIONS {
            return Err(FenceRejection {
                code: RpcStatusCode::Timeout,
                lease: snapshot,
            });
        }
        let id = state.next_action;
        state.next_action = state.next_action.saturating_add(1);
        let cancelled = Arc::new(std::sync::atomic::AtomicBool::new(false));
        state.active_actions.insert(
            id,
            (
                operator.to_owned(),
                action_dialer.to_owned(),
                cancelled.clone(),
            ),
        );
        Ok((id, cancelled))
    }
    pub fn finish_action(&self, id: u64) {
        if let Ok(mut state) = self.state.lock() {
            state.active_actions.remove(&id);
        }
    }

    /// Atomically consume cancellation notifications raised by a lease update.
    /// The bridge uses these ids to send `_action/cancel_goal` to DDS.
    pub fn take_cancelled(&self) -> Vec<u64> {
        let Ok(state) = self.state.lock() else {
            return Vec::new();
        };
        state
            .active_actions
            .iter()
            .filter_map(|(id, (_, _, cancelled))| {
                cancelled
                    .swap(false, std::sync::atomic::Ordering::AcqRel)
                    .then_some(*id)
            })
            .collect()
    }

    pub fn cancel_actions_for(&self, dialer: &str) {
        let operator = dialer;
        if let Ok(state) = self.state.lock() {
            for (owner, _, cancelled) in state.active_actions.values() {
                if owner_matches(owner, operator) {
                    cancelled.store(true, std::sync::atomic::Ordering::Release);
                }
            }
        }
    }

    pub fn cancel_action_for_dialer(&self, dialer: &str) {
        if let Ok(state) = self.state.lock() {
            for (_, action_dialer, cancelled) in state.active_actions.values() {
                if action_dialer == dialer {
                    cancelled.store(true, std::sync::atomic::Ordering::Release);
                }
            }
        }
    }
}

fn owner_matches(owner: &str, operator: &str) -> bool {
    owner == operator || owner == operator_hash(operator).to_string()
}

pub mod client {
    pub use super::{
        ActionGoal, CausalFence, RpcClient, RpcDialContext, RpcError, RpcFrame, RpcHashes, RpcKind,
        RpcStatus, RpcStatusCode, ServiceRequest, TopicPublishRequest, call_service, publish_topic,
        send_action,
    };
}
pub mod server {
    pub use super::{
        FenceGate, FenceRejection, LeaseSnapshot, MoqSocketTransport, RpcError, RpcFrame, RpcKind,
        RpcRequest, RpcServer, RpcStatus, RpcStatusCode,
    };
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RpcSessionMode {
    Service,
    Action,
    Publish,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RpcHashes {
    pub request: String,
    pub response: String,
    pub feedback: String,
    pub result: String,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum RpcSessionState {
    Open,
    ServiceRequest,
    ActionAccepted,
    ActionTerminal,
    Closed,
}

/// Reducer for reliable framed streams.  It rejects extra service requests,
/// feedback after a terminal action result, and all frames after half-close.
#[derive(Clone, Debug)]
pub struct RpcSession {
    mode: RpcSessionMode,
    state: RpcSessionState,
    fence: CausalFence,
    hashes: RpcHashes,
}
impl RpcSession {
    pub fn new(
        mode: RpcSessionMode,
        type_hash: impl Into<String>,
        fence: CausalFence,
    ) -> Result<Self, RpcError> {
        let type_hash = type_hash.into();
        Self::new_with_hashes(
            mode,
            RpcHashes {
                request: type_hash.clone(),
                response: type_hash.clone(),
                feedback: type_hash.clone(),
                result: type_hash,
            },
            fence,
        )
    }
    pub fn new_with_hashes(
        mode: RpcSessionMode,
        hashes: RpcHashes,
        fence: CausalFence,
    ) -> Result<Self, RpcError> {
        if !valid_hash(&hashes.request)
            || !valid_hash(&hashes.response)
            || !valid_hash(&hashes.feedback)
            || !valid_hash(&hashes.result)
        {
            return Err(RpcError::InvalidHash);
        }
        Ok(Self {
            mode,
            state: RpcSessionState::Open,
            fence,
            hashes,
        })
    }
    pub fn receive(&mut self, frame: &RpcFrame) -> Result<(), RpcError> {
        let expected_hash = match frame.kind {
            RpcKind::ServiceRequest
            | RpcKind::ActionGoal
            | RpcKind::ActionCancel
            | RpcKind::TopicPublish => &self.hashes.request,
            RpcKind::ServiceResponse | RpcKind::ActionAccepted | RpcKind::Status => {
                &self.hashes.response
            }
            RpcKind::ActionFeedback => &self.hashes.feedback,
            RpcKind::ActionResult => &self.hashes.result,
        };
        if frame.fence != self.fence || &frame.type_hash != expected_hash {
            return Err(RpcError::InvalidFrame("RPC fence or type hash changed"));
        }
        match (self.mode, self.state, frame.kind) {
            (RpcSessionMode::Service, RpcSessionState::Open, RpcKind::ServiceRequest)
            | (RpcSessionMode::Publish, RpcSessionState::Open, RpcKind::TopicPublish) => {
                self.state = RpcSessionState::ServiceRequest
            }
            (RpcSessionMode::Action, RpcSessionState::Open, RpcKind::ActionGoal) => {
                self.state = RpcSessionState::ActionAccepted
            }
            (RpcSessionMode::Action, RpcSessionState::ActionAccepted, RpcKind::ActionFeedback) => {}
            (RpcSessionMode::Action, RpcSessionState::ActionAccepted, RpcKind::ActionResult) => {
                self.state = RpcSessionState::ActionTerminal
            }
            (RpcSessionMode::Action, RpcSessionState::ActionAccepted, RpcKind::ActionCancel) => {
                self.state = RpcSessionState::ActionTerminal
            }
            _ => return Err(RpcError::InvalidFrame("invalid RPC stream sequence")),
        }
        Ok(())
    }
    pub fn response(&mut self, payload: Vec<u8>) -> Result<RpcFrame, RpcError> {
        if !matches!(self.state, RpcSessionState::ServiceRequest) {
            return Err(RpcError::InvalidFrame(
                "service response before request or twice",
            ));
        }
        self.state = RpcSessionState::Closed;
        if self.mode == RpcSessionMode::Publish {
            Ok(RpcFrame::status_with_hash(
                RpcKind::Status,
                self.hashes.response.clone(),
                self.fence.clone(),
                RpcStatus::ok(),
            ))
        } else {
            RpcFrame::new(
                RpcKind::ServiceResponse,
                self.hashes.response.clone(),
                self.fence.clone(),
                payload,
            )
        }
    }
    pub fn accepted(&mut self) -> Result<RpcFrame, RpcError> {
        if self.mode != RpcSessionMode::Action || self.state != RpcSessionState::ActionAccepted {
            return Err(RpcError::InvalidFrame("action goal was not accepted"));
        }
        RpcFrame::new(
            RpcKind::ActionAccepted,
            self.hashes.response.clone(),
            self.fence.clone(),
            Vec::new(),
        )
    }
    pub fn feedback(&self, payload: Vec<u8>) -> Result<RpcFrame, RpcError> {
        if self.mode != RpcSessionMode::Action || self.state != RpcSessionState::ActionAccepted {
            return Err(RpcError::InvalidFrame(
                "action feedback after terminal result",
            ));
        }
        RpcFrame::new(
            RpcKind::ActionFeedback,
            self.hashes.feedback.clone(),
            self.fence.clone(),
            payload,
        )
    }
    pub fn result(&mut self, payload: Vec<u8>) -> Result<RpcFrame, RpcError> {
        if self.mode != RpcSessionMode::Action || self.state != RpcSessionState::ActionAccepted {
            return Err(RpcError::InvalidFrame("action result before goal or twice"));
        }
        self.state = RpcSessionState::Closed;
        RpcFrame::new(
            RpcKind::ActionResult,
            self.hashes.result.clone(),
            self.fence.clone(),
            payload,
        )
    }
    pub fn cancel(&mut self) -> Result<RpcFrame, RpcError> {
        if self.mode != RpcSessionMode::Action
            || !matches!(self.state, RpcSessionState::ActionAccepted)
        {
            return Err(RpcError::InvalidFrame("action is not in flight"));
        }
        self.state = RpcSessionState::Closed;
        Ok(RpcFrame::status_with_hash(
            RpcKind::ActionCancel,
            self.hashes.request.clone(),
            self.fence.clone(),
            RpcStatus::error(RpcStatusCode::Cancelled, "client cancelled", None),
        ))
    }
    pub fn half_close(&mut self) {
        self.state = RpcSessionState::Closed;
    }
    pub fn is_closed(&self) -> bool {
        self.state == RpcSessionState::Closed
    }
}

#[derive(Clone, Default)]
pub struct InMemoryTransport {
    inner: Arc<Mutex<InMemoryState>>,
}
type RpcHandler = Arc<dyn Fn(RpcFrame) -> Result<Vec<RpcFrame>, RpcError> + Send + Sync>;
#[derive(Default)]
struct InMemoryState {
    handlers: BTreeMap<String, RpcHandler>,
    replay: ReplayGuard,
}
impl fmt::Debug for InMemoryTransport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("InMemoryTransport").finish_non_exhaustive()
    }
}
impl InMemoryTransport {
    pub fn register<F>(&self, path: impl Into<String>, handler: F) -> Result<(), RpcError>
    where
        F: Fn(RpcFrame) -> Result<Vec<RpcFrame>, RpcError> + Send + Sync + 'static,
    {
        let path = path.into();
        if path.len() > MAX_RPC_PATH_BYTES
            || !path.starts_with(".ros/") && !path.contains("/.ros/")
            || !moq_ros_dds::ros_bridge::check_path(path.as_bytes()).valid
        {
            return Err(RpcError::InvalidPath);
        }
        self.inner
            .lock()
            .map_err(|_| RpcError::Closed)?
            .handlers
            .insert(path, Arc::new(handler));
        Ok(())
    }
}
pub struct InMemoryClient {
    handler: RpcHandler,
    closed: bool,
}
impl fmt::Debug for InMemoryClient {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("InMemoryClient")
            .field("closed", &self.closed)
            .finish_non_exhaustive()
    }
}
impl RpcClient for InMemoryClient {
    fn send<'a>(&'a mut self, frame: RpcFrame) -> RpcFuture<'a> {
        Box::pin(async move {
            if self.closed {
                return Err(RpcError::Closed);
            }
            (self.handler)(frame)
        })
    }
    fn reset(&mut self) {
        self.closed = true;
    }
}
impl RpcTransport for InMemoryTransport {
    type Client = InMemoryClient;
    fn dial(&self, path: &str, dialer: &str, incarnation: u64) -> Result<Self::Client, RpcError> {
        let mut state = self.inner.lock().map_err(|_| RpcError::Closed)?;
        state.replay.accept(dialer, incarnation)?;
        let handler = state
            .handlers
            .get(path)
            .cloned()
            .ok_or(RpcError::InvalidPath)?;
        Ok(InMemoryClient {
            handler,
            closed: false,
        })
    }
}

#[derive(Clone, Debug, Default)]
pub struct PublishAllowlist {
    topics: BTreeSet<String>,
}
impl PublishAllowlist {
    pub fn new<I, S>(topics: I) -> Self
    where
        I: IntoIterator<Item = S>,
        S: Into<String>,
    {
        Self {
            topics: topics.into_iter().map(Into::into).collect(),
        }
    }
    pub fn allows(&self, topic: &str) -> bool {
        self.topics.contains(topic)
    }
    pub fn topics(&self) -> impl Iterator<Item = &str> {
        self.topics.iter().map(String::as_str)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const HASH: &str = "RIHS01_0000000000000000000000000000000000000000000000000000000000000000";
    fn fence() -> CausalFence {
        CausalFence::new("broadcast-a", 7).unwrap()
    }
    #[test]
    fn framed_round_trip_preserves_fence_and_payload() {
        let frame = RpcFrame::new(RpcKind::ServiceRequest, HASH, fence(), vec![1, 2, 3]).unwrap();
        assert_eq!(RpcFrame::decode(&frame.encode().unwrap()).unwrap(), frame);
    }
    #[test]
    fn replay_guard_rejects_duplicate_and_stale_incarnation() {
        let mut guard = ReplayGuard::default();
        guard.accept("dialer", 1).unwrap();
        assert_eq!(guard.accept("dialer", 1), Err(RpcError::Replay));
        assert_eq!(guard.accept("dialer", 0), Err(RpcError::Replay));
        guard.accept("dialer", 2).unwrap();
    }
    #[test]
    fn paths_escape_peer_names() {
        let path = service_track_path("", "/foo/bar").unwrap();
        assert_eq!(path, ".ros/srv/%2Ffoo%2Fbar");
        assert!(server_namespace(&path).is_ok());
        let transport = InMemoryTransport::default();
        assert!(transport.register(path, |_| Ok(Vec::new())).is_ok());
    }

    #[test]
    fn moq_socket_context_derives_identity_from_callback_path() {
        let path = service_track_path("", "/reset").unwrap();
        let context = RpcDialContext::new(&path, "operator-a", 9).unwrap();
        assert_eq!(context.server_path, format!("{path}/.server"));
        assert_eq!(context.callback_path, format!("{path}/.client/operator-a"));
        assert_eq!(context.operator_id, "operator-a");
    }

    #[test]
    fn callback_identity_keeps_escaped_slashes_in_operator_id() {
        let path = service_track_path("", "/reset").unwrap();
        let dialer = "team%2Falice/nonce";
        let context = RpcDialContext::new(&path, dialer, 9).unwrap();
        assert_eq!(context.operator_id, "team/alice");
    }

    #[test]
    fn fence_gate_preserves_slashes_in_operator_identity() {
        let gate = FenceGate::new(LeaseSnapshot {
            broadcast_identity: "b".into(),
            lease_epoch: 1,
            owner: Some("team/alice".into()),
            estop: false,
        });
        let fence = CausalFence::new("b", 1).unwrap();
        assert!(gate.check("team/alice", Some(&fence)).is_ok());
        assert_eq!(
            gate.check("alice/guest", Some(&fence)).unwrap_err().code,
            RpcStatusCode::LeaseHeld
        );
        let (_, cancelled) = gate
            .check_and_register_action("team/alice", Some(&fence))
            .unwrap();
        gate.cancel_actions_for("alice/guest");
        assert!(!cancelled.load(std::sync::atomic::Ordering::Acquire));
        gate.cancel_actions_for("team/alice");
        assert!(cancelled.load(std::sync::atomic::Ordering::Acquire));
    }

    #[tokio::test]
    async fn moq_socket_rejects_replayed_incarnation_and_exposes_verified_dialer() {
        let transport = MoqSocketTransport::default();
        let path = service_track_path("", "/reset").unwrap();
        let seen = Arc::new(Mutex::new(String::new()));
        let copy = seen.clone();
        transport
            .register(&path, move |request| {
                *copy.lock().unwrap() = request.context.operator_id.clone();
                Ok(Vec::new())
            })
            .unwrap();
        let mut client = transport.dial(&path, "operator-a", 1).unwrap();
        let frame = RpcFrame::new(RpcKind::ServiceRequest, HASH, fence(), vec![]).unwrap();
        client.send(frame).await.unwrap();
        assert_eq!(&*seen.lock().unwrap(), "operator-a");
        assert!(matches!(
            transport.dial(&path, "operator-a", 1),
            Err(RpcError::Replay)
        ));
    }

    #[test]
    fn fence_rejection_carries_fresh_lease_snapshot() {
        let gate = FenceGate::new(LeaseSnapshot {
            broadcast_identity: "new".into(),
            lease_epoch: 4,
            owner: Some("other".into()),
            estop: false,
        });
        let fence = CausalFence::new("old", 3).unwrap();
        let rejection = gate.check("operator-a", Some(&fence)).unwrap_err();
        assert_eq!(rejection.code, RpcStatusCode::LeaseHeld);
        assert_eq!(rejection.lease.lease_epoch, 4);
        assert_eq!(rejection.status().lease, Some(rejection.lease));
    }

    #[tokio::test]
    async fn rpc_server_dispatches_service_and_fenced_publish() {
        let transport = MoqSocketTransport::default();
        let gate = FenceGate::new(LeaseSnapshot {
            broadcast_identity: "broadcast-a".into(),
            lease_epoch: 7,
            owner: None,
            estop: false,
        });
        let server = RpcServer::new(transport.clone(), gate, PublishAllowlist::new(["/status"]));
        server
            .register_service("/reset", HASH, HASH, |payload| Ok(payload.to_vec()))
            .unwrap();
        server.register_topic("/status", HASH, |_| Ok(())).unwrap();
        let fence = fence();
        let mut client = transport
            .dial(&service_track_path("", "/reset").unwrap(), "operator-a", 1)
            .unwrap();
        let response = client
            .send(RpcFrame::new(RpcKind::ServiceRequest, HASH, fence.clone(), vec![3, 4]).unwrap())
            .await
            .unwrap();
        assert_eq!(response[0].kind, RpcKind::ServiceResponse);
        assert_eq!(response[0].payload, vec![3, 4]);
        let mut denied = transport
            .dial(&publish_track_path("", "/status").unwrap(), "operator-a", 2)
            .unwrap();
        let response = denied
            .send(RpcFrame::new(RpcKind::TopicPublish, HASH, fence, vec![1]).unwrap())
            .await
            .unwrap();
        assert_eq!(response[0].status.as_ref().unwrap().code, RpcStatusCode::Ok);
    }

    #[tokio::test]
    async fn rpc_server_returns_typed_fence_and_allowlist_errors() {
        let transport = MoqSocketTransport::default();
        let gate = FenceGate::new(LeaseSnapshot {
            broadcast_identity: "broadcast-a".into(),
            lease_epoch: 7,
            owner: None,
            estop: true,
        });
        let server = RpcServer::new(transport.clone(), gate, PublishAllowlist::default());
        server.register_topic("/cmd", HASH, |_| Ok(())).unwrap();
        let mut client = transport
            .dial(&publish_track_path("", "/cmd").unwrap(), "operator-a", 1)
            .unwrap();
        let response = client
            .send(RpcFrame::new(RpcKind::TopicPublish, HASH, fence(), vec![1]).unwrap())
            .await
            .unwrap();
        assert_eq!(
            response[0].status.as_ref().unwrap().code,
            RpcStatusCode::TopicNotPublishable
        );
        assert!(
            response[0]
                .status
                .as_ref()
                .unwrap()
                .lease
                .as_ref()
                .unwrap()
                .estop
        );
    }

    #[test]
    fn lazy_proxy_catalog_keeps_remote_names_and_refreshes_fence() {
        let mut proxy = LazyProxyCatalog::new("/remote").unwrap();
        let catalog = moq_ros_dds::CatalogDocument {
            version: 1,
            types: Vec::new(),
            topics: Vec::new(),
            services: vec![moq_ros_dds::CatalogService {
                name: "/reset".into(),
                request_type: "std_srvs/srv/Empty_Request".into(),
                response_type: "std_srvs/srv/Empty_Response".into(),
                request_hash: HASH.into(),
                response_hash: HASH.into(),
            }],
            actions: Vec::new(),
            cameras: Vec::new(),
            qos_profiles: Vec::new(),
        };
        proxy.update_catalog(&catalog);
        proxy.update_lease(LeaseSnapshot {
            broadcast_identity: "b".into(),
            lease_epoch: 3,
            owner: None,
            estop: false,
        });
        assert!(proxy.service("/reset").is_some());
        assert_eq!(
            proxy.local_service_name("/reset"),
            Some("/remote/reset".into())
        );
        assert_eq!(proxy.fence().unwrap().expected_lease_epoch, 3);
    }

    #[tokio::test]
    async fn action_cancellation_is_latched_by_estop_and_takeover() {
        let transport = MoqSocketTransport::default();
        let gate = FenceGate::new(LeaseSnapshot {
            broadcast_identity: "broadcast-a".into(),
            lease_epoch: 7,
            owner: None,
            estop: false,
        });
        let server = RpcServer::new(transport.clone(), gate.clone(), PublishAllowlist::default());
        let gate_for_handler = gate.clone();
        server
            .register_action("/spin", HASH, HASH, HASH, move |_, cancelled| {
                gate_for_handler.update(LeaseSnapshot {
                    broadcast_identity: "broadcast-a".into(),
                    lease_epoch: 7,
                    owner: Some("operator-b".into()),
                    estop: false,
                });
                assert!(cancelled.load(std::sync::atomic::Ordering::Acquire));
                Ok(vec![vec![1]])
            })
            .unwrap();
        let mut client = transport
            .dial(&action_track_path("", "/spin").unwrap(), "operator-a", 1)
            .unwrap();
        let result = client
            .send(RpcFrame::new(RpcKind::ActionGoal, HASH, fence(), vec![]).unwrap())
            .await
            .unwrap();
        assert_eq!(result[0].kind, RpcKind::ActionAccepted);
        assert!(gate.take_cancelled().is_empty());
    }
}
