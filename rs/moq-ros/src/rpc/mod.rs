//! Bounded ROS RPC framing and the transport seam used by Services, Actions,
//! and acknowledged topic publication.
//!
//! The framing in this module is deliberately independent of the rendezvous
//! implementation.  The current transport can use a `moq-socket` stream and a
//! future transport can implement [`RpcTransport`] without changing a byte of
//! ROS framing.

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::future::Future;
use std::pin::Pin;
use std::sync::{Arc, Mutex};

pub const MAX_RPC_FRAME_BYTES: usize = 4 * 1024 * 1024;
pub const MAX_RPC_PATH_BYTES: usize = 4096;
pub const MAX_RPC_ACCEPTED_INCARNATIONS: usize = 1024;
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
        prefix.trim_end_matches('/').as_bytes(),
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
        prefix.trim_end_matches('/').as_bytes(),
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
        prefix.trim_end_matches('/').as_bytes(),
        topic.as_bytes(),
    );
    if path.is_empty() {
        Err(RpcError::InvalidPath)
    } else {
        Ok(path)
    }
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
    if dialer.is_empty() || dialer.len() > 256 || dialer.contains('/') || dialer.contains("..") {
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
            return Err(RpcError::Busy);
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

/// Robot-side atomic gate shared by all RPC handlers.  Callers should invoke
/// [`FenceGate::check`] immediately before dispatching into DDS.
#[derive(Clone, Debug)]
pub struct FenceGate {
    state: Arc<Mutex<GateState>>,
}
#[derive(Clone, Debug)]
struct GateState {
    snapshot: LeaseSnapshot,
    active_actions: BTreeMap<u64, (String, Arc<std::sync::atomic::AtomicBool>)>,
    next_action: u64,
}
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FenceRejection {
    pub code: RpcStatusCode,
    pub lease: LeaseSnapshot,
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
    if snapshot
        .owner
        .as_deref()
        .is_some_and(|owner| owner != dialer)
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
            for (_, cancelled) in state.active_actions.values() {
                cancelled.store(true, std::sync::atomic::Ordering::Release);
            }
        } else if takeover {
            for (owner, cancelled) in state.active_actions.values() {
                if snapshot.owner.as_deref() != Some(owner) {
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
        let mut state = self.state.lock().expect("fence gate lock");
        let snapshot = state.snapshot.clone();
        fence_check(&snapshot, dialer, fence)?;
        if state.active_actions.len() >= MAX_RPC_ACCEPTED_INCARNATIONS {
            return Err(FenceRejection {
                code: RpcStatusCode::Timeout,
                lease: snapshot,
            });
        }
        let id = state.next_action;
        state.next_action = state.next_action.saturating_add(1);
        let cancelled = Arc::new(std::sync::atomic::AtomicBool::new(false));
        state
            .active_actions
            .insert(id, (dialer.to_owned(), cancelled.clone()));
        Ok((id, cancelled))
    }
    pub fn finish_action(&self, id: u64) {
        if let Ok(mut state) = self.state.lock() {
            state.active_actions.remove(&id);
        }
    }
}

pub mod client {
    pub use super::{
        ActionGoal, CausalFence, RpcClient, RpcError, RpcFrame, RpcHashes, RpcKind, RpcStatus,
        RpcStatusCode, ServiceRequest, TopicPublishRequest,
    };
}
pub mod server {
    pub use super::{
        FenceGate, FenceRejection, LeaseSnapshot, RpcError, RpcFrame, RpcKind, RpcStatus,
        RpcStatusCode,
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

#[derive(Clone, Debug)]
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
}
