//! Bounded ROS RPC framing and the transport seam used by Services, Actions,
//! and fenced topic publication.
//!
//! The framing in this module is deliberately independent of the rendezvous
//! implementation.  The current transport can use a `moq-socket` stream and a
//! future transport can implement [`RpcTransport`] without changing a byte of
//! ROS framing.

pub(crate) mod cli;
mod codec;
pub(crate) mod dispatch;
pub(crate) mod proxy;
mod socket;
use moq_ros_rattle::ros_bridge as mrpc;
use serde::{Deserialize, Serialize};
pub use socket::*;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;
use std::sync::{Arc, Mutex};
use tokio::sync::mpsc;

pub const MAX_RPC_FRAME_BYTES: usize = moq_ros_dds::rpc::MAX_RPC_BYTES;
pub const MAX_RPC_PATH_BYTES: usize = 4096;
pub const MAX_RPC_ACCEPTED_INCARNATIONS: usize = 1024;
pub const MAX_RPC_CONCURRENCY: usize = 64;

#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CausalFence {
    pub expected_broadcast_identity: String,
    pub expected_lease_epoch: u64,
}

impl CausalFence {
    pub fn new(identity: impl Into<String>, epoch: u64) -> Result<Self, RpcError> {
        let identity = identity.into();
        if !mrpc::valid_identity(identity.as_bytes()) {
            return Err(RpcError::InvalidFence);
        }
        Ok(Self {
            expected_broadcast_identity: identity,
            expected_lease_epoch: epoch,
        })
    }
}

pub use moq_ros_rattle::ros_catalog::LeaseSnapshot;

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
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum RpcStatusCode {
    Ok,
    Cancelled,
    Rejected,
    Aborted,
    Busy,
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
    Unroutable,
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
            Self::Replay => f.write_str("replayed or stale RPC dial (check clock skew)"),
            Self::Busy => f.write_str("RPC admission capacity reached"),
            Self::Unroutable => f.write_str("RPC route went offline"),
            Self::Closed => f.write_str("RPC stream is closed"),
            Self::Transport(message) => f.write_str(message),
        }
    }
}
impl std::error::Error for RpcError {}

impl From<mrpc::FrameError> for RpcError {
    fn from(error: mrpc::FrameError) -> Self {
        match error {
            mrpc::FrameError::TooLarge => Self::TooLarge,
            mrpc::FrameError::Truncated => Self::Truncated,
            mrpc::FrameError::InvalidHash => Self::InvalidHash,
            mrpc::FrameError::InvalidFence => Self::InvalidFence,
            mrpc::FrameError::Invalid => Self::InvalidFrame("invalid MRPC v1 frame"),
            mrpc::FrameError::OutOfMemory => Self::InvalidFrame("RPC allocation failed"),
        }
    }
}

fn status_code(status: &Option<RpcStatus>) -> Result<String, RpcError> {
    let Some(status) = status else {
        return Ok(String::new());
    };
    match serde_json::to_value(status.code) {
        Ok(serde_json::Value::String(code)) => Ok(code),
        _ => Err(RpcError::InvalidFrame("invalid RPC status code")),
    }
}

impl RpcFrame {
    pub fn new(
        kind: RpcKind,
        type_hash: impl Into<String>,
        fence: CausalFence,
        payload: Vec<u8>,
    ) -> Result<Self, RpcError> {
        let type_hash = type_hash.into();
        if !mrpc::valid_hash(type_hash.as_bytes()) {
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
        let status = serde_json::to_vec(&self.status)
            .map_err(|_| RpcError::InvalidFrame("status encoding failed"))?;
        Ok(mrpc::encode_frame(
            self.kind as u8,
            self.type_hash.as_bytes(),
            self.fence.expected_broadcast_identity.as_bytes(),
            self.fence.expected_lease_epoch,
            &self.payload,
            &status,
            &status_code(&self.status)?,
        )?)
    }

    pub fn decode(input: &[u8]) -> Result<Self, RpcError> {
        let frame = mrpc::decode_frame(input)?;
        let status = serde_json::from_slice(&input[frame.status_start..])
            .map_err(|_| RpcError::InvalidFrame("invalid RPC status"))?;
        if !mrpc::decode_status(frame.kind, frame.has_status, &status_code(&status)?) {
            return Err(RpcError::InvalidFrame("inconsistent RPC status"));
        }
        let mut payload = Vec::new();
        let data = &input[frame.payload_start..frame.payload_end];
        payload
            .try_reserve_exact(data.len())
            .map_err(|_| mrpc::FrameError::OutOfMemory)?;
        payload.extend_from_slice(data);
        Ok(Self {
            kind: RpcKind::decode(frame.kind)?,
            type_hash: std::str::from_utf8(&input[frame.hash_start..frame.hash_end])
                .map_err(|_| RpcError::InvalidHash)?
                .to_owned(),
            fence: CausalFence {
                expected_broadcast_identity: std::str::from_utf8(
                    &input[frame.identity_start..frame.identity_end],
                )
                .map_err(|_| RpcError::InvalidFence)?
                .to_owned(),
                expected_lease_epoch: frame.epoch,
            },
            payload,
            status,
        })
    }
}

/// A transport exchanges ROS frames without interpreting their CDR payloads.
/// Dropping an unfinished call resets it.
pub trait RpcTransport {
    fn dial(&self, path: &str, request: RpcFrame) -> Result<RpcCall, RpcError>;
}

#[derive(Debug)]
pub struct RpcCall {
    incoming: mpsc::Receiver<RpcFrame>,
    cancel: mpsc::Sender<()>,
    task: Option<tokio::task::JoinHandle<Result<(), RpcError>>>,
    done: Option<tokio::sync::oneshot::Receiver<()>>,
}

struct TrackedFuture<F> {
    future: std::pin::Pin<Box<F>>,
    // Struct fields drop in declaration order, so `_done` closes only after
    // `future` (and its route/socket permit) has been dropped completely.
    _done: tokio::sync::oneshot::Sender<()>,
}

impl<F: std::future::Future> std::future::Future for TrackedFuture<F> {
    type Output = F::Output;

    fn poll(
        mut self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Self::Output> {
        self.future.as_mut().poll(cx)
    }
}

impl RpcCall {
    /// Start an exchange with one queued frame in each direction.
    pub fn spawn<F, T>(start: F) -> Self
    where
        F: FnOnce(mpsc::Sender<RpcFrame>, mpsc::Receiver<()>) -> T,
        T: std::future::Future<Output = Result<(), RpcError>> + Send + 'static,
    {
        let (tx, incoming) = mpsc::channel(1);
        let (cancel, rx) = mpsc::channel(1);
        let (done_tx, done_rx) = tokio::sync::oneshot::channel();
        let tracked = TrackedFuture {
            future: Box::pin(start(tx, rx)),
            _done: done_tx,
        };
        Self {
            incoming,
            cancel,
            task: Some(tokio::spawn(tracked)),
            done: Some(done_rx),
        }
    }

    pub(super) fn take_done(&mut self) -> Option<tokio::sync::oneshot::Receiver<()>> {
        self.done.take()
    }

    pub fn cancel(&mut self) {
        let _ = self.cancel.try_send(());
    }
    pub async fn next(&mut self) -> Result<Option<RpcFrame>, RpcError> {
        if let Some(frame) = self.incoming.recv().await {
            return Ok(Some(frame));
        }
        if let Some(task) = &mut self.task {
            let result = task.await;
            self.task = None;
            result.map_err(|_| RpcError::Closed)??;
        }
        Ok(None)
    }
    pub async fn single(mut self) -> Result<RpcFrame, RpcError> {
        let response = self.next().await?.ok_or(RpcError::Closed)?;
        if self.next().await?.is_some() {
            return Err(RpcError::InvalidFrame("multiple RPC responses"));
        }
        Ok(response)
    }
}
impl Drop for RpcCall {
    fn drop(&mut self) {
        if let Some(task) = self.task.take() {
            task.abort();
        }
    }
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

/// Robot-side atomic gate shared by all RPC handlers. Use [`FenceGate::dispatch`]
/// for the final fence check and local middleware enqueue.
#[derive(Clone, Debug)]
pub struct FenceGate {
    state: Arc<Mutex<GateState>>,
    #[cfg(test)]
    before_enqueue: Option<std::sync::mpsc::SyncSender<()>>,
}
#[derive(Clone, Debug)]
struct ActiveAction {
    operator: String,
    cancelled: Arc<std::sync::atomic::AtomicBool>,
    wake: Arc<tokio::sync::Notify>,
}
#[derive(Clone, Debug)]
struct GateState {
    snapshot: LeaseSnapshot,
    active_actions: BTreeMap<u64, ActiveAction>,
    next_action: u64,
    closed: bool,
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
        RpcStatusCode::Rejected => "action rejected",
        RpcStatusCode::Aborted => "action aborted",
        RpcStatusCode::Busy => "RPC endpoint busy",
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
    closed: bool,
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
    if closed {
        return Err(FenceRejection {
            code: RpcStatusCode::Cancelled,
            lease: snapshot.clone(),
        });
    }
    if snapshot.owner != 0 && !owner_matches(snapshot.owner, dialer) {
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

fn owner_matches(owner: u64, operator: &str) -> bool {
    owner == moq_ros_dds::operator_key(operator)
}
impl FenceGate {
    pub fn new(snapshot: LeaseSnapshot) -> Self {
        Self {
            #[cfg(test)]
            before_enqueue: None,
            state: Arc::new(Mutex::new(GateState {
                snapshot,
                active_actions: BTreeMap::new(),
                next_action: 1,
                closed: false,
            })),
        }
    }
    /// Trip the fail-closed shutdown bit synchronously so in-flight RPCs and
    /// new action registrations are rejected even when `lease.owner == 0`.
    pub fn close(&self) {
        let mut state = self.state.lock().expect("fence gate lock");
        state.closed = true;
        for action in state.active_actions.values() {
            action
                .cancelled
                .store(true, std::sync::atomic::Ordering::Release);
            action.wake.notify_one();
        }
    }
    pub fn snapshot(&self) -> LeaseSnapshot {
        self.state.lock().expect("fence gate lock").snapshot.clone()
    }
    pub fn update(&self, snapshot: LeaseSnapshot) {
        self.transition(|| ((), snapshot));
    }
    /// Hold the dispatch lock while the command reducer advances, including
    /// the interval between its state change and installation of the new fence.
    pub(crate) fn transition<T>(&self, apply: impl FnOnce() -> (T, LeaseSnapshot)) -> T {
        let mut state = self.state.lock().expect("fence gate lock");
        let (out, snapshot) = apply();
        for action in state.active_actions.values() {
            if state.closed
                || snapshot.estop
                || (snapshot.owner != 0 && !owner_matches(snapshot.owner, &action.operator))
            {
                action
                    .cancelled
                    .store(true, std::sync::atomic::Ordering::Release);
                action.wake.notify_one();
            }
        }
        state.snapshot = snapshot;
        out
    }

    /// Serialize the last check and the actual enqueue against lease transitions.
    pub fn dispatch<T>(
        &self,
        operator: &str,
        fence: &CausalFence,
        write: impl FnOnce() -> T,
    ) -> Result<T, FenceRejection> {
        let state = self.state.lock().expect("fence gate lock");
        fence_check(&state.snapshot, state.closed, operator, Some(fence))?;
        #[cfg(test)]
        if let Some(entered) = &self.before_enqueue {
            entered.send(()).unwrap();
        }
        Ok(write())
    }
    pub fn check(&self, dialer: &str, fence: Option<&CausalFence>) -> Result<(), FenceRejection> {
        let state = self.state.lock().expect("fence gate lock");
        fence_check(&state.snapshot, state.closed, dialer, fence)
    }
    pub fn check_and_register_action(
        &self,
        operator: &str,
        fence: Option<&CausalFence>,
    ) -> Result<(u64, Arc<std::sync::atomic::AtomicBool>), FenceRejection> {
        self.register_action(operator, fence, Arc::default())
    }
    fn register_action(
        &self,
        operator: &str,
        fence: Option<&CausalFence>,
        wake: Arc<tokio::sync::Notify>,
    ) -> Result<(u64, Arc<std::sync::atomic::AtomicBool>), FenceRejection> {
        let mut state = self.state.lock().expect("fence gate lock");
        let snapshot = state.snapshot.clone();
        fence_check(&snapshot, state.closed, operator, fence)?;
        if state.active_actions.len() >= MAX_RPC_CONCURRENCY {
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
            ActiveAction {
                operator: operator.to_owned(),
                cancelled: cancelled.clone(),
                wake,
            },
        );
        Ok((id, cancelled))
    }
    pub fn finish_action(&self, id: u64) {
        if let Ok(mut state) = self.state.lock() {
            state.active_actions.remove(&id);
        }
    }
}

pub(super) use moq_ros_rattle::ros_catalog::{dds_action_type_name, dds_service_type_name};

// The UUID adds exactly 16 octets, preserving every CDR1 alignment.
// Leave the payload opaque, including non-finite floats and NaN payloads.
fn check_action_cdr(payload: &[u8]) -> Result<(), RpcError> {
    match payload.get(..4) {
        Some([0, 1, _, _]) => Ok(()),
        Some(_) => Err(RpcError::InvalidFrame("action payload requires CDR_LE")),
        None => Err(RpcError::Truncated),
    }
}

pub(super) fn action_payload_with_uuid(
    payload: &[u8],
    uuid: &[u8; 16],
) -> Result<Vec<u8>, RpcError> {
    check_action_cdr(payload)?;
    let mut result = Vec::with_capacity(payload.len() + uuid.len());
    result.extend_from_slice(&payload[..4]);
    result.extend_from_slice(uuid);
    result.extend_from_slice(&payload[4..]);
    Ok(result)
}

pub(super) fn action_uuid_request(uuid: &[u8; 16]) -> Vec<u8> {
    let mut result = Vec::with_capacity(20);
    result.extend_from_slice(&[0, 1, 0, 0]);
    result.extend_from_slice(uuid);
    result
}

pub(super) fn action_cancel_request(uuid: &[u8; 16]) -> Vec<u8> {
    let mut result = action_uuid_request(uuid);
    result.extend_from_slice(&[0; 8]);
    result
}

pub(super) fn strip_action_goal_id(payload: &[u8]) -> Result<Vec<u8>, RpcError> {
    check_action_cdr(payload)?;
    if payload.len() < 20 {
        return Err(RpcError::Truncated);
    }
    let mut result = Vec::with_capacity(payload.len() - 16);
    result.extend_from_slice(&payload[..4]);
    result.extend_from_slice(&payload[20..]);
    Ok(result)
}

pub(super) fn parse_action_feedback(payload: &[u8]) -> Option<([u8; 16], Vec<u8>)> {
    if payload.len() > MAX_RPC_FRAME_BYTES {
        return None;
    }
    let uuid = payload.get(4..20)?.try_into().ok()?;
    Some((uuid, strip_action_goal_id(payload).ok()?))
}

// These control messages have fixed layouts across all action types. Flatten
// the fixed UUID and Time members and bound lists to one proxy's goal table.
use moq_ros_rattle::{CdrError, CompiledSchema};
use std::sync::LazyLock;

static SEND_GOAL: LazyLock<Result<CompiledSchema, CdrError>> = LazyLock::new(|| {
    CompiledSchema::new(
        "action_msgs/msg/SendGoal_Response",
        "bool accepted\nint32 sec\nuint32 nanosec\n",
        "",
    )
});
static CANCEL_GOAL: LazyLock<Result<CompiledSchema, CdrError>> = LazyLock::new(|| {
    CompiledSchema::new(
        "action_msgs/msg/CancelGoal_Response",
        &format!(
            "int8 return_code\naction_msgs/GoalInfo[<={MAX_RPC_CONCURRENCY}] goals_canceling\n"
        ),
        "action_msgs/msg/GoalInfo\nuint8[16] uuid\nint32 sec\nuint32 nanosec\n",
    )
});

#[derive(Serialize, Deserialize)]
struct SendGoalResponse {
    accepted: bool,
    sec: i32,
    nanosec: u32,
}
#[derive(Serialize, Deserialize)]
struct GoalInfo {
    uuid: [u8; 16],
    sec: i32,
    nanosec: u32,
}
impl GoalInfo {
    fn new(uuid: [u8; 16]) -> Self {
        Self {
            uuid,
            sec: 0,
            nanosec: 0,
        }
    }
}
#[derive(Serialize, Deserialize)]
struct CancelGoalResponse {
    return_code: i8,
    goals_canceling: Vec<GoalInfo>,
}
