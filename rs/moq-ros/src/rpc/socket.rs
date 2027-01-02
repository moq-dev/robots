//! draft-lcurley-moq-socket role layout. Each ROS endpoint is a service prefix.
//! The "ros-rpc" protocol carries one MRPC frame per MoQ frame, in one ordered,
//! scale-less group per direction. An empty frame followed by FIN closes a half.
use super::*;
use bytes::Bytes;
use moq_net::{Prefixes, StreamError, Timestamp, announce, broadcast, frame, group, origin, track};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use tokio::sync::{Semaphore, mpsc, oneshot};
use tokio::time::timeout;
use tokio_util::sync::CancellationToken;

const ACCEPTOR: &str = "robot";
const DIAL_AGE: u64 = 60; // socket draft's lower clock skew + queueing allowance
// One full Foxglove write window per second. A dial stamped DIAL_AGE
// seconds ahead stays live for 2 * DIAL_AGE + 1 whole seconds. Include
// the initial burst too, without consuming any service/action slots.
const MAX_TOPIC_DIALS: usize = MAX_RPC_CONCURRENCY * (2 * DIAL_AGE as usize + 2);
const HANDSHAKE: Duration = Duration::from_secs(15);
const MAX_CALL: Duration = super::super::MAX_DDS_ACTION_WAIT.saturating_add(HANDSHAKE);

fn now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs()
}

fn random<const N: usize>() -> Result<[u8; N], RpcError> {
    let mut bytes = [0; N];
    getrandom::fill(&mut bytes).map_err(|e| RpcError::Transport(e.to_string()))?;
    Ok(bytes)
}

impl From<moq_net::Error> for RpcError {
    fn from(e: moq_net::Error) -> Self {
        match e {
            moq_net::Error::Stream(StreamError::Unroutable) => Self::Unroutable,
            moq_net::Error::Stream(StreamError::App(1)) => Self::Busy,
            moq_net::Error::Stream(StreamError::App(2)) => Self::Replay,
            _ => Self::Transport(e.to_string()),
        }
    }
}

fn hex(value: &str, len: usize) -> bool {
    value.len() == len
        && value
            .bytes()
            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}

fn operator(dialer: &str) -> Result<String, RpcError> {
    if dialer.len() > 256
        || dialer == ACCEPTOR
        || dialer.contains(['/', '\\'])
        || matches!(dialer, "." | "..")
    {
        return Err(RpcError::InvalidPath);
    }
    let id = moq_ros_dds::ros_bridge::unescape_topic(dialer.as_bytes());
    if id.is_empty() {
        return Err(RpcError::InvalidPath);
    }
    Ok(id)
}

fn name(dialer: &str, incarnation: &str) -> Result<String, RpcError> {
    let session = u128::from_be_bytes(random()?);
    Ok(format!(
        "ros-rpc/{dialer}/{ACCEPTOR}/{incarnation}/{:x}-{session:032x}",
        now()
    ))
}

fn callback_identity(track: &str) -> Result<moq_net::Identity, RpcError> {
    let (_, nonce) = track.rsplit_once('-').ok_or(RpcError::InvalidPath)?;
    nonce.parse().map_err(|_| RpcError::InvalidPath)
}

#[derive(Default)]
struct Admissions {
    // One replay namespace across all endpoints. The timestamp sorts first
    // so only expired entries have to be visited when admitting a new dial.
    accepted: BTreeMap<(u64, String), bool>,
    topics: usize,
    floor: Option<u64>,
}

impl Admissions {
    // A failed callback still consumes its session. Never evict a live entry to
    // make room, and never make an evicted one fresh again on a clock rollback.
    fn eligible<'a>(
        &mut self,
        path: &str,
        track: &'a str,
        incarnation: &str,
        now: u64,
    ) -> Result<(&'a str, (u64, String), bool), RpcError> {
        if track.len() > MAX_RPC_PATH_BYTES {
            return Err(RpcError::InvalidPath);
        }
        let mut parts = track.split('/');
        let (Some("ros-rpc"), Some(dialer), Some(ACCEPTOR), Some(target), Some(session), None) = (
            parts.next(),
            parts.next(),
            parts.next(),
            parts.next(),
            parts.next(),
            parts.next(),
        ) else {
            return Err(RpcError::InvalidPath);
        };
        operator(dialer)?;
        let (stamp, nonce) = session.split_once('-').ok_or(RpcError::InvalidPath)?;
        let time = u64::from_str_radix(stamp, 16).map_err(|_| RpcError::InvalidPath)?;
        if target != incarnation
            || !hex(nonce, 32)
            || format!("{time:x}") != stamp
            || time.abs_diff(now) > DIAL_AGE
        {
            return Err(RpcError::Replay);
        }
        while let Some((&(t, _), &topic)) = self.accepted.first_key_value() {
            if t >= now.saturating_sub(DIAL_AGE) {
                break;
            }
            self.accepted.pop_first();
            self.topics -= usize::from(topic);
            self.floor = Some(t);
        }
        let key = (time, track.to_owned());
        if self.floor.is_some_and(|floor| time <= floor) || self.accepted.contains_key(&key) {
            return Err(RpcError::Replay);
        }
        let topic = path.starts_with(".ros/pub/");
        let full = if topic {
            self.topics >= MAX_TOPIC_DIALS
        } else {
            self.accepted.len() - self.topics >= MAX_RPC_ACCEPTED_INCARNATIONS
        };
        if full {
            return Err(RpcError::Busy);
        }
        Ok((dialer, key, topic))
    }
    fn admit<'a>(
        &mut self,
        path: &str,
        track: &'a str,
        incarnation: &str,
        now: u64,
    ) -> Result<&'a str, RpcError> {
        let (dialer, key, topic) = self.eligible(path, track, incarnation, now)?;
        self.accepted.insert(key, topic);
        self.topics += usize::from(topic);
        Ok(dialer)
    }
}

fn info() -> track::Info {
    track::Info::default()
        .with_timescale(None)
        .with_max_age(None)
}
fn wire(payload: Vec<u8>) -> frame::Frame {
    frame::Frame::new(Timestamp::unscaled(0), Bytes::from(payload))
}

struct Writer {
    track: track::Producer,
    group: Option<group::Producer>,
}

impl Writer {
    fn new(track: track::Producer) -> Self {
        Self { track, group: None }
    }
    fn send(&mut self, frame: &RpcFrame) -> Result<(), RpcError> {
        self.send_bytes(frame.encode()?)
    }
    fn send_bytes(&mut self, bytes: Vec<u8>) -> Result<(), RpcError> {
        let data = wire(bytes);
        if let Some(group) = &mut self.group {
            group.write_frame(data)?;
        } else {
            self.group = Some(self.track.append_group(data)?);
        }
        Ok(())
    }
    fn finish(self) -> Result<track::Finished, RpcError> {
        if let Some(mut group) = self.group {
            group.write_frame(wire(vec![]))?;
            group.finish()?;
        }
        Ok(self.track.finish()?)
    }
}

struct Reader {
    ordered: track::Ordered,
    group: group::Consumer,
}

impl Reader {
    async fn subscribe(broadcast: &broadcast::Consumer, name: &str) -> Result<Self, RpcError> {
        let subscription = track::Subscription::from(track::Start::Oldest);
        let mut ordered = broadcast
            .track(name)?
            .subscribe(subscription)
            .await?
            .ordered();
        let group = ordered.next_group().await?.ok_or(RpcError::Closed)?;
        Ok(Self { ordered, group })
    }

    async fn next(&mut self) -> Result<Option<RpcFrame>, RpcError> {
        let mut frame = self.group.next_frame().await?.ok_or(RpcError::Truncated)?;
        if frame.size > (MAX_RPC_FRAME_BYTES + 4) as u64 {
            return Err(RpcError::TooLarge);
        }
        let payload = frame.read_all().await?;
        if !payload.is_empty() {
            return RpcFrame::decode(&payload).map(Some);
        }
        if self.group.next_frame().await?.is_some() || self.ordered.next_group().await?.is_some() {
            return Err(RpcError::InvalidFrame("data after RPC half-close"));
        }
        Ok(None)
    }
}

#[derive(Clone)]
pub struct MoqSocketTransport {
    origin: origin::Producer,
    remote: origin::Consumer,
    dialer: String,
    calls: Arc<Semaphore>,
}

/// Keep only the metadata needed for response checks and cancellation
/// once the request body has been handed to the outgoing track.
struct Outbound {
    kind: RpcKind,
    type_hash: String,
    fence: CausalFence,
    bytes: Vec<u8>,
}

impl TryFrom<RpcFrame> for Outbound {
    type Error = RpcError;

    fn try_from(frame: RpcFrame) -> Result<Self, RpcError> {
        Ok(Self {
            bytes: frame.encode()?,
            kind: frame.kind,
            type_hash: frame.type_hash,
            fence: frame.fence,
        })
    }
}

impl MoqSocketTransport {
    pub fn new(
        origin: origin::Producer,
        remote: origin::Consumer,
        operator_id: &str,
    ) -> Result<Self, RpcError> {
        let dialer = moq_ros_dds::ros_bridge::escape_topic(operator_id.as_bytes());
        operator(&dialer)?;
        Ok(Self {
            origin,
            remote,
            dialer,
            calls: Arc::new(Semaphore::new(MAX_RPC_CONCURRENCY)),
        })
    }

    async fn exchange(
        &self,
        path: String,
        request: Outbound,
        frames: mpsc::Sender<RpcFrame>,
        mut cancel: mpsc::Receiver<()>,
    ) -> Result<(), RpcError> {
        let action = request.kind == RpcKind::ActionGoal;
        let (mut input, mut output, _finished, _route) = timeout(HANDSHAKE, async {
            let root = format!("{path}/.server/{ACCEPTOR}");
            let scope = self.remote.scope(root, &Prefixes::all())?;
            let mut announcements = scope.announced();
            let incarnation = loop {
                match announcements.next().await.ok_or(RpcError::Closed)? {
                    announce::Event::Present(a) if hex(a.prefix.as_str(), 16) => {
                        break a.prefix.to_string();
                    }
                    _ => continue,
                }
            };
            let server = scope.request(incarnation.as_str(), None).await?;
            let name = name(&self.dialer, &incarnation)?;
            // Lite-07 carries named identities end-to-end. Use the session
            // nonce to address the right callback when several authorized
            // processes publish under the same operator grant.
            let route = self.origin.route(
                format!("{path}/.client/{}", self.dialer),
                origin::RouteOptions::hidden().with_identity(callback_identity(&name)?, 0),
            )?;
            let track = route
                .broadcast()
                .reserve_unlisted_track(name.as_str())
                .ok_or(RpcError::Busy)?
                .accept(info());
            let mut writer = Writer::new(track);
            writer.send_bytes(request.bytes)?;
            route.announce()?;
            let (output, finished) = if action {
                (Some(writer), None)
            } else {
                (None, Some(writer.finish()?))
            };
            let input = Reader::subscribe(&server, &name).await?;
            Ok::<_, RpcError>((input, output, finished, route))
        })
        .await
        .map_err(|_| RpcError::Transport("RPC handshake timed out".into()))??;
        let mut accepted = false;
        let mut terminal = false;
        loop {
            let read = input.next();
            tokio::pin!(read);
            let frame = tokio::select! {
                result = &mut read => result?,
                Some(()) = cancel.recv(), if output.is_some() => {
                    let writer = output.as_mut().ok_or(RpcError::Closed)?;
                    writer.send(&RpcFrame::new(RpcKind::ActionCancel, request.type_hash.clone(), request.fence.clone(), vec![])?)?;
                    read.await?
                }
            };
            let Some(frame) = frame else {
                if !terminal {
                    return Err(RpcError::Truncated);
                }
                if let Some(writer) = output {
                    let _ = writer.finish()?;
                }
                return Ok(());
            };
            // There is no valid request fence to echo on a missing-fence error.
            let fresh = frame.status.as_ref().is_some_and(|status| {
                status.code == RpcStatusCode::MissingFence
                    && status.lease.as_ref().is_some_and(|lease| {
                        frame.fence.expected_broadcast_identity == lease.broadcast_identity
                            && frame.fence.expected_lease_epoch == lease.lease_epoch
                    })
            });
            if terminal || (!fresh && frame.fence != request.fence) {
                return Err(RpcError::InvalidFrame(
                    "invalid RPC response sequence or fence",
                ));
            }
            match (request.kind, frame.kind, &frame.status) {
                (_, RpcKind::Status, Some(status))
                    if status.code != RpcStatusCode::Ok
                        || request.kind == RpcKind::TopicPublish =>
                {
                    terminal = true
                }
                (RpcKind::ServiceRequest, RpcKind::ServiceResponse, None) => terminal = true,
                (RpcKind::ActionGoal, RpcKind::ActionAccepted, None) if !accepted => {
                    accepted = true
                }
                (RpcKind::ActionGoal, RpcKind::ActionFeedback, None) if accepted => {}
                (RpcKind::ActionGoal, RpcKind::ActionCancel, Some(_)) if accepted => {}
                (RpcKind::ActionGoal, RpcKind::ActionResult, _) if accepted => terminal = true,
                _ => return Err(RpcError::InvalidFrame("unexpected RPC response")),
            }
            frames.send(frame).await.map_err(|_| RpcError::Closed)?;
        }
    }
}

impl RpcTransport for MoqSocketTransport {
    fn dial(&self, path: &str, request: RpcFrame) -> Result<RpcCall, RpcError> {
        validate_path(path)?;
        let permit = self
            .calls
            .clone()
            .try_acquire_owned()
            .map_err(|_| RpcError::Busy)?;
        let this = self.clone();
        let path = path.to_owned();
        let limit = if request.kind == RpcKind::ActionGoal {
            MAX_CALL
        } else {
            HANDSHAKE + super::super::MAX_DDS_RPC_WAIT
        };
        Ok(RpcCall::spawn(move |tx, rx| async move {
            let _permit = permit;
            timeout(limit, this.exchange(path, request.try_into()?, tx, rx))
                .await
                .map_err(|_| RpcError::Transport("RPC timed out".into()))?
        }))
    }
}

fn validate_path(path: &str) -> Result<(), RpcError> {
    if path.is_empty()
        || path.len() > MAX_RPC_PATH_BYTES
        || !moq_ros_dds::ros_bridge::check_path(path.as_bytes()).valid
    {
        return Err(RpcError::InvalidPath);
    }
    Ok(())
}

#[derive(Debug)]
pub struct RpcRequest {
    pub path: String,
    pub operator_id: String,
    pub frame: RpcFrame,
}
pub type RpcResponseSender = mpsc::Sender<RpcFrame>;
#[derive(Debug, Default)]
pub struct RpcControl {
    pub disconnected: AtomicBool,
    pub cancel: AtomicBool,
    pub wake: Arc<tokio::sync::Notify>,
    pub(crate) shutdown: CancellationToken,
}
pub type Handler = dyn Fn(
        RpcRequest,
        RpcResponseSender,
        Arc<RpcControl>,
    ) -> futures_util::future::BoxFuture<'static, Result<(), RpcError>>
    + Send
    + Sync;

struct Listener {
    _route: origin::Route,
    task: tokio::task::JoinHandle<()>,
}
impl Drop for Listener {
    fn drop(&mut self) {
        self.task.abort();
    }
}

pub struct RpcServer {
    origin: origin::Producer,
    shared: Arc<ServerState>,
    listeners: BTreeMap<String, Listener>,
}
#[derive(Default)]
struct PendingDials(VecDeque<oneshot::Sender<()>>);

impl PendingDials {
    // Until the callback announcement the dialer name is untrusted. Keep
    // only the newest dials without reserving operator or worker slots.
    fn reserve(&mut self) -> oneshot::Receiver<()> {
        let (evict, evicted) = oneshot::channel();
        self.0.retain(|tx| !tx.is_closed());
        if self.0.len() >= MAX_RPC_CONCURRENCY {
            self.0.pop_front();
        }
        self.0.push_back(evict);
        evicted
    }
}

struct ServerState {
    remote: origin::Consumer,
    handler: Arc<Handler>,
    gate: FenceGate,
    permits: Arc<Semaphore>,
    shutdown: CancellationToken,
    unverified: Mutex<PendingDials>,
    handshakes: Arc<Semaphore>,
    pending: Mutex<BTreeMap<String, std::sync::Weak<Semaphore>>>,
    admissions: Mutex<Admissions>,
    incarnation: String,
}

impl RpcServer {
    pub fn new(
        origin: origin::Producer,
        remote: origin::Consumer,
        gate: FenceGate,
        handler: Arc<Handler>,
    ) -> Result<Self, RpcError> {
        Ok(Self {
            origin,
            shared: Arc::new(ServerState {
                remote,
                handler,
                gate,
                permits: Arc::new(Semaphore::new(MAX_RPC_CONCURRENCY)),
                shutdown: CancellationToken::new(),
                admissions: Default::default(),
                unverified: Default::default(),
                handshakes: Arc::new(Semaphore::new(MAX_RPC_CONCURRENCY)),
                pending: Default::default(),
                incarnation: format!("{:016x}", u64::from_be_bytes(random()?)),
            }),
            listeners: BTreeMap::new(),
        })
    }

    /// End socket demand before waiting on the detached workers. Acquiring
    /// all permits also covers operators that disconnected before shutdown.
    pub(crate) async fn shutdown(mut self) {
        self.listeners.clear();
        self.shared.shutdown.cancel();
        let idle = self.shared.permits.acquire_many(MAX_RPC_CONCURRENCY as u32);
        if timeout(super::super::MAX_DDS_RPC_WAIT, idle).await.is_err() {
            eprintln!("moq-ros: ROS calls still pending at shutdown");
        }
    }

    pub fn update(&mut self, paths: BTreeSet<String>) -> Result<(), RpcError> {
        if paths.len() > 3 * moq_ros_dds::MAX_CATALOG_ENTRIES {
            return Err(RpcError::TooLarge);
        }
        self.listeners.retain(|path, _| paths.contains(path));
        for path in paths {
            if self.listeners.contains_key(&path) {
                continue;
            }
            validate_path(&path)?;
            let route = self.origin.route(
                format!("{path}/.server/{ACCEPTOR}/{}", self.shared.incarnation),
                origin::RouteOptions::hidden(),
            )?;
            let mut requests = route.broadcast().requests();
            route.announce()?;
            let state = self.shared.clone();
            let endpoint = path.clone();
            let task = tokio::spawn(async move {
                while let Ok(request) = requests.requested_track().await {
                    state.accept(&endpoint, request);
                }
            });
            self.listeners.insert(
                path,
                Listener {
                    _route: route,
                    task,
                },
            );
        }
        Ok(())
    }
}

struct Disconnect(Arc<RpcControl>);
impl Drop for Disconnect {
    fn drop(&mut self) {
        self.0.disconnected.store(true, Ordering::Release);
        self.0.wake.notify_one();
    }
}

impl ServerState {
    fn accept(self: &Arc<Self>, path: &str, request: track::Request) {
        let admission = self
            .admissions
            .lock()
            .map_err(|_| RpcError::Closed)
            .and_then(|mut a| a.eligible(path, request.name(), &self.incarnation, now()));
        let dialer = match admission {
            Ok((id, ..)) => id.to_owned(),
            Err(e) => {
                eprintln!("moq-ros: RPC admission refused: {e}");
                request.reject(
                    match e {
                        RpcError::Replay => StreamError::App(2),
                        RpcError::Busy => StreamError::App(1),
                        _ => StreamError::NotFound,
                    }
                    .into(),
                );
                return;
            }
        };
        let evicted = self.unverified.lock().expect("pending dials").reserve();
        let state = self.clone();
        let path = path.to_owned();
        tokio::spawn(async move {
            let result = tokio::select! {
                biased;
                _ = state.shutdown.cancelled() => return,
                result = state.serve(path, dialer, request, evicted) => result,
            };
            if let Err(error) = result {
                eprintln!("moq-ros: RPC failed: {error}");
            }
        });
    }

    fn handshake_slots(
        &self,
        dialer: &str,
    ) -> Result<
        (
            tokio::sync::OwnedSemaphorePermit,
            tokio::sync::OwnedSemaphorePermit,
        ),
        RpcError,
    > {
        let global = self
            .handshakes
            .clone()
            .try_acquire_owned()
            .map_err(|_| RpcError::Busy)?;
        let quota = {
            let mut pending = self.pending.lock().map_err(|_| RpcError::Closed)?;
            pending.retain(|_, weak| weak.strong_count() > 0);
            let slot = pending.entry(dialer.to_owned()).or_default();
            let quota = slot
                .upgrade()
                .unwrap_or_else(|| Arc::new(Semaphore::new(MAX_RPC_CONCURRENCY / 4)));
            *slot = Arc::downgrade(&quota);
            quota
        };
        let individual = quota.try_acquire_owned().map_err(|_| RpcError::Busy)?;
        Ok((global, individual))
    }

    async fn serve(
        &self,
        path: String,
        dialer: String,
        request: track::Request,
        mut evicted: oneshot::Receiver<()>,
    ) -> Result<(), RpcError> {
        let callback = format!("{path}/.client/{dialer}");
        let mut following = self
            .remote
            .follow(&callback, callback_identity(request.name())?)?;
        let mut demand = request.demand();
        let handshake = async {
            // A subscriber without a matching publish grant cannot occupy a
            // replay slot. Admit atomically before the callback SUBSCRIBE,
            // after the pinned client announcement resolves.
            let mut peer = tokio::select! {
                biased;
                _ = &mut evicted => return Err(RpcError::Busy),
                result = next_callback(&mut following) => result?,
            };
            evicted.close();
            let _slots = self.handshake_slots(&dialer)?;
            self.admissions
                .lock()
                .map_err(|_| RpcError::Closed)?
                .admit(&path, request.name(), &self.incarnation, now())?;
            let mut input = loop {
                match Reader::subscribe(&peer, request.name()).await {
                    Ok(input) => break input,
                    Err(RpcError::Unroutable) => peer = next_callback(&mut following).await?,
                    Err(error) => return Err(error),
                }
            };
            let frame = input.next().await;
            if matches!(&frame, Ok(Some(f)) if f.kind != RpcKind::ActionGoal)
                && input.next().await?.is_some()
            {
                return Err(RpcError::InvalidFrame("multiple RPC requests"));
            }
            Ok::<_, RpcError>((input, frame))
        };
        let result = tokio::select! {
            result = timeout(HANDSHAKE, handshake) => result.map_err(|_| RpcError::Closed).and_then(|v| v),
            _ = lost(&mut demand) => Err(RpcError::Closed),
        };
        let (mut input, frame) = match result {
            Ok(pair) => pair,
            Err(e) => {
                let code = match e {
                    RpcError::Busy => 1,
                    RpcError::Replay => 2,
                    _ => 3,
                };
                request.reject(StreamError::App(code).into());
                return Err(e);
            }
        };
        let Ok(permit) = self.permits.clone().try_acquire_owned() else {
            request.reject(StreamError::App(1).into());
            return Ok(());
        };
        let mut output = Writer::new(request.accept(info()));
        let frame = match frame {
            Ok(Some(frame)) => frame,
            Err(RpcError::InvalidFence) => {
                let lease = self.gate.snapshot();
                let fence = CausalFence::new(lease.broadcast_identity.clone(), lease.lease_epoch)?;
                output.send(&RpcFrame::status(
                    RpcKind::Status,
                    fence,
                    RpcStatus::error(
                        RpcStatusCode::MissingFence,
                        "causal fence is required",
                        Some(lease),
                    ),
                ))?;
                let _ = output.finish()?;
                return Ok(());
            }
            Err(e) => return Err(e),
            Ok(None) => return Err(RpcError::Closed),
        };
        // Only a successful callback for this exact random track proves the
        // dialer controls the client namespace. No frame carries an identity.
        let operator_id = operator(&dialer)?;
        if let Err(rejection) = self.gate.check(&operator_id, Some(&frame.fence)) {
            output.send(&rejection.frame(RpcKind::Status, frame.type_hash, frame.fence))?;
            let _ = output.finish()?;
            return Ok(());
        }
        let action = frame.kind == RpcKind::ActionGoal;
        let (sender, mut receiver) = mpsc::channel(1);
        let disconnected = Disconnect(Arc::new(RpcControl {
            shutdown: self.shutdown.clone(),
            ..Default::default()
        }));
        let flag = disconnected.0.clone();
        let handler = self.handler.clone();
        // Losing demand drops the JoinHandle, detaching this task. The
        // worker owns its permit through the final ROS cancellation exchange.
        let worker = tokio::spawn(async move {
            let _permit = permit;
            handler(
                RpcRequest {
                    path,
                    operator_id,
                    frame,
                },
                sender,
                flag,
            )
            .await
        });
        let responses = async {
            while let Some(response) = receiver.recv().await {
                output.send(&response)?;
            }
            worker.await.map_err(|_| RpcError::Closed)??;
            let _ = output.finish()?;
            Ok(())
        };
        let watch = async {
            if action {
                while let Some(frame) = input.next().await? {
                    if frame.kind != RpcKind::ActionCancel || frame.status.is_some() {
                        return Err(RpcError::InvalidFrame("expected action cancel"));
                    }
                    disconnected.0.cancel.store(true, Ordering::Release);
                    disconnected.0.wake.notify_one();
                }
            }
            std::future::pending::<()>().await;
            Err(RpcError::Closed)
        };
        let limit = if action { MAX_CALL } else { HANDSHAKE };
        tokio::select! {
            r = timeout(limit, responses) => r.map_err(|_| RpcError::Closed)?,
            r = watch => r,
            _ = lost(&mut demand) => Err(RpcError::Closed),
        }
    }
}
async fn next_callback(following: &mut origin::Following) -> Result<broadcast::Consumer, RpcError> {
    loop {
        match following.available().await {
            Ok(Some(peer)) => return Ok(peer),
            Ok(None) | Err(moq_net::Error::Stream(StreamError::Unroutable)) => continue,
            Err(error) => return Err(error.into()),
        }
    }
}

async fn lost(demand: &mut track::Demand) {
    while matches!(demand.wanted_changed().await, Ok(true)) {}
}

impl fmt::Debug for MoqSocketTransport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("MoqSocketTransport").finish_non_exhaustive()
    }
}

impl fmt::Debug for RpcServer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RpcServer").finish_non_exhaustive()
    }
}

#[cfg(test)]
#[path = "test.rs"]
mod test;
