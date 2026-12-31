//! draft-lcurley-moq-socket role layout. Each ROS endpoint is a service prefix.
//! The "ros-rpc" protocol carries one MRPC frame per MoQ frame, in one ordered,
//! scale-less group per direction. An empty frame followed by FIN closes a half.
use super::*;
use bytes::Bytes;
use moq_net::{Prefixes, StreamError, Timestamp, announce, broadcast, frame, group, origin, track};
use std::sync::{
    Weak,
    atomic::{AtomicBool, Ordering},
};
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use tokio::sync::{Semaphore, mpsc, oneshot};
use tokio::time::timeout;

const ACCEPTOR: &str = "robot";
const DIAL_AGE: u64 = 60; // socket draft's lower clock skew + queueing allowance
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

#[derive(Default)]
struct Admissions {
    accepted: BTreeMap<String, u64>,
    floor: Option<u64>,
}

impl Admissions {
    // A failed callback still consumes its session. Never evict a live entry to
    // make room, and never make an evicted one fresh again on a clock rollback.
    fn admit<'a>(
        &mut self,
        track: &'a str,
        incarnation: &str,
        now: u64,
    ) -> Result<&'a str, RpcError> {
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
        self.accepted.retain(|_, t| {
            if *t < now.saturating_sub(DIAL_AGE) {
                self.floor = Some(self.floor.unwrap_or_default().max(*t));
                false
            } else {
                true
            }
        });
        if self.floor.is_some_and(|floor| time <= floor) || self.accepted.contains_key(track) {
            return Err(RpcError::Replay);
        }
        if self.accepted.len() >= MAX_RPC_ACCEPTED_INCARNATIONS {
            return Err(RpcError::Busy);
        }
        self.accepted.insert(track.into(), time);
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
        let data = wire(frame.encode()?);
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
    callbacks: Arc<Mutex<BTreeMap<String, Weak<origin::Route>>>>,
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
            callbacks: Default::default(),
        })
    }

    fn callback(&self, path: &str) -> Result<Arc<origin::Route>, RpcError> {
        let mut callbacks = self.callbacks.lock().map_err(|_| RpcError::Closed)?;
        callbacks.retain(|_, route| route.strong_count() > 0);
        if let Some(route) = callbacks.get(path).and_then(Weak::upgrade) {
            return Ok(route);
        }
        if callbacks.len() >= MAX_RPC_CONCURRENCY {
            return Err(RpcError::Busy);
        }
        let route = Arc::new(self.origin.route(
            format!("{path}/.client/{}", self.dialer),
            origin::RouteOptions::hidden(),
        )?);
        callbacks.insert(path.into(), Arc::downgrade(&route));
        Ok(route)
    }

    async fn exchange(
        &self,
        path: String,
        request: RpcFrame,
        frames: mpsc::Sender<RpcFrame>,
        mut cancel: oneshot::Receiver<()>,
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
            let route = self.callback(&path)?;
            let track = route
                .broadcast()
                .reserve_unlisted_track(name.as_str())
                .ok_or(RpcError::Busy)?
                .accept(info());
            let mut writer = Writer::new(track);
            writer.send(&request)?;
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
        let mut count = 0;
        loop {
            let read = input.next();
            tokio::pin!(read);
            let frame = tokio::select! {
                result = &mut read => result?,
                _ = &mut cancel, if output.is_some() => {
                    let mut writer = output.take().ok_or(RpcError::Closed)?;
                    writer.send(&RpcFrame::new(RpcKind::ActionCancel, request.type_hash.clone(), request.fence.clone(), vec![])?)?;
                    let _closed = writer.finish()?;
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
            count += 1;
            // There is no valid request fence to echo on a missing-fence error.
            let fresh = frame.status.as_ref().is_some_and(|status| {
                status.code == RpcStatusCode::MissingFence
                    && status.lease.as_ref().is_some_and(|lease| {
                        frame.fence.expected_broadcast_identity == lease.broadcast_identity
                            && frame.fence.expected_lease_epoch == lease.lease_epoch
                    })
            });
            if count > MAX_RPC_FRAMES_PER_CALL
                || terminal
                || (!fresh && frame.fence != request.fence)
            {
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
                (RpcKind::ActionGoal, RpcKind::ActionResult, None) if accepted => terminal = true,
                _ => return Err(RpcError::InvalidFrame("unexpected RPC response")),
            }
            frames.send(frame).await.map_err(|_| RpcError::Closed)?;
        }
    }
}

impl RpcTransport for MoqSocketTransport {
    fn dial(&self, path: &str, request: RpcFrame) -> Result<RpcCall, RpcError> {
        validate_path(path)?;
        let this = self.clone();
        let path = path.to_owned();
        let limit = if request.kind == RpcKind::ActionGoal {
            MAX_CALL
        } else {
            HANDSHAKE + super::super::MAX_DDS_RPC_WAIT
        };
        Ok(RpcCall::spawn(move |tx, rx| async move {
            timeout(limit, this.exchange(path, request, tx, rx))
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
pub type RpcDisconnect = Arc<AtomicBool>;
pub type Handler =
    dyn Fn(RpcRequest, RpcResponseSender, RpcDisconnect) -> Result<(), RpcError> + Send + Sync;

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
struct ServerState {
    remote: origin::Consumer,
    handler: Arc<Handler>,
    gate: FenceGate,
    permits: Arc<Semaphore>,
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
                admissions: Default::default(),
                incarnation: format!("{:016x}", u64::from_be_bytes(random()?)),
            }),
            listeners: BTreeMap::new(),
        })
    }

    pub fn update(&mut self, paths: BTreeSet<String>) -> Result<(), RpcError> {
        if paths.len() > super::super::MAX_LOCAL_TOPICS {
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

struct Disconnect(RpcDisconnect);
impl Drop for Disconnect {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Release);
    }
}

impl ServerState {
    fn accept(self: &Arc<Self>, path: &str, request: track::Request) {
        let Ok(permit) = self.permits.clone().try_acquire_owned() else {
            request.reject(StreamError::App(1).into());
            return;
        };
        let Ok(dialer) = self
            .admissions
            .lock()
            .map_err(|_| RpcError::Closed)
            .and_then(|mut a| a.admit(request.name(), &self.incarnation, now()))
        else {
            request.reject(StreamError::App(2).into());
            return;
        };
        let dialer = dialer.to_owned();
        let state = self.clone();
        let path = path.to_owned();
        tokio::spawn(async move {
            if let Err(error) = state.serve(path, dialer, request, permit).await {
                eprintln!("moq-ros: RPC failed: {error}");
            }
        });
    }

    async fn serve(
        &self,
        path: String,
        dialer: String,
        request: track::Request,
        permit: tokio::sync::OwnedSemaphorePermit,
    ) -> Result<(), RpcError> {
        let callback = format!("{path}/.client/{dialer}");
        let mut following = self.remote.follow(&callback, None)?;
        let mut demand = request.demand();
        let handshake = async {
            // A previous process using the same authorized id can be in the
            // process of withdrawing its callback. Follow routing changes until
            // this exact track is served. Never repeat admission or dispatch.
            let mut input = loop {
                let peer = match following.available().await {
                    Ok(Some(peer)) => peer,
                    Ok(None) | Err(moq_net::Error::Stream(StreamError::Unroutable)) => continue,
                    Err(error) => return Err(error.into()),
                };
                match Reader::subscribe(&peer, request.name()).await {
                    Ok(input) => break input,
                    Err(RpcError::Unroutable) => continue,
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
                request.reject(StreamError::App(3).into());
                return Err(e);
            }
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
        let disconnected = Disconnect(Arc::new(AtomicBool::new(false)));
        let flag = disconnected.0.clone();
        let handler = self.handler.clone();
        let worker = tokio::task::spawn_blocking(move || {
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
        });
        let mut count = 0;
        let responses = async {
            while let Some(response) = receiver.recv().await {
                count += 1;
                if count > MAX_RPC_FRAMES_PER_CALL {
                    return Err(RpcError::TooLarge);
                }
                output.send(&response)?;
            }
            worker.await.map_err(|_| RpcError::Closed)??;
            let _ = output.finish()?;
            Ok(())
        };
        let watch = async {
            if action {
                match input.next().await? {
                    Some(frame) if frame.kind == RpcKind::ActionCancel => {
                        disconnected.0.store(true, Ordering::Release)
                    }
                    Some(_) => return Err(RpcError::InvalidFrame("expected action cancel")),
                    None => {}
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
