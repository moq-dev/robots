//! Only the operator chooses the command path. WebSocket IDs are local to
//! each socket and can refer only to validated catalog types or Twist.
use super::*;
use futures_util::{future::BoxFuture, stream::FuturesUnordered};
use moq_ros_dds::{CatalogTopic, CmdVelFrame, CommandMessage, MAX_CMD_VEL_CDR_BYTES};
use rpc::{CausalFence, LeaseSnapshot, RpcFrame, RpcKind, RpcTransport};
use std::collections::VecDeque;
use tokio::sync::{Mutex, MutexGuard};
use tokio::time::Instant;

const TWIST: &str = "geometry_msgs/msg/Twist";
const VELOCITY: &str = "/cmd_vel";
const DEFAULT_MAX_DELAY: Duration = Duration::from_secs(5);

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
pub(super) struct Advertisement {
    id: u32,
    topic: String,
    encoding: String,
    schema_name: String,
}

pub(super) struct Access {
    transport: rpc::MoqSocketTransport,
    max_delay: Duration,
    owner: u64,
    rank: u8,
    commands: Option<Mutex<Commands>>,
}

impl Access {
    pub fn finish(self) -> Result<Option<(origin::Route, moq_net::track::Finished)>> {
        let Some(commands) = self.commands else {
            return Ok(None);
        };
        let commands = commands.into_inner();
        commands.velocity.finish();
        Ok(Some((
            commands.route,
            commands.track.finish().map_err(session_error)?,
        )))
    }

    pub fn new(
        origin: origin::Producer,
        remote: origin::Consumer,
        command: &CommandMessage,
        teleop: bool,
        max_delay: Option<Duration>,
    ) -> Result<Self> {
        let commands = teleop
            .then(|| Commands::open(&origin, command).map(Mutex::new))
            .transpose()?;
        Ok(Self {
            transport: rpc::MoqSocketTransport::new(origin, remote, &command.operator)
                .map_err(session_error)?,
            max_delay: max_delay.unwrap_or(DEFAULT_MAX_DELAY),
            owner: moq_ros_dds::operator_key(&command.operator),
            rank: command.rank,
            commands,
        })
    }
}

struct Commands {
    route: origin::Route,
    track: moq_net::track::Producer,
    velocity: moq_net::datagram::Producer,
    clock: crate::MonotonicTimestamp,
    released: Option<Release>,
}

/// The last claim this bridge gave up, whether or not the robot had granted it.
#[derive(Clone, Copy)]
struct Release {
    epoch: u64,
    /// A refused or lost claim may never be echoed, so stop waiting then.
    expires: Instant,
}

impl Commands {
    fn open(origin: &origin::Producer, command: &CommandMessage) -> Result<Self> {
        let route = origin
            .route(command.path.clone(), origin::RouteOptions::hidden())
            .map_err(session_error)?;
        let track = route
            .broadcast()
            .create_track(
                "lease",
                moq_net::track::Info::default()
                    .with_priority(127)
                    .with_timescale(moq_net::Timescale::MICRO)
                    .with_max_age(None),
            )
            .ok_or_else(|| session_error("command track already exists"))?;
        let velocity = route
            .broadcast()
            .create_datagrams(
                "cmd_vel",
                moq_net::datagram::Info::default()
                    .with_priority(120)
                    .with_timescale(moq_net::Timescale::MICRO),
            )
            .ok_or_else(|| session_error("velocity track already exists"))?;
        route.announce().map_err(session_error)?;
        Ok(Self {
            route,
            track,
            velocity,
            clock: Default::default(),
            released: None,
        })
    }

    fn send(&mut self, value: Value) -> Result<()> {
        if !self.track.demand().wanted() {
            return Err(session_error("robot is not listening to the command path"));
        }
        let payload = serde_json::to_vec(&value).map_err(session_error)?;
        self.track
            .write_frame(moq_net::frame::Frame::new(self.clock.next()?, payload))
            .map_err(session_error)
    }

    fn control(
        &mut self,
        kind: &str,
        identity: &str,
        epoch: Option<u64>,
        grant_id: u64,
    ) -> Result<()> {
        self.send(json!({"kind":kind,"expected_broadcast_identity":identity,"expected_lease_epoch":epoch,"grant_id":grant_id}))
    }

    fn twist(&mut self, epoch: u64, cdr: &[u8]) -> Result<()> {
        if self.velocity.priority().is_none() {
            return Err(session_error("robot is not listening to cmd_vel"));
        }
        let payload = CmdVelFrame::new(epoch, cdr)
            .and_then(|f| f.encode())
            .map_err(session_error)?;
        self.velocity
            .write(moq_net::datagram::Datagram::new(
                self.clock.next()?,
                payload,
            ))
            .map_err(session_error)
    }
}

// Holding this guard excludes a second WebSocket using the same relay grant.
// The release is ordered after the claim, even if the socket disappears while
// the grant is in flight. The robot emits a zero Twist on release or timeout.
struct Motion<'a> {
    commands: MutexGuard<'a, Commands>,
    identity: String,
    rank: u8,
    grant_id: u64,
    stage: Stage,
    latest: Option<Bytes>,
    heartbeat: Duration,
    deadline: Instant,
    ping: Option<Bytes>,
}

#[derive(Clone, Copy)]
enum Stage {
    /// Not claimed yet, since only an echo tells how the previous claim ended
    /// and so which epoch to claim from.
    Held,
    Claimed(u64),
    Granted(u64),
    /// The robot already ended this grant, so there is nothing to release.
    Lost,
}

impl Drop for Motion<'_> {
    fn drop(&mut self) {
        let (Stage::Claimed(epoch) | Stage::Granted(epoch)) = self.stage else {
            return;
        };
        let confirmed = matches!(self.stage, Stage::Granted(_)).then_some(epoch);
        match self
            .commands
            .control("release", &self.identity, confirmed, self.grant_id)
        {
            Ok(()) => {
                self.commands.released = Some(Release {
                    epoch,
                    expires: Instant::now() + self.heartbeat * 3,
                })
            }
            Err(e) => eprintln!("moq-ros foxglove: lease release failed: {e}"),
        }
    }
}

impl Motion<'_> {
    /// Claim from the newest epoch, or stay held until that is known.
    fn claim(&mut self, lease: &LeaseSnapshot, owner: u64) -> Result<()> {
        let unavailable = || session_error("motion path unavailable or already claimed");
        if lease.ttl_ms < 3 || self.commands.velocity.priority().is_none() {
            return Err(unavailable());
        }
        let base = match self.commands.released {
            Some(last) if lease.lease_epoch < last.epoch && Instant::now() < last.expires => {
                self.deadline = last.expires;
                return Ok(());
            }
            // Our release is ordered before this claim and advances the epoch,
            // so there is no need to wait for its echo too.
            Some(last)
                if lease.lease_epoch == last.epoch
                    && lease.owner == owner
                    && lease.rank == self.rank =>
            {
                last.epoch.checked_add(1)
            }
            _ if lease.owner == owner => return Err(unavailable()),
            _ => Some(lease.lease_epoch),
        };
        let exhausted = || session_error("lease epoch exhausted");
        let base = base.ok_or_else(exhausted)?;
        let epoch = base.checked_add(1).ok_or_else(exhausted)?;
        self.commands
            .control("claim", &self.identity, Some(base), self.grant_id)?;
        self.stage = Stage::Claimed(epoch);
        self.deadline = Instant::now() + self.heartbeat * 3;
        Ok(())
    }

    fn observe(&mut self, lease: &LeaseSnapshot, owner: u64) -> Result<()> {
        let epoch = match self.stage {
            Stage::Held if !lease.estop => return self.claim(lease, owner),
            Stage::Claimed(epoch) if lease.lease_epoch < epoch && !lease.estop => return Ok(()),
            Stage::Claimed(epoch) | Stage::Granted(epoch)
                if !lease.estop
                    && lease.lease_epoch == epoch
                    && lease.owner == owner
                    && lease.rank == self.rank =>
            {
                epoch
            }
            _ => {
                self.stage = Stage::Lost;
                return Err(session_error("motion lease lost"));
            }
        };
        if let Stage::Claimed(_) = self.stage {
            self.deadline = Instant::now() + self.heartbeat;
            self.stage = Stage::Granted(epoch);
        }
        if let Some(cdr) = self.latest.take() {
            self.commands.twist(epoch, &cdr)?;
        }
        Ok(())
    }

    // When a blocked socket must give up control, a third of the TTL before the
    // robot would time the lease out and latch its E-stop.
    fn limit(&self) -> Option<Instant> {
        match self.stage {
            Stage::Claimed(_) => Some(self.deadline - self.heartbeat),
            Stage::Granted(_) => Some(self.deadline + self.heartbeat),
            Stage::Held | Stage::Lost => None,
        }
    }

    fn tick(&mut self, lease: &LeaseSnapshot, owner: u64) -> Result<Option<Message>> {
        let epoch = match self.stage {
            Stage::Held => return self.claim(lease, owner).map(|()| None),
            Stage::Granted(epoch) if self.ping.is_none() => epoch,
            _ => {
                return Err(session_error("motion grant or WebSocket heartbeat missing"));
            }
        };
        self.commands
            .control("heartbeat", &self.identity, Some(epoch), self.grant_id)?;
        self.deadline = Instant::now() + self.heartbeat;
        let mut nonce = [0; 8];
        getrandom::fill(&mut nonce).map_err(session_error)?;
        let ping = Bytes::copy_from_slice(&nonce);
        self.ping = Some(ping.clone());
        Ok(Some(Message::Ping(ping)))
    }
}

struct Publication {
    topic: Option<CatalogTopic>,
    schema: CompiledSchema,
}

impl Publication {
    fn new(graph: &Graph, ad: &Advertisement, teleop: bool) -> Result<Self> {
        if ad.encoding != "cdr" {
            return Err(session_error("publishing requires cdr"));
        }
        // Lichtblick's stock Teleop panel uses the two-component ROS
        // spelling even when its WebSocket player writes ROS 2 CDR.
        let canonical;
        let schema_name = match ad.schema_name.split_once('/') {
            Some((package, name)) if !name.contains('/') => {
                canonical = format!("{package}/msg/{name}");
                &canonical
            }
            _ => &ad.schema_name,
        };
        if ad.topic == VELOCITY && schema_name == TWIST && teleop {
            // The robot's own Twist writer is not necessarily discovered as
            // an upstream telemetry topic. Never trust a client-supplied schema.
            let schema = CompiledSchema::new(
                TWIST,
                "geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular\n",
                "geometry_msgs/msg/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n",
            )
            .map_err(session_error)?;
            return Ok(Self {
                topic: None,
                schema,
            });
        }
        if crate::motion_topic(&ad.topic, schema_name) {
            return Err(session_error(
                "motion requires --allow-teleop and /cmd_vel Twist",
            ));
        }
        let doc = graph
            .document
            .as_ref()
            .ok_or_else(|| session_error("catalog unavailable"))?;
        let topic = doc
            .topics
            .iter()
            .find(|t| t.name == ad.topic && t.type_name == *schema_name)
            .ok_or_else(|| session_error("publication does not match a ROS topic"))?;
        if !topic.publishable {
            return Err(session_error(format!(
                "TopicNotPublishable: {}",
                topic.name
            )));
        }
        let entry = doc
            .types
            .iter()
            .find(|t| t.type_name == topic.type_name && t.type_hash == topic.type_hash)
            .ok_or_else(|| session_error("missing publication schema"))?;
        Ok(Self {
            topic: Some(topic.clone()),
            schema: cli::catalog_schema(entry, &entry.definition)?,
        })
    }
}

struct State<'a> {
    access: &'a Access,
    reader: Snapshots,
    lease: LeaseSnapshot,
    motion: Option<Motion<'a>>,
    publications: HashMap<u32, Publication>,
}

/// Allow one RPC window of binary frames per second (including motion),
/// with room for a single window arriving together after network jitter.
#[derive(Default)]
pub(super) struct WriteRate {
    next: Option<Instant>,
}

impl WriteRate {
    pub(super) fn admit(&mut self, now: Instant) -> Result<()> {
        let next = self.next.unwrap_or(now).max(now);
        if next >= now + Duration::from_secs(1) {
            return Err(session_error("Foxglove write rate exceeded"));
        }
        self.next = Some(next + Duration::from_secs(1) / rpc::MAX_RPC_CONCURRENCY as u32);
        Ok(())
    }
}

#[derive(Default)]
pub(super) struct Writer<'a> {
    state: Option<State<'a>>,
    calls: Calls,
    writes: WriteRate,
}

type Reply = BoxFuture<'static, Option<Message>>;

struct Pending {
    deadline: Instant,
    reply: Reply,
}

fn expired(topic: &str) -> Message {
    text(json!({"op":"status", "level":2,
        "message":format!("write to {topic} expired before dispatch (--max-delay)")}))
}

/// Preserve client order across channel IDs for the same topic. Keep the
/// other topics, services and teleop independent of its current reader ACK.
#[derive(Default)]
struct Calls {
    running: FuturesUnordered<BoxFuture<'static, (Option<String>, Option<Message>)>>,
    waiting: HashMap<String, VecDeque<Pending>>,
}

impl Calls {
    fn full(&self) -> bool {
        self.running.len() + self.waiting.values().map(VecDeque::len).sum::<usize>()
            >= rpc::MAX_RPC_CONCURRENCY
    }

    fn push(&mut self, name: String, write: Pending) {
        if let Some(queue) = self.waiting.get_mut(&name) {
            queue.push_back(write);
            return;
        }
        self.waiting.insert(name.clone(), VecDeque::new());
        self.start(name, write);
    }

    fn start(&self, name: String, write: Pending) {
        self.running.push(Box::pin(async move {
            // The first poll dials the RPC. Even a promoted write may have
            // expired while the socket was busy delivering another reply.
            let message = if Instant::now() >= write.deadline {
                Some(expired(&name))
            } else {
                write.reply.await
            };
            (Some(name), message)
        }));
    }

    async fn next(&mut self) -> Option<Message> {
        // Each client has one delay, so only queue heads can expire first.
        // Wake even if no in-flight RPC completes.
        let next = if let Some((name, queue, deadline)) = self
            .waiting
            .iter_mut()
            .filter_map(|(name, queue)| {
                let deadline = queue.front()?.deadline;
                Some((name, queue, deadline))
            })
            .min_by_key(|&(_, _, deadline)| deadline)
        {
            tokio::select! {
                _ = tokio::time::sleep_until(deadline) => {
                    queue.pop_front();
                    return Some(expired(name));
                }
                next = self.running.next() => next,
            }
        } else {
            self.running.next().await
        };
        let Some((topic, message)) = next else {
            return std::future::pending().await;
        };
        if let Some(name) = topic {
            if let Some(next) = self.waiting.get_mut(&name).and_then(VecDeque::pop_front) {
                self.start(name, next);
            } else {
                self.waiting.remove(&name);
            }
        }
        message
    }
}

impl<'a> Writer<'a> {
    pub async fn new(bridge: &'a Bridge) -> Result<Self> {
        let state = if let Some(access) = &bridge.access {
            let mut reader = snapshots(&bridge.ros, "lease", 64 * 1024)?;
            let lease = crate::parse_rpc_lease(next(&mut reader).await?)?;
            if !cli::live_robot(&bridge.ros, &lease) {
                return Ok(Self::default());
            }
            Some(State {
                access,
                reader,
                lease,
                motion: None,
                publications: HashMap::new(),
            })
        } else {
            None
        };
        Ok(Self {
            state,
            ..Self::default()
        })
    }

    pub fn enabled(&self) -> bool {
        self.state.is_some()
    }

    fn writable(&mut self) -> Result<&mut State<'a>> {
        let state = self
            .state
            .as_mut()
            .ok_or_else(|| session_error("read-only: use --allow-write"))?;
        if state.lease.estop {
            return Err(session_error("robot E-stop is latched"));
        }
        Ok(state)
    }

    pub fn refresh(&mut self, graph: &Graph) -> Result<()> {
        if let Some(state) = &self.state
            && let Some(doc) = &graph.document
            && state
                .publications
                .values()
                .filter_map(|p| p.topic.as_ref())
                .any(|t| !doc.topics.contains(t))
        {
            return Err(session_error("publication target changed"));
        }
        Ok(())
    }

    pub fn advertise(&mut self, graph: &Graph, channels: Vec<Advertisement>) -> Result<()> {
        // Accept channels during an E-stop, since a client advertises only once.
        // Each publish and motion claim checks it.
        let state = self
            .state
            .as_mut()
            .ok_or_else(|| session_error("read-only: use --allow-write"))?;
        if state.publications.len() + channels.len() > rpc::MAX_RPC_CONCURRENCY {
            return Err(session_error("too many publications"));
        }
        let mut additions = HashMap::new();
        let mut motion = false;
        for ad in channels {
            if additions.contains_key(&ad.id) || state.publications.contains_key(&ad.id) {
                return Err(session_error("duplicate publication ID"));
            }
            let publication = Publication::new(graph, &ad, state.access.commands.is_some())?;
            if publication.topic.is_none() {
                if motion || state.motion.is_some() {
                    return Err(session_error("duplicate motion channel"));
                }
                motion = true;
            }
            additions.insert(ad.id, publication);
        }
        if motion {
            if state.lease.estop {
                return Err(session_error("robot E-stop is latched"));
            }
            let commands = state
                .access
                .commands
                .as_ref()
                .ok_or_else(|| session_error("teleop disabled"))?
                .try_lock()
                .map_err(|_| session_error("another client controls motion"))?;
            let lease = &state.lease;
            let ttl = Duration::from_millis(lease.ttl_ms).min(crate::MAX_DDS_RPC_WAIT);
            let mut motion = Motion {
                commands,
                identity: lease.broadcast_identity.clone(),
                rank: state.access.rank,
                grant_id: crate::grant_id()?,
                stage: Stage::Held,
                latest: None,
                heartbeat: ttl / 3,
                deadline: Instant::now() + ttl,
                ping: None,
            };
            motion.claim(lease, state.access.owner)?;
            state.motion = Some(motion);
        }
        state.publications.extend(additions);
        Ok(())
    }

    pub fn unadvertise(&mut self, ids: Vec<u32>) -> Result<()> {
        let state = self
            .state
            .as_mut()
            .ok_or_else(|| session_error("read-only"))?;
        for id in ids {
            if state
                .publications
                .remove(&id)
                .is_some_and(|p| p.topic.is_none())
            {
                state.motion = None;
            }
        }
        Ok(())
    }

    pub fn limit(&self) -> Option<Instant> {
        self.state.as_ref()?.motion.as_ref().and_then(Motion::limit)
    }

    pub fn stop(&mut self) {
        if let Some(state) = &mut self.state {
            state.stop();
        }
    }

    pub fn pong(&mut self, data: &Bytes) {
        if let Some(motion) = self.state.as_mut().and_then(|state| state.motion.as_mut())
            && motion.ping.as_ref() == Some(data)
        {
            motion.ping = None;
        }
    }

    pub async fn event(&mut self) -> Result<Option<Message>> {
        let Some(state) = &mut self.state else {
            return std::future::pending().await;
        };
        let deadline = state.motion.as_ref().map(|m| m.deadline);
        let result = tokio::select! {
            lease = state.reader.next() => {
                let Some(lease) = lease.map_err(session_error)? else {
                    // A finished recording has no robot left to command.
                    state.stop();
                    self.state = None;
                    return Ok(Some(text(
                        json!({"op":"status","level":1,"message":"the robot's session ended: read-only"}),
                    )));
                };
                let lease = crate::parse_rpc_lease(lease.value)?;
                if lease.broadcast_identity != state.lease.broadcast_identity {
                    return Err(session_error("robot identity changed"));
                }
                state.lease = lease;
                state.motion.as_mut().map(|motion|
                    motion.observe(&state.lease,state.access.owner)
                ).transpose().map(|_| None)
            }
            _ = async {if let Some(deadline)=deadline {tokio::time::sleep_until(deadline).await}}, if deadline.is_some() => {
                state.motion.as_mut().map(|motion|
                    motion.tick(&state.lease, state.access.owner)
                ).transpose().map(Option::flatten)
            }
            reply = self.calls.next() => Ok(reply),
        };
        Ok(match result {
            Ok(reply) => reply,
            Err(error) => {
                state.stop();
                Some(text(
                    json!({"op":"status","level":2,"message":error.to_string()}),
                ))
            }
        })
    }

    pub fn binary(&mut self, graph: &Graph, mut data: Bytes) -> Result<Option<Message>> {
        let received = Instant::now();
        if data.len() < 5 {
            return Err(session_error("short Foxglove message"));
        }
        let op = data.get_u8();
        let id = data.get_u32_le();
        match op {
            1 => {
                if let Err(error) = self.writes.admit(received) {
                    if let Some(state) = &mut self.state
                        && state
                            .publications
                            .get(&id)
                            .is_some_and(|p| p.topic.is_none())
                    {
                        // The discarded frame may be the operator's final zero.
                        // Release even a pending claim and discard buffered motion.
                        state.stop();
                    }
                    return Err(error);
                }
                let full = self.calls.full();
                if let Some((name, write)) = self.writable()?.publish(id, data, full, received)? {
                    self.calls.push(name, write);
                }
                Ok(None)
            }
            2 if data.len() >= 4 => {
                let call = data.get_u32_le();
                let failure = move |e: CliError| {
                    text(
                        json!({"op":"serviceCallFailure","serviceId":id,"callId":call,"message":e.to_string()}),
                    )
                };
                if let Err(error) = self.writes.admit(Instant::now()) {
                    return Ok(Some(failure(error)));
                }
                if self.calls.full() {
                    return Ok(Some(failure(session_error("too many service calls"))));
                }
                let request = match self
                    .writable()
                    .and_then(|state| state.dial(graph, id, data))
                {
                    Ok(request) => request,
                    Err(error) => return Ok(Some(failure(error))),
                };
                self.calls.running.push(Box::pin(async move {
                    let reply = respond(id, call, request).await.unwrap_or_else(failure);
                    (None, Some(reply))
                }));
                Ok(None)
            }
            _ => Err(session_error(
                "unknown or malformed Foxglove binary operation",
            )),
        }
    }
}

impl State<'_> {
    fn stop(&mut self) {
        self.motion = None;
        self.publications
            .retain(|_, publication| publication.topic.is_some());
    }

    fn publish(
        &mut self,
        id: u32,
        data: Bytes,
        full: bool,
        received: Instant,
    ) -> Result<Option<(String, Pending)>> {
        let publication = self
            .publications
            .get(&id)
            .ok_or_else(|| session_error("unknown publication ID"))?;
        if data.len() > MAX_CMD_VEL_CDR_BYTES || !data.starts_with(&[0, 1]) {
            return Err(session_error("expected bounded little-endian CDR"));
        }
        publication
            .schema
            .decode_metadata(&data)
            .map_err(session_error)?;
        if let Some(topic) = &publication.topic {
            if full {
                return Err(session_error("too many pending RPCs"));
            }
            let deadline = received
                .checked_add(self.access.max_delay)
                .ok_or_else(|| session_error("--max-delay exceeds clock range"))?;
            let reply =
                rpc::cli::publish(&self.access.transport, topic, &self.lease, data.to_vec())?;
            let write = Pending {
                deadline,
                reply: Box::pin(async move {
                    let (level, message) = match reply.await {
                        Ok(message) if message.is_empty() => return None,
                        Ok(message) => (1, message),
                        Err(e) => (2, e.to_string()),
                    };
                    Some(text(json!({"op":"status","level":level,"message":message})))
                }),
            };
            Ok(Some((topic.name.clone(), write)))
        } else {
            let motion = self
                .motion
                .as_mut()
                .ok_or_else(|| session_error("no active motion channel"))?;
            if let Stage::Granted(epoch) = motion.stage {
                motion.commands.twist(epoch, &data)?;
            } else {
                motion.latest = Some(data);
            }
            Ok(None)
        }
    }

    fn dial(&self, graph: &Graph, id: u32, mut data: Bytes) -> Result<(rpc::RpcCall, String)> {
        if data.len() < 7 || data.get_u32_le() != 3 || !data.starts_with(b"cdr") {
            return Err(session_error("service calls require cdr"));
        }
        data.advance(3);
        let service = graph
            .services
            .get(&id)
            .ok_or_else(|| session_error("unknown service"))?;
        let entry = graph
            .document
            .as_ref()
            .and_then(|doc| {
                doc.types.iter().find(|t| {
                    t.type_name == service.request_type && t.type_hash == service.request_hash
                })
            })
            .ok_or_else(|| session_error("missing service request type"))?;
        cli::catalog_schema(entry, &entry.definition)?
            .decode_metadata(&data)
            .map_err(session_error)?;
        let fence = CausalFence::new(&self.lease.broadcast_identity, self.lease.lease_epoch)
            .map_err(session_error)?;
        let request = RpcFrame::new(
            RpcKind::ServiceRequest,
            &service.request_hash,
            fence,
            data.to_vec(),
        )
        .map_err(session_error)?;
        let path = rpc::service_track_path("", &service.name).map_err(session_error)?;
        let call = self
            .access
            .transport
            .dial(&path, request)
            .map_err(session_error)?;
        Ok((call, service.response_hash.clone()))
    }
}

async fn respond(id: u32, call: u32, request: (rpc::RpcCall, String)) -> Result<Message> {
    let (rpc, hash) = request;
    let response = rpc.single().await.map_err(session_error)?;
    if let Some(status) = response.status {
        return Err(session_error(status.message));
    }
    if response.type_hash != hash || response.kind != RpcKind::ServiceResponse {
        return Err(session_error("invalid ROS service response"));
    }
    let mut data = BytesMut::with_capacity(16 + response.payload.len());
    data.put_u8(3);
    data.put_u32_le(id);
    data.put_u32_le(call);
    data.put_u32_le(3);
    data.extend_from_slice(b"cdr");
    data.extend_from_slice(&response.payload);
    Ok(Message::Binary(data.freeze()))
}
