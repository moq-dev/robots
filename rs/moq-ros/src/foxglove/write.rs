//! Only the operator chooses the command path. WebSocket IDs are local to
//! each socket and can refer only to validated catalog types or Twist.
use super::*;
use base64::Engine;
use futures_util::{future::BoxFuture, stream::FuturesUnordered};
use moq_ros_dds::{CatalogTopic, CmdVelFrame, CommandKind, CommandMessage, MAX_CMD_VEL_CDR_BYTES};
use rpc::{CausalFence, LeaseSnapshot, RpcFrame, RpcKind, RpcTransport};
use tokio::sync::{Mutex, MutexGuard};
use tokio::time::Instant;

const TWIST: &str = "geometry_msgs/msg/Twist";
const VELOCITY: &str = "/cmd_vel";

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
    owner: u64,
    rank: u8,
    teleop: bool,
    commands: Mutex<Commands>,
}

impl Access {
    pub fn command(path: Option<String>) -> Result<CommandMessage> {
        match path {
            Some(path) => CommandMessage::new(path, CommandKind::Claim, []),
            None => {
                CommandMessage::for_operator("", 0, &crate::operator_id()?, CommandKind::Claim, [])
            }
        }
        .map_err(session_error)
    }

    pub fn finish(self) -> Result<(origin::Route, moq_net::track::Finished)> {
        let commands = self.commands.into_inner();
        if let Some(velocity) = commands.velocity {
            velocity.finish();
        }
        Ok((
            commands.route,
            commands.track.finish().map_err(session_error)?,
        ))
    }

    pub fn new(
        origin: origin::Producer,
        remote: origin::Consumer,
        command: &CommandMessage,
        teleop: bool,
    ) -> Result<Self> {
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
        let velocity = if teleop {
            Some(
                route
                    .broadcast()
                    .create_datagrams(
                        "cmd_vel",
                        moq_net::datagram::Info::default()
                            .with_priority(120)
                            .with_timescale(moq_net::Timescale::MICRO),
                    )
                    .ok_or_else(|| session_error("velocity track already exists"))?,
            )
        } else {
            None
        };
        route.announce().map_err(session_error)?;
        Ok(Self {
            transport: rpc::MoqSocketTransport::new(origin, remote, &command.operator)
                .map_err(session_error)?,
            owner: moq_ros_dds::operator_key(&command.operator),
            rank: command.rank,
            teleop,
            commands: Mutex::new(Commands {
                route,
                track,
                velocity,
                clock: Default::default(),
                released: None,
            }),
        })
    }
}

struct Commands {
    route: origin::Route,
    track: moq_net::track::Producer,
    velocity: Option<moq_net::datagram::Producer>,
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

    // The robot rereads the newest command when the path reconnects, so leave
    // one that can't match any lease instead of a publish that would run again.
    fn publish(&mut self, value: Value, identity: &str) -> Result<()> {
        self.send(value)?;
        self.send(json!({"kind":"heartbeat","expected_broadcast_identity":identity,"expected_lease_epoch":0}))
    }

    fn twist(&mut self, epoch: u64, cdr: &[u8]) -> Result<()> {
        let velocity = self
            .velocity
            .as_mut()
            .filter(|v| v.priority().is_some())
            .ok_or_else(|| session_error("robot is not listening to cmd_vel"))?;
        let payload = CmdVelFrame::new(epoch, cdr)
            .and_then(|f| f.encode())
            .map_err(session_error)?;
        velocity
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
        if lease.ttl_ms < 3
            || self
                .commands
                .velocity
                .as_ref()
                .and_then(|v| v.priority())
                .is_none()
        {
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
        if ad.topic.rsplit('/').next() == Some("cmd_vel")
            || matches!(
                schema_name.as_str(),
                TWIST | "geometry_msgs/msg/TwistStamped"
            )
        {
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

pub(super) struct Writer<'a> {
    state: Option<State<'a>>,
    calls: FuturesUnordered<BoxFuture<'static, Message>>,
}

impl<'a> Writer<'a> {
    pub async fn new(bridge: &'a Bridge) -> Result<Self> {
        let state = if let Some(access) = &bridge.access {
            let mut reader = snapshots(&bridge.ros, "lease", 64 * 1024)?;
            let lease = crate::parse_rpc_lease(next(&mut reader).await?)?;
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
            calls: FuturesUnordered::new(),
        })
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
            let publication = Publication::new(graph, &ad, state.access.teleop)?;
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
            Some(reply) = self.calls.next(), if !self.calls.is_empty() => Ok(Some(reply)),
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
        if data.len() < 5 {
            return Err(session_error("short Foxglove message"));
        }
        let op = data.get_u8();
        let id = data.get_u32_le();
        match op {
            1 => self.writable()?.publish(id, data).map(|_| None),
            2 if data.len() >= 4 => {
                let call = data.get_u32_le();
                let failure = move |e: CliError| {
                    text(
                        json!({"op":"serviceCallFailure","serviceId":id,"callId":call,"message":e.to_string()}),
                    )
                };
                if self.calls.len() >= rpc::MAX_RPC_CONCURRENCY {
                    return Ok(Some(failure(session_error("too many service calls"))));
                }
                let request = match self
                    .writable()
                    .and_then(|state| state.dial(graph, id, data))
                {
                    Ok(request) => request,
                    Err(error) => return Ok(Some(failure(error))),
                };
                self.calls.push(Box::pin(async move {
                    respond(id, call, request).await.unwrap_or_else(failure)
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

    fn publish(&mut self, id: u32, data: Bytes) -> Result<()> {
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
            let publish = json!({"kind":"publish","expected_broadcast_identity":self.lease.broadcast_identity,
                "topic":topic.name,"type":topic.type_name,"type_hash":topic.type_hash,
                "payload_base64":base64::engine::general_purpose::STANDARD.encode(&data)});
            if let Some(motion) = &mut self.motion {
                return motion
                    .commands
                    .publish(publish, &self.lease.broadcast_identity);
            }
            self.access
                .commands
                .try_lock()
                .map_err(|_| session_error("command path in use"))?
                .publish(publish, &self.lease.broadcast_identity)
        } else {
            let motion = self
                .motion
                .as_mut()
                .ok_or_else(|| session_error("no active motion channel"))?;
            if let Stage::Granted(epoch) = motion.stage {
                motion.commands.twist(epoch, &data)
            } else {
                motion.latest = Some(data);
                Ok(())
            }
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
