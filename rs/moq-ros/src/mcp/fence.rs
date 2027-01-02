//! Ownership changes and velocity use separate reliable and datagram tracks.
//! Never hold the command writer lock while waiting for a lease echo. E-stop
//! must be able to pass a pending claim or an active movement.
use super::*;
use moq_ros_dds::{CmdVelFrame, operator_key};
use moq_ros_rattle::CompiledSchema;
use tokio::time::Instant;

#[derive(Debug)]
struct Refusal(Value);
impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.0.fmt(f)
    }
}
impl std::error::Error for Refusal {}

pub(super) fn error_data(error: &anyhow::Error) -> Value {
    error
        .downcast_ref::<Refusal>()
        .map(|e| e.0.clone())
        .unwrap_or_else(|| json!({"code":"REQUEST_FAILED","message":error.to_string()}))
}

pub(super) fn reject(code: &str, lease: &Lease) -> anyhow::Error {
    Refusal(json!({"code":code,"lease":lease})).into()
}
pub(super) fn status(status: rpc::RpcStatus) -> anyhow::Error {
    let mut data = json!(status);
    data["untrusted"] = json!(true);
    Refusal(data).into()
}

pub(super) fn token(lease: &Lease) -> Value {
    json!({"broadcast_identity":lease.broadcast_identity,"lease_epoch":lease.lease_epoch})
}

pub(super) fn historical(data: &mut Value) {
    data["fence"] = Value::Null;
    data["fence_reason"] = json!("HISTORICAL");
}

impl Robot {
    pub(super) async fn lease(&self) -> Result<Lease> {
        Ok(crate::LeaseReader::new(&self.ros)?.snapshot().await?.value)
    }
    pub(super) fn live(&self, lease: &Lease) -> bool {
        self.ros
            .info()
            .identity
            .as_ref()
            .is_some_and(|id| !id.is_minted() && id.as_str() == lease.broadcast_identity)
    }

    pub(super) async fn observe(
        &self,
        data: &mut Value,
        before: &Lease,
        oldest_us: Option<u64>,
    ) -> Result<()> {
        if !self.live(before) {
            historical(data);
            return Ok(());
        }
        let sample = crate::LeaseReader::new(&self.ros)?.snapshot().await?;
        let after = sample.value;
        // changed_at rounds down to milliseconds. Within that millisecond
        // the lease frame itself is an upper bound on the transition time.
        let published = resources::micros(sample.at)?;
        let boundary = before.changed_at.saturating_mul(1000);
        let earliest = if before.lease_epoch == 0 {
            boundary
        } else {
            published.clamp(boundary, boundary.saturating_add(1000))
        };
        let reason = if before.broadcast_identity != after.broadcast_identity
            || before.lease_epoch != after.lease_epoch
        {
            "LEASE_CHANGED_DURING_READ"
        } else if oldest_us.is_none_or(|ts| ts < earliest) {
            "PREDATES_LEASE_TRANSITION"
        } else {
            data["fence"] = token(before);
            return Ok(());
        };
        data["fence"] = Value::Null;
        data["fence_reason"] = json!(reason);
        Ok(())
    }

    pub(super) fn check(
        &self,
        lease: &Lease,
        args: &Value,
        clear: bool,
    ) -> Result<rpc::CausalFence> {
        let expected = &args["fence"];
        let reason = if !self.live(lease) {
            "HISTORICAL"
        } else if expected["broadcast_identity"] != lease.broadcast_identity {
            "ROBOT_RESTARTED"
        } else if lease.estop && !clear {
            "ESTOP_ACTIVE"
        } else if lease.owner != 0 {
            "LEASE_HELD"
        } else if expected["lease_epoch"] != lease.lease_epoch
            || expected
                .get("deadline_ms")
                .is_some_and(|d| d.as_u64().is_none_or(|d| crate::now_millis() >= d))
        {
            "STALE_FENCE"
        } else {
            return Ok(rpc::CausalFence::new(
                &lease.broadcast_identity,
                lease.lease_epoch,
            )?);
        };
        Err(reject(reason, lease))
    }
}

struct Writer {
    track: track::Producer,
    velocity: moq_net::datagram::Producer,
    clock: crate::MonotonicTimestamp,
    last_control: Option<moq_net::Timestamp>,
    // The latest command is a stop that the robot has not echoed.
    stopping: bool,
}

impl Writer {
    fn send(&mut self, command: Value) -> Result<moq_net::Timestamp> {
        let time = self.clock.next()?;
        let stopping = command["kind"] == "estop";
        self.track.write_frame(moq_net::frame::Frame::new(
            time,
            crate::command_bytes(command)?,
        ))?;
        self.last_control = Some(time);
        self.stopping = stopping;
        Ok(time)
    }
}

fn command(kind: &str, identity: &str, epoch: Option<u64>, grant_id: Option<u64>) -> Value {
    let mut command = json!({"kind":kind,"expected_broadcast_identity":identity});
    if let Some(epoch) = epoch {
        command["expected_lease_epoch"] = json!(epoch);
    }
    if let Some(grant_id) = grant_id {
        command["grant_id"] = json!(grant_id);
    }
    command
}

pub(super) struct Commands {
    _route: origin::Route,
    writer: Mutex<Writer>,
    used: Mutex<Instant>,
}

impl Commands {
    fn new(bridge: &Bridge, path: String) -> Result<Self> {
        let route = bridge
            .outbound
            .route(path, origin::RouteOptions::hidden())?;
        let track = route
            .broadcast()
            .create_track(
                "lease",
                track::Info::default()
                    .with_priority(127)
                    .with_timescale(moq_net::Timescale::MICRO)
                    .with_max_age(None),
            )
            .context("duplicate command path")?;
        let velocity = route
            .broadcast()
            .create_datagrams(
                "cmd_vel",
                moq_net::datagram::Info::default()
                    .with_priority(120)
                    .with_timescale(moq_net::Timescale::MICRO),
            )
            .context("duplicate velocity track")?;
        route.announce()?;
        Ok(Self {
            _route: route,
            writer: Mutex::new(Writer {
                track,
                velocity,
                clock: Default::default(),
                last_control: None,
                stopping: false,
            }),
            used: Mutex::new(Instant::now()),
        })
    }
    // A robot that returns must still read a stop it never echoed.
    fn idle(self: &Arc<Self>) -> bool {
        Arc::strong_count(self) == 1
            && self.used.lock().elapsed() >= crate::MAX_DDS_ACTION_WAIT
            && !self.writer.lock().stopping
    }
    pub(super) fn finish(&self) -> Result<track::Finished> {
        let w = self.writer.lock();
        w.velocity.clone().finish();
        Ok(w.track.clone().finish()?)
    }
    async fn ready(&self, motion: bool) -> Result<()> {
        let (mut demand, mut velocity) = {
            let w = self.writer.lock();
            (w.track.demand(), w.velocity.clone())
        };
        while !demand.wanted() {
            demand.wanted_changed().await?;
        }
        if motion {
            while velocity.priority_changed().await.is_none() {}
        }
        Ok(())
    }
    pub(super) fn control(
        &self,
        kind: &str,
        identity: &str,
        epoch: Option<u64>,
        grant_id: Option<u64>,
    ) -> Result<moq_net::Timestamp> {
        let command = command(kind, identity, epoch, grant_id);
        self.writer.lock().send(command)
    }
    // Renew or release a claim. A stop already ends the claim, and must stay
    // the latest command until the robot echoes it.
    fn claimed(&self, kind: &str, identity: &str, epoch: Option<u64>, grant_id: u64) -> Result<()> {
        let mut w = self.writer.lock();
        if !w.stopping {
            w.send(command(kind, identity, epoch, Some(grant_id)))?;
        }
        Ok(())
    }
    // A returning robot reads the latest command. Once the stop is echoed,
    // leave a heartbeat no grant can match, unless a newer command won.
    pub(super) fn answered_stop(&self, time: moq_net::Timestamp, identity: &str) -> Result<()> {
        let mut w = self.writer.lock();
        if w.last_control == Some(time) {
            w.send(json!({"kind":"heartbeat","expected_broadcast_identity":identity,"expected_lease_epoch":0}))?;
        }
        Ok(())
    }
    fn twist(&self, epoch: u64, payload: &[u8]) -> Result<()> {
        let frame = CmdVelFrame::new(epoch, payload)?.encode()?;
        let mut w = self.writer.lock();
        ensure!(w.velocity.priority().is_some(), "velocity subscriber lost");
        let time = w.clock.next()?;
        Ok(w.velocity
            .write(moq_net::datagram::Datagram::new(time, frame))?)
    }
}

// Armed before the first await after sending a claim, even when its echo
// never arrives. Only send velocity once the robot confirms the rank and epoch.
struct Motion<'a> {
    commands: &'a Commands,
    identity: &'a str,
    grant_id: u64,
    epoch: Option<u64>,
    armed: bool,
}
impl Motion<'_> {
    fn stop(&mut self) -> Result<()> {
        let zero = self.epoch.map_or(Ok(()), |epoch| {
            self.commands
                .twist(epoch, &moq_ros_dds::zero_twist_payload())
        });
        self.commands
            .claimed("release", self.identity, self.epoch, self.grant_id)?;
        self.armed = false;
        zero
    }
}
impl Drop for Motion<'_> {
    fn drop(&mut self) {
        if self.armed
            && let Err(e) = self.stop()
        {
            eprintln!("MCP stop: {e}")
        }
    }
}

fn velocity(args: &Value) -> Result<Vec<u8>> {
    let vector = |name: &str, axis: &str| {
        let v = &args[name];
        if v.is_number() {
            let mut xyz = json!({"x":0,"y":0,"z":0});
            xyz[axis] = v.clone();
            xyz
        } else {
            v.clone()
        }
    };
    let schema = CompiledSchema::new(
        "geometry_msgs/msg/Twist",
        "Vector3 linear\nVector3 angular\n",
        "geometry_msgs/msg/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n",
    )?;
    Ok(schema.encode(
        &json!({"linear":vector("linear","x"),"angular":vector("angular","z")}).to_string(),
    )?)
}

/// The command path of one robot, which stays open between calls. Opening
/// another drops those that no call used for as long as an idle session lives.
pub(super) fn commands(bridge: &Bridge, prefix: &str, path: &str) -> Result<Arc<Commands>> {
    let mut map = bridge.commands.lock();
    if let Some(commands) = map.get(prefix) {
        *commands.used.lock() = Instant::now();
        return Ok(commands.clone());
    }
    map.retain(|_, commands| !commands.idle());
    ensure!(map.len() < crate::MAX_LOCAL_TOPICS, "command path limit");
    let path = if prefix.is_empty() {
        path.to_owned()
    } else {
        format!("{prefix}/{path}")
    };
    let commands = Arc::new(Commands::new(bridge, path)?);
    map.insert(prefix.to_owned(), commands.clone());
    Ok(commands)
}

async fn changed(reader: &mut crate::LeaseReader, base: &Lease) -> Result<Lease> {
    loop {
        let current = reader.snapshot().await?.value;
        if current.broadcast_identity != base.broadcast_identity {
            return Err(reject("ROBOT_RESTARTED", &current));
        }
        if current.lease_epoch != base.lease_epoch {
            return Ok(current);
        }
    }
}

fn lost(lease: &Lease) -> anyhow::Error {
    reject(
        if lease.estop {
            "ESTOP_ACTIVE"
        } else if lease.owner != 0 {
            "LEASE_HELD"
        } else {
            "STALE_FENCE"
        },
        lease,
    )
}

pub(super) async fn control(
    bridge: &Bridge,
    robot: &Robot,
    args: &Value,
    motion: bool,
) -> Result<Value> {
    let command = bridge.options.command.as_ref().context("teleop disabled")?;
    let _guard = if motion {
        let lock = bridge.interlock(&robot.prefix);
        match lock.clone().try_write_owned() {
            Ok(guard) => Some(guard),
            Err(_) => {
                let code = if lock.try_read().is_ok() {
                    "ACTION_IN_FLIGHT"
                } else {
                    "SESSION_TELEOP_BUSY"
                };
                return Err(reject(code, &robot.lease().await?));
            }
        }
    } else {
        None
    };
    let clear = args["action"] == "clear";
    let validate = |lease: &Lease| -> Result<()> {
        if !robot.live(lease) {
            return Err(reject("HISTORICAL", lease));
        }
        if motion || clear {
            ensure!(args.get("fence").is_some(), "a current fence is required");
            robot.check(lease, args, clear)?;
        }
        if clear && command.rank < lease.estop_rank {
            return Err(reject("INSUFFICIENT_RANK", lease));
        }
        if clear && !lease.estop {
            return Err(reject("STALE_FENCE", lease));
        }
        Ok(())
    };
    validate(&robot.lease().await?)?;
    let commands = commands(bridge, &robot.prefix, &command.path)?;
    let payload = motion.then(|| velocity(args)).transpose()?;
    commands.ready(motion).await?;
    // A new cursor reads the current state even if nothing changed during
    // ready(). Keep that cursor for the echo so no intervening epoch is lost.
    let mut reader = crate::LeaseReader::new(&robot.ros)?;
    let before = reader.snapshot().await?.value;
    validate(&before)?;
    let identity = &before.broadcast_identity;
    let epoch = before
        .lease_epoch
        .checked_add(1)
        .context("epoch exhausted")?;
    let result = if let Some(payload) = payload {
        let duration = Duration::from_millis(
            args["duration_ms"]
                .as_u64()
                .context("duration_ms required")?,
        );
        ensure!(
            duration <= Duration::from_millis(2000),
            "duration_ms is at most 2000"
        );
        let grant_id = crate::grant_id()?;
        commands.control("claim", identity, Some(before.lease_epoch), Some(grant_id))?;
        let mut movement = Motion {
            commands: &commands,
            identity,
            grant_id,
            epoch: None,
            armed: true,
        };
        let granted = changed(&mut reader, &before).await?;
        if granted.lease_epoch != epoch
            || granted.owner != operator_key(&command.operator)
            || granted.rank != command.rank
            || granted.estop
        {
            return Err(lost(&granted));
        }
        movement.epoch = Some(epoch);
        let deadline = Instant::now() + duration;
        // Renew three times per TTL, as `moq-ros pub` does, so the robot cannot
        // time the lease out and latch its E-stop while it moves.
        let renew = Duration::from_millis((before.ttl_ms / 3).max(1));
        let mut heartbeat = tokio::time::interval(renew);
        heartbeat.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        // Match the robot's 20 ms dispatch interval. Never catch up missed ticks.
        let mut tick = tokio::time::interval(Duration::from_millis(20));
        tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            tokio::select! {
                biased;
                current=changed(&mut reader,&granted)=>return Err(lost(&current?)),
                _=tokio::time::sleep_until(deadline)=>break,
                _=heartbeat.tick()=>{
                    commands.claimed("heartbeat", identity, Some(epoch), grant_id)?;
                }
                _=tick.tick()=>commands.twist(epoch,&payload)?
            }
        }
        movement.stop()?;
        let released = changed(&mut reader, &granted).await?;
        if released.owner != 0
            || released.estop
            || Some(released.lease_epoch) != epoch.checked_add(1)
        {
            return Err(lost(&released));
        }
        released
    } else {
        let sent = commands.control(
            if clear { "clear_estop" } else { "estop" },
            identity,
            clear.then_some(before.lease_epoch),
            None,
        )?;
        let mut echo = changed(&mut reader, &before).await?;
        if clear {
            if echo.estop || echo.lease_epoch != epoch {
                return Err(lost(&echo));
            }
        } else {
            // A concurrent claim or a weaker stop can arrive first.
            while !echo.estop || echo.estop_rank < command.rank {
                echo = changed(&mut reader, &echo).await?;
            }
            commands.answered_stop(sent, identity)?;
        }
        echo
    };
    Ok(json!({"lease":result,"fence":token(&result)}))
}
