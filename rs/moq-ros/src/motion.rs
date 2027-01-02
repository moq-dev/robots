//! Motion control of `up`: the teleop lease, the RPC fence that follows it, and the `/cmd_vel` writer that they gate.
use super::*;
use moq_ros_dds::{BridgeError, CommandResult};
use moq_ros_zenoh::StopState;
use std::collections::{BTreeMap, VecDeque};

#[derive(Default)]
struct VelocityQueueState {
    next_id: u64,
    pending: BTreeMap<u64, Result<CommandMessage, CliError>>,
    order: VecDeque<u64>,
    closed: bool,
}

struct VelocityShared {
    state: std::sync::Mutex<VelocityQueueState>,
    wake: tokio::sync::Notify,
}

/// Factory for per-command-path latest-wins velocity slots.
///
/// Each active `.ros/cmd/**` route gets its own isolated slot so an unleased
/// operator flooding `cmd_vel` datagrams cannot backpressure reliable lease/E-stop
/// commands or overwrite the active lease holder's latest velocity setpoint.
#[derive(Clone)]
pub(super) struct VelocitySlots {
    shared: Arc<VelocityShared>,
}

/// Latest-wins velocity sender bound to one command path.
pub(super) struct VelocitySlot {
    shared: Arc<VelocityShared>,
    id: u64,
}

/// Round-robin receiver across all command paths with pending velocity frames.
pub(super) struct VelocityReceiver {
    shared: Arc<VelocityShared>,
}

pub(super) fn velocity_slots() -> (VelocitySlots, VelocityReceiver) {
    let shared = Arc::new(VelocityShared {
        state: std::sync::Mutex::new(VelocityQueueState::default()),
        wake: tokio::sync::Notify::new(),
    });
    (
        VelocitySlots {
            shared: shared.clone(),
        },
        VelocityReceiver { shared },
    )
}

impl VelocitySlots {
    pub fn slot(&self) -> VelocitySlot {
        let mut state = self
            .shared
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let id = state.next_id;
        state.next_id = state.next_id.wrapping_add(1);
        VelocitySlot {
            shared: self.shared.clone(),
            id,
        }
    }
}

impl VelocitySlot {
    /// Overwrite this command path's pending velocity command without blocking.
    /// Returns `false` once the receiver has been dropped.
    pub fn send(&self, command: Result<CommandMessage, CliError>) -> bool {
        let mut state = self
            .shared
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if state.closed {
            return false;
        }
        let was_empty = state.pending.insert(self.id, command).is_none();
        if was_empty {
            state.order.push_back(self.id);
            self.shared.wake.notify_one();
        }
        true
    }
}

impl Drop for VelocitySlot {
    fn drop(&mut self) {
        let mut state = self
            .shared
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if state.pending.remove(&self.id).is_some() {
            state.order.retain(|&id| id != self.id);
        }
    }
}

impl VelocityReceiver {
    pub fn try_recv(&self) -> Option<Result<CommandMessage, CliError>> {
        let mut state = self
            .shared
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        while let Some(id) = state.order.pop_front() {
            if let Some(command) = state.pending.remove(&id) {
                return Some(command);
            }
        }
        None
    }

    pub async fn recv(&mut self) -> Option<Result<CommandMessage, CliError>> {
        loop {
            let notified = self.shared.wake.notified();
            tokio::pin!(notified);
            notified.as_mut().enable();
            if let Some(command) = self.try_recv() {
                return Some(command);
            }
            notified.await;
        }
    }

    #[cfg(test)]
    pub fn is_empty(&self) -> bool {
        self.shared
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .pending
            .is_empty()
    }
}

impl Drop for VelocityReceiver {
    fn drop(&mut self) {
        let mut state = self
            .shared
            .state
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        state.closed = true;
        state.pending.clear();
        state.order.clear();
    }
}

pub(super) enum Input {
    Lost,
    StopFailed(String),
    Control(Result<CommandMessage, CliError>),
    Velocity(Result<CommandMessage, CliError>),
}

/// A queued release must not turn a known link loss into an unlatched stop,
/// and reliable lease/E-stop commands always preempt velocity datagrams.
/// Keep the bias local to motion so busy command paths can't starve discovery.
pub(super) async fn input(
    relay: &mut relay::Relay,
    motion: &Motion,
    controls: &mut tokio::sync::mpsc::Receiver<Result<CommandMessage, CliError>>,
    velocities: &mut VelocityReceiver,
) -> Result<Input, CliError> {
    tokio::select! {
        biased;
        lost = relay.lost() => lost.map(|_| Input::Lost)
            .map_err(|error| session_error(format!("up connection closed: {error}"))),
        error = motion.stop_failed() => Ok(Input::StopFailed(error)),
        Some(command) = controls.recv() => Ok(Input::Control(command)),
        Some(command) = velocities.recv() => Ok(Input::Velocity(command)),
    }
}

/// How long a stopping bridge waits for the last `/cmd_vel` to be acknowledged. RustDDS repeats an unacknowledged sample
/// every 100 ms, so this allows for a few losses. `main` adds its own `SHUTDOWN`, and Docker kills after 10 seconds.
pub(super) const ACK_TIMEOUT: std::time::Duration = std::time::Duration::from_millis(500);

pub(super) struct Motion {
    pub bridge: LiveCommandBridge,
    pub gate: rpc::FenceGate,
    pub clock: moq_mux::Clock,
    pub robot: moq_net::Identity,
    pub leases: Option<moq_json::snapshot::Producer<serde_json::Value>>,
    pub finished_leases: Option<moq_json::snapshot::Finished<serde_json::Value>>,
    pub lease_clock: MonotonicTimestamp,
    pub writer: Option<graph::Writer>,
    /// A zero Twist could not be written, which ends the bridge. The lease is gone by then, so only this asks for another.
    pub unsent_stop: bool,
}

impl Motion {
    pub async fn relay_lost(&mut self) -> Result<(), CliError> {
        if self
            .transition(LiveCommandBridge::shutdown)
            .emitted_zero_twist
        {
            self.stop()?;
            self.publish()?;
            self.wait_for_stop().await;
        }
        Ok(())
    }

    pub fn apply(&mut self, command: &CommandMessage) -> Result<CommandResult, BridgeError> {
        self.transition(|bridge, now| bridge.apply(command, now))
    }

    /// Read-only fast path for 50 Hz `/cmd_vel` Twists: validates against the
    /// proven Rattle lease kernel without locking `FenceGate`, iterating
    /// `active_actions`, or publishing unchanged `ros/lease` snapshots.
    pub fn apply_twist(&self, command: Result<CommandMessage, CliError>) -> Result<(), CliError> {
        let command = match command {
            Ok(command) => command,
            Err(error) => {
                eprintln!("moq-ros: dropping malformed command: {error}");
                return Ok(());
            }
        };
        let accepted = match self
            .bridge
            .admit_twist(&command, bridge_millis(&self.clock))
        {
            Ok(accepted) => accepted,
            Err(error) => {
                eprintln!("moq-ros: dropping unauthorized command: {error}");
                return Ok(());
            }
        };
        if accepted && let Some(writer) = self.writer.as_ref() {
            // An operator picks the encoding, so a bad one must not end the bridge.
            if let Err(error) = writer.write(command.payload) {
                eprintln!("moq-ros: dropping cmd_vel: {error}");
            }
        }
        Ok(())
    }

    /// The kernel uses whole milliseconds and admits the last millisecond of the TTL.
    /// Recheck on the broadcast clock after waking: it can slew relative to monotonic time.
    pub async fn expired(&self) {
        let Some(at) = self.bridge.expires_at_ms() else {
            return std::future::pending().await;
        };
        loop {
            let now = kio::clock::now();
            let remaining = at
                .saturating_mul(1000)
                .saturating_sub(self.clock.now().value());
            if remaining == 0 {
                return;
            }
            kio::clock::sleep_until(
                now.saturating_add(std::time::Duration::from_micros(remaining)),
            )
            .await;
        }
    }

    pub fn expire(&mut self) -> Result<(), CliError> {
        let result = self.transition(LiveCommandBridge::tick);
        if result.accepted {
            if result.emitted_zero_twist {
                self.stop()?;
            }
            self.publish()?;
        }
        Ok(())
    }

    pub fn command(&mut self, command: Result<CommandMessage, CliError>) -> Result<(), CliError> {
        let command = match command {
            Ok(command) => command,
            Err(error) => {
                eprintln!("moq-ros: dropping malformed command: {error}");
                return Ok(());
            }
        };
        if command.kind == CommandKind::Twist {
            return self.apply_twist(Ok(command));
        }
        let result = match self.apply(&command) {
            Ok(result) => result,
            Err(error) => {
                eprintln!("moq-ros: dropping unauthorized command: {error}");
                return Ok(());
            }
        };
        if result.emitted_zero_twist {
            self.stop()?;
        }
        self.publish()
    }

    pub async fn stop_failed(&self) -> String {
        match &self.writer {
            Some(writer) => writer.stop_failed().await,
            None => std::future::pending().await,
        }
    }

    pub fn has_unsent_stop(&self) -> bool {
        self.unsent_stop
            || matches!(
                self.writer.as_ref().map(graph::Writer::stop_state),
                Some(StopState::InFlight | StopState::Failed)
            )
    }

    fn transition<T>(&mut self, apply: impl FnOnce(&mut LiveCommandBridge, u64) -> T) -> T {
        self.gate.transition(|| {
            let result = apply(&mut self.bridge, bridge_millis(&self.clock));
            let lease = rpc_lease_snapshot(self.bridge.lease(), self.robot.as_str());
            (result, lease)
        })
    }

    /// Publish the current lease to remote operators.
    pub fn publish(&mut self) -> Result<(), CliError> {
        let Some(leases) = self.leases.as_mut() else {
            return Ok(());
        };
        publish_lease_snapshot(
            leases,
            &mut self.lease_clock,
            self.bridge.lease(),
            self.robot.as_str(),
        )
    }

    /// Write one zero Twist.
    pub fn stop(&mut self) -> Result<(), CliError> {
        if let Some(writer) = &self.writer {
            self.unsent_stop = true;
            writer.write_stop(moq_ros_dds::zero_twist_payload())?;
            self.unsent_stop = false;
        }
        Ok(())
    }

    /// Leave the robot stopped, whatever ended the bridge. Nothing here fails, so the caller can report why it ended.
    pub async fn shutdown(&mut self) {
        self.gate.close();
        let result = self.transition(LiveCommandBridge::shutdown);
        let writer_failed = matches!(
            self.writer.as_ref().map(graph::Writer::stop_state),
            Some(StopState::Failed)
        );
        if result.accepted || self.has_unsent_stop() {
            // The relay may already be gone.
            let _ = self.publish();
        }
        if let Some(leases) = self.leases.take() {
            self.finished_leases = leases.finish().ok();
        }
        if (result.emitted_zero_twist || self.unsent_stop || writer_failed)
            && let Err(error) = self.stop()
        {
            eprintln!("moq-ros: could not stop /cmd_vel: {error}");
        }
        // This also covers a stop that was written just before the bridge ended.
        self.wait_for_stop().await;
    }

    async fn wait_for_stop(&mut self) {
        if let Some(writer) = &self.writer
            && !writer.wait_for_ack(ACK_TIMEOUT).await
        {
            if matches!(writer.stop_state(), StopState::InFlight | StopState::Failed) {
                self.unsent_stop = true;
            }
            eprintln!("moq-ros: a /cmd_vel reader did not acknowledge the last command");
        }
    }
}

#[cfg(test)]
#[path = "motion_test.rs"]
mod test;
