//! Motion control of `up`: the teleop lease, the RPC fence that follows it, and the `/cmd_vel` writer that they gate.
use super::*;
use moq_ros_dds::{BridgeError, CommandResult};

pub(super) enum Input {
    Lost,
    Command(Result<CommandMessage, CliError>),
}

/// A queued release must not turn a known link loss into an unlatched stop.
/// Keep the bias local to motion so busy command paths can't starve discovery.
pub(super) async fn input(
    relay: &mut relay::Relay,
    commands: &mut tokio::sync::mpsc::Receiver<Result<CommandMessage, CliError>>,
) -> Result<Input, CliError> {
    tokio::select! {
        biased;
        lost = relay.lost() => lost.map(|_| Input::Lost)
            .map_err(|error| session_error(format!("up connection closed: {error}"))),
        Some(command) = commands.recv() => Ok(Input::Command(command)),
    }
}

/// How long a stopping bridge waits for the last `/cmd_vel` to be acknowledged. RustDDS repeats an unacknowledged sample
/// every 100 ms, so this allows for a few losses. `main` adds its own `SHUTDOWN`, and Docker kills after 10 seconds.
const ACK_TIMEOUT: std::time::Duration = std::time::Duration::from_millis(500);

pub(super) struct Motion {
    pub bridge: LiveCommandBridge,
    pub gate: rpc::FenceGate,
    pub clock: moq_mux::Clock,
    pub robot: moq_net::Identity,
    pub leases: moq_json::snapshot::Producer<serde_json::Value>,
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
        if result.accepted
            && command.kind == CommandKind::Twist
            && let Some(writer) = self.writer.as_ref()
        {
            // An operator picks the encoding, so a bad one must not end the bridge.
            if let Err(error) = writer.write(command.payload) {
                eprintln!("moq-ros: dropping cmd_vel: {error}");
            }
        }
        self.publish()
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
        publish_lease_snapshot(
            &mut self.leases,
            &mut self.lease_clock,
            self.bridge.lease(),
            self.robot.as_str(),
        )
    }

    /// Write one zero Twist.
    pub fn stop(&mut self) -> Result<(), CliError> {
        if let Some(writer) = &self.writer {
            self.unsent_stop = true;
            writer.write(moq_ros_dds::zero_twist_payload())?;
            self.unsent_stop = false;
        }
        Ok(())
    }

    /// Leave the robot stopped, whatever ended the bridge. Nothing here fails, so the caller can report why it ended.
    pub async fn shutdown(&mut self) {
        let result = self.transition(LiveCommandBridge::shutdown);
        if result.accepted {
            // The relay may already be gone.
            let _ = self.publish();
        }
        if (result.emitted_zero_twist || self.unsent_stop)
            && let Err(error) = self.stop()
        {
            eprintln!("moq-ros: could not stop /cmd_vel: {error}");
        }
        // This also covers a stop that was written just before the bridge ended.
        self.wait_for_stop().await;
    }

    async fn wait_for_stop(&self) {
        if let Some(writer) = &self.writer
            && !writer.wait_for_ack(ACK_TIMEOUT).await
        {
            eprintln!("moq-ros: a /cmd_vel reader did not acknowledge the last command");
        }
    }
}

#[cfg(test)]
#[path = "motion_test.rs"]
mod test;
