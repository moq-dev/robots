//! Follow gaps in service independently of broadcast identity.
use moq_net::{broadcast, origin};
use moq_tokio::connection::{Monitor, Observation, Phase};
use std::task::Poll;

pub(crate) struct Relay {
    monitor: Monitor,
    seen: Observation,
}

impl Relay {
    pub fn new(monitor: Monitor) -> Self {
        let seen = monitor.state();
        Self { monitor, seen }
    }

    async fn changed(&mut self) -> moq_tokio::Result<()> {
        self.seen = self.monitor.state_changed(self.seen.revision).await?;
        Ok(())
    }

    /// Only a gap in service increments disconnects, never a hitless handover.
    /// The phase can already be Connected again when we wake.
    pub async fn lost(&mut self) -> moq_tokio::Result<Option<moq_tokio::Error>> {
        let before = self.seen.disconnects;
        while self.seen.disconnects == before {
            self.changed().await?;
        }
        match &self.seen.phase {
            Phase::Disconnected { failure, .. } => Ok(failure.clone()),
            Phase::Closed {
                failure: Some(error),
                ..
            } => Err(error.clone()),
            _ => Ok(None),
        }
    }
}

/// A relay can re-announce the same robot before Following sees it leave.
/// Retire the old subscriptions even then, and resolve afresh on the live
/// connection. Ordinary robot replacements still go through Following.
pub(crate) struct Robots {
    relay: Relay,
    remote: origin::Consumer,
    following: Option<origin::Following>,
}

impl Robots {
    pub fn new(remote: origin::Consumer, monitor: Monitor) -> Self {
        Self {
            relay: Relay::new(monitor),
            remote,
            following: None,
        }
    }

    fn follow(&self) -> Result<origin::Following, moq_net::Error> {
        self.remote
            .follow(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
    }

    /// Resolve an initial MCP request only through the current announcements.
    /// Waiting for future announcements is reserved for established watches.
    pub async fn current(&mut self) -> Result<Option<broadcast::Consumer>, moq_net::Error> {
        let mut following = self.follow()?;
        let current = kio::wait(|w| match following.poll_available(w) {
            Poll::Pending => following.poll_synced(w).map(|()| Ok(None)),
            ready => ready,
        })
        .await?;
        self.following = Some(following);
        Ok(current)
    }

    pub async fn available(&mut self) -> moq_tokio::Result<Option<broadcast::Consumer>> {
        let following = match &mut self.following {
            Some(following) => following,
            None => {
                while !matches!(
                    self.relay.seen.phase,
                    Phase::Connected { .. } | Phase::Migrating { .. }
                ) {
                    self.relay.changed().await?;
                }
                self.following.insert(self.follow()?)
            }
        };
        tokio::select! {
            biased;
            lost = self.relay.lost() => {
                lost?;
                self.following = None;
                Ok(None)
            }
            robot = following.available() => Ok(robot?),
        }
    }
}
