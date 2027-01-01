//! A deterministic MoQ track model used by both bridge directions and tests.
//!
//! The public shape mirrors `moq-net`'s producer/consumer hierarchy.  Replacing
//! `MockRelay` with a `moq-tokio` session does not change the bridge reducer.

use crate::ros_bridge::{self as proven, Lease};
use std::collections::{BTreeMap, VecDeque};
use std::fmt;
use std::sync::{Arc, Mutex};

const MAX_TOPICS: usize = 4096;
const MAX_FRAMES_PER_TOPIC: usize = 4096;
const MAX_CATALOG_ENTRIES: usize = 4096;
/// Maximum raw CDR payload accepted on the newest-first cmd_vel track.
pub const MAX_CMD_VEL_CDR_BYTES: usize = 64 * 1024;
pub const CMD_VEL_FRAME_HEADER_BYTES: usize = 8;

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CatalogEntry {
    pub topic: String,
    pub type_name: String,
    pub type_hash: String,
    pub reliability: crate::dds::Reliability,
    pub durability: crate::dds::Durability,
    pub history_depth: u64,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TopicFrame {
    pub group_id: u64,
    pub frame_id: u64,
    pub topic: String,
    pub type_hash: String,
    pub writer_gid: u64,
    pub sequence: u64,
    pub payload: Vec<u8>,
    pub reliable: bool,
    pub source_bridge: u64,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct LeaseSnapshot {
    pub lease_epoch: u64,
    pub owner: u64,
    pub rank: u8,
    pub estop: bool,
    pub estop_rank: u8,
    pub changed_at: u64,
    pub ttl_ms: u64,
}

impl From<Lease> for LeaseSnapshot {
    fn from(value: Lease) -> Self {
        Self {
            lease_epoch: value.lease_epoch,
            owner: value.owner,
            rank: value.owner_rank,
            estop: value.estop,
            estop_rank: value.estop_rank,
            changed_at: value.changed_at,
            ttl_ms: value.ttl_ms,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CommandKind {
    Claim,
    Heartbeat,
    Release,
    Takeover,
    Estop,
    ClearEstop,
    Twist,
    /// Publish an arbitrary ROS CDR sample after the robot-side topic policy
    /// and E-stop gate have admitted it.
    Publish,
}

/// The two command tracks carried by every operator command broadcast.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CommandTrack {
    /// Reliable ordered JSON commands described by ros-command.v1.schema.json.
    Lease,
    /// Newest-first datagram frames containing lease_epoch || raw CDR Twist.
    CmdVel,
}

impl CommandTrack {
    pub const fn name(self) -> &'static str {
        match self {
            Self::Lease => "lease",
            Self::CmdVel => "cmd_vel",
        }
    }
}

/// Return the dedicated track name inside an operator command broadcast.
pub fn command_track_path(command_path: &str, track: CommandTrack) -> String {
    let mut path = String::with_capacity(command_path.len() + 1 + track.name().len());
    path.push_str(command_path.trim_end_matches('/'));
    path.push('/');
    path.push_str(track.name());
    path
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CmdVelFrame {
    pub lease_epoch: u64,
    pub cdr: Vec<u8>,
}

impl CmdVelFrame {
    pub fn new(lease_epoch: u64, cdr: impl Into<Vec<u8>>) -> Result<Self, RelayError> {
        let cdr = cdr.into();
        if cdr.len() < 4 || cdr.len() > MAX_CMD_VEL_CDR_BYTES {
            return Err(RelayError::InvalidCmdVelFrame);
        }
        // A CDR encapsulation is four bytes. An encapsulation without a body is
        // rejected so an empty Twist can never pass the wire gate.
        if cdr[0..4] != [0, 1, 0, 0]
            && cdr[0..4] != [0, 0, 0, 0]
            && cdr[0..4] != [0, 6, 0, 0]
            && cdr[0..4] != [0, 7, 0, 0]
        {
            return Err(RelayError::InvalidCmdVelFrame);
        }
        if cdr.len() == 4 {
            return Err(RelayError::InvalidCmdVelFrame);
        }
        Ok(Self { lease_epoch, cdr })
    }

    pub fn encode(&self) -> Result<Vec<u8>, RelayError> {
        let mut output = Vec::with_capacity(CMD_VEL_FRAME_HEADER_BYTES + self.cdr.len());
        output.extend_from_slice(&self.lease_epoch.to_le_bytes());
        output.extend_from_slice(&self.cdr);
        Ok(output)
    }

    pub fn decode(frame: &[u8]) -> Result<Self, RelayError> {
        if frame.len() < CMD_VEL_FRAME_HEADER_BYTES + 5
            || frame.len() > CMD_VEL_FRAME_HEADER_BYTES + MAX_CMD_VEL_CDR_BYTES
        {
            return Err(RelayError::InvalidCmdVelFrame);
        }
        let epoch = u64::from_le_bytes(
            frame[..CMD_VEL_FRAME_HEADER_BYTES]
                .try_into()
                .map_err(|_| RelayError::InvalidCmdVelFrame)?,
        );
        Self::new(epoch, frame[CMD_VEL_FRAME_HEADER_BYTES..].to_vec())
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PublishTarget {
    pub topic: String,
    pub type_name: String,
    pub type_hash: String,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CommandMessage {
    pub path: String,
    pub operator: String,
    pub rank: u8,
    pub kind: CommandKind,
    pub expected_lease_epoch: Option<u64>,
    /// Non-zero per-claim nonce, repeated on heartbeats and release.
    pub grant_id: Option<u64>,
    pub payload: Vec<u8>,
    pub publish: Option<PublishTarget>,
    /// Set only by the relay after it authenticates the publish prefix.
    pub relay_authorized: bool,
}

impl CommandMessage {
    pub fn from_relay_path(
        path: impl Into<String>,
        kind: CommandKind,
        payload: impl Into<Vec<u8>>,
    ) -> Result<Self, RelayError> {
        let mut command = Self::new(path, kind, payload)?;
        command.relay_authorized = true;
        Ok(command)
    }

    pub fn for_operator(
        prefix: &str,
        rank: u8,
        operator: &str,
        kind: CommandKind,
        payload: impl Into<Vec<u8>>,
    ) -> Result<Self, RelayError> {
        let path = if rank == 0 {
            proven::unranked_command_path(prefix.as_bytes(), operator.as_bytes())
        } else {
            proven::command_path(prefix.as_bytes(), rank, operator.as_bytes())
        };
        if path.is_empty() {
            return Err(RelayError::UnauthorizedPath);
        }
        Self::new(path, kind, payload)
    }

    pub fn new(
        path: impl Into<String>,
        kind: CommandKind,
        payload: impl Into<Vec<u8>>,
    ) -> Result<Self, RelayError> {
        let path = path.into();
        let suffix = path
            .strip_prefix(".ros/cmd/")
            .or_else(|| path.split_once("/.ros/cmd/").map(|(_, suffix)| suffix))
            .ok_or(RelayError::UnauthorizedPath)?;
        let parsed = proven::parse_command_path(suffix.as_bytes());
        if !parsed.valid {
            return Err(RelayError::UnauthorizedPath);
        }
        let encoded_operator = suffix
            .rsplit('/')
            .next()
            .ok_or(RelayError::UnauthorizedPath)?
            .as_bytes();
        let operator = proven::unescape_topic(encoded_operator);
        if operator.is_empty() || operator.len() > 256 {
            return Err(RelayError::UnauthorizedPath);
        }
        Ok(Self {
            path,
            operator,
            rank: parsed.rank,
            kind,
            expected_lease_epoch: None,
            grant_id: None,
            payload: payload.into(),
            publish: None,
            relay_authorized: false,
        })
    }

    pub fn with_grant_id(mut self, grant_id: u64) -> Self {
        self.grant_id = Some(grant_id);
        self
    }

    pub fn with_expected_epoch(mut self, epoch: u64) -> Self {
        self.expected_lease_epoch = Some(epoch);
        self
    }

    pub fn with_publish_target(mut self, target: PublishTarget) -> Self {
        self.publish = Some(target);
        self
    }

    pub fn track(&self) -> CommandTrack {
        if self.kind == CommandKind::Twist {
            CommandTrack::CmdVel
        } else {
            CommandTrack::Lease
        }
    }

    pub fn track_path(&self) -> String {
        command_track_path(&self.path, self.track())
    }

    pub fn cmd_vel_frame(&self) -> Result<CmdVelFrame, RelayError> {
        if self.kind != CommandKind::Twist {
            return Err(RelayError::InvalidCmdVelFrame);
        }
        CmdVelFrame::new(
            self.expected_lease_epoch
                .ok_or(RelayError::InvalidCmdVelFrame)?,
            self.payload.clone(),
        )
    }

    pub fn from_cmd_vel_frame(path: impl Into<String>, frame: &[u8]) -> Result<Self, RelayError> {
        let parsed = CmdVelFrame::decode(frame)?;
        Self::from_relay_path(path, CommandKind::Twist, parsed.cdr)
            .map(|command| command.with_expected_epoch(parsed.lease_epoch))
    }
}

#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct RelayStats {
    pub catalog_bytes: u64,
    pub topic_bytes: u64,
    pub lease_bytes: u64,
    pub commands_dropped: u64,
}

#[derive(Debug, Clone, Eq, PartialEq)]
pub enum RelayError {
    UnauthorizedPath,
    UnknownTopic,
    TypeMismatch,
    TooManyTopics,
    TooManyCatalogEntries,
    QueueFull,
    InvalidCmdVelFrame,
    Poisoned,
}
impl fmt::Display for RelayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::UnauthorizedPath => "relay path is not authorized",
            Self::UnknownTopic => "unknown relay topic",
            Self::TypeMismatch => "track type hash differs from catalog",
            Self::TooManyTopics => "relay topic limit exceeded",
            Self::TooManyCatalogEntries => "relay catalog limit exceeded",
            Self::QueueFull => "relay track queue is full",
            Self::InvalidCmdVelFrame => "invalid cmd_vel frame",
            Self::Poisoned => "relay state lock is poisoned",
        })
    }
}
impl std::error::Error for RelayError {}

#[derive(Default)]
struct RelayState {
    catalog: BTreeMap<String, CatalogEntry>,
    tracks: BTreeMap<String, VecDeque<TopicFrame>>,
    track_ids: BTreeMap<String, VecDeque<u64>>,
    next_frame_id: u64,
    subscribers: BTreeMap<String, usize>,
    lease: Option<LeaseSnapshot>,
    lease_commands: VecDeque<CommandMessage>,
    cmd_vel_commands: VecDeque<CommandMessage>,
    stats: RelayStats,
    datagram_loss: bool,
}

#[derive(Clone, Default)]
pub struct MockRelay {
    state: Arc<Mutex<RelayState>>,
}

impl fmt::Debug for MockRelay {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("MockRelay").finish_non_exhaustive()
    }
}

impl MockRelay {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn publish_catalog(
        &self,
        entries: impl IntoIterator<Item = CatalogEntry>,
    ) -> Result<(), RelayError> {
        let mut state = self.state.lock().map_err(|_| RelayError::Poisoned)?;
        for entry in entries {
            if state.catalog.len() >= MAX_CATALOG_ENTRIES
                && !state.catalog.contains_key(&entry.topic)
            {
                return Err(RelayError::TooManyCatalogEntries);
            }
            if state.catalog.len() >= MAX_TOPICS && !state.catalog.contains_key(&entry.topic) {
                return Err(RelayError::TooManyTopics);
            }
            state.tracks.entry(entry.topic.clone()).or_default();
            state.track_ids.entry(entry.topic.clone()).or_default();
            state.subscribers.entry(entry.topic.clone()).or_default();
            state.catalog.insert(entry.topic.clone(), entry);
        }
        state.stats.catalog_bytes = state
            .catalog
            .values()
            .map(|entry| (entry.topic.len() + entry.type_name.len() + entry.type_hash.len()) as u64)
            .sum();
        Ok(())
    }

    pub fn catalog(&self) -> Result<Vec<CatalogEntry>, RelayError> {
        Ok(self
            .state
            .lock()
            .map_err(|_| RelayError::Poisoned)?
            .catalog
            .values()
            .cloned()
            .collect())
    }

    pub fn subscriber_count(&self, topic: &str) -> usize {
        self.state
            .lock()
            .ok()
            .and_then(|state| state.subscribers.get(topic).copied())
            .unwrap_or(0)
    }

    pub fn subscribe(&self, topic: &str) -> Result<RelaySubscription, RelayError> {
        let mut state = self.state.lock().map_err(|_| RelayError::Poisoned)?;
        if !state.catalog.contains_key(topic) {
            return Err(RelayError::UnknownTopic);
        }
        *state.subscribers.entry(topic.to_owned()).or_default() = state
            .subscribers
            .get(topic)
            .copied()
            .unwrap_or(0)
            .saturating_add(1);
        Ok(RelaySubscription {
            relay: self.clone(),
            topic: topic.to_owned(),
            cursor: 0,
            closed: false,
        })
    }

    fn unsubscribe(&self, topic: &str) {
        if let Ok(mut state) = self.state.lock()
            && let Some(value) = state.subscribers.get_mut(topic)
        {
            *value = value.saturating_sub(1);
        }
    }

    pub fn publish_frame(&self, mut frame: TopicFrame) -> Result<bool, RelayError> {
        let mut state = self.state.lock().map_err(|_| RelayError::Poisoned)?;
        let entry = state
            .catalog
            .get(&frame.topic)
            .ok_or(RelayError::UnknownTopic)?;
        if entry.type_hash != frame.type_hash {
            return Err(RelayError::TypeMismatch);
        }
        let retained = entry.durability == crate::dds::Durability::TransientLocal;
        if state.subscribers.get(&frame.topic).copied().unwrap_or(0) == 0 && !retained {
            return Ok(false);
        }
        if !frame.reliable && state.datagram_loss {
            state.stats.commands_dropped = state.stats.commands_dropped.saturating_add(1);
            return Ok(false);
        }
        let bytes = frame.payload.len() as u64;
        let topic = frame.topic.clone();
        let drop_oldest = state
            .tracks
            .get(&topic)
            .ok_or(RelayError::UnknownTopic)?
            .len()
            >= MAX_FRAMES_PER_TOPIC;
        frame.source_bridge = frame.source_bridge.max(1);
        state.next_frame_id = state.next_frame_id.saturating_add(1).max(1);
        let frame_id = state.next_frame_id;
        if drop_oldest {
            state
                .tracks
                .get_mut(&topic)
                .ok_or(RelayError::UnknownTopic)?
                .pop_front();
            state
                .track_ids
                .get_mut(&topic)
                .ok_or(RelayError::UnknownTopic)?
                .pop_front();
        }
        state
            .tracks
            .get_mut(&topic)
            .ok_or(RelayError::UnknownTopic)?
            .push_back(frame);
        state
            .track_ids
            .get_mut(&topic)
            .ok_or(RelayError::UnknownTopic)?
            .push_back(frame_id);
        state.stats.topic_bytes = state.stats.topic_bytes.saturating_add(bytes);
        Ok(true)
    }

    pub fn publish_lease(&self, snapshot: LeaseSnapshot) -> Result<(), RelayError> {
        let mut state = self.state.lock().map_err(|_| RelayError::Poisoned)?;
        state.lease = Some(snapshot);
        state.stats.lease_bytes = state.stats.lease_bytes.saturating_add(64);
        Ok(())
    }

    pub fn lease(&self) -> Result<Option<LeaseSnapshot>, RelayError> {
        Ok(self
            .state
            .lock()
            .map_err(|_| RelayError::Poisoned)?
            .lease
            .clone())
    }

    pub fn publish_command(&self, command: CommandMessage) -> Result<(), RelayError> {
        let mut state = self.state.lock().map_err(|_| RelayError::Poisoned)?;
        if command.kind == CommandKind::Twist {
            // The cmd_vel track is newest-first. Validate before enqueueing,
            // while allowing simulated datagram loss to exercise lease safety.
            if state.datagram_loss {
                state.stats.commands_dropped = state.stats.commands_dropped.saturating_add(1);
                return Ok(());
            }
            command.cmd_vel_frame()?;
            state.cmd_vel_commands.clear();
            state.cmd_vel_commands.push_back(command);
        } else {
            // Lease commands are reliable and ordered. A Twist can never be
            // smuggled onto this JSON track.
            if state.lease_commands.len() >= MAX_FRAMES_PER_TOPIC {
                state.lease_commands.pop_front();
            }
            state.lease_commands.push_back(command);
        }
        Ok(())
    }

    pub fn take_commands(&self) -> Result<Vec<CommandMessage>, RelayError> {
        let mut state = self.state.lock().map_err(|_| RelayError::Poisoned)?;
        Ok(state.lease_commands.drain(..).collect())
    }

    pub fn take_cmd_vel_frames(&self) -> Result<Vec<CommandMessage>, RelayError> {
        let mut state = self.state.lock().map_err(|_| RelayError::Poisoned)?;
        Ok(state.cmd_vel_commands.drain(..).collect())
    }

    pub fn set_datagram_loss(&self, loss: bool) -> Result<(), RelayError> {
        self.state
            .lock()
            .map(|mut state| state.datagram_loss = loss)
            .map_err(|_| RelayError::Poisoned)
    }
    pub fn stats(&self) -> Result<RelayStats, RelayError> {
        Ok(self
            .state
            .lock()
            .map_err(|_| RelayError::Poisoned)?
            .stats
            .clone())
    }
}

pub struct RelaySubscription {
    relay: MockRelay,
    topic: String,
    cursor: u64,
    closed: bool,
}

impl fmt::Debug for RelaySubscription {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("RelaySubscription")
            .field("topic", &self.topic)
            .field("cursor", &self.cursor)
            .finish()
    }
}

impl RelaySubscription {
    pub fn topic(&self) -> &str {
        &self.topic
    }
    pub fn poll(&mut self) -> Result<Option<TopicFrame>, RelayError> {
        if self.closed {
            return Ok(None);
        }
        let state = self.relay.state.lock().map_err(|_| RelayError::Poisoned)?;
        let queue = state
            .tracks
            .get(&self.topic)
            .ok_or(RelayError::UnknownTopic)?;
        let ids = state
            .track_ids
            .get(&self.topic)
            .ok_or(RelayError::UnknownTopic)?;
        let Some(index) = ids.iter().position(|id| *id >= self.cursor) else {
            self.cursor = state.next_frame_id.saturating_add(1);
            return Ok(None);
        };
        let frame = queue.get(index).cloned();
        self.cursor = ids[index].saturating_add(1);
        Ok(frame)
    }
    pub fn close(&mut self) {
        if !self.closed {
            self.relay.unsubscribe(&self.topic);
            self.closed = true;
        }
    }
}
impl Drop for RelaySubscription {
    fn drop(&mut self) {
        self.close();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dds::{Durability, Reliability};

    fn relay() -> MockRelay {
        let relay = MockRelay::new();
        relay
            .publish_catalog([CatalogEntry {
                topic: "/scan".into(),
                type_name: "sensor_msgs/msg/LaserScan".into(),
                type_hash: "a".repeat(64),
                reliability: Reliability::BestEffort,
                durability: Durability::Volatile,
                history_depth: 1,
            }])
            .unwrap();
        relay
    }

    #[test]
    fn cmd_vel_frame_is_epoch_prefixed_and_bounded() {
        let frame = CmdVelFrame::new(0x0102_0304_0506_0708, [0, 1, 0, 0, 9]).unwrap();
        assert_eq!(
            frame.encode().unwrap(),
            [8, 7, 6, 5, 4, 3, 2, 1, 0, 1, 0, 0, 9]
        );
        assert_eq!(
            CmdVelFrame::decode(&frame.encode().unwrap()).unwrap(),
            frame
        );
        assert_eq!(
            CmdVelFrame::decode(&[0; 8]),
            Err(RelayError::InvalidCmdVelFrame)
        );
    }

    #[test]
    fn command_tracks_keep_lease_order_and_only_latest_velocity() {
        let relay = MockRelay::new();
        let path = "robot/.ros/cmd/rank-3/operator";
        relay
            .publish_command(CommandMessage::new(path, CommandKind::Claim, []).unwrap())
            .unwrap();
        relay
            .publish_command(
                CommandMessage::new(path, CommandKind::Twist, [0, 1, 0, 0, 1])
                    .unwrap()
                    .with_expected_epoch(1),
            )
            .unwrap();
        relay
            .publish_command(
                CommandMessage::new(path, CommandKind::Twist, [0, 1, 0, 0, 2])
                    .unwrap()
                    .with_expected_epoch(1),
            )
            .unwrap();
        assert_eq!(relay.take_commands().unwrap().len(), 1);
        let latest = relay.take_cmd_vel_frames().unwrap();
        assert_eq!(latest.len(), 1);
        assert_eq!(latest[0].payload[4], 2);
    }

    #[test]
    fn demand_controls_upload_bytes() {
        let relay = relay();
        let frame = TopicFrame {
            group_id: 1,
            frame_id: 1,
            topic: "/scan".into(),
            type_hash: "a".repeat(64),
            writer_gid: 1,
            sequence: 1,
            payload: vec![1],
            reliable: false,
            source_bridge: 1,
        };
        assert!(!relay.publish_frame(frame.clone()).unwrap());
        assert_eq!(relay.stats().unwrap().topic_bytes, 0);
        let mut subscription = relay.subscribe("/scan").unwrap();
        assert!(relay.publish_frame(frame).unwrap());
        assert!(subscription.poll().unwrap().is_some());
    }

    #[test]
    fn subscription_recovers_after_track_eviction() {
        let relay = relay();
        let mut subscription = relay.subscribe("/scan").unwrap();
        for sequence in 0..(MAX_FRAMES_PER_TOPIC + 2) {
            assert!(
                relay
                    .publish_frame(TopicFrame {
                        group_id: 1,
                        frame_id: sequence as u64,
                        topic: "/scan".into(),
                        type_hash: "a".repeat(64),
                        writer_gid: 1,
                        sequence: sequence as u64,
                        payload: vec![sequence as u8],
                        reliable: false,
                        source_bridge: 1,
                    })
                    .unwrap()
            );
        }
        assert_eq!(subscription.poll().unwrap().unwrap().payload, vec![2]);
        assert!(subscription.poll().unwrap().is_some());
    }
}
