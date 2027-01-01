//! Bidirectional lazy bridge reducers.

use crate::dds::{
    DdsError, DdsParticipant, DdsQos, DdsSample, DdsTopic, DdsWriter, Durability, Reliability,
};
use crate::relay::{
    CatalogEntry, CmdVelFrame, CommandKind, CommandMessage, LeaseSnapshot, MockRelay, RelayError,
    RelaySubscription, TopicFrame,
};
use crate::ros_bridge::{self as proven, Lease, LeaseEvent, LeaseResult, TopicClass};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

#[derive(Clone, Debug)]
pub struct BridgeConfig {
    pub prefix: String,
    pub lease_ttl_ms: u64,
    pub max_latched_bytes: usize,
    pub authorized_operators: BTreeMap<String, u8>,
}

impl Default for BridgeConfig {
    fn default() -> Self {
        Self {
            prefix: "/".into(),
            lease_ttl_ms: 5000,
            max_latched_bytes: 64 * 1024 * 1024,
            authorized_operators: BTreeMap::new(),
        }
    }
}

impl BridgeConfig {
    pub fn with_prefix(mut self, prefix: impl Into<String>) -> Self {
        self.prefix = prefix.into();
        self
    }
    pub fn authorize_operator(mut self, operator: impl Into<String>, rank: u8) -> Self {
        self.authorized_operators.insert(operator.into(), rank);
        self
    }
}

#[derive(Debug)]
pub enum BridgeError {
    Dds(DdsError),
    Relay(RelayError),
    TypeMismatch,
    Unauthorized,
    InvalidCommand,
    LatchedTooLarge,
}
impl fmt::Display for BridgeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Dds(error) => error.fmt(f),
            Self::Relay(error) => error.fmt(f),
            Self::TypeMismatch => f.write_str("DDS and relay RIHS01 hashes differ"),
            Self::Unauthorized => f.write_str("operator is not authorized for this relay prefix"),
            Self::InvalidCommand => f.write_str("invalid command"),
            Self::LatchedTooLarge => f.write_str("latched snapshot exceeds the configured bound"),
        }
    }
}
impl std::error::Error for BridgeError {}
impl From<DdsError> for BridgeError {
    fn from(value: DdsError) -> Self {
        Self::Dds(value)
    }
}
impl From<RelayError> for BridgeError {
    fn from(value: RelayError) -> Self {
        Self::Relay(value)
    }
}

pub fn zero_twist_payload() -> Vec<u8> {
    let mut payload = vec![0u8; 52];
    payload[0] = 0;
    payload[1] = 1;
    payload
}

fn is_motion_publish(command: &CommandMessage) -> bool {
    command.publish.as_ref().is_some_and(|target| {
        let mut segments = target
            .topic
            .split('/')
            .filter(|segment| !segment.is_empty());
        segments.next() == Some("cmd_vel") && segments.next().is_none()
    })
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CommandResult {
    pub accepted: bool,
    pub event: LeaseEvent,
    pub emitted_zero_twist: bool,
    pub state: LeaseSnapshot,
}

/// Lease and command admission state for the live RTPS edge.
///
/// DDS publication is deliberately kept outside this reducer.  The caller owns
/// the RustDDS writer and only writes a Twist after `apply` has admitted it.
/// This keeps the safety decision identical to the deterministic mock path and
/// makes the wire/session adapter a thin, fallible boundary.
#[derive(Debug)]
pub struct LiveCommandBridge {
    config: BridgeConfig,
    lease: Lease,
    operator_ids: BTreeMap<String, u64>,
}

impl LiveCommandBridge {
    pub fn new(config: BridgeConfig) -> Self {
        let lease = proven::empty_lease(config.lease_ttl_ms);
        Self {
            config,
            lease,
            operator_ids: BTreeMap::new(),
        }
    }

    pub fn lease(&self) -> LeaseSnapshot {
        self.lease.into()
    }

    /// First bridge millisecond at which the lease kernel accepts a timeout.
    /// Heartbeats renew the lease without changing the published changed_at.
    pub fn expires_at_ms(&self) -> Option<u64> {
        if self.lease.owner == 0 {
            return None;
        }
        self.lease
            .last_heartbeat
            .checked_add(self.lease.ttl_ms)?
            .checked_add(1)
    }

    pub fn apply(
        &mut self,
        command: &CommandMessage,
        now: u64,
    ) -> Result<CommandResult, BridgeError> {
        let verified_rank = self.verified_rank(command)?;
        if command.rank > verified_rank {
            return Err(BridgeError::Unauthorized);
        }
        let operator = self.operator_id(&command.operator);
        let result = match command.kind {
            CommandKind::Claim | CommandKind::Takeover => proven::claim(
                self.lease,
                operator,
                verified_rank,
                command.rank,
                command.expected_lease_epoch,
                command.grant_id,
                now,
            ),
            CommandKind::Heartbeat => proven::heartbeat(
                self.lease,
                operator,
                command.expected_lease_epoch,
                command.grant_id,
                now,
            ),
            CommandKind::Release => proven::release(
                self.lease,
                operator,
                command.expected_lease_epoch,
                command.grant_id,
                now,
            ),
            CommandKind::Estop => proven::estop(self.lease, operator, verified_rank, now),
            CommandKind::ClearEstop => proven::clear_estop(
                self.lease,
                operator,
                verified_rank,
                command.expected_lease_epoch,
                now,
            ),
            CommandKind::Twist => {
                CmdVelFrame::new(
                    command
                        .expected_lease_epoch
                        .ok_or(BridgeError::InvalidCommand)?,
                    command.payload.clone(),
                )?;
                let expected_epoch = command
                    .expected_lease_epoch
                    .ok_or(BridgeError::InvalidCommand)?;
                if !proven::admit_cmd_at(self.lease, operator, command.rank, expected_epoch, now) {
                    return Err(BridgeError::Unauthorized);
                }
                LeaseResult {
                    state: self.lease,
                    event: LeaseEvent::Noop,
                    emit_zero_twist: false,
                    accepted: true,
                    state_changed: false,
                }
            }
            CommandKind::Publish => {
                if command.publish.is_none() || is_motion_publish(command) || self.lease.estop {
                    return Err(BridgeError::Unauthorized);
                }
                LeaseResult {
                    state: self.lease,
                    event: LeaseEvent::Noop,
                    emit_zero_twist: false,
                    accepted: true,
                    state_changed: false,
                }
            }
        };
        if result.state_changed {
            self.lease = result.state;
        }
        Ok(CommandResult {
            accepted: result.accepted,
            event: result.event,
            emitted_zero_twist: result.emit_zero_twist,
            state: self.lease.into(),
        })
    }

    pub fn tick(&mut self, now: u64) -> CommandResult {
        let result = proven::timeout(self.lease, now);
        if result.state_changed {
            self.lease = result.state;
        }
        CommandResult {
            accepted: result.accepted,
            event: result.event,
            emitted_zero_twist: result.emit_zero_twist,
            state: self.lease.into(),
        }
    }

    /// Revoke the lease, if any, because the bridge is stopping. The caller
    /// still has to write the zero Twist that the result asks for.
    pub fn shutdown(&mut self, now: u64) -> CommandResult {
        let result = proven::disconnect(self.lease, self.lease.owner, now);
        if result.state_changed {
            self.lease = result.state;
        }
        CommandResult {
            accepted: result.accepted,
            event: result.event,
            emitted_zero_twist: result.emit_zero_twist,
            state: self.lease.into(),
        }
    }

    fn operator_id(&mut self, operator: &str) -> u64 {
        if let Some(value) = self.operator_ids.get(operator) {
            return *value;
        }
        let value = operator_key(operator);
        self.operator_ids.insert(operator.to_owned(), value);
        value
    }

    fn verified_rank(&self, command: &CommandMessage) -> Result<u8, BridgeError> {
        if let Some(rank) = self
            .config
            .authorized_operators
            .get(&command.operator)
            .copied()
        {
            return Ok(rank);
        }
        if command.relay_authorized {
            return Ok(command.rank);
        }
        Err(BridgeError::Unauthorized)
    }
}

#[derive(Clone, Debug)]
pub struct BridgeTopic {
    pub topic: DdsTopic,
    pub class: TopicClass,
    pub source_bridge: u64,
}

pub struct UpBridge {
    participant: DdsParticipant,
    relay: MockRelay,
    config: BridgeConfig,
    source_bridge: u64,
    topics: BTreeMap<String, BridgeTopic>,
    groups: BTreeMap<String, u64>,
    ignored_writer_gids: BTreeSet<u64>,
}

impl fmt::Debug for UpBridge {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("UpBridge")
            .field("source_bridge", &self.source_bridge)
            .field("topics", &self.topics.len())
            .finish()
    }
}

impl UpBridge {
    pub fn new(
        participant: DdsParticipant,
        relay: MockRelay,
        config: BridgeConfig,
        source_bridge: u64,
    ) -> Self {
        Self {
            participant,
            relay,
            config,
            source_bridge: source_bridge.max(1),
            topics: BTreeMap::new(),
            groups: BTreeMap::new(),
            ignored_writer_gids: BTreeSet::new(),
        }
    }

    pub fn register_topic(
        &mut self,
        topic: DdsTopic,
        class: TopicClass,
    ) -> Result<(), BridgeError> {
        self.participant.declare_topic(topic.clone())?;
        self.relay.publish_catalog([CatalogEntry {
            topic: topic.name.clone(),
            type_name: topic.type_name.clone(),
            type_hash: topic.type_hash.clone(),
            reliability: topic.qos.reliability,
            durability: topic.qos.durability,
            history_depth: topic.qos.history_depth,
        }])?;
        self.topics.insert(
            topic.name.clone(),
            BridgeTopic {
                topic,
                class,
                source_bridge: self.source_bridge,
            },
        );
        Ok(())
    }

    pub fn create_writer(&self, topic: &str) -> Result<DdsWriter, BridgeError> {
        let item = self
            .topics
            .get(topic)
            .ok_or(BridgeError::Relay(RelayError::UnknownTopic))?;
        Ok(self.participant.create_writer(&item.topic)?)
    }

    /// Mark a local mirror writer so samples received from that writer cannot
    /// be re-exported by the up direction.
    pub fn ignore_writer_gid(&mut self, gid: u64) {
        self.ignored_writer_gids.insert(gid.max(1));
    }

    /// Publish one DDS sample only when a remote consumer is attached.  The
    /// reader edge is therefore idle with zero topic bytes on the relay.
    pub fn forward_sample(&mut self, sample: DdsSample) -> Result<bool, BridgeError> {
        let item = self
            .topics
            .get(&sample.topic)
            .ok_or(BridgeError::Relay(RelayError::UnknownTopic))?;
        if self.ignored_writer_gids.contains(&sample.writer_gid) {
            return Ok(false);
        }
        if sample.type_hash != item.topic.type_hash {
            return Err(BridgeError::TypeMismatch);
        }
        if self.relay.subscriber_count(&sample.topic) == 0
            && item.topic.qos.durability != Durability::TransientLocal
        {
            return Ok(false);
        }
        let group_id = if item.topic.qos.durability == Durability::TransientLocal {
            *self.groups.entry(sample.topic.clone()).or_insert(1)
        } else {
            sample.sequence
        };
        self.relay
            .publish_frame(TopicFrame {
                group_id,
                frame_id: sample.sequence,
                topic: sample.topic,
                type_hash: sample.type_hash,
                writer_gid: sample.writer_gid,
                sequence: sample.sequence,
                payload: sample.payload,
                reliable: item.topic.qos.reliability == Reliability::Reliable
                    || item.topic.qos.durability == Durability::TransientLocal,
                source_bridge: self.source_bridge,
            })
            .map_err(Into::into)
    }

    /// Emit a complete retained group in one call.  Every writer's retained
    /// frame is kept, which preserves multi-publisher `/tf_static` state for a
    /// late joiner.
    pub fn forward_latched_group(
        &mut self,
        topic: &str,
        samples: &[DdsSample],
    ) -> Result<usize, BridgeError> {
        let item = self
            .topics
            .get(topic)
            .ok_or(BridgeError::Relay(RelayError::UnknownTopic))?;
        if item.topic.qos.durability != Durability::TransientLocal {
            return Err(BridgeError::InvalidCommand);
        }
        let bytes = samples
            .iter()
            .map(|sample| sample.payload.len())
            .try_fold(0usize, usize::checked_add)
            .ok_or(BridgeError::LatchedTooLarge)?;
        if bytes > self.config.max_latched_bytes {
            return Err(BridgeError::LatchedTooLarge);
        }
        let group_id = self
            .groups
            .entry(topic.to_owned())
            .and_modify(|value| *value = value.saturating_add(1))
            .or_insert(1);
        let mut sent = 0;
        for sample in samples {
            if self.ignored_writer_gids.contains(&sample.writer_gid) {
                continue;
            }
            if sample.topic != topic || sample.type_hash != item.topic.type_hash {
                return Err(BridgeError::TypeMismatch);
            }
            if self.relay.publish_frame(TopicFrame {
                group_id: *group_id,
                frame_id: sample.sequence,
                topic: sample.topic.clone(),
                type_hash: sample.type_hash.clone(),
                writer_gid: sample.writer_gid,
                sequence: sample.sequence,
                payload: sample.payload.clone(),
                reliable: true,
                source_bridge: self.source_bridge,
            })? {
                sent += 1;
            }
        }
        Ok(sent)
    }

    pub fn demand(&self, topic: &str) -> usize {
        self.relay.subscriber_count(topic)
    }
}

pub struct JoinBridge {
    participant: DdsParticipant,
    relay: MockRelay,
    config: BridgeConfig,
    source_bridge: u64,
    topics: BTreeMap<String, BridgeTopic>,
}

impl fmt::Debug for JoinBridge {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("JoinBridge")
            .field("source_bridge", &self.source_bridge)
            .field("topics", &self.topics.len())
            .finish()
    }
}

pub struct LocalMirror {
    subscription: RelaySubscription,
    writer: DdsWriter,
    _local_reader: crate::dds::DdsReader,
    topic: String,
    expected_hash: String,
    source_bridge: u64,
}

impl fmt::Debug for LocalMirror {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LocalMirror")
            .field("topic", &self.topic)
            .finish()
    }
}

impl JoinBridge {
    fn local_topic_name(&self, remote: &str) -> Result<String, BridgeError> {
        if !self.config.prefix.starts_with('/') || self.config.prefix.contains("..") {
            return Err(BridgeError::InvalidCommand);
        }
        if self.config.prefix == "/" {
            return Ok(remote.to_owned());
        }
        Ok(format!(
            "{}/{}",
            self.config.prefix.trim_end_matches('/'),
            remote.trim_start_matches('/')
        ))
    }

    pub fn new(
        participant: DdsParticipant,
        relay: MockRelay,
        config: BridgeConfig,
        source_bridge: u64,
    ) -> Self {
        Self {
            participant,
            relay,
            config,
            source_bridge: source_bridge.max(1),
            topics: BTreeMap::new(),
        }
    }

    pub fn import_catalog(&mut self) -> Result<usize, BridgeError> {
        let entries = self.relay.catalog()?;
        let mut imported = 0;
        for entry in &entries {
            let local_name = self.local_topic_name(&entry.topic)?;
            let topic = match DdsTopic::new(
                local_name,
                entry.type_name.clone(),
                entry.type_hash.clone(),
                DdsQos {
                    reliability: entry.reliability,
                    durability: entry.durability,
                    history_depth: entry.history_depth,
                },
            ) {
                Ok(topic) => topic,
                Err(error) => {
                    eprintln!(
                        "moq-ros-dds: skipping catalog topic {} ({}; hash {})",
                        entry.topic, error, entry.type_hash
                    );
                    continue;
                }
            };
            if let Err(error) = self.participant.declare_topic(topic.clone()) {
                eprintln!(
                    "moq-ros-dds: skipping catalog topic {} ({})",
                    entry.topic, error
                );
                continue;
            }
            self.topics.insert(
                entry.topic.clone(),
                BridgeTopic {
                    topic,
                    class: TopicClass::Other,
                    source_bridge: self.source_bridge,
                },
            );
            imported += 1;
        }
        Ok(imported)
    }

    /// A local DDS reader is the demand signal.  The relay subscription is
    /// created at the same edge, so idle mirrored topics send no upstream
    /// SUBSCRIBE and no frames.
    pub fn attach_local_reader(&self, topic: &str) -> Result<LocalMirror, BridgeError> {
        let item = self
            .topics
            .get(topic)
            .ok_or(BridgeError::Relay(RelayError::UnknownTopic))?;
        let subscription = self.relay.subscribe(topic)?;
        let writer = self.participant.create_writer(&item.topic)?;
        let local_reader = self.participant.create_reader(&item.topic)?;
        Ok(LocalMirror {
            subscription,
            writer,
            _local_reader: local_reader,
            topic: topic.to_owned(),
            expected_hash: item.topic.type_hash.clone(),
            source_bridge: self.source_bridge,
        })
    }

    pub fn local_reader_count(&self, topic: &str) -> usize {
        self.local_topic_name(topic)
            .map(|name| self.participant.reader_count(&name))
            .unwrap_or(0)
    }
}

impl LocalMirror {
    pub fn poll(&mut self) -> Result<Option<DdsSample>, BridgeError> {
        let Some(frame) = self.subscription.poll()? else {
            return Ok(None);
        };
        if frame.source_bridge == self.source_bridge {
            return Ok(None);
        }
        if frame.topic != self.topic || frame.type_hash != self.expected_hash {
            return Err(BridgeError::TypeMismatch);
        }
        let payload = frame.payload;
        let _local_sample = self.writer.publish(payload.clone())?;
        Ok(Some(DdsSample {
            topic: self.writer_topic().to_owned(),
            writer_gid: frame.writer_gid,
            sequence: frame.sequence,
            type_hash: frame.type_hash,
            payload,
        }))
    }
    fn writer_topic(&self) -> &str {
        self._local_reader.topic()
    }
    pub fn close(&mut self) {
        self.subscription.close();
        self.writer.close();
    }
    pub fn writer_gid(&self) -> u64 {
        self.writer.gid()
    }
}

pub struct CommandBridge {
    relay: MockRelay,
    participant: DdsParticipant,
    config: BridgeConfig,
    lease: Lease,
    cmd_writer: Option<DdsWriter>,
    operator_ids: BTreeMap<String, u64>,
    zero_twists: usize,
}

impl fmt::Debug for CommandBridge {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("CommandBridge")
            .field("lease", &self.lease)
            .finish_non_exhaustive()
    }
}

impl CommandBridge {
    pub fn new(participant: DdsParticipant, relay: MockRelay, config: BridgeConfig) -> Self {
        let lease = proven::empty_lease(config.lease_ttl_ms);
        Self {
            relay,
            participant,
            config,
            lease,
            cmd_writer: None,
            operator_ids: BTreeMap::new(),
            zero_twists: 0,
        }
    }

    pub fn register_cmd_vel(&mut self, topic: DdsTopic) -> Result<(), BridgeError> {
        self.participant.declare_topic(topic.clone())?;
        self.cmd_writer = Some(self.participant.create_writer(&topic)?);
        Ok(())
    }
    pub fn lease(&self) -> LeaseSnapshot {
        self.lease.into()
    }
    pub fn zero_twist_count(&self) -> usize {
        self.zero_twists
    }

    fn operator_id(&mut self, operator: &str) -> u64 {
        if let Some(value) = self.operator_ids.get(operator) {
            return *value;
        }
        let value = operator_key(operator);
        self.operator_ids.insert(operator.to_owned(), value);
        value
    }

    fn verified_rank(&self, command: &CommandMessage) -> Result<u8, BridgeError> {
        if let Some(rank) = self
            .config
            .authorized_operators
            .get(&command.operator)
            .copied()
        {
            return Ok(rank);
        }
        if command.relay_authorized {
            return Ok(command.rank);
        }
        Err(BridgeError::Unauthorized)
    }

    pub fn apply(
        &mut self,
        command: CommandMessage,
        now: u64,
    ) -> Result<CommandResult, BridgeError> {
        let verified_rank = self.verified_rank(&command)?;
        if command.rank > verified_rank {
            return Err(BridgeError::Unauthorized);
        }
        let operator = self.operator_id(&command.operator);
        let result = match command.kind {
            CommandKind::Claim | CommandKind::Takeover => proven::claim(
                self.lease,
                operator,
                verified_rank,
                command.rank,
                command.expected_lease_epoch,
                command.grant_id,
                now,
            ),
            CommandKind::Heartbeat => proven::heartbeat(
                self.lease,
                operator,
                command.expected_lease_epoch,
                command.grant_id,
                now,
            ),
            CommandKind::Release => proven::release(
                self.lease,
                operator,
                command.expected_lease_epoch,
                command.grant_id,
                now,
            ),
            CommandKind::Estop => proven::estop(self.lease, operator, verified_rank, now),
            CommandKind::ClearEstop => proven::clear_estop(
                self.lease,
                operator,
                verified_rank,
                command.expected_lease_epoch,
                now,
            ),
            CommandKind::Twist => {
                let frame = CmdVelFrame::new(
                    command
                        .expected_lease_epoch
                        .ok_or(BridgeError::InvalidCommand)?,
                    command.payload.clone(),
                )?;
                let expected_epoch = command
                    .expected_lease_epoch
                    .ok_or(BridgeError::InvalidCommand)?;
                if !proven::admit_cmd_at(self.lease, operator, command.rank, expected_epoch, now) {
                    return Err(BridgeError::Unauthorized);
                }
                if let Some(writer) = self.cmd_writer.as_mut() {
                    writer.publish(frame.cdr.clone())?;
                }
                LeaseResult {
                    state: self.lease,
                    event: LeaseEvent::Noop,
                    emit_zero_twist: false,
                    accepted: true,
                    state_changed: false,
                }
            }
            CommandKind::Publish => {
                if command.publish.is_none() || is_motion_publish(&command) || self.lease.estop {
                    return Err(BridgeError::Unauthorized);
                }
                LeaseResult {
                    state: self.lease,
                    event: LeaseEvent::Noop,
                    emit_zero_twist: false,
                    accepted: true,
                    state_changed: false,
                }
            }
        };
        if !result.state_changed && !result.accepted {
            return Ok(CommandResult {
                accepted: false,
                event: result.event,
                emitted_zero_twist: false,
                state: self.lease.into(),
            });
        }
        if result.state_changed {
            self.lease = result.state;
        }
        if result.emit_zero_twist
            && let Some(writer) = self.cmd_writer.as_mut()
        {
            writer.publish(zero_twist_payload())?;
            self.zero_twists = self.zero_twists.saturating_add(1);
        }
        if result.state_changed {
            self.relay.publish_lease(self.lease.into())?;
        }
        Ok(CommandResult {
            accepted: result.accepted,
            event: result.event,
            emitted_zero_twist: result.emit_zero_twist,
            state: self.lease.into(),
        })
    }

    pub fn tick(&mut self, now: u64) -> Result<CommandResult, BridgeError> {
        let result = proven::timeout(self.lease, now);
        if result.state_changed {
            self.lease = result.state;
            if result.emit_zero_twist
                && let Some(writer) = self.cmd_writer.as_mut()
            {
                writer.publish(zero_twist_payload())?;
                self.zero_twists = self.zero_twists.saturating_add(1);
            }
            self.relay.publish_lease(self.lease.into())?;
        }
        Ok(CommandResult {
            accepted: result.accepted,
            event: result.event,
            emitted_zero_twist: result.emit_zero_twist,
            state: self.lease.into(),
        })
    }

    pub fn disconnect(&mut self, operator: &str, now: u64) -> Result<CommandResult, BridgeError> {
        let operator_id = self.operator_id(operator);
        let result = proven::disconnect(self.lease, operator_id, now);
        if result.accepted {
            self.lease = result.state;
            if result.emit_zero_twist
                && let Some(writer) = self.cmd_writer.as_mut()
            {
                writer.publish(zero_twist_payload())?;
                self.zero_twists = self.zero_twists.saturating_add(1);
            }
            self.relay.publish_lease(self.lease.into())?;
        }
        Ok(CommandResult {
            accepted: result.accepted,
            event: result.event,
            emitted_zero_twist: result.emit_zero_twist,
            state: self.lease.into(),
        })
    }

    pub fn process_pending(&mut self, now: u64) -> Result<Vec<CommandResult>, BridgeError> {
        let mut results = Vec::new();
        let mut first_error = None;
        // Lease commands are consumed in order and cannot be displaced by
        // cmd_vel datagrams. The latter are drained separately below.
        for command in self.relay.take_commands()? {
            match self.apply(command, now) {
                Ok(result) => results.push(result),
                Err(error) => {
                    first_error.get_or_insert(error);
                }
            }
        }
        // The relay retains only the newest cmd_vel frame. This prevents a
        // stale velocity from queueing behind loss on the reliable lease track.
        for command in self.relay.take_cmd_vel_frames()? {
            match self.apply(command, now) {
                Ok(result) => results.push(result),
                Err(error) => {
                    first_error.get_or_insert(error);
                }
            }
        }
        match first_error {
            Some(error) => Err(error),
            None => Ok(results),
        }
    }
}

/// Numeric operator identity shared by command leases and verified socket callbacks.
pub fn operator_key(operator: &str) -> u64 {
    let mut hash = 1469598103934665603u64;
    for byte in operator.bytes() {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(1099511628211);
    }
    hash.max(1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dds::{DdsConfig, DdsQos};

    fn topic(name: &str, durability: Durability) -> DdsTopic {
        DdsTopic::new(
            name,
            "example/msg/Bytes",
            "a".repeat(64),
            DdsQos {
                reliability: Reliability::Reliable,
                durability,
                history_depth: 8,
            },
        )
        .unwrap()
    }

    #[test]
    fn lazy_bidirectional_demand_and_latched_group() {
        let relay = MockRelay::new();
        let participant = DdsParticipant::new(DdsConfig::default());
        let mut up = UpBridge::new(
            participant.clone(),
            relay.clone(),
            BridgeConfig::default(),
            1,
        );
        up.register_topic(
            topic("/tf_static", Durability::TransientLocal),
            TopicClass::Transform,
        )
        .unwrap();
        let mut join = JoinBridge::new(
            DdsParticipant::new(DdsConfig::default()),
            relay.clone(),
            BridgeConfig::default(),
            2,
        );
        join.import_catalog().unwrap();
        assert_eq!(relay.stats().unwrap().topic_bytes, 0);
        let mut mirror = join.attach_local_reader("/tf_static").unwrap();
        let mut writer = up.create_writer("/tf_static").unwrap();
        let first = writer.publish(vec![1]).unwrap();
        let second = writer.publish(vec![2]).unwrap();
        up.forward_latched_group("/tf_static", &[first, second])
            .unwrap();
        assert!(mirror.poll().unwrap().is_some());
        assert!(mirror.poll().unwrap().is_some());
    }

    #[test]
    fn rank_escalation_and_estop_clear_are_rejected() {
        let relay = MockRelay::new();
        let participant = DdsParticipant::new(DdsConfig::default());
        let mut bridge = CommandBridge::new(
            participant,
            relay,
            BridgeConfig::default()
                .authorize_operator("alice", 3)
                .authorize_operator("admin", 7),
        );
        let escalated =
            CommandMessage::new("fleet/.ros/cmd/rank-7/alice", CommandKind::Claim, []).unwrap();
        assert!(matches!(
            bridge.apply(escalated, 1),
            Err(BridgeError::Unauthorized)
        ));
        let claim =
            CommandMessage::new("fleet/.ros/cmd/rank-3/alice", CommandKind::Claim, []).unwrap();
        bridge.apply(claim, 1).unwrap();
        let estop =
            CommandMessage::new("fleet/.ros/cmd/rank-3/alice", CommandKind::Estop, []).unwrap();
        bridge.apply(estop, 2).unwrap();
        let admin_estop =
            CommandMessage::new("fleet/.ros/cmd/rank-7/admin", CommandKind::Estop, []).unwrap();
        bridge.apply(admin_estop, 3).unwrap();
        let low_clear =
            CommandMessage::new("fleet/.ros/cmd/rank-3/alice", CommandKind::ClearEstop, [])
                .unwrap();
        assert!(!bridge.apply(low_clear, 4).unwrap().accepted);
    }
}
