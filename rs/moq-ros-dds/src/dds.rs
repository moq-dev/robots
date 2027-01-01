//! A small raw-sample DDS shell.
//!
//! `rustdds` owns the wire implementation in production.  The shell keeps raw
//! CDR bytes and the writer GID intact, which is the only representation the
//! bridge needs.  The in-memory domain is also used by integration tests and
//! is deliberately equivalent to the reader/writer edges of an RTPS domain.

use std::collections::{BTreeMap, VecDeque};
use std::env;
use std::fmt;
use std::sync::{Arc, Mutex};

use bytes::Bytes;
use rustdds::RepresentationIdentifier;
use rustdds::dds::adapters::no_key::{
    Decode, DefaultDecoder, DeserializerAdapter, SerializerAdapter,
};

#[allow(unused_imports)]
use moq_net as _;
#[allow(unused_imports)]
use moq_tokio as _;
#[allow(unused_imports)]
use rustdds as _;

const MAX_DOMAIN_ID: u32 = 232;
const MAX_TOPIC_BYTES: usize = 4096;
const MAX_TYPE_BYTES: usize = 4096;
pub const MAX_RAW_CDR_BYTES: usize = 64 * 1024 * 1024;

/// Carries whole CDR frames, encapsulation header included, between DDS and
/// MoQ. RustDDS handles the four header bytes apart from the body, so they are
/// restored on read and split off on write: without them a remote decoder
/// cannot tell the encoding, and a written frame would carry two headers.
#[derive(Clone, Copy, Debug, Default)]
pub struct RawCdrAdapter;

const ENCAPSULATION_BYTES: usize = 4;

#[derive(Clone, Copy, Debug, Default)]
pub struct RawCdrDecoder;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RawCdrError {
    TooLarge,
    /// RustDDS labels every sample a writer sends as little-endian XCDR1, so a
    /// frame in any other encoding would be misread by its subscribers.
    UnsupportedEncoding,
}

impl fmt::Display for RawCdrError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::TooLarge => "raw CDR payload exceeds the configured bound",
            Self::UnsupportedEncoding => "CDR frame is not little-endian XCDR1",
        })
    }
}

impl std::error::Error for RawCdrError {}

const RAW_CDR_ENCODINGS: [RepresentationIdentifier; 8] = [
    RepresentationIdentifier::CDR_BE,
    RepresentationIdentifier::CDR_LE,
    RepresentationIdentifier::PL_CDR_BE,
    RepresentationIdentifier::PL_CDR_LE,
    RepresentationIdentifier::CDR2_BE,
    RepresentationIdentifier::CDR2_LE,
    RepresentationIdentifier::XCDR2_BE,
    RepresentationIdentifier::XCDR2_LE,
];

impl DeserializerAdapter<Vec<u8>> for RawCdrAdapter {
    type Error = RawCdrError;
    type Decoded = Vec<u8>;

    fn supported_encodings() -> &'static [RepresentationIdentifier] {
        &RAW_CDR_ENCODINGS
    }

    fn transform_decoded(decoded: Self::Decoded) -> Vec<u8> {
        decoded
    }
}

impl DefaultDecoder<Vec<u8>> for RawCdrAdapter {
    type Decoder = RawCdrDecoder;
    const DECODER: Self::Decoder = RawCdrDecoder;
}

impl<'de> Decode<'de, Vec<u8>> for RawCdrDecoder {
    type Error = RawCdrError;

    fn decode_bytes(
        self,
        input_bytes: &'de [u8],
        encoding: RepresentationIdentifier,
    ) -> Result<Vec<u8>, Self::Error> {
        if input_bytes.len() > MAX_RAW_CDR_BYTES - ENCAPSULATION_BYTES {
            return Err(RawCdrError::TooLarge);
        }
        let mut frame = Vec::with_capacity(ENCAPSULATION_BYTES + input_bytes.len());
        frame.extend_from_slice(&encoding.to_bytes());
        frame.extend_from_slice(&[0, 0]);
        frame.extend_from_slice(input_bytes);
        Ok(frame)
    }
}

impl SerializerAdapter<Vec<u8>> for RawCdrAdapter {
    type Error = RawCdrError;

    fn output_encoding() -> RepresentationIdentifier {
        RepresentationIdentifier::CDR_LE
    }

    fn to_bytes(value: &Vec<u8>) -> Result<Bytes, Self::Error> {
        if value.len() > MAX_RAW_CDR_BYTES {
            return Err(RawCdrError::TooLarge);
        }
        match value.split_at_checked(ENCAPSULATION_BYTES) {
            Some((header, body)) if header[..2] == Self::output_encoding().to_bytes() => {
                Ok(Bytes::copy_from_slice(body))
            }
            _ => Err(RawCdrError::UnsupportedEncoding),
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub enum Reliability {
    BestEffort,
    Reliable,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub enum Durability {
    Volatile,
    TransientLocal,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub struct DdsQos {
    pub reliability: Reliability,
    pub durability: Durability,
    pub history_depth: u64,
}

impl Default for DdsQos {
    fn default() -> Self {
        Self {
            reliability: Reliability::BestEffort,
            durability: Durability::Volatile,
            history_depth: 1,
        }
    }
}

#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct DdsConfig {
    pub domain_id: u32,
    pub localhost_only: bool,
    pub automatic_discovery_range: Option<String>,
}

impl DdsConfig {
    pub fn from_env() -> Result<Self, DdsError> {
        let mut config = Self::default();
        if let Some(value) = env::var_os("ROS_DOMAIN_ID") {
            let value = value
                .to_str()
                .ok_or(DdsError::InvalidEnvironment("ROS_DOMAIN_ID"))?;
            config.domain_id = value
                .parse::<u32>()
                .map_err(|_| DdsError::InvalidEnvironment("ROS_DOMAIN_ID"))?;
            if config.domain_id > MAX_DOMAIN_ID {
                return Err(DdsError::InvalidEnvironment("ROS_DOMAIN_ID"));
            }
        }
        if let Some(value) = env::var_os("ROS_LOCALHOST_ONLY") {
            let value = value
                .to_str()
                .ok_or(DdsError::InvalidEnvironment("ROS_LOCALHOST_ONLY"))?;
            config.localhost_only = match value {
                "0" => false,
                "1" => true,
                _ => return Err(DdsError::InvalidEnvironment("ROS_LOCALHOST_ONLY")),
            };
        }
        config.automatic_discovery_range = env::var("ROS_AUTOMATIC_DISCOVERY_RANGE").ok();
        Ok(config)
    }
}

#[derive(Debug, Clone, Eq, PartialEq)]
pub enum DdsError {
    InvalidEnvironment(&'static str),
    InvalidName,
    InvalidTypeHash,
    QueueFull,
    Closed,
    Poisoned,
    Runtime(String),
}

impl fmt::Display for DdsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidEnvironment(name) => write!(f, "invalid {name}"),
            Self::InvalidName => f.write_str("invalid DDS name"),
            Self::InvalidTypeHash => f.write_str("invalid RIHS01 type hash"),
            Self::QueueFull => f.write_str("DDS reader queue is full"),
            Self::Closed => f.write_str("DDS endpoint is closed"),
            Self::Poisoned => f.write_str("DDS domain lock is poisoned"),
            Self::Runtime(error) => write!(f, "RTPS participant failed to start: {error}"),
        }
    }
}

impl std::error::Error for DdsError {}

/// Start the published RustDDS participant used by the CLI session. The
/// bounded reducer in this module remains the deterministic raw-sample edge
/// used by tests, while this participant owns SPDP/SEDP and RTPS sockets.
pub fn open_rtps_participant(config: &DdsConfig) -> Result<rustdds::DomainParticipant, DdsError> {
    let localhost = config.localhost_only
        || config
            .automatic_discovery_range
            .as_deref()
            .is_some_and(|range| range.eq_ignore_ascii_case("LOCALHOST"));
    let mut builder = rustdds::DomainParticipantBuilder::new(
        u16::try_from(config.domain_id)
            .map_err(|_| DdsError::InvalidEnvironment("ROS_DOMAIN_ID"))?,
    )
    // Loopback preference is safe for every discovery range. The explicit
    // network filter below is what enforces ROS_LOCALHOST_ONLY/LOCALHOST.
    .same_host_loopback(true);
    if localhost {
        builder = builder.with_only_networks([std::net::IpAddr::V4(std::net::Ipv4Addr::LOCALHOST)]);
    }
    builder
        .build()
        .map_err(|error| DdsError::Runtime(error.to_string()))
}

/// Convert a ROS graph topic name to the DDS topic name used by the ROS 2
/// RTPS mapping. ROS topic names always have a leading slash, while the DDS
/// topic is prefixed with `rt` and keeps the remaining path unchanged.
pub fn dds_topic_name(ros_name: &str) -> Option<String> {
    if !ros_name.starts_with('/')
        || ros_name.len() > MAX_TOPIC_BYTES
        || ros_name.contains("..")
        || ros_name.contains('\0')
    {
        return None;
    }
    Some(format!("rt{ros_name}"))
}

/// Convert a ROS 2 DDS topic name back to the ROS graph spelling.
pub fn ros_topic_name(dds_name: &str) -> Option<String> {
    let rest = dds_name.strip_prefix("rt/")?;
    if rest.is_empty() || rest.len() + 1 > MAX_TOPIC_BYTES || rest.contains("..") {
        return None;
    }
    Some(format!("/{rest}"))
}

/// Convert the generated ROS 2 DDS type spelling to the canonical ROS type
/// name used by AMENT schema catalogs and RIHS01 hashing.
pub fn ros_type_name(dds_name: &str) -> Option<String> {
    let (package, type_name) = dds_name.split_once("::msg::dds_::")?;
    if package.is_empty() || type_name.len() < 2 || !type_name.ends_with('_') {
        return None;
    }
    let type_name = &type_name[..type_name.len() - 1];
    if type_name.is_empty() || type_name.contains('/') || package.contains('/') {
        return None;
    }
    Some(format!("{package}/msg/{type_name}"))
}

/// Convert generated ROS 2 service/action endpoint type spellings to their
/// canonical interface names.  Request/response wrapper suffixes are removed
/// so discovery can join the two DDS endpoints without an identity allowlist.
pub fn ros_service_type_name(dds_name: &str) -> Option<String> {
    let (package, type_name) = dds_name.split_once("::srv::dds_::")?;
    let type_name = type_name.strip_suffix('_')?;
    let type_name = type_name
        .strip_suffix("_Request")
        .or_else(|| type_name.strip_suffix("_Response"))
        .unwrap_or(type_name);
    if package.is_empty() || type_name.is_empty() || type_name.contains('/') {
        return None;
    }
    Some(format!("{package}/srv/{type_name}"))
}

pub fn ros_action_type_name(dds_name: &str) -> Option<String> {
    let (package, type_name) = dds_name.split_once("::action::dds_::")?;
    let type_name = type_name.strip_suffix('_')?;
    let type_name = type_name
        .strip_suffix("_SendGoal_Request")
        .or_else(|| type_name.strip_suffix("_SendGoal_Response"))
        .or_else(|| type_name.strip_suffix("_GetResult_Request"))
        .or_else(|| type_name.strip_suffix("_GetResult_Response"))
        .or_else(|| type_name.strip_suffix("_CancelGoal_Request"))
        .or_else(|| type_name.strip_suffix("_FeedbackMessage"))
        .or_else(|| type_name.strip_suffix("_Goal"))
        .or_else(|| type_name.strip_suffix("_Result"))
        .or_else(|| type_name.strip_suffix("_Feedback"))
        .unwrap_or(type_name);
    if package.is_empty() || type_name.is_empty() || type_name.contains('/') {
        return None;
    }
    Some(format!("{package}/action/{type_name}"))
}

/// Convert a canonical ROS message type to the generated DDS type spelling.
pub fn dds_type_name(ros_name: &str) -> Option<String> {
    let (package, type_name) = ros_name.split_once("/msg/")?;
    if package.is_empty()
        || type_name.is_empty()
        || package.contains('/')
        || type_name.contains('/')
        || type_name.contains("..")
    {
        return None;
    }
    Some(format!("{package}::msg::dds_::{type_name}_"))
}

#[derive(Clone, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub struct DdsTopic {
    pub name: String,
    pub type_name: String,
    pub type_hash: String,
    pub qos: DdsQos,
}

impl DdsTopic {
    pub fn new(
        name: impl Into<String>,
        type_name: impl Into<String>,
        type_hash: impl Into<String>,
        qos: DdsQos,
    ) -> Result<Self, DdsError> {
        let name = name.into();
        let type_name = type_name.into();
        let type_hash = type_hash.into();
        if name.is_empty() || name.len() > MAX_TOPIC_BYTES || !name.starts_with('/') {
            return Err(DdsError::InvalidName);
        }
        if type_name.is_empty() || type_name.len() > MAX_TYPE_BYTES {
            return Err(DdsError::InvalidName);
        }
        if !valid_type_hash(&type_hash) {
            return Err(DdsError::InvalidTypeHash);
        }
        Ok(Self {
            name,
            type_name,
            type_hash,
            qos,
        })
    }
}

fn valid_type_hash(value: &str) -> bool {
    (value.len() == 64 && value.bytes().all(|byte| byte.is_ascii_hexdigit()))
        || (value.len() == 71
            && value.starts_with("RIHS01_")
            && value[7..].bytes().all(|byte| byte.is_ascii_hexdigit()))
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DdsSample {
    pub topic: String,
    pub writer_gid: u64,
    pub sequence: u64,
    pub type_hash: String,
    pub payload: Vec<u8>,
}

#[derive(Clone, Debug)]
struct TopicState {
    topic: DdsTopic,
    next_sequence: u64,
    writers: BTreeMap<u64, VecDeque<DdsSample>>,
    readers: usize,
}

#[derive(Default)]
struct DomainState {
    topics: BTreeMap<String, TopicState>,
    next_gid: u64,
}

#[derive(Clone)]
pub struct DdsParticipant {
    config: DdsConfig,
    state: Arc<Mutex<DomainState>>,
}

impl fmt::Debug for DdsParticipant {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("DdsParticipant")
            .field("config", &self.config)
            .finish_non_exhaustive()
    }
}

impl DdsParticipant {
    pub fn new(config: DdsConfig) -> Self {
        Self {
            config,
            state: Arc::new(Mutex::new(DomainState::default())),
        }
    }

    pub fn from_env() -> Result<Self, DdsError> {
        Ok(Self::new(DdsConfig::from_env()?))
    }

    pub fn config(&self) -> &DdsConfig {
        &self.config
    }

    pub fn declare_topic(&self, topic: DdsTopic) -> Result<(), DdsError> {
        let mut state = self.state.lock().map_err(|_| DdsError::Poisoned)?;
        if let Some(existing) = state.topics.get(&topic.name) {
            if existing.topic.type_hash != topic.type_hash
                || existing.topic.type_name != topic.type_name
            {
                return Err(DdsError::InvalidTypeHash);
            }
            return Ok(());
        }
        state.topics.insert(
            topic.name.clone(),
            TopicState {
                topic,
                next_sequence: 1,
                writers: BTreeMap::new(),
                readers: 0,
            },
        );
        Ok(())
    }

    pub fn reader_count(&self, topic: &str) -> usize {
        self.state
            .lock()
            .ok()
            .and_then(|state| state.topics.get(topic).map(|value| value.readers))
            .unwrap_or(0)
    }

    pub fn create_writer(&self, topic: &DdsTopic) -> Result<DdsWriter, DdsError> {
        self.declare_topic(topic.clone())?;
        let mut state = self.state.lock().map_err(|_| DdsError::Poisoned)?;
        state.next_gid = state.next_gid.saturating_add(1).max(1);
        let gid = state.next_gid;
        let topic_state = state.topics.get_mut(&topic.name).ok_or(DdsError::Closed)?;
        topic_state.writers.entry(gid).or_default();
        Ok(DdsWriter {
            participant: self.clone(),
            topic: topic.name.clone(),
            gid,
            closed: false,
        })
    }

    pub fn create_reader(&self, topic: &DdsTopic) -> Result<DdsReader, DdsError> {
        self.declare_topic(topic.clone())?;
        let mut state = self.state.lock().map_err(|_| DdsError::Poisoned)?;
        let topic_state = state.topics.get_mut(&topic.name).ok_or(DdsError::Closed)?;
        topic_state.readers = topic_state.readers.saturating_add(1);
        let mut queue = VecDeque::new();
        if topic.qos.durability == Durability::TransientLocal {
            for samples in topic_state.writers.values() {
                queue.extend(samples.iter().cloned());
            }
        }
        Ok(DdsReader {
            participant: self.clone(),
            topic: topic.name.clone(),
            queue,
            after: 0,
            closed: false,
        })
    }

    fn publish(&self, topic: &str, gid: u64, payload: Vec<u8>) -> Result<DdsSample, DdsError> {
        let mut state = self.state.lock().map_err(|_| DdsError::Poisoned)?;
        let topic_state = state.topics.get_mut(topic).ok_or(DdsError::Closed)?;
        let sequence = topic_state.next_sequence;
        topic_state.next_sequence = topic_state.next_sequence.saturating_add(1);
        let sample = DdsSample {
            topic: topic.to_owned(),
            writer_gid: gid,
            sequence,
            type_hash: topic_state.topic.type_hash.clone(),
            payload,
        };
        let history = topic_state.topic.qos.history_depth.max(1) as usize;
        let retained = topic_state.writers.entry(gid).or_default();
        retained.push_back(sample.clone());
        while retained.len() > history {
            retained.pop_front();
        }
        Ok(sample)
    }

    fn take_since(&self, topic: &str, after: u64) -> Result<Vec<DdsSample>, DdsError> {
        let state = self.state.lock().map_err(|_| DdsError::Poisoned)?;
        let topic_state = state.topics.get(topic).ok_or(DdsError::Closed)?;
        Ok(topic_state
            .writers
            .values()
            .flat_map(|samples| {
                samples
                    .iter()
                    .filter(|sample| sample.sequence > after)
                    .cloned()
            })
            .collect())
    }

    fn remove_writer(&self, topic: &str, gid: u64) {
        if let Ok(mut state) = self.state.lock()
            && let Some(topic_state) = state.topics.get_mut(topic)
        {
            topic_state.writers.remove(&gid);
        }
    }

    fn close_reader(&self, topic: &str) {
        if let Ok(mut state) = self.state.lock()
            && let Some(topic_state) = state.topics.get_mut(topic)
        {
            topic_state.readers = topic_state.readers.saturating_sub(1);
        }
    }
}

#[derive(Debug)]
pub struct DdsWriter {
    participant: DdsParticipant,
    topic: String,
    gid: u64,
    closed: bool,
}

impl Drop for DdsWriter {
    fn drop(&mut self) {
        self.close();
    }
}

impl DdsWriter {
    pub fn gid(&self) -> u64 {
        self.gid
    }
    pub fn publish(&mut self, payload: impl Into<Vec<u8>>) -> Result<DdsSample, DdsError> {
        if self.closed {
            return Err(DdsError::Closed);
        }
        self.participant
            .publish(&self.topic, self.gid, payload.into())
    }
    pub fn close(&mut self) {
        if !self.closed {
            self.participant.remove_writer(&self.topic, self.gid);
            self.closed = true;
        }
    }
}

#[derive(Debug)]
pub struct DdsReader {
    participant: DdsParticipant,
    topic: String,
    queue: VecDeque<DdsSample>,
    after: u64,
    closed: bool,
}

impl DdsReader {
    pub fn topic(&self) -> &str {
        &self.topic
    }
    pub fn poll(&mut self) -> Result<Option<DdsSample>, DdsError> {
        if self.closed {
            return Err(DdsError::Closed);
        }
        if let Some(sample) = self.queue.pop_front() {
            self.after = self.after.max(sample.sequence);
            return Ok(Some(sample));
        }
        let mut fresh = self.participant.take_since(&self.topic, self.after)?;
        fresh.sort_by_key(|sample| sample.sequence);
        self.queue.extend(fresh);
        let next = self.queue.pop_front();
        if let Some(sample) = &next {
            self.after = self.after.max(sample.sequence);
        }
        Ok(next)
    }
    pub fn close(&mut self) {
        if !self.closed {
            self.participant.close_reader(&self.topic);
            self.closed = true;
        }
    }
}

impl Drop for DdsReader {
    fn drop(&mut self) {
        self.close();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn topic(durability: Durability) -> DdsTopic {
        DdsTopic::new(
            "/tf_static",
            "tf2_msgs/msg/TFMessage",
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
    fn raw_cdr_adapter_keeps_exactly_one_encapsulation_header() {
        let frame = vec![0, 1, 0, 0, 42, 0, 0, 0];
        // RustDDS adds the header itself, so the writer hands over the body.
        let body = RawCdrAdapter::to_bytes(&frame).unwrap();
        assert_eq!(body[..], frame[4..]);
        let read = |encoding| RawCdrDecoder.decode_bytes(&body, encoding).unwrap();
        assert_eq!(read(RepresentationIdentifier::CDR_LE), frame);
        // A big-endian publisher stays distinguishable, but cannot be relabeled.
        let big_endian = read(RepresentationIdentifier::CDR_BE);
        assert_eq!(big_endian[..4], [0, 0, 0, 0]);
        for bad in [big_endian, vec![0, 1], Vec::new()] {
            let error = RawCdrAdapter::to_bytes(&bad).unwrap_err();
            assert_eq!(error, RawCdrError::UnsupportedEncoding);
        }
    }

    #[test]
    fn retained_samples_include_every_writer() {
        let participant = DdsParticipant::new(DdsConfig::default());
        let topic = topic(Durability::TransientLocal);
        let mut first = participant.create_writer(&topic).unwrap();
        let mut second = participant.create_writer(&topic).unwrap();
        first.publish(vec![1]).unwrap();
        second.publish(vec![2]).unwrap();
        let mut reader = participant.create_reader(&topic).unwrap();
        let mut values = Vec::new();
        while let Some(sample) = reader.poll().unwrap() {
            values.push(sample.payload);
            if values.len() == 2 {
                break;
            }
        }
        values.sort();
        assert_eq!(values, vec![vec![1], vec![2]]);
    }

    #[test]
    fn maps_ros_topics_to_the_rtps_names() {
        assert_eq!(dds_topic_name("/cmd_vel").as_deref(), Some("rt/cmd_vel"));
        assert_eq!(ros_topic_name("rt/cmd_vel").as_deref(), Some("/cmd_vel"));
        assert_eq!(ros_topic_name("cmd_vel"), None);
        assert_eq!(dds_topic_name("cmd_vel"), None);
    }

    #[test]
    fn maps_generated_ros_message_types() {
        let dds = "geometry_msgs::msg::dds_::Twist_";
        assert_eq!(
            ros_type_name(dds).as_deref(),
            Some("geometry_msgs/msg/Twist")
        );
        assert_eq!(
            dds_type_name("geometry_msgs/msg/Twist").as_deref(),
            Some(dds)
        );
        assert_eq!(ros_type_name("geometry_msgs::msg::Twist"), None);
    }
}
