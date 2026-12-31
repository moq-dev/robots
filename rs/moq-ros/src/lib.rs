//! Command-line surface for the zero-config ROS bridge.

use bytes::Bytes;
use moq_ros_dds::{
    BridgeConfig, CatalogDocument, CatalogTopic, CatalogType, CommandKind, CommandMessage,
    DdsConfig, LiveCommandBridge, MAX_CATALOG_BYTES, RawCdrAdapter, SchemaCatalog, dds_topic_name,
    dds_type_name, ros_topic_name, ros_type_name,
};
use moq_ros_dds::{DiscoveryMonitor, DiscoveryObservation, EndpointLocator, LocatorKind};
use rustdds::RTPSEntity;
use rustdds::dds::qos::HasQoSPolicy;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::OnceLock;
use std::time::{Instant, SystemTime, UNIX_EPOCH};
use url::Url;

pub const HELP: &str = "moq-ros — ROS 2 over Media over QUIC

Usage: moq-ros [command]

Usage:
  moq-ros up <url> [--token <jwt>] [--config <moq-ros.toml>]
  moq-ros join <url> [--prefix <path>] [--config <moq-ros.toml>]
  moq-ros [--help | --version]

Commands:
  up          Publish the local ROS 2 graph to a MoQ relay on demand
  join        Lazily mount a remote ROS 2 graph into the local DDS domain

Options:
  --token     Bearer JWT used for the relay session. It is never logged.
  --prefix    Local ROS namespace for a joined graph (default: /)
  --config    Optional topic/QoS overrides. No config file is required.";

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RelayUrl(String);

impl RelayUrl {
    pub fn parse(value: &str) -> Result<Self, CliError> {
        let (scheme, rest) = value.split_once("://").ok_or(CliError::InvalidUrl)?;
        if !matches!(scheme, "http" | "https" | "quic" | "moq" | "tcp" | "tls")
            || rest.is_empty()
            || rest.bytes().any(|byte| byte.is_ascii_whitespace())
        {
            return Err(CliError::InvalidUrl);
        }
        Ok(Self(value.to_owned()))
    }
    pub fn as_str(&self) -> &str {
        &self.0
    }

    /// Return a URL suitable for human-facing status output. Credentials and
    /// query parameters are removed before the value leaves the process.
    pub fn redacted(&self) -> String {
        let Ok(mut url) = Url::parse(&self.0) else {
            return format!(
                "{}://…",
                self.0
                    .split_once("://")
                    .map_or("unknown", |(scheme, _)| scheme)
            );
        };
        let _ = url.set_username("");
        let _ = url.set_password(None);
        url.set_query(None);
        url.set_fragment(None);
        url.to_string()
    }
}

#[derive(Clone, Debug, Default, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BridgeConfigFile {
    #[serde(default, alias = "include_prefix")]
    pub include_prefixes: Vec<String>,
    #[serde(default, alias = "exclude_prefix")]
    pub exclude_prefixes: Vec<String>,
    #[serde(default)]
    pub max_rate_hz: Option<u64>,
    #[serde(default)]
    pub priority: Option<u8>,
}

impl BridgeConfigFile {
    fn allows_topic(&self, topic: &str) -> bool {
        let included = self.include_prefixes.is_empty()
            || self
                .include_prefixes
                .iter()
                .any(|prefix| topic == prefix || topic.starts_with(&format!("{prefix}/")));
        let excluded = self
            .exclude_prefixes
            .iter()
            .any(|prefix| topic == prefix || topic.starts_with(&format!("{prefix}/")));
        included && !excluded
    }
}

impl BridgeConfigFile {
    pub fn read(path: impl AsRef<Path>) -> Result<Self, CliError> {
        let path = path.as_ref();
        let text = fs::read_to_string(path).map_err(|source| CliError::Config {
            path: path.to_owned(),
            source,
        })?;
        Self::parse(&text).map_err(|message| CliError::ConfigText {
            path: path.to_owned(),
            message,
        })
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let result: Self = toml::from_str(text).map_err(|error| error.to_string())?;
        if result.include_prefixes.len() > 4096 || result.exclude_prefixes.len() > 4096 {
            return Err("topic prefix limit exceeded".into());
        }
        if result
            .include_prefixes
            .iter()
            .chain(result.exclude_prefixes.iter())
            .any(|prefix| prefix.len() > 4096 || !prefix.starts_with('/'))
        {
            return Err("topic prefixes must start with / and be at most 4096 bytes".into());
        }
        Ok(result)
    }
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Command {
    Up {
        url: RelayUrl,
        token: Option<String>,
        config: Option<PathBuf>,
    },
    Join {
        url: RelayUrl,
        prefix: String,
        config: Option<PathBuf>,
    },
    Help,
    Version,
}

#[derive(Debug)]
pub enum CliError {
    InvalidUrl,
    MissingValue(&'static str),
    UnknownArgument(String),
    Config {
        path: PathBuf,
        source: std::io::Error,
    },
    ConfigText {
        path: PathBuf,
        message: String,
    },
    Session(String),
    Dds(moq_ros_dds::DdsError),
    Schema(moq_ros_dds::SchemaError),
    Bridge(moq_ros_dds::BridgeError),
}
impl fmt::Display for CliError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidUrl => {
                f.write_str("URL must use http://, https://, quic://, moq://, tcp://, or tls://")
            }
            Self::MissingValue(option) => write!(f, "missing value for {option}"),
            Self::UnknownArgument(value) => write!(f, "unexpected argument {value}"),
            Self::Config { path, source } => write!(f, "{}: {source}", path.display()),
            Self::ConfigText { path, message } => write!(f, "{}: {message}", path.display()),
            Self::Session(message) => f.write_str(message),
            Self::Dds(error) => error.fmt(f),
            Self::Schema(error) => error.fmt(f),
            Self::Bridge(error) => error.fmt(f),
        }
    }
}
impl std::error::Error for CliError {}
impl From<moq_ros_dds::DdsError> for CliError {
    fn from(value: moq_ros_dds::DdsError) -> Self {
        Self::Dds(value)
    }
}
impl From<moq_ros_dds::SchemaError> for CliError {
    fn from(value: moq_ros_dds::SchemaError) -> Self {
        Self::Schema(value)
    }
}
impl From<moq_ros_dds::BridgeError> for CliError {
    fn from(value: moq_ros_dds::BridgeError) -> Self {
        Self::Bridge(value)
    }
}

pub fn parse_args<I, S>(args: I) -> Result<Command, CliError>
where
    I: IntoIterator<Item = S>,
    S: Into<String>,
{
    let mut args = args.into_iter().map(Into::into);
    let Some(command) = args.next() else {
        return Ok(Command::Help);
    };
    if command == "--help" {
        return Ok(Command::Help);
    }
    if command == "--version" {
        if args.next().is_some() {
            return Err(CliError::UnknownArgument(
                "extra arguments after --version".into(),
            ));
        }
        return Ok(Command::Version);
    }
    match command.as_str() {
        "up" => {
            let url = RelayUrl::parse(&args.next().ok_or(CliError::MissingValue("<url>"))?)?;
            let mut token = None;
            let mut config = None;
            while let Some(arg) = args.next() {
                match arg.as_str() {
                    "--token" => {
                        token = Some(args.next().ok_or(CliError::MissingValue("--token"))?)
                    }
                    "--config" => {
                        config = Some(PathBuf::from(
                            args.next().ok_or(CliError::MissingValue("--config"))?,
                        ))
                    }
                    _ => return Err(CliError::UnknownArgument(arg)),
                }
            }
            Ok(Command::Up { url, token, config })
        }
        "join" => {
            let url = RelayUrl::parse(&args.next().ok_or(CliError::MissingValue("<url>"))?)?;
            let mut prefix = "/".to_owned();
            let mut config = None;
            while let Some(arg) = args.next() {
                match arg.as_str() {
                    "--prefix" => prefix = args.next().ok_or(CliError::MissingValue("--prefix"))?,
                    "--config" => {
                        config = Some(PathBuf::from(
                            args.next().ok_or(CliError::MissingValue("--config"))?,
                        ))
                    }
                    _ => return Err(CliError::UnknownArgument(arg)),
                }
            }
            if !prefix.starts_with('/') || prefix.contains("..") {
                return Err(CliError::UnknownArgument("invalid --prefix".into()));
            }
            Ok(Command::Join {
                url,
                prefix,
                config,
            })
        }
        _ => Err(CliError::UnknownArgument(command)),
    }
}

pub fn execute(command: Command) -> Result<String, CliError> {
    match command {
        Command::Help => Ok(HELP.to_owned()),
        Command::Version => Ok(format!("moq-ros {}", env!("CARGO_PKG_VERSION"))),
        Command::Up {
            url,
            token: _,
            config,
        } => {
            let config_file = config.map(BridgeConfigFile::read).transpose()?;
            let dds = DdsConfig::from_env()?;
            // Schema discovery is optional when no ROS installation is present,
            // while an explicitly set AMENT_PREFIX_PATH remains fail-closed.
            let schemas = if std::env::var_os("AMENT_PREFIX_PATH").is_some() {
                SchemaCatalog::from_env()?.len()
            } else {
                0
            };
            Ok(format!(
                "moq-ros up {} domain={} schemas={} config={}",
                url.redacted(),
                dds.domain_id,
                schemas,
                config_file.is_some()
            ))
        }
        Command::Join {
            url,
            prefix,
            config,
        } => {
            let config_file = config.map(BridgeConfigFile::read).transpose()?;
            let dds = DdsConfig::from_env()?;
            Ok(format!(
                "moq-ros join {} prefix={} domain={} config={}",
                url.redacted(),
                prefix,
                dds.domain_id,
                config_file.is_some()
            ))
        }
    }
}

fn now_micros() -> Result<moq_net::Timestamp, CliError> {
    let elapsed = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|error| CliError::Session(format!("clock before UNIX_EPOCH: {error}")))?;
    moq_net::Timestamp::from_micros(
        elapsed.as_micros().try_into().map_err(|_| {
            CliError::Session("wall clock is outside the MoQ timestamp range".into())
        })?,
    )
    .map_err(|error| CliError::Session(format!("invalid MoQ timestamp: {error}")))
}

fn now_millis() -> u64 {
    static CLOCK: OnceLock<(Instant, u64)> = OnceLock::new();
    let (started, epoch_millis) = CLOCK.get_or_init(|| {
        let epoch_millis = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |duration| {
                duration.as_millis().min(u128::from(u64::MAX)) as u64
            });
        (Instant::now(), epoch_millis)
    });
    epoch_millis.saturating_add(started.elapsed().as_millis().min(u128::from(u64::MAX)) as u64)
}

#[derive(Debug, Default)]
struct MonotonicTimestamp {
    last: Option<u64>,
}

impl MonotonicTimestamp {
    fn next(&mut self) -> Result<moq_net::Timestamp, CliError> {
        let now = now_micros()?.value();
        let value = self
            .last
            .map_or(now, |last| now.max(last.saturating_add(1)));
        self.last = Some(value);
        moq_net::Timestamp::from_micros(value)
            .map_err(|error| CliError::Session(format!("invalid MoQ timestamp: {error}")))
    }
}

fn session_error(error: impl fmt::Display) -> CliError {
    CliError::Session(error.to_string())
}

fn load_runtime(
    config: Option<PathBuf>,
) -> Result<(DdsConfig, SchemaCatalog, Option<BridgeConfigFile>), CliError> {
    let config_file = config.map(BridgeConfigFile::read).transpose()?;
    let dds = DdsConfig::from_env()?;
    let schemas = if std::env::var_os("AMENT_PREFIX_PATH").is_some() {
        SchemaCatalog::from_env()?
    } else {
        SchemaCatalog::new()
    };
    Ok((dds, schemas, config_file))
}

fn token_credentials(token: Option<String>) -> Result<Option<Vec<moq_net::auth::Token>>, CliError> {
    token
        .map(|value| {
            value
                .try_into()
                .map(|token| vec![token])
                .map_err(|_| CliError::Session("token must not be empty".into()))
        })
        .transpose()
}

fn topic_track_name(topic: &str) -> String {
    let path = moq_ros_dds::ros_bridge::track_path(b"", topic.as_bytes());
    path.strip_prefix("ros/")
        .unwrap_or(path.as_str())
        .to_owned()
}

fn bridge_marker_path(guid: rustdds::GUID) -> String {
    let mut name = String::from("bridge-origin-");
    for byte in guid.to_bytes() {
        use std::fmt::Write as _;
        let _ = write!(name, "{byte:02x}");
    }
    moq_ros_dds::ros_bridge::publish_path(b"", name.as_bytes())
}

fn command_route(prefix: &str) -> bool {
    prefix == ".ros/cmd"
        || prefix.starts_with(".ros/cmd/")
        || prefix.contains("/.ros/cmd/")
        || prefix.ends_with("/.ros/cmd")
}

fn marker_route(prefix: &str) -> bool {
    prefix.strip_prefix(".ros/pub/").is_some_and(|name| {
        name.starts_with("bridge-origin-")
            || prefix
                .split_once("/.ros/pub/")
                .is_some_and(|(_, suffix)| suffix.starts_with("bridge-origin-"))
    })
}

fn topic_qos() -> rustdds::QosPolicies {
    rustdds::QosPolicyBuilder::new()
        .history(rustdds::dds::qos::policy::History::KeepLast { depth: 64 })
        .resource_limits(rustdds::dds::qos::policy::ResourceLimits {
            max_samples: 4096,
            max_instances: 1024,
            max_samples_per_instance: 64,
        })
        .build()
}

fn remote_topic_qos(
    durability: Option<&str>,
    reliability: Option<&str>,
    history_depth: Option<u64>,
) -> rustdds::QosPolicies {
    let mut builder = rustdds::QosPolicyBuilder::new();
    if durability == Some("transient_local") {
        builder = builder.durability(rustdds::dds::qos::policy::Durability::TransientLocal);
    }
    if reliability == Some("reliable") {
        builder = builder.reliable(std::time::Duration::from_millis(100).into());
    } else {
        builder = builder.best_effort();
    }
    let depth = history_depth.unwrap_or(64).clamp(1, 4096) as i32;
    builder = builder
        .history(rustdds::dds::qos::policy::History::KeepLast { depth })
        .resource_limits(rustdds::dds::qos::policy::ResourceLimits {
            max_samples: 4096,
            max_instances: 1024,
            max_samples_per_instance: depth,
        });
    builder.build()
}

fn discovered_qos(qos: &rustdds::QosPolicies) -> rustdds::QosPolicies {
    let mut builder = rustdds::QosPolicyBuilder::new();
    if qos.durability() == Some(rustdds::dds::qos::policy::Durability::TransientLocal) {
        builder = builder.durability(rustdds::dds::qos::policy::Durability::TransientLocal);
    }
    if matches!(
        qos.reliability(),
        Some(rustdds::dds::qos::policy::Reliability::Reliable { .. })
    ) {
        builder = builder.reliable(std::time::Duration::from_millis(100).into());
    } else {
        builder = builder.best_effort();
    }
    let depth = match qos.history() {
        Some(rustdds::dds::qos::policy::History::KeepLast { depth }) => depth.clamp(1, 4096),
        Some(rustdds::dds::qos::policy::History::KeepAll) => 256,
        None => 1,
    };
    builder
        .history(rustdds::dds::qos::policy::History::KeepLast { depth })
        .resource_limits(rustdds::dds::qos::policy::ResourceLimits {
            max_samples: 16_384,
            max_instances: 1024,
            max_samples_per_instance: depth,
        })
        .build()
}

const MAX_LOCAL_TOPICS: usize = 4096;

fn catalog_value(
    types: &[CatalogType],
    topics: &[CatalogTopic],
    qos_profiles: &BTreeSet<String>,
) -> Result<serde_json::Value, CliError> {
    let document = CatalogDocument {
        version: 1,
        types: types.to_vec(),
        topics: topics.to_vec(),
        services: Vec::new(),
        actions: Vec::new(),
        cameras: Vec::new(),
        qos_profiles: qos_profiles.iter().cloned().collect(),
    };
    let bytes = document
        .to_json_bytes()
        .map_err(|error| CliError::Session(error.to_string()))?;
    serde_json::from_slice(&bytes).map_err(session_error)
}

fn qos_profile(qos: &rustdds::QosPolicies) -> String {
    let reliability = match qos.reliability() {
        Some(rustdds::dds::qos::policy::Reliability::Reliable { .. }) => "reliable",
        _ => "best_effort",
    };
    let durability = match qos.durability() {
        Some(rustdds::dds::qos::policy::Durability::TransientLocal) => "transient_local",
        _ => "volatile",
    };
    format!("{reliability}|{durability}|256")
}

fn parse_qos_profile(profile: &str) -> (Option<&str>, Option<&str>, Option<u64>) {
    let mut parts = profile.split('|');
    let reliability = parts.next();
    let durability = parts.next();
    let history_depth = parts.next().and_then(|value| value.parse().ok());
    (durability, reliability, history_depth)
}

fn retained_limit(qos: &rustdds::QosPolicies) -> usize {
    match qos.history() {
        Some(rustdds::dds::qos::policy::History::KeepLast { depth }) => {
            usize::try_from(depth.max(1)).unwrap_or(MAX_RETAINED_PER_WRITER)
        }
        Some(rustdds::dds::qos::policy::History::KeepAll) => MAX_RETAINED_PER_WRITER,
        None => 1,
    }
    .min(MAX_RETAINED_PER_WRITER)
}

fn history_subscription() -> moq_net::track::Subscription {
    moq_net::track::Subscription::default()
        .with_ranges([moq_net::track::Range::from(moq_net::track::Start::Oldest)
            .with_order(moq_net::track::Order::Ascending)])
}

type RawCdrReader = rustdds::no_key::DataReader<Vec<u8>, RawCdrAdapter>;
type RawCdrWriter = rustdds::no_key::DataWriter<Vec<u8>, RawCdrAdapter>;

struct LiveTopic {
    dds_name: String,
    qos: rustdds::QosPolicies,
    topic: rustdds::Topic,
    track: moq_net::track::Producer,
    reader: Option<RawCdrReader>,
    timestamp: MonotonicTimestamp,
    retained: BTreeMap<rustdds::GUID, VecDeque<(i64, Bytes)>>,
    last_emit_micros: Option<u64>,
}

struct MarkerTrack {
    _route: moq_net::origin::Route,
    producer: moq_net::track::Producer,
    timestamp: MonotonicTimestamp,
}

const MAX_RETAINED_PER_WRITER: usize = 256;
const MAX_RETAINED_FRAMES: usize = 4096;

#[derive(Debug, Deserialize)]
struct CommandWire {
    kind: String,
    #[serde(default)]
    expected_lease_epoch: Option<u64>,
    #[serde(default)]
    payload: Vec<u8>,
}

#[derive(Debug, Deserialize)]
struct BridgeOriginWire {
    topic: String,
    writer_guid: Vec<u8>,
}

fn command_kind(value: &str) -> Option<CommandKind> {
    match value {
        "claim" => Some(CommandKind::Claim),
        "heartbeat" => Some(CommandKind::Heartbeat),
        "release" => Some(CommandKind::Release),
        "takeover" => Some(CommandKind::Takeover),
        "estop" => Some(CommandKind::Estop),
        "clear_estop" => Some(CommandKind::ClearEstop),
        "twist" => Some(CommandKind::Twist),
        _ => None,
    }
}

fn decode_command(value: &[u8], trusted_path: &str) -> Result<CommandMessage, CliError> {
    if value.len() > 1024 * 1024 {
        return Err(CliError::Session("command frame exceeds 1 MiB".into()));
    }
    let wire: CommandWire = serde_json::from_slice(value).map_err(session_error)?;
    if trusted_path.len() > 4096 || wire.payload.len() > 64 * 1024 {
        return Err(CliError::Session("command frame exceeds its bound".into()));
    }
    let kind =
        command_kind(&wire.kind).ok_or_else(|| CliError::Session("unknown command kind".into()))?;
    let mut command = CommandMessage::from_relay_path(trusted_path.to_owned(), kind, wire.payload)
        .map_err(|error| CliError::Session(error.to_string()))?;
    command.expected_lease_epoch = wire.expected_lease_epoch;
    Ok(command)
}

fn writer_guid_bytes(guid: rustdds::GUID) -> Vec<u8> {
    guid.to_bytes().to_vec()
}

fn is_bridge_marker(value: &[u8]) -> Option<(String, rustdds::GUID)> {
    let marker: BridgeOriginWire = serde_json::from_slice(value).ok()?;
    if marker.topic.len() > 4096 || marker.writer_guid.len() != 16 {
        return None;
    }
    let mut bytes = [0u8; 16];
    bytes.copy_from_slice(&marker.writer_guid);
    Some((marker.topic, rustdds::GUID::from_bytes(bytes)))
}

fn publish_lease_snapshot(
    producer: &mut moq_json::snapshot::Producer<serde_json::Value>,
    clock: &mut MonotonicTimestamp,
    lease: moq_ros_dds::LeaseSnapshot,
) -> Result<(), CliError> {
    producer
        .update(
            &serde_json::json!({
                "lease_epoch": lease.lease_epoch,
                "owner": lease.owner,
                "rank": lease.rank,
                "estop": lease.estop,
                "estop_rank": lease.estop_rank,
                "changed_at": lease.changed_at,
                "ttl_ms": lease.ttl_ms,
            }),
            clock.next()?,
        )
        .map(|_| ())
        .map_err(session_error)
}

fn observe_fastdds_transport(
    participant: &rustdds::DomainParticipant,
    monitor: &mut DiscoveryMonitor,
) {
    let implementation = std::env::var("RMW_IMPLEMENTATION").unwrap_or_default();
    let transports = std::env::var("FASTDDS_BUILTIN_TRANSPORTS").unwrap_or_default();
    let fastdds_environment = implementation.to_ascii_lowercase().contains("fastrtps")
        || implementation.to_ascii_lowercase().contains("fastdds")
        || !transports.is_empty();
    for writer in participant.discovered_writers() {
        let mut locators = Vec::new();
        let mut has_shared_memory = false;
        let mut has_udp = false;
        for locator in writer
            .writer_proxy
            .unicast_locator_list
            .iter()
            .chain(writer.writer_proxy.multicast_locator_list.iter())
        {
            let (kind, local) = if locator.is_udp() {
                has_udp = true;
                (LocatorKind::Udpv4, locator.is_loopback())
            } else {
                has_shared_memory = true;
                (LocatorKind::SharedMemory, true)
            };
            locators.push(EndpointLocator { kind, local });
        }
        if !has_shared_memory || has_udp {
            continue;
        }
        let observation = DiscoveryObservation {
            participant_name: format!("{:?}", writer.publication_topic_data.participant_key),
            locators,
            udp_samples: 0,
            local_fastdds: fastdds_environment || has_shared_memory,
        };
        if let Some(diagnostic) = monitor.observe(&observation) {
            eprintln!("moq-ros: {diagnostic}");
            break;
        }
    }
}

fn decode_remote_catalog(value: serde_json::Value) -> Result<CatalogDocument, CliError> {
    let bytes = serde_json::to_vec(&value).map_err(session_error)?;
    if bytes.len() > MAX_CATALOG_BYTES {
        return Err(CliError::Session(
            "remote catalog exceeds the 1 MiB bound".into(),
        ));
    }
    CatalogDocument::from_json_bytes(&bytes).map_err(|error| CliError::Session(error.to_string()))
}

fn local_topic_name(prefix: &str, remote: &str) -> Option<String> {
    if !remote.starts_with('/') || remote.contains("..") || remote.len() > 4096 {
        return None;
    }
    let prefix = prefix.trim_end_matches('/');
    let local = if prefix.is_empty() {
        remote.to_owned()
    } else if remote == "/" {
        format!("{prefix}/")
    } else {
        format!("{prefix}{remote}")
    };
    (local.len() <= 4096 && local.starts_with('/')).then_some(local)
}

fn has_local_reader(participant: &rustdds::DomainParticipant, topic: &str) -> bool {
    participant
        .discovered_readers()
        .iter()
        .any(|reader| reader.subscription_topic_data.topic_name() == topic)
}

async fn forward_remote_topic(
    participant: rustdds::DomainParticipant,
    publisher: rustdds::Publisher,
    dds_name: String,
    dds_type: String,
    qos: rustdds::QosPolicies,
    track: moq_net::track::Consumer,
    marker: Arc<tokio::sync::Mutex<MarkerTrack>>,
) -> Result<(), CliError> {
    loop {
        while !has_local_reader(&participant, &dds_name) {
            tokio::time::sleep(std::time::Duration::from_millis(20)).await;
        }
        let topic = participant
            .create_topic(
                dds_name.clone(),
                dds_type.clone(),
                &qos,
                rustdds::TopicKind::NoKey,
            )
            .map_err(session_error)?;
        let writer = publisher
            .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos.clone()))
            .map_err(session_error)?;
        let marker_value = serde_json::to_vec(&serde_json::json!({
            "topic": dds_name.clone(),
            "writer_guid": writer_guid_bytes(writer.guid()),
        }))
        .map_err(session_error)?;
        {
            let mut marker = marker.lock().await;
            let timestamp = marker.timestamp.next()?;
            marker
                .producer
                .write_frame(moq_net::frame::Frame::new(
                    timestamp,
                    Bytes::from(marker_value),
                ))
                .map_err(session_error)?;
        }
        let subscription = track.subscribe(None).await.map_err(session_error)?;
        let mut ordered = subscription.ordered();
        loop {
            tokio::select! {
                group = ordered.next_group() => {
                    let Some(mut group) = group.map_err(session_error)? else {
                        return Ok(());
                    };
                    while let Some(frame) = group.read_frame().await.map_err(session_error)? {
                        writer
                            .write(frame.payload.to_vec(), None)
                            .map_err(session_error)?;
                    }
                }
                _ = tokio::time::sleep(std::time::Duration::from_millis(100)) => {
                    if !has_local_reader(&participant, &dds_name) {
                        break;
                    }
                }
            }
        }
    }
}

async fn consume_command_track(
    track: moq_net::track::Consumer,
    sender: tokio::sync::mpsc::Sender<Result<CommandMessage, CliError>>,
    trusted_path: String,
) {
    let Ok(subscription) = track.subscribe(history_subscription()).await else {
        return;
    };
    let mut ordered = subscription.ordered();
    loop {
        let group = match ordered.next_group().await {
            Ok(Some(group)) => group,
            Ok(None) | Err(_) => return,
        };
        let mut group = group;
        loop {
            match group.read_frame().await {
                Ok(Some(frame)) => {
                    if sender
                        .send(decode_command(&frame.payload, &trusted_path))
                        .await
                        .is_err()
                    {
                        return;
                    }
                }
                Ok(None) => break,
                Err(_) => return,
            }
        }
    }
}

async fn consume_command_path(
    consumer: moq_net::origin::Consumer,
    path: String,
    sender: tokio::sync::mpsc::Sender<Result<CommandMessage, CliError>>,
) -> String {
    let trusted_path = path.clone();
    let Ok(mut following) = consumer.follow(path, None) else {
        return trusted_path;
    };
    loop {
        let broadcast = match following.available().await {
            Ok(Some(broadcast)) => broadcast,
            Ok(None) => continue,
            Err(_) => return trusted_path,
        };
        let Ok(track) = broadcast.track("commands") else {
            continue;
        };
        consume_command_track(track, sender.clone(), trusted_path.clone()).await;
    }
}

async fn consume_bridge_origin_track(
    track: moq_net::track::Consumer,
    sender: tokio::sync::mpsc::Sender<(String, rustdds::GUID)>,
) {
    let Ok(subscription) = track.subscribe(history_subscription()).await else {
        return;
    };
    let mut ordered = subscription.ordered();
    loop {
        let group = match ordered.next_group().await {
            Ok(Some(group)) => group,
            Ok(None) | Err(_) => return,
        };
        let mut group = group;
        loop {
            match group.read_frame().await {
                Ok(Some(frame)) => {
                    if let Some(marker) = is_bridge_marker(&frame.payload)
                        && sender.send(marker).await.is_err()
                    {
                        return;
                    }
                }
                Ok(None) => break,
                Err(_) => return,
            }
        }
    }
}

async fn consume_bridge_origin_path(
    consumer: moq_net::origin::Consumer,
    path: String,
    sender: tokio::sync::mpsc::Sender<(String, rustdds::GUID)>,
) -> String {
    let Ok(mut following) = consumer.follow(path.clone(), None) else {
        return path;
    };
    loop {
        let broadcast = match following.available().await {
            Ok(Some(broadcast)) => broadcast,
            Ok(None) => continue,
            Err(_) => return path,
        };
        let Ok(track) = broadcast.track("bridge-origin") else {
            continue;
        };
        consume_bridge_origin_track(track, sender.clone()).await;
    }
}

async fn run_up(
    url: RelayUrl,
    token: Option<String>,
    config: Option<PathBuf>,
) -> Result<(), CliError> {
    let (dds, schemas, config_file) = load_runtime(config)?;
    let rtps = moq_ros_dds::open_rtps_participant(&dds)?;
    let mut discovery_monitor = DiscoveryMonitor::default();
    let origin = moq_tokio::origin::spawn();
    let route = origin
        .route(
            moq_ros_dds::ros_bridge::broadcast_path(b""),
            moq_net::origin::RouteOptions::default(),
        )
        .map_err(session_error)?;
    let track_info = || {
        let mut info = moq_net::track::Info::default()
            .with_timescale(moq_net::Timescale::MICRO)
            .with_max_age(None)
            .with_compression(moq_net::track::Compression::Deflate);
        if let Some(priority) = config_file.as_ref().and_then(|file| file.priority) {
            info = info.with_priority(priority.min(i8::MAX as u8) as i8);
        }
        info
    };
    let catalog_track = route
        .broadcast()
        .create_track("catalog", track_info())
        .ok_or_else(|| CliError::Session("catalog track already exists".into()))?;
    let lease_track = route
        .broadcast()
        .create_track("lease", track_info())
        .ok_or_else(|| CliError::Session("lease track already exists".into()))?;
    let mut catalog_clock = MonotonicTimestamp::default();
    let mut lease_clock = MonotonicTimestamp::default();
    let mut catalog = moq_json::snapshot::Producer::new(catalog_track, Default::default());
    let subscriber = rtps
        .create_subscriber(&topic_qos())
        .map_err(session_error)?;
    let publisher = rtps.create_publisher(&topic_qos()).map_err(session_error)?;
    let mut live_topics = BTreeMap::<String, LiveTopic>::new();
    let mut catalog_topics = Vec::<CatalogTopic>::new();
    let mut qos_profiles = BTreeSet::<String>::new();
    let mut command_bridge = LiveCommandBridge::new(BridgeConfig::default());
    let mut lease_producer = moq_json::snapshot::Producer::new(lease_track, Default::default());
    publish_lease_snapshot(
        &mut lease_producer,
        &mut lease_clock,
        command_bridge.lease(),
    )?;
    catalog
        .update(
            &catalog_value(&[], &catalog_topics, &qos_profiles)?,
            catalog_clock.next()?,
        )
        .map_err(session_error)?;
    let mut catalog_dirty = false;

    let subscriber_origin = moq_tokio::origin::spawn();
    let remote_consumer = subscriber_origin.consume();
    let mut client = moq_tokio::connect::Config::default()
        .init(Default::default())
        .map_err(session_error)?;
    if let Some(credentials) = token_credentials(token)? {
        client = client.with_credentials(credentials);
    }
    let connection = client
        .with_publisher(&origin)
        .with_subscriber(subscriber_origin)
        .connect(Url::parse(url.as_str()).map_err(session_error)?)
        .await
        .map_err(session_error)?;
    publish_lease_snapshot(
        &mut lease_producer,
        &mut lease_clock,
        command_bridge.lease(),
    )?;
    println!(
        "moq-ros up connected {} domain={} schemas={}",
        url.redacted(),
        dds.domain_id,
        schemas.len()
    );

    let (command_tx, mut command_rx) = tokio::sync::mpsc::channel(64);
    let (marker_tx, mut marker_rx) = tokio::sync::mpsc::channel(256);
    let (command_done_tx, mut command_done_rx) = tokio::sync::mpsc::channel(64);
    let (marker_done_tx, mut marker_done_rx) = tokio::sync::mpsc::channel(64);
    let mut announcements = remote_consumer.clone().with_hidden(true).announced();
    let mut command_paths = BTreeSet::<String>::new();
    let mut marker_paths = BTreeSet::<String>::new();
    let mut ignored_bridge_writers = BTreeSet::<rustdds::GUID>::new();
    let local_participant = rtps.guid();
    let mut cmd_writer: Option<RawCdrWriter> = if schemas.get("geometry_msgs/msg/Twist").is_some() {
        let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(32));
        let topic = rtps
            .create_topic(
                "rt/cmd_vel".to_owned(),
                "geometry_msgs::msg::dds_::Twist_".to_owned(),
                &qos,
                rustdds::TopicKind::NoKey,
            )
            .map_err(session_error)?;
        Some(
            publisher
                .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos))
                .map_err(session_error)?,
        )
    } else {
        None
    };

    loop {
        observe_fastdds_transport(&rtps, &mut discovery_monitor);
        while let Ok(path) = command_done_rx.try_recv() {
            command_paths.remove(&path);
        }
        while let Ok(path) = marker_done_rx.try_recv() {
            marker_paths.remove(&path);
        }
        while let Some(event) = announcements.try_next() {
            let prefix = match &event {
                moq_net::announce::Event::Present(announce)
                | moq_net::announce::Event::Absent(announce) => announce.prefix.as_str().to_owned(),
                _ => continue,
            };
            if command_route(&prefix) && matches!(event, moq_net::announce::Event::Present(_)) {
                if command_paths.insert(prefix.clone()) {
                    let done = command_done_tx.clone();
                    let consumer = remote_consumer.clone();
                    let sender = command_tx.clone();
                    tokio::spawn(async move {
                        let path = consume_command_path(consumer, prefix, sender).await;
                        let _ = done.send(path).await;
                    });
                }
            } else if marker_route(&prefix)
                && matches!(event, moq_net::announce::Event::Present(_))
                && marker_paths.insert(prefix.clone())
            {
                let done = marker_done_tx.clone();
                let consumer = remote_consumer.clone();
                let sender = marker_tx.clone();
                tokio::spawn(async move {
                    let path = consume_bridge_origin_path(consumer, prefix, sender).await;
                    let _ = done.send(path).await;
                });
            }
        }
        while let Ok((_, writer)) = marker_rx.try_recv() {
            ignored_bridge_writers.insert(writer);
        }
        while let Ok(command) = command_rx.try_recv() {
            let command = match command {
                Ok(command) => command,
                Err(error) => {
                    eprintln!("moq-ros: dropping malformed command: {error}");
                    continue;
                }
            };
            let result = match command_bridge.apply(&command, now_millis()) {
                Ok(result) => result,
                Err(error) => {
                    eprintln!("moq-ros: dropping unauthorized command: {error}");
                    continue;
                }
            };
            if result.accepted
                && command.kind == CommandKind::Twist
                && let Some(writer) = cmd_writer.as_mut()
            {
                writer.write(command.payload, None).map_err(session_error)?;
            }
            if result.emitted_zero_twist
                && let Some(writer) = cmd_writer.as_mut()
            {
                writer
                    .write(moq_ros_dds::zero_twist_payload(), None)
                    .map_err(session_error)?;
            }
            publish_lease_snapshot(&mut lease_producer, &mut lease_clock, result.state)?;
        }
        let timeout = command_bridge.tick(now_millis());
        if timeout.accepted {
            if timeout.emitted_zero_twist
                && let Some(writer) = cmd_writer.as_mut()
            {
                writer
                    .write(moq_ros_dds::zero_twist_payload(), None)
                    .map_err(session_error)?;
            }
            publish_lease_snapshot(&mut lease_producer, &mut lease_clock, timeout.state)?;
        }

        for discovered in rtps.discovered_topics() {
            let Some(remote_name) = ros_topic_name(discovered.topic_name()) else {
                continue;
            };
            if live_topics.contains_key(&remote_name)
                || config_file
                    .as_ref()
                    .is_some_and(|file| !file.allows_topic(&remote_name))
            {
                continue;
            }
            let Some(type_name) = ros_type_name(discovered.type_name()) else {
                continue;
            };
            let Some(schema) = schemas.get(&type_name) else {
                continue;
            };
            if live_topics.len() >= MAX_LOCAL_TOPICS {
                return Err(CliError::Session("local ROS topic limit exceeded".into()));
            }
            let qos = discovered_qos(&discovered.topic_data.qos());
            let topic = rtps
                .create_topic(
                    discovered.topic_name().clone(),
                    discovered.type_name().clone(),
                    &qos,
                    rustdds::TopicKind::NoKey,
                )
                .map_err(session_error)?;
            let track_name = topic_track_name(&remote_name);
            let track = route
                .broadcast()
                .create_track(track_name.clone(), track_info())
                .ok_or_else(|| CliError::Session("DDS topic track already exists".into()))?;
            let profile = qos_profile(&qos);
            qos_profiles.insert(profile.clone());
            catalog_topics.push(CatalogTopic {
                name: remote_name.clone(),
                type_name,
                type_hash: schema.type_hash.clone(),
                qos_profile: profile,
            });
            catalog_dirty = true;
            live_topics.insert(
                remote_name,
                LiveTopic {
                    dds_name: discovered.topic_name().clone(),
                    qos,
                    topic,
                    track,
                    reader: None,
                    timestamp: MonotonicTimestamp::default(),
                    retained: BTreeMap::new(),
                    last_emit_micros: None,
                },
            );
        }
        if catalog_dirty {
            let catalog_types = schemas
                .catalog_types_for(catalog_topics.iter().map(|topic| topic.type_name.as_str()))?;
            let catalog_document = catalog_value(&catalog_types, &catalog_topics, &qos_profiles)?;
            catalog
                .update(&catalog_document, catalog_clock.next()?)
                .map_err(session_error)?;
            catalog_dirty = false;
        }

        for live in live_topics.values_mut() {
            let transient_local = live.qos.durability()
                == Some(rustdds::dds::qos::policy::Durability::TransientLocal);
            if !live.track.demand().wanted() && !transient_local {
                live.reader = None;
                continue;
            }
            if live.reader.is_none() {
                live.reader = Some(
                    subscriber
                        .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(
                            &live.topic,
                            Some(live.qos.clone()),
                        )
                        .map_err(session_error)?,
                );
            }
            let reader = live
                .reader
                .as_mut()
                .ok_or_else(|| CliError::Session("DDS reader was not created".into()))?;
            if transient_local {
                let discovered_writers = rtps
                    .discovered_writers()
                    .into_iter()
                    .filter(|writer| writer.publication_topic_data.topic_name == live.dds_name)
                    .map(|writer| writer.publication_topic_data.key)
                    .collect::<BTreeSet<_>>();
                live.retained
                    .retain(|writer_guid, _| discovered_writers.contains(writer_guid));
            }
            let mut changed = false;
            while let Some(sample) = reader.take_next_sample().map_err(session_error)? {
                let info = sample.sample_info();
                let writer_guid = info.writer_guid();
                if writer_guid.prefix == local_participant.prefix
                    || ignored_bridge_writers.contains(&writer_guid)
                {
                    continue;
                }
                let sequence: i64 = info.sample_identity().sequence_number.into();
                let payload = Bytes::from(sample.into_value());
                if transient_local {
                    let writer_samples = live.retained.entry(writer_guid).or_default();
                    writer_samples.push_back((sequence, payload));
                    while writer_samples.len() > retained_limit(&live.qos) {
                        writer_samples.pop_front();
                    }
                    while live.retained.values().map(VecDeque::len).sum::<usize>()
                        > MAX_RETAINED_FRAMES
                    {
                        let Some((oldest_writer, _)) = live
                            .retained
                            .iter()
                            .filter_map(|(guid, samples)| {
                                samples.front().map(|(sequence, _)| (*guid, *sequence))
                            })
                            .min_by_key(|(_, sequence)| *sequence)
                        else {
                            break;
                        };
                        let remove_writer =
                            live.retained
                                .get_mut(&oldest_writer)
                                .is_some_and(|samples| {
                                    samples.pop_front();
                                    samples.is_empty()
                                });
                        if remove_writer {
                            live.retained.remove(&oldest_writer);
                        }
                    }
                    changed = true;
                } else {
                    let allowed = config_file
                        .as_ref()
                        .and_then(|file| file.max_rate_hz)
                        .is_none_or(|rate| {
                            rate == 0
                                || live.last_emit_micros.is_none_or(|last| {
                                    now_micros().ok().is_some_and(|now| {
                                        now.value() >= last.saturating_add(1_000_000 / rate.max(1))
                                    })
                                })
                        });
                    if allowed {
                        live.track
                            .write_frame(moq_net::frame::Frame::new(
                                live.timestamp.next()?,
                                payload,
                            ))
                            .map_err(session_error)?;
                        live.last_emit_micros = Some(now_micros()?.value());
                    }
                }
            }
            if transient_local && changed {
                let retained = live
                    .retained
                    .values()
                    .flat_map(|samples| samples.iter().map(|(_, payload)| payload.clone()))
                    .collect::<Vec<_>>();
                let Some(first) = retained.first().cloned() else {
                    continue;
                };
                let mut group = live
                    .track
                    .append_group(moq_net::frame::Frame::new(live.timestamp.next()?, first))
                    .map_err(session_error)?;
                for payload in retained.iter().skip(1) {
                    group
                        .write_frame(moq_net::frame::Frame::new(
                            live.timestamp.next()?,
                            payload.clone(),
                        ))
                        .map_err(session_error)?;
                }
                group.finish().map_err(session_error)?;
            }
        }
        tokio::select! {
            result = connection.closed() => {
                result.map_err(|error| {
                    CliError::Session(format!("up connection closed: {error}"))
                })?;
                break;
            }
            _ = tokio::time::sleep(std::time::Duration::from_millis(20)) => {}
        }
    }
    Ok(())
}

/// Start the long-lived MoQ session for a parsed command.
///
/// The synchronous [`execute`] function remains useful for validation and
/// help output. The real command path enters the published `moq-tokio`
/// session and does not return until the connection has permanently closed.
pub async fn run(command: Command) -> Result<(), CliError> {
    match command {
        Command::Help | Command::Version => {
            println!("{}", execute(command)?);
            Ok(())
        }
        Command::Up { url, token, config } => run_up(url, token, config).await,
        Command::Join {
            url,
            prefix,
            config,
        } => {
            let (dds, schemas, config_file) = load_runtime(config)?;
            let rtps = moq_ros_dds::open_rtps_participant(&dds)?;
            let mut discovery_monitor = DiscoveryMonitor::default();
            let origin = moq_tokio::origin::spawn();
            let subscriber_origin = origin.clone();
            let consumer = subscriber_origin.consume();
            let client = moq_tokio::connect::Config::default()
                .init(Default::default())
                .map_err(session_error)?;
            let connection = client
                .with_publisher(&origin)
                .with_subscriber(subscriber_origin)
                .connect(Url::parse(url.as_str()).map_err(session_error)?)
                .await
                .map_err(session_error)?;
            let broadcast = consumer
                .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
                .await
                .map_err(|error| {
                    CliError::Session(format!("ros broadcast request failed: {error}"))
                })?;
            let catalog_track = broadcast.track("catalog").map_err(|error| {
                CliError::Session(format!("ros catalog track is unavailable: {error}"))
            })?;
            let mut catalog_config = moq_json::snapshot::consumer::Config::default();
            catalog_config.max_size = Some(MAX_CATALOG_BYTES);
            let mut catalog_reader = moq_json::snapshot::Consumer::<serde_json::Value>::new(
                catalog_track,
                catalog_config,
            );
            let mut marker: Option<Arc<tokio::sync::Mutex<MarkerTrack>>> = None;
            println!(
                "moq-ros join connected {} prefix={} domain={} schemas={}",
                url.redacted(),
                prefix,
                dds.domain_id,
                schemas.len()
            );
            let publisher = rtps.create_publisher(&topic_qos()).map_err(session_error)?;
            let mut tasks = Vec::new();
            let mut seen_tracks = BTreeSet::new();
            loop {
                observe_fastdds_transport(&rtps, &mut discovery_monitor);
                tokio::select! {
                    snapshot = catalog_reader.next() => {
                        let Some(snapshot) = snapshot.map_err(|error| {
                            CliError::Session(format!("ros catalog snapshot failed: {error}"))
                        })? else {
                            break;
                        };
                        let remote = decode_remote_catalog(snapshot.value)?;
                        if marker.is_none() {
                            let marker_route = origin
                                .route(
                                    bridge_marker_path(rtps.guid()),
                                    moq_net::origin::RouteOptions::default(),
                                )
                                .map_err(session_error)?;
                            let marker_info = moq_net::track::Info::default()
                                .with_timescale(moq_net::Timescale::MICRO)
                                .with_max_age(None)
                                .with_compression(moq_net::track::Compression::Deflate);
                            let marker_track = marker_route
                                .broadcast()
                                .create_track("bridge-origin", marker_info)
                                .ok_or_else(|| {
                                    CliError::Session("bridge-origin track already exists".into())
                                })?;
                            marker = Some(Arc::new(tokio::sync::Mutex::new(MarkerTrack {
                                _route: marker_route,
                                producer: marker_track,
                                timestamp: MonotonicTimestamp::default(),
                            })));
                        }
                        let marker = marker.as_ref().expect("marker route initialized");
                        for entry in remote.topics {
                            let track_name = topic_track_name(&entry.name);
                            if !seen_tracks.insert(track_name.clone()) {
                                continue;
                            }
                            if config_file
                                .as_ref()
                                .is_some_and(|file| !file.allows_topic(&entry.name))
                            {
                                continue;
                            }
                            let Some(local_name) = local_topic_name(&prefix, &entry.name) else {
                                eprintln!("moq-ros: skipping invalid remote topic {:?}", entry.name);
                                continue;
                            };
                            let Some(schema) = schemas.get(&entry.type_name) else {
                                eprintln!(
                                    "moq-ros: skipping {} because {} is not installed locally",
                                    entry.name, entry.type_name
                                );
                                continue;
                            };
                            if schema.type_hash != entry.type_hash {
                                eprintln!(
                                    "moq-ros: skipping {} because its RIHS01 hash does not match",
                                    entry.name
                                );
                                continue;
                            }
                            let Some(dds_name) = dds_topic_name(&local_name) else {
                                eprintln!(
                                    "moq-ros: skipping {} because its local DDS topic name is invalid",
                                    entry.name
                                );
                                continue;
                            };
                            let Some(dds_type) = dds_type_name(&entry.type_name) else {
                                eprintln!(
                                    "moq-ros: skipping {} because its ROS message type is invalid",
                                    entry.name
                                );
                                continue;
                            };
                            let (durability, reliability, history_depth) =
                                parse_qos_profile(&entry.qos_profile);
                            let remote_qos = remote_topic_qos(durability, reliability, history_depth);
                            let track = broadcast.track(&track_name).map_err(|error| {
                                CliError::Session(format!("topic track {track_name} is unavailable: {error}"))
                            })?;
                            tasks.push(tokio::spawn(forward_remote_topic(
                                rtps.clone(),
                                publisher.clone(),
                                dds_name,
                                dds_type,
                                remote_qos,
                                track,
                                marker.clone(),
                            )));
                        }
                    }
                    result = connection.closed() => {
                        result.map_err(|error| {
                            CliError::Session(format!("join connection closed: {error}"))
                        })?;
                        break;
                    }
                }
            }
            for task in tasks {
                task.abort();
                let _ = task.await;
            }
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_zero_config_commands_without_logging_tokens() {
        let command = parse_args(["up", "https://relay.example", "--token", "secret"]).unwrap();
        assert!(matches!(command, Command::Up { token: Some(ref value), .. } if value == "secret"));
        let output = execute(command).unwrap();
        assert!(!output.contains("secret"));
        let command = parse_args(["up", "https://relay.example/path?token=secret"]).unwrap();
        assert!(!execute(command).unwrap().contains("secret"));
    }

    #[test]
    fn config_is_bounded_and_explicit() {
        let config =
            BridgeConfigFile::parse("include_prefix = [\"/tf\", \"/scan\"]\npriority = 42")
                .unwrap();
        assert_eq!(config.include_prefixes.len(), 2);
        assert_eq!(config.priority, Some(42));
        assert!(BridgeConfigFile::parse("unknown = 1").is_err());
    }
}
