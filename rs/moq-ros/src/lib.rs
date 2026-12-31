//! Command-line surface for the zero-config ROS bridge.

use base64::Engine;
use bytes::Bytes;
use moq_ros_dds::{
    BridgeConfig, CatalogDocument, CatalogTopic, CatalogType, CmdVelFrame, CommandKind,
    CommandMessage, DdsConfig, LiveCommandBridge, MAX_CATALOG_BYTES, PublishTarget, RawCdrAdapter,
    SchemaCatalog, dds_topic_name, dds_type_name, ros_action_type_name, ros_service_type_name,
    ros_topic_name, ros_type_name,
};
use moq_ros_dds::{DiscoveryMonitor, DiscoveryObservation, EndpointLocator, LocatorKind};
use moq_ros_dds::{action_endpoint, service_endpoint};
use moq_ros_rattle::CompiledSchema;
use rustdds::RTPSEntity;
use rustdds::dds::qos::HasQoSPolicy;
use rustdds::dds::statusevents::{DataWriterStatus, StatusEvented};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Instant, SystemTime, UNIX_EPOCH};
use url::Url;

pub mod rpc;

pub const HELP: &str = "moq-ros — ROS 2 over Media over QUIC

Usage: moq-ros [command]

Usage:
  moq-ros up <url> [--token <jwt>] [--config <moq-ros.toml>] [--msg-path <dir>]...
  moq-ros join <url> [--prefix <path>] [--config <moq-ros.toml>] [--msg-path <dir>]...
  moq-ros service list <url>
  moq-ros service call <url> <srv> [json] [--lease-epoch <u64>]
  moq-ros action list <url>
  moq-ros action send_goal <url> <act> <json> [--lease-epoch <u64>]
  moq-ros [--help | --version]

Commands:
  up          Publish the local ROS 2 graph to a MoQ relay on demand
  join        Lazily mount a remote ROS 2 graph into the local DDS domain
  service     List or call remote ROS 2 Services without a ROS installation
  action      List or send a goal to remote ROS 2 Actions without a ROS installation

Options:
  --token     Bearer JWT used for the relay session. It is never logged.
  --prefix    Local ROS namespace for a joined graph (default: /)
  --config    Optional topic/QoS overrides. No config file is required.
  --msg-path  Additional ROS schema directory. May be repeated.

Environment:
  MOQ_OPERATOR_ID  Verified operator id used for service and action RPC dials.";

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
    #[serde(default)]
    pub max_age_ms: Option<u64>,
    #[serde(default)]
    pub force_reliable: bool,
    #[serde(default)]
    pub force_datagram: bool,
    #[serde(default)]
    pub reliability: Option<String>,
    #[serde(default)]
    pub durability: Option<String>,
    #[serde(default, alias = "topics")]
    pub topic_overrides: BTreeMap<String, TopicOverride>,
    /// Explicit allowlist for acknowledged fenced `.ros/pub` writes.
    /// An empty set is deny-by-default.
    #[serde(default, alias = "publish_allowlist")]
    pub publish_topics: BTreeSet<String>,
}

#[derive(Clone, Debug, Default, Deserialize, Eq, PartialEq, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct TopicOverride {
    pub max_rate_hz: Option<u64>,
    pub max_age_ms: Option<u64>,
    pub priority: Option<u8>,
    pub force_reliable: bool,
    pub force_datagram: bool,
    pub reliability: Option<String>,
    pub durability: Option<String>,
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

    fn allows_publish(&self, topic: &str) -> bool {
        self.publish_topics.contains(topic)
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
        if result.publish_topics.len() > 4096
            || result
                .publish_topics
                .iter()
                .any(|topic| !topic.starts_with('/') || topic.len() > 4096 || topic.contains(".."))
        {
            return Err("publish topics must start with / and be at most 4096 bytes".into());
        }
        if result.force_reliable && result.force_datagram {
            return Err("force_reliable and force_datagram cannot both be enabled".into());
        }
        validate_qos_override(result.reliability.as_deref(), result.durability.as_deref())?;
        for (topic, override_policy) in &result.topic_overrides {
            if !topic.starts_with('/') || topic.len() > 4096 || topic.contains("..") {
                return Err(format!("invalid topic override {topic:?}"));
            }
            if override_policy.force_reliable && override_policy.force_datagram {
                return Err(format!(
                    "topic override {topic:?} enables force_reliable and force_datagram"
                ));
            }
            if (result.force_reliable && override_policy.force_datagram)
                || (result.force_datagram && override_policy.force_reliable)
            {
                return Err(format!(
                    "topic override {topic:?} conflicts with the global force policy"
                ));
            }
            validate_qos_override(
                override_policy.reliability.as_deref(),
                override_policy.durability.as_deref(),
            )?;
        }
        Ok(result)
    }

    fn override_for(&self, topic: &str) -> TopicOverride {
        let mut value = TopicOverride {
            max_rate_hz: self.max_rate_hz,
            max_age_ms: self.max_age_ms,
            priority: self.priority,
            force_reliable: self.force_reliable,
            force_datagram: self.force_datagram,
            reliability: self.reliability.clone(),
            durability: self.durability.clone(),
        };
        if let Some(specific) = self
            .topic_overrides
            .iter()
            .filter(|(prefix, _)| {
                topic == prefix.as_str() || topic.starts_with(&format!("{prefix}/"))
            })
            .max_by_key(|(prefix, _)| prefix.len())
            .map(|(_, value)| value)
        {
            if specific.max_rate_hz.is_some() {
                value.max_rate_hz = specific.max_rate_hz;
            }
            if specific.max_age_ms.is_some() {
                value.max_age_ms = specific.max_age_ms;
            }
            if specific.priority.is_some() {
                value.priority = specific.priority;
            }
            if specific.reliability.is_some() {
                value.reliability = specific.reliability.clone();
            }
            if specific.durability.is_some() {
                value.durability = specific.durability.clone();
            }
            value.force_reliable |= specific.force_reliable;
            value.force_datagram |= specific.force_datagram;
        }
        value
    }
}

fn validate_qos_override(
    reliability: Option<&str>,
    durability: Option<&str>,
) -> Result<(), String> {
    if reliability.is_some_and(|value| !matches!(value, "reliable" | "best_effort")) {
        return Err("reliability must be reliable or best_effort".into());
    }
    if durability.is_some_and(|value| !matches!(value, "transient_local" | "volatile")) {
        return Err("durability must be transient_local or volatile".into());
    }
    Ok(())
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum Command {
    Up {
        url: RelayUrl,
        token: Option<String>,
        config: Option<PathBuf>,
        msg_paths: Vec<PathBuf>,
    },
    Join {
        url: RelayUrl,
        prefix: String,
        config: Option<PathBuf>,
        msg_paths: Vec<PathBuf>,
    },
    ServiceList {
        url: RelayUrl,
        token: Option<String>,
    },
    ServiceCall {
        url: RelayUrl,
        service: String,
        json: Option<String>,
        lease_epoch: Option<u64>,
        token: Option<String>,
    },
    ActionList {
        url: RelayUrl,
        token: Option<String>,
    },
    ActionSendGoal {
        url: RelayUrl,
        action: String,
        json: String,
        lease_epoch: Option<u64>,
        token: Option<String>,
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
            let mut msg_paths = Vec::new();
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
                    "--msg-path" => msg_paths.push(PathBuf::from(
                        args.next().ok_or(CliError::MissingValue("--msg-path"))?,
                    )),
                    _ => return Err(CliError::UnknownArgument(arg)),
                }
            }
            Ok(Command::Up {
                url,
                token,
                config,
                msg_paths,
            })
        }
        "join" => {
            let url = RelayUrl::parse(&args.next().ok_or(CliError::MissingValue("<url>"))?)?;
            let mut prefix = "/".to_owned();
            let mut config = None;
            let mut msg_paths = Vec::new();
            while let Some(arg) = args.next() {
                match arg.as_str() {
                    "--prefix" => prefix = args.next().ok_or(CliError::MissingValue("--prefix"))?,
                    "--config" => {
                        config = Some(PathBuf::from(
                            args.next().ok_or(CliError::MissingValue("--config"))?,
                        ))
                    }
                    "--msg-path" => msg_paths.push(PathBuf::from(
                        args.next().ok_or(CliError::MissingValue("--msg-path"))?,
                    )),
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
                msg_paths,
            })
        }
        "service" | "action" => {
            let kind = command;
            let operation = args.next().ok_or(CliError::MissingValue("<operation>"))?;
            let url = RelayUrl::parse(&args.next().ok_or(CliError::MissingValue("<url>"))?)?;
            match (kind.as_str(), operation.as_str()) {
                ("service", "list") => {
                    let mut token = None;
                    while let Some(value) = args.next() {
                        if value.starts_with("--token=") {
                            return Err(CliError::UnknownArgument(
                                "invalid service call option".into(),
                            ));
                        }
                        if value != "--token" {
                            return Err(CliError::UnknownArgument(
                                "unexpected service list option".into(),
                            ));
                        }
                        token = Some(args.next().ok_or(CliError::MissingValue("--token"))?);
                    }
                    Ok(Command::ServiceList { url, token })
                }
                ("action", "list") => {
                    let mut token = None;
                    while let Some(value) = args.next() {
                        if value != "--token" {
                            return Err(CliError::UnknownArgument(
                                "unexpected action list option".into(),
                            ));
                        }
                        token = Some(args.next().ok_or(CliError::MissingValue("--token"))?);
                    }
                    Ok(Command::ActionList { url, token })
                }
                ("service", "call") => {
                    let service = args.next().ok_or(CliError::MissingValue("<srv>"))?;
                    let mut json = None;
                    let mut lease_epoch = None;
                    let mut token = None;
                    while let Some(value) = args.next() {
                        if value == "--lease-epoch" {
                            lease_epoch = Some(
                                args.next()
                                    .ok_or(CliError::MissingValue("--lease-epoch"))?
                                    .parse()
                                    .map_err(|_| {
                                        CliError::UnknownArgument("invalid --lease-epoch".into())
                                    })?,
                            );
                        } else if value == "--token" {
                            token = Some(args.next().ok_or(CliError::MissingValue("--token"))?);
                        } else if json.is_none() && !value.starts_with("--") {
                            json = Some(value);
                        } else {
                            return Err(CliError::UnknownArgument(value));
                        }
                    }
                    Ok(Command::ServiceCall {
                        url,
                        service,
                        json,
                        lease_epoch,
                        token,
                    })
                }
                ("action", "send_goal") => {
                    let action = args.next().ok_or(CliError::MissingValue("<act>"))?;
                    let json = args.next().ok_or(CliError::MissingValue("<json>"))?;
                    if json.starts_with("--") {
                        return Err(CliError::UnknownArgument("missing action goal JSON".into()));
                    }
                    let mut lease_epoch = None;
                    let mut token = None;
                    while let Some(value) = args.next() {
                        if value == "--token" {
                            token = Some(args.next().ok_or(CliError::MissingValue("--token"))?);
                            continue;
                        }
                        if value != "--lease-epoch" {
                            return Err(CliError::UnknownArgument(value));
                        }
                        lease_epoch = Some(
                            args.next()
                                .ok_or(CliError::MissingValue("--lease-epoch"))?
                                .parse()
                                .map_err(|_| {
                                    CliError::UnknownArgument("invalid --lease-epoch".into())
                                })?,
                        );
                    }
                    Ok(Command::ActionSendGoal {
                        url,
                        action,
                        json,
                        lease_epoch,
                        token,
                    })
                }
                _ => Err(CliError::UnknownArgument(format!(
                    "unknown {kind} operation {operation}"
                ))),
            }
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
            msg_paths,
        } => {
            let config_file = config.map(BridgeConfigFile::read).transpose()?;
            let dds = DdsConfig::from_env()?;
            // Schema discovery is optional when no ROS installation is present,
            // while an explicitly set AMENT_PREFIX_PATH remains fail-closed.
            let mut schemas = if std::env::var_os("AMENT_PREFIX_PATH").is_some() {
                SchemaCatalog::from_env()?
            } else {
                SchemaCatalog::new()
            };
            for path in &msg_paths {
                schemas.scan_prefix(path)?;
            }
            Ok(format!(
                "moq-ros up {} domain={} schemas={} config={}",
                url.redacted(),
                dds.domain_id,
                schemas.len(),
                config_file.is_some()
            ))
        }
        Command::Join {
            url,
            prefix,
            config,
            msg_paths,
        } => {
            let config_file = config.map(BridgeConfigFile::read).transpose()?;
            let dds = DdsConfig::from_env()?;
            let mut schemas = if std::env::var_os("AMENT_PREFIX_PATH").is_some() {
                SchemaCatalog::from_env()?
            } else {
                SchemaCatalog::new()
            };
            for path in &msg_paths {
                schemas.scan_prefix(path)?;
            }
            Ok(format!(
                "moq-ros join {} prefix={} domain={} schemas={} config={}",
                url.redacted(),
                prefix,
                dds.domain_id,
                schemas.len(),
                config_file.is_some()
            ))
        }
        Command::ServiceList { .. } => Err(CliError::Session(
            "remote service RPC is unavailable".into(),
        )),
        Command::ServiceCall {
            url,
            service,
            json,
            lease_epoch,
            token: _,
        } => {
            if service.is_empty() || service.len() > 4096 || service.contains("..") {
                return Err(CliError::Session("invalid service name".into()));
            }
            if json.as_deref().is_some_and(|value| value.starts_with("--")) {
                return Err(CliError::Session("missing service request JSON".into()));
            }
            if let Some(value) = &json {
                serde_json::from_str::<serde_json::Value>(value).map_err(session_error)?;
            }
            let _ = (url, lease_epoch, json);
            Err(CliError::Session(
                "remote service RPC is unavailable".into(),
            ))
        }
        Command::ActionList { .. } => {
            Err(CliError::Session("remote action RPC is unavailable".into()))
        }
        Command::ActionSendGoal {
            url,
            action,
            json,
            lease_epoch,
            token: _,
        } => {
            if action.is_empty() || action.len() > 4096 || action.contains("..") {
                return Err(CliError::Session("invalid action name".into()));
            }
            if json.starts_with("--") {
                return Err(CliError::Session("missing action goal JSON".into()));
            }
            serde_json::from_str::<serde_json::Value>(&json).map_err(session_error)?;
            let _ = (url, lease_epoch, json);
            Err(CliError::Session("remote action RPC is unavailable".into()))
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
    msg_paths: &[PathBuf],
) -> Result<(DdsConfig, SchemaCatalog, Option<BridgeConfigFile>), CliError> {
    let config_file = config.map(BridgeConfigFile::read).transpose()?;
    let dds = DdsConfig::from_env()?;
    let mut schemas = if std::env::var_os("AMENT_PREFIX_PATH").is_some() {
        SchemaCatalog::from_env()?
    } else {
        SchemaCatalog::new()
    };
    for path in msg_paths {
        schemas.scan_prefix(path)?;
    }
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

fn command_route(prefix: &str) -> bool {
    prefix == ".ros/cmd"
        || prefix.starts_with(".ros/cmd/")
        || prefix.contains("/.ros/cmd/")
        || prefix.ends_with("/.ros/cmd")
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

fn bridge_marker_qos() -> rustdds::QosPolicies {
    rustdds::QosPolicyBuilder::new()
        .reliable(std::time::Duration::from_millis(100).into())
        .durability(rustdds::dds::qos::policy::Durability::TransientLocal)
        .history(rustdds::dds::qos::policy::History::KeepLast { depth: 4096 })
        .resource_limits(rustdds::dds::qos::policy::ResourceLimits {
            max_samples: 4096,
            max_instances: 1,
            max_samples_per_instance: 4096,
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
    builder
        .history(rustdds::dds::qos::policy::History::KeepLast { depth: 256 })
        .resource_limits(rustdds::dds::qos::policy::ResourceLimits {
            max_samples: 16_384,
            max_instances: 1024,
            max_samples_per_instance: 256,
        })
        .build()
}

fn topic_class(topic: &str) -> moq_ros_dds::ros_bridge::TopicClass {
    use moq_ros_dds::ros_bridge::TopicClass;
    if topic == "/tf" || topic == "/tf_static" {
        TopicClass::Transform
    } else if topic == "/cmd_vel" {
        TopicClass::CmdVel
    } else if topic.contains("pointcloud") || topic.contains("points") {
        TopicClass::PointCloud
    } else {
        TopicClass::Other
    }
}

fn track_policy(
    topic: &str,
    qos: &rustdds::QosPolicies,
    payload_bytes: usize,
    config: Option<&BridgeConfigFile>,
) -> moq_ros_dds::ros_bridge::TrackPolicy {
    use moq_ros_dds::ros_bridge::{
        Durability, PolicyOverride, Reliability, policy, policy_with_override,
    };
    let reliability = if matches!(
        qos.reliability(),
        Some(rustdds::dds::qos::policy::Reliability::Reliable { .. })
    ) {
        Reliability::Reliable
    } else {
        Reliability::BestEffort
    };
    let durability =
        if qos.durability() == Some(rustdds::dds::qos::policy::Durability::TransientLocal) {
            Durability::TransientLocal
        } else {
            Durability::Volatile
        };
    let base = policy(
        reliability,
        durability,
        topic_class(topic),
        payload_bytes as u64,
        256,
    );
    let Some(config) = config else {
        return base;
    };
    let value = config.override_for(topic);
    policy_with_override(
        base,
        PolicyOverride {
            allowed: config.allows_topic(topic),
            max_age_ms: value.max_age_ms,
            max_rate_hz: value.max_rate_hz,
            priority: value.priority,
            force_datagram: value.force_datagram,
            force_reliable: value.force_reliable,
        },
    )
}

fn qos_with_override(
    qos: &rustdds::QosPolicies,
    topic: &str,
    config: Option<&BridgeConfigFile>,
) -> rustdds::QosPolicies {
    let Some(config) = config else {
        return qos.clone();
    };
    let value = config.override_for(topic);
    let mut builder = rustdds::QosPolicyBuilder::new();
    if value.durability.as_deref() == Some("transient_local") {
        builder = builder.durability(rustdds::dds::qos::policy::Durability::TransientLocal);
    } else if value.durability.as_deref() == Some("volatile") {
        builder = builder.durability(rustdds::dds::qos::policy::Durability::Volatile);
    } else if qos.durability() == Some(rustdds::dds::qos::policy::Durability::TransientLocal) {
        builder = builder.durability(rustdds::dds::qos::policy::Durability::TransientLocal);
    }
    if value.reliability.as_deref() == Some("reliable") || value.force_reliable {
        builder = builder.reliable(std::time::Duration::from_millis(100).into());
    } else if value.reliability.as_deref() == Some("best_effort") || value.force_datagram {
        builder = builder.best_effort();
    } else if matches!(
        qos.reliability(),
        Some(rustdds::dds::qos::policy::Reliability::Reliable { .. })
    ) {
        builder = builder.reliable(std::time::Duration::from_millis(100).into());
    } else {
        builder = builder.best_effort();
    }
    let depth = qos
        .history()
        .and_then(|history| match history {
            rustdds::dds::qos::policy::History::KeepLast { depth } => Some(depth),
            rustdds::dds::qos::policy::History::KeepAll => None,
        })
        .unwrap_or(256)
        .clamp(1, 4096);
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
    services: &[moq_ros_dds::CatalogService],
    actions: &[moq_ros_dds::CatalogAction],
    qos_profiles: &BTreeSet<String>,
) -> Result<serde_json::Value, CliError> {
    let document = CatalogDocument {
        version: 1,
        types: types.to_vec(),
        topics: topics.to_vec(),
        services: services.to_vec(),
        actions: actions.to_vec(),
        cameras: Vec::new(),
        qos_profiles: qos_profiles.iter().cloned().collect(),
    };
    let bytes = document
        .to_json_bytes()
        .map_err(|error| CliError::Session(error.to_string()))?;
    serde_json::from_slice(&bytes).map_err(session_error)
}

fn merge_discovered_rpc_catalog(
    rtps: &rustdds::DomainParticipant,
    service_defs: &[moq_ros_dds::CatalogService],
    action_defs: &[moq_ros_dds::CatalogAction],
    services: &mut Vec<moq_ros_dds::CatalogService>,
    actions: &mut Vec<moq_ros_dds::CatalogAction>,
) {
    let mut discovered_services = Vec::new();
    let mut discovered_actions = Vec::new();
    let mut service_names = BTreeSet::new();
    let mut action_names = BTreeSet::new();
    let discovered = rtps.discovered_topics();
    for topic in discovered {
        if let Some(endpoint) = action_endpoint(topic.topic_name(), topic.type_name(), "") {
            if endpoint.kind != moq_ros_dds::ActionEndpointKind::SendGoal
                || !has_local_reader(rtps, topic.topic_name())
            {
                continue;
            }
            if let Some(action_type) = ros_action_type_name(topic.type_name())
                && action_names.insert(endpoint.name.clone())
            {
                let action_name = action_type.replace("/action/", "/");
                if let Some(action) = action_defs.iter().find(|value| value.name == action_name) {
                    discovered_actions.push(moq_ros_dds::CatalogAction {
                        name: endpoint.name,
                        ..action.clone()
                    });
                }
            }
            continue;
        }
        if let Some(endpoint) = service_endpoint(topic.topic_name(), topic.type_name(), "")
            && endpoint.kind == moq_ros_dds::ServiceEndpointKind::Request
            && has_local_reader(rtps, topic.topic_name())
            && let Some(service_type) = ros_service_type_name(topic.type_name())
            && service_names.insert(endpoint.name.clone())
        {
            let service_name = service_type.replace("/srv/", "/");
            let Some(service) = service_defs.iter().find(|value| value.name == service_name) else {
                continue;
            };
            discovered_services.push(moq_ros_dds::CatalogService {
                name: endpoint.name,
                ..service.clone()
            });
        }
    }
    *services = discovered_services;
    *actions = discovered_actions;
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

fn command_subscription() -> moq_net::track::Subscription {
    moq_net::track::Subscription::default().with_ranges([moq_net::track::Range::from(
        moq_net::track::Start::Live {
            min: Some(std::time::Duration::ZERO),
            max: None,
        },
    )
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
    retained_limit: usize,
    last_emit_micros: Option<u64>,
    max_rate_hz: u64,
}

struct PublishWriter {
    type_name: String,
    type_hash: String,
    writer: RawCdrWriter,
    matched_readers: i32,
}

const MAX_DDS_RPC_WAIT: std::time::Duration = std::time::Duration::from_secs(5);
const MAX_DDS_ACTION_WAIT: std::time::Duration = std::time::Duration::from_secs(10 * 60);

fn wait_for_writer_match(writer: &RawCdrWriter, deadline: Instant) -> bool {
    loop {
        while let Some(status) = writer.try_recv_status() {
            if let DataWriterStatus::PublicationMatched { current, .. } = status
                && current.count() > 0
            {
                return true;
            }
        }
        if Instant::now() >= deadline {
            return false;
        }
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
}

struct DdsServiceEndpoint {
    request: RawCdrWriter,
    response: RawCdrReader,
    matched: bool,
}

struct DdsActionEndpoint {
    send_goal_writer: RawCdrWriter,
    send_goal_reader: RawCdrReader,
    get_result_writer: RawCdrWriter,
    get_result_reader: RawCdrReader,
    cancel_goal_writer: RawCdrWriter,
    _cancel_goal_reader: RawCdrReader,
    feedback: RawCdrReader,
    matched: bool,
    get_result_matched: bool,
    cancel_goal_matched: bool,
}

enum ActionEvent {
    Accepted,
    Feedback(Vec<u8>),
}

struct ActionCallContext<'a> {
    cancelled: &'a std::sync::atomic::AtomicBool,
    disconnected: &'a std::sync::atomic::AtomicBool,
    gate: &'a rpc::FenceGate,
    dialer: &'a str,
    fence: &'a rpc::CausalFence,
    result_codec: &'a ActionResultCodec,
    event_sink: &'a mut dyn FnMut(ActionEvent) -> Result<(), rpc::RpcError>,
}

struct ActionResultCodec {
    full: CompiledSchema,
    result: CompiledSchema,
}

struct ActionResultSpec {
    codec: ActionResultCodec,
    default_payload: Vec<u8>,
}

fn action_result_codec(
    types: &[CatalogType],
    definition: &moq_ros_dds::CatalogAction,
) -> Result<ActionResultCodec, CliError> {
    let result_type = types
        .iter()
        .find(|entry| entry.type_name == definition.result_type)
        .ok_or_else(|| CliError::Session("action result type is absent from the catalog".into()))?;
    let result_definition = catalog_description_text(&result_type.definition.type_description)
        .ok_or_else(|| CliError::Session("action result definition is invalid".into()))?;
    let references = result_type
        .definition
        .referenced_type_descriptions
        .iter()
        .map(|description| {
            Some(format!(
                "{}\n{}",
                description.type_name,
                catalog_description_text(description)?
            ))
        })
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| CliError::Session("action result references are invalid".into()))?
        .join("\n===\n");
    let result = CompiledSchema::new(&definition.result_type, &result_definition, &references)
        .ok_or_else(|| CliError::Session("could not compile action result schema".into()))?;
    let full_definition = format!("int8 status\n{} result\n", definition.result_type);
    let full = CompiledSchema::new(
        &format!("{}__GetResult_Response", definition.result_type),
        &full_definition,
        &format!(
            "{}\n{}{}",
            definition.result_type,
            result_definition,
            if references.is_empty() {
                String::new()
            } else {
                format!("\n===\n{references}")
            }
        ),
    )
    .ok_or_else(|| CliError::Session("could not compile action result response schema".into()))?;
    Ok(ActionResultCodec { full, result })
}

impl ActionCallContext<'_> {
    fn is_cancelled(&self) -> bool {
        self.cancelled.load(Ordering::Acquire) || self.disconnected.load(Ordering::Acquire)
    }
}

fn send_rpc_frames(
    sender: &rpc::RpcResponseSender,
    frames: Vec<rpc::RpcFrame>,
) -> Result<(), rpc::RpcError> {
    for frame in frames {
        sender
            .blocking_send(frame)
            .map_err(|_| rpc::RpcError::Closed)?;
    }
    Ok(())
}

/// Synchronous DDS edges used by the MoQ callback. RustDDS owns the RTPS
/// event loop, while this small mutex-protected adapter keeps each service
/// request serialized and bounded. A request is written only after the fence
/// gate has admitted it, and the response reader is drained before returning.
struct DdsRpcRuntime {
    participant: rustdds::DomainParticipant,
    subscriber: rustdds::Subscriber,
    publisher: rustdds::Publisher,
    services: BTreeMap<String, DdsServiceEndpoint>,
    actions: BTreeMap<String, DdsActionEndpoint>,
    topics: BTreeMap<String, RawCdrWriter>,
    matched_topics: BTreeSet<String>,
}

impl DdsRpcRuntime {
    fn new(participant: rustdds::DomainParticipant) -> Result<Self, CliError> {
        Ok(Self {
            subscriber: participant
                .create_subscriber(&topic_qos())
                .map_err(session_error)?,
            publisher: participant
                .create_publisher(&topic_qos())
                .map_err(session_error)?,
            participant,
            services: BTreeMap::new(),
            actions: BTreeMap::new(),
            topics: BTreeMap::new(),
            matched_topics: BTreeSet::new(),
        })
    }

    fn ensure_service(
        &mut self,
        definition: &moq_ros_dds::CatalogService,
    ) -> Result<&mut DdsServiceEndpoint, RpcDispatchError> {
        if !self.services.contains_key(&definition.name) {
            let mut request_topic = None;
            let mut response_topic = None;
            for discovered in self.participant.discovered_topics() {
                let Some(endpoint) =
                    service_endpoint(discovered.topic_name(), discovered.type_name(), "")
                else {
                    continue;
                };
                if endpoint.name != definition.name {
                    continue;
                }
                match endpoint.kind {
                    moq_ros_dds::ServiceEndpointKind::Request => request_topic = Some(discovered),
                    moq_ros_dds::ServiceEndpointKind::Reply => response_topic = Some(discovered),
                }
            }
            let request = request_topic.ok_or(RpcDispatchError::Unavailable)?;
            let response = response_topic.ok_or(RpcDispatchError::Unavailable)?;
            let request_qos = request.topic_data.qos();
            let response_qos = response.topic_data.qos();
            let request_topic = self
                .participant
                .create_topic(
                    request.topic_name().clone(),
                    request.type_name().clone(),
                    &request_qos,
                    rustdds::TopicKind::NoKey,
                )
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
            let response_topic = self
                .participant
                .create_topic(
                    response.topic_name().clone(),
                    response.type_name().clone(),
                    &response_qos,
                    rustdds::TopicKind::NoKey,
                )
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
            let request_writer = self
                .publisher
                .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(
                    &request_topic,
                    Some(request_qos),
                )
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
            let response_reader = self
                .subscriber
                .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(
                    &response_topic,
                    Some(response_qos),
                )
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
            self.services.insert(
                definition.name.clone(),
                DdsServiceEndpoint {
                    request: request_writer,
                    response: response_reader,
                    matched: false,
                },
            );
        }
        self.services
            .get_mut(&definition.name)
            .ok_or(RpcDispatchError::Unavailable)
    }

    fn call_service(
        &mut self,
        definition: &moq_ros_dds::CatalogService,
        payload: &[u8],
        gate: &rpc::FenceGate,
        dialer: &str,
        fence: &rpc::CausalFence,
    ) -> Result<Vec<u8>, RpcDispatchError> {
        let endpoint = self.ensure_service(definition)?;
        let deadline = Instant::now() + MAX_DDS_RPC_WAIT;
        if !endpoint.matched && !wait_for_writer_match(&endpoint.request, deadline) {
            return Err(RpcDispatchError::Timeout);
        }
        endpoint.matched = true;
        gate.check(dialer, Some(fence))
            .map_err(|rejection| RpcDispatchError::Fence(rejection.code))?;
        let request_id = endpoint
            .request
            .write_with_options(payload.to_vec(), rustdds::WriteOptions::default())
            .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
        loop {
            if let Some(sample) = endpoint
                .response
                .take_next_sample()
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?
                && sample
                    .sample_info()
                    .related_sample_identity()
                    .is_some_and(|identity| identity == request_id)
            {
                return Ok(sample.into_value());
            }
            if Instant::now() >= deadline {
                return Err(RpcDispatchError::Timeout);
            }
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    }

    fn publish(
        &mut self,
        topic_name: &str,
        type_name: &str,
        payload: &[u8],
        gate: &rpc::FenceGate,
        dialer: &str,
        fence: &rpc::CausalFence,
    ) -> Result<(), RpcDispatchError> {
        if !self.topics.contains_key(topic_name) {
            let discovered = self
                .participant
                .discovered_topics()
                .into_iter()
                .find(|topic| {
                    ros_topic_name(topic.topic_name()).as_deref() == Some(topic_name)
                        && ros_type_name(topic.type_name()).as_deref() == Some(type_name)
                })
                .ok_or(RpcDispatchError::Unavailable)?;
            let qos = discovered.topic_data.qos();
            let topic = self
                .participant
                .create_topic(
                    discovered.topic_name().clone(),
                    discovered.type_name().clone(),
                    &qos,
                    rustdds::TopicKind::NoKey,
                )
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
            let writer = self
                .publisher
                .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos))
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
            self.topics.insert(topic_name.to_owned(), writer);
        }
        let writer = self
            .topics
            .get(topic_name)
            .ok_or(RpcDispatchError::Unavailable)?;
        if !self.matched_topics.contains(topic_name)
            && !wait_for_writer_match(writer, Instant::now() + MAX_DDS_RPC_WAIT)
        {
            return Err(RpcDispatchError::Timeout);
        }
        self.matched_topics.insert(topic_name.to_owned());
        gate.check(dialer, Some(fence))
            .map_err(|rejection| RpcDispatchError::Fence(rejection.code))?;
        writer
            .write(payload.to_vec(), None)
            .map_err(|error| RpcDispatchError::Dds(error.to_string()))
    }

    fn ensure_action(
        &mut self,
        definition: &moq_ros_dds::CatalogAction,
    ) -> Result<&mut DdsActionEndpoint, RpcDispatchError> {
        if !self.actions.contains_key(&definition.name) {
            let mut endpoints = BTreeMap::new();
            for discovered in self.participant.discovered_topics() {
                let Some(endpoint) =
                    action_endpoint(discovered.topic_name(), discovered.type_name(), "")
                else {
                    continue;
                };
                if endpoint.name == definition.name {
                    let topic_name = discovered.topic_name();
                    let request = topic_name.starts_with("rt/rq/") || topic_name.starts_with("rq/");
                    endpoints.insert((endpoint.kind, request), discovered);
                }
            }
            let topic = |kind: moq_ros_dds::ActionEndpointKind, request: bool| {
                endpoints
                    .get(&(kind, request))
                    .ok_or(RpcDispatchError::Unavailable)
            };
            let make_writer_reader =
                |runtime: &mut Self,
                 request: &rustdds::discovery::DiscoveredTopicData,
                 reply: &rustdds::discovery::DiscoveredTopicData|
                 -> Result<(RawCdrWriter, RawCdrReader), RpcDispatchError> {
                    let request_qos = request.topic_data.qos();
                    let reply_qos = reply.topic_data.qos();
                    let request_topic = runtime
                        .participant
                        .create_topic(
                            request.topic_name().clone(),
                            request.type_name().clone(),
                            &request_qos,
                            rustdds::TopicKind::NoKey,
                        )
                        .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
                    let reply_topic = runtime
                        .participant
                        .create_topic(
                            reply.topic_name().clone(),
                            reply.type_name().clone(),
                            &reply_qos,
                            rustdds::TopicKind::NoKey,
                        )
                        .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
                    let writer = runtime
                        .publisher
                        .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(
                            &request_topic,
                            Some(request_qos),
                        )
                        .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
                    let reader = runtime
                        .subscriber
                        .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(
                            &reply_topic,
                            Some(reply_qos),
                        )
                        .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
                    Ok((writer, reader))
                };
            let send_goal = make_writer_reader(
                self,
                topic(moq_ros_dds::ActionEndpointKind::SendGoal, true)?,
                topic(moq_ros_dds::ActionEndpointKind::SendGoal, false)?,
            )?;
            let get_result = make_writer_reader(
                self,
                topic(moq_ros_dds::ActionEndpointKind::GetResult, true)?,
                topic(moq_ros_dds::ActionEndpointKind::GetResult, false)?,
            )?;
            let cancel_goal = make_writer_reader(
                self,
                topic(moq_ros_dds::ActionEndpointKind::CancelGoal, true)?,
                topic(moq_ros_dds::ActionEndpointKind::CancelGoal, false)?,
            )?;
            let feedback_topic = topic(moq_ros_dds::ActionEndpointKind::Feedback, false)?;
            let feedback_qos = feedback_topic.topic_data.qos();
            let feedback_topic = self
                .participant
                .create_topic(
                    feedback_topic.topic_name().clone(),
                    feedback_topic.type_name().clone(),
                    &feedback_qos,
                    rustdds::TopicKind::NoKey,
                )
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
            let feedback = self
                .subscriber
                .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(
                    &feedback_topic,
                    Some(feedback_qos),
                )
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
            self.actions.insert(
                definition.name.clone(),
                DdsActionEndpoint {
                    send_goal_writer: send_goal.0,
                    send_goal_reader: send_goal.1,
                    get_result_writer: get_result.0,
                    get_result_reader: get_result.1,
                    cancel_goal_writer: cancel_goal.0,
                    _cancel_goal_reader: cancel_goal.1,
                    feedback,
                    matched: false,
                    get_result_matched: false,
                    cancel_goal_matched: false,
                },
            );
        }
        self.actions
            .get_mut(&definition.name)
            .ok_or(RpcDispatchError::Unavailable)
    }

    fn call_action(
        &mut self,
        definition: &moq_ros_dds::CatalogAction,
        payload: &[u8],
        context: ActionCallContext<'_>,
    ) -> Result<Vec<u8>, RpcDispatchError> {
        let endpoint = self.ensure_action(definition)?;
        let uuid = action_uuid();
        let request = action_payload_with_uuid(payload, &uuid)?;
        if !endpoint.matched
            && !wait_for_writer_match(
                &endpoint.send_goal_writer,
                Instant::now() + MAX_DDS_RPC_WAIT,
            )
        {
            return Err(RpcDispatchError::Timeout);
        }
        endpoint.matched = true;
        if !endpoint.cancel_goal_matched
            && !wait_for_writer_match(
                &endpoint.cancel_goal_writer,
                Instant::now() + MAX_DDS_RPC_WAIT,
            )
        {
            return Err(RpcDispatchError::Timeout);
        }
        endpoint.cancel_goal_matched = true;
        if context.is_cancelled() {
            return Err(RpcDispatchError::Cancelled);
        }
        context
            .gate
            .check(context.dialer, Some(context.fence))
            .map_err(|rejection| RpcDispatchError::Fence(rejection.code))?;
        let goal_request_id = endpoint
            .send_goal_writer
            .write_with_options(request, rustdds::WriteOptions::default())
            .map_err(|error| RpcDispatchError::Dds(error.to_string()))?;
        let acceptance_deadline = Instant::now() + MAX_DDS_RPC_WAIT;
        let mut accepted = false;
        while Instant::now() < acceptance_deadline {
            if context.is_cancelled() {
                let _ = endpoint
                    .cancel_goal_writer
                    .write(action_cancel_request(&uuid), None);
                return Err(RpcDispatchError::Cancelled);
            }
            if let Some(sample) = endpoint
                .send_goal_reader
                .take_next_sample()
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?
            {
                if sample
                    .sample_info()
                    .related_sample_identity()
                    .is_none_or(|identity| identity != goal_request_id)
                {
                    continue;
                }
                let value = sample.into_value();
                accepted = value.get(4).copied().unwrap_or_default() != 0;
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        if !accepted {
            let _ = endpoint
                .cancel_goal_writer
                .write(action_cancel_request(&uuid), None);
            return Err(RpcDispatchError::Unavailable);
        }
        if (context.event_sink)(ActionEvent::Accepted).is_err() {
            let _ = endpoint
                .cancel_goal_writer
                .write(action_cancel_request(&uuid), None);
            return Err(RpcDispatchError::Cancelled);
        }
        let mut result_request_id = None;
        let deadline = Instant::now() + MAX_DDS_ACTION_WAIT;
        // Feedback is drained while the action server executes. The final
        // result is requested through the standard GetResult service, which
        // gives this bridge a bounded completion point even when a server
        // emits no feedback samples.
        while Instant::now() < deadline {
            if context.is_cancelled() {
                let _ = endpoint
                    .cancel_goal_writer
                    .write(action_cancel_request(&uuid), None);
                return Err(RpcDispatchError::Cancelled);
            }
            while let Some(sample) = endpoint
                .feedback
                .take_next_sample()
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?
            {
                if let Some(payload) = action_feedback_for_uuid(&sample.into_value(), &uuid)
                    && (context.event_sink)(ActionEvent::Feedback(payload)).is_err()
                {
                    let _ = endpoint
                        .cancel_goal_writer
                        .write(action_cancel_request(&uuid), None);
                    return Err(RpcDispatchError::Cancelled);
                }
            }
            if result_request_id.is_none() {
                if !endpoint.get_result_matched
                    && !wait_for_writer_match(
                        &endpoint.get_result_writer,
                        Instant::now() + MAX_DDS_RPC_WAIT,
                    )
                {
                    let _ = endpoint
                        .cancel_goal_writer
                        .write(action_cancel_request(&uuid), None);
                    return Err(RpcDispatchError::Timeout);
                }
                endpoint.get_result_matched = true;
                result_request_id = Some(
                    endpoint
                        .get_result_writer
                        .write_with_options(
                            action_uuid_request(&uuid),
                            rustdds::WriteOptions::default(),
                        )
                        .map_err(|error| RpcDispatchError::Dds(error.to_string()))?,
                );
            }
            if let Some(sample) = endpoint
                .get_result_reader
                .take_next_sample()
                .map_err(|error| RpcDispatchError::Dds(error.to_string()))?
                && sample
                    .sample_info()
                    .related_sample_identity()
                    .is_some_and(|identity| Some(identity) == result_request_id)
            {
                let response_json = context.result_codec.full.decode(&sample.into_value());
                let response_value: serde_json::Value = serde_json::from_str(&response_json)
                    .map_err(|_| RpcDispatchError::Dds("invalid ROS action result".into()))?;
                let status = response_value
                    .get("status")
                    .and_then(serde_json::Value::as_i64)
                    .ok_or_else(|| {
                        RpcDispatchError::Dds("ROS action result has no status".into())
                    })?;
                if status != 4 {
                    return Err(RpcDispatchError::Cancelled);
                }
                let result_value = response_value.get("result").ok_or_else(|| {
                    RpcDispatchError::Dds("ROS action result has no result field".into())
                })?;
                let result_json = serde_json::to_string(result_value)
                    .map_err(|_| RpcDispatchError::Dds("invalid ROS action result value".into()))?;
                let result = context.result_codec.result.encode(&result_json);
                if result.is_empty() {
                    return Err(RpcDispatchError::Dds(
                        "could not encode ROS action result".into(),
                    ));
                }
                return Ok(result);
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        let _ = endpoint
            .cancel_goal_writer
            .write(action_cancel_request(&uuid), None);
        Err(RpcDispatchError::Timeout)
    }
}

fn action_uuid() -> [u8; 16] {
    static NEXT: AtomicU64 = AtomicU64::new(1);
    let counter = NEXT.fetch_add(1, Ordering::Relaxed);
    let mut uuid = [0u8; 16];
    uuid[..8].copy_from_slice(&now_millis().to_be_bytes());
    uuid[8..].copy_from_slice(&counter.to_be_bytes());
    uuid
}

fn action_payload_with_uuid(payload: &[u8], uuid: &[u8; 16]) -> Result<Vec<u8>, RpcDispatchError> {
    if payload.len() < 4 {
        return Err(RpcDispatchError::Dds("action goal CDR is truncated".into()));
    }
    let mut result = Vec::with_capacity(payload.len() + uuid.len());
    result.extend_from_slice(&payload[..4]);
    result.extend_from_slice(uuid);
    result.extend_from_slice(&payload[4..]);
    Ok(result)
}

fn action_uuid_request(uuid: &[u8; 16]) -> Vec<u8> {
    let mut result = Vec::with_capacity(20);
    result.extend_from_slice(&[0, 1, 0, 0]);
    result.extend_from_slice(uuid);
    result
}

fn action_cancel_request(uuid: &[u8; 16]) -> Vec<u8> {
    let mut result = action_uuid_request(uuid);
    result.extend_from_slice(&[0; 8]);
    result
}

fn strip_action_goal_id(payload: &[u8]) -> Vec<u8> {
    if payload.len() < 20 {
        return Vec::new();
    }
    let mut result = Vec::with_capacity(payload.len() - 16);
    result.extend_from_slice(&payload[..4]);
    result.extend_from_slice(&payload[20..]);
    result
}

fn action_feedback_for_uuid(payload: &[u8], uuid: &[u8; 16]) -> Option<Vec<u8>> {
    if payload.len() < 20 || &payload[4..20] != uuid {
        return None;
    }
    Some(strip_action_goal_id(payload))
}

#[derive(Debug)]
enum RpcDispatchError {
    Unavailable,
    Timeout,
    Cancelled,
    Fence(rpc::RpcStatusCode),
    Dds(String),
}

fn rpc_dispatch_status(
    error: &RpcDispatchError,
    hash: String,
    fence: rpc::CausalFence,
    lease: rpc::LeaseSnapshot,
) -> rpc::RpcFrame {
    let code = match error {
        RpcDispatchError::Timeout => rpc::RpcStatusCode::Timeout,
        RpcDispatchError::Cancelled => rpc::RpcStatusCode::Cancelled,
        RpcDispatchError::Fence(code) => *code,
        RpcDispatchError::Unavailable => rpc::RpcStatusCode::UnknownService,
        RpcDispatchError::Dds(_) => rpc::RpcStatusCode::Malformed,
    };
    rpc::RpcFrame::status_with_hash(
        rpc::RpcKind::Status,
        hash,
        fence,
        rpc::RpcStatus::error(code, error.to_string(), Some(lease)),
    )
}

impl fmt::Display for RpcDispatchError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unavailable => f.write_str("DDS RPC endpoint is unavailable"),
            Self::Timeout => f.write_str("DDS RPC timed out"),
            Self::Cancelled => f.write_str("ROS action was cancelled"),
            Self::Fence(code) => write!(f, "RPC fence rejected: {code:?}"),
            Self::Dds(error) => f.write_str(error),
        }
    }
}

impl std::error::Error for RpcDispatchError {}

impl PublishWriter {
    fn poll_status(&mut self) {
        while let Some(status) = self.writer.try_recv_status() {
            if let DataWriterStatus::PublicationMatched { current, .. } = status {
                self.matched_readers = current.count();
            }
        }
    }
}

const MAX_RETAINED_PER_WRITER: usize = 256;
const MAX_RETAINED_FRAMES: usize = 4096;
const MAX_PENDING_PUBLISH_AGE_MS: u64 = 5_000;
const BRIDGE_MARKER_DDS_TOPIC: &str = "rt/__moq_ros_bridge_origin";
const BRIDGE_MARKER_DDS_TYPE: &str = "moq::ros::BridgeOrigin";

#[derive(Debug, Deserialize)]
struct CommandWire {
    kind: String,
    #[serde(default)]
    expected_lease_epoch: Option<u64>,
    #[serde(default)]
    payload: Vec<u8>,
    #[serde(default)]
    payload_base64: Option<String>,
    #[serde(default, alias = "topic", alias = "target_topic")]
    publish_topic: Option<String>,
    #[serde(default, alias = "type", alias = "type_name")]
    publish_type: Option<String>,
    #[serde(default)]
    type_hash: Option<String>,
}

fn command_kind(value: &str) -> Option<CommandKind> {
    match value {
        "claim" => Some(CommandKind::Claim),
        "heartbeat" => Some(CommandKind::Heartbeat),
        "release" => Some(CommandKind::Release),
        "takeover" => Some(CommandKind::Takeover),
        "estop" => Some(CommandKind::Estop),
        "clear_estop" => Some(CommandKind::ClearEstop),
        "publish" => Some(CommandKind::Publish),
        _ => None,
    }
}

fn decode_command(value: &[u8], trusted_path: &str) -> Result<CommandMessage, CliError> {
    if value.len() > 1024 * 1024 {
        return Err(CliError::Session("command frame exceeds 1 MiB".into()));
    }
    let mut wire: CommandWire = serde_json::from_slice(value).map_err(session_error)?;
    if let Some(encoded) = wire.payload_base64.take() {
        if !wire.payload.is_empty() {
            return Err(CliError::Session(
                "command payload has both payload and payload_base64".into(),
            ));
        }
        wire.payload = base64::engine::general_purpose::STANDARD
            .decode(encoded)
            .map_err(|_| CliError::Session("command payload_base64 is invalid".into()))?;
    }
    if trusted_path.len() > 4096 || wire.payload.len() > 64 * 1024 {
        return Err(CliError::Session("command frame exceeds its bound".into()));
    }
    let kind =
        command_kind(&wire.kind).ok_or_else(|| CliError::Session("unknown command kind".into()))?;
    let mut command = CommandMessage::from_relay_path(trusted_path.to_owned(), kind, wire.payload)
        .map_err(|error| CliError::Session(error.to_string()))?;
    if kind == CommandKind::Publish {
        let topic = wire
            .publish_topic
            .ok_or_else(|| CliError::Session("publish command is missing topic".into()))?;
        let type_name = wire
            .publish_type
            .ok_or_else(|| CliError::Session("publish command is missing type".into()))?;
        let type_hash = wire
            .type_hash
            .ok_or_else(|| CliError::Session("publish command is missing type_hash".into()))?;
        if !topic.starts_with('/')
            || topic.contains("..")
            || topic.contains('\0')
            || topic.len() > 4096
            || type_name.len() > 4096
            || type_hash.len() > 256
        {
            return Err(CliError::Session(
                "publish command target is invalid".into(),
            ));
        }
        command = command.with_publish_target(PublishTarget {
            topic,
            type_name,
            type_hash,
        });
    }
    command.expected_lease_epoch = wire.expected_lease_epoch;
    Ok(command)
}

fn writer_guid_bytes(guid: rustdds::GUID) -> Vec<u8> {
    guid.to_bytes().to_vec()
}

fn is_bridge_marker(value: &[u8]) -> Option<rustdds::GUID> {
    let bytes = value.get(..16)?;
    let mut guid = [0u8; 16];
    guid.copy_from_slice(bytes);
    Some(rustdds::GUID::from_bytes(guid))
}

fn publish_lease_snapshot(
    producer: &mut moq_json::snapshot::Producer<serde_json::Value>,
    clock: &mut MonotonicTimestamp,
    lease: moq_ros_dds::LeaseSnapshot,
) -> Result<(), CliError> {
    producer
        .update(
            &serde_json::json!({
                "broadcast_identity": broadcast_identity(),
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

fn broadcast_identity() -> String {
    static IDENTITY: OnceLock<String> = OnceLock::new();
    IDENTITY
        .get_or_init(|| format!("{}-{}", std::process::id(), now_millis()))
        .clone()
}

fn rpc_cli_dialer() -> Result<String, CliError> {
    static COUNTER: AtomicU64 = AtomicU64::new(1);
    let operator = std::env::var("MOQ_OPERATOR_ID")
        .ok()
        .filter(|value| !value.is_empty())
        .unwrap_or_else(|| "cli".to_owned());
    let nonce = format!(
        "{}-{}-{}",
        std::process::id(),
        now_millis(),
        COUNTER.fetch_add(1, Ordering::Relaxed)
    );
    let operator = rpc::escape_path_component(&operator).map_err(session_error)?;
    Ok(format!("{operator}/{nonce}"))
}

fn rpc_lease_snapshot(lease: moq_ros_dds::LeaseSnapshot) -> rpc::LeaseSnapshot {
    rpc::LeaseSnapshot {
        broadcast_identity: broadcast_identity(),
        lease_epoch: lease.lease_epoch,
        owner: (lease.owner != 0).then(|| lease.owner.to_string()),
        estop: lease.estop,
    }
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

fn catalog_field_type(field: &moq_ros_dds::CatalogFieldType) -> Option<String> {
    let shape = field.type_id / 48;
    let base = field.type_id % 48;
    let primitive = match base {
        2 => "int8",
        3 => "uint8",
        4 => "int16",
        5 => "uint16",
        6 => "int32",
        7 => "uint32",
        8 => "int64",
        9 => "uint64",
        10 => "float32",
        11 => "float64",
        14 => "wchar",
        15 => "bool",
        16 => "byte",
        17 | 21 => "string",
        18 | 22 => "wstring",
        1 => field.nested_type_name.as_str(),
        _ => return None,
    };
    let mut value = primitive.to_owned();
    if matches!(base, 21 | 22) && field.string_capacity > 0 {
        value.push_str(&format!("<={}", field.string_capacity));
    }
    match shape {
        0 => {}
        1 => value.push_str(&format!("[{}]", field.capacity)),
        2 => value.push_str(&format!("[<={}]", field.capacity)),
        3 => value.push_str("[]"),
        _ => return None,
    }
    Some(value)
}

fn default_catalog_value(
    types: &[CatalogType],
    type_name: &str,
    stack: &mut BTreeSet<String>,
) -> serde_json::Value {
    if !stack.insert(type_name.to_owned()) {
        return serde_json::Value::Object(serde_json::Map::new());
    }
    let Some(description) = types.iter().find_map(|entry| {
        if entry.type_name == type_name {
            Some(&entry.definition.type_description)
        } else {
            entry
                .definition
                .referenced_type_descriptions
                .iter()
                .find(|description| description.type_name == type_name)
        }
    }) else {
        stack.remove(type_name);
        return serde_json::Value::Object(serde_json::Map::new());
    };
    let mut object = serde_json::Map::new();
    for field in &description.fields {
        let field_type = &field.field_type;
        let base = field_type.type_id % 48;
        let scalar = match base {
            1 => default_catalog_value(types, &field_type.nested_type_name, stack),
            2 | 4 | 6 | 8 => serde_json::Value::Number(0.into()),
            3 | 5 | 7 | 9 | 10 | 11 | 14 | 16 => serde_json::json!(0),
            15 => serde_json::Value::Bool(false),
            17 | 18 | 21 | 22 => serde_json::Value::String(String::new()),
            _ => serde_json::Value::Null,
        };
        let shape = field_type.type_id / 48;
        let value = if shape == 1 {
            serde_json::Value::Array(vec![scalar; field_type.capacity.min(4096) as usize])
        } else if shape >= 2 {
            serde_json::Value::Array(Vec::new())
        } else {
            scalar
        };
        object.insert(field.name.clone(), value);
    }
    stack.remove(type_name);
    serde_json::Value::Object(object)
}

fn action_result_default_payload(
    types: &[CatalogType],
    definition: &moq_ros_dds::CatalogAction,
) -> Result<Vec<u8>, CliError> {
    let codec = action_result_codec(types, definition)?;
    let value = default_catalog_value(types, &definition.result_type, &mut BTreeSet::new());
    let json = serde_json::to_string(&value).map_err(session_error)?;
    let payload = codec.result.encode(&json);
    if payload.is_empty() {
        return Err(CliError::Session(
            "could not encode default action result".into(),
        ));
    }
    Ok(payload)
}

fn catalog_description_text(description: &moq_ros_dds::CatalogDescription) -> Option<String> {
    let mut text = String::new();
    for field in &description.fields {
        text.push_str(&catalog_field_type(&field.field_type)?);
        text.push(' ');
        text.push_str(&field.name);
        text.push('\n');
    }
    Some(text)
}

fn catalog_compiled_schema(
    catalog: &CatalogDocument,
    type_name: &str,
) -> Result<CompiledSchema, CliError> {
    let root = catalog
        .types
        .iter()
        .find(|entry| entry.type_name == type_name)
        .ok_or_else(|| CliError::Session(format!("remote catalog has no type {type_name}")))?;
    let definition = catalog_description_text(&root.definition.type_description)
        .ok_or_else(|| CliError::Session(format!("remote catalog type {type_name} is invalid")))?;
    let references = root
        .definition
        .referenced_type_descriptions
        .iter()
        .map(|description| {
            Some(format!(
                "{}\n{}",
                description.type_name,
                catalog_description_text(description)?
            ))
        })
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| CliError::Session("remote catalog has an invalid referenced type".into()))?
        .join("\n===\n");
    CompiledSchema::new(type_name, &definition, &references)
        .ok_or_else(|| CliError::Session(format!("could not compile remote schema {type_name}")))
}

async fn remote_catalog(
    url: &RelayUrl,
    token: Option<String>,
) -> Result<
    (
        moq_tokio::Connection,
        moq_net::origin::Producer,
        moq_net::origin::Consumer,
        moq_net::broadcast::Consumer,
        CatalogDocument,
        rpc::LeaseSnapshot,
    ),
    CliError,
> {
    let origin = moq_tokio::origin::spawn();
    let subscriber_origin = moq_tokio::origin::spawn();
    let consumer = subscriber_origin.consume();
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
    let broadcast = consumer
        .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
        .await
        .map_err(|error| CliError::Session(format!("ros broadcast request failed: {error}")))?;
    let mut config = moq_json::snapshot::consumer::Config::default();
    config.max_size = Some(MAX_CATALOG_BYTES);
    let mut catalog_reader = moq_json::snapshot::Consumer::<serde_json::Value>::new(
        broadcast.track("catalog").map_err(|error| {
            CliError::Session(format!("ros catalog track unavailable: {error}"))
        })?,
        config,
    );
    let snapshot = tokio::time::timeout(std::time::Duration::from_secs(10), catalog_reader.next())
        .await
        .map_err(|_| CliError::Session("timed out waiting for ros/catalog".into()))?
        .map_err(|error| CliError::Session(format!("ros catalog snapshot failed: {error}")))?
        .ok_or_else(|| CliError::Session("ros/catalog ended before a snapshot".into()))?;
    let catalog = decode_remote_catalog(snapshot.value)?;
    let mut lease_config = moq_json::snapshot::consumer::Config::default();
    lease_config.max_size = Some(64 * 1024);
    let mut lease_reader = moq_json::snapshot::Consumer::<serde_json::Value>::new(
        broadcast
            .track("lease")
            .map_err(|error| CliError::Session(format!("ros lease track unavailable: {error}")))?,
        lease_config,
    );
    let lease_value = tokio::time::timeout(std::time::Duration::from_secs(10), lease_reader.next())
        .await
        .map_err(|_| CliError::Session("timed out waiting for ros/lease".into()))?
        .map_err(|error| CliError::Session(format!("ros lease snapshot failed: {error}")))?
        .ok_or_else(|| CliError::Session("ros/lease ended before a snapshot".into()))?;
    let lease = parse_rpc_lease(lease_value.value)?;
    Ok((connection, origin, consumer, broadcast, catalog, lease))
}

fn parse_rpc_lease(value: serde_json::Value) -> Result<rpc::LeaseSnapshot, CliError> {
    let object = value
        .as_object()
        .ok_or_else(|| CliError::Session("ros/lease is not an object".into()))?;
    let broadcast_identity = object
        .get("broadcast_identity")
        .and_then(serde_json::Value::as_str)
        .ok_or_else(|| CliError::Session("ros/lease has no broadcast_identity".into()))?;
    let lease_epoch = object
        .get("lease_epoch")
        .and_then(serde_json::Value::as_u64)
        .ok_or_else(|| CliError::Session("ros/lease has no lease_epoch".into()))?;
    let owner = object.get("owner").and_then(|value| match value {
        serde_json::Value::String(value) => Some(value.clone()),
        serde_json::Value::Number(value) => Some(value.to_string()),
        _ => None,
    });
    Ok(rpc::LeaseSnapshot {
        broadcast_identity: broadcast_identity.to_owned(),
        lease_epoch,
        owner,
        estop: object
            .get("estop")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false),
    })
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
    marker: Arc<tokio::sync::Mutex<RawCdrWriter>>,
) -> Result<(), CliError> {
    'outer: loop {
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
        let marker_value = writer_guid_bytes(writer.guid());
        marker
            .lock()
            .await
            .write(marker_value, None)
            .map_err(session_error)?;
        loop {
            if !has_local_reader(&participant, &dds_name) {
                continue 'outer;
            }
            match tokio::time::timeout(
                std::time::Duration::from_secs(2),
                marker.lock().await.async_wait_for_acknowledgments(),
            )
            .await
            {
                Ok(Ok(true)) => break,
                Ok(Ok(false)) => {
                    eprintln!("moq-ros: bridge-origin marker was not acknowledged, retrying");
                }
                Ok(Err(error)) => {
                    eprintln!("moq-ros: bridge-origin marker acknowledgement failed: {error}");
                }
                Err(_) => {
                    eprintln!("moq-ros: bridge-origin marker acknowledgement timed out, retrying");
                }
            }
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

fn dds_service_type_name(type_name: &str, suffix: &str) -> Option<String> {
    let (package, name) = type_name.split_once("/srv/")?;
    if package.is_empty() || name.is_empty() || name.contains('/') {
        return None;
    }
    let name = if name.ends_with(suffix) {
        name.to_owned()
    } else {
        format!("{name}{suffix}")
    };
    Some(format!("{package}::srv::dds_::{name}_"))
}

fn dds_action_type_name(type_name: &str, suffix: &str) -> Option<String> {
    let (package, name) = type_name.split_once("/action/")?;
    if package.is_empty() || name.is_empty() || name.contains('/') {
        return None;
    }
    let name = name
        .strip_suffix("_Goal")
        .or_else(|| name.strip_suffix("_Result"))
        .or_else(|| name.strip_suffix("_Feedback"))
        .unwrap_or(name);
    Some(format!("{package}::action::dds_::{name}{suffix}_"))
}

struct LocalActionProxy {
    send_goal_reader: RawCdrReader,
    send_goal_writer: RawCdrWriter,
    feedback_writer: RawCdrWriter,
    get_result_reader: RawCdrReader,
    get_result_writer: RawCdrWriter,
    cancel_reader: RawCdrReader,
    cancel_writer: RawCdrWriter,
    _status_writer: RawCdrWriter,
}

fn create_raw_topic(
    participant: &rustdds::DomainParticipant,
    name: String,
    type_name: String,
    qos: &rustdds::QosPolicies,
) -> Result<rustdds::Topic, CliError> {
    participant
        .create_topic(name, type_name, qos, rustdds::TopicKind::NoKey)
        .map_err(session_error)
}

fn create_action_proxy(
    participant: &rustdds::DomainParticipant,
    definition: &moq_ros_dds::CatalogAction,
    local: &str,
) -> Result<LocalActionProxy, CliError> {
    let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(64));
    let subscriber = participant
        .create_subscriber(&topic_qos())
        .map_err(session_error)?;
    let publisher = participant
        .create_publisher(&topic_qos())
        .map_err(session_error)?;
    let send_goal = create_raw_topic(
        participant,
        format!("rq{local}/_action/send_goalRequest"),
        dds_action_type_name(&definition.goal_type, "_SendGoal_Request")
            .ok_or_else(|| CliError::Session("remote action goal type is invalid".into()))?,
        &qos,
    )?;
    let send_goal_reply = create_raw_topic(
        participant,
        format!("rr{local}/_action/send_goalReply"),
        dds_action_type_name(&definition.goal_type, "_SendGoal_Response").ok_or_else(|| {
            CliError::Session("remote action goal response type is invalid".into())
        })?,
        &qos,
    )?;
    let feedback = create_raw_topic(
        participant,
        format!("rt{local}/_action/feedback"),
        dds_action_type_name(&definition.feedback_type, "_FeedbackMessage")
            .ok_or_else(|| CliError::Session("remote action feedback type is invalid".into()))?,
        &qos,
    )?;
    let get_result = create_raw_topic(
        participant,
        format!("rq{local}/_action/get_resultRequest"),
        dds_action_type_name(&definition.result_type, "_GetResult_Request").ok_or_else(|| {
            CliError::Session("remote action result request type is invalid".into())
        })?,
        &qos,
    )?;
    let get_result_reply = create_raw_topic(
        participant,
        format!("rr{local}/_action/get_resultReply"),
        dds_action_type_name(&definition.result_type, "_GetResult_Response").ok_or_else(|| {
            CliError::Session("remote action result response type is invalid".into())
        })?,
        &qos,
    )?;
    let cancel = create_raw_topic(
        participant,
        format!("rq{local}/_action/cancel_goalRequest"),
        "action_msgs::srv::dds_::CancelGoal_Request_".to_owned(),
        &qos,
    )?;
    let cancel_reply = create_raw_topic(
        participant,
        format!("rr{local}/_action/cancel_goalReply"),
        "action_msgs::srv::dds_::CancelGoal_Response_".to_owned(),
        &qos,
    )?;
    let status = create_raw_topic(
        participant,
        format!("rt{local}/_action/status"),
        "action_msgs::msg::dds_::GoalStatusArray_".to_owned(),
        &qos,
    )?;
    Ok(LocalActionProxy {
        send_goal_reader: subscriber
            .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(&send_goal, Some(qos.clone()))
            .map_err(session_error)?,
        send_goal_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&send_goal_reply, Some(qos.clone()))
            .map_err(session_error)?,
        feedback_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&feedback, Some(qos.clone()))
            .map_err(session_error)?,
        get_result_reader: subscriber
            .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(&get_result, Some(qos.clone()))
            .map_err(session_error)?,
        get_result_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(
                &get_result_reply,
                Some(qos.clone()),
            )
            .map_err(session_error)?,
        cancel_reader: subscriber
            .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(&cancel, Some(qos.clone()))
            .map_err(session_error)?,
        cancel_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&cancel_reply, Some(qos.clone()))
            .map_err(session_error)?,
        _status_writer: publisher
            .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&status, Some(qos))
            .map_err(session_error)?,
    })
}

fn action_accepted_response() -> Vec<u8> {
    vec![0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
}

fn action_rejected_response() -> Vec<u8> {
    vec![0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
}

fn action_cancel_response(uuid: Option<&[u8; 16]>) -> Vec<u8> {
    let Some(uuid) = uuid else {
        return vec![0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    };
    let mut response = vec![0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0];
    response.extend_from_slice(uuid);
    response.extend_from_slice(&[0; 8]);
    response
}

fn action_result_response(payload: &[u8], codec: &ActionResultCodec, status: i8) -> Vec<u8> {
    let value = if payload.len() >= 4 {
        let decoded = codec.result.decode(payload);
        serde_json::from_str::<serde_json::Value>(&decoded)
            .unwrap_or_else(|_| serde_json::Value::Object(serde_json::Map::new()))
    } else {
        serde_json::Value::Object(serde_json::Map::new())
    };
    let response = serde_json::json!({"status": status, "result": value});
    codec.full.encode(&response.to_string())
}

async fn forward_local_action_proxy(
    participant: rustdds::DomainParticipant,
    remote_origin: moq_net::origin::Producer,
    remote_consumer: moq_net::origin::Consumer,
    prefix: String,
    definition: moq_ros_dds::CatalogAction,
    result_spec: ActionResultSpec,
    lease: Arc<std::sync::Mutex<Option<rpc::LeaseSnapshot>>>,
) -> Result<(), CliError> {
    let local = local_topic_name(&prefix, &definition.name)
        .ok_or_else(|| CliError::Session("remote action has an invalid local name".into()))?;
    let mut proxy = create_action_proxy(&participant, &definition, &local)?;
    loop {
        while let Some(sample) = proxy
            .send_goal_reader
            .take_next_sample()
            .map_err(session_error)?
        {
            let goal_request_identity = sample.sample_info().sample_identity();
            let request = sample.into_value();
            if request.len() < 20 {
                continue;
            }
            let mut uuid = [0u8; 16];
            uuid.copy_from_slice(&request[4..20]);
            let mut goal_payload = Vec::with_capacity(request.len() - 16);
            goal_payload.extend_from_slice(&request[..4]);
            goal_payload.extend_from_slice(&request[20..]);
            let Some(current_lease) = lease.lock().ok().and_then(|value| value.clone()) else {
                continue;
            };
            let fence =
                rpc::CausalFence::new(current_lease.broadcast_identity, current_lease.lease_epoch)
                    .map_err(session_error)?;
            let frame = rpc::RpcFrame::new(
                rpc::RpcKind::ActionGoal,
                definition.goal_hash.clone(),
                fence,
                goal_payload,
            )
            .map_err(session_error)?;
            let path = rpc::action_track_path("", &definition.name).map_err(session_error)?;
            let dialer = rpc_cli_dialer()?;
            let (frame_tx, mut frame_rx) = tokio::sync::mpsc::unbounded_channel();
            let call_origin = remote_origin.clone();
            let call_consumer = remote_consumer.clone();
            let call_path = path.clone();
            let call_dialer = dialer.clone();
            let call = tokio::spawn(async move {
                rpc::relay_call_stream(
                    &call_origin,
                    &call_consumer,
                    &call_path,
                    &call_dialer,
                    now_millis(),
                    frame,
                    move |frame| frame_tx.send(frame).map_err(|_| rpc::RpcError::Closed),
                )
                .await
            });
            tokio::pin!(call);
            let mut result_payload = None;
            let mut accepted = false;
            let mut call_finished = false;
            while !call_finished || result_payload.is_none() {
                tokio::select! {
                    Some(frame) = frame_rx.recv() => {
                        if let Some(status) = frame.status {
                            if status.code != rpc::RpcStatusCode::Ok {
                                if accepted {
                                    result_payload = Some(action_result_response(&result_spec.default_payload, &result_spec.codec, 6));
                                } else {
                                    proxy.send_goal_writer.write_with_options(
                                        action_rejected_response(),
                                        rustdds::WriteOptionsBuilder::new().related_sample_identity(goal_request_identity).build(),
                                    ).map_err(session_error)?;
                                    break;
                                }
                                continue;
                            }
                            continue;
                        }
                        match frame.kind {
                            rpc::RpcKind::ActionAccepted => {
                                accepted = true;
                                proxy.send_goal_writer.write_with_options(
                                    action_accepted_response(),
                                    rustdds::WriteOptionsBuilder::new().related_sample_identity(goal_request_identity).build(),
                                ).map_err(session_error)?;
                            }
                            rpc::RpcKind::ActionFeedback if accepted => {
                                let mut feedback = Vec::with_capacity(frame.payload.len() + 20);
                                feedback.extend_from_slice(&[0, 1, 0, 0]);
                                feedback.extend_from_slice(&uuid);
                                feedback.extend_from_slice(frame.payload.get(4..).unwrap_or_default());
                                proxy.feedback_writer.write(feedback, None).map_err(session_error)?;
                            }
                            rpc::RpcKind::ActionResult if accepted => {
                                result_payload = Some(action_result_response(&frame.payload, &result_spec.codec, 4));
                            }
                            _ => {}
                        }
                    }
                    result = &mut call => {
                        let relay_failed = match result {
                            Err(error) => {
                                eprintln!("moq-ros: joined action relay stopped: {error}");
                                true
                            }
                            Ok(Err(error)) => {
                                eprintln!("moq-ros: joined action relay failed: {error}");
                                true
                            }
                            Ok(Ok(())) => false,
                        };
                        if relay_failed && accepted {
                            result_payload = Some(action_result_response(&result_spec.default_payload, &result_spec.codec, 6));
                        } else if relay_failed {
                            proxy.send_goal_writer.write_with_options(
                                action_rejected_response(),
                                rustdds::WriteOptionsBuilder::new().related_sample_identity(goal_request_identity).build(),
                            ).map_err(session_error)?;
                            break;
                        }
                        call_finished = true;
                        while let Ok(frame) = frame_rx.try_recv() {
                            if frame.status.is_some() {
                                if accepted {
                                    result_payload = Some(action_result_response(&result_spec.default_payload, &result_spec.codec, 6));
                                }
                                continue;
                            }
                            match frame.kind {
                                rpc::RpcKind::ActionAccepted => {
                                    accepted = true;
                                    proxy.send_goal_writer.write_with_options(
                                        action_accepted_response(),
                                        rustdds::WriteOptionsBuilder::new().related_sample_identity(goal_request_identity).build(),
                                    ).map_err(session_error)?;
                                }
                                rpc::RpcKind::ActionFeedback if accepted => {
                                    let mut feedback = Vec::with_capacity(frame.payload.len() + 20);
                                    feedback.extend_from_slice(&[0, 1, 0, 0]);
                                    feedback.extend_from_slice(&uuid);
                                    feedback.extend_from_slice(frame.payload.get(4..).unwrap_or_default());
                                    proxy.feedback_writer.write(feedback, None).map_err(session_error)?;
                                }
                                rpc::RpcKind::ActionResult if accepted => {
                                    result_payload = Some(action_result_response(&frame.payload, &result_spec.codec, 4));
                                }
                                _ => {}
                            }
                        }
                        if result_payload.is_none() && accepted {
                            result_payload = Some(action_result_response(&result_spec.default_payload, &result_spec.codec, 6));
                        }
                        if result_payload.is_none() && !accepted {
                            proxy.send_goal_writer.write_with_options(
                                action_rejected_response(),
                                rustdds::WriteOptionsBuilder::new()
                                    .related_sample_identity(goal_request_identity)
                                    .build(),
                            ).map_err(session_error)?;
                            break;
                        }
                    }
                    _ = tokio::time::sleep(std::time::Duration::from_millis(2)) => {
                        while let Some(cancel) = proxy.cancel_reader.take_next_sample().map_err(session_error)? {
                            let cancel_request_identity = cancel.sample_info().sample_identity();
                            let Some(current_lease) = lease.lock().ok().and_then(|value| value.clone()) else { continue };
                            let cancel_payload = rpc::action_cancel_payload(&dialer, &cancel.into_value())
                                .map_err(session_error)?;
                            let cancel_frame = rpc::RpcFrame::new(
                                rpc::RpcKind::ActionCancel,
                                definition.goal_hash.clone(),
                                rpc::CausalFence::new(current_lease.broadcast_identity, current_lease.lease_epoch).map_err(session_error)?,
                                cancel_payload,
                            ).map_err(session_error)?;
                            let cancel_origin = remote_origin.clone();
                            let cancel_consumer = remote_consumer.clone();
                            let cancel_path = path.clone();
                            let cancel_dialer = rpc_cli_dialer()?;
                            tokio::spawn(async move {
                                let _ = rpc::relay_call(&cancel_origin, &cancel_consumer, &cancel_path, &cancel_dialer, now_millis(), cancel_frame).await;
                            });
                            proxy.cancel_writer.write_with_options(
                                action_cancel_response(Some(&uuid)),
                                rustdds::WriteOptionsBuilder::new()
                                    .related_sample_identity(cancel_request_identity)
                                    .build(),
                            ).map_err(session_error)?;
                        }
                    }
                }
            }
            if let Some(result_payload) = result_payload {
                let deadline = Instant::now() + MAX_DDS_RPC_WAIT;
                while Instant::now() < deadline {
                    if let Some(request) = proxy
                        .get_result_reader
                        .take_next_sample()
                        .map_err(session_error)?
                    {
                        proxy
                            .get_result_writer
                            .write_with_options(
                                result_payload,
                                rustdds::WriteOptionsBuilder::new()
                                    .related_sample_identity(
                                        request.sample_info().sample_identity(),
                                    )
                                    .build(),
                            )
                            .map_err(session_error)?;
                        break;
                    }
                    tokio::time::sleep(std::time::Duration::from_millis(2)).await;
                }
            }
        }
        while let Some(sample) = proxy
            .cancel_reader
            .take_next_sample()
            .map_err(session_error)?
        {
            let cancel_request_identity = sample.sample_info().sample_identity();
            let payload = sample.into_value();
            let Some(lease) = lease.lock().ok().and_then(|value| value.clone()) else {
                continue;
            };
            let dialer = rpc_cli_dialer()?;
            let cancel_payload =
                rpc::action_cancel_payload(&dialer, &payload).map_err(session_error)?;
            let frame = rpc::RpcFrame::new(
                rpc::RpcKind::ActionCancel,
                definition.goal_hash.clone(),
                rpc::CausalFence::new(lease.broadcast_identity, lease.lease_epoch)
                    .map_err(session_error)?,
                cancel_payload,
            )
            .map_err(session_error)?;
            let path = rpc::action_track_path("", &definition.name).map_err(session_error)?;
            let _ = rpc::relay_call(
                &remote_origin,
                &remote_consumer,
                &path,
                &dialer,
                now_millis(),
                frame,
            )
            .await;
            proxy
                .cancel_writer
                .write_with_options(
                    action_cancel_response(None),
                    rustdds::WriteOptionsBuilder::new()
                        .related_sample_identity(cancel_request_identity)
                        .build(),
                )
                .map_err(session_error)?;
        }
        tokio::time::sleep(std::time::Duration::from_millis(2)).await;
    }
}

async fn forward_local_service_proxy(
    participant: rustdds::DomainParticipant,
    remote_origin: moq_net::origin::Producer,
    remote_consumer: moq_net::origin::Consumer,
    prefix: String,
    definition: moq_ros_dds::CatalogService,
    lease: Arc<std::sync::Mutex<Option<rpc::LeaseSnapshot>>>,
) -> Result<(), CliError> {
    let local = local_topic_name(&prefix, &definition.name)
        .ok_or_else(|| CliError::Session("remote service has an invalid local name".into()))?;
    let request_name = format!("rq{}Request", local);
    let response_name = format!("rr{}Reply", local);
    let request_type = dds_service_type_name(&definition.request_type, "_Request")
        .ok_or_else(|| CliError::Session("remote service request type is invalid".into()))?;
    let response_type = dds_service_type_name(&definition.response_type, "_Response")
        .ok_or_else(|| CliError::Session("remote service response type is invalid".into()))?;
    let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(64));
    let request_topic = participant
        .create_topic(request_name, request_type, &qos, rustdds::TopicKind::NoKey)
        .map_err(session_error)?;
    let response_topic = participant
        .create_topic(
            response_name,
            response_type,
            &qos,
            rustdds::TopicKind::NoKey,
        )
        .map_err(session_error)?;
    let subscriber = participant
        .create_subscriber(&topic_qos())
        .map_err(session_error)?;
    let publisher = participant
        .create_publisher(&topic_qos())
        .map_err(session_error)?;
    let mut reader = subscriber
        .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(&request_topic, Some(qos.clone()))
        .map_err(session_error)?;
    let writer = publisher
        .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&response_topic, Some(qos))
        .map_err(session_error)?;
    loop {
        while let Some(sample) = reader.take_next_sample().map_err(session_error)? {
            let request_identity = sample.sample_info().sample_identity();
            let payload = sample.into_value();
            let Some(lease) = lease.lock().ok().and_then(|value| value.clone()) else {
                continue;
            };
            let fence = rpc::CausalFence::new(lease.broadcast_identity, lease.lease_epoch)
                .map_err(session_error)?;
            let frame = rpc::RpcFrame::new(
                rpc::RpcKind::ServiceRequest,
                definition.request_hash.clone(),
                fence,
                payload,
            )
            .map_err(session_error)?;
            let path = rpc::service_track_path("", &definition.name).map_err(session_error)?;
            let dialer = rpc_cli_dialer()?;
            let responses = match rpc::relay_call(
                &remote_origin,
                &remote_consumer,
                &path,
                &dialer,
                now_millis(),
                frame,
            )
            .await
            {
                Ok(value) => value,
                Err(error) => {
                    eprintln!("moq-ros: service proxy call failed: {error}");
                    continue;
                }
            };
            let Some(response) = responses.into_iter().find(|value| value.status.is_none()) else {
                continue;
            };
            writer
                .write_with_options(
                    response.payload,
                    rustdds::WriteOptionsBuilder::new()
                        .related_sample_identity(request_identity)
                        .build(),
                )
                .map_err(session_error)?;
        }
        tokio::time::sleep(std::time::Duration::from_millis(2)).await;
    }
}

async fn consume_command_track(
    track: moq_net::track::Consumer,
    sender: tokio::sync::mpsc::Sender<Result<CommandMessage, CliError>>,
    trusted_path: String,
) {
    let Ok(subscription) = track.subscribe(command_subscription()).await else {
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

async fn consume_cmd_vel_track(
    broadcast: moq_net::broadcast::Consumer,
    sender: tokio::sync::mpsc::Sender<Result<CommandMessage, CliError>>,
    trusted_path: String,
) {
    let mut last_timestamp = None;
    loop {
        if broadcast.is_closed() {
            return;
        }
        let Ok(mut datagrams) = broadcast.datagrams("cmd_vel") else {
            tokio::time::sleep(std::time::Duration::from_millis(20)).await;
            continue;
        };
        loop {
            let datagram = match datagrams.recv().await {
                Ok(Some(datagram)) => datagram,
                Ok(None) | Err(_) => break,
            };
            // QUIC datagrams can arrive out of order. Keep the newest timestamp
            // across a source handover so a late packet cannot move the robot
            // backward in command time.
            if last_timestamp.is_some_and(|last| datagram.timestamp.value() <= last) {
                continue;
            }
            last_timestamp = Some(datagram.timestamp.value());
            let command = CmdVelFrame::decode(&datagram.payload)
                .and_then(|frame| {
                    CommandMessage::from_relay_path(&trusted_path, CommandKind::Twist, frame.cdr)
                        .map(|command| command.with_expected_epoch(frame.lease_epoch))
                })
                .map_err(|error| CliError::Session(error.to_string()));
            if sender.send(command).await.is_err() {
                return;
            }
        }
        if !broadcast.is_closed() {
            // A datagram consumer is tied to one source session. Rejoin after a
            // handover while the broadcast identity remains available.
            tokio::time::sleep(std::time::Duration::from_millis(20)).await;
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
        if let Ok(track) = broadcast.track("lease") {
            tokio::spawn(consume_command_track(
                track,
                sender.clone(),
                trusted_path.clone(),
            ));
        }
        tokio::spawn(consume_cmd_vel_track(
            broadcast.clone(),
            sender.clone(),
            trusted_path.clone(),
        ));
    }
}

async fn run_service_list(url: RelayUrl, token: Option<String>) -> Result<(), CliError> {
    let (_connection, _origin, _consumer, _broadcast, catalog, _lease) =
        remote_catalog(&url, token).await?;
    println!(
        "{}",
        serde_json::to_string(&catalog.services).map_err(session_error)?
    );
    Ok(())
}

async fn run_action_list(url: RelayUrl, token: Option<String>) -> Result<(), CliError> {
    let (_connection, _origin, _consumer, _broadcast, catalog, _lease) =
        remote_catalog(&url, token).await?;
    println!(
        "{}",
        serde_json::to_string(&catalog.actions).map_err(session_error)?
    );
    Ok(())
}

async fn run_service_call(
    url: RelayUrl,
    service: String,
    json: Option<String>,
    lease_epoch: Option<u64>,
    token: Option<String>,
) -> Result<(), CliError> {
    let (_connection, origin, consumer, _broadcast, catalog, lease) =
        remote_catalog(&url, token).await?;
    let definition = catalog
        .services
        .iter()
        .find(|entry| entry.name == service)
        .ok_or_else(|| CliError::Session(format!("unknown service {service}")))?;
    let schema = catalog_compiled_schema(&catalog, &definition.request_type)?;
    let request_json = json.unwrap_or_else(|| "{}".into());
    let payload = schema.encode(&request_json);
    if payload.is_empty() {
        return Err(CliError::Session(
            "service request JSON does not match its schema".into(),
        ));
    }
    let fence = rpc::CausalFence::new(
        lease.broadcast_identity.clone(),
        lease_epoch.unwrap_or(lease.lease_epoch),
    )
    .map_err(session_error)?;
    let frame = rpc::RpcFrame::new(
        rpc::RpcKind::ServiceRequest,
        definition.request_hash.clone(),
        fence,
        payload,
    )
    .map_err(session_error)?;
    let path = rpc::service_track_path("", &service).map_err(session_error)?;
    let dialer = rpc_cli_dialer()?;
    let frames = rpc::relay_call(&origin, &consumer, &path, &dialer, now_millis(), frame)
        .await
        .map_err(session_error)?;
    let response = frames
        .first()
        .ok_or_else(|| CliError::Session("empty service response".into()))?;
    if let Some(status) = &response.status
        && status.code != rpc::RpcStatusCode::Ok
    {
        return Err(CliError::Session(format!(
            "{}: {}",
            status.code as u8, status.message
        )));
    }
    let schema = catalog_compiled_schema(&catalog, &definition.response_type)?;
    let value = schema.decode(&response.payload);
    if value.is_empty() {
        return Err(CliError::Session(
            "remote service returned invalid CDR".into(),
        ));
    }
    println!("{value}");
    Ok(())
}

async fn run_action_send_goal(
    url: RelayUrl,
    action: String,
    json: String,
    lease_epoch: Option<u64>,
    token: Option<String>,
) -> Result<(), CliError> {
    let (_connection, origin, consumer, _broadcast, catalog, lease) =
        remote_catalog(&url, token).await?;
    let definition = catalog
        .actions
        .iter()
        .find(|entry| entry.name == action)
        .ok_or_else(|| CliError::Session(format!("unknown action {action}")))?;
    let schema = catalog_compiled_schema(&catalog, &definition.goal_type)?;
    let payload = schema.encode(&json);
    if payload.is_empty() {
        return Err(CliError::Session(
            "action goal JSON does not match its schema".into(),
        ));
    }
    let fence = rpc::CausalFence::new(
        lease.broadcast_identity.clone(),
        lease_epoch.unwrap_or(lease.lease_epoch),
    )
    .map_err(session_error)?;
    let frame = rpc::RpcFrame::new(
        rpc::RpcKind::ActionGoal,
        definition.goal_hash.clone(),
        fence,
        payload,
    )
    .map_err(session_error)?;
    let path = rpc::action_track_path("", &action).map_err(session_error)?;
    let dialer = rpc_cli_dialer()?;
    let cancel_fence = frame.fence.clone();
    let cancel_hash = definition.goal_hash.clone();
    let cancel_origin = origin.clone();
    let cancel_consumer = consumer.clone();
    let cancel_path = path.clone();
    let feedback_schema = catalog_compiled_schema(&catalog, &definition.feedback_type)?;
    let result_schema = catalog_compiled_schema(&catalog, &definition.result_type)?;
    let stream_origin = origin.clone();
    let stream_consumer = consumer.clone();
    let stream_path = path.clone();
    let stream_dialer = dialer.clone();
    let call = rpc::relay_call_stream(
        &stream_origin,
        &stream_consumer,
        &stream_path,
        &stream_dialer,
        now_millis(),
        frame,
        move |frame| {
            if let Some(status) = frame.status {
                if status.code != rpc::RpcStatusCode::Ok {
                    return Err(rpc::RpcError::Transport(status.message));
                }
                return Ok(());
            }
            match frame.kind {
                rpc::RpcKind::ActionFeedback => {
                    println!("{}", feedback_schema.decode(&frame.payload))
                }
                rpc::RpcKind::ActionResult => println!("{}", result_schema.decode(&frame.payload)),
                _ => {}
            }
            Ok(())
        },
    );
    tokio::select! {
        result = call => result.map_err(session_error)?,
        signal = tokio::signal::ctrl_c() => {
            signal.map_err(session_error)?;
            let cancel_payload = rpc::action_cancel_payload(&dialer, &[]).map_err(session_error)?;
            let cancel = rpc::RpcFrame::new(
                rpc::RpcKind::ActionCancel,
                cancel_hash,
                cancel_fence,
                cancel_payload,
            ).map_err(session_error)?;
            let cancel_dialer = rpc_cli_dialer()?;
            let _ = rpc::relay_call(
                &cancel_origin,
                &cancel_consumer,
                &cancel_path,
                &cancel_dialer,
                now_millis(),
                cancel,
            ).await;
            return Err(CliError::Session("action cancelled by Ctrl-C".into()));
        }
    }
    Ok(())
}

async fn run_up(
    url: RelayUrl,
    token: Option<String>,
    config: Option<PathBuf>,
    msg_paths: Vec<PathBuf>,
) -> Result<(), CliError> {
    let (dds, schemas, config_file) = load_runtime(config, &msg_paths)?;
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
        .create_track("lease", track_info().with_priority(127))
        .ok_or_else(|| CliError::Session("lease track already exists".into()))?;
    let mut catalog_clock = MonotonicTimestamp::default();
    let mut lease_clock = MonotonicTimestamp::default();
    let mut catalog = moq_json::snapshot::Producer::new(catalog_track, Default::default());
    let subscriber = rtps
        .create_subscriber(&topic_qos())
        .map_err(session_error)?;
    let publisher = rtps.create_publisher(&topic_qos()).map_err(session_error)?;
    let marker_topic = rtps
        .create_topic(
            BRIDGE_MARKER_DDS_TOPIC.to_owned(),
            BRIDGE_MARKER_DDS_TYPE.to_owned(),
            &bridge_marker_qos(),
            rustdds::TopicKind::NoKey,
        )
        .map_err(session_error)?;
    let mut marker_reader = subscriber
        .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(
            &marker_topic,
            Some(bridge_marker_qos()),
        )
        .map_err(session_error)?;
    let marker_writer = publisher
        .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(
            &marker_topic,
            Some(bridge_marker_qos()),
        )
        .map_err(session_error)?;
    let mut live_topics = BTreeMap::<String, LiveTopic>::new();
    let mut catalog_topics = Vec::<CatalogTopic>::new();
    let mut catalog_services = Vec::<moq_ros_dds::CatalogService>::new();
    let mut catalog_actions = Vec::<moq_ros_dds::CatalogAction>::new();
    let service_defs = schemas.services();
    let action_defs = schemas.actions();
    let rpc_catalog = Arc::new(std::sync::Mutex::new((
        catalog_services.clone(),
        catalog_actions.clone(),
        Vec::<CatalogTopic>::new(),
    )));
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
            &catalog_value(
                &[],
                &catalog_topics,
                &catalog_services,
                &catalog_actions,
                &qos_profiles,
            )?,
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
    let rpc_gate = rpc::FenceGate::new(rpc_lease_snapshot(command_bridge.lease()));
    let rpc_consumer = remote_consumer.clone();
    let rpc_origin = origin.clone();
    let rpc_gate_for_handler = rpc_gate.clone();
    let rpc_catalog_for_handler = rpc_catalog.clone();
    let rpc_participant_for_handler = rtps.clone();
    let rpc_schemas_for_handler = schemas.clone();
    let rpc_config = config_file.clone();
    tokio::spawn(async move {
        let handler: Arc<
            dyn Fn(
                    rpc::RpcRequest,
                    rpc::RpcResponseSender,
                    rpc::RpcDisconnect,
                ) -> Result<(), rpc::RpcError>
                + Send
                + Sync,
        > = Arc::new(
            move |request: rpc::RpcRequest,
                  sender: rpc::RpcResponseSender,
                  disconnected: rpc::RpcDisconnect| {
                let frame = request.frame;
                if frame.kind == rpc::RpcKind::ActionCancel {
                    if let Some(target) = rpc::action_cancel_target(&frame.payload)
                        && {
                            let operator = moq_ros_dds::ros_bridge::unescape_topic(
                                target.split('/').next().unwrap_or_default().as_bytes(),
                            );
                            operator == request.context.operator_id
                        }
                    {
                        rpc_gate_for_handler.cancel_action_for_dialer(target);
                    }
                    return send_rpc_frames(
                        &sender,
                        vec![rpc::RpcFrame::status_with_hash(
                            rpc::RpcKind::Status,
                            frame.type_hash,
                            frame.fence,
                            rpc::RpcStatus::error(
                                rpc::RpcStatusCode::Cancelled,
                                "action cancellation requested",
                                Some(rpc_gate_for_handler.snapshot()),
                            ),
                        )],
                    );
                }
                if let Err(rejection) =
                    rpc_gate_for_handler.check(&request.context.operator_id, Some(&frame.fence))
                {
                    return send_rpc_frames(
                        &sender,
                        vec![rejection.frame(rpc::RpcKind::Status, frame.type_hash, frame.fence)],
                    );
                }
                let (services, actions, topics) = rpc_catalog_for_handler
                    .lock()
                    .map_err(|_| rpc::RpcError::Closed)?
                    .clone();
                let mut runtime = DdsRpcRuntime::new(rpc_participant_for_handler.clone())
                    .map_err(|error| rpc::RpcError::Transport(error.to_string()))?;
                if frame.kind != rpc::RpcKind::ActionCancel
                    && let Err(rejection) =
                        rpc_gate_for_handler.check(&request.context.operator_id, Some(&frame.fence))
                {
                    return send_rpc_frames(
                        &sender,
                        vec![rejection.frame(rpc::RpcKind::Status, frame.type_hash, frame.fence)],
                    );
                }
                match frame.kind {
                    rpc::RpcKind::ServiceRequest => {
                        if let Err(rejection) = rpc_gate_for_handler
                            .check(&request.context.operator_id, Some(&frame.fence))
                        {
                            return send_rpc_frames(
                                &sender,
                                vec![rejection.frame(
                                    rpc::RpcKind::Status,
                                    frame.type_hash,
                                    frame.fence,
                                )],
                            );
                        }
                        let Some(definition) = services.iter().find(|value| {
                            value.request_hash == frame.type_hash
                                && rpc::service_track_path("", &value.name).ok().as_deref()
                                    == Some(
                                        request.context.server_path.trim_end_matches("/.server"),
                                    )
                        }) else {
                            return send_rpc_frames(
                                &sender,
                                vec![rpc::RpcFrame::status_with_hash(
                                    rpc::RpcKind::Status,
                                    frame.type_hash,
                                    frame.fence,
                                    rpc::RpcStatus::error(
                                        rpc::RpcStatusCode::UnknownService,
                                        "unknown service",
                                        Some(rpc_gate_for_handler.snapshot()),
                                    ),
                                )],
                            );
                        };
                        let response = match runtime.call_service(
                            definition,
                            &frame.payload,
                            &rpc_gate_for_handler,
                            &request.context.operator_id,
                            &frame.fence,
                        ) {
                            Ok(payload) => rpc::RpcFrame::new(
                                rpc::RpcKind::ServiceResponse,
                                definition.response_hash.clone(),
                                frame.fence,
                                payload,
                            ),
                            Err(error) => Ok(rpc_dispatch_status(
                                &error,
                                definition.response_hash.clone(),
                                frame.fence,
                                rpc_gate_for_handler.snapshot(),
                            )),
                        }?;
                        send_rpc_frames(&sender, vec![response])
                    }
                    rpc::RpcKind::TopicPublish => {
                        if let Err(rejection) = rpc_gate_for_handler
                            .check(&request.context.operator_id, Some(&frame.fence))
                        {
                            return send_rpc_frames(
                                &sender,
                                vec![rejection.frame(
                                    rpc::RpcKind::Status,
                                    frame.type_hash,
                                    frame.fence,
                                )],
                            );
                        }
                        let Some(topic) = topics.iter().find(|value| {
                            value.type_hash == frame.type_hash
                                && rpc::publish_track_path("", &value.name).ok().as_deref()
                                    == Some(
                                        request.context.server_path.trim_end_matches("/.server"),
                                    )
                        }) else {
                            return send_rpc_frames(
                                &sender,
                                vec![rpc::RpcFrame::status_with_hash(
                                    rpc::RpcKind::Status,
                                    frame.type_hash,
                                    frame.fence,
                                    rpc::RpcStatus::error(
                                        rpc::RpcStatusCode::TopicNotPublishable,
                                        "unknown or non-publishable topic",
                                        Some(rpc_gate_for_handler.snapshot()),
                                    ),
                                )],
                            );
                        };
                        if !topic.publishable
                            || rpc_config
                                .as_ref()
                                .is_some_and(|file| !file.allows_publish(&topic.name))
                        {
                            return send_rpc_frames(
                                &sender,
                                vec![rpc::RpcFrame::status_with_hash(
                                    rpc::RpcKind::Status,
                                    frame.type_hash,
                                    frame.fence,
                                    rpc::RpcStatus::error(
                                        rpc::RpcStatusCode::TopicNotPublishable,
                                        "topic is not publishable",
                                        Some(rpc_gate_for_handler.snapshot()),
                                    ),
                                )],
                            );
                        }
                        let response = match runtime.publish(
                            &topic.name,
                            &topic.type_name,
                            &frame.payload,
                            &rpc_gate_for_handler,
                            &request.context.operator_id,
                            &frame.fence,
                        ) {
                            Ok(()) => rpc::RpcFrame::status_with_hash(
                                rpc::RpcKind::Status,
                                frame.type_hash,
                                frame.fence,
                                rpc::RpcStatus::ok(),
                            ),
                            Err(error) => rpc_dispatch_status(
                                &error,
                                frame.type_hash,
                                frame.fence,
                                rpc_gate_for_handler.snapshot(),
                            ),
                        };
                        send_rpc_frames(&sender, vec![response])
                    }
                    rpc::RpcKind::ActionGoal => {
                        let Some(definition) = actions.iter().find(|value| {
                            value.goal_hash == frame.type_hash
                                && rpc::action_track_path("", &value.name).ok().as_deref()
                                    == Some(
                                        request.context.server_path.trim_end_matches("/.server"),
                                    )
                        }) else {
                            return send_rpc_frames(
                                &sender,
                                vec![rpc::RpcFrame::status_with_hash(
                                    rpc::RpcKind::Status,
                                    frame.type_hash,
                                    frame.fence,
                                    rpc::RpcStatus::error(
                                        rpc::RpcStatusCode::UnknownAction,
                                        "unknown action",
                                        Some(rpc_gate_for_handler.snapshot()),
                                    ),
                                )],
                            );
                        };
                        let (action_id, cancelled) = match rpc_gate_for_handler
                            .check_and_register_action_for(
                                &request.context.operator_id,
                                &request.context.dialer,
                                Some(&frame.fence),
                            ) {
                            Ok(value) => value,
                            Err(rejection) => {
                                return send_rpc_frames(
                                    &sender,
                                    vec![rejection.frame(
                                        rpc::RpcKind::Status,
                                        definition.result_hash.clone(),
                                        frame.fence,
                                    )],
                                );
                            }
                        };
                        let action_fence = frame.fence.clone();
                        let result_types = rpc_schemas_for_handler
                            .catalog_rpc_types_for(std::slice::from_ref(&definition.result_type))
                            .map_err(|error| rpc::RpcError::Transport(error.to_string()))?;
                        let result_codec = action_result_codec(&result_types, definition)
                            .map_err(|error| rpc::RpcError::Transport(error.to_string()))?;
                        let event_sender = sender.clone();
                        let feedback_hash = definition.feedback_hash.clone();
                        let event_fence = action_fence.clone();
                        let result = runtime.call_action(
                            definition,
                            &frame.payload,
                            ActionCallContext {
                                cancelled: &cancelled,
                                disconnected: &disconnected,
                                result_codec: &result_codec,
                                gate: &rpc_gate_for_handler,
                                dialer: &request.context.operator_id,
                                fence: &frame.fence,
                                event_sink: &mut move |event| {
                                    let (kind, hash, payload) = match event {
                                        ActionEvent::Accepted => (
                                            rpc::RpcKind::ActionAccepted,
                                            definition.result_hash.clone(),
                                            Vec::new(),
                                        ),
                                        ActionEvent::Feedback(payload) => (
                                            rpc::RpcKind::ActionFeedback,
                                            feedback_hash.clone(),
                                            payload,
                                        ),
                                    };
                                    let frame = rpc::RpcFrame::new(
                                        kind,
                                        hash,
                                        event_fence.clone(),
                                        payload,
                                    )
                                    .map_err(|_| {
                                        rpc::RpcError::InvalidFrame("action event frame")
                                    })?;
                                    event_sender
                                        .blocking_send(frame)
                                        .map_err(|_| rpc::RpcError::Closed)
                                },
                            },
                        );
                        rpc_gate_for_handler.finish_action(action_id);
                        match result {
                            Ok(result) => send_rpc_frames(
                                &sender,
                                vec![rpc::RpcFrame::new(
                                    rpc::RpcKind::ActionResult,
                                    definition.result_hash.clone(),
                                    frame.fence,
                                    result,
                                )?],
                            ),
                            Err(error) => send_rpc_frames(
                                &sender,
                                vec![rpc_dispatch_status(
                                    &error,
                                    definition.result_hash.clone(),
                                    frame.fence,
                                    rpc_gate_for_handler.snapshot(),
                                )],
                            ),
                        }
                    }
                    _ => Err(rpc::RpcError::InvalidFrame("malformed RPC frame")),
                }
            },
        );
        let _ = rpc::serve_moq_socket_stream(rpc_origin, rpc_consumer, handler).await;
    });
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
    let (command_done_tx, mut command_done_rx) = tokio::sync::mpsc::channel(64);
    let mut announcements = remote_consumer.clone().with_hidden(true).announced();
    let mut command_paths = BTreeSet::<String>::new();
    let mut publish_writers = BTreeMap::<String, PublishWriter>::new();
    let mut pending_publishes = BTreeMap::<String, VecDeque<(u64, Vec<u8>)>>::new();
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
        rpc_gate.update(rpc_lease_snapshot(command_bridge.lease()));
        while let Ok(path) = command_done_rx.try_recv() {
            command_paths.remove(&path);
        }
        while let Some(sample) = marker_reader.take_next_sample().map_err(session_error)? {
            if let Some(writer) = is_bridge_marker(&sample.into_value()) {
                ignored_bridge_writers.insert(writer);
            }
        }
        while let Some(event) = announcements.try_next() {
            let prefix = match &event {
                moq_net::announce::Event::Present(announce)
                | moq_net::announce::Event::Absent(announce) => announce.prefix.as_str().to_owned(),
                _ => continue,
            };
            if command_route(&prefix)
                && matches!(event, moq_net::announce::Event::Present(_))
                && command_paths.insert(prefix.clone())
            {
                let done = command_done_tx.clone();
                let consumer = remote_consumer.clone();
                let sender = command_tx.clone();
                tokio::spawn(async move {
                    let path = consume_command_path(consumer, prefix, sender).await;
                    let _ = done.send(path).await;
                });
            }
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
            rpc_gate.update(rpc_lease_snapshot(result.state.clone()));
            if result.accepted
                && command.kind == CommandKind::Twist
                && let Some(writer) = cmd_writer.as_mut()
            {
                writer
                    .write(command.payload.clone(), None)
                    .map_err(session_error)?;
            }
            if result.accepted && command.kind == CommandKind::Publish {
                let publish_result: Result<(), CliError> = (|| {
                    let target = command.publish.as_ref().ok_or_else(|| {
                        CliError::Session("publish command has no target metadata".into())
                    })?;
                    if config_file
                        .as_ref()
                        .is_some_and(|file| !file.allows_topic(&target.topic))
                    {
                        return Err(CliError::Session("topic is excluded by policy".into()));
                    }
                    let Some(schema) = schemas.get(&target.type_name) else {
                        return Err(CliError::Session(format!(
                            "unknown ROS type {}",
                            target.type_name
                        )));
                    };
                    if schema.type_hash != target.type_hash {
                        return Err(CliError::Session("RIHS01 hash mismatch".into()));
                    }
                    let dds_name = dds_topic_name(&target.topic).ok_or_else(|| {
                        CliError::Session("publish target topic is invalid".into())
                    })?;
                    let dds_type = dds_type_name(&target.type_name).ok_or_else(|| {
                        CliError::Session("publish target type is invalid".into())
                    })?;
                    let writer = if let Some(existing) = publish_writers.get_mut(&target.topic) {
                        if existing.type_name != target.type_name
                            || existing.type_hash != target.type_hash
                        {
                            return Err(CliError::Session(
                                "publish target type changed for an existing topic".into(),
                            ));
                        }
                        existing
                    } else {
                        let qos = qos_with_override(
                            &remote_topic_qos(Some("volatile"), Some("reliable"), Some(64)),
                            &target.topic,
                            config_file.as_ref(),
                        );
                        let topic = rtps
                            .create_topic(
                                dds_name.clone(),
                                dds_type,
                                &qos,
                                rustdds::TopicKind::NoKey,
                            )
                            .map_err(session_error)?;
                        let writer = publisher
                            .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos))
                            .map_err(session_error)?;
                        marker_writer
                            .write(writer_guid_bytes(writer.guid()), None)
                            .map_err(session_error)?;
                        publish_writers.insert(
                            target.topic.clone(),
                            PublishWriter {
                                type_name: target.type_name.clone(),
                                type_hash: target.type_hash.clone(),
                                writer,
                                matched_readers: 0,
                            },
                        );
                        publish_writers.get_mut(&target.topic).ok_or_else(|| {
                            CliError::Session("publish writer was not retained".into())
                        })?
                    };
                    let pending = pending_publishes.entry(target.topic.clone()).or_default();
                    if pending.len() >= 64 {
                        return Err(CliError::Session("publish queue is full".into()));
                    }
                    pending.push_back((now_millis(), command.payload.clone()));
                    let _ = writer;
                    Ok(())
                })();
                if let Err(error) = publish_result {
                    eprintln!("moq-ros: dropping publish: {error}");
                }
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
        if command_bridge.lease().estop {
            pending_publishes.clear();
        }
        for (topic, pending) in &mut pending_publishes {
            let Some(writer) = publish_writers.get_mut(topic) else {
                pending.clear();
                continue;
            };
            while pending.front().is_some_and(|(enqueued_at, _)| {
                now_millis().saturating_sub(*enqueued_at) > MAX_PENDING_PUBLISH_AGE_MS
            }) {
                pending.pop_front();
                eprintln!("moq-ros: dropping expired queued publish for {topic}");
            }
            if pending.is_empty() {
                continue;
            }
            writer.poll_status();
            if writer.matched_readers <= 0 {
                continue;
            }
            while let Some((enqueued_at, payload)) = pending.pop_front() {
                if now_millis().saturating_sub(enqueued_at) > MAX_PENDING_PUBLISH_AGE_MS {
                    eprintln!("moq-ros: dropping expired queued publish for {topic}");
                    continue;
                }
                if let Err(error) = writer.writer.write(payload, None) {
                    eprintln!("moq-ros: dropping queued publish for {topic}: {error}");
                    pending.clear();
                    break;
                }
            }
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
            let timeout_state = timeout.state.clone();
            publish_lease_snapshot(&mut lease_producer, &mut lease_clock, timeout_state.clone())?;
            rpc_gate.update(rpc_lease_snapshot(timeout_state));
        }

        for discovered in rtps.discovered_topics() {
            if discovered.topic_name() == BRIDGE_MARKER_DDS_TOPIC {
                continue;
            }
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
            let source_qos = discovered.topic_data.qos();
            let writer_retained_limit = retained_limit(&source_qos);
            let qos = qos_with_override(
                &discovered_qos(&source_qos),
                &remote_name,
                config_file.as_ref(),
            );
            let policy = track_policy(&remote_name, &qos, 1200, config_file.as_ref());
            if !policy.allowed {
                continue;
            }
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
                .create_track(
                    track_name.clone(),
                    track_info()
                        .with_priority(policy.priority.min(i8::MAX as u8) as i8)
                        .with_max_age(if policy.max_age_ms == 0 {
                            None
                        } else {
                            Some(std::time::Duration::from_millis(policy.max_age_ms))
                        }),
                )
                .ok_or_else(|| CliError::Session("DDS topic track already exists".into()))?;
            let profile = qos_profile(&qos);
            qos_profiles.insert(profile.clone());
            catalog_topics.push(CatalogTopic {
                name: remote_name.clone(),
                type_name,
                type_hash: schema.type_hash.clone(),
                qos_profile: profile,
                publishable: config_file
                    .as_ref()
                    .is_some_and(|file| file.allows_publish(&remote_name)),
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
                    retained_limit: writer_retained_limit,
                    last_emit_micros: None,
                    max_rate_hz: policy.max_rate_hz,
                },
            );
        }
        let previous_services = catalog_services.clone();
        let previous_actions = catalog_actions.clone();
        merge_discovered_rpc_catalog(
            &rtps,
            &service_defs,
            &action_defs,
            &mut catalog_services,
            &mut catalog_actions,
        );
        if let Ok(mut shared) = rpc_catalog.lock() {
            shared.0 = catalog_services.clone();
            shared.1 = catalog_actions.clone();
            shared.2 = catalog_topics.clone();
        }
        catalog_dirty |=
            previous_services != catalog_services || previous_actions != catalog_actions;
        if catalog_dirty {
            let mut catalog_types = schemas
                .catalog_types_for(catalog_topics.iter().map(|topic| topic.type_name.as_str()))?;
            let rpc_roots = catalog_services
                .iter()
                .flat_map(|service| [&service.request_type, &service.response_type])
                .chain(catalog_actions.iter().flat_map(|action| {
                    [
                        &action.goal_type,
                        &action.result_type,
                        &action.feedback_type,
                    ]
                }))
                .cloned()
                .collect::<Vec<_>>();
            catalog_types.extend(schemas.catalog_rpc_types_for(&rpc_roots)?);
            let catalog_document = catalog_value(
                &catalog_types,
                &catalog_topics,
                &catalog_services,
                &catalog_actions,
                &qos_profiles,
            )?;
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
                    while writer_samples.len() > live.retained_limit {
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
                    let allowed = live.max_rate_hz == 0
                        || live.last_emit_micros.is_none_or(|last| {
                            now_micros().ok().is_some_and(|now| {
                                now.value() >= last.saturating_add(1_000_000 / live.max_rate_hz)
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
        Command::Up {
            url,
            token,
            config,
            msg_paths,
        } => run_up(url, token, config, msg_paths).await,
        Command::Join {
            url,
            prefix,
            config,
            msg_paths,
        } => {
            let (dds, schemas, config_file) = load_runtime(config, &msg_paths)?;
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
            let mut lease_config = moq_json::snapshot::consumer::Config::default();
            lease_config.max_size = Some(64 * 1024);
            let mut lease_reader = moq_json::snapshot::Consumer::<serde_json::Value>::new(
                broadcast.track("lease").map_err(|error| {
                    CliError::Session(format!("ros lease track is unavailable: {error}"))
                })?,
                lease_config,
            );
            let mut proxy_catalog =
                rpc::LazyProxyCatalog::new(prefix.clone()).map_err(session_error)?;
            println!(
                "moq-ros join connected {} prefix={} domain={} schemas={}",
                url.redacted(),
                prefix,
                dds.domain_id,
                schemas.len()
            );
            let publisher = rtps.create_publisher(&topic_qos()).map_err(session_error)?;
            let marker_topic = rtps
                .create_topic(
                    BRIDGE_MARKER_DDS_TOPIC.to_owned(),
                    BRIDGE_MARKER_DDS_TYPE.to_owned(),
                    &bridge_marker_qos(),
                    rustdds::TopicKind::NoKey,
                )
                .map_err(session_error)?;
            let marker = Arc::new(tokio::sync::Mutex::new(
                publisher
                    .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(
                        &marker_topic,
                        Some(bridge_marker_qos()),
                    )
                    .map_err(session_error)?,
            ));
            let mut tasks = Vec::new();
            let mut seen_tracks = BTreeSet::new();
            let mut seen_service_proxies = BTreeSet::new();
            let mut seen_action_proxies = BTreeSet::new();
            let lease_state = Arc::new(std::sync::Mutex::new(None::<rpc::LeaseSnapshot>));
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
                        proxy_catalog.update_catalog(&remote);
                        for service in &remote.services {
                            let Some(local_name) = proxy_catalog.local_service_name(&service.name) else {
                                continue;
                            };
                            if seen_service_proxies.insert(local_name) {
                                tasks.push(tokio::spawn(forward_local_service_proxy(
                                    rtps.clone(),
                                    origin.clone(),
                                    consumer.clone(),
                                    prefix.clone(),
                                    service.clone(),
                                    lease_state.clone(),
                                )));
                            }
                        }
                        for action in &remote.actions {
                            let Some(local_name) = proxy_catalog.local_action_name(&action.name) else {
                                continue;
                            };
                            if !seen_action_proxies.contains(&local_name) {
                                let result_spec = match (
                                    action_result_codec(&remote.types, action),
                                    action_result_default_payload(&remote.types, action),
                                ) {
                                    (Ok(codec), Ok(default_payload)) => ActionResultSpec {
                                        codec,
                                        default_payload,
                                    },
                                    (Err(error), _) | (_, Err(error)) => {
                                        eprintln!(
                                            "moq-ros: skipping action {}: {}",
                                            action.name, error
                                        );
                                        continue;
                                    }
                                };
                                seen_action_proxies.insert(local_name);
                                tasks.push(tokio::spawn(forward_local_action_proxy(
                                    rtps.clone(),
                                    origin.clone(),
                                    consumer.clone(),
                                    prefix.clone(),
                                    action.clone(),
                                    result_spec,
                                    lease_state.clone(),
                                )));
                            }
                        }
                        for service in proxy_catalog.services() {
                            if proxy_catalog.local_service_name(&service.name).is_none() {
                                eprintln!("moq-ros: skipping invalid remote service {:?}", service.name);
                            }
                        }
                        for action in proxy_catalog.actions() {
                            if proxy_catalog.local_action_name(&action.name).is_none() {
                                eprintln!("moq-ros: skipping invalid remote action {:?}", action.name);
                            }
                        }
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
                            let remote_qos = qos_with_override(
                                &remote_topic_qos(durability, reliability, history_depth),
                                &entry.name,
                                config_file.as_ref(),
                            );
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
                    snapshot = lease_reader.next() => {
                        let Some(snapshot) = snapshot.map_err(|error| {
                            CliError::Session(format!("ros lease snapshot failed: {error}"))
                        })? else {
                            break;
                        };
                        let lease = parse_rpc_lease(snapshot.value)?;
                        proxy_catalog.update_lease(lease.clone());
                        if let Ok(mut current) = lease_state.lock() {
                            *current = Some(lease);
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
        Command::ServiceList { url, token } => run_service_list(url, token).await,
        Command::ServiceCall {
            url,
            service,
            json,
            lease_epoch,
            token,
        } => run_service_call(url, service, json, lease_epoch, token).await,
        Command::ActionList { url, token } => run_action_list(url, token).await,
        Command::ActionSendGoal {
            url,
            action,
            json,
            lease_epoch,
            token,
        } => run_action_send_goal(url, action, json, lease_epoch, token).await,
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
            BridgeConfigFile::parse("include_prefix = [\"/tf\", \"/scan\"]\npriority = 42\nmax_age_ms = 100\nforce_reliable = true\n[topic_overrides.\"/scan\"]\nmax_rate_hz = 20\nreliability = \"reliable\"")
                .unwrap();
        assert_eq!(config.include_prefixes.len(), 2);
        assert_eq!(config.priority, Some(42));
        assert_eq!(config.max_age_ms, Some(100));
        assert_eq!(config.topic_overrides["/scan"].max_rate_hz, Some(20));
        assert!(BridgeConfigFile::parse("force_reliable = true\nforce_datagram = true").is_err());
        assert!(BridgeConfigFile::parse("reliability = \"sometimes\"").is_err());
        assert!(BridgeConfigFile::parse("unknown = 1").is_err());
        let publish = BridgeConfigFile::parse("publish_allowlist = [\"/status\"]").unwrap();
        assert!(publish.allows_publish("/status"));
        assert!(!publish.allows_publish("/cmd_vel"));
    }

    #[test]
    fn parses_service_and_action_commands_with_optional_epoch() {
        assert!(matches!(
            parse_args(["service", "list", "https://relay.example"]).unwrap(),
            Command::ServiceList { .. }
        ));
        assert!(matches!(
            parse_args([
                "service",
                "call",
                "https://relay.example",
                "/reset",
                "{}",
                "--lease-epoch",
                "9"
            ])
            .unwrap(),
            Command::ServiceCall {
                lease_epoch: Some(9),
                ..
            }
        ));
        assert!(matches!(
            parse_args([
                "action",
                "send_goal",
                "https://relay.example",
                "/spin",
                "{\"x\":1}"
            ])
            .unwrap(),
            Command::ActionSendGoal { .. }
        ));
    }

    #[test]
    fn parses_msg_paths_for_up_and_join() {
        let up = parse_args([
            "up",
            "https://relay.example",
            "--msg-path",
            "/one",
            "--msg-path",
            "/two",
        ])
        .unwrap();
        assert!(
            matches!(up, Command::Up { msg_paths, .. } if msg_paths == [PathBuf::from("/one"), PathBuf::from("/two")])
        );
        let join = parse_args(["join", "https://relay.example", "--msg-path", "/schemas"]).unwrap();
        assert!(
            matches!(join, Command::Join { msg_paths, .. } if msg_paths == [PathBuf::from("/schemas")])
        );
    }

    #[test]
    fn publish_commands_decode_cdr_and_base64_targets() {
        let target_hash = format!("RIHS01_{}", "a".repeat(64));
        let json = serde_json::json!({
            "kind": "publish",
            "topic": "/status",
            "type": "std_msgs/msg/String",
            "type_hash": target_hash,
            "payload_base64": "AQI="
        });
        let command = decode_command(
            serde_json::to_string(&json).unwrap().as_bytes(),
            ".ros/cmd/rank-1/operator",
        )
        .unwrap();
        assert_eq!(command.kind, CommandKind::Publish);
        assert_eq!(command.payload, [1, 2]);
        assert_eq!(command.publish.unwrap().topic, "/status");
        let malformed = serde_json::json!({
            "kind": "publish",
            "topic": "/bad\u{0000}topic",
            "type": "std_msgs/msg/String",
            "type_hash": format!("RIHS01_{}", "a".repeat(64)),
            "payload": [1]
        });
        assert!(
            decode_command(
                serde_json::to_string(&malformed).unwrap().as_bytes(),
                ".ros/cmd/rank-1/operator"
            )
            .is_err()
        );
    }

    #[test]
    fn bridge_marker_survives_rtps_padding() {
        let guid = rustdds::GUID::from_bytes([7; 16]);
        let mut payload = writer_guid_bytes(guid);
        payload.extend_from_slice(&[0, 0, 0]);
        assert_eq!(is_bridge_marker(&payload), Some(guid));
    }

    #[test]
    fn qos_override_is_enforced_by_proven_policy() {
        let config = BridgeConfigFile::parse(
            "max_rate_hz = 20\nmax_age_ms = 10\nforce_reliable = true\npriority = 42",
        )
        .unwrap();
        let qos = remote_topic_qos(Some("volatile"), Some("best_effort"), Some(16));
        let policy = track_policy("/scan", &qos, 2048, Some(&config));
        assert!(policy.reliable);
        assert_eq!(policy.max_rate_hz, 20);
        assert_eq!(policy.max_age_ms, 10);
        assert_eq!(policy.priority, 42);
        let static_config =
            BridgeConfigFile::parse("reliability = \"reliable\"\ndurability = \"transient_local\"")
                .unwrap();
        let overridden = qos_with_override(&qos, "/scan", Some(&static_config));
        assert!(matches!(
            overridden.reliability(),
            Some(rustdds::dds::qos::policy::Reliability::Reliable { .. })
        ));
        assert_eq!(
            overridden.durability(),
            Some(rustdds::dds::qos::policy::Durability::TransientLocal)
        );
    }

    #[test]
    fn action_result_response_round_trips_through_full_schema() {
        let codec = ActionResultCodec {
            result: CompiledSchema::new("demo/action/Test_Result", "uint8 value\n", "").unwrap(),
            full: CompiledSchema::new(
                "demo/action/Test_GetResult_Response",
                "int8 status\ndemo/action/Test_Result result\n",
                "demo/action/Test_Result\nuint8 value\n",
            )
            .unwrap(),
        };
        let payload = codec.result.encode("{\"value\":7}");
        let response = action_result_response(&payload, &codec, 4);
        assert_eq!(
            codec.full.decode(&response),
            "{\"status\":4,\"result\":{\"value\":7}}"
        );
    }
}
