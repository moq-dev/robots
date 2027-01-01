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

use std::time::{Instant, SystemTime, UNIX_EPOCH};
use url::Url;

mod cli;
pub mod rpc;
use rpc::{cli::*, dispatch::Dispatch, proxy::Proxies};

pub const HELP: &str = "moq-ros — ROS 2 over Media over QUIC

Usage: moq-ros [command]

Usage:
  moq-ros up <url> [--token <jwt>] [--config <moq-ros.toml>] [--msg-path <dir>]...
  moq-ros join <url> [--prefix <path>] [--config <moq-ros.toml>] [--msg-path <dir>]...
  moq-ros topic list [<url>] [--types] [--qos] [--json]
  moq-ros topic info [<url>] <topic> [--json]
  moq-ros topic echo [<url>] <topic> [--once] [--raw-cdr] [--pretty] [--json] [--max-delay <duration>] [--msg-path <dir>]... [--token <jwt>]
  moq-ros topic hz [<url>] <topic> [--window <count>] [--json]
  moq-ros topic pub [<url>] <topic> <type> <json> [--once] [--rate <hz>] [--lease] --command-path <path> [--msg-path <dir>]... [--token <jwt>]
  moq-ros graph [<url>] [--json] [--token <jwt>]
  moq-ros service list <url>
  moq-ros service call <url> <srv> [json] [--lease-epoch <u64>]
  moq-ros action list <url>
  moq-ros action send_goal <url> <act> <json> [--lease-epoch <u64>]
  moq-ros [--help | --version]

Commands:
  up          Publish the local ROS 2 graph to a MoQ relay on demand
  join        Lazily mount a remote ROS 2 graph into the local DDS domain
  topic list  List topics from a remote ROS graph
  topic info  Show topic type, QoS, track metadata, and JSON Schema
  topic echo  Decode remote ROS samples as JSON or raw CDR
  topic hz    Measure remote sample rate, frame size, and jitter
  topic pub   Publish a remote ROS sample, holding the robot's lease with --lease
  graph       Discover ROS broadcasts under a fleet prefix
  service     List or call remote ROS 2 Services without a ROS installation
  action      List or send a goal to remote ROS 2 Actions without a ROS installation

Options:
  --token     Bearer JWT used for the relay session. It is never logged.
  --prefix    Local ROS namespace for a joined graph (default: /)
  --config    Optional topic/QoS overrides. No config file is required.
  --msg-path  Additional ROS schema directory. May be repeated.
  --lease     Claim motion control while publishing, then release it. Required for
              /cmd_vel, and may preempt a lower-ranked operator.

Environment:
  MOQ_URL          Relay URL for topic and graph commands when <url> is omitted.
  MOQ_TOKEN        Relay JWT for topic and graph commands when --token is omitted.
  MOQ_OPERATOR_ID  Callback identity covered by the relay grant (default random).";

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RelayUrl(String);

impl RelayUrl {
    pub fn parse(value: &str) -> Result<Self, CliError> {
        let (scheme, rest) = value.split_once("://").ok_or(CliError::InvalidUrl)?;
        if !matches!(
            scheme,
            "http" | "https" | "quic" | "moq" | "moqt" | "tcp" | "tls"
        ) || rest.is_empty()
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

    fn allows_publish(&self, topic: &str, type_name: &str) -> bool {
        self.publish_topics.contains(topic)
            && !matches!(
                type_name,
                "geometry_msgs/msg/Twist" | "geometry_msgs/msg/TwistStamped"
            )
            && topic.rsplit('/').next() != Some("cmd_vel")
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

#[derive(Clone, Debug, PartialEq)]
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
    Remote(cli::Command),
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
            Self::UnknownArgument(value) if value.contains("--token=") => {
                f.write_str("invalid --token syntax")
            }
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
    if command == "topic" || command == "graph" {
        let rest = args.collect::<Vec<_>>();
        if rest.iter().any(|value| value == "--help") {
            return Ok(Command::Help);
        }
        return cli::parse(std::iter::once(command).chain(rest)).map(Command::Remote);
    }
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
                    rpc::service_track_path("", &service).map_err(session_error)?;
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
                    rpc::action_track_path("", &action).map_err(session_error)?;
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

/// Validate local bridge settings without opening a session. Use [`run`] for live commands.
pub fn execute(command: Command) -> Result<String, CliError> {
    match command {
        Command::Help => Ok(HELP.to_owned()),
        Command::Remote(_) => Err(CliError::Session(
            "remote command requires an async session".into(),
        )),
        Command::Version => Ok(format!("moq-ros {}", env!("CARGO_PKG_VERSION"))),
        Command::Up {
            url,
            token: _,
            config,
            msg_paths,
        } => {
            let config_file = config.map(BridgeConfigFile::read).transpose()?;
            let dds = DdsConfig::from_env()?;
            let schemas = load_schemas(&msg_paths)?;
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
            let schemas = load_schemas(&msg_paths)?;
            Ok(format!(
                "moq-ros join {} prefix={} domain={} schemas={} config={}",
                url.redacted(),
                prefix,
                dds.domain_id,
                schemas.len(),
                config_file.is_some()
            ))
        }
        Command::ServiceList { .. }
        | Command::ServiceCall { .. }
        | Command::ActionList { .. }
        | Command::ActionSendGoal { .. } => Err(CliError::Session(
            "RPC commands require a live session via moq_ros::run".into(),
        )),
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

/// Load the ambient ROS schemas with `msg_paths` layered on top.
///
/// Discovery is optional when no ROS installation is present, while an
/// explicitly set `AMENT_PREFIX_PATH` remains fail-closed.
fn load_schemas(msg_paths: &[PathBuf]) -> Result<SchemaCatalog, CliError> {
    let mut schemas = if std::env::var_os("AMENT_PREFIX_PATH").is_some() {
        SchemaCatalog::from_env()?
    } else {
        SchemaCatalog::new()
    };
    schemas.scan_prefixes(msg_paths.iter().filter(|path| !path.as_os_str().is_empty()))?;
    Ok(schemas)
}

fn load_runtime(
    config: Option<PathBuf>,
    msg_paths: &[PathBuf],
) -> Result<(DdsConfig, SchemaCatalog, Option<BridgeConfigFile>), CliError> {
    let config_file = config.map(BridgeConfigFile::read).transpose()?;
    let dds = DdsConfig::from_env()?;
    let schemas = load_schemas(msg_paths)?;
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
        Durability, PolicyOverride, Reliability, TransportOverride, policy, policy_with_override,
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
            transport: if value.force_datagram {
                TransportOverride::Datagram
            } else if value.force_reliable {
                TransportOverride::Reliable
            } else {
                TransportOverride::Inherit
            },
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

// The wire document is capped at 1 MiB. Keep the discovered set separate
// from the published subset so an oversized graph does not churn every tick.
fn fit_rpc_catalog(
    document: &mut CatalogDocument,
    schemas: &SchemaCatalog,
) -> Result<(), CliError> {
    use moq_ros_dds::CatalogError;
    let topic_types = document.types.len();
    let mut omitted_parameters = false;
    loop {
        let roots = document
            .services
            .iter()
            .flat_map(|s| [&s.request_type, &s.response_type])
            .chain(
                document
                    .actions
                    .iter()
                    .flat_map(|a| [&a.goal_type, &a.result_type, &a.feedback_type]),
            )
            .cloned()
            .collect::<Vec<_>>();
        document.types.truncate(topic_types);
        document
            .types
            .extend(schemas.catalog_rpc_types_for(&roots)?);
        match document.to_json_bytes() {
            Ok(_) => return Ok(()),
            Err(CatalogError::TooLarge | CatalogError::TooManyEntries) if !roots.is_empty() => {
                if !omitted_parameters {
                    omitted_parameters = true;
                    let before = document.services.len();
                    document
                        .services
                        .retain(|s| !s.request_type.starts_with("rcl_interfaces/srv/"));
                    if before != document.services.len() {
                        eprintln!("moq-ros: catalog full, omitting parameter services");
                        continue;
                    }
                }
                eprintln!(
                    "moq-ros: catalog full, withholding RPCs to preserve topics and commands"
                );
                document.services.clear();
                document.actions.clear();
            }
            Err(error) => return Err(session_error(error)),
        }
    }
}

fn merge_discovered_rpc_catalog(
    rtps: &rustdds::DomainParticipant,
    ignored: &BTreeSet<rustdds::GUID>,
    service_defs: &[moq_ros_dds::CatalogService],
    action_defs: &[moq_ros_dds::CatalogAction],
    services: &mut Vec<moq_ros_dds::CatalogService>,
    actions: &mut Vec<moq_ros_dds::CatalogAction>,
) {
    let publications = rtps.discovered_writers();
    // Exclude every bridge participant, even if SEDP arrived before its
    // transient-local marker sample. A joined server is never a native RPC.
    let bridges: BTreeSet<_> = publications
        .iter()
        .filter(|w| w.publication_topic_data.topic_name == BRIDGE_MARKER_DDS_TOPIC)
        .map(|w| w.publication_topic_data.key.prefix)
        .collect();
    let native = |guid: rustdds::GUID| !bridges.contains(&guid.prefix) && !ignored.contains(&guid);
    let readers = rtps
        .discovered_readers()
        .into_iter()
        .filter(|r| native(r.subscription_topic_data.key()))
        .map(|r| {
            let d = r.subscription_topic_data;
            (d.topic_name().clone(), d.type_name().clone())
        })
        .collect::<BTreeMap<_, _>>();
    let writers = publications
        .into_iter()
        .filter(|w| native(w.publication_topic_data.key))
        .map(|w| {
            let d = w.publication_topic_data;
            (d.topic_name, d.type_name)
        })
        .collect::<BTreeMap<_, _>>();
    services.clear();
    actions.clear();
    for (topic, ty) in &readers {
        if let Some(endpoint) = action_endpoint(topic, ty, "") {
            let name = endpoint.name;
            let base = format!("{name}/_action");
            if endpoint.kind != moq_ros_dds::ActionEndpointKind::SendGoal
                || !["send_goal", "get_result", "cancel_goal"].iter().all(|op| {
                    readers.contains_key(&format!("rq{base}/{op}Request"))
                        && writers.contains_key(&format!("rr{base}/{op}Reply"))
                })
                || !writers.contains_key(&format!("rt{base}/feedback"))
                || !writers.contains_key(&format!("rt{base}/status"))
            {
                continue;
            }
            if let Some(action_type) = ros_action_type_name(ty)
                && let Some(action) = action_defs
                    .iter()
                    .find(|a| a.goal_type.strip_suffix("_Goal") == Some(action_type.as_str()))
            {
                actions.push(moq_ros_dds::CatalogAction {
                    name,
                    ..action.clone()
                });
            }
            continue;
        }
        if let Some(endpoint) = service_endpoint(topic, ty, "")
            && endpoint.kind == moq_ros_dds::ServiceEndpointKind::Request
            && let Some(service_type) = ros_service_type_name(ty)
            && writers
                .get(&format!("rr{}Reply", endpoint.name))
                .and_then(|t| ros_service_type_name(t))
                .as_ref()
                == Some(&service_type)
            && let Some(service) = service_defs
                .iter()
                .find(|s| s.request_type.strip_suffix("_Request") == Some(service_type.as_str()))
        {
            services.push(moq_ros_dds::CatalogService {
                name: endpoint.name,
                ..service.clone()
            });
        }
    }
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

/// A marker sample is a CDR frame holding the 16 GUID bytes.
fn writer_guid_bytes(guid: rustdds::GUID) -> Vec<u8> {
    let mut frame = vec![0, 1, 0, 0];
    frame.extend_from_slice(&guid.to_bytes());
    frame
}

fn is_bridge_marker(value: &[u8]) -> Option<rustdds::GUID> {
    let bytes = value.get(4..20)?;
    let mut guid = [0u8; 16];
    guid.copy_from_slice(bytes);
    Some(rustdds::GUID::from_bytes(guid))
}

/// Publish each value as its own group rather than as deltas.
///
/// A reader joins at the latest group and replays it from the start. With
/// deltas that first yields superseded values, such as the empty startup catalog
/// or a lease grant that was since released, and nothing marks where they end.
fn snapshot_producer(
    track: moq_net::track::Producer,
) -> moq_json::snapshot::Producer<serde_json::Value> {
    moq_json::snapshot::Producer::new(
        track,
        moq_json::snapshot::Config::default().with_deltas(false),
    )
}

fn publish_lease_snapshot(
    producer: &mut moq_json::snapshot::Producer<serde_json::Value>,
    clock: &mut MonotonicTimestamp,
    lease: moq_ros_dds::LeaseSnapshot,
) -> Result<(), CliError> {
    producer
        .update(
            &serde_json::to_value(rpc_lease_snapshot(lease)).map_err(session_error)?,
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

fn rpc_transport(
    origin: moq_net::origin::Producer,
    consumer: moq_net::origin::Consumer,
) -> Result<rpc::MoqSocketTransport, CliError> {
    // Unconfigured clients have no shared identity. A fixed default would
    // let unrelated CLI processes contend for the same callback namespace.
    let operator = match std::env::var("MOQ_OPERATOR_ID") {
        Ok(id) => id,
        Err(std::env::VarError::NotPresent) => {
            let mut id = [0; 16];
            getrandom::fill(&mut id).map_err(session_error)?;
            format!("cli-{:032x}", u128::from_be_bytes(id))
        }
        Err(error) => return Err(session_error(error)),
    };
    rpc::MoqSocketTransport::new(origin, consumer, &operator).map_err(session_error)
}

fn rpc_lease_snapshot(lease: moq_ros_dds::LeaseSnapshot) -> rpc::LeaseSnapshot {
    rpc::LeaseSnapshot {
        broadcast_identity: broadcast_identity(),
        lease_epoch: lease.lease_epoch,
        owner: lease.owner,
        rank: lease.rank,
        estop_rank: lease.estop_rank,
        changed_at: lease.changed_at,
        ttl_ms: lease.ttl_ms,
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

fn parse_rpc_lease(value: serde_json::Value) -> Result<rpc::LeaseSnapshot, CliError> {
    let lease: rpc::LeaseSnapshot = serde_json::from_value(value).map_err(session_error)?;
    rpc::CausalFence::new(&lease.broadcast_identity, lease.lease_epoch).map_err(session_error)?;
    Ok(lease)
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
    let mut reported = false;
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
                        // One publisher's unsupported encoding must not silence the rest.
                        if let Err(error) = writer.write(frame.payload.to_vec(), None)
                            && !std::mem::replace(&mut reported, true)
                        {
                            eprintln!("moq-ros: dropping samples on {dds_name}: {error}");
                        }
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
    let mut next_datagram_lookup = Instant::now();
    loop {
        if broadcast.is_closed() {
            return;
        }
        if Instant::now() < next_datagram_lookup {
            tokio::time::sleep(next_datagram_lookup.saturating_duration_since(Instant::now()))
                .await;
        }
        let mut datagrams = match broadcast.datagrams("cmd_vel") {
            Ok(datagrams) => datagrams,
            Err(moq_net::Error::Stream(moq_net::StreamError::NotFound)) => {
                next_datagram_lookup = Instant::now() + std::time::Duration::from_secs(1);
                continue;
            }
            Err(_) => {
                next_datagram_lookup = Instant::now() + std::time::Duration::from_millis(20);
                continue;
            }
        };
        next_datagram_lookup = Instant::now();
        loop {
            let datagram = match datagrams.recv().await {
                Ok(Some(datagram)) => datagram,
                Ok(None) => break,
                Err(moq_net::Error::Stream(moq_net::StreamError::NotFound)) => {
                    next_datagram_lookup = Instant::now() + std::time::Duration::from_secs(1);
                    break;
                }
                Err(moq_net::Error::Stream(moq_net::StreamError::Unroutable)) | Err(_) => {
                    next_datagram_lookup = Instant::now() + std::time::Duration::from_millis(20);
                    break;
                }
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
    let subscriber_origin = moq_tokio::origin::spawn();
    let remote_consumer = subscriber_origin.consume();
    let mut client = moq_tokio::connect::Config::default()
        .init(Default::default())
        .map_err(session_error)?;
    if let Some(credentials) = token_credentials(token)? {
        client = client.with_credentials(credentials);
    }
    let connection = client
        .with_publisher(origin.consume().with_hidden(true))
        .with_subscriber(subscriber_origin)
        .connect(Url::parse(url.as_str()).map_err(session_error)?)
        .await
        .map_err(session_error)?;
    let route = origin
        .route(
            moq_ros_dds::ros_bridge::broadcast_path(b""),
            moq_net::origin::RouteOptions::hidden(),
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
    // A route is not visible to subscribers until its announcement has been
    // published.  Keep this beside track creation so `ros/catalog` and
    // `ros/lease` are reachable as soon as the up session connects.
    route.announce().map_err(session_error)?;
    let mut catalog_clock = MonotonicTimestamp::default();
    let mut lease_clock = MonotonicTimestamp::default();
    let mut catalog = snapshot_producer(catalog_track);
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
    let marker_writer = Arc::new(std::sync::Mutex::new(marker_writer));
    let dispatch = Dispatch::new(marker_writer.clone());
    let mut qos_profiles = BTreeSet::<String>::new();
    let mut command_bridge = LiveCommandBridge::new(BridgeConfig::default());
    let mut lease_producer = snapshot_producer(lease_track);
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

    let rpc_gate = rpc::FenceGate::new(rpc_lease_snapshot(command_bridge.lease()));
    let handler = dispatch.handler(rtps.clone(), rpc_gate.clone());
    let mut rpc_server = rpc::RpcServer::new(
        origin.clone(),
        remote_consumer.clone(),
        rpc_gate.clone(),
        handler,
    )
    .map_err(session_error)?;
    println!(
        "moq-ros up connected {} domain={} schemas={}",
        url.redacted(),
        dds.domain_id,
        schemas.len()
    );

    let (command_tx, mut command_rx) = tokio::sync::mpsc::channel(64);
    let (command_done_tx, mut command_done_rx) = tokio::sync::mpsc::channel(64);
    let mut announcements = remote_consumer
        .scope(".ros/cmd", &moq_net::Prefixes::all())
        .map_err(session_error)?
        .announced();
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
                | moq_net::announce::Event::Absent(announce) => {
                    format!(".ros/cmd/{}", announce.prefix)
                }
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
            let result = match rpc_gate.transition(|| {
                let result = command_bridge.apply(&command, now_millis());
                (result, rpc_lease_snapshot(command_bridge.lease()))
            }) {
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
                // An operator picks the encoding, so a bad one must not end the bridge.
                if let Err(error) = writer.write(command.payload.clone(), None) {
                    eprintln!("moq-ros: dropping cmd_vel: {error}");
                }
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
                            .lock()
                            .map_err(session_error)?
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
        let timeout = rpc_gate.transition(|| {
            let timeout = command_bridge.tick(now_millis());
            (timeout, rpc_lease_snapshot(command_bridge.lease()))
        });
        if timeout.accepted {
            if timeout.emitted_zero_twist
                && let Some(writer) = cmd_writer.as_mut()
            {
                writer
                    .write(moq_ros_dds::zero_twist_payload(), None)
                    .map_err(session_error)?;
            }
            let timeout_state = timeout.state.clone();
            publish_lease_snapshot(&mut lease_producer, &mut lease_clock, timeout_state)?;
        }

        for discovered in rtps.discovered_topics() {
            if discovered.topic_name() == BRIDGE_MARKER_DDS_TOPIC
                || action_endpoint(discovered.topic_name(), discovered.type_name(), "").is_some()
            {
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
                type_hash: schema.type_hash.clone(),
                qos_profile: profile,
                publishable: config_file
                    .as_ref()
                    .is_some_and(|file| file.allows_publish(&remote_name, &type_name)),
                type_name,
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
            &ignored_bridge_writers,
            &service_defs,
            &action_defs,
            &mut catalog_services,
            &mut catalog_actions,
        );
        catalog_dirty |=
            previous_services != catalog_services || previous_actions != catalog_actions;
        if catalog_dirty {
            let topic_types = schemas
                .catalog_types_for(catalog_topics.iter().map(|topic| topic.type_name.as_str()))?;
            let mut document = CatalogDocument {
                version: 1,
                types: topic_types,
                topics: catalog_topics.clone(),
                services: catalog_services.clone(),
                actions: catalog_actions.clone(),
                cameras: Vec::new(),
                qos_profiles: qos_profiles.iter().cloned().collect(),
            };
            fit_rpc_catalog(&mut document, &schemas)?;
            let paths = dispatch.replace(
                &document.services,
                &document.actions,
                &document.topics,
                &document.types,
            )?;
            rpc_server.update(paths).map_err(session_error)?;
            let catalog_document = serde_json::to_value(document).map_err(session_error)?;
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
            let subscriber_origin = moq_tokio::origin::spawn();
            let consumer = subscriber_origin.consume();
            let client = moq_tokio::connect::Config::default()
                .init(Default::default())
                .map_err(session_error)?;
            let connection = client
                .with_publisher(origin.consume().with_hidden(true))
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
            let transport = rpc_transport(origin.clone(), consumer.clone())?;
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
            let mut proxies = Proxies::new(rtps.clone(), transport, prefix.clone(), marker.clone());
            let initial = lease_reader
                .next()
                .await
                .map_err(session_error)?
                .ok_or_else(|| session_error("ros/lease ended before a snapshot"))?;
            proxies.lease(parse_rpc_lease(initial.value)?)?;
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
                        proxies.update(&remote)?;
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
                        proxies.lease(lease)?;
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
        Command::Remote(command) => cli::run(command).await,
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
        assert!(publish.allows_publish("/status", "std_msgs/msg/Bool"));
        assert!(!publish.allows_publish("/status", "geometry_msgs/msg/Twist"));
        assert!(!publish.allows_publish("/cmd_vel", "std_msgs/msg/Bool"));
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
}
