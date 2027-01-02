//! Command-line surface for the zero-config ROS bridge.

#[cfg(test)]
use base64::Engine;
use bytes::Bytes;
pub mod media;
use moq_mux::catalog::Stream as _;
#[cfg(test)]
use moq_ros_dds::LocatorKind;
use moq_ros_dds::{
    BridgeConfig, CatalogClock, CatalogDocument, CatalogTopic, CmdVelFrame, CommandKind,
    CommandMessage, DdsConfig, LiveCommandBridge, MAX_CATALOG_BYTES, RawCdrAdapter, SchemaCatalog,
    dds_topic_name, dds_type_name, ros_action_type_name, ros_service_type_name, ros_topic_name,
    ros_type_name,
};
use moq_ros_dds::{DiscoveryMonitor, DiscoveryObservation, EndpointLocator};
use moq_ros_dds::{action_endpoint, service_endpoint};

use moq_ros_rattle::ros_bridge::prefix_matches;
use moq_ros_rattle::ros_catalog::decode_lease;
use rustdds::RTPSEntity;
use rustdds::dds::qos::HasQoSPolicy;
use rustdds::dds::statusevents::{DataWriterStatus, StatusEvented};
use serde::{Deserialize, Serialize};
use speedy::Writable as _;
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Instant, SystemTime, UNIX_EPOCH};
use url::Url;

#[derive(Clone, Debug, Default, Deserialize, Eq, PartialEq, Serialize)]
struct RosMediaMetadata {
    frame_id: String,
}

#[derive(Clone, Debug, Default, Deserialize, Eq, PartialEq, Serialize)]
struct RosCatalogExt {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    ros: Option<RosMediaMetadata>,
}

const VIDEO_TYPE: &str = "foxglove_msgs/msg/CompressedVideo";
const VIDEO_MSG: &str =
    "builtin_interfaces/Time timestamp\nstring frame_id\nuint8[] data\nstring format\n";
const VIDEO_REFS: &str = "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec\n";

type MediaCatalog = moq_mux::catalog::Producer<RosCatalogExt>;
type MediaCatalogs = moq_mux::catalog::Consumer<RosCatalogExt>;

mod bag;
mod cli;
mod foxglove;
mod graph;
pub use graph::Rmw;
mod mcp;
mod media_writer;
mod motion;
mod relay;
mod retained;
pub mod rpc;
#[cfg(test)]
#[path = "../tests/common/dds.rs"]
pub(crate) mod test_dds;
mod topic_forward;
use media_writer::MediaWriter;
use rpc::{cli::*, dispatch::Dispatch, proxy::Proxies};

pub const HELP: &str = "moq-ros — ROS 2 over Media over QUIC

Usage: moq-ros [command]

Usage:
  moq-ros dump <url> --from -60s [--to now] --out <file.mcap> [--scratch-dir <dir>] [--zstd]
  moq-ros record <url> --store <store-url> [--retention <duration>]
  moq-ros replay <store-url> [--url <url>]
  moq-ros export mcap <store-url> --out <file.mcap> [--scratch-dir <dir>] [--zstd]
  moq-ros up <url> [--rmw auto|dds|zenoh] [--ring <duration> [--ring-bytes 256MiB]] [--token <jwt>] [--camera <name>:<device>]... [--config <moq-ros.toml>] [--msg-path <dir>]...
  moq-ros join <url> [--rmw auto|dds|zenoh] [--prefix <path>] [--decode-image] [--rendition <name>] [--config <moq-ros.toml>] [--msg-path <dir>]...
  moq-ros topic list [<url>] [--types] [--qos] [--json]
  moq-ros topic info [<url>] <topic> [--json]
  moq-ros topic echo [<url>] <topic> [--once] [--raw-cdr] [--pretty] [--json] [--max-delay <duration>] [--msg-path <dir>]... [--token <jwt>]
  moq-ros topic hz [<url>] <topic> [--window <count>] [--json]
  moq-ros topic pub [<url>] <topic> <type> <json> [--once] [--rate <hz>] [--lease] [--command-path <path>] [--msg-path <dir>]... [--token <jwt>]
  moq-ros mcp <url> [--fleet] [--listen 127.0.0.1:8766] [--allow-origin <origin>]... [--allow-write] [--allow-teleop (--command-path <path> | --command-suffix <rank-n/operator>)] [--token <jwt>]
  moq-ros foxglove <url> [--listen 127.0.0.1:8765] [--allow-origin <origin>]... [--allow-write] [--allow-teleop --command-path <path>] [--allow-remote-write] [--max-delay <duration>] [--token <jwt>]
  moq-ros graph [<url>] [--json] [--token <jwt>]
  moq-ros service list <url>
  moq-ros service call <url> <srv> [json] [--lease-epoch <u64>]
  moq-ros action list <url>
  moq-ros action send_goal <url> <act> <json> [--lease-epoch <u64>]
  moq-ros [--help | --version]

Commands:
  up          Publish the local ROS 2 graph to a MoQ relay on demand
  join        Lazily mount a remote ROS 2 graph into the local ROS domain
  topic list  List topics from a remote ROS graph
  topic info  Show topic type, QoS, track metadata, and JSON Schema
  topic echo  Decode remote ROS samples as JSON or raw CDR
  topic hz    Measure remote sample rate, frame size, and jitter
  topic pub   Publish to an allowlisted topic or drive /cmd_vel with --lease --command-path
  mcp         Serve MCP over stdio or loopback Streamable HTTP (read-only by default)
  foxglove    Serve Foxglove Studio and Lichtblick over WebSocket (read-only by default)
  graph       Discover ROS broadcasts under a fleet prefix
  service     List or call remote ROS 2 Services without a ROS installation
  action      List or send a goal to remote ROS 2 Actions without a ROS installation

Options:
  --rmw       Local ROS middleware (auto uses Zenoh on localhost:7447, else DDS)
  --token     Bearer JWT used for the relay session. It is never logged.
  --prefix    Local ROS namespace for a joined graph (default: /)
  --decode-image  Decode camera tracks and republish raw sensor_msgs/Image.
  --rendition Smaller camera rendition to join, such as sd or hd (default: full
              resolution). Cameras that publish a single size ignore it.
  --scratch-dir  Temporary dump/export runs (default: beside --out). Allow up to
              twice the uncompressed run size for multi-pass merges.
  --ring      Keep primary camera tracks active. Live dumps skip scaled tracks.
  --camera    Direct camera in the form <name>:<device>. May be repeated.
  --config    Optional topic/QoS overrides. No config file is required.
  --msg-path  Additional ROS schema directory. May be repeated.
  --max-delay For Foxglove writes, expire unsent ordinary topic messages after
              this time from receipt (default 5s, positive ms, s or m).
              For topic echo, limit how far samples can lag behind live.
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
    /// Explicit allowlist for fenced `.ros/pub` writes.
    /// An empty set is deny-by-default.
    #[serde(default, alias = "publish_allowlist")]
    pub publish_topics: BTreeSet<String>,
}

#[derive(Clone, Debug, Default, Deserialize, Eq, PartialEq, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct TopicOverride {
    /// Select the raw CDR track for --ring independently of camera demand.
    pub ring: Option<bool>,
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
                .any(|prefix| prefix_matches(topic.as_bytes(), prefix.as_bytes()));
        let excluded = self
            .exclude_prefixes
            .iter()
            .any(|prefix| prefix_matches(topic.as_bytes(), prefix.as_bytes()));
        included && !excluded
    }

    fn allows_publish(&self, topic: &str, type_name: &str) -> bool {
        self.publish_topics.contains(topic) && !motion_topic(topic, type_name)
    }
}

fn motion_topic(name: &str, ty: &str) -> bool {
    matches!(
        ty,
        "geometry_msgs/msg/Twist" | "geometry_msgs/msg/TwistStamped"
    ) || name.trim_end_matches('/').ends_with("/cmd_vel")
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
            ring: None,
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
            .filter(|(prefix, _)| prefix_matches(topic.as_bytes(), prefix.as_bytes()))
            .max_by_key(|(prefix, _)| prefix.len())
            .map(|(_, value)| value)
        {
            value.ring = specific.ring;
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
    Bag(bag::Command),
    Up {
        rmw: Rmw,
        ring: Option<bag::Ring>,
        url: RelayUrl,
        token: Option<String>,
        config: Option<PathBuf>,
        msg_paths: Vec<PathBuf>,
        cameras: Vec<media::CameraSpec>,
    },
    Join {
        rmw: Rmw,
        url: RelayUrl,
        prefix: String,
        decode_image: bool,
        /// A scaled camera rendition, or `None` for full resolution.
        rendition: Option<String>,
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
    UnsupportedMedia(String),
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
            Self::UnsupportedMedia(message) => f.write_str(message),
            Self::Dds(error) => error.fmt(f),
            Self::Schema(error) => error.fmt(f),
            Self::Bridge(error) => error.fmt(f),
        }
    }
}
impl std::error::Error for CliError {}
impl From<moq_json::Error> for CliError {
    fn from(error: moq_json::Error) -> Self {
        session_error(error)
    }
}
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
impl From<media::MediaError> for CliError {
    fn from(value: media::MediaError) -> Self {
        match value {
            media::MediaError::Unsupported(message) => Self::UnsupportedMedia(message),
            value => Self::Session(value.to_string()),
        }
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
    if matches!(command.as_str(), "topic" | "graph" | "foxglove" | "mcp") {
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
        "dump" | "record" | "replay" | "export" => bag::parse(&command, args).map(Command::Bag),
        "up" => {
            let mut rmw = Rmw::Auto;
            let mut ring = None;
            let mut ring_bytes = None;
            let url = RelayUrl::parse(&args.next().ok_or(CliError::MissingValue("<url>"))?)?;
            let mut token = None;
            let mut config = None;
            let mut msg_paths = Vec::new();
            let mut cameras = Vec::new();
            while let Some(arg) = args.next() {
                match arg.as_str() {
                    "--rmw" => {
                        rmw = args
                            .next()
                            .ok_or(CliError::MissingValue("--rmw"))?
                            .parse()?
                    }
                    "--ring" => ring = Some(args.next().ok_or(CliError::MissingValue("--ring"))?),
                    "--ring-bytes" => {
                        ring_bytes =
                            Some(args.next().ok_or(CliError::MissingValue("--ring-bytes"))?)
                    }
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
                    "--camera" => cameras.push(
                        args.next()
                            .ok_or(CliError::MissingValue("--camera"))?
                            .parse()?,
                    ),
                    _ => return Err(CliError::UnknownArgument(arg)),
                }
            }
            Ok(Command::Up {
                rmw,
                ring: bag::Ring::parse(ring, ring_bytes)?,
                url,
                token,
                config,
                msg_paths,
                cameras,
            })
        }
        "join" => {
            let mut rmw = Rmw::Auto;
            let url = RelayUrl::parse(&args.next().ok_or(CliError::MissingValue("<url>"))?)?;
            let mut prefix = "/".to_owned();
            let mut decode_image = false;
            let mut rendition = None;
            let mut config = None;
            let mut msg_paths = Vec::new();
            while let Some(arg) = args.next() {
                match arg.as_str() {
                    "--rmw" => {
                        rmw = args
                            .next()
                            .ok_or(CliError::MissingValue("--rmw"))?
                            .parse()?
                    }
                    "--prefix" => prefix = args.next().ok_or(CliError::MissingValue("--prefix"))?,
                    "--decode-image" => decode_image = true,
                    "--rendition" => {
                        rendition = Some(args.next().ok_or(CliError::MissingValue("--rendition"))?)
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
            if !prefix.starts_with('/') || prefix.contains("..") {
                return Err(CliError::UnknownArgument("invalid --prefix".into()));
            }
            // A rendition names one track segment, and a leading dash is the next option.
            if rendition
                .as_deref()
                .is_some_and(|name| name.is_empty() || name.starts_with('-') || name.contains('/'))
            {
                return Err(CliError::UnknownArgument("invalid --rendition".into()));
            }
            Ok(Command::Join {
                rmw,
                url,
                prefix,
                decode_image,
                rendition,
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
        Command::Remote(_) | Command::Bag(_) => Err(CliError::Session(
            "remote command requires an async session".into(),
        )),
        Command::Version => Ok(format!("moq-ros {}", env!("CARGO_PKG_VERSION"))),
        Command::Up {
            rmw: _,
            ring: _,
            url,
            token: _,
            config,
            msg_paths,
            cameras,
        } => {
            let config_file = config.map(BridgeConfigFile::read).transpose()?;
            let dds = DdsConfig::from_env()?;
            let schemas = load_schemas(&msg_paths)?;
            Ok(format!(
                "moq-ros up {} domain={} schemas={} config={} cameras={}",
                url.redacted(),
                dds.domain_id,
                schemas.len(),
                config_file.is_some(),
                cameras.len()
            ))
        }
        Command::Join {
            rmw: _,
            url,
            prefix,
            decode_image: _,
            rendition: _,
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

fn bridge_millis(clock: &moq_mux::Clock) -> u64 {
    clock.now().value() / 1_000
}

#[derive(Debug, Default)]
struct MonotonicTimestamp {
    last: Option<u64>,
    clock: Option<moq_mux::Clock>,
}

impl MonotonicTimestamp {
    fn with_clock(clock: moq_mux::Clock) -> Self {
        Self {
            last: None,
            clock: Some(clock),
        }
    }

    fn now(&self) -> Result<u64, CliError> {
        self.clock.as_ref().map_or_else(
            || now_micros().map(|value| value.value()),
            |clock| Ok(clock.now().value()),
        )
    }

    fn next(&mut self) -> Result<moq_net::Timestamp, CliError> {
        let now = self.now()?;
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

/// Whether a media broadcast or track is simply gone. `up` retires a track once
/// nobody watches, while a relay may still list it to the next viewer.
fn clean_media_route_error(error: &moq_net::Error) -> bool {
    matches!(
        error,
        moq_net::Error::Dropped
            | moq_net::Error::Stream(
                moq_net::StreamError::Unroutable | moq_net::StreamError::NotFound
            )
    )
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

fn ensure_join_media_schemas(schemas: &mut SchemaCatalog) -> Result<(), CliError> {
    const BUILTINS: [(&str, &str); 2] = [
        ("builtin_interfaces/msg/Time", "int32 sec\nuint32 nanosec"),
        (
            "std_msgs/msg/Header",
            "builtin_interfaces/Time stamp\nstring frame_id",
        ),
    ];
    const MEDIA: [(&str, &str); 3] = [
        (VIDEO_TYPE, VIDEO_MSG),
        (
            "foxglove_msgs/msg/CompressedAudio",
            "builtin_interfaces/Time timestamp\nuint8[] data\nstring format",
        ),
        (
            "sensor_msgs/msg/Image",
            "std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\nuint8 is_bigendian\nuint32 step\nuint8[] data",
        ),
    ];
    for (type_name, definition) in BUILTINS.into_iter().chain(MEDIA) {
        if schemas.get(type_name).is_none() {
            schemas.insert_msg(type_name, definition)?;
        }
    }
    Ok(())
}

fn topic_track_name(topic: &str) -> String {
    let path = moq_ros_dds::ros_bridge::track_path(b"", topic.as_bytes());
    path.strip_prefix("ros/")
        .unwrap_or(path.as_str())
        .to_owned()
}

/// Create the raw track for one discovered topic.
///
/// Raw topics hold no bandwidth reservation: track priority orders them against
/// media, and a reservation would raise the uplink probe target with no viewers.
fn create_topic_track(
    broadcast: &moq_net::broadcast::Producer,
    topic: &str,
    policy: &moq_ros_dds::ros_bridge::TrackPolicy,
    info: moq_net::track::Info,
) -> Result<moq_net::track::Producer, CliError> {
    broadcast
        .create_track(
            topic_track_name(topic),
            info.with_priority(policy.priority.min(i8::MAX as u8) as i8)
                .with_max_age(if policy.max_age_ms == 0 {
                    None
                } else {
                    Some(std::time::Duration::from_millis(policy.max_age_ms))
                }),
        )
        .ok_or_else(|| CliError::Session("DDS topic track already exists".into()))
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
/// Upper bound on concurrent `.ros/cmd/**` operator routes in `up`.
const MAX_COMMAND_PATHS: usize = 256;
/// Bounded wait for a reliable final release or E-stop to drain after a
/// `.ros/cmd/**` route withdraws, so dead clients without FIN don't leak tasks.
const COMMAND_DRAIN_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(2);

/// The catalog `up` publishes before it has discovered any DDS endpoint.
fn initial_catalog(
    clock: Option<CatalogClock>,
    cameras: Vec<moq_ros_dds::CatalogCamera>,
) -> CatalogDocument {
    CatalogDocument {
        version: 1,
        clock,
        types: Vec::new(),
        topics: Vec::new(),
        services: Vec::new(),
        actions: Vec::new(),
        cameras,
        audio: Vec::new(),
        qos_profiles: Vec::new(),
    }
}

/// The wall mapping of the bridge clock, or `None` when the host's wall clock
/// was unset at startup.
fn catalog_clock_origin(clock: &moq_mux::Clock) -> Result<Option<CatalogClock>, CliError> {
    let Some(mapping) = clock.wall() else {
        return Ok(None);
    };
    let zero = mapping
        .wall_clock(moq_net::Timestamp::from_micros(0).map_err(session_error)?)
        .map_err(session_error)?;
    let unix = zero.saturating_duration_since(kio::clock::Wall::UNIX_EPOCH);
    Ok(Some(CatalogClock {
        unix_origin_us: unix.as_micros().try_into().map_err(session_error)?,
    }))
}

fn publish_catalog(
    producer: &mut moq_json::snapshot::Producer<serde_json::Value>,
    clock: &mut MonotonicTimestamp,
    document: &CatalogDocument,
) -> Result<(), CliError> {
    let bytes = document.to_json_bytes().map_err(session_error)?;
    producer
        .update(
            &serde_json::from_slice(&bytes).map_err(session_error)?,
            clock.next()?,
        )
        .map(|_| ())
        .map_err(session_error)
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

fn qos_profile(qos: &rustdds::QosPolicies, snapshot_len: usize) -> String {
    let reliability = match qos.reliability() {
        Some(rustdds::dds::qos::policy::Reliability::Reliable { .. }) => "reliable",
        _ => "best_effort",
    };
    let durability = match qos.durability() {
        Some(rustdds::dds::qos::policy::Durability::TransientLocal) => "transient_local",
        _ => "volatile",
    };
    format!(
        "{reliability}|{durability}|{}",
        retained_limit(qos).max(snapshot_len)
    )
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

struct LiveTopicHandle {
    refresh: Arc<tokio::sync::Notify>,
    retired: Arc<AtomicBool>,
    /// When the last other node using it left.
    departed: Option<std::time::Instant>,
}

/// Make room for the `active` topics, out of `limit`, by retiring those that no
/// other node uses any more, the ones that left first going first. The rest stay
/// listed: their history is still readable, and a node that returns continues
/// its track. A retired topic stays listed until its own task next runs.
fn retire_departed(
    topics: &mut BTreeMap<String, LiveTopicHandle>,
    active: &BTreeSet<String>,
    now: std::time::Instant,
    limit: usize,
) {
    let mut departed = Vec::new();
    for (name, topic) in topics.iter_mut() {
        if active.contains(name) {
            topic.departed = None;
        } else {
            departed.push((*topic.departed.get_or_insert(now), topic));
        }
    }
    let excess = (active.len() + departed.len()).saturating_sub(limit);
    departed.sort_by_key(|(since, _)| *since);
    for (_, topic) in departed.into_iter().take(excess) {
        topic.retired.store(true, Ordering::Release);
        topic.refresh.notify_one();
    }
}

struct LiveTopic {
    demand: moq_net::track::Demand,
    // Lifecycle follows the last delivered edges. A fresh snapshot can disagree
    // with a watch that coalesced a departure and return between polls.
    raw_wanted: bool,
    refresh: Arc<tokio::sync::Notify>,
    retired: Arc<AtomicBool>,
    ringed: bool,
    topic: graph::Topic,
    track: moq_net::track::Producer,
    reader: Option<graph::Reader>,
    timestamp: MonotonicTimestamp,
    retained: retained::Retained,
    last_emit_micros: Option<u64>,
    max_rate_hz: u64,
    media: Option<MediaIngress>,
}

impl LiveTopic {
    // One outstanding future per discovered topic. FuturesUnordered only polls
    // the readers and demand watches that woke, including the initial demand.
    async fn ready(mut self) -> Result<(Self, Option<graph::Sample>), CliError> {
        if self.retired.load(Ordering::Acquire) {
            return Ok((self, None));
        }
        let sample = tokio::select! {
            biased;
            change = self.demand.wanted_changed() => {
                self.raw_wanted = change.map_err(session_error)?;
                None
            }
            _ = self.refresh.notified() => None,
            sample = async {
                let Some(reader) = &mut self.reader else { return std::future::pending().await };
                reader.next_sample().await
            } => Some(sample?),
        };
        Ok((self, sample))
    }

    fn forward(
        &mut self,
        graph: &graph::Graph,
        discovery: &mut graph::Discovery,
        mut sample: Option<graph::Sample>,
        budget: Option<&bag::Budget>,
        retained_bytes: &mut u64,
        catalog_entry: Option<&mut CatalogTopic>,
    ) -> Result<bool, CliError> {
        use futures_util::FutureExt;
        let mut catalog_dirty = false;
        let transient_local = self.topic.qos.durability()
            == Some(rustdds::dds::qos::policy::Durability::TransientLocal);
        let raw_wanted = (self.ringed && budget.is_some()) || self.raw_wanted;
        let demand = self
            .media
            .as_ref()
            .map_or(MediaDemand::Idle, |media| media.queue.take_demand());
        let media_wanted = demand != MediaDemand::Idle;
        if demand == MediaDemand::Starting
            && let Some(media) = self.media.as_ref()
        {
            // A latched sample is already consumed from DDS, so replay it
            // for a viewer that arrived after it was published.
            for payload in self.retained.samples() {
                media.send(payload);
            }
        }
        if !raw_wanted && !media_wanted && !transient_local {
            self.reader = None;
            return Ok(false);
        }
        if self.reader.is_none() {
            self.reader = Some(graph.subscribe(&self.topic)?);
        }
        let reader = self
            .reader
            .as_mut()
            .ok_or_else(|| session_error("missing local reader"))?;
        if transient_local {
            let writers = graph.writers(&self.topic);
            if sample.is_none() {
                reader.history(&writers)?;
            }
            self.retained.prune(&writers, retained_bytes);
        }
        let mut changed = false;
        // Bound the drain even if a publisher continuously fills the queue.
        for _ in 0..MAX_RETAINED_FRAMES {
            let next = match sample.take() {
                Some(first) => first,
                None if transient_local => match reader.next_sample().now_or_never() {
                    Some(sample) => sample?,
                    None => break,
                },
                None => break,
            };
            let (writer_guid, sequence, sample_payload) = next;
            if discovery.ignored(writer_guid)? {
                continue;
            }
            if transient_local && self.retained.contains(&writer_guid, sequence) {
                continue;
            }
            if media_wanted && let Some(media) = self.media.as_ref() {
                media.send(&sample_payload);
            }
            if !raw_wanted && !transient_local {
                continue;
            }
            let prepare = |bytes| budget.map_or(Ok(()), |budget| budget.prepare(bytes));
            let warn = |error: CliError| {
                static WARN: std::sync::Once = std::sync::Once::new();
                WARN.call_once(|| {
                    eprintln!(
                        "moq-ros: dropping CDR sample on {}: {error}",
                        self.topic.name
                    )
                });
            };
            let payload = Bytes::from(sample_payload);
            if transient_local {
                match self.retained.insert(
                    retained_bytes,
                    writer_guid,
                    self.topic.retained_limit,
                    sequence,
                    payload,
                    prepare,
                ) {
                    Ok(accepted) => changed |= accepted,
                    Err(error) => warn(error),
                }
            } else {
                if let Err(error) = prepare(payload.len() as u64) {
                    warn(error);
                    continue;
                }
                let now = self.timestamp.now()?;
                let allowed = self.max_rate_hz == 0
                    || self.last_emit_micros.is_none_or(|last| {
                        now >= last.saturating_add(1_000_000 / self.max_rate_hz)
                    });
                if allowed {
                    self.track
                        .write_frame(moq_net::frame::Frame::new(self.timestamp.next()?, payload))
                        .map_err(session_error)?;
                    self.last_emit_micros = Some(now);
                }
            }
        }
        if transient_local && changed {
            let retained = self.retained.samples().cloned().collect::<Vec<_>>();
            // join multiplexes every source writer onto one local writer.
            // Its history must hold the whole group for a second reader.
            let profile = qos_profile(&self.topic.qos, retained.len());
            if let Some(entry) = catalog_entry
                && entry.qos_profile != profile
            {
                entry.qos_profile = profile;
                catalog_dirty = true;
            }
            let Some(first) = retained.first().cloned() else {
                return Ok(catalog_dirty);
            };
            let mut group = self
                .track
                .append_group(moq_net::frame::Frame::new(self.timestamp.next()?, first))
                .map_err(session_error)?;
            for payload in retained.iter().skip(1) {
                group
                    .write_frame(moq_net::frame::Frame::new(
                        self.timestamp.next()?,
                        payload.clone(),
                    ))
                    .map_err(session_error)?;
            }
            group.finish().map_err(session_error)?;
        }

        Ok(catalog_dirty)
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum MediaKind {
    RawImage,
    JpegImage,
    CompressedVideo,
    FfmpegPacket,
    RawAudio,
    CompressedAudio,
}

impl MediaKind {
    fn is_video(self) -> bool {
        matches!(
            self,
            Self::RawImage | Self::JpegImage | Self::CompressedVideo | Self::FfmpegPacket
        )
    }

    fn is_audio(self) -> bool {
        matches!(self, Self::RawAudio | Self::CompressedAudio)
    }

    fn is_encoded_video(self) -> bool {
        matches!(self, Self::CompressedVideo | Self::FfmpegPacket)
    }
}

struct LiveMedia {
    _route: moq_net::origin::Route,
    broadcast: moq_net::broadcast::Producer,
    catalog: MediaCatalog,
    schema: moq_ros_rattle::CompiledSchema,
    kind: MediaKind,
    allocator: moq_net::bandwidth::Allocator,
    raw_video: Option<media::RawVideoProducer>,
    audio: Option<media::OpusAudioProducer>,
    passthrough_track: Option<moq_net::track::Producer>,
    splitter: Option<media::EncodedVideoSplitter>,
    passthrough: Option<media::EncodedVideoPublisher>,
    /// Encoded video before the next keyframe is undecodable, so it is dropped.
    awaiting_keyframe: bool,
    /// The number of the next track this topic publishes.
    generation: u64,
    compressed_audio_track: Option<moq_net::track::Producer>,
    compressed_audio: Option<moq_mux::codec::opus::Import>,
    compressed_audio_group_start: Option<u64>,
    clock: moq_mux::Clock,
}

impl LiveMedia {
    /// A name for a track replacing an ended one. Reusing the old name would
    /// restart it at group 0, under groups a relay may still have cached.
    fn next_track(&mut self, base: &str) -> String {
        let generation = self.generation;
        self.generation += 1;
        match generation {
            1 => base.to_owned(),
            _ => format!("{base}.g{generation}"),
        }
    }

    fn spawn(self) -> MediaIngress {
        let clock = self.clock.clone();
        // Only the newest image matters, while every encoded or audio sample does.
        let queue = Arc::new(MediaFifo::new(match self.kind {
            MediaKind::RawImage | MediaKind::JpegImage => 1,
            MediaKind::CompressedVideo
            | MediaKind::FfmpegPacket
            | MediaKind::RawAudio
            | MediaKind::CompressedAudio => MediaFifo::CAPACITY,
        }));
        let receiver = queue.clone();
        let unsupported = Arc::new(AtomicBool::new(false));
        let worker_unsupported = unsupported.clone();
        let refresh = Arc::new(tokio::sync::Notify::new());
        let worker_refresh = refresh.clone();
        tokio::spawn(async move {
            let mut media = self;
            let mut viewers = media.broadcast.demand();
            let mut last_error = None;
            // The newest image no viewer has been sent. A latched source may
            // never send another, and its rendition is only discoverable once
            // the image has created it.
            let mut unshown: Option<MediaSample> = None;
            loop {
                let mut track = match (&unshown, &media.raw_video) {
                    (Some(_), Some(video)) => Some(video.demand()),
                    _ => None,
                };
                // Only the worker observes demand. With two watches, ingress
                // could enqueue the only latched image between this select's
                // demand and queue polls, while the worker was still idle.
                let sample = tokio::select! {
                    biased;
                    changed = viewers.wanted_changed() => match changed {
                        Ok(true) => {
                            receiver.set_wanted(true);
                            worker_refresh.notify_one();
                            continue;
                        }
                        Ok(false) => {
                            unshown = None;
                            if let Err(error) = media.idle().await {
                                eprintln!("moq-ros: releasing idle media failed: {error}");
                            }
                            receiver.set_wanted(false);
                            worker_refresh.notify_one();
                            continue;
                        }
                        Err(_) => {
                            worker_unsupported.store(true, Ordering::Release);
                            worker_refresh.notify_one();
                            return;
                        }
                    },
                    sample = receiver.recv() => match sample {
                        Some(sample) => sample,
                        None => return,
                    },
                    true = async {
                        let Some(track) = track.as_mut() else {
                            return std::future::pending().await;
                        };
                        loop {
                            match track.wanted_changed().await {
                                Ok(true) => return true,
                                Ok(false) => {}
                                Err(_) => return std::future::pending().await,
                            }
                        }
                    } => {
                        // Preserve the ingress time across encoder discovery.
                        // A viewer may have arrived after a lease transition.
                        let Some(sample) = unshown.take() else { continue };
                        sample
                    }
                };
                media.awaiting_keyframe |= sample.overflowed;
                let result = media.ingest(&sample.payload, sample.timestamp_micros).await;
                match result {
                    Ok(shown) => {
                        unshown = (!shown).then_some(sample);
                        last_error = None;
                    }
                    Err(error) => {
                        if let CliError::UnsupportedMedia(message) = &error {
                            eprintln!("moq-ros: disabling unsupported media: {message}");
                            let _ = media.catalog.finish();
                            worker_unsupported.store(true, Ordering::Release);
                            worker_refresh.notify_one();
                            return;
                        }
                        // A source that cannot be bridged fails on every sample.
                        let error = error.to_string();
                        if last_error.as_ref() != Some(&error) {
                            eprintln!("moq-ros: dropping media samples: {error}");
                            last_error = Some(error);
                        }
                    }
                }
            }
        });
        MediaIngress {
            refresh,
            queue,
            clock,
            unsupported,
        }
    }

    /// Release encoders and close groups after the last viewer leaves. The next
    /// viewer gets a new encoder on a new track.
    async fn idle(&mut self) -> Result<(), CliError> {
        self.awaiting_keyframe = true;
        if let Some(video) = self.raw_video.take() {
            video.finish().await?;
        }
        if let Some(splitter) = self.splitter.as_mut() {
            splitter.reset();
        }
        if let Some(video) = self.passthrough.as_mut() {
            video.discontinuity()?;
        }
        if let Some(audio) = self.audio.take() {
            media::offload(move || audio.finish()).await??;
        }
        if let Some(audio) = self.compressed_audio.as_mut() {
            audio.discontinuity().map_err(session_error)?;
            self.compressed_audio_group_start = None;
        }
        Ok(())
    }

    fn set_frame_id(&mut self, frame_id: Option<&str>) -> Result<(), CliError> {
        let Some(frame_id) = frame_id else {
            return Ok(());
        };
        let mut guard = self.catalog.modify(None).map_err(session_error)?;
        if guard
            .ext
            .ros
            .as_ref()
            .is_some_and(|ros| ros.frame_id == frame_id)
        {
            return Ok(());
        }
        guard.ext.ros = Some(RosMediaMetadata {
            frame_id: frame_id.to_owned(),
        });
        guard.commit().map_err(session_error)
    }

    /// Publish one sample, returning `false` when an image had no viewer yet.
    async fn ingest(&mut self, payload: &Bytes, timestamp_micros: u64) -> Result<bool, CliError> {
        let value = media::decode_message(&self.schema, payload)?;
        self.set_frame_id(media::frame_id(&value))?;
        match self.kind {
            MediaKind::RawImage | MediaKind::JpegImage => {
                // Once discoverable, an image is not worth decoding until the
                // viewer who found it subscribes.
                if let Some(video) = &self.raw_video
                    && !video.demand().wanted()
                {
                    return Ok(false);
                }
                let (kind, payload) = (self.kind, payload.clone());
                let mut image = media::offload(move || match kind {
                    MediaKind::RawImage => media::decode_raw_image(&value, &payload),
                    _ => media::decode_jpeg_image(&value, &payload),
                })
                .await??;
                image.timestamp_micros = timestamp_micros;
                let video = match self.raw_video.take() {
                    Some(video) if video.size() == image.size() => video,
                    // A resized source gets a new track, which has no viewer
                    // until it is found in the catalog.
                    replaced => {
                        let track = self.next_track("video");
                        let video = media::RawVideoProducer::new(
                            &self.broadcast,
                            self.catalog.clone(),
                            track,
                            image.size(),
                            moq_video::FrameRate::new(30, 1).expect("valid frame rate"),
                            moq_video::encode::Codec::H264,
                            self.allocator.clone(),
                        )
                        .await?;
                        if let Some(replaced) = replaced
                            && let Err(error) = replaced.finish().await
                        {
                            eprintln!("moq-ros: finishing resized video failed: {error}");
                        }
                        video
                    }
                };
                return Ok(self.raw_video.insert(video).write(image).await?);
            }
            // The passthrough publisher is intentionally kept separate from
            // raw conversion. Its input parser and byte-preserving access-unit
            // contract are exercised in media tests until the ROS vendor
            // message schemas are available on a target host.
            MediaKind::CompressedVideo | MediaKind::FfmpegPacket => {
                let format = value
                    .get("format")
                    .or_else(|| value.get("codec"))
                    .or_else(|| value.get("encoding"))
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or("h264");
                let codec = format.parse::<media::VideoCodec>()?;
                let mut encoded = media::decode_encoded_video(&value, payload, codec)?;
                encoded.timestamp_micros = timestamp_micros;
                // ROS sends a field nobody set as empty.
                let codec_data = value
                    .get("codec_data")
                    .or_else(|| value.get("codecData"))
                    .map(|value| media::value_bytes(value, payload))
                    .transpose()?
                    .filter(|data| !data.is_empty());
                let splitter = match &mut self.splitter {
                    Some(splitter) if splitter.codec() == codec => splitter,
                    splitter => {
                        let next = media::EncodedVideoSplitter::new(codec, codec_data.as_deref())?;
                        // The source switched codecs, so its old track is complete.
                        if let Some(replaced) = self.passthrough.take()
                            && let Err(error) = replaced.finish()
                        {
                            eprintln!("moq-ros: finishing replaced video failed: {error}");
                        }
                        self.awaiting_keyframe = true;
                        splitter.insert(next)
                    }
                };
                let mut frames = splitter.split(&encoded)?;
                if self.awaiting_keyframe {
                    let Some(keyframe) = frames.iter().position(|frame| frame.keyframe) else {
                        if encoded.declared_keyframe && !frames.is_empty() {
                            return Err(media::MediaError::InvalidPayload(
                                "a declared keyframe has none in its bitstream",
                            )
                            .into());
                        }
                        return Ok(true);
                    };
                    frames.drain(..keyframe);
                }
                if self.passthrough.is_none() {
                    // The first track already exists under the first name.
                    let name = self.next_track("video");
                    let track = match self.passthrough_track.take() {
                        Some(track) => track,
                        None => self
                            .broadcast
                            .create_track(name, self.catalog.track_info(60))
                            .ok_or_else(|| {
                                CliError::Session("media passthrough track is unavailable".into())
                            })?,
                    };
                    self.passthrough = Some(media::EncodedVideoPublisher::new(
                        &self.catalog,
                        track,
                        codec,
                        codec_data.as_deref(),
                    )?);
                }
                if let Some(publisher) = self.passthrough.as_mut() {
                    publisher.publish(frames)?;
                    self.awaiting_keyframe = false;
                }
            }
            MediaKind::RawAudio => {
                let payload = payload.clone();
                let mut pcm =
                    media::offload(move || media::decode_audio_pcm(&value, &payload)).await??;
                pcm.timestamp_micros = timestamp_micros;
                let mut audio = match self.audio.take() {
                    Some(audio) => audio,
                    None => {
                        let track = self.next_track("audio");
                        media::OpusAudioProducer::new(
                            &self.broadcast,
                            self.catalog.clone(),
                            track,
                            media::AudioTrackConfig::new(pcm.sample_rate, pcm.channels)?,
                            self.allocator.clone(),
                        )?
                    }
                };
                let (audio, written) = media::offload(move || {
                    let written = audio.write(pcm);
                    (audio, written)
                })
                .await?;
                self.audio = Some(audio);
                written?;
            }
            MediaKind::CompressedAudio => {
                let data = value
                    .get("data")
                    .ok_or(media::MediaError::InvalidAudio("missing Opus data"))
                    .and_then(|value| media::value_bytes(value, payload))?;
                if let Some(format) = value.get("format").and_then(serde_json::Value::as_str)
                    && !format.eq_ignore_ascii_case("opus")
                {
                    return Err(media::MediaError::Unsupported(format!(
                        "unsupported compressed audio format {format:?}"
                    ))
                    .into());
                }
                // RFC 6716 section 3.1: bit 2 of the TOC byte is the stereo flag.
                let toc_channels = match data.first() {
                    Some(toc) => 1 + u32::from(toc >> 2 & 1),
                    None => return Err(CliError::Session("empty Opus packet".into())),
                };
                if self.compressed_audio.is_none() {
                    let track = self.compressed_audio_track.take().ok_or_else(|| {
                        CliError::Session("compressed audio track is unavailable".into())
                    })?;
                    let sample_rate = value
                        .get("sample_rate")
                        .or_else(|| value.get("sampleRate"))
                        .and_then(serde_json::Value::as_u64)
                        .and_then(|value| u32::try_from(value).ok())
                        .filter(|rate| *rate != 0)
                        .unwrap_or(48_000);
                    let channels = value
                        .get("number_of_channels")
                        .or_else(|| value.get("channels"))
                        .and_then(serde_json::Value::as_u64)
                        .and_then(|value| u32::try_from(value).ok())
                        .filter(|channels| *channels != 0)
                        .unwrap_or(toc_channels);
                    let config = value
                        .get("codec_data")
                        .or_else(|| value.get("codecData"))
                        .map(|value| media::value_bytes(value, payload))
                        .transpose()?
                        .map_or_else(
                            || {
                                Ok::<_, CliError>(
                                    moq_mux::codec::opus::Config::new(sample_rate, channels).into(),
                                )
                            },
                            |head| {
                                moq_mux::codec::opus::config(head.as_ref())
                                    .map_err(|error| CliError::Session(error.to_string()))
                            },
                        )?;
                    self.compressed_audio = Some(
                        moq_mux::codec::opus::Import::new(track, self.catalog.reserve(), config)
                            .map_err(|error| CliError::Session(error.to_string()))?,
                    );
                }
                let timestamp = moq_net::Timestamp::from_micros(timestamp_micros)
                    .map_err(|error| CliError::Session(error.to_string()))?;
                if let Some(audio) = self.compressed_audio.as_mut() {
                    audio
                        .decode(data, Some(timestamp))
                        .map_err(|error| CliError::Session(error.to_string()))?;
                    let group_start = self
                        .compressed_audio_group_start
                        .get_or_insert(timestamp_micros);
                    if timestamp_micros.saturating_sub(*group_start) >= 100_000 {
                        audio
                            .cut(Some(timestamp))
                            .map_err(|error| CliError::Session(error.to_string()))?;
                        self.compressed_audio_group_start = Some(timestamp_micros);
                    }
                }
            }
        }
        Ok(true)
    }
}

struct MediaIngress {
    refresh: Arc<tokio::sync::Notify>,
    queue: Arc<MediaFifo>,
    clock: moq_mux::Clock,
    unsupported: Arc<AtomicBool>,
}

struct MediaFifo {
    capacity: usize,
    queue: std::sync::Mutex<MediaFifoState>,
    wake: tokio::sync::Notify,
}

/// The worker opens a fresh queue on each arrival. Ingress consumes
/// Starting once, even if it never observed the intervening idle period.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum MediaDemand {
    Idle,
    Starting,
    Active,
}

struct MediaFifoState {
    demand: MediaDemand,
    queue: VecDeque<MediaSample>,
    bytes: usize,
    closed: bool,
}

impl MediaFifo {
    const CAPACITY: usize = 64;
    const MAX_BYTES: usize = 64 * 1024 * 1024;

    /// A queue that overflows once more than `capacity` samples wait.
    fn new(capacity: usize) -> Self {
        Self {
            capacity,
            queue: std::sync::Mutex::new(MediaFifoState {
                demand: MediaDemand::Idle,
                queue: VecDeque::with_capacity(capacity),
                bytes: 0,
                closed: false,
            }),
            wake: tokio::sync::Notify::new(),
        }
    }

    fn push(&self, mut sample: MediaSample) {
        let mut queue = self
            .queue
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        // The worker may have released this generation during a DDS drain.
        if queue.demand != MediaDemand::Active {
            return;
        }
        if queue.queue.len() == self.capacity
            || queue.bytes.saturating_add(sample.payload.len()) > Self::MAX_BYTES
        {
            queue.queue.clear();
            queue.bytes = 0;
            sample.overflowed = true;
        }
        queue.bytes = queue.bytes.saturating_add(sample.payload.len());
        queue.queue.push_back(sample);
        self.wake.notify_one();
    }

    fn take_demand(&self) -> MediaDemand {
        let mut queue = self
            .queue
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let demand = queue.demand;
        if demand == MediaDemand::Starting {
            queue.demand = MediaDemand::Active;
        }
        demand
    }

    fn set_wanted(&self, wanted: bool) {
        let mut queue = self
            .queue
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        queue.queue.clear();
        queue.bytes = 0;
        queue.demand = if wanted {
            MediaDemand::Starting
        } else {
            MediaDemand::Idle
        };
    }

    fn close(&self) {
        let mut queue = self
            .queue
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        queue.closed = true;
        self.wake.notify_one();
    }

    /// The next sample, or `None` once the topic is gone. Cancel safe.
    async fn recv(&self) -> Option<MediaSample> {
        loop {
            let notified = self.wake.notified();
            let sample = {
                let mut state = self
                    .queue
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner());
                state.queue.pop_front().inspect(|sample| {
                    state.bytes = state.bytes.saturating_sub(sample.payload.len());
                })
            };
            if let Some(sample) = sample {
                return Some(sample);
            }
            if self
                .queue
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner())
                .closed
            {
                return None;
            }
            notified.await;
        }
    }
}

impl Drop for MediaIngress {
    fn drop(&mut self) {
        self.queue.close();
    }
}

#[derive(Clone, Debug)]
struct MediaSample {
    payload: Bytes,
    timestamp_micros: u64,
    overflowed: bool,
}

impl MediaIngress {
    fn send(&self, payload: &[u8]) {
        self.queue.push(MediaSample {
            payload: Bytes::copy_from_slice(payload),
            timestamp_micros: self.clock.now().value(),
            overflowed: false,
        });
    }
}

fn media_kind(type_name: &str) -> Option<MediaKind> {
    match type_name {
        "sensor_msgs/msg/Image" => Some(MediaKind::RawImage),
        "sensor_msgs/msg/CompressedImage" => Some(MediaKind::JpegImage),
        "foxglove_msgs/msg/CompressedVideo" => Some(MediaKind::CompressedVideo),
        "ffmpeg_image_transport_msgs/msg/FFMPEGPacket" => Some(MediaKind::FfmpegPacket),
        "foxglove_msgs/msg/RawAudio" => Some(MediaKind::RawAudio),
        "foxglove_msgs/msg/CompressedAudio" => Some(MediaKind::CompressedAudio),
        _ => None,
    }
}

fn media_route_path(topic: &str) -> Result<String, CliError> {
    let path = moq_ros_dds::ros_bridge::camera_path(b"", topic.as_bytes());
    if path.is_empty() {
        return Err(CliError::Session("media topic path is invalid".into()));
    }
    Ok(path)
}

const MAX_DDS_RPC_WAIT: std::time::Duration = std::time::Duration::from_secs(5);
const MAX_DDS_ACTION_WAIT: std::time::Duration = std::time::Duration::from_secs(10 * 60);

const MAX_RETAINED_PER_WRITER: usize = 256;
const MAX_RETAINED_FRAMES: usize = 4096;
const BRIDGE_MARKER_DDS_TOPIC: &str = "rt/__moq_ros_bridge_origin";
const BRIDGE_MARKER_DDS_TYPE: &str = "moq::ros::BridgeOrigin";

/// A fresh nonce for one claim, including any release sent before its echo.
fn grant_id() -> Result<u64, CliError> {
    loop {
        let id = getrandom::u64().map_err(session_error)?;
        if id != 0 {
            return Ok(id);
        }
    }
}

// Preserve the Rust publishers' original member order. The browser writes
// its identity last. Both projections pass the same wire grammar.
fn encode_command(
    kind: &str,
    identity: &str,
    epoch: Option<u64>,
    grant_id: u64,
) -> Result<Vec<u8>, CliError> {
    command_bytes(serde_json::json!({
        "kind": kind,
        "expected_broadcast_identity": identity,
        "expected_lease_epoch": epoch,
        "grant_id": grant_id,
    }))
}

fn command_bytes(command: serde_json::Value) -> Result<Vec<u8>, CliError> {
    let bytes = serde_json::to_vec(&command).map_err(session_error)?;
    if !moq_ros_rattle::ros_catalog::valid_command(&bytes) {
        return Err(session_error("invalid ros-command.v1 envelope"));
    }
    Ok(bytes)
}

fn decode_command(
    value: &[u8],
    trusted_path: &str,
    robot: &str,
) -> Result<CommandMessage, CliError> {
    let wire = moq_ros_rattle::ros_catalog::decode_command(value)
        .ok_or_else(|| session_error("invalid ros-command.v1 envelope"))?;
    if !moq_ros_rattle::ros_catalog::targets(&wire, robot) {
        return Err(session_error("command targets a different robot broadcast"));
    }
    let mut command = CommandMessage::from_relay_path(trusted_path, wire.kind, [])
        .map_err(|error| CliError::Session(error.to_string()))?;
    command.expected_lease_epoch = wire.expected_lease_epoch;
    command.grant_id = wire.grant_id;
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
    robot: &str,
) -> Result<(), CliError> {
    producer
        .update(
            &serde_json::to_value(rpc_lease_snapshot(lease, robot)).map_err(session_error)?,
            clock.next()?,
        )
        .map(|_| ())
        .map_err(session_error)
}

fn rpc_transport(
    origin: moq_net::origin::Producer,
    consumer: moq_net::origin::Consumer,
) -> Result<rpc::MoqSocketTransport, CliError> {
    rpc::MoqSocketTransport::new(origin, consumer, &operator_id()?).map_err(session_error)
}

fn operator_id() -> Result<String, CliError> {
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
    Ok(operator)
}

fn rpc_lease_snapshot(lease: moq_ros_dds::LeaseSnapshot, robot: &str) -> rpc::LeaseSnapshot {
    rpc::LeaseSnapshot {
        broadcast_identity: robot.to_owned(),
        lease_epoch: lease.lease_epoch,
        owner: lease.owner,
        rank: lease.rank,
        estop_rank: lease.estop_rank,
        changed_at: lease.changed_at,
        ttl_ms: lease.ttl_ms,
        estop: lease.estop,
    }
}

/// Warn once about a local FastDDS writer that only offers shared memory.
fn observe_fastdds_transport(
    participant: &rustdds::DomainParticipant,
    monitor: &mut DiscoveryMonitor,
) {
    // This runs on every tick, so look no further once the operator was told.
    if monitor.warned() {
        return;
    }
    for writer in participant.discovered_writers() {
        if let Some(observation) = shared_memory_only(&writer.writer_proxy)
            && let Some(diagnostic) = monitor.observe(&observation)
        {
            eprintln!("moq-ros: {diagnostic}");
            return;
        }
    }
}

/// What to report about a FastDDS writer with shared memory and no UDP locator.
fn shared_memory_only(writer: &rustdds::discovery::WriterProxy) -> Option<DiscoveryObservation> {
    // RTPS 2.5 section 8.2.4.1: a GUID prefix starts with the vendor, and eProsima is 01.0F.
    let fastdds = moq_ros_rattle::ros_catalog::fastdds(&writer.remote_writer_guid.to_bytes());
    let locators = || {
        (writer.unicast_locator_list.iter())
            .chain(&writer.multicast_locator_list)
            .map(|locator| {
                // RustDDS does not name its locator type, but it does encode it
                // as RTPS does: the kind, then the port and address.
                let kind = locator
                    .write_to_vec_with_ctx(speedy::Endianness::LittleEndian)
                    .ok()
                    .and_then(|wire| wire.first_chunk().copied().map(i32::from_le_bytes));
                locator_kind(fastdds, kind.unwrap_or(-1))
            })
    };
    let mask = locators().fold(0, |mask, kind| {
        moq_ros_rattle::ros_catalog::locator(mask, kind, true)
    });
    if !moq_ros_rattle::ros_catalog::shm_only(fastdds, mask) {
        return None;
    }
    Some(DiscoveryObservation {
        participant_name: format!("{:?}", writer.remote_writer_guid.prefix),
        locators: locators()
            .map(|kind| EndpointLocator { kind, local: true })
            .collect(),
        udp_samples: 0,
        local_fastdds: true,
    })
}

/// Classify an RTPS locator kind. Vendors assign those past TCP themselves:
/// FastDDS 2 has shared memory at 16, and FastDDS 3 on at 16 plus its major
/// version, while 16 is also CycloneDDS's iceoryx.
use moq_ros_rattle::ros_catalog::locator_kind;

fn catalog_snapshots(
    ros: &moq_net::broadcast::Consumer,
) -> Result<moq_json::snapshot::Consumer<serde_json::Value>, CliError> {
    let mut config = moq_json::snapshot::consumer::Config::default();
    config.max_size = Some(MAX_CATALOG_BYTES);
    Ok(moq_json::snapshot::Consumer::new(
        ros.track("catalog").map_err(session_error)?,
        config,
    ))
}

fn decode_remote_catalog(value: serde_json::Value) -> Result<CatalogDocument, CliError> {
    let bytes = serde_json::to_vec(&value).map_err(session_error)?;
    CatalogDocument::from_json_bytes(&bytes).map_err(|error| CliError::Session(error.to_string()))
}

// Retain the live reader's frame budget. Bag export and the SDK have
// their own pre-buffering limits.
const MAX_LIVE_LEASE_BYTES: u64 = 64 * 1024;

type LeaseSample = moq_json::Timed<rpc::LeaseSnapshot>;

/// Full, bounded snapshots of the robot's live lease track.
pub struct LeaseReader(futures_util::stream::BoxStream<'static, moq_json::Result<LeaseSample>>);

impl fmt::Debug for LeaseReader {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LeaseReader").finish_non_exhaustive()
    }
}

impl LeaseReader {
    pub fn new(ros: &moq_net::broadcast::Consumer) -> moq_json::Result<Self> {
        use moq_net::track::{Range, Start, Subscription};
        let track = ros.track("lease")?;
        // The bridge writes full snapshots only. Like the SDK, read frame
        // zero of each latest group, keeping exact tokens and duplicate
        // keys until the shared decoder sees them. The stream owns a partial
        // read across select! cancellation. A corrupt lease ends the reader
        // so an old fence cannot remain active.
        Ok(Self(Box::pin(async_stream::try_stream! {
            let subscription = Subscription::default().with_ranges([Range::from(Start::LATEST)]);
            let mut groups = track.subscribe(subscription).await?.ordered();
            while let Some(mut group) = groups.next_group().await? {
                tokio::task::consume_budget().await;
                // A superseded group may disappear during either read.
                let Ok(Some(mut frame)) = group.next_frame().await else { continue };
                if frame.size > MAX_LIVE_LEASE_BYTES {
                    Err(moq_json::Error::TooLarge(MAX_LIVE_LEASE_BYTES as usize))?;
                }
                let Ok(bytes) = frame.read_all().await else { continue };
                let value = decode_lease(&bytes).ok_or_else(|| moq_json::Error::Json("invalid ros/lease".into()))?;
                yield moq_json::Timed { at: frame.timestamp, value };
            }
        })))
    }

    pub async fn next(&mut self) -> moq_json::Result<Option<LeaseSample>> {
        use futures_util::TryStreamExt;
        self.0.try_next().await
    }

    async fn snapshot(&mut self) -> moq_json::Result<LeaseSample> {
        self.next()
            .await?
            .ok_or_else(|| moq_json::Error::Json("ros/lease ended before a snapshot".into()))
    }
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

/// Tell a co-located `up` to ignore `writer` before it sends anything, so a
/// joined graph is never bridged back. Returns `false` if the reader left.
async fn announce_bridge_writer(
    participant: &rustdds::DomainParticipant,
    marker: &tokio::sync::Mutex<RawCdrWriter>,
    dds_name: &str,
    writer: rustdds::GUID,
) -> Result<bool, CliError> {
    marker
        .lock()
        .await
        .write(writer_guid_bytes(writer), None)
        .map_err(session_error)?;
    while has_local_reader(participant, dds_name) {
        match tokio::time::timeout(
            std::time::Duration::from_secs(2),
            marker.lock().await.async_wait_for_acknowledgments(),
        )
        .await
        {
            Ok(Ok(true)) => return Ok(true),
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
    Ok(false)
}

/// Keep one joined media track flowing. A track ends on a resolution or codec
/// change and when its publisher restarts, so look it up again each time.
async fn forward_with_retry<F>(name: &str, mut forward: impl FnMut() -> F)
where
    F: std::future::Future<Output = Result<(), CliError>>,
{
    const MIN: std::time::Duration = std::time::Duration::from_millis(100);
    const MAX: std::time::Duration = std::time::Duration::from_secs(5);
    let mut retry = MIN;
    loop {
        match forward().await {
            Ok(()) => retry = MIN,
            Err(error) => {
                eprintln!("moq-ros: joined media {name} interrupted: {error}");
                retry = (retry * 2).min(MAX);
            }
        }
        tokio::time::sleep(retry).await;
    }
}

// Leave the final DDS writer available until its readers leave. A later
// viewer can then start a fresh playback without a busy resubscription loop.
async fn wait_for_readers_to_leave(graph: &graph::Graph, topic: &str, ty: &str) {
    while graph.has_reader(topic, ty) {
        tokio::time::sleep(std::time::Duration::from_millis(100)).await;
    }
}

type EndedTopics = Arc<std::sync::Mutex<BTreeSet<String>>>;

#[allow(clippy::too_many_arguments)]
async fn forward_remote_topic(
    graph: graph::Graph,
    name: String,
    ty: String,
    qos: rustdds::QosPolicies,
    track: moq_net::track::Consumer,
    mut replay: tokio::sync::watch::Receiver<JoinMode>,
    ended: EndedTopics,
) -> Result<(), CliError> {
    let mut reported = false;
    loop {
        while !graph.has_reader(&name, &ty) {
            tokio::time::sleep(std::time::Duration::from_millis(20)).await;
        }
        let writer = graph.publisher(&name, &ty, &qos)?;
        if !graph::announce(&graph, &name, writer.guid()).await? {
            continue;
        }
        let Some(clock) = JoinMode::ready(&mut replay).await? else {
            let live = topic_forward::forward(
                &name,
                &track,
                topic_forward::Delivery::from_qos(&qos),
                || graph.has_reader(&name, &ty),
                |sample| {
                    // One publisher's unsupported encoding must not silence the rest.
                    if let Err(error) = writer.write(sample.to_vec())
                        && !std::mem::replace(&mut reported, true)
                    {
                        eprintln!("moq-ros: dropping samples on {name}: {error}");
                    }
                },
            );
            let stopped = tokio::select! {
                stopped = live => stopped.map_err(session_error)?,
                result = replay.changed() => {
                    result.map_err(session_error)?;
                    continue;
                }
            };
            if stopped == topic_forward::Stopped::Ended {
                // A later catalog can forward the track again. If the whole
                // robot ended, play back what it recorded.
                ended
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner)
                    .insert(track.name().to_owned());
                replay.changed().await.map_err(session_error)?;
            }
            continue;
        };
        // A finite stream can drain before DDS discovery matches the writer.
        // Hold the first frame until the reader can actually receive it.
        writer.matched().await;
        // A queued match can predate the wait for recording EOF.
        if !graph.has_reader(&name, &ty) {
            continue;
        }
        let subscription = clock.subscription(&track, None).await?;
        let mut ordered = track
            .subscribe(subscription)
            .await
            .map_err(session_error)?
            .ordered();
        loop {
            tokio::select! {
                group = ordered.next_group() => {
                    let Some(mut group) = group.map_err(session_error)? else {
                        // Keep the writer alive for reliable acknowledgments
                        // and late readers of the final transient-local state.
                        wait_for_readers_to_leave(&graph,&name,&ty).await;
                        break;
                    };
                    while let Some(frame) = group.read_frame().await.map_err(session_error)? {
                        clock.pace(frame.timestamp).await?;
                        if let Err(error) = writer.write(frame.payload.to_vec())
                            && !std::mem::replace(&mut reported, true)
                        {
                            eprintln!("moq-ros: dropping samples on {name}: {error}");
                        }
                    }
                }
                _ = tokio::time::sleep(std::time::Duration::from_millis(100)) => {
                    if !graph.has_reader(&name,&ty) {
                        break;
                    }
                }
            }
        }
    }
}

/// Abort the tasks whose track left the catalog, and forget the finished ones so their
/// track can be forwarded again.
fn retain_tasks(tasks: &mut BTreeMap<String, tokio::task::AbortHandle>, active: &BTreeSet<String>) {
    tasks.retain(|track, task| {
        let keep = active.contains(track);
        if !keep {
            task.abort();
        }
        keep && !task.is_finished()
    });
}

/// ROS stamps are Unix time, while media timestamps count from the robot's own
/// clock, whose wall mapping the hang catalog carries.
fn ros_time_json(
    clock: Option<hang::catalog::Clock>,
    timestamp: moq_net::Timestamp,
) -> Result<serde_json::Value, CliError> {
    let wall = match clock {
        Some(clock) => clock.wall_clock(timestamp).map_err(session_error)?,
        // A robot whose wall clock is unset has no mapping, so stamp arrival.
        None => kio::clock::wall(),
    };
    let unix = wall.saturating_duration_since(kio::clock::Wall::UNIX_EPOCH);
    Ok(serde_json::json!({
        "sec": unix.as_secs(),
        "nanosec": unix.subsec_nanos(),
    }))
}

fn camera_source_topic_name(camera: &moq_ros_dds::CatalogCamera) -> String {
    if camera.source_kind.as_deref() == Some("topic")
        && let Some(source) = camera
            .source
            .as_deref()
            .filter(|source| source.starts_with('/'))
    {
        return source.to_owned();
    }
    if camera.name.starts_with('/') {
        camera.name.clone()
    } else {
        format!("/cam/{}", camera.name)
    }
}

fn camera_topic_name(camera: &moq_ros_dds::CatalogCamera, decode_image: bool) -> String {
    let source = camera_source_topic_name(camera);
    if camera.source_kind.as_deref() == Some("topic") {
        if decode_image {
            format!("{source}/decoded")
        } else {
            format!("{source}/compressed_video")
        }
    } else {
        source
    }
}

fn camera_message_type(decode_image: bool) -> &'static str {
    if decode_image {
        "sensor_msgs/msg/Image"
    } else {
        "foxglove_msgs/msg/CompressedVideo"
    }
}

fn audio_source_topic_name(audio: &moq_ros_dds::CatalogAudio) -> String {
    if audio.source_kind.as_deref() == Some("topic")
        && let Some(source) = audio
            .source
            .as_deref()
            .filter(|source| source.starts_with('/'))
    {
        return source.to_owned();
    }
    if audio.name.starts_with('/') {
        audio.name.clone()
    } else {
        format!("/audio/{}", audio.name)
    }
}

fn audio_topic_name(audio: &moq_ros_dds::CatalogAudio) -> String {
    let source = audio_source_topic_name(audio);
    if audio.source_kind.as_deref() == Some("topic") {
        format!("{source}/compressed_audio")
    } else {
        source
    }
}

/// The track one catalog lists for `rendition`, or the full size for `None`.
fn select_rendition<'a>(
    renditions: &'a BTreeMap<String, hang::catalog::VideoConfig>,
    camera: &moq_ros_dds::CatalogCamera,
    rendition: Option<&str>,
) -> Option<(&'a String, &'a hang::catalog::VideoConfig)> {
    match rendition {
        Some(name) => renditions
            .iter()
            .filter_map(|(key, cfg)| {
                let suffix = key.strip_prefix("video/")?.strip_prefix(name)?;
                let generation = if suffix.is_empty() {
                    0
                } else {
                    suffix.strip_prefix('-')?.parse::<u64>().ok()?
                };
                Some((generation, key, cfg))
            })
            .max_by_key(|(generation, _, _)| *generation)
            .map(|(_, key, cfg)| (key, cfg))
            .or_else(|| {
                (camera.source_kind.as_deref() == Some("topic")).then(|| {
                    renditions.get_key_value("video").or_else(|| {
                        renditions
                            .iter()
                            .filter(|(track, _)| !track.starts_with("video/"))
                            .max_by_key(|(_, config)| {
                                u64::from(config.coded_width.unwrap_or(0))
                                    * u64::from(config.coded_height.unwrap_or(0))
                            })
                    })
                })?
            }),
        None => renditions.get_key_value("video").or_else(|| {
            renditions
                .iter()
                .filter(|(track, _)| !track.starts_with("video/"))
                .max_by_key(|(_, config)| {
                    u64::from(config.coded_width.unwrap_or(0))
                        * u64::from(config.coded_height.unwrap_or(0))
                })
        }),
    }
}

/// Wait for the track that carries `rendition`, or the full size for `None`.
///
/// Scaled renditions are `video/<name>`, while the publisher picks the full-size
/// track's name. Scaled ones are listed first, and a topic source lists nothing
/// until its first sample, so an early catalog may lack the wanted track.
/// Holding the catalog open is the demand that makes `up` convert a topic.
async fn open_camera_catalog(
    broadcast: &moq_net::broadcast::Consumer,
    camera: &moq_ros_dds::CatalogCamera,
    rendition: Option<&str>,
) -> Result<Option<(CameraTrack, MediaCatalogs)>, CliError> {
    let catalog_track = broadcast
        .track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME)
        .map_err(session_error)?;
    let catalogs = MediaCatalogs::hang(catalog_track);
    next_camera_catalog(catalogs, camera, rendition, None).await
}

async fn next_camera_catalog(
    mut catalogs: MediaCatalogs,
    camera: &moq_ros_dds::CatalogCamera,
    rendition: Option<&str>,
    previous: Option<&str>,
) -> Result<Option<(CameraTrack, MediaCatalogs)>, CliError> {
    loop {
        let snapshot = match catalogs.next().await {
            Ok(Some(snapshot)) => snapshot,
            Ok(None) => return Ok(None),
            Err(moq_mux::Error::Moq(
                moq_net::Error::Dropped | moq_net::Error::Stream(moq_net::StreamError::Unroutable),
            )) => return Ok(None),
            Err(error) => return Err(session_error(error)),
        };
        let found = select_rendition(&snapshot.value.video.renditions, camera, rendition);
        if let Some((name, config)) = found
            && Some(name.as_str()) != previous
        {
            let track = CameraTrack {
                name: name.clone(),
                config: config.clone(),
                clock: snapshot.value.sync.clock,
                frame_id: snapshot.value.ext.ros.map(|ros| ros.frame_id),
            };
            return Ok(Some((track, catalogs)));
        }
    }
}

struct CameraTrack {
    name: String,
    config: hang::catalog::VideoConfig,
    clock: Option<hang::catalog::Clock>,
    frame_id: Option<String>,
}

/// Encode one decoded media message whose byte fields are spans of `blobs`. A
/// frame past the codec's 64 MiB bound is `None`, so a later, smaller one still
/// gets through.
fn encode_media(
    schema: &moq_ros_rattle::CompiledSchema,
    value: &serde_json::Value,
    blobs: &[u8],
) -> Result<Option<Vec<u8>>, CliError> {
    match schema.encode_with_blobs(&value.to_string(), blobs) {
        Ok(encoded) => Ok(Some(encoded)),
        Err(moq_ros_rattle::CdrError::PayloadTooLarge) => Ok(None),
        Err(error) => Err(session_error(error)),
    }
}

/// Write one media message. Only encoded video has any that isn't a `keyframe`.
fn write_media(
    writer: &mut graph::Media,
    schema: &moq_ros_rattle::CompiledSchema,
    value: &serde_json::Value,
    blobs: &[u8],
    keyframe: bool,
) -> Result<(), CliError> {
    let Some(encoded) = encode_media(schema, value, blobs)? else {
        static REPORTED: std::sync::Once = std::sync::Once::new();
        REPORTED.call_once(|| eprintln!("moq-ros: dropping media frames too large to encode"));
        return Ok(());
    };
    if !writer.write(encoded, keyframe)? {
        static REPORTED: std::sync::Once = std::sync::Once::new();
        REPORTED.call_once(|| {
            eprintln!(
                "moq-ros: skipping media frames to bound what DDS retains for reliable subscribers"
            )
        });
    }
    Ok(())
}

/// The `sensor_msgs/msg/Image` of a decoded frame, with `rgba.data()` as its blobs.
fn rgba_image_json(
    rgba: &moq_video::convert::Rgba,
    stamp: serde_json::Value,
    frame_id: &str,
) -> serde_json::Value {
    serde_json::json!({
        "header": {"stamp": stamp, "frame_id": frame_id},
        "height": rgba.height(),
        "width": rgba.width(),
        "encoding": "rgba8",
        "is_bigendian": 0,
        "step": rgba.stride(),
        "data": {"offset": 0, "length": rgba.data().len()},
    })
}

async fn forward_remote_camera(
    graph: &graph::Graph,
    prefix: &str,
    camera: &moq_ros_dds::CatalogCamera,
    media: &JoinMedia,
    schema: &moq_ros_rattle::CompiledSchema,
    decode_image: bool,
    rendition: Option<&str>,
) -> Result<(), CliError> {
    let local_topic = local_topic_name(prefix, &camera_topic_name(camera, decode_image))
        .ok_or_else(|| CliError::Session("invalid camera topic in remote catalog".into()))?;
    let broadcast = match media.request(&camera.track).await {
        Ok(broadcast) => broadcast,
        Err(error) if clean_media_route_error(&error) => return Ok(()),
        Err(error) => {
            return Err(CliError::Session(format!(
                "camera broadcast {} request failed: {error}",
                camera.track
            )));
        }
    };
    let type_name = camera_message_type(decode_image);
    while !graph.has_reader(&local_topic, type_name) {
        tokio::time::sleep(std::time::Duration::from_millis(20)).await;
    }
    // A live camera waits for its first track before anything is created. A
    // recorded one plays every track it ever had.
    let mut mode = media.playback.clone();
    let live = matches!(*mode.borrow(), JoinMode::Live(_) | JoinMode::Legacy);
    // The catalog stays open so a topic source stays in demand until its track is
    // subscribed.
    let (tracks, _catalogs) = if live {
        match open_camera_catalog(&broadcast, camera, rendition).await? {
            Some((selected, catalogs)) => (vec![(0, selected)], Some(catalogs)),
            None => return Ok(()),
        }
    } else {
        (
            bag::camera_tracks(&broadcast, camera, rendition).await?,
            None,
        )
    };
    let mut writer = graph.media(&local_topic, type_name, if decode_image { 1 } else { 64 })?;
    if !graph::announce(graph, &local_topic, writer.guid()).await? {
        return Ok(());
    }
    let playback = JoinMode::ready(&mut mode).await?;
    if live && playback.is_some() {
        // A legacy route finished meanwhile. Reopen its full camera history.
        return Ok(());
    }
    if playback.is_some() && !graph.has_reader(&local_topic, type_name) {
        return Ok(());
    }
    for (index, (_, selected)) in tracks.iter().enumerate() {
        let until = tracks.get(index + 1).map(|(start, _)| *start);
        let capture = if let Some(clock) = &playback {
            let position = clock.position().await?;
            if until.is_some_and(|end| end <= position) {
                continue;
            }
            Some((clock, position))
        } else {
            None
        };
        let mut forward = CameraForward {
            graph,
            name: &local_topic,
            broadcast: &broadcast,
            camera,
            schema,
            writer: &mut writer,
            playback: capture,
            until,
        };
        if !forward.run(selected, decode_image).await? {
            return Ok(());
        }
    }
    if playback.is_some() {
        wait_for_readers_to_leave(graph, &local_topic, type_name).await;
    }
    Ok(())
}

struct CameraForward<'a> {
    graph: &'a graph::Graph,
    name: &'a str,
    broadcast: &'a moq_net::broadcast::Consumer,
    camera: &'a moq_ros_dds::CatalogCamera,
    schema: &'a moq_ros_rattle::CompiledSchema,
    writer: &'a mut graph::Media,
    playback: Option<(&'a bag::Playback, u64)>,
    /// When the track recorded after this one takes over, in nanoseconds.
    until: Option<u64>,
}

impl CameraForward<'_> {
    fn replaced(&self, timestamp: moq_net::Timestamp) -> Result<bool, CliError> {
        Ok(match self.until {
            Some(until) => bag::nanos(timestamp)? >= until,
            None => false,
        })
    }

    /// Forward one track, returning whether it played to its end.
    async fn run(&mut self, selected: &CameraTrack, decode_image: bool) -> Result<bool, CliError> {
        let Self {
            graph,
            name,
            broadcast,
            camera,
            schema,
            playback,
            ..
        } = *self;
        let (track_name, config, clock) = (&selected.name, &selected.config, selected.clock);
        let format = match config.codec.to_string().as_str() {
            value if value.starts_with("avc") => "h264",
            value if value.starts_with("hvc") || value.starts_with("hev") => "h265",
            value if value.starts_with("av01") => "av1",
            value if value.starts_with("vp09") => "vp9",
            value => value,
        }
        .to_owned();
        if !decode_image {
            let track = match broadcast.track(track_name) {
                Ok(track) => track,
                Err(error) if clean_media_route_error(&error) => return Ok(false),
                Err(error) => return Err(session_error(error)),
            };
            let request = match playback {
                Some((clock, position)) => Some(clock.subscription(&track, Some(position)).await?),
                None => None,
            };
            let subscription = match track.subscribe(request).await {
                Ok(subscription) => subscription,
                Err(error) if clean_media_route_error(&error) => return Ok(false),
                Err(error) => return Err(session_error(error)),
            };
            let wire = moq_mux::catalog::hang::Wire::try_from(config).map_err(session_error)?;
            let mut reader = moq_mux::container::Consumer::new(subscription, wire);
            loop {
                if !graph.has_reader(name, camera_message_type(decode_image)) {
                    break;
                }
                let Some(read) = (match reader.read().await {
                    Ok(read) => read,
                    Err(moq_mux::Error::Moq(error)) if clean_media_route_error(&error) => {
                        return Ok(false);
                    }
                    Err(error) => return Err(session_error(error)),
                }) else {
                    return Ok(true);
                };
                let moq_mux::container::Read::Frame { frame, .. } = read else {
                    continue;
                };
                if self.replaced(frame.timestamp)? {
                    return Ok(true);
                }
                if let Some((playback, _)) = playback {
                    playback.pace(frame.timestamp).await?;
                }
                let value = serde_json::json!({
                    "timestamp": ros_time_json(clock, frame.timestamp)?,
                    "frame_id": selected.frame_id.as_deref().unwrap_or(&camera.name),
                    "format": format,
                    "data": {"offset": 0, "length": frame.payload.len()},
                });
                write_media(self.writer, schema, &value, &frame.payload, frame.keyframe)?;
            }
        } else {
            let mut options = moq_video::decode::Options::default();
            if playback.is_some() {
                options.delay.max = None;
            }
            // Sample the playhead before opening the decoder, which takes long
            // enough for the first reader to miss the opening pictures.
            let mut current = playback.map(|(_, position)| bag::Current::new(position));
            let mut decoder = match moq_video::decode::Consumer::new(
                broadcast, config, track_name, options,
            )
            .await
            {
                Ok(decoder) => decoder,
                Err(moq_video::Error::Net(error)) if clean_media_route_error(&error) => {
                    return Ok(false);
                }
                Err(error) => return Err(session_error(error)),
            };
            loop {
                if !graph.has_reader(name, camera_message_type(decode_image)) {
                    break;
                }
                let read = match decoder.read().await {
                    Ok(read) => read,
                    Err(moq_video::Error::Net(error)) if clean_media_route_error(&error) => {
                        return Ok(false);
                    }
                    Err(error) => return Err(session_error(error)),
                };
                let read = match read {
                    Some(moq_video::decode::Read::Frame(frame))
                        if self.replaced(frame.timestamp)? =>
                    {
                        None
                    }
                    read => read,
                };
                let frame = match (read, &mut current) {
                    (Some(moq_video::decode::Read::Frame(frame)), None) => frame,
                    (Some(moq_video::decode::Read::Frame(frame)), Some(current)) => {
                        match current.push(frame.timestamp, frame)? {
                            Some(frame) => frame,
                            None => continue,
                        }
                    }
                    (Some(_), _) => continue,
                    (None, None) => return Ok(true),
                    (None, Some(current)) => match current.finish() {
                        Some(frame) => frame,
                        None => return Ok(true),
                    },
                };
                if let Some((playback, _)) = playback {
                    playback.pace(frame.timestamp).await?;
                }
                let rgba = frame
                    .surface
                    .to_rgba(&moq_video::convert::Config::default())
                    .map_err(session_error)?;
                let value = rgba_image_json(
                    &rgba,
                    ros_time_json(clock, frame.timestamp)?,
                    selected.frame_id.as_deref().unwrap_or(&camera.name),
                );
                write_media(self.writer, schema, &value, rgba.data(), true)?;
                if let (Some((playback, _)), Some(current)) = (playback, &mut current) {
                    current.shown(playback.position().await?);
                }
            }
        }
        Ok(false)
    }
}

async fn forward_remote_audio(
    graph: &graph::Graph,
    prefix: &str,
    audio: &moq_ros_dds::CatalogAudio,
    media: &JoinMedia,
    schema: &moq_ros_rattle::CompiledSchema,
) -> Result<(), CliError> {
    let local_topic = local_topic_name(prefix, &audio_topic_name(audio))
        .ok_or_else(|| CliError::Session("invalid audio topic in remote catalog".into()))?;
    let broadcast = match media.request(&audio.track).await {
        Ok(broadcast) => broadcast,
        Err(error) if clean_media_route_error(&error) => return Ok(()),
        Err(error) => {
            return Err(CliError::Session(format!(
                "audio broadcast {} request failed: {error}",
                audio.track
            )));
        }
    };
    let type_name = "foxglove_msgs/msg/CompressedAudio";
    while !graph.has_reader(&local_topic, type_name) {
        tokio::time::sleep(std::time::Duration::from_millis(20)).await;
    }
    let catalog_track = broadcast
        .track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME)
        .map_err(session_error)?;
    let mut catalogs = moq_mux::catalog::Consumer::<RosCatalogExt>::hang(catalog_track);
    // A topic source has no rendition before its first sample, and holding the
    // catalog open is the demand that makes `up` convert one.
    let snapshot = loop {
        let snapshot = match catalogs.next().await {
            Ok(Some(snapshot)) => snapshot,
            Ok(None) => return Ok(()),
            Err(moq_mux::Error::Moq(
                moq_net::Error::Dropped | moq_net::Error::Stream(moq_net::StreamError::Unroutable),
            )) => return Ok(()),
            Err(error) => return Err(session_error(error)),
        };
        if !snapshot.value.audio.renditions.is_empty() {
            break snapshot;
        }
    };
    let (track_name, config) = snapshot
        .value
        .audio
        .renditions
        .get_key_value("audio")
        .or_else(|| snapshot.value.audio.renditions.iter().next())
        .ok_or_else(|| CliError::Session("audio catalog has no rendition".into()))?;
    let clock = snapshot.value.sync.clock;
    let mut writer = graph.media(&local_topic, type_name, 64)?;
    if !graph::announce(graph, &local_topic, writer.guid()).await? {
        return Ok(());
    }
    let track = match broadcast.track(track_name) {
        Ok(track) => track,
        Err(error) if clean_media_route_error(&error) => return Ok(()),
        Err(error) => return Err(session_error(error)),
    };
    let subscription = match track.subscribe(None).await {
        Ok(subscription) => subscription,
        Err(error) if clean_media_route_error(&error) => return Ok(()),
        Err(error) => return Err(session_error(error)),
    };
    let wire = moq_mux::catalog::hang::Wire::try_from(config).map_err(session_error)?;
    let mut reader = moq_mux::container::Consumer::new(subscription, wire);
    loop {
        if !graph.has_reader(&local_topic, type_name) {
            break;
        }
        let Some(read) = (match reader.read().await {
            Ok(read) => read,
            Err(moq_mux::Error::Moq(error)) if clean_media_route_error(&error) => return Ok(()),
            Err(error) => return Err(session_error(error)),
        }) else {
            return Ok(());
        };
        let moq_mux::container::Read::Frame { frame, .. } = read else {
            continue;
        };
        let value = serde_json::json!({
            "timestamp": ros_time_json(clock, frame.timestamp)?,
            "format": "opus",
            "data": {"offset": 0, "length": frame.payload.len()},
        });
        write_media(&mut writer, schema, &value, &frame.payload, true)?;
    }
    Ok(())
}

// Command publishers can serve unlisted tracks, so always do the initial lookup.
// Register the listing first to catch late tracks and replacements on handover.
async fn track_added(
    tracks: &mut moq_net::broadcast::Tracks,
    wanted: &str,
    kind: moq_net::broadcast::Kind,
) -> Result<(), moq_net::Error> {
    while let Some(event) = tracks.next().await? {
        if let moq_net::broadcast::TracksEvent::Added { name, info, .. } = event
            && name.as_ref() == wanted
            && info.kind() == kind
        {
            return Ok(());
        }
    }
    Err(moq_net::Error::Closed)
}

async fn subscribe_commands(
    broadcast: &moq_net::broadcast::Consumer,
) -> Option<moq_net::track::Ordered> {
    let mut tracks = broadcast.tracks().ok()?;
    loop {
        if let Ok(track) = broadcast.track("lease")
            && let Ok(sub) = track.subscribe(command_subscription()).await
        {
            return Some(sub.ordered());
        }
        track_added(&mut tracks, "lease", moq_net::broadcast::Kind::Track)
            .await
            .ok()?;
    }
}

async fn consume_command_track(
    mut ordered: moq_net::track::Ordered,
    sender: &tokio::sync::mpsc::Sender<Result<CommandMessage, CliError>>,
    trusted_path: &str,
    robot: &moq_net::Identity,
) {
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
                        .send(decode_command(&frame.payload, trusted_path, robot.as_str()))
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
    consumer: &moq_net::origin::Consumer,
    mut broadcast: moq_net::broadcast::Consumer,
    sender: &motion::VelocitySlot,
    trusted_path: &str,
) {
    use moq_net::{Error, StreamError, origin::RouteKind};
    let mut last_timestamp = None;
    let Ok(mut tracks) = broadcast.tracks() else {
        return;
    };
    let Ok(scope) = consumer.scope(trusted_path, &moq_net::Prefixes::all()) else {
        return;
    };
    let mut routes = None;
    loop {
        // A local front reports a routing gap at lookup. A relay reports it
        // later, when it answers the DATAGRAMS request.
        let lookup = async {
            let datagrams = broadcast.datagrams("cmd_vel")?;
            datagrams.info().await?;
            Ok::<_, Error>(datagrams)
        };
        match lookup.await {
            Ok(mut datagrams) => {
                while let Ok(Some(datagram)) = datagrams.recv().await {
                    // A flood is always ready. Yield so this path's E-stop is read too.
                    tokio::task::consume_budget().await;
                    // QUIC datagrams can arrive out of order. Keep the newest timestamp
                    // across a source handover so a late packet cannot move the robot
                    // backward in command time.
                    if last_timestamp.is_some_and(|last| datagram.timestamp.value() <= last) {
                        continue;
                    }
                    last_timestamp = Some(datagram.timestamp.value());
                    let command = CmdVelFrame::decode(&datagram.payload)
                        .and_then(|frame| {
                            CommandMessage::from_relay_path(
                                trusted_path,
                                CommandKind::Twist,
                                frame.cdr,
                            )
                            .map(|command| command.with_expected_epoch(frame.lease_epoch))
                        })
                        .map_err(|error| CliError::Session(error.to_string()));
                    if !sender.send(command) {
                        return;
                    }
                }
            }
            Err(
                Error::Stream(
                    StreamError::Unroutable | StreamError::Session(_) | StreamError::GoingAway,
                )
                | Error::Session(_)
                | Error::Transport(_)
                | Error::Dropped
                | Error::GoingAway
                | Error::Closed,
            ) => {
                // Following ignores same-identity availability changes. Watch
                // this path's current route and subsequent updates directly.
                // A repeated refusal parks until another usable route event.
                let routes = routes.get_or_insert_with(|| scope.routes());
                loop {
                    let Some(event) = routes.next().await else {
                        return;
                    };
                    if event.announce.prefix.as_str().is_empty()
                        && matches!(
                            event.kind,
                            RouteKind::Start | RouteKind::Update | RouteKind::Restart
                        )
                        && event.announce.route.available()
                        && Some(event.announce.route.identity())
                            == broadcast.info().identity.as_ref()
                    {
                        break;
                    }
                }
            }
            _ => {
                if track_added(&mut tracks, "cmd_vel", moq_net::broadcast::Kind::Datagrams)
                    .await
                    .is_err()
                {
                    return;
                }
                continue;
            }
        }
        // A datagram subscription ends with its source. A replacement serving
        // the same identity can keep the same listing, without another Added.
        // Resolve the current source and refresh its track listing before
        // looking up `cmd_vel` again.
        let Some(identity) = broadcast.info().identity.clone() else {
            if broadcast.is_closed() {
                return;
            }
            continue;
        };
        let Ok(current) = consumer.request(trusted_path, identity).await else {
            return;
        };
        let Ok(next_tracks) = current.tracks() else {
            return;
        };
        broadcast = current;
        tracks = next_tracks;
    }
}

async fn consume_command_path(
    consumer: moq_net::origin::Consumer,
    path: String,
    control_tx: tokio::sync::mpsc::Sender<Result<CommandMessage, CliError>>,
    velocity_slot: motion::VelocitySlot,
    robot: moq_net::Identity,
    mut withdrawn: tokio::sync::oneshot::Receiver<()>,
) {
    let Ok(mut following) = consumer.follow(path.clone(), None) else {
        return;
    };
    use futures_util::{
        FutureExt,
        future::{Fuse, FusedFuture},
    };
    let mut lookup = Fuse::terminated();
    let mut velocity = Fuse::terminated();
    let mut drain = Fuse::terminated();
    loop {
        tokio::select! {
            _ = &mut withdrawn => break,
            changed = following.available() => {
                lookup = Fuse::terminated();
                velocity = Fuse::terminated();
                let broadcast = match changed {
                    Ok(Some(broadcast)) => broadcast,
                    Err(moq_net::Error::Closed) => break,
                    Ok(None) | Err(_) => continue,
                };
                // Only an identity takeover supersedes an in-flight lease.
                drain = Fuse::terminated();
                let commands = broadcast.clone();
                lookup = Box::pin(async move { subscribe_commands(&commands).await }).fuse();
                velocity = Box::pin(consume_cmd_vel_track(&consumer, broadcast, &velocity_slot, &path)).fuse();
            }
            Some(ordered) = &mut lookup => {
                drain = Box::pin(consume_command_track(ordered, &control_tx, &path, &robot)).fuse();
            }
            _ = &mut velocity => {}
            _ = &mut drain => {}
        }
    }
    // A withdrawn path takes no new lookups or velocities, but the last
    // reliable release or E-stop can still be in flight. Bound the wait so
    // dead clients without FIN cannot leak route tasks.
    drop(lookup);
    drop(velocity);
    drop(velocity_slot);
    if !drain.is_terminated() {
        let _ = tokio::time::timeout(COMMAND_DRAIN_TIMEOUT, drain).await;
    }
}

async fn run_up(
    rmw: Rmw,
    url: RelayUrl,
    token: Option<String>,
    config: Option<PathBuf>,
    msg_paths: Vec<PathBuf>,
    cameras: Vec<media::CameraSpec>,
    ring: Option<bag::Ring>,
) -> Result<(), CliError> {
    let shutdown = cli::shutdown_signal();
    tokio::pin!(shutdown);
    let open = async {
        let (dds, schemas, config_file) = load_runtime(config, &msg_paths)?;
        if schemas.is_empty() {
            eprintln!(
                "moq-ros: no message definitions found, so no ROS topic is bridged: source ROS for AMENT_PREFIX_PATH or pass --msg-path"
            );
        }
        let (graph, discovery) = graph::open(rmw, &dds, &schemas, true).await?;
        Ok::<_, CliError>((dds, schemas, config_file, graph, discovery))
    };
    let (dds, schemas, config_file, graph, mut discovery) = tokio::select! {
        // Listen before anything else starts. As a container's first process, a signal without a handler is ignored.
        biased;
        _ = &mut shutdown => return Ok(()),
        opened = open => opened?,
    };
    let (origin, mut budget) = bag::Budget::origin(ring);
    let age = ring.map(|r| r.age);
    let mut workers = tokio::task::JoinSet::new();
    if let Some(budget) = budget.as_ref() {
        let b = budget.clone();
        workers.spawn(async move { b.monitor().await });
    }
    let subscriber_origin = moq_tokio::origin::spawn();
    let remote_consumer = subscriber_origin.consume();
    let mut client = moq_tokio::connect::Config::default()
        .init(Default::default())
        .map_err(session_error)?;
    if let Some(credentials) = token_credentials(token)? {
        client = client.with_credentials(credentials);
    }
    let connect = client
        .with_publisher(origin.consume().with_hidden(true))
        .with_subscriber(subscriber_origin)
        .connect(Url::parse(url.as_str()).map_err(session_error)?);
    let connection = tokio::select! {
        biased;
        _ = &mut shutdown => return Ok(()),
        connected = connect => connected.map_err(session_error)?,
    };
    // One named incarnation ties the lease to this run and its camera clocks.
    // Replay opens new routes while preserving the recorded lease verbatim.
    let robot = moq_net::Identity::random();
    let route = origin
        .route(
            moq_ros_dds::ros_bridge::broadcast_path(b""),
            moq_net::origin::RouteOptions::hidden().with_identity(robot.clone(), 0),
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
        .create_track("lease", track_info().with_priority(127).with_max_age(age))
        .ok_or_else(|| CliError::Session("lease track already exists".into()))?;
    // A route is not visible to subscribers until its announcement has been
    // published.  Keep this beside track creation so `ros/catalog` and
    // `ros/lease` are reachable as soon as the up session connects.
    route.announce().map_err(session_error)?;
    let shared_media_clock = moq_mux::Clock::new();
    let mut catalog_clock = MonotonicTimestamp::with_clock(shared_media_clock.clone());
    let mut lease_clock = MonotonicTimestamp::with_clock(shared_media_clock.clone());
    let mut catalog = snapshot_producer(catalog_track);
    let mut live_topics = BTreeMap::<String, LiveTopicHandle>::new();
    let mut latched = BTreeMap::<String, Arc<tokio::sync::Notify>>::new();
    let mut topics = futures_util::stream::FuturesUnordered::new();
    // Share one maximum CDR frame of retained data across all publishers.
    // Reserve a second frame for a replacement before evicting its predecessor.
    let mut retained_bytes = 0u64;
    let mut catalog_topics = BTreeMap::<String, CatalogTopic>::new();
    let mut catalog_inputs = Vec::new();
    // Direct camera tracks are announced in the ROS catalog before opening a
    // device. The hang catalog on each camera route is authoritative for media
    // codec, dimensions, and renditions.
    let mut catalog_cameras = cameras
        .iter()
        .map(|camera| moq_ros_dds::CatalogCamera {
            name: camera.name.clone(),
            track: moq_ros_dds::ros_bridge::camera_path(b"", camera.name.as_bytes()),
            source_kind: Some("device".into()),
            source: Some(camera.device.clone()),
        })
        .collect::<Vec<_>>();
    let mut catalog_audio = Vec::<moq_ros_dds::CatalogAudio>::new();
    let mut catalog_services = Vec::<moq_ros_dds::CatalogService>::new();
    let mut catalog_actions = Vec::<moq_ros_dds::CatalogAction>::new();
    let dispatch = Dispatch::new(graph.rpc());
    let command_bridge = LiveCommandBridge::new(BridgeConfig::default());
    let mut lease_producer = snapshot_producer(lease_track);
    publish_lease_snapshot(
        &mut lease_producer,
        &mut lease_clock,
        command_bridge.lease(),
        robot.as_str(),
    )?;
    let clock_origin = catalog_clock_origin(&shared_media_clock)?;
    publish_catalog(
        &mut catalog,
        &mut catalog_clock,
        &initial_catalog(clock_origin, catalog_cameras.clone()),
    )?;
    let mut catalog_dirty = false;

    let shared_allocator = connection.allocator();
    let mut camera_routes = Vec::with_capacity(cameras.len());
    let mut camera_tasks = tokio::task::JoinSet::new();
    for camera in cameras {
        let path = moq_ros_dds::ros_bridge::camera_path(b"", camera.name.as_bytes());
        let camera_route = origin
            .route(
                path,
                moq_net::origin::RouteOptions::default().with_identity(robot.clone(), 0),
            )
            .map_err(session_error)?;
        let mut camera_broadcast = camera_route.broadcast().clone();
        let camera_catalog = moq_mux::catalog::Producer::<RosCatalogExt>::new(
            &mut camera_broadcast,
            moq_mux::catalog::Config::default()
                .with_catalog(hang::catalog::Catalog::<RosCatalogExt>::default())
                .with_max_age(age.unwrap_or(hang::container::MAX_AGE))
                .with_clock(shared_media_clock.clone())
                .with_bandwidth(shared_allocator.clone()),
        )
        .map_err(session_error)?;
        if ring.is_some() {
            bag::ring::watch(&mut workers, camera_broadcast.consume()).await?;
        }
        let mut generation = 0u64;
        let device = camera.clone();
        let camera_allocator = shared_allocator.clone();
        camera_tasks.spawn(async move {
            let mut retry = std::time::Duration::from_millis(100);
            loop {
                let mut capture = moq_video::encode::Capture::default();
                capture.capture = device.capture_config();
                capture.bandwidth = camera_allocator.clone();
                capture.on_demand = true;
                // A replacement must not obscure the pre-failure history.
                let suffix = if generation == 0 {
                    String::new()
                } else {
                    format!("-{generation}")
                };
                let variants = [("sd", 0.25), ("hd", 0.5)].map(|(name, scale)| {
                    moq_video::encode::Rendition::new(format!("{name}{suffix}"), scale)
                });
                let [Ok(sd), Ok(hd)] = variants else {
                    eprintln!("moq-ros: invalid camera rendition");
                    return;
                };
                capture.renditions = vec![sd, hd];
                let driver = match moq_video::encode::publish_capture(
                    camera_broadcast.clone(),
                    camera_catalog.clone(),
                    capture,
                ) {
                    Ok((_publication, driver)) => driver,
                    Err(error) => {
                        eprintln!("moq-ros: camera {} open failed: {error}", device.name);
                        tokio::time::sleep(retry).await;
                        retry = (retry * 2).min(std::time::Duration::from_secs(5));
                        continue;
                    }
                };
                if ring.is_some() {
                    generation = generation.saturating_add(1);
                }
                match driver.run().await {
                    Ok(()) => break,
                    Err(error) => {
                        eprintln!("moq-ros: camera {} capture failed: {error}", device.name);
                        tokio::time::sleep(retry).await;
                        retry = (retry * 2).min(std::time::Duration::from_secs(5));
                    }
                }
            }
        });
        camera_routes.push(camera_route);
    }
    let rpc_gate = rpc::FenceGate::new(rpc_lease_snapshot(command_bridge.lease(), robot.as_str()));
    let handler = dispatch.handler(rpc_gate.clone());
    let mut rpc_server = rpc::RpcServer::new(
        origin.clone(),
        remote_consumer.clone(),
        rpc_gate.clone(),
        handler,
    )
    .map_err(session_error)?;
    let (control_tx, mut control_rx) = tokio::sync::mpsc::channel(64);
    let (velocity_slots, mut velocity_rx) = motion::velocity_slots();
    let mut relay = relay::Relay::new(connection.monitor());
    let mut routes = tokio::task::JoinSet::new();
    let mut announcements = remote_consumer
        .scope(".ros/cmd", &moq_net::Prefixes::all())
        .map_err(session_error)?
        .announced();
    let mut command_paths = BTreeMap::<String, tokio::sync::oneshot::Sender<()>>::new();
    let mut waiting_paths = BTreeSet::<String>::new();
    let cmd_writer = if schemas.get("geometry_msgs/msg/Twist").is_some() {
        Some(graph.motion_publisher(
            "/cmd_vel",
            "geometry_msgs/msg/Twist",
            &remote_topic_qos(Some("volatile"), Some("reliable"), Some(32)),
        )?)
    } else {
        None
    };
    let writer = cmd_writer
        .as_ref()
        .and_then(graph::Writer::guid)
        .map(|id| {
            let guid = u128::from_be_bytes(id.to_bytes());
            format!(" cmd_vel_writer={guid:032x}")
        })
        .unwrap_or_default();
    println!(
        "moq-ros up connected {} domain={} schemas={}{writer}",
        url.redacted(),
        dds.domain_id,
        schemas.len()
    );
    let mut motion = motion::Motion {
        bridge: command_bridge,
        gate: rpc_gate,
        clock: shared_media_clock.clone(),
        robot: robot.clone(),
        leases: Some(lease_producer),
        finished_leases: None,
        lease_clock,
        writer: cmd_writer,
        unsent_stop: false,
    };
    let serve = async {
        use futures_util::{FutureExt, StreamExt};
        // Discovery only maintains graph metadata and transient writer histories.
        let mut discovery_timer = tokio::time::interval(std::time::Duration::from_millis(250));
        discovery_timer.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            if shutdown.as_mut().now_or_never().is_some() {
                break;
            }
            tokio::task::consume_budget().await;
            // An operator past the limit waits for another to leave.
            while routes.len() < MAX_COMMAND_PATHS
                && let Some(path) = waiting_paths.pop_first()
            {
                let (hold, withdrawn) = tokio::sync::oneshot::channel();
                routes.spawn(consume_command_path(
                    remote_consumer.clone(),
                    path.clone(),
                    control_tx.clone(),
                    velocity_slots.slot(),
                    robot.clone(),
                    withdrawn,
                ));
                command_paths.insert(path, hold);
            }
            if catalog_dirty {
                // A subscription alone contributes schema metadata, never a live
                // track. A later publisher chooses that track's offered QoS.
                let topics: Vec<_> = catalog_topics
                    .values()
                    .chain(&catalog_inputs)
                    .cloned()
                    .collect();
                let topic_types = schemas
                    .catalog_types_for(topics.iter().map(|topic| topic.type_name.as_str()))?;
                let mut document = CatalogDocument {
                    version: 1,
                    clock: clock_origin,
                    types: topic_types,
                    services: catalog_services.clone(),
                    actions: catalog_actions.clone(),
                    cameras: catalog_cameras.clone(),
                    audio: catalog_audio.clone(),
                    qos_profiles: topics
                        .iter()
                        .map(|t| t.qos_profile.clone())
                        .collect::<BTreeSet<_>>()
                        .into_iter()
                        .collect(),
                    topics,
                };
                fit_rpc_catalog(&mut document, &schemas)?;
                let paths = dispatch.replace(
                    &document.services,
                    &document.actions,
                    &document.topics,
                    &document.types,
                )?;
                rpc_server.update(paths).map_err(session_error)?;
                publish_catalog(&mut catalog, &mut catalog_clock, &document)?;
                catalog_dirty = false;
            }

            tokio::select! {
                _ = &mut shutdown => break,
                Some(result) = workers.join_next(), if !workers.is_empty() => {
                    if let Err(error) = result.map_err(session_error).and_then(|status| status) {
                        eprintln!("moq-ros: disabling ring, live bridge remains active: {error}");
                        workers.shutdown().await;
                        if let Some(b) = budget.take() {
                            b.disable();
                            for handle in live_topics.values() { handle.refresh.notify_one(); }
                        }
                    }
                    continue;
                }
                Some(_) = camera_tasks.join_next(), if !camera_tasks.is_empty() => {
                    continue;
                }
                result = connection.closed() => {
                    result.map_err(|error| {
                        CliError::Session(format!("up connection closed: {error}"))
                    })?;
                    break;
                }
                _ = motion.expired() => {
                    motion.expire()?;
                    continue;
                }
                input = motion::input(&mut relay, &motion, &mut control_rx, &mut velocity_rx) => {
                    match input? {
                        motion::Input::Lost => {
                            motion.relay_lost().await?;
                        }
                        motion::Input::StopFailed(error) => {
                            motion.unsent_stop = true;
                            return Err(session_error(format!("failed to stop /cmd_vel: {error}")));
                        }
                        motion::Input::Control(command) => motion.command(command)?,
                        motion::Input::Velocity(command) => motion.apply_twist(command)?,
                    }
                    continue;
                }
                Some(done) = routes.join_next(), if !routes.is_empty() => {
                    done.map_err(session_error)?;
                    continue;
                }
                event = announcements.next() => {
                    use moq_net::announce::Event;
                    match event.ok_or_else(|| session_error("command announcements closed"))? {
                        Event::Present(announce) => {
                            let path = format!(".ros/cmd/{}", announce.prefix);
                            command_paths.retain(|_, hold| !hold.is_closed());
                            if !command_paths.contains_key(&path) {
                                waiting_paths.insert(path);
                            }
                        }
                        Event::Absent(announce) => {
                            let path = format!(".ros/cmd/{}", announce.prefix);
                            waiting_paths.remove(&path);
                            command_paths.remove(&path);
                        }
                        _ => {}
                    }
                    continue;
                }
                Some(ready) = topics.next(), if !topics.is_empty() => {
                    let (mut live, sample): (LiveTopic, _) = ready?;
                    if live.retired.load(Ordering::Acquire) {
                        live.retained.prune(&BTreeSet::new(), &mut retained_bytes);
                        let name = live.topic.name.clone();
                        drop(live);
                        live_topics.remove(&name);
                        latched.remove(&name);
                        catalog_topics.remove(&name);
                        catalog_cameras.retain(|c| !(c.source_kind.as_deref() == Some("topic") && c.name == name));
                        catalog_audio.retain(|a| !(a.source_kind.as_deref() == Some("topic") && a.name == name));
                        catalog_dirty = true;
                        continue;
                    }
                    if live.media.as_ref().is_some_and(|m| m.unsupported.load(Ordering::Acquire)) {
                        live.media = None;
                        catalog_cameras.retain(|camera| camera.name != live.topic.name);
                        catalog_audio.retain(|audio| audio.name != live.topic.name);
                        catalog_dirty = true;
                    }
                    catalog_dirty |= live.forward(
                        &graph,
                        &mut discovery,
                        sample,
                        budget.as_ref(),
                        &mut retained_bytes,
                        catalog_topics.get_mut(&live.topic.name),
                    )?;
                    topics.push(live.ready());
                    continue;
                }
                _ = discovery_timer.tick() => {}
            }

            graph.observe(&mut discovery)?;
            for refresh in latched.values() {
                refresh.notify_one();
            }
            let mut inputs = Vec::new();
            let previous_services = catalog_services.clone();
            let previous_actions = catalog_actions.clone();
            let discovered =
                graph.discover(&discovery, &mut catalog_services, &mut catalog_actions)?;
            let allowed = |t: &&graph::Topic| {
                schemas.get(&t.ty).is_some()
                    && config_file.as_ref().is_none_or(|f| f.allows_topic(&t.name))
            };
            let active: BTreeSet<String> = discovered
                .iter()
                .filter(allowed)
                .filter(|t| !t.input_only && !t.departed)
                .map(|t| t.name.clone())
                .collect();
            let input_count = discovered
                .iter()
                .filter(allowed)
                .filter(|t| t.input_only && !live_topics.contains_key(&t.name))
                .count();
            retire_departed(
                &mut live_topics,
                &active,
                std::time::Instant::now(),
                MAX_LOCAL_TOPICS.saturating_sub(input_count),
            );
            for discovered in discovered {
                let remote_name = discovered.name;
                if live_topics.contains_key(&remote_name)
                    || config_file
                        .as_ref()
                        .is_some_and(|file| !file.allows_topic(&remote_name))
                {
                    continue;
                }
                let type_name = discovered.ty;
                let Some(schema) = schemas.get(&type_name) else {
                    continue;
                };
                if live_topics.len() + inputs.len() >= MAX_LOCAL_TOPICS {
                    if discovered.departed || active.len() + input_count <= MAX_LOCAL_TOPICS {
                        // Departed topics are retiring. Add it on a later pass.
                        continue;
                    }
                    return Err(CliError::Session("local ROS topic limit exceeded".into()));
                }
                let qos = qos_with_override(&discovered.qos, &remote_name, config_file.as_ref());
                let policy = track_policy(&remote_name, &qos, 1200, config_file.as_ref());
                if !policy.allowed {
                    continue;
                }
                let publishable = config_file
                    .as_ref()
                    .is_some_and(|file| file.allows_publish(&remote_name, &type_name));
                if discovered.input_only {
                    inputs.push(CatalogTopic {
                        name: remote_name,
                        type_hash: schema.type_hash.clone(),
                        qos_profile: qos_profile(&qos, 0),
                        publishable,
                        type_name,
                    });
                    continue;
                }
                let mut policy = policy;
                let overrides = config_file
                    .as_ref()
                    .map(|file| file.override_for(&remote_name))
                    .unwrap_or_default();
                let ringed = budget.is_some()
                    && overrides
                        .ring
                        .unwrap_or(type_name != "sensor_msgs/msg/Image");
                if ringed && let Some(age) = age {
                    policy.max_age_ms = overrides.max_age_ms.unwrap_or(age.as_millis() as u64);
                }
                let track =
                    create_topic_track(route.broadcast(), &remote_name, &policy, track_info())?;
                let profile = qos_profile(&qos, 0);
                catalog_topics.insert(
                    remote_name.clone(),
                    CatalogTopic {
                        name: remote_name.clone(),
                        type_hash: schema.type_hash.clone(),
                        qos_profile: profile,
                        publishable,
                        type_name: type_name.clone(),
                    },
                );
                let media = if let Some(kind) = media_kind(&type_name) {
                    let path = media_route_path(&remote_name)?;
                    let media_route = origin
                        .route(
                            path.clone(),
                            moq_net::origin::RouteOptions::default()
                                .with_identity(robot.clone(), 0),
                        )
                        .map_err(session_error)?;
                    let mut media_broadcast = media_route.broadcast().clone();
                    let media_catalog = moq_mux::catalog::Producer::<RosCatalogExt>::new(
                        &mut media_broadcast,
                        moq_mux::catalog::Config::default()
                            .with_catalog(hang::catalog::Catalog::<RosCatalogExt>::default())
                            .with_max_age(age.unwrap_or(hang::container::MAX_AGE))
                            .with_clock(shared_media_clock.clone())
                            .with_bandwidth(shared_allocator.clone()),
                    )
                    .map_err(session_error)?;
                    if budget.is_some() && kind.is_video() {
                        bag::ring::watch(&mut workers, media_broadcast.consume()).await?;
                    }
                    let compiled = schemas.compiled(&type_name)?;
                    let passthrough = if kind.is_encoded_video() {
                        Some(
                            media_broadcast
                                .create_track("video", media_catalog.track_info(60))
                                .ok_or_else(|| {
                                    CliError::Session("media video track already exists".into())
                                })?,
                        )
                    } else {
                        None
                    };
                    let compressed_audio_track = if kind == MediaKind::CompressedAudio {
                        Some(
                            media_broadcast
                                .create_track("audio", media_catalog.track_info(100))
                                .ok_or_else(|| {
                                    CliError::Session(
                                        "compressed audio track already exists".into(),
                                    )
                                })?,
                        )
                    } else {
                        None
                    };
                    if kind.is_video() {
                        catalog_cameras.push(moq_ros_dds::CatalogCamera {
                            name: remote_name.clone(),
                            track: path,
                            source_kind: Some("topic".into()),
                            source: Some(remote_name.clone()),
                        });
                    } else if kind.is_audio() {
                        catalog_audio.push(moq_ros_dds::CatalogAudio {
                            name: remote_name.clone(),
                            track: path,
                            source_kind: Some("topic".into()),
                            source: Some(remote_name.clone()),
                        });
                    }
                    Some(
                        LiveMedia {
                            _route: media_route,
                            broadcast: media_broadcast,
                            catalog: media_catalog,
                            schema: compiled,
                            kind,
                            allocator: shared_allocator.clone(),
                            raw_video: None,
                            audio: None,
                            passthrough_track: passthrough,
                            splitter: None,
                            passthrough: None,
                            awaiting_keyframe: true,
                            generation: 1,
                            compressed_audio_track,
                            compressed_audio: None,
                            compressed_audio_group_start: None,
                            clock: shared_media_clock.clone(),
                        }
                        .spawn(),
                    )
                } else {
                    None
                };
                catalog_dirty = true;
                let refresh = media
                    .as_ref()
                    .map(|m| m.refresh.clone())
                    .unwrap_or_default();
                let retired = Arc::new(AtomicBool::new(false));
                if qos.durability() == Some(rustdds::dds::qos::policy::Durability::TransientLocal) {
                    latched.insert(remote_name.clone(), refresh.clone());
                }
                live_topics.insert(
                    remote_name.clone(),
                    LiveTopicHandle {
                        refresh: refresh.clone(),
                        retired: retired.clone(),
                        departed: None,
                    },
                );
                topics.push(
                    LiveTopic {
                        demand: track.demand(),
                        raw_wanted: false,
                        refresh,
                        retired,
                        ringed,
                        topic: graph::Topic {
                            name: remote_name,
                            ty: type_name,
                            qos,
                            retained_limit: discovered.retained_limit,
                            input_only: false,
                            departed: false,
                        },
                        track,
                        reader: None,
                        timestamp: MonotonicTimestamp::with_clock(shared_media_clock.clone()),
                        retained: retained::Retained::new(),
                        last_emit_micros: None,
                        max_rate_hz: policy.max_rate_hz,
                        media,
                    }
                    .ready(),
                );
            }
            catalog_dirty |=
                previous_services != catalog_services || previous_actions != catalog_actions;
            if inputs != catalog_inputs {
                catalog_inputs = inputs;
                catalog_dirty = true;
            }
        }
        Ok(())
    };
    let result = serve.await;
    // Trip the RPC fence synchronously before closing sockets so even
    // owner == 0 rejects new mutations immediately, then stop the robot and
    // await any detached ROS cancellation exchanges.
    motion.gate.close();
    tokio::join!(biased; motion.shutdown(), rpc_server.shutdown());
    routes.shutdown().await;
    camera_tasks.shutdown().await;
    workers.shutdown().await;
    drop(topics);
    drop(camera_routes);
    let _finished_catalog = catalog.finish().ok();
    // Flush the finished lease snapshot to the relay before closing the
    // transport, keeping `motion` (holding `finished_leases`) and `route` alive.
    if let Err(error) = connection.drain(motion::ACK_TIMEOUT).await {
        eprintln!("moq-ros: connection drain incomplete: {error}");
    }
    drop(motion);
    drop(route);
    graph.close().await;
    result
}

// Surface malformed catalogs instead of silently waiting for another group.
fn join_catalogs(
    track: moq_net::track::Consumer,
) -> futures_util::stream::BoxStream<'static, Result<serde_json::Value, moq_json::Error>> {
    use moq_net::track::{Range, Start, Subscription};
    Box::pin(async_stream::try_stream! {
        let mut config = moq_json::snapshot::consumer::Config::default();
        config.max_size = Some(MAX_CATALOG_BYTES);
        let mut decoder = moq_json::snapshot::Decoder::<serde_json::Value>::new(config);
        let subscription = Subscription::default().with_ranges([Range::from(Start::LATEST)]);
        let mut groups = track.subscribe(subscription).await?.ordered();
        while let Some(mut group) = groups.next_group().await? {
            let mut first = true;
            loop {
                tokio::task::consume_budget().await;
                // As in moq_json::snapshot::Consumer, losing a group only
                // skips to the next full snapshot. next_group reports track loss.
                let Ok(Some(frame)) = group.read_frame().await else { break };
                if std::mem::take(&mut first) {
                    decoder.snapshot(&frame.payload)?;
                } else {
                    decoder.delta(&frame.payload)?;
                }
                if let Some(value) = decoder.decode()? {
                    yield value;
                }
            }
        }
    })
}

// A recording can announce its DDS writers while the control tracks are
// still open. Only the final catalog determines the shared playhead.
enum JoinMode {
    Live(moq_net::Identity),
    Legacy,
    Waiting,
    Replay(bag::Playback),
}

impl JoinMode {
    fn initial(identity: &moq_net::Identity, lease: &rpc::LeaseSnapshot) -> Self {
        if identity.is_minted() {
            // Older protocols mint one identity per path. Keep playing live until EOF.
            Self::Legacy
        } else if identity.as_str() == lease.broadcast_identity {
            Self::Live(identity.clone())
        } else {
            eprintln!(
                "moq-ros join: announced ROS identity {:?} differs from lease broadcast_identity {:?}. \
                 Waiting for the recording's lease and catalog to end. \
                 Live moq-lite-07 publishers must use matching identities.",
                identity.as_str(),
                lease.broadcast_identity
            );
            Self::Waiting
        }
    }

    async fn ready(
        mode: &mut tokio::sync::watch::Receiver<Self>,
    ) -> Result<Option<bag::Playback>, CliError> {
        loop {
            match &*mode.borrow_and_update() {
                Self::Live(_) | Self::Legacy => return Ok(None),
                Self::Waiting => {}
                Self::Replay(clock) => return Ok(Some(clock.clone())),
            }
            mode.changed().await.map_err(session_error)?;
        }
    }
}

#[derive(Clone)]
struct JoinMedia {
    origin: moq_net::origin::Consumer,
    playback: tokio::sync::watch::Receiver<JoinMode>,
}

impl JoinMedia {
    async fn request(&self, path: &str) -> moq_net::Result<moq_net::broadcast::Consumer> {
        // Only a named live robot shares an identity across all its routes.
        let pin = match &*self.playback.borrow() {
            JoinMode::Live(identity) => Some(identity.clone()),
            _ => None,
        };
        self.origin.request(path, pin).await
    }
}

enum JoinEvent {
    Robot(Option<moq_net::broadcast::Consumer>),
    Stop(Result<(), CliError>),
}

impl From<moq_net::Error> for JoinEvent {
    fn from(error: moq_net::Error) -> Self {
        if error.retry() == moq_net::Retry::Never {
            return Self::Stop(Err(session_error(error)));
        }
        // Only Following can supply the next handle. Never reopen a failed
        // track in a tight loop on the same announcement.
        eprintln!("moq-ros join: lost robot: {error}");
        Self::Robot(None)
    }
}

impl From<CliError> for JoinEvent {
    fn from(error: CliError) -> Self {
        Self::Stop(Err(error))
    }
}

impl From<moq_json::Error> for JoinEvent {
    fn from(error: moq_json::Error) -> Self {
        match error {
            moq_json::Error::Net(error) => Self::from(error),
            error => Self::Stop(Err(session_error(error))),
        }
    }
}

struct JoinSession {
    graph: graph::Graph,
    discovery: graph::Discovery,
    consumer: moq_net::origin::Consumer,
    transport: rpc::MoqSocketTransport,
    schemas: SchemaCatalog,
    config_file: Option<BridgeConfigFile>,
    prefix: String,
    decode_image: bool,
    rendition: Option<String>,
}

impl JoinSession {
    async fn join_broadcast(
        &mut self,
        broadcast: moq_net::broadcast::Consumer,
        change: impl Future<Output = JoinEvent>,
    ) -> JoinEvent {
        let mut proxies = Proxies::new(
            self.graph.rpc(),
            self.transport.clone(),
            self.prefix.clone(),
            &self.schemas,
        );
        // Keep ownership even when a catalog removes a task and drops its
        // abort handle. A cancelled task may still be disposing its writer.
        let mut tasks = tokio::task::JoinSet::new();
        // Keep the sender alive until all receivers have stopped.
        let (replay, _) = tokio::sync::watch::channel(JoinMode::Waiting);
        let event = tokio::select! {
            biased;
            event = change => event,
            Err(event) = self.forward_broadcast(broadcast, &mut proxies, &mut tasks, &replay) => event,
        };
        tokio::join!(tasks.shutdown(), proxies.shutdown());
        event
    }

    async fn forward_broadcast(
        &mut self,
        broadcast: moq_net::broadcast::Consumer,
        proxies: &mut Proxies,
        tasks: &mut tokio::task::JoinSet<()>,
        replay: &tokio::sync::watch::Sender<JoinMode>,
    ) -> Result<(), JoinEvent> {
        use futures_util::TryStreamExt;

        let graph = &self.graph;
        let consumer = &self.consumer;
        let schemas = &mut self.schemas;
        let config_file = self.config_file.as_ref();
        let prefix = self.prefix.as_str();
        let decode_image = self.decode_image;
        let rendition = &self.rendition;
        let mut lease_reader = LeaseReader::new(&broadcast)?;
        let lease = lease_reader.snapshot().await?.value;
        let identity = broadcast
            .info()
            .identity
            .as_ref()
            .ok_or_else(|| session_error("missing ROS route identity"))?;
        replay.send_replace(JoinMode::initial(identity, &lease));
        proxies.lease(lease)?;
        let mut catalog_reader = join_catalogs(broadcast.track("catalog")?);
        let mode = replay.subscribe();
        let media = JoinMedia {
            origin: consumer.clone(),
            playback: mode.clone(),
        };
        let mut volatile = BTreeSet::<String>::new();
        let mut cameras = BTreeMap::<String, moq_ros_dds::CatalogCamera>::new();
        let mut catalog_done = false;
        let mut lease_done = false;
        // Live topics whose track finished, waiting for a catalog or playback.
        let ended = EndedTopics::default();
        let mut topic_definitions = BTreeMap::<String, CatalogTopic>::new();
        let mut topic_tasks = BTreeMap::<String, tokio::task::AbortHandle>::new();
        // Topics already reported as skipped, so each catalog update stays quiet.
        let mut skipped_topics = BTreeSet::<String>::new();
        let mut media_tasks = BTreeMap::<String, tokio::task::AbortHandle>::new();

        while !catalog_done || !lease_done {
            graph.observe(&mut self.discovery)?;
            tokio::select! {
                snapshot = lease_reader.next(), if !lease_done => {
                    if let Some(snapshot) = snapshot? {
                        proxies.lease(snapshot.value)?;
                    } else {
                        lease_done = true;
                    }
                }
                snapshot = catalog_reader.try_next(), if !catalog_done => {
                    let Some(snapshot) = snapshot? else {
                        catalog_done = true;
                        continue;
                    };
                    while tasks.try_join_next().is_some() {}
                    let mut remote = decode_remote_catalog(snapshot)?;
                    // The recorder stores no separate audio routes. An unpinned
                    // lookup here could play an unrelated live microphone.
                    if matches!(*mode.borrow(), JoinMode::Waiting) {
                        remote.audio.clear();
                    }
                    proxies.update(&remote)?;
                    let active_media = remote
                        .cameras
                        .iter()
                        .map(|camera| camera.track.clone())
                        .chain(remote.audio.iter().map(|audio| audio.track.clone()))
                        .collect::<BTreeSet<_>>();
                    retain_tasks(&mut media_tasks, &active_media);
                    cameras.retain(|track, _| active_media.contains(track));
                    for track in std::mem::take(
                        &mut *ended.lock().unwrap_or_else(std::sync::PoisonError::into_inner),
                    ) {
                        if let Some(task) = topic_tasks.remove(&track) {
                            task.abort();
                        }
                    }
                    let active_topics = remote
                        .topics
                        .iter()
                        .map(|entry| topic_track_name(&entry.name))
                        .collect::<BTreeSet<_>>();
                    retain_tasks(&mut topic_tasks, &active_topics);
                    topic_definitions.retain(|track, _| active_topics.contains(track));
                    skipped_topics.retain(|track| active_topics.contains(track));
                    volatile.retain(|track| active_topics.contains(track));
                    for camera in remote.cameras.iter().cloned() {
                        if media_tasks.contains_key(&camera.track) {
                            continue;
                        }
                        if config_file
                            .is_some_and(|file| {
                                !file.allows_topic(&camera_source_topic_name(&camera))
                            })
                        {
                            continue;
                        }
                        let camera_rendition = rendition.clone();
                        let schema = match schemas.compiled(camera_message_type(decode_image)) {
                            Ok(schema) => schema,
                            Err(error) => {
                                eprintln!("moq-ros: skipping camera {}: {error}", camera.name);
                                continue;
                            }
                        };
                        let media = media.clone();
                        let task_graph = graph.clone();
                        let task_prefix = prefix.to_owned();
                        let track_name = camera.track.clone();
                        cameras.insert(track_name.clone(), camera.clone());
                        let task = tasks.spawn(async move {
                            forward_with_retry(&camera.name, || {
                                forward_remote_camera(
                                    &task_graph,
                                    &task_prefix,
                                    &camera,
                                    &media,
                                    &schema,
                                    decode_image,
                                    camera_rendition.as_deref(),
                                )
                            })
                            .await;
                        });
                        media_tasks.insert(track_name, task);
                    }
                    for audio in remote.audio.iter().cloned() {
                        if media_tasks.contains_key(&audio.track) {
                            continue;
                        }
                        if config_file
                            .is_some_and(|file| {
                                !file.allows_topic(&audio_source_topic_name(&audio))
                            })
                        {
                            continue;
                        }
                        let audio_schema = match schemas
                            .compiled("foxglove_msgs/msg/CompressedAudio")
                        {
                            Ok(schema) => schema,
                            Err(error) => {
                                eprintln!("moq-ros: skipping audio {}: {error}", audio.name);
                                continue;
                            }
                        };
                        let media = media.clone();
                        let task_graph = graph.clone();
                        let task_prefix = prefix.to_owned();
                        let track_name = audio.track.clone();
                        let task = tasks.spawn(async move {
                            forward_with_retry(&audio.name, || {
                                forward_remote_audio(
                                    &task_graph,
                                    &task_prefix,
                                    &audio,
                                    &media,
                                    &audio_schema,
                                )
                            })
                            .await;
                        });
                        media_tasks.insert(track_name, task);
                    }
                    for entry in remote.topics {
                        let track_name = topic_track_name(&entry.name);
                        if topic_tasks.contains_key(&track_name) && topic_definitions.get(&track_name) == Some(&entry) {
                            continue;
                        }
                        if let Some(task) = topic_tasks.remove(&track_name) {
                            task.abort();
                            volatile.remove(&track_name);
                        }
                        if config_file
                            .is_some_and(|file| !file.allows_topic(&entry.name))
                        {
                            continue;
                        }
                        let mut skip = |reason: &str| {
                            if skipped_topics.insert(track_name.clone()) {
                                eprintln!("moq-ros: skipping {:?}: {reason}", entry.name);
                            }
                        };
                        let Some(local_name) = local_topic_name(prefix, &entry.name) else {
                            skip("its name is invalid");
                            continue;
                        };
                        let Some(schema) = schemas.get(&entry.type_name) else {
                            skip(&format!(
                                "{} is not installed locally",
                                entry.type_name
                            ));
                            continue;
                        };
                        if schema.type_hash != entry.type_hash {
                            skip("its RIHS01 hash does not match");
                            continue;
                        }
                        let (durability, reliability, history_depth) =
                            parse_qos_profile(&entry.qos_profile);
                        let remote_qos = qos_with_override(
                            &remote_topic_qos(durability, reliability, history_depth),
                            &entry.name,
                            config_file,
                        );
                        let track = broadcast.track(&track_name)?;
                        if durability != Some("transient_local") {
                            volatile.insert(track_name.clone());
                        }
                        topic_definitions.insert(track_name.clone(), entry.clone());
                        let task_graph = graph.clone();
                        let replay = mode.clone();
                        let ended = ended.clone();
                        let task = tasks.spawn(async move {
                            if let Err(error) = forward_remote_topic(
                                task_graph,
                                local_name,
                                entry.type_name,
                                remote_qos,
                                track,
                                replay,
                                ended,
                            )
                            .await
                            {
                                eprintln!(
                                    "moq-ros: joined topic {} stopped: {error}",
                                    entry.name
                                );
                            }
                        });
                        topic_tasks.insert(track_name, task);
                    }
                }
            }
        }

        if !matches!(*mode.borrow(), JoinMode::Live(_)) {
            replay.send_replace(JoinMode::Replay(bag::Playback::new(bag::Sources {
                ros: broadcast,
                volatile,
                origin: consumer.clone(),
                cameras: cameras.into_values().collect(),
                rendition: rendition.clone(),
            })));
        }
        std::future::pending().await
    }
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
        Command::Bag(cmd) => bag::run(cmd)
            .await
            .map_err(|e| session_error(format!("{e:#}"))),
        Command::Up {
            rmw,
            ring,
            url,
            token,
            config,
            msg_paths,
            cameras,
        } => run_up(rmw, url, token, config, msg_paths, cameras, ring).await,
        Command::Join {
            rmw,
            url,
            prefix,
            decode_image,
            rendition,
            config,
            msg_paths,
        } => {
            let (dds, mut schemas, config_file) = load_runtime(config, &msg_paths)?;
            ensure_join_media_schemas(&mut schemas)?;
            // Arm shutdown before the DDS marker or the relay connection can
            // make this join visible. Keep the same listener through handover.
            let shutdown = cli::shutdown_signal();
            tokio::pin!(shutdown);
            let (graph, discovery) = tokio::select! {
                biased;
                _ = &mut shutdown => return Ok(()),
                opened = graph::open(rmw, &dds, &schemas, false) => opened?,
            };
            let origin = moq_tokio::origin::spawn();
            let subscriber_origin = cli::history_origin();
            let consumer = subscriber_origin.consume();
            let client = moq_tokio::connect::Config::default()
                .init(Default::default())
                .map_err(session_error)?;
            let connect = client
                .with_publisher(origin.consume().with_hidden(true))
                .with_subscriber(subscriber_origin)
                .connect(Url::parse(url.as_str()).map_err(session_error)?);
            let connection = tokio::select! {
                biased;
                _ = &mut shutdown => return Ok(()),
                connected = connect => connected.map_err(session_error)?,
            };
            let mut following = relay::Robots::new(consumer.clone(), connection.monitor());
            let transport = rpc_transport(origin.clone(), consumer.clone())?;
            println!(
                "moq-ros join connected {} prefix={} domain={} schemas={}",
                url.redacted(),
                prefix,
                dds.domain_id,
                schemas.len()
            );
            let mut session = JoinSession {
                graph,
                discovery,
                schemas,
                config_file,
                prefix,
                decode_image,
                rendition,
                consumer,
                transport,
            };
            let mut robot = None;
            loop {
                // The same wait interrupts initial lease acquisition, live forwarding
                // and playback. A replacement returned here is already consumed.
                let change = async {
                    tokio::select! {
                        biased;
                        _ = &mut shutdown => JoinEvent::Stop(Ok(())),
                        // Only the end of the reconnect loop is terminal.
                        result = connection.closed() => JoinEvent::Stop(result.map_err(session_error)),
                        next = following.available() => match next {
                            Ok(next) => JoinEvent::Robot(next),
                            Err(moq_tokio::Error::MoqNet(error)) if !matches!(error, moq_net::Error::Closed) => JoinEvent::from(error),
                            Err(error) => JoinEvent::Stop(Err(session_error(error))),
                        },
                    }
                };
                let event = if let Some(broadcast) = robot {
                    eprintln!("moq-ros join: robot online");
                    session.join_broadcast(broadcast, change).await
                } else {
                    eprintln!("moq-ros join: waiting for robot");
                    change.await
                };
                match event {
                    JoinEvent::Robot(next) => robot = next,
                    JoinEvent::Stop(result) => return result,
                }
            }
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

    #[tokio::test]
    async fn catalog_updates_abort_removed_tasks_and_forget_finished_ones() {
        struct Cancelled(Option<tokio::sync::oneshot::Sender<()>>);
        impl Drop for Cancelled {
            fn drop(&mut self) {
                let _ = self.0.take().unwrap().send(());
            }
        }
        let (cancelled, aborted) = tokio::sync::oneshot::channel();
        let guard = Cancelled(Some(cancelled));
        let mut tasks = BTreeMap::new();
        let mut workers = tokio::task::JoinSet::new();
        let removed = workers.spawn(async move {
            let _guard = guard;
            std::future::pending::<()>().await;
        });
        let finished = workers.spawn(async {});
        while !finished.is_finished() {
            tokio::task::yield_now().await;
        }
        tasks.insert("removed".to_owned(), removed);
        tasks.insert("finished".to_owned(), finished);
        tasks.insert("kept".to_owned(), workers.spawn(std::future::pending()));
        let active = ["finished", "kept", "new"].map(str::to_owned).into();
        retain_tasks(&mut tasks, &active);
        // Only a topic without an entry is spawned, so a finished one starts again.
        assert_eq!(tasks.keys().collect::<Vec<_>>(), ["kept"]);
        aborted.await.unwrap();
        tasks["kept"].abort();
    }

    #[test]
    fn departed_topics_stay_until_others_need_the_room() {
        let start = std::time::Instant::now();
        let mut topics: BTreeMap<_, _> = ["/a", "/b", "/c"]
            .map(|name| {
                let handle = LiveTopicHandle {
                    refresh: Default::default(),
                    retired: Default::default(),
                    departed: None,
                };
                (name.to_owned(), handle)
            })
            .into();
        let mut pass = |active: &[&str], at: u64, limit| {
            let active = active.iter().map(|name| name.to_string()).collect();
            let now = start + std::time::Duration::from_secs(at);
            retire_departed(&mut topics, &active, now, limit);
            topics
                .iter()
                .filter(|(_, topic)| topic.retired.load(Ordering::Acquire))
                .map(|(name, _)| name.clone())
                .collect::<Vec<_>>()
        };
        assert!(pass(&["/b", "/c"], 0, 3).is_empty());
        // `/a` returns, so `/c` has now been gone the longest.
        assert!(pass(&["/a", "/b"], 1, 3).is_empty());
        assert!(pass(&["/a"], 2, 3).is_empty());
        assert!(pass(&[], 3, 3).is_empty());
        assert_eq!(pass(&["/d"], 4, 3), ["/c"]);
        assert_eq!(pass(&["/d", "/e"], 5, 3), ["/b", "/c"]);
    }

    #[test]
    fn media_samples_keep_one_cdr_header_through_dds() {
        use rustdds::dds::adapters::no_key::{Decode, SerializerAdapter};

        let schema =
            moq_ros_rattle::CompiledSchema::new("std_msgs/msg/String", "string data\n", "")
                .expect("test schema compiles");
        let encoded = schema.encode(r#"{"data":"camera"}"#).unwrap();
        // Republished media goes to the writer whole. The adapter splits the
        // header off for RustDDS, and the reader side restores exactly one.
        let body = RawCdrAdapter::to_bytes(&encoded).expect("encoder output is writable");
        assert_eq!(body[..], encoded[4..]);
        let restored = moq_ros_dds::RawCdrDecoder
            .decode_bytes(&body, rustdds::RepresentationIdentifier::CDR_LE)
            .expect("adapter restores the header");
        assert_eq!(restored, encoded);
        let value = media::decode_message(&schema, &restored).expect("restored CDR decodes");
        assert_eq!(value["data"], "camera");
    }

    struct MediaRig {
        ingress: MediaIngress,
        local: moq_net::broadcast::Consumer,
        consumer: moq_net::origin::Consumer,
        path: String,
        _origin: moq_net::origin::Producer,
    }

    impl MediaRig {
        /// The worker `up` runs for one media topic, without DDS or a relay.
        fn new(kind: MediaKind, schema: &moq_ros_rattle::CompiledSchema) -> Self {
            Self::with_allocator(kind, schema, Default::default())
        }

        fn with_allocator(
            kind: MediaKind,
            schema: &moq_ros_rattle::CompiledSchema,
            allocator: moq_net::bandwidth::Allocator,
        ) -> Self {
            let origin = moq_tokio::origin::spawn();
            let path = media_route_path("/camera/front").unwrap();
            let route = origin
                .route(path.clone(), moq_net::origin::RouteOptions::default())
                .unwrap();
            let mut broadcast = route.broadcast().clone();
            let clock = moq_mux::Clock::new();
            let catalog = moq_mux::catalog::Producer::<RosCatalogExt>::new(
                &mut broadcast,
                moq_mux::catalog::Config::default()
                    .with_catalog(hang::catalog::Catalog::<RosCatalogExt>::default())
                    .with_clock(clock.clone())
                    .with_bandwidth(allocator.clone()),
            )
            .unwrap();
            let passthrough_track = (kind.is_encoded_video()).then(|| {
                broadcast
                    .create_track("video", catalog.track_info(60))
                    .unwrap()
            });
            let compressed_audio_track = (kind == MediaKind::CompressedAudio).then(|| {
                broadcast
                    .create_track("audio", catalog.track_info(100))
                    .unwrap()
            });
            let local = broadcast.consume();
            let ingress = LiveMedia {
                _route: route,
                broadcast,
                catalog,
                schema: schema.clone(),
                kind,
                allocator,
                raw_video: None,
                audio: None,
                passthrough_track,
                splitter: None,
                passthrough: None,
                awaiting_keyframe: true,
                generation: 1,
                compressed_audio_track,
                compressed_audio: None,
                compressed_audio_group_start: None,
                clock,
            }
            .spawn();
            Self {
                ingress,
                local,
                consumer: origin.consume(),
                path,
                _origin: origin,
            }
        }

        async fn wait_for_demand(&self, wanted: bool) {
            while (self.ingress.queue.take_demand() != MediaDemand::Idle) != wanted {
                self.ingress.refresh.notified().await;
            }
        }

        async fn broadcast(&self) -> moq_net::broadcast::Consumer {
            self.consumer
                .request(self.path.clone(), None)
                .await
                .unwrap()
        }
    }

    fn join_schema(name: &str) -> moq_ros_rattle::CompiledSchema {
        let mut schemas = SchemaCatalog::new();
        ensure_join_media_schemas(&mut schemas).unwrap();
        schemas.compiled(name).unwrap()
    }

    fn media_cdr(
        schema: &moq_ros_rattle::CompiledSchema,
        value: &serde_json::Value,
        blobs: &[u8],
    ) -> Vec<u8> {
        encode_media(schema, value, blobs)
            .expect("media encodes")
            .expect("media fits")
    }

    fn image_cdr(schema: &moq_ros_rattle::CompiledSchema, width: u32, height: u32) -> Vec<u8> {
        let data = vec![90u8; (width * height * 3) as usize];
        let value = serde_json::json!({
            "header": {"stamp": {"sec": 1, "nanosec": 2}, "frame_id": "front"},
            "height": height,
            "width": width,
            "encoding": "rgb8",
            "is_bigendian": 0,
            "step": width * 3,
            "data": {"offset": 0, "length": data.len()},
        });
        media_cdr(schema, &value, &data)
    }

    fn depth_image_cdr(schema: &moq_ros_rattle::CompiledSchema, encoding: &str) -> Vec<u8> {
        schema
            .encode_base64(
                &serde_json::json!({
                    "header": {"stamp": {"sec": 1, "nanosec": 2}, "frame_id": "depth"},
                    "height": 1,
                    "width": 1,
                    "encoding": encoding,
                    "is_bigendian": 0,
                    "step": 2,
                    "data": base64::engine::general_purpose::STANDARD.encode([0u8, 0u8]),
                })
                .to_string(),
            )
            .unwrap()
    }

    async fn next_container_frame<C: moq_mux::container::Container>(
        reader: &mut moq_mux::container::Consumer<C>,
    ) -> Option<Bytes> {
        while let Some(read) = reader.read().await.ok()? {
            if let moq_mux::container::Read::Frame { frame, .. } = read {
                return Some(frame.payload);
            }
        }
        None
    }

    /// Open the newest advertised rendition of `size`, as `join` does.
    async fn open_rendition(
        broadcast: &moq_net::broadcast::Consumer,
        size: Option<(u32, u32)>,
    ) -> moq_mux::container::Consumer<moq_mux::catalog::hang::Wire> {
        let track = broadcast
            .track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME)
            .unwrap();
        let mut catalogs = moq_mux::catalog::Consumer::<RosCatalogExt>::hang(track);
        loop {
            let snapshot = catalogs.next().await.unwrap().unwrap();
            let found = snapshot.value.video.renditions.iter().find(|(_, config)| {
                size.is_none_or(|(width, height)| {
                    config.coded_width == Some(width) && config.coded_height == Some(height)
                })
            });
            if let Some((name, config)) = found {
                let wire = moq_mux::catalog::hang::Wire::try_from(config).unwrap();
                let track = broadcast
                    .track(name)
                    .unwrap()
                    .subscribe(None)
                    .await
                    .unwrap();
                return moq_mux::container::Consumer::new(track, wire);
            }
        }
    }

    async fn until(mut done: impl FnMut() -> bool) {
        while !done() {
            tokio::time::sleep(std::time::Duration::from_millis(5)).await;
        }
    }

    const MEDIA_TEST_LIMIT: std::time::Duration = std::time::Duration::from_secs(20);

    #[derive(Default)]
    struct WakeCount(std::sync::atomic::AtomicUsize);

    impl WakeCount {
        fn get(&self) -> usize {
            self.0.load(std::sync::atomic::Ordering::SeqCst)
        }
    }

    impl std::task::Wake for WakeCount {
        fn wake(self: Arc<Self>) {
            self.0.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        }
    }

    /// Raw topics never request the uplink estimate, and never take from or
    /// wake a media encoder sharing it, even when they outrank video.
    #[tokio::test(flavor = "multi_thread")]
    async fn raw_topics_leave_the_bandwidth_estimate_to_media() {
        use std::task::Poll;

        tokio::time::timeout(MEDIA_TEST_LIMIT, async {
            let rate = moq_net::bandwidth::Rate::from_bps(5_000_000);
            let estimate = moq_net::bandwidth::Producer::new();
            estimate.set(Some(rate)).unwrap();
            let allocator = moq_net::bandwidth::Allocator::new(estimate.consume());

            let origin = moq_tokio::origin::spawn();
            let route = origin
                .route("robot", moq_net::origin::RouteOptions::default())
                .unwrap();
            let qos = rustdds::QosPolicyBuilder::new().build();
            let names = ["/cmd_vel", "/tf", "/scan", "/points", "/camera/front"];
            let mut raw = names.map(|name| {
                let policy = track_policy(name, &qos, 1200, None);
                let info =
                    moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO);
                (
                    policy.priority,
                    create_topic_track(route.broadcast(), name, &policy, info).unwrap(),
                )
            });
            assert!(raw.iter().any(|(priority, _)| *priority > 60));
            // An image topic also gets an on-demand encoder on the allocator.
            let media = MediaRig::with_allocator(
                MediaKind::RawImage,
                &join_schema("sensor_msgs/msg/Image"),
                allocator.clone(),
            );
            assert_eq!(media.ingress.queue.take_demand(), MediaDemand::Idle);
            assert!(raw.iter().all(|(_, track)| !track.demand().wanted()));
            assert!(!estimate.demand().wanted(), "idle topics request nothing");

            let broadcast = origin.consume().request("robot", None).await.unwrap();
            let mut viewers = Vec::new();
            for name in names {
                let track = broadcast.track(&topic_track_name(name)).unwrap();
                viewers.push(track.subscribe(None).await.unwrap());
            }
            let clock = moq_mux::Clock::new();
            let mut timestamp = MonotonicTimestamp::with_clock(clock);
            let mut publish = || {
                for (_, track) in &mut raw {
                    assert!(track.demand().wanted());
                    let payload = Bytes::from(vec![0u8; 64 * 1024]);
                    track
                        .write_frame(moq_net::frame::Frame::new(
                            timestamp.next().unwrap(),
                            payload,
                        ))
                        .unwrap();
                }
            };
            publish();
            assert!(!estimate.demand().wanted(), "raw topics request nothing");

            let video = route
                .broadcast()
                .create_track("video", moq_net::track::Info::default().with_priority(60))
                .unwrap();
            let _video_viewer = broadcast
                .track("video")
                .unwrap()
                .subscribe(None)
                .await
                .unwrap();
            let reservation = allocator.reserve(&video.demand(), rate);
            assert!(estimate.demand().wanted());
            assert_eq!(reservation.rate(), Some(rate));

            let wakes = Arc::new(WakeCount::default());
            let waiter = kio::Waiter::new(wakes.clone().into());
            let mut slice = reservation.consume();
            assert!(matches!(
                slice.poll_changed(&waiter),
                Poll::Ready(Ok(Some(granted))) if granted == rate
            ));
            assert!(slice.poll_changed(&waiter).is_pending());
            let armed = wakes.get();
            for _ in 0..50 {
                publish();
            }
            assert_eq!(wakes.get(), armed, "raw samples woke the encoder");
            assert!(slice.poll_changed(&waiter).is_pending());
            assert_eq!(reservation.rate(), Some(rate));

            // The same waiter does fire when the estimate really moves.
            let lower = moq_net::bandwidth::Rate::from_bps(3_000_000);
            estimate.set(Some(lower)).unwrap();
            assert!(wakes.get() > armed);
            assert!(matches!(
                slice.poll_changed(&waiter),
                Poll::Ready(Ok(Some(granted))) if granted == lower
            ));
        })
        .await
        .unwrap();
    }

    /// One latched image reaches a viewer that subscribes after it was sent, a
    /// resolution change is rediscoverable, and the encoded access units pass
    /// through `CompressedVideo` unchanged, even behind a malformed sample.
    #[tokio::test(flavor = "multi_thread")]
    async fn raw_images_encode_on_demand_and_pass_through_unchanged() {
        tokio::time::timeout(MEDIA_TEST_LIMIT, async {
            let schema = join_schema("sensor_msgs/msg/Image");
            let rig = MediaRig::new(MediaKind::RawImage, &schema);
            assert_eq!(rig.ingress.queue.take_demand(), MediaDemand::Idle);

            let broadcast = rig.broadcast().await;
            let waiting = tokio::spawn({
                let broadcast = broadcast.clone();
                async move { open_rendition(&broadcast, Some((320, 240))).await }
            });
            rig.wait_for_demand(true).await;
            rig.ingress.send(&image_cdr(&schema, 320, 240));
            let mut reader = waiting.await.unwrap();
            let encoded = next_container_frame(&mut reader)
                .await
                .expect("latched image");
            rig.ingress.send(&image_cdr(&schema, 640, 480));
            let mut resized = open_rendition(&broadcast, Some((640, 480))).await;
            assert!(next_container_frame(&mut resized).await.is_some());
            drop((reader, resized, broadcast));
            rig.wait_for_demand(false).await;

            let schema = join_schema("foxglove_msgs/msg/CompressedVideo");
            let rig = MediaRig::new(MediaKind::CompressedVideo, &schema);
            let sample = |data: &[u8]| {
                let value = serde_json::json!({
                    "timestamp": {"sec": 1, "nanosec": 2},
                    "frame_id": "front",
                    "data": {"offset": 0, "length": data.len()},
                    "format": "h264",
                });
                media_cdr(&schema, &value, data)
            };
            let broadcast = rig.broadcast().await;
            let waiting = tokio::spawn(async move { open_rendition(&broadcast, None).await });
            rig.wait_for_demand(true).await;
            rig.ingress.send(&sample(&encoded));
            let mut reader = waiting.await.unwrap();
            let first = next_container_frame(&mut reader)
                .await
                .expect("passthrough");
            assert_eq!(first, encoded);
            rig.ingress.send(&sample(b"not a video access unit"));
            rig.ingress.send(&sample(&encoded));
            let second = next_container_frame(&mut reader).await.expect("recovered");
            assert_eq!(second, encoded);
        })
        .await
        .expect("media flowed in time");
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn media_catalog_stamps_frame_id_before_first_rendition() {
        let schema = join_schema("sensor_msgs/msg/Image");
        let rig = MediaRig::new(MediaKind::RawImage, &schema);
        let broadcast = rig.broadcast().await;
        let catalog_track = broadcast
            .track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME)
            .unwrap();
        let mut catalogs = moq_mux::catalog::Consumer::<RosCatalogExt>::hang(catalog_track);
        let catalog_wait = tokio::spawn(async move { catalogs.next().await });
        let waiting = tokio::spawn({
            let broadcast = broadcast.clone();
            async move { open_rendition(&broadcast, Some((320, 240))).await }
        });
        rig.wait_for_demand(true).await;
        rig.ingress.send(&image_cdr(&schema, 320, 240));
        let snapshot = tokio::time::timeout(MEDIA_TEST_LIMIT, catalog_wait)
            .await
            .unwrap()
            .unwrap()
            .unwrap()
            .unwrap();
        assert_eq!(snapshot.value.ext.ros.unwrap().frame_id, "front");
        drop(waiting.await.unwrap());
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn unsupported_depth_finishes_media_catalog() {
        let schema = join_schema("sensor_msgs/msg/Image");
        let rig = MediaRig::new(MediaKind::RawImage, &schema);
        let broadcast = rig.broadcast().await;
        let catalog_track = broadcast
            .track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME)
            .unwrap();
        let mut catalogs = moq_mux::catalog::Consumer::<RosCatalogExt>::hang(catalog_track);
        rig.wait_for_demand(true).await;
        rig.ingress.send(&depth_image_cdr(&schema, "16UC1"));
        until(|| rig.ingress.unsupported.load(Ordering::Acquire)).await;
        while catalogs.next().await.unwrap().is_some() {}

        let mut schemas = SchemaCatalog::new();
        ensure_join_media_schemas(&mut schemas).unwrap();
        schemas
            .insert_msg(
                "sensor_msgs/msg/CompressedImage",
                "std_msgs/Header header\nstring format\nuint8[] data",
            )
            .unwrap();
        let schema = schemas.compiled("sensor_msgs/msg/CompressedImage").unwrap();
        let rig = MediaRig::new(MediaKind::JpegImage, &schema);
        let broadcast = rig.broadcast().await;
        let catalog_track = broadcast
            .track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME)
            .unwrap();
        let mut catalogs = moq_mux::catalog::Consumer::<RosCatalogExt>::hang(catalog_track);
        rig.wait_for_demand(true).await;
        let payload = schema
            .encode_base64(
                &serde_json::json!({
                    "header": {"stamp": {"sec": 1, "nanosec": 2}, "frame_id": "depth"},
                    "format": "png",
                    "data": base64::engine::general_purpose::STANDARD.encode([137u8, 80, 78, 71]),
                })
                .to_string(),
            )
            .unwrap();
        rig.ingress.send(&payload);
        until(|| rig.ingress.unsupported.load(Ordering::Acquire)).await;
        while catalogs.next().await.unwrap().is_some() {}
    }

    /// Every video and audio rendition the next catalog lists.
    async fn renditions(catalogs: &mut MediaCatalogs) -> BTreeSet<String> {
        let catalog = catalogs.next().await.unwrap().unwrap().value;
        let video = catalog.video.renditions.into_keys();
        video.chain(catalog.audio.renditions.into_keys()).collect()
    }

    fn catalogs(broadcast: &moq_net::broadcast::Consumer) -> MediaCatalogs {
        let name = moq_mux::catalog::hang::Catalog::DEFAULT_NAME;
        MediaCatalogs::hang(broadcast.track(name).unwrap())
    }

    /// An image nobody subscribed to, and the encoder opened to announce it, are
    /// gone once the last catalog reader leaves. The next viewer gets another
    /// track, since a relay may still hold the first one's groups.
    #[tokio::test(flavor = "multi_thread")]
    async fn idle_media_keeps_no_image_or_encoder() {
        struct Tracked(Vec<u8>, #[allow(dead_code)] Arc<()>);
        impl AsRef<[u8]> for Tracked {
            fn as_ref(&self) -> &[u8] {
                &self.0
            }
        }

        tokio::time::timeout(MEDIA_TEST_LIMIT, async {
            let schema = join_schema("sensor_msgs/msg/Image");
            let rig = MediaRig::new(MediaKind::RawImage, &schema);
            let broadcast = rig.broadcast().await;
            for expected in ["video", "video.g2"] {
                let mut viewer = catalogs(&broadcast);
                rig.wait_for_demand(true).await;

                let alive = Arc::new(());
                let image = Tracked(image_cdr(&schema, 320, 240), alive.clone());
                rig.ingress.queue.push(MediaSample {
                    payload: Bytes::from_owner(image),
                    timestamp_micros: rig.ingress.clock.now().value(),
                    overflowed: false,
                });
                // Nobody subscribes to the track, yet it stays discoverable.
                while renditions(&mut viewer).await != BTreeSet::from([expected.to_owned()]) {}
                assert_eq!(Arc::strong_count(&alive), 2, "the image waits for a viewer");
                assert_eq!(rig.ingress.queue.take_demand(), MediaDemand::Active);

                drop(viewer);
                until(|| Arc::strong_count(&alive) == 1).await;
                rig.wait_for_demand(false).await;
                let gone = broadcast.track(expected).unwrap().subscribe(None).await;
                if let Ok(mut track) = gone {
                    assert!(
                        matches!(track.recv_group().await, Ok(None)),
                        "{expected} ended"
                    );
                }
            }
        })
        .await
        .expect("media was released in time");
    }

    // Poll ingress in the gap between the worker polling demand and polling
    // its queue. The worker must be the one to request the only latched image.
    #[tokio::test]
    async fn ingress_waits_for_the_worker_before_replaying() {
        let schema = join_schema("sensor_msgs/msg/Image");
        let rig = MediaRig::new(MediaKind::RawImage, &schema);
        use futures_util::FutureExt;
        let catalog = rig
            .local
            .track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME)
            .unwrap();
        let visit = || catalog.subscribe(None).now_or_never().unwrap().unwrap();
        let first = visit();
        rig.ingress.refresh.notified().await;
        assert_eq!(rig.ingress.queue.take_demand(), MediaDemand::Starting);
        assert_eq!(rig.ingress.queue.take_demand(), MediaDemand::Active);
        drop(first);
        rig.ingress.refresh.notified().await;

        // On this single thread the worker can't run during visit(). Ingress
        // has not observed the idle period before the viewer returns.
        let viewer = visit();
        assert_eq!(rig.ingress.queue.take_demand(), MediaDemand::Idle);
        rig.ingress.refresh.notified().await;
        assert_eq!(rig.ingress.queue.take_demand(), MediaDemand::Starting);
        assert_eq!(rig.ingress.queue.take_demand(), MediaDemand::Active);

        // This time, ingress misses the entire departure.
        drop(viewer);
        rig.ingress.refresh.notified().await;
        let _viewer = visit();
        rig.ingress.refresh.notified().await;
        assert_eq!(rig.ingress.queue.take_demand(), MediaDemand::Starting);
        assert_eq!(rig.ingress.queue.take_demand(), MediaDemand::Active);
    }

    /// Explore every interleaving through a departure, return, late push
    /// and read. Compare the single-image queue with numbered visits.
    #[test]
    fn a_quick_return_still_replays_latched_media() {
        use futures_util::FutureExt;
        // Two arrivals, one departure, two demand checks, a push and a read.
        for mut events in 0..4u32.pow(7) {
            let queue = MediaFifo::new(1);
            let mut visit = 0;
            let mut started = 0;
            let mut image = None;
            for _ in 0..7 {
                match events % 4 {
                    0 => {
                        visit += 1;
                        queue.set_wanted(visit % 2 == 1);
                        image = None;
                    }
                    1 => {
                        let expected = if visit % 2 == 0 {
                            MediaDemand::Idle
                        } else if started == visit {
                            MediaDemand::Active
                        } else {
                            started = visit;
                            MediaDemand::Starting
                        };
                        assert_eq!(queue.take_demand(), expected);
                    }
                    2 => {
                        queue.push(MediaSample {
                            payload: Bytes::new(),
                            timestamp_micros: visit,
                            overflowed: false,
                        });
                        if visit != 0 && started == visit {
                            image = Some(visit);
                        }
                    }
                    _ => {
                        let received = queue
                            .recv()
                            .now_or_never()
                            .map(|sample| sample.unwrap().timestamp_micros);
                        assert_eq!(received, image.take());
                    }
                }
                events /= 4;
            }
        }
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_codec_switch_finishes_the_old_track() {
        tokio::time::timeout(MEDIA_TEST_LIMIT, async {
            let image = join_schema("sensor_msgs/msg/Image");
            let source = MediaRig::new(MediaKind::RawImage, &image);
            let broadcast = source.broadcast().await;
            let viewer = tokio::spawn(async move { open_rendition(&broadcast, None).await });
            source.wait_for_demand(true).await;
            source.ingress.send(&image_cdr(&image, 320, 240));
            let h264 = next_container_frame(&mut viewer.await.unwrap())
                .await
                .unwrap();

            let schema = join_schema("foxglove_msgs/msg/CompressedVideo");
            let rig = MediaRig::new(MediaKind::CompressedVideo, &schema);
            let sample = |format: &str, data: &[u8]| {
                let value = serde_json::json!({
                    "timestamp": {"sec": 1, "nanosec": 2},
                    "frame_id": "front",
                    "data": {"offset": 0, "length": data.len()},
                    "format": format,
                });
                media_cdr(&schema, &value, data)
            };
            let broadcast = rig.broadcast().await;
            let viewer = tokio::spawn(async move { open_rendition(&broadcast, None).await });
            rig.wait_for_demand(true).await;
            // A source is joined mid-stream, so its first picture is no keyframe.
            rig.ingress.send(&sample("h264", b"\0\0\0\x01\x41\x9a"));
            rig.ingress.send(&sample("h264", &h264));
            let mut viewer = viewer.await.unwrap();
            let first = next_container_frame(&mut viewer).await;
            assert_eq!(first.as_ref(), Some(&h264));
            rig.ingress.send(&sample("h265", b"\0\0\0\x01\x02\x01\x80"));
            loop {
                // A clean end, where a dropped track is an error.
                if viewer.read().await.expect("the track finished").is_none() {
                    break;
                }
            }
        })
        .await
        .expect("the switch ended the old track in time");
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn unknown_audio_formats_finish_the_media_catalog() {
        tokio::time::timeout(MEDIA_TEST_LIMIT, async {
            let schema = raw_audio_schema();
            let rig = MediaRig::new(MediaKind::RawAudio, &schema);
            let broadcast = rig.broadcast().await;
            let mut viewer = catalogs(&broadcast);
            rig.wait_for_demand(true).await;
            // Four-byte samples are aligned for the `f32` this used to assume.
            let data = [1u8; 320 * 4];
            let value = serde_json::json!({
                "timestamp": {"sec": 1, "nanosec": 0},
                "data": {"offset": 0, "length": data.len()},
                "format": "pcm-s32",
                "sample_rate": 16_000,
                "number_of_channels": 1,
            });
            rig.ingress.send(&media_cdr(&schema, &value, &data));
            until(|| rig.ingress.unsupported.load(Ordering::Acquire)).await;
            while let Some(catalog) = viewer.next().await.unwrap() {
                assert!(catalog.value.audio.renditions.is_empty());
            }
        })
        .await
        .unwrap();
    }

    fn raw_audio_schema() -> moq_ros_rattle::CompiledSchema {
        let mut schemas = SchemaCatalog::new();
        ensure_join_media_schemas(&mut schemas).unwrap();
        schemas
            .insert_msg(
                "foxglove_msgs/msg/RawAudio",
                "builtin_interfaces/Time timestamp\nuint8[] data\nstring format\nuint32 sample_rate\nuint32 number_of_channels",
            )
            .unwrap();
        schemas.compiled("foxglove_msgs/msg/RawAudio").unwrap()
    }

    /// Feed `sample` at its 20 ms cadence until `count` Opus packets arrive.
    async fn listen(
        rig: &MediaRig,
        channels: u32,
        count: usize,
        mut sample: impl FnMut(usize) -> Vec<u8>,
    ) -> Vec<(u64, Bytes)> {
        let broadcast = rig.broadcast().await;
        let read = async {
            let track = broadcast
                .track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME)
                .unwrap();
            let mut catalogs = moq_mux::catalog::Consumer::<RosCatalogExt>::hang(track);
            let (config, name) = loop {
                let snapshot = catalogs.next().await.unwrap().unwrap();
                if let Some((name, config)) = snapshot.value.audio.renditions.iter().next() {
                    break (config.clone(), name.clone());
                }
            };
            assert_eq!(config.codec.to_string(), "opus");
            assert_eq!(config.channel_count, channels);
            let wire = moq_mux::catalog::hang::Wire::try_from(&config).unwrap();
            let track = broadcast
                .track(&name)
                .unwrap()
                .subscribe(None)
                .await
                .unwrap();
            let mut reader = moq_mux::container::Consumer::new(track, wire);
            let mut packets = Vec::new();
            while packets.len() < count {
                if let moq_mux::container::Read::Frame { frame, .. } =
                    reader.read().await.unwrap().expect("audio track ended")
                {
                    packets.push((frame.timestamp.as_micros().unwrap() as u64, frame.payload));
                }
            }
            packets
        };
        let feed = async {
            rig.wait_for_demand(true).await;
            let mut tick = tokio::time::interval(std::time::Duration::from_millis(20));
            let mut index = 0;
            loop {
                tick.tick().await;
                rig.ingress.send(&sample(index));
                index += 1;
            }
        };
        tokio::select! {
            packets = read => packets,
            never = feed => never,
        }
    }

    /// PCM becomes Opus on the bridge clock, a listener who returns after a
    /// pause hears live audio, and those packets pass through unchanged.
    #[tokio::test(flavor = "multi_thread")]
    async fn audio_round_trips_and_resumes_on_the_bridge_clock() {
        tokio::time::timeout(MEDIA_TEST_LIMIT, async {
            let mut schemas = SchemaCatalog::new();
            ensure_join_media_schemas(&mut schemas).unwrap();
            let pcm_schema = raw_audio_schema();
            let samples = [7u8; 320 * 2 * 2];
            let pcm = media_cdr(
                &pcm_schema,
                &serde_json::json!({
                    "timestamp": {"sec": 1, "nanosec": 0},
                    "data": {"offset": 0, "length": samples.len()},
                    "format": "pcm-s16",
                    "sample_rate": 16_000,
                    "number_of_channels": 2,
                }),
                &samples,
            );
            let rig = MediaRig::new(MediaKind::RawAudio, &pcm_schema);
            let clock = rig.ingress.clock.clone();
            let near_now = |micros: u64| clock.now().value().abs_diff(micros) < 1_000_000;
            let packets = listen(&rig, 2, 5, |_| pcm.clone()).await;
            assert!(packets.windows(2).all(|pair| pair[0].0 < pair[1].0));
            assert!(near_now(packets[4].0));

            rig.wait_for_demand(false).await;
            tokio::time::sleep(std::time::Duration::from_millis(1_500)).await;
            let resumed = listen(&rig, 2, 5, |_| pcm.clone()).await;
            let last = resumed.last().unwrap().0;
            assert!(near_now(last), "{last} is stale");

            // Some definitions add these fields, and ROS sends unset ones as zero.
            schemas
                .insert_msg(
                    "test_msgs/msg/CompressedAudio",
                    "builtin_interfaces/Time timestamp\nuint8[] data\nstring format\nuint32 sample_rate\nuint32 number_of_channels",
                )
                .unwrap();
            let schema = schemas.compiled("test_msgs/msg/CompressedAudio").unwrap();
            let rig = MediaRig::new(MediaKind::CompressedAudio, &schema);
            let sent = packets
                .iter()
                .map(|(_, packet)| packet.clone())
                .collect::<Vec<_>>();
            let received = listen(&rig, 2, 5, |index| {
                let packet = &sent[index % sent.len()];
                let value = serde_json::json!({
                    "timestamp": {"sec": 1, "nanosec": 0},
                    "format": "opus",
                    "sample_rate": 0,
                    "number_of_channels": 0,
                    "data": {"offset": 0, "length": packet.len()},
                });
                media_cdr(&schema, &value, packet)
            })
            .await;
            assert!(received.iter().all(|(_, packet)| sent.contains(packet)));
        })
        .await
        .expect("audio flowed in time");
    }

    #[test]
    fn media_routes_do_not_collide() {
        let paths = ["/arm/left_cam", "/arm_left/cam", "arm_left_cam"]
            .map(|topic| media_route_path(topic).unwrap());
        assert_eq!(BTreeSet::from(paths.clone()).len(), 3, "{paths:?}");
    }

    #[test]
    fn ros_stamps_are_unix_time() {
        let clock = moq_mux::Clock::new();
        let stamp = ros_time_json(clock.wall(), clock.now()).unwrap();
        let now = now_micros().unwrap().value() / 1_000_000;
        assert!(now.abs_diff(stamp["sec"].as_u64().unwrap()) <= 1);
    }

    /// A client that reads only `ros/*`, with no camera or audio broadcast,
    /// recovers Unix time from the published catalog.
    #[tokio::test]
    async fn catalog_clock_maps_ros_timestamps_to_unix_time() {
        let schema: serde_json::Value =
            serde_json::from_str(include_str!("../../../schemas/ros-catalog.v1.schema.json"))
                .unwrap();
        let schema = jsonschema::draft202012::new(&schema).unwrap();
        let golden: serde_json::Value = serde_json::from_str(include_str!(
            "../../../tests/fixtures/ros_catalog/valid.json"
        ))
        .unwrap();
        schema.validate(&golden).unwrap();
        for clock in [
            serde_json::json!({}),
            serde_json::json!({"unix_origin_us": -1}),
            serde_json::json!({"unix_origin_us": 1u64 << 53}),
            serde_json::json!({"unix_origin_us": 1, "wall": 1}),
        ] {
            let mut bad = golden.clone();
            bad["clock"] = clock;
            assert!(!schema.is_valid(&bad));
            assert!(CatalogDocument::from_json_bytes(&serde_json::to_vec(&bad).unwrap()).is_err());
        }

        let broadcast = moq_net::broadcast::Info::new().produce();
        let consumer = broadcast.consume();
        let info = moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO);
        let catalog_track = broadcast.create_track("catalog", info.clone()).unwrap();
        let lease_track = broadcast.create_track("lease", info).unwrap();
        let clock = moq_mux::Clock::new();
        let unix_micros = || now_micros().unwrap().value();

        let origin = catalog_clock_origin(&clock).unwrap();
        publish_catalog(
            &mut snapshot_producer(catalog_track),
            &mut MonotonicTimestamp::with_clock(clock.clone()),
            &initial_catalog(origin, Vec::new()),
        )
        .unwrap();
        let mut lease = LiveCommandBridge::new(BridgeConfig::default()).lease();
        lease.changed_at = bridge_millis(&clock);
        publish_lease_snapshot(
            &mut snapshot_producer(lease_track),
            &mut MonotonicTimestamp::with_clock(clock.clone()),
            lease,
            "test",
        )
        .unwrap();
        let published = unix_micros();

        let read = async |name: &str| {
            moq_json::snapshot::Consumer::<serde_json::Value>::new(
                consumer.track(name).unwrap(),
                moq_json::snapshot::consumer::Config::default(),
            )
            .next()
            .await
            .unwrap()
            .unwrap()
        };
        let catalog = read("catalog").await;
        schema.validate(&catalog.value).unwrap();
        let clock = decode_remote_catalog(catalog.value)
            .unwrap()
            .clock
            .expect("the host's wall clock is set");
        let lease = read("lease").await;
        let changed_at = lease.value["changed_at"].as_u64().unwrap() * 1_000;
        let frame = lease.at.as_micros().unwrap() as u64;
        for bridge in [changed_at, frame] {
            // Far below the ten seconds that the clock starts at.
            let unix = clock.unix_micros(bridge).unwrap();
            assert!(
                unix.abs_diff(published) < 1_000_000,
                "{unix} vs {published}"
            );
        }
    }

    fn direct_camera() -> moq_ros_dds::CatalogCamera {
        moq_ros_dds::CatalogCamera {
            name: "front".into(),
            track: "cam/front.hang".into(),
            source_kind: Some("device".into()),
            source: Some("/dev/video0".into()),
        }
    }

    /// A capture lists its scaled tracks before the full-size one, whose name
    /// moq-video generates, so the default waits rather than settle for `hd`.
    #[tokio::test(flavor = "multi_thread")]
    async fn join_defaults_to_the_full_size_rendition() {
        let camera = direct_camera();
        let mut broadcast = moq_net::broadcast::Info::new().produce();
        let consumer = broadcast.consume();
        let mut catalog = moq_mux::catalog::Producer::<RosCatalogExt>::new(
            &mut broadcast,
            moq_mux::catalog::Config::default()
                .with_catalog(hang::catalog::Catalog::<RosCatalogExt>::default()),
        )
        .unwrap();
        let mut list = |name: &str, width, height| {
            let mut config = hang::catalog::VideoConfig::new(hang::catalog::VideoCodec::VP8);
            config.coded_width = Some(width);
            config.coded_height = Some(height);
            let mut guard = catalog.modify(None).unwrap();
            guard.video.renditions.insert(name.into(), config);
            guard.commit().unwrap();
        };
        list("video/sd", 640, 360);
        list("video/hd", 904, 508);

        let sd = open_camera_catalog(&consumer, &camera, Some("sd"))
            .await
            .unwrap();
        let (sd, _catalogs) = sd.unwrap();
        assert_eq!(
            (sd.name.as_str(), sd.config.coded_width),
            ("video/sd", Some(640))
        );
        let full = open_camera_catalog(&consumer, &camera, None);
        tokio::pin!(full);
        let early = std::time::Duration::from_millis(50);
        assert!(tokio::time::timeout(early, &mut full).await.is_err());
        list("0.avc3", 1280, 720);
        let (full, _catalogs) = tokio::time::timeout(MEDIA_TEST_LIMIT, full)
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        assert_eq!(
            (full.name.as_str(), full.config.coded_width),
            ("0.avc3", Some(1280))
        );
    }

    #[test]
    fn parses_join_rendition() {
        let join = |args: &[&str]| {
            parse_args(
                ["join", "https://relay.example"]
                    .iter()
                    .chain(args)
                    .copied(),
            )
        };
        let rendition = |args: &[&str]| match join(args).unwrap() {
            Command::Join { rendition, .. } => rendition,
            other => panic!("{other:?}"),
        };
        assert_eq!(rendition(&[]), None);
        assert_eq!(rendition(&["--rendition", "sd"]).as_deref(), Some("sd"));
        for bad in ["", "--decode-image", "video/sd"] {
            let error = join(&["--rendition", bad]).unwrap_err();
            assert_eq!(error.to_string(), "unexpected argument invalid --rendition");
        }
        assert!(matches!(
            join(&["--rendition"]),
            Err(CliError::MissingValue("--rendition"))
        ));
        assert!(HELP.contains("--rendition"));
    }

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
    fn root_prefix_includes_excludes_and_overrides_entire_segments() {
        let config = BridgeConfigFile::parse(
            r#"
            include_prefixes = ["/"]
            exclude_prefixes = ["/private"]
            [topic_overrides."/"]
            priority = 1
            [topic_overrides."/scan"]
            priority = 2
        "#,
        )
        .unwrap();
        assert!(config.allows_topic("/scan"));
        assert!(!config.allows_topic("/private/x"));
        assert!(config.allows_topic("/private2"));
        assert_eq!(config.override_for("/scan/raw").priority, Some(2));
        assert_eq!(config.override_for("/scanner").priority, Some(1));
        assert!(
            !BridgeConfigFile::parse(r#"exclude_prefixes = ["/"]"#)
                .unwrap()
                .allows_topic("/scan")
        );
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
        let join = parse_args(["join", "https://relay.example", "--decode-image"]).unwrap();
        assert!(matches!(
            join,
            Command::Join {
                decode_image: true,
                ..
            }
        ));
    }

    #[test]
    fn built_in_join_media_schemas_encode_ros_fields() {
        let mut schemas = SchemaCatalog::new();
        ensure_join_media_schemas(&mut schemas).unwrap();
        let video = schemas
            .compiled("foxglove_msgs/msg/CompressedVideo")
            .expect("compressed video schema");
        let blobs = [1, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        let encoded = media_cdr(
            &video,
            &serde_json::json!({
                "timestamp": {"sec": 1, "nanosec": 2},
                "frame_id": "front",
                "data": {"offset": 0, "length": 2},
                "format": "h264"
            }),
            &blobs,
        );
        let mut expected = vec![0, 1, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0];
        expected.extend(b"\x06\0\0\0front\0\0\0\x02\0\0\0\x01\x02\0\0\x05\0\0\0h264\0");
        assert_eq!(encoded, expected);
        let image = schemas.compiled("sensor_msgs/msg/Image").unwrap();
        let encoded = media_cdr(
            &image,
            &serde_json::json!({
                "header": {"stamp": {"sec": 1, "nanosec": 2}, "frame_id": "front"},
                "height": 2,
                "width": 2,
                "encoding": "rgba8",
                "is_bigendian": 0,
                "step": 8,
                "data": {"offset": 0, "length": 16}
            }),
            &blobs,
        );
        assert!(encoded.ends_with(&blobs));
    }

    /// A 4K `rgb8` image is over the codec's 16 MiB JSON bound as base64. It is
    /// decoded without a copy of its pixels, and reaches a viewer.
    #[tokio::test(flavor = "multi_thread")]
    async fn outbound_4k_images_are_not_dropped() {
        tokio::time::timeout(MEDIA_TEST_LIMIT, async {
            let (width, height) = (3840, 2160);
            let schema = join_schema("sensor_msgs/msg/Image");
            let sample = Bytes::from(image_cdr(&schema, width, height));
            let value = media::decode_message(&schema, &sample).unwrap();
            let image = media::decode_raw_image(&value, &sample).unwrap();
            let pixels = (width * height * 3) as usize;
            assert_eq!((image.width, image.height), (width, height));
            assert_eq!(image.data.len(), pixels);
            assert!(image.data.iter().all(|byte| *byte == 90));
            assert_eq!(
                image.data.as_ptr(),
                sample[sample.len() - pixels..].as_ptr()
            );

            let rig = MediaRig::new(MediaKind::RawImage, &schema);
            let broadcast = rig.broadcast().await;
            let waiting =
                tokio::spawn(
                    async move { open_rendition(&broadcast, Some((width, height))).await },
                );
            rig.wait_for_demand(true).await;
            rig.ingress.send(&sample);
            let mut reader = waiting.await.unwrap();
            assert!(next_container_frame(&mut reader).await.is_some());
        })
        .await
        .expect("a 4K image flowed in time");
    }

    /// What `join --decode-image` writes for a decoded surface holds its exact
    /// pixels at sizes whose base64 is over the codec's 16 MiB JSON bound.
    #[test]
    fn inbound_decoded_images_are_not_dropped() {
        let schema = join_schema("sensor_msgs/msg/Image");
        for (width, height) in [(2560, 1440), (3840, 2160)] {
            let luma = (width * height) as usize;
            let planes = (0..luma * 3 / 2).map(|at| (at % 251) as u8).collect();
            let size = moq_video::Size::new(width, height);
            let surface = moq_video::Surface::I420(moq_video::I420::new(size, planes).unwrap());
            let rgba = surface
                .to_rgba(&moq_video::convert::Config::default())
                .unwrap();
            let stamp = serde_json::json!({"sec": 1, "nanosec": 2_000});
            let value = rgba_image_json(&rgba, stamp, "front");
            let encoded = Bytes::from(media_cdr(&schema, &value, rgba.data()));
            let value = media::decode_message(&schema, &encoded).unwrap();
            assert_eq!(media::frame_id(&value), Some("front"));
            let image = media::decode_raw_image(&value, &encoded).unwrap();
            assert_eq!(image.timestamp_micros, 1_000_002);
            assert_eq!((image.width, image.height), (width, height));
            assert_eq!((image.encoding.as_str(), image.step), ("rgba8", width * 4));
            assert!(image.data == rgba.data());
        }
    }

    #[test]
    fn oversized_media_is_dropped_and_malformed_media_is_an_error() {
        let schema = moq_ros_rattle::CompiledSchema::new(
            "example/msg/Pair",
            "uint8[] first\nuint8[] second\n",
            "",
        )
        .unwrap();
        let blobs = vec![0; 32 * 1024 * 1024];
        let pair = |second: usize| {
            serde_json::json!({
                "first": {"offset": 0, "length": blobs.len()},
                "second": {"offset": 0, "length": second},
            })
        };
        let fits = encode_media(&schema, &pair(1), &blobs).unwrap();
        assert_eq!(fits.unwrap().len(), 4 + 4 + blobs.len() + 4 + 1);
        assert!(
            encode_media(&schema, &pair(blobs.len()), &blobs)
                .unwrap()
                .is_none()
        );
        assert!(encode_media(&schema, &pair(blobs.len() + 1), &blobs).is_err());
    }

    #[test]
    fn parses_media_options_without_leaking_device_values() {
        let up = parse_args([
            "up",
            "https://relay.example",
            "--camera",
            "front:/dev/video0",
            "--camera",
            "rear:/dev/video1",
        ])
        .unwrap();
        assert!(
            matches!(up, Command::Up { cameras, .. } if cameras.iter().map(|camera| camera.name.as_str()).collect::<Vec<_>>() == ["front", "rear"])
        );
        assert!(parse_args(["up", "https://relay.example", "--camera", "bad"]).is_err());
    }

    #[test]
    fn command_schema_matches_decoder() {
        let schema =
            serde_json::from_str(include_str!("../../../schemas/ros-command.v1.schema.json"))
                .unwrap();
        let validator = jsonschema::draft202012::new(&schema).unwrap();
        for (valid, fixtures) in [
            (
                true,
                include_str!("../../../tests/fixtures/ros_command/valid.jsonl"),
            ),
            (
                false,
                include_str!("../../../tests/fixtures/ros_command/invalid.jsonl"),
            ),
        ] {
            for line in fixtures.lines() {
                let value: serde_json::Value = serde_json::from_str(line).unwrap();
                assert_eq!(validator.is_valid(&value), valid, "schema: {line}");
                let decoded = decode_command(line.as_bytes(), ".ros/cmd/operator", "test");
                assert_eq!(decoded.is_ok(), valid, "decoder: {line}");
                if let Ok(command) = decoded {
                    assert_eq!(command.grant_id, value["grant_id"].as_u64());
                    assert_eq!(
                        command.expected_lease_epoch,
                        value["expected_lease_epoch"].as_u64()
                    );
                }
            }
        }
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
    fn dds_domain_allocator_reserves_exclusive_ports_below_ephemeral_range() {
        use std::io::ErrorKind;
        use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};

        assert_eq!(test_dds::reservation_port(test_dds::FIRST_DOMAIN), 10_148);
        assert_eq!(
            test_dds::reservation_port(test_dds::FIRST_DOMAIN + test_dds::DOMAIN_COUNT - 1),
            32_398
        );
        // Even participant 119's reservation port for domain 99 stays below Linux's ephemeral range (32768..60999).
        assert!(
            test_dds::reservation_port(test_dds::FIRST_DOMAIN + test_dds::DOMAIN_COUNT - 1)
                < 32_768
        );

        let first = test_dds::claim_dds_domain();
        let second = test_dds::claim_dds_domain();
        assert!((10..100).contains(&first.id()));
        assert!((10..100).contains(&second.id()));
        assert_ne!(first.id(), second.id());

        // While reserved, the exact participant-119 loopback UDP socket cannot be bound again.
        let direct = UdpSocket::bind(SocketAddrV4::new(
            Ipv4Addr::LOCALHOST,
            test_dds::reservation_port(first.id()),
        ))
        .unwrap_err();
        assert_eq!(direct.kind(), ErrorKind::AddrInUse);

        // Exhausting the candidate pool must fail clearly instead of sharing a domain.
        let pool = [first.id(), second.id()];
        for start in 0..pool.len() {
            let err = test_dds::try_claim_dds_domain_from(&pool, start).unwrap_err();
            assert_eq!(err.kind(), ErrorKind::AddrInUse);
        }
        drop((first, second));

        // Probe wrap-around, exhaustion, and drop-to-release on private OS-assigned
        // loopback ports so concurrent tests scanning 10..100 cannot race this check.
        let hold_a = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let hold_b = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let port_a = hold_a.local_addr().unwrap().port();
        let port_b = hold_b.local_addr().unwrap().port();
        let private_pool = [(10, port_a), (11, port_b)];
        for start in 0..private_pool.len() {
            assert_eq!(
                test_dds::try_claim_from_ports(&private_pool, start)
                    .unwrap_err()
                    .kind(),
                ErrorKind::AddrInUse
            );
        }
        drop(hold_a);
        // Start at busy slot 1 to verify wrap-around claims freed slot 0.
        let claimed = test_dds::try_claim_from_ports(&private_pool, 1).unwrap();
        assert_eq!(claimed.id(), 10);
        assert_eq!(
            UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, port_a))
                .unwrap_err()
                .kind(),
            ErrorKind::AddrInUse
        );
        drop(claimed);
        assert!(UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, port_a)).is_ok());
        drop(hold_b);

        // Concurrent claims across threads must all receive distinct domains.
        let claimed: Vec<u32> = std::thread::scope(|scope| {
            let handles: Vec<_> = (0..16)
                .map(|_| scope.spawn(test_dds::claim_dds_domain))
                .collect();
            let guards: Vec<_> = handles.into_iter().map(|h| h.join().unwrap()).collect();
            let ids: Vec<u32> = guards.iter().map(test_dds::ClaimedDomain::id).collect();
            drop(guards);
            ids
        });
        let unique: BTreeSet<u32> = claimed.iter().copied().collect();
        assert_eq!(unique.len(), claimed.len());
    }

    #[test]
    fn claimed_dds_domains_do_not_discover_each_other() {
        let domain_a = test_dds::claim_dds_domain();
        let domain_b = test_dds::claim_dds_domain();
        assert_ne!(domain_a.id(), domain_b.id());

        let writer_node = moq_ros_dds::open_rtps_participant(&domain_a.dds_config()).unwrap();
        let same_domain = moq_ros_dds::open_rtps_participant(&domain_a.dds_config()).unwrap();
        let foreign_domain = moq_ros_dds::open_rtps_participant(&domain_b.dds_config()).unwrap();

        let topic_name = format!("rt/isolation_probe_{}", std::process::id());
        let ty = "std_msgs::msg::dds_::String_".to_owned();
        let qos = remote_topic_qos(Some("volatile"), Some("reliable"), Some(8));

        let writer_topic = writer_node
            .create_topic(
                topic_name.clone(),
                ty.clone(),
                &qos,
                rustdds::TopicKind::NoKey,
            )
            .unwrap();
        let _writer = writer_node
            .create_publisher(&qos)
            .unwrap()
            .create_datawriter_no_key::<Vec<u8>, RawCdrAdapter>(&writer_topic, Some(qos.clone()))
            .unwrap();

        for node in [&same_domain, &foreign_domain] {
            let topic = node
                .create_topic(
                    topic_name.clone(),
                    ty.clone(),
                    &qos,
                    rustdds::TopicKind::NoKey,
                )
                .unwrap();
            let _reader = node
                .create_subscriber(&qos)
                .unwrap()
                .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos.clone()))
                .unwrap();
        }

        // RustDDS repeats its announcement every 10 s, so allow for a lost one.
        let start = Instant::now();
        while !same_domain
            .discovered_writers()
            .iter()
            .any(|w| w.publication_topic_data.topic_name == topic_name)
        {
            assert!(
                start.elapsed() < std::time::Duration::from_secs(20),
                "same-domain participant did not discover writer"
            );
            std::thread::sleep(std::time::Duration::from_millis(20));
        }

        assert!(
            !foreign_domain
                .discovered_writers()
                .iter()
                .any(|w| w.publication_topic_data.topic_name == topic_name),
            "foreign-domain participant discovered writer from domain {} in domain {}",
            domain_a.id(),
            domain_b.id()
        );
    }
}
