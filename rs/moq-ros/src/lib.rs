//! Command-line surface for the zero-config ROS bridge.

use bytes::Bytes;
use moq_ros_dds::{
    DdsConfig, RawCdrAdapter, SchemaCatalog, dds_topic_name, dds_type_name, ros_topic_name,
    ros_type_name,
};
use rustdds::dds::qos::HasQoSPolicy;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};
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
        if !matches!(scheme, "http" | "https" | "quic" | "moq")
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
}
impl fmt::Display for CliError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidUrl => f.write_str("URL must use http://, https://, quic://, or moq://"),
            Self::MissingValue(option) => write!(f, "missing value for {option}"),
            Self::UnknownArgument(value) => write!(f, "unexpected argument {value}"),
            Self::Config { path, source } => write!(f, "{}: {source}", path.display()),
            Self::ConfigText { path, message } => write!(f, "{}: {message}", path.display()),
            Self::Session(message) => f.write_str(message),
            Self::Dds(error) => error.fmt(f),
            Self::Schema(error) => error.fmt(f),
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

fn now_millis() -> Result<moq_net::Timestamp, CliError> {
    let elapsed = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_err(|error| CliError::Session(format!("clock before UNIX_EPOCH: {error}")))?;
    moq_net::Timestamp::from_millis(
        elapsed.as_millis().try_into().map_err(|_| {
            CliError::Session("wall clock is outside the MoQ timestamp range".into())
        })?,
    )
    .map_err(|error| CliError::Session(format!("invalid MoQ timestamp: {error}")))
}

fn session_error(error: impl fmt::Display) -> CliError {
    CliError::Session(error.to_string())
}

fn load_runtime(config: Option<PathBuf>) -> Result<(DdsConfig, SchemaCatalog, bool), CliError> {
    let config_file = config.map(BridgeConfigFile::read).transpose()?;
    let dds = DdsConfig::from_env()?;
    let schemas = if std::env::var_os("AMENT_PREFIX_PATH").is_some() {
        SchemaCatalog::from_env()?
    } else {
        SchemaCatalog::new()
    };
    Ok((dds, schemas, config_file.is_some()))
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
    let name = topic.trim_start_matches('/').replace('/', "~");
    if name.is_empty() {
        "topic-root".into()
    } else {
        format!("topic-{name}")
    }
}

fn topic_qos() -> rustdds::QosPolicies {
    rustdds::QosPolicyBuilder::new().build()
}

fn remote_topic_qos(durability: Option<&str>) -> rustdds::QosPolicies {
    let mut builder = rustdds::QosPolicyBuilder::new();
    if durability == Some("transient_local") {
        builder = builder.durability(rustdds::dds::qos::policy::Durability::TransientLocal);
    }
    builder.build()
}

const MAX_REMOTE_TOPICS: usize = 4096;
const MAX_LOCAL_TOPICS: usize = 4096;

type RawCdrReader = rustdds::no_key::DataReader<Vec<u8>, RawCdrAdapter>;

struct LiveTopic {
    qos: rustdds::QosPolicies,
    topic: rustdds::Topic,
    track: moq_net::track::Producer,
    reader: Option<RawCdrReader>,
}

#[derive(Debug, Deserialize)]
struct RemoteCatalog {
    #[serde(default)]
    topics: Vec<RemoteTopic>,
}

#[derive(Debug, Deserialize)]
struct RemoteTopic {
    topic: String,
    type_name: String,
    type_hash: String,
    track: String,
    #[serde(default)]
    durability: Option<String>,
}

fn decode_remote_catalog(value: serde_json::Value) -> Result<RemoteCatalog, CliError> {
    let remote: RemoteCatalog = serde_json::from_value(value).map_err(session_error)?;
    if remote.topics.len() > MAX_REMOTE_TOPICS {
        return Err(CliError::Session(
            "remote catalog topic limit exceeded".into(),
        ));
    }
    Ok(remote)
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
        Command::Up { url, token, config } => {
            let (dds, schemas, config_loaded) = load_runtime(config)?;
            let rtps = moq_ros_dds::open_rtps_participant(&dds)?;
            let origin = moq_tokio::origin::spawn();
            let route = origin
                .route("ros", moq_net::origin::RouteOptions::default())
                .map_err(session_error)?;
            let info = moq_net::track::Info::default()
                .with_timescale(moq_net::Timescale::MILLI)
                .with_compression(moq_net::track::Compression::Deflate);
            let track = route
                .broadcast()
                .create_track("catalog", info)
                .ok_or_else(|| CliError::Session("catalog track already exists".into()))?;
            let timestamp = now_millis()?;
            let mut catalog = moq_json::snapshot::Producer::new(track, Default::default());
            let subscriber = rtps
                .create_subscriber(&topic_qos())
                .map_err(session_error)?;
            let mut live_topics = std::collections::BTreeMap::<String, LiveTopic>::new();
            let mut catalog_topics = Vec::new();
            catalog
                .update(
                    &serde_json::json!({
                        "domain_id": dds.domain_id,
                        "schemas": schemas.len(),
                        "config": config_loaded,
                    }),
                    timestamp,
                )
                .map_err(session_error)?;
            let mut client = moq_tokio::connect::Config::default()
                .init(Default::default())
                .map_err(session_error)?;
            if let Some(credentials) = token_credentials(token)? {
                client = client.with_credentials(credentials);
            }
            let connection = client
                .with_publisher(&origin)
                .connect(Url::parse(url.as_str()).map_err(session_error)?)
                .await
                .map_err(session_error)?;
            println!(
                "moq-ros up connected {} domain={} schemas={}",
                url.redacted(),
                dds.domain_id,
                schemas.len()
            );
            loop {
                for discovered in rtps.discovered_topics() {
                    let Some(remote_name) = ros_topic_name(discovered.topic_name()) else {
                        continue;
                    };
                    if live_topics.contains_key(&remote_name) {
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
                    let discovered_qos = discovered.topic_data.qos();
                    let topic = rtps
                        .create_topic(
                            discovered.topic_name().clone(),
                            discovered.type_name().clone(),
                            &discovered_qos,
                            rustdds::TopicKind::NoKey,
                        )
                        .map_err(session_error)?;
                    let track = route
                        .broadcast()
                        .create_track(
                            topic_track_name(&remote_name),
                            moq_net::track::Info::default()
                                .with_timescale(moq_net::Timescale::MILLI)
                                .with_compression(moq_net::track::Compression::Deflate),
                        )
                        .ok_or_else(|| {
                            CliError::Session("DDS topic track already exists".into())
                        })?;
                    catalog_topics.push(serde_json::json!({
                        "topic": remote_name,
                        "type_name": type_name,
                        "type_hash": schema.type_hash,
                        "track": topic_track_name(&remote_name),
                        "durability": discovered_qos.durability().map(|durability| match durability {
                            rustdds::dds::qos::policy::Durability::TransientLocal => "transient_local",
                            _ => "volatile",
                        }),
                    }));
                    live_topics.insert(
                        remote_name,
                        LiveTopic {
                            qos: discovered_qos,
                            topic,
                            track,
                            reader: None,
                        },
                    );
                }
                catalog
                    .update(
                        &serde_json::json!({
                            "domain_id": dds.domain_id,
                            "schemas": schemas.len(),
                            "config": config_loaded,
                            "topics": catalog_topics,
                        }),
                        now_millis()?,
                    )
                    .map_err(session_error)?;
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
                    while let Some(sample) = reader.take_next_sample().map_err(session_error)? {
                        live.track
                            .write_frame(moq_net::frame::Frame::new(
                                now_millis()?,
                                Bytes::from(sample.into_value()),
                            ))
                            .map_err(session_error)?;
                    }
                }
                tokio::select! {
                    result = connection.closed() => {
                        result.map_err(session_error)?;
                        break;
                    }
                    _ = tokio::time::sleep(std::time::Duration::from_millis(20)) => {}
                }
            }
            Ok(())
        }
        Command::Join {
            url,
            prefix,
            config,
        } => {
            let (dds, schemas, _config_loaded) = load_runtime(config)?;
            let rtps = moq_ros_dds::open_rtps_participant(&dds)?;
            let origin = moq_tokio::origin::spawn();
            let consumer = origin.consume();
            let client = moq_tokio::connect::Config::default()
                .init(Default::default())
                .map_err(session_error)?;
            let connection = client
                .with_subscriber(origin)
                .connect(Url::parse(url.as_str()).map_err(session_error)?)
                .await
                .map_err(session_error)?;
            println!(
                "moq-ros join connected {} prefix={} domain={} schemas={}",
                url.redacted(),
                prefix,
                dds.domain_id,
                schemas.len()
            );
            let broadcast = consumer.request("ros", None).await.map_err(session_error)?;
            let catalog_track = broadcast.track("catalog").map_err(session_error)?;
            let mut catalog_config = moq_json::snapshot::consumer::Config::default();
            catalog_config.max_size = Some(8 * 1024 * 1024);
            let mut catalog_reader = moq_json::snapshot::Consumer::<serde_json::Value>::new(
                catalog_track,
                catalog_config,
            );
            let publisher = rtps.create_publisher(&topic_qos()).map_err(session_error)?;
            let mut tasks = Vec::new();
            let mut seen_tracks = BTreeSet::new();
            loop {
                tokio::select! {
                    snapshot = catalog_reader.next() => {
                        let Some(snapshot) = snapshot.map_err(session_error)? else {
                            break;
                        };
                        let remote = decode_remote_catalog(snapshot.value)?;
                        for entry in remote.topics {
                            if !seen_tracks.insert(entry.track.clone()) {
                                continue;
                            }
                            let Some(local_name) = local_topic_name(&prefix, &entry.topic) else {
                                eprintln!("moq-ros: skipping invalid remote topic {:?}", entry.topic);
                                continue;
                            };
                            let Some(schema) = schemas.get(&entry.type_name) else {
                                eprintln!(
                                    "moq-ros: skipping {} because {} is not installed locally",
                                    entry.topic, entry.type_name
                                );
                                continue;
                            };
                            if schema.type_hash != entry.type_hash {
                                eprintln!(
                                    "moq-ros: skipping {} because its RIHS01 hash does not match",
                                    entry.topic
                                );
                                continue;
                            }
                            let Some(dds_name) = dds_topic_name(&local_name) else {
                                eprintln!(
                                    "moq-ros: skipping {} because its local DDS topic name is invalid",
                                    entry.topic
                                );
                                continue;
                            };
                            let Some(dds_type) = dds_type_name(&entry.type_name) else {
                                eprintln!(
                                    "moq-ros: skipping {} because its ROS message type is invalid",
                                    entry.topic
                                );
                                continue;
                            };
                            let remote_qos = remote_topic_qos(entry.durability.as_deref());
                            let track = broadcast.track(&entry.track).map_err(session_error)?;
                            tasks.push(tokio::spawn(forward_remote_topic(
                                rtps.clone(),
                                publisher.clone(),
                                dds_name,
                                dds_type,
                                remote_qos,
                                track,
                            )));
                        }
                    }
                    result = connection.closed() => {
                        result.map_err(session_error)?;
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
