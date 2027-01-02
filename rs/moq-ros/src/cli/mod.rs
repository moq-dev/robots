//! Remote, zero-ROS inspection and publishing commands.
use base64::Engine;
use bytes::Bytes;
use moq_ros_dds::{
    CatalogDocument, CatalogTopic, CatalogType, CmdVelFrame, CommandKind, CommandMessage,
    SchemaCatalog,
};
use moq_ros_rattle::{CdrError, CompiledSchema};
use std::collections::HashMap;
use std::io::{self, Write};
use std::path::PathBuf;
use std::time::{Duration, Instant};
use url::Url;

use crate::{
    CliError, MAX_RETAINED_FRAMES, RelayUrl, decode_remote_catalog, load_schemas, rpc,
    session_error, topic_track_name,
};

#[derive(Clone, Debug, PartialEq)]
pub enum Command {
    Mcp(crate::mcp::Options),
    Foxglove(crate::foxglove::Options),
    TopicList {
        url: RelayUrl,
        token: Option<String>,
        token_file: Option<PathBuf>,
        types: bool,
        qos: bool,
        json: bool,
    },
    TopicInfo {
        url: RelayUrl,
        token: Option<String>,
        token_file: Option<PathBuf>,
        topic: String,
        json: bool,
    },
    TopicEcho {
        url: RelayUrl,
        token: Option<String>,
        token_file: Option<PathBuf>,
        topic: String,
        once: bool,
        raw_cdr: bool,
        pretty: bool,
        max_delay: Option<Duration>,
        json: bool,
        msg_paths: Vec<PathBuf>,
    },
    TopicHz {
        url: RelayUrl,
        token: Option<String>,
        token_file: Option<PathBuf>,
        topic: String,
        window: usize,
        json: bool,
    },
    TopicPub {
        url: RelayUrl,
        token: Option<String>,
        token_file: Option<PathBuf>,
        topic: String,
        type_name: String,
        value: String,
        rate: Option<f64>,
        once: bool,
        lease: bool,
        command_path: Option<String>,
        msg_paths: Vec<PathBuf>,
        json: bool,
    },
    Graph {
        url: RelayUrl,
        token: Option<String>,
        token_file: Option<PathBuf>,
        json: bool,
    },
}

fn take_value<I: Iterator<Item = String>>(
    args: &mut I,
    option: &'static str,
) -> Result<String, CliError> {
    args.next().ok_or(CliError::MissingValue(option))
}
fn parse_url<I: Iterator<Item = String>>(
    args: &mut std::iter::Peekable<I>,
) -> Result<RelayUrl, CliError> {
    if args.peek().is_some_and(|value| value.contains("://")) {
        return RelayUrl::parse(&args.next().expect("peeked URL"));
    }
    std::env::var("MOQ_URL")
        .map(|value| RelayUrl::parse(&value))
        .unwrap_or(Err(CliError::MissingValue("<url>")))
}
fn parse_common<I: Iterator<Item = String>>(
    args: &mut I,
    json: &mut bool,
    token: &mut Option<String>,
    token_file: &mut Option<PathBuf>,
) -> Result<(), CliError> {
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--json" => *json = true,
            "--token" => *token = Some(take_value(args, "--token")?),
            "--token-file" => *token_file = Some(PathBuf::from(take_value(args, "--token-file")?)),
            _ => return Err(CliError::UnknownArgument(arg)),
        }
    }
    *token = crate::token::default_env_token(token.take(), token_file.as_deref())?;
    Ok(())
}
pub(super) fn parse_duration(value: &str) -> Result<Duration, CliError> {
    let value = value.trim();
    let (n, unit) = value.split_at(
        value
            .find(|c: char| !c.is_ascii_digit())
            .unwrap_or(value.len()),
    );
    let n: u64 = n
        .parse()
        .map_err(|_| CliError::UnknownArgument(format!("invalid duration {value}")))?;
    match unit {
        "ms" => Ok(Duration::from_millis(n)),
        "s" | "" => Ok(Duration::from_secs(n)),
        "m" => Ok(Duration::from_secs(n.saturating_mul(60))),
        _ => Err(CliError::UnknownArgument(format!(
            "invalid duration {value}"
        ))),
    }
}
fn valid_topic(topic: &str) -> bool {
    topic.starts_with('/') && !topic.contains("..") && !topic.contains('\0') && topic.len() <= 4096
}

pub fn parse<I, S>(input: I) -> Result<Command, CliError>
where
    I: IntoIterator<Item = S>,
    S: Into<String>,
{
    let mut a = input.into_iter().map(Into::into).peekable();
    let group = a.next().ok_or(CliError::MissingValue("topic or graph"))?;
    if group == "mcp" {
        return crate::mcp::Options::parse(parse_url(&mut a)?, a).map(Command::Mcp);
    }
    if group == "foxglove" {
        let url = parse_url(&mut a)?;
        let mut options = crate::foxglove::Options {
            url,
            token: None,
            token_file: None,
            listen: ([127, 0, 0, 1], 8765).into(),
            origins: Vec::new(),
            write: false,
            remote_write: false,
            max_delay: None,
            teleop: false,
            command_path: None,
        };
        while let Some(arg) = a.next() {
            match arg.as_str() {
                "--token" => options.token = Some(take_value(&mut a, "--token")?),
                "--token-file" => {
                    options.token_file = Some(PathBuf::from(take_value(&mut a, "--token-file")?))
                }
                "--listen" => {
                    options.listen = take_value(&mut a, "--listen")?
                        .parse()
                        .map_err(|_| CliError::UnknownArgument("invalid --listen address".into()))?
                }
                "--allow-origin" => options.origins.push(take_value(&mut a, "--allow-origin")?),
                "--allow-write" => options.write = true,
                "--allow-remote-write" => options.remote_write = true,
                "--max-delay" => {
                    options.max_delay = Some(parse_duration(&take_value(&mut a, "--max-delay")?)?)
                }
                "--allow-teleop" => {
                    options.write = true;
                    options.teleop = true;
                }
                "--command-path" => {
                    options.command_path = Some(take_value(&mut a, "--command-path")?)
                }
                _ => return Err(CliError::UnknownArgument(arg)),
            }
        }
        options.token =
            crate::token::default_env_token(options.token, options.token_file.as_deref())?;
        options.validate()?;
        if options.teleop && options.command_path.is_none() {
            return Err(CliError::MissingValue("--command-path"));
        }
        if let Some(path) = &options.command_path {
            if !options.write || !path.starts_with(".ros/cmd/") || path.len() > 4096 {
                return Err(CliError::UnknownArgument(
                    "expected --allow-write and a relative .ros/cmd/ path".into(),
                ));
            }
            moq_ros_dds::CommandMessage::new(path, moq_ros_dds::CommandKind::Claim, [])
                .map_err(session_error)?;
        }
        return Ok(Command::Foxglove(options));
    }
    if group == "graph" {
        let url = parse_url(&mut a)?;
        let mut token = None;
        let mut token_file = None;
        let mut json = false;
        parse_common(&mut a, &mut json, &mut token, &mut token_file)?;
        return Ok(Command::Graph {
            url,
            token,
            token_file,
            json,
        });
    }
    if group != "topic" {
        return Err(CliError::UnknownArgument(group));
    }
    let sub = a.next().ok_or(CliError::MissingValue("topic subcommand"))?;
    let url = parse_url(&mut a)?;
    match sub.as_str() {
        "list" => {
            let mut token = None;
            let mut token_file = None;
            let mut types = false;
            let mut qos = false;
            let mut json = false;
            while let Some(x) = a.next() {
                match x.as_str() {
                    "--types" => types = true,
                    "--qos" => qos = true,
                    "--json" => json = true,
                    "--token" => token = Some(take_value(&mut a, "--token")?),
                    "--token-file" => {
                        token_file = Some(PathBuf::from(take_value(&mut a, "--token-file")?))
                    }
                    _ => return Err(CliError::UnknownArgument(x)),
                }
            }
            token = crate::token::default_env_token(token, token_file.as_deref())?;
            Ok(Command::TopicList {
                url,
                token,
                token_file,
                types,
                qos,
                json,
            })
        }
        "info" => {
            let topic = take_value(&mut a, "<topic>")?;
            let mut token = None;
            let mut token_file = None;
            let mut json = false;
            parse_common(&mut a, &mut json, &mut token, &mut token_file)?;
            if !valid_topic(&topic) {
                return Err(CliError::UnknownArgument("invalid topic".into()));
            }
            Ok(Command::TopicInfo {
                url,
                token,
                token_file,
                topic,
                json,
            })
        }
        "echo" => {
            let topic = take_value(&mut a, "<topic>")?;
            let mut token = None;
            let mut token_file = None;
            let mut once = false;
            let mut raw = false;
            let mut pretty = false;
            let mut json = false;
            let mut delay = None;
            let mut paths = Vec::new();
            while let Some(x) = a.next() {
                match x.as_str() {
                    "--once" => once = true,
                    "--raw-cdr" => raw = true,
                    "--pretty" => pretty = true,
                    "--json" => json = true,
                    "--max-delay" => {
                        delay = Some(parse_duration(&take_value(&mut a, "--max-delay")?)?)
                    }
                    "--token" => token = Some(take_value(&mut a, "--token")?),
                    "--token-file" => {
                        token_file = Some(PathBuf::from(take_value(&mut a, "--token-file")?))
                    }
                    "--msg-path" => paths.push(PathBuf::from(take_value(&mut a, "--msg-path")?)),
                    _ => return Err(CliError::UnknownArgument(x)),
                }
            }
            token = crate::token::default_env_token(token, token_file.as_deref())?;
            if !valid_topic(&topic) {
                return Err(CliError::UnknownArgument("invalid topic".into()));
            }
            Ok(Command::TopicEcho {
                url,
                token,
                token_file,
                topic,
                once,
                raw_cdr: raw,
                pretty,
                max_delay: delay,
                json,
                msg_paths: paths,
            })
        }
        "hz" => {
            let topic = take_value(&mut a, "<topic>")?;
            let mut token = None;
            let mut token_file = None;
            let mut window = 10;
            let mut json = false;
            while let Some(x) = a.next() {
                match x.as_str() {
                    "--window" => {
                        window = take_value(&mut a, "--window")?
                            .parse()
                            .map_err(|_| CliError::UnknownArgument("invalid window".into()))?
                    }
                    "--json" => json = true,
                    "--token" => token = Some(take_value(&mut a, "--token")?),
                    "--token-file" => {
                        token_file = Some(PathBuf::from(take_value(&mut a, "--token-file")?))
                    }
                    _ => return Err(CliError::UnknownArgument(x)),
                }
            }
            token = crate::token::default_env_token(token, token_file.as_deref())?;
            if window == 0 || window > 4096 || !valid_topic(&topic) {
                return Err(CliError::UnknownArgument("invalid topic or window".into()));
            }
            Ok(Command::TopicHz {
                url,
                token,
                token_file,
                topic,
                window,
                json,
            })
        }
        "pub" => {
            let topic = take_value(&mut a, "<topic>")?;
            let type_name = take_value(&mut a, "<type>")?;
            let value = take_value(&mut a, "<json>")?;
            let mut token = None;
            let mut token_file = None;
            let mut rate: Option<f64> = None;
            let mut once = false;
            let mut lease = false;
            let mut command_path = None;
            let mut paths = Vec::new();
            let mut json = false;
            while let Some(x) = a.next() {
                match x.as_str() {
                    "--rate" => {
                        rate = Some(
                            take_value(&mut a, "--rate")?
                                .parse()
                                .map_err(|_| CliError::UnknownArgument("invalid rate".into()))?,
                        )
                    }
                    "--once" => once = true,
                    "--lease" => lease = true,
                    "--json" => json = true,
                    "--command-path" => command_path = Some(take_value(&mut a, "--command-path")?),
                    "--msg-path" => paths.push(PathBuf::from(take_value(&mut a, "--msg-path")?)),
                    "--token" => token = Some(take_value(&mut a, "--token")?),
                    "--token-file" => {
                        token_file = Some(PathBuf::from(take_value(&mut a, "--token-file")?))
                    }
                    _ => return Err(CliError::UnknownArgument(x)),
                }
            }
            token = crate::token::default_env_token(token, token_file.as_deref())?;
            if !valid_topic(&topic) || type_name.len() > 4096 {
                return Err(CliError::UnknownArgument("invalid topic or type".into()));
            }
            if rate.is_some_and(|v| {
                !v.is_finite()
                    || v <= 0.0
                    || match std::time::Duration::try_from_secs_f64(1.0 / v) {
                        Ok(duration) => duration.is_zero(),
                        Err(_) => true,
                    }
            }) {
                return Err(CliError::UnknownArgument("invalid rate".into()));
            }
            Ok(Command::TopicPub {
                url,
                token,
                token_file,
                topic,
                type_name,
                value,
                rate,
                once,
                lease,
                command_path,
                msg_paths: paths,
                json,
            })
        }
        _ => Err(CliError::UnknownArgument(sub)),
    }
}

pub(super) fn history_origin() -> moq_net::origin::Producer {
    // History reads can pull the whole backlog within one idle window.
    // Bound the received cache as well as the transport's live edges.
    let mut config = moq_net::origin::Config::default();
    config.pool = moq_net::cache::Pool::new(
        moq_net::cache::Config::default()
            .with_capacity(moq_net::session::Limits::default().live_edges)
            .with_expiry(moq_net::cache::DEFAULT_EXPIRY),
    );
    moq_tokio::origin::spawn_config(config)
}

pub(super) fn client_config() -> moq_tokio::connect::Config {
    let config = crate::token::client_config();
    #[cfg(test)]
    {
        let mut config = config;
        config.tls.insecure = Some(true);
        config
    }
    #[cfg(not(test))]
    config
}

pub(super) fn connect(
    url: &RelayUrl,
    token: Option<String>,
    token_file: Option<PathBuf>,
) -> impl std::future::Future<
    Output = Result<(crate::token::RelaySession, moq_net::origin::Consumer), CliError>,
> {
    let url = url.clone();
    async move {
        let credentials = crate::token::resolve_credentials(token, token_file.as_deref())?;
        let origin = history_origin();
        let consumer = origin.clone().consume();
        let mut cfg = client_config()
            .init(Default::default())
            .map_err(session_error)?;
        let client_close = cfg.clone();
        if let Some(c) = credentials.clone() {
            cfg = cfg.with_credentials(c);
        }
        let conn = match cfg
            .with_subscriber(origin)
            .connect(Url::parse(url.as_str()).map_err(session_error)?)
            .await
        {
            Ok(conn) => conn,
            Err(error) => {
                client_close.close().await;
                return Err(session_error(error));
            }
        };
        let reloader = match (token_file, credentials) {
            (Some(path), Some(initial)) => {
                crate::token::TokenReloader::spawn(path, conn.tokens(), initial)
            }
            _ => crate::token::TokenReloader::none(),
        };
        Ok((
            crate::token::RelaySession::new(client_close, conn, reloader),
            consumer,
        ))
    }
}
pub(super) async fn read_catalog(
    broadcast: &moq_net::broadcast::Consumer,
) -> Result<CatalogDocument, CliError> {
    let snapshot = crate::catalog_snapshots(broadcast)?
        .next()
        .await
        .map_err(session_error)?
        .ok_or_else(|| CliError::Session("catalog ended".into()))?;
    decode_remote_catalog(snapshot.value)
}

async fn catalog(
    url: &RelayUrl,
    token: Option<String>,
    token_file: Option<PathBuf>,
) -> Result<
    (
        crate::token::RelaySession,
        moq_net::origin::Consumer,
        CatalogDocument,
    ),
    CliError,
> {
    let (session, consumer) = connect(url, token, token_file).await?;
    let fetch = async {
        let b = consumer
            .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
            .await
            .map_err(session_error)?;
        read_catalog(&b).await
    }
    .await;
    match fetch {
        Ok(document) => Ok((session, consumer, document)),
        Err(error) => {
            session.close().await;
            Err(error)
        }
    }
}

pub async fn run(command: Command) -> Result<(), CliError> {
    match command {
        Command::Mcp(options) => Box::pin(crate::mcp::run(options)).await?,
        Command::Foxglove(options) => Box::pin(crate::foxglove::run(options)).await?,
        Command::TopicList {
            url,
            token,
            token_file,
            types,
            qos,
            json,
        } => {
            Box::pin(async move {
                let (session, _consumer, doc) = catalog(&url, token, token_file).await?;
                let result = (|| -> Result<(), CliError> {
                    if json {
                        let mut v = serde_json::to_value(&doc).map_err(session_error)?;
                        if !types {
                            v.as_object_mut().unwrap().remove("types");
                        }
                        if !qos {
                            v.as_object_mut().unwrap().remove("qos_profiles");
                        }
                        println!("{v}");
                    } else {
                        for t in &doc.topics {
                            print!("{}", t.name);
                            if types {
                                print!(" {}", t.type_name);
                            }
                            if qos {
                                print!(" {}", t.qos_profile);
                            }
                            println!();
                        }
                    }
                    Ok(())
                })();
                session.close().await;
                result
            })
            .await?;
        }
        Command::TopicInfo {
            url,
            token,
            token_file,
            topic,
            json,
        } => {
            Box::pin(async move {
                let (session, consumer, doc) = catalog(&url, token, token_file).await?;
                let result = async {
                    let t = doc
                        .topics
                        .iter()
                        .find(|t| t.name == topic)
                        .ok_or_else(|| CliError::Session(format!("topic not found: {topic}")))?;
                    let track = topic_track_name(&topic);
                    let broadcast = consumer
                        .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
                        .await
                        .map_err(session_error)?;
                    let track_info = broadcast
                        .track(&track)
                        .map_err(session_error)?
                        .info()
                        .await
                        .map_err(session_error)?;
                    let json_schema = doc
                        .types
                        .iter()
                        .find(|x| x.type_name == t.type_name && x.type_hash == t.type_hash)
                        .and_then(|x| verified_json_schema(x).ok())
                        .ok_or_else(|| {
                            CliError::Session(format!("invalid catalog schema for {}", t.type_name))
                        })?;
                    let value = serde_json::json!({"name":t.name,"type_name":t.type_name,"type_hash":t.type_hash,"qos_profile":t.qos_profile,"track":track,"priority":track_info.priority,"mode":"reliable","json_schema":json_schema});
                    if json {
                        println!("{value}")
                    } else {
                        println!(
                            "{} {} {} {} track={} priority={} mode=reliable json_schema={}",
                            t.name,
                            t.type_name,
                            t.type_hash,
                            t.qos_profile,
                            track,
                            track_info.priority,
                            json_schema
                        );
                    }
                    Ok::<(), CliError>(())
                }
                .await;
                session.close().await;
                result
            })
            .await?;
        }
        Command::TopicEcho {
            url,
            token,
            token_file,
            topic,
            once,
            raw_cdr,
            pretty,
            max_delay,
            json,
            msg_paths,
        } => {
            Box::pin(run_echo(
                url, token, token_file, topic, once, raw_cdr, pretty, max_delay, json, msg_paths,
            ))
            .await?
        }
        Command::TopicHz {
            url,
            token,
            token_file,
            topic,
            window,
            json,
        } => Box::pin(run_hz(url, token, token_file, topic, window, json)).await?,
        Command::TopicPub {
            url,
            token,
            token_file,
            topic,
            type_name,
            value,
            rate,
            once,
            lease,
            command_path,
            msg_paths,
            json,
        } => {
            Box::pin(run_pub(
                url,
                token,
                token_file,
                topic,
                type_name,
                value,
                rate,
                once,
                lease,
                command_path,
                msg_paths,
                json,
            ))
            .await?
        }
        Command::Graph {
            url,
            token,
            token_file,
            json,
        } => {
            Box::pin(async move {
                let (session, consumer) = connect(&url, token, token_file).await?;
                let result = async {
                    let mut announced = consumer.clone().announced();
                    let mut paths = std::collections::BTreeSet::new();
                    tokio::time::timeout(
                        Duration::from_secs(5),
                        kio::wait(|waiter| {
                            loop {
                                match announced.poll_next(waiter) {
                                    std::task::Poll::Ready(Some(event)) => {
                                        if let moq_net::announce::Event::Present(announce) = event {
                                            let path = announce.prefix.as_str();
                                            if path == "ros" || path.ends_with("/ros") {
                                                paths.insert(path.to_owned());
                                            }
                                        }
                                    }
                                    std::task::Poll::Ready(None) => {
                                        return std::task::Poll::Ready(());
                                    }
                                    std::task::Poll::Pending => {
                                        return announced.poll_synced(waiter);
                                    }
                                }
                            }
                        }),
                    )
                    .await
                    .map_err(|_| CliError::Session("fleet announcement sync timed out".into()))?;
                    let mut robots = Vec::new();
                    for path in paths {
                        let result = tokio::time::timeout(Duration::from_secs(5), async {
                            let broadcast = consumer
                                .request(path.as_str(), None)
                                .await
                                .map_err(session_error)?;
                            read_catalog(&broadcast).await
                        })
                        .await;
                        match result {
                            Ok(Ok(document)) => robots.push(serde_json::json!({"prefix":path,"topics":document.topics.len(),"catalog":document})),
                            Ok(Err(error)) => robots.push(serde_json::json!({"prefix":path,"error":error.to_string()})),
                            Err(_) => robots.push(serde_json::json!({"prefix":path,"error":"catalog request timed out"})),
                        }
                    }
                    let value = serde_json::json!({"url":url.redacted(),"robots":robots});
                    if json {
                        println!("{value}")
                    } else {
                        for robot in value["robots"].as_array().into_iter().flatten() {
                            if let Some(error) = robot["error"].as_str() {
                                println!(
                                    "{}: error: {error}",
                                    robot["prefix"].as_str().unwrap_or("?")
                                );
                            } else {
                                println!(
                                    "{}: {} topics",
                                    robot["prefix"].as_str().unwrap_or("?"),
                                    robot["topics"]
                                );
                            }
                        }
                    }
                    Ok::<(), CliError>(())
                }
                .await;
                session.close().await;
                result
            })
            .await?;
        }
    }
    Ok(())
}

fn compiled(
    s: &SchemaCatalog,
    name: &str,
    expected_hash: &str,
) -> Result<CompiledSchema, CliError> {
    let e = s
        .get(name)
        .ok_or_else(|| CliError::Session(format!("schema unavailable for {name}")))?;
    if e.type_hash != expected_hash {
        return Err(CliError::Session(format!(
            "RIHS01 hash mismatch for {name}: local {} != catalog {expected_hash}",
            e.type_hash
        )));
    }
    s.compiled(name)
        .map_err(|error| CliError::Session(format!("invalid schema {name}: {error}")))
}

/// Serialize and RIHS01-verify a catalog type's REP-2011 `TypeDescription` JSON via Rattle.
pub(super) fn verified_type_description_json(entry: &CatalogType) -> Result<String, CliError> {
    if entry.definition.type_description.type_name != entry.type_name {
        return Err(CliError::Session(format!(
            "catalog type_name mismatch for {}: definition names {}",
            entry.type_name, entry.definition.type_description.type_name
        )));
    }
    let json = serde_json::to_string(&entry.definition).map_err(|error| {
        CliError::Session(format!(
            "invalid catalog definition {}: {error}",
            entry.type_name
        ))
    })?;
    let hash = moq_ros_rattle::ros_cdr::hash_type_description(&json).map_err(|error| {
        CliError::Session(format!(
            "invalid catalog definition {}: {error}",
            entry.type_name
        ))
    })?;
    if hash != entry.type_hash {
        return Err(CliError::Session(format!(
            "catalog RIHS01 hash mismatch for {}: computed {hash} != {}",
            entry.type_name, entry.type_hash
        )));
    }
    Ok(json)
}

/// Verify RIHS01 and render `ros2msg` schema text (root + sorted `MSG:` definitions) via Rattle.
pub(super) fn verified_ros2msg(entry: &CatalogType) -> Result<String, CliError> {
    let json = verified_type_description_json(entry)?;
    moq_ros_rattle::ros_cdr::ros2msg_from_type_description(&json).map_err(|error| {
        CliError::Session(format!(
            "invalid catalog schema {}: {error}",
            entry.type_name
        ))
    })
}

/// Verify RIHS01 and render Draft 2020-12 JSON Schema directly from Rattle.
pub(super) fn verified_json_schema(entry: &CatalogType) -> Result<serde_json::Value, CliError> {
    let json = verified_type_description_json(entry)?;
    let text =
        moq_ros_rattle::ros_cdr::json_schema_from_type_description(&json).map_err(|error| {
            CliError::Session(format!(
                "invalid catalog JSON schema {}: {error}",
                entry.type_name
            ))
        })?;
    serde_json::from_str(&text).map_err(|error| {
        CliError::Session(format!(
            "invalid catalog JSON schema {}: {error}",
            entry.type_name
        ))
    })
}

/// Verify RIHS01 and compile a catalog type directly into a CDR `CompiledSchema`.
pub(super) fn catalog_schema(entry: &CatalogType) -> Result<CompiledSchema, CliError> {
    let json = verified_type_description_json(entry)?;
    CompiledSchema::from_type_description(&json).map_err(|error| {
        CliError::Session(format!(
            "invalid catalog schema {}: {error}",
            entry.type_name
        ))
    })
}

/// Find a catalog type by name and expected RIHS01 hash, verify its description, and compile it.
pub(super) fn catalog_type_schema(
    types: &[CatalogType],
    type_name: &str,
    expected_hash: &str,
) -> Result<CompiledSchema, CliError> {
    let entry = types
        .iter()
        .find(|entry| entry.type_name == type_name && entry.type_hash == expected_hash)
        .ok_or_else(|| {
            if types.iter().any(|entry| entry.type_name == type_name) {
                CliError::Session(format!(
                    "catalog RIHS01 hash mismatch for {type_name}: expected {expected_hash}"
                ))
            } else {
                CliError::Session(format!("remote catalog has no type {type_name}"))
            }
        })?;
    catalog_schema(entry)
}

fn schema_for_topic(
    doc: &CatalogDocument,
    topic: &CatalogTopic,
    paths: &[PathBuf],
) -> Result<CompiledSchema, CliError> {
    let catalog_type = doc
        .types
        .iter()
        .find(|value| value.type_name == topic.type_name && value.type_hash == topic.type_hash)
        .ok_or_else(|| {
            if doc
                .types
                .iter()
                .any(|value| value.type_name == topic.type_name)
            {
                CliError::Session(format!(
                    "catalog topic/type RIHS01 hash mismatch for {}",
                    topic.name
                ))
            } else {
                CliError::Session(format!("catalog has no type {}", topic.type_name))
            }
        })?;
    // An explicit --msg-path workspace is an override when it contains this
    // root.  It is still checked against the catalog hash before it can reach
    // the codec.  Ambient AMENT_PREFIX_PATH remains isolated from the remote
    // catalog so a sourced local distro cannot change the wire layout.
    if !paths.is_empty() {
        let local = load_schemas(paths)?;
        if local.get(&topic.type_name).is_some() {
            return compiled(&local, &topic.type_name, &topic.type_hash);
        }
    }
    // Direct REP-2011 TypeDescription compilation is the zero-ROS default. A
    // malformed or hash-inconsistent catalog is an error, rather than a silent
    // decode with a different wire layout.
    catalog_schema(catalog_type)
}

fn print_line(line: &str) -> Result<bool, CliError> {
    let mut stdout = io::stdout().lock();
    match writeln!(stdout, "{line}") {
        Ok(()) => Ok(true),
        Err(error) if error.kind() == io::ErrorKind::BrokenPipe => Ok(false),
        Err(error) => Err(session_error(error)),
    }
}

pub(crate) async fn shutdown_signal() {
    let ctrl_c = tokio::signal::ctrl_c();
    #[cfg(unix)]
    {
        if let Ok(mut terminate) =
            tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
        {
            tokio::select! {
                _ = ctrl_c => {},
                _ = terminate.recv() => {},
            }
            return;
        }
    }
    let _ = ctrl_c.await;
}
/// How long to wait for the relay to report a group retained from before the
/// subscription. moq-net reports nothing at all for an empty track, so this is
/// the only way to tell "empty" from "not answered yet". The report takes one
/// round trip to the robot; a second covers cellular and satellite links.
pub(super) const BASELINE_WAIT: Duration = Duration::from_secs(1);

/// The newest group published before this subscription, which is not a live
/// sample, or `None` when the track was still empty.
async fn retained_group(subscriber: &mut moq_net::track::Subscriber) -> Option<u64> {
    tokio::time::timeout(BASELINE_WAIT, subscriber.largest())
        .await
        .ok()
        .flatten()
        .map(|position| position.group)
}

/// Match Rattle's bulk CDR limit for a single sample.
pub(super) const MAX_CDR: usize = 64 * 1024 * 1024;

/// Picks the new samples out of `transient_local` groups.
///
/// The robot republishes every retained sample in each group so late joiners
/// get full state from one group, which means most frames repeat the last one.
#[derive(Default)]
struct SnapshotDiff {
    // Retain only content fingerprints and one last payload. A full
    // point-cloud history can be many times the size of a single sample.
    previous: HashMap<u128, usize>,
    current: HashMap<u128, usize>,
    frames: usize,
    fresh: bool,
    last: Option<Bytes>,
}

impl SnapshotDiff {
    /// Whether `payload` was absent from the previous group.
    fn push(&mut self, payload: &Bytes) -> Result<bool, CliError> {
        self.frames += 1;
        if self.frames > MAX_RETAINED_FRAMES {
            return Err(CliError::Session(
                "transient_local group exceeds the retained sample limit".into(),
            ));
        }
        let fingerprint = xxhash_rust::xxh3::xxh3_128(payload);
        let count = self.current.entry(fingerprint).or_default();
        *count += 1;
        let fresh = *count > self.previous.get(&fingerprint).copied().unwrap_or(0);
        self.fresh |= fresh;
        self.last = Some(payload.clone());
        Ok(fresh)
    }

    /// End a fully read group. A group is only sent for a new sample, so one
    /// identical to its predecessor republished a retained value: return the
    /// last frame, the newest for a single writer.
    fn finish(&mut self) -> Option<Bytes> {
        self.previous = std::mem::take(&mut self.current);
        self.frames = 0;
        let last = self.last.take();
        if std::mem::take(&mut self.fresh) {
            None
        } else {
            last
        }
    }

    /// End a group that was cut short: what it did not carry may still repeat.
    fn abandon(&mut self) {
        let current = std::mem::take(&mut self.current);
        for (fingerprint, count) in &current {
            let previous = self.previous.entry(*fingerprint).or_default();
            *previous = (*previous).max(*count);
        }
        // A peer that never completes a group must not grow this forever.
        if self.previous.len() > MAX_RETAINED_FRAMES {
            self.previous = current;
        }
        self.frames = 0;
        self.fresh = false;
        self.last = None;
    }
}

fn format_sample(
    payload: &[u8],
    schema: Option<&CompiledSchema>,
    topic: &str,
    pretty: bool,
) -> Result<String, CliError> {
    let value = if let Some(schema) = schema {
        let text = schema.decode_base64(payload).map_err(|error| {
            CliError::Session(format!("CDR decode failed for topic {topic}: {error}"))
        })?;
        serde_json::from_str::<serde_json::Value>(&text).map_err(|error| {
            CliError::Session(format!(
                "CDR decode produced invalid JSON for topic {topic}: {error}"
            ))
        })?
    } else {
        serde_json::json!({"cdr_base64": base64::engine::general_purpose::STANDARD.encode(payload)})
    };
    if pretty {
        serde_json::to_string_pretty(&value).map_err(session_error)
    } else {
        serde_json::to_string(&value).map_err(session_error)
    }
}

#[allow(clippy::too_many_arguments)]
async fn run_echo(
    url: RelayUrl,
    token: Option<String>,
    token_file: Option<PathBuf>,
    topic: String,
    once: bool,
    raw: bool,
    pretty: bool,
    max_delay: Option<Duration>,
    _json: bool,
    paths: Vec<PathBuf>,
) -> Result<(), CliError> {
    let (session, consumer, doc) = catalog(&url, token, token_file).await?;
    let result = async {
        let entry = doc
            .topics
            .iter()
            .find(|x| x.name == topic)
            .ok_or_else(|| CliError::Session("topic not found".into()))?;
        let schema = if raw {
            None
        } else {
            Some(schema_for_topic(&doc, entry, &paths)?)
        };
        let broadcast = consumer
            .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
            .await
            .map_err(session_error)?;
        let track = broadcast
            .track(&topic_track_name(&topic))
            .map_err(session_error)?;
        let mut subscriber = track
            .subscribe(
                moq_net::track::Subscription::default().with_ranges([moq_net::track::Range::from(
                    moq_net::track::Start::Live {
                        min: Some(Duration::ZERO),
                        max: max_delay,
                    },
                )
                .with_order(moq_net::track::Order::Ascending)]),
            )
            .await
            .map_err(session_error)?;
        let transient_local = entry.qos_profile.contains("transient_local");
        // A late joiner wants the retained state of a transient_local topic, but a
        // volatile one must not report a sample from before the subscription.
        let retained = if once && !transient_local {
            retained_group(&mut subscriber).await
        } else {
            None
        };
        let mut samples = topic_samples(subscriber, transient_local, retained);
        let shutdown = shutdown_signal();
        tokio::pin!(shutdown);
        loop {
            tokio::select! {
                biased;
                _ = &mut shutdown => break,
                sample = futures_util::StreamExt::next(&mut samples) => {
                    let Some(sample) = sample else { break };
                    let (_, payload) = sample?;
                    let line = format_sample(&payload, schema.as_ref(), &topic, pretty)?;
                    if !print_line(&line)? || once {
                        break;
                    }
                }
            }
        }
        Ok::<(), CliError>(())
    }
    .await;
    session.close().await;
    result
}

/// Both echo and Foxglove consume samples, not whole retained snapshots.
pub(super) fn topic_samples(
    subscriber: moq_net::track::Subscriber,
    transient_local: bool,
    retained: Option<u64>,
) -> futures_util::stream::BoxStream<'static, Result<(moq_net::Timestamp, Bytes), CliError>> {
    Box::pin(async_stream::try_stream! {
        let mut ordered = subscriber.ordered();
        let mut diff = SnapshotDiff::default();
        loop {
            let mut group = match ordered.next_group().await {
                Ok(Some(group)) => group,
                Ok(None) => break,
                Err(moq_net::Error::Stream(moq_net::StreamError::Old)) => continue,
                Err(error) => Err(session_error(error))?,
            };
            if retained.is_some_and(|retained| group.start <= retained) {
                continue;
            }
            let mut last = None;
            loop {
                match group.next_frame().await {
                    Ok(Some(mut frame)) => {
                        if frame.size > MAX_CDR as u64 {
                            Err(session_error("ROS sample exceeds CDR limit"))?;
                        }
                        let payload = match frame.read_all().await {
                            Ok(payload) => payload,
                            Err(moq_net::Error::Stream(moq_net::StreamError::Old)) => {
                                diff.abandon();
                                break;
                            }
                            Err(error) => Err(session_error(error))?,
                        };
                        last = Some(frame.timestamp);
                        if !transient_local || diff.push(&payload)? {
                            yield (frame.timestamp, payload);
                        }
                    }
                    Ok(None) => {
                        if let (Some(stamp), Some(payload)) = (last, diff.finish()) {
                            yield (stamp, payload);
                        }
                        break;
                    }
                    Err(moq_net::Error::Stream(moq_net::StreamError::Old)) => {
                        diff.abandon();
                        break;
                    }
                    Err(error) => Err(session_error(error))?,
                }
            }
        }
    })
}

async fn run_hz(
    url: RelayUrl,
    token: Option<String>,
    token_file: Option<PathBuf>,
    topic: String,
    window: usize,
    json: bool,
) -> Result<(), CliError> {
    let (session, consumer, doc) = catalog(&url, token, token_file).await?;
    let result = async {
        let entry = doc
            .topics
            .iter()
            .find(|x| x.name == topic)
            .ok_or_else(|| CliError::Session("topic not found".into()))?;
        // A transient_local group resends every retained sample, so only the group
        // itself is an arrival.
        let transient_local = entry.qos_profile.contains("transient_local");
        let broadcast = consumer
            .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
            .await
            .map_err(session_error)?;
        let subscription =
            moq_net::track::Subscription::default().with_ranges([moq_net::track::Range::from(
                moq_net::track::Start::Live {
                    min: Some(Duration::ZERO),
                    max: None,
                },
            )
            .with_order(moq_net::track::Order::Ascending)]);
        let mut arrivals = Vec::new();
        let mut sizes = Vec::new();
        // Frame headers are enough to measure cadence. moq-net reads the payload
        // copy instead on a wire that cannot carry a metadata subscription.
        let mut reader = broadcast
            .meta(&topic_track_name(&topic))
            .map_err(session_error)?
            .subscribe(subscription)
            .await
            .map_err(session_error)?
            .ordered();
        // The first group may be retained from long before this subscription, so its
        // arrival says nothing about cadence. Dropping a live one costs one period.
        let mut warm = false;
        let shutdown = shutdown_signal();
        tokio::pin!(shutdown);
        'hz: while arrivals.len() < window {
            let group_res = tokio::select! {
                biased;
                _ = &mut shutdown => break 'hz,
                res = reader.next_group() => res,
            };
            let mut group = match group_res {
                Ok(Some(group)) => group,
                Ok(None) => break,
                Err(moq_net::Error::Stream(moq_net::StreamError::Old)) => continue,
                Err(error) => return Err(session_error(error)),
            };
            if !std::mem::replace(&mut warm, true) {
                continue;
            }
            let mut frames = 0usize;
            while arrivals.len() < window || (transient_local && frames > 0) {
                let header_res = tokio::select! {
                    biased;
                    _ = &mut shutdown => break 'hz,
                    res = group.next_header() => res,
                };
                match header_res {
                    Ok(Some(header)) => {
                        frames += 1;
                        if frames > MAX_RETAINED_FRAMES {
                            return Err(CliError::Session(
                                "topic group exceeds the retained sample limit".into(),
                            ));
                        }
                        if !transient_local || frames == 1 {
                            arrivals.push(Instant::now());
                        }
                        sizes.push(header.size as f64);
                    }
                    Ok(None) | Err(moq_net::Error::Stream(moq_net::StreamError::Old)) => break,
                    Err(error) => return Err(session_error(error)),
                }
            }
        }
        let elapsed = arrivals
            .first()
            .zip(arrivals.last())
            .map(|(first, last)| last.duration_since(*first).as_secs_f64())
            .unwrap_or(0.0);
        let rate = if arrivals.len() > 1 && elapsed > 0.0 {
            (arrivals.len() - 1) as f64 / elapsed
        } else {
            0.0
        };
        let avg_size = if sizes.is_empty() {
            0.0
        } else {
            sizes.iter().sum::<f64>() / sizes.len() as f64
        };
        let jitter = if arrivals.len() < 3 {
            0.0
        } else {
            let intervals = arrivals
                .windows(2)
                .map(|pair| pair[1].duration_since(pair[0]).as_secs_f64())
                .collect::<Vec<_>>();
            let mean = intervals.iter().sum::<f64>() / intervals.len() as f64;
            (intervals
                .iter()
                .map(|value| (value - mean).powi(2))
                .sum::<f64>()
                / intervals.len() as f64)
                .sqrt()
        };
        let v = serde_json::json!({"topic":topic,"samples":arrivals.len(),"rate_hz":rate,"window":window,"frame_bytes":{"min":sizes.iter().copied().reduce(f64::min).unwrap_or(0.0),"avg":avg_size,"max":sizes.iter().copied().reduce(f64::max).unwrap_or(0.0)},"jitter_s":jitter});
        if json {
            println!("{v}")
        } else {
            println!(
                "{}: {:.3} Hz ({} samples), frame bytes min/avg/max {:.0}/{:.1}/{:.0}, jitter {:.6}s",
                topic,
                rate,
                arrivals.len(),
                v["frame_bytes"]["min"].as_f64().unwrap_or(0.0),
                avg_size,
                v["frame_bytes"]["max"].as_f64().unwrap_or(0.0),
                jitter
            );
        }
        Ok::<(), CliError>(())
    }
    .await;
    session.close().await;
    result
}
#[allow(clippy::too_many_arguments)]
async fn run_pub(
    url: RelayUrl,
    token: Option<String>,
    token_file: Option<PathBuf>,
    topic: String,
    type_name: String,
    value: String,
    rate: Option<f64>,
    once: bool,
    lease: bool,
    command_path: Option<String>,
    paths: Vec<PathBuf>,
    json: bool,
) -> Result<(), CliError> {
    // Claiming the lease can take a moving robot away from another operator,
    // so it has to be asked for, and refused before anything is sent.
    if topic == "/cmd_vel" && !lease {
        return Err(CliError::Session(
            "publishing to /cmd_vel requires --lease, which takes motion control of the robot and may preempt a lower-ranked operator".into(),
        ));
    }
    let motion = topic == "/cmd_vel";
    if motion && type_name != "geometry_msgs/msg/Twist" {
        return Err(session_error("/cmd_vel requires geometry_msgs/msg/Twist"));
    }
    let denied = || {
        session_error(format!(
            "TopicNotPublishable: {topic} (check publish_topics and the robot catalog)"
        ))
    };
    if !motion && crate::motion_topic(&topic, &type_name) {
        return Err(denied());
    }
    if lease && command_path.is_none() {
        return Err(session_error("--lease requires --command-path"));
    }
    let command = operator(command_path)?;
    let (session, origin, remote, ros, doc, initial) =
        rpc::cli::remote_catalog(&url, token, token_file, |doc| {
            (motion && !paths.is_empty()) || doc.topics.iter().any(|t| t.name == topic)
        })
        .await?;
    let mut session = Some(session);
    let result = Box::pin(async {
        if !live_robot(&ros, &initial) {
            return Err(session_error(
                "cannot publish to a recording or a different robot",
            ));
        }
        let target = doc.topics.iter().find(|t| t.name == topic);
        let schema = if let Some(target) = target {
            if !motion && !target.publishable {
                return Err(denied());
            }
            if target.type_name != type_name {
                return Err(session_error("topic type mismatch"));
            }
            schema_for_topic(&doc, target, &paths)?
        } else if motion {
            let local = load_schemas(&paths)?;
            let entry = local
                .get(&type_name)
                .ok_or_else(|| session_error("topic not found and no matching --msg-path schema"))?;
            compiled(&local, &type_name, &entry.type_hash)?
        } else {
            return Err(denied());
        };
        // Echo emits byte sequences as base64 strings. Accept both that form and numeric arrays.
        let cdr = match schema.encode(&value) {
            Err(CdrError::InvalidJson) => schema.encode_base64(&value),
            result => result,
        }
        .map_err(|error| CliError::Session(format!("JSON could not be encoded as CDR: {error}")))?;
        let publication = if motion {
            None
        } else {
            let transport = rpc::MoqSocketTransport::new(origin.clone(), remote, &command.operator)
                .map_err(session_error)?;
            Some((transport, target.ok_or_else(denied)?))
        };
        let rate = rate.filter(|_| !once);
        let mut notice = String::new();
        let mut published = false;
        let (message_out, success) = (&mut notice, &mut published);
        let publish = |lease: rpc::LeaseSnapshot, velocity: Option<moq_net::datagram::Producer>| async move {
            let mut velocity = velocity;
            let mut clock = crate::MonotonicTimestamp::default();
            let mut interval = rate.map(|hz| {
                let mut interval = tokio::time::interval(Duration::from_secs_f64(1.0 / hz));
                interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
                interval
            });
            loop {
                if let Some(ticks) = &mut interval {
                    ticks.tick().await;
                }
                if let Some(datagrams) = &mut velocity {
                    let frame = CmdVelFrame::new(lease.lease_epoch, cdr.clone())
                        .and_then(|f| f.encode())
                        .map_err(session_error)?;
                    datagrams
                        .write(moq_net::datagram::Datagram::new(clock.next()?, frame))
                        .map_err(session_error)?;
                } else if let Some((transport, topic)) = &publication {
                    let message = rpc::cli::publish(transport, topic, &lease, cdr.clone())?.await?;
                    if !message.is_empty() && message != *message_out {
                        eprintln!("moq-ros: {message}");
                        *message_out = message;
                    }
                } else {
                    return Err(session_error("missing motion datagram track"));
                }
                *success = true;
                if interval.is_none() {
                    if velocity.is_some() {
                        // Keep a one-shot motion grant open while the datagram crosses the relay.
                        tokio::time::sleep(Duration::from_millis(100)).await;
                    }
                    return Ok(());
                }
            }
        };
        let interrupted = if lease {
            let owned = session.take().expect("session still owned");
            leased_publish(owned, &origin, &ros, command, initial, motion, publish).await?
        } else {
            let conn = &session.as_ref().expect("session still owned").connection;
            tokio::select! {
                result = publish(initial, None) => {result?; false}
                _ = shutdown_signal() => true,
                _ = conn.closed() => return Err(session_error("publication session closed")),
            }
        };
        if json {
            let mut result = serde_json::json!({"published":published,"topic":topic,"type":type_name,"lease":lease,"interrupted":interrupted});
            if !notice.is_empty() {
                result["message"] = notice.into();
            }
            println!("{result}");
        }
        Ok::<(), CliError>(())
    })
    .await;
    if let Some(session) = session {
        session.close().await;
    }
    result
}

pub(super) fn operator(path: Option<String>) -> Result<CommandMessage, CliError> {
    match path {
        Some(path) if path.starts_with('/') || path.contains("..") || path.len() > 4096 => {
            return Err(session_error("invalid command path"));
        }
        Some(path) => CommandMessage::new(path, CommandKind::Claim, []),
        None => CommandMessage::for_operator("", 0, &crate::operator_id()?, CommandKind::Claim, []),
    }
    .map_err(session_error)
}

/// A replay has a relay-minted identity, not the recorded robot's identity.
pub(super) fn live_robot(ros: &moq_net::broadcast::Consumer, lease: &rpc::LeaseSnapshot) -> bool {
    ros.info()
        .identity
        .as_ref()
        .is_some_and(|id| !id.is_minted() && id.as_str() == lease.broadcast_identity)
}

/// Keep renewing and observing an optional grant even while a topic RPC awaits a reader.
async fn leased_publish<F: Future<Output = Result<(), CliError>>>(
    session: crate::token::RelaySession,
    origin: &moq_net::origin::Producer,
    ros: &moq_net::broadcast::Consumer,
    command: CommandMessage,
    initial: rpc::LeaseSnapshot,
    motion: bool,
    publish: impl FnOnce(rpc::LeaseSnapshot, Option<moq_net::datagram::Producer>) -> F,
) -> Result<bool, CliError> {
    let owner = moq_ros_dds::operator_key(&command.operator);
    if initial.estop || initial.ttl_ms < 3 {
        session.close().await;
        return Err(session_error(
            "robot is e-stopped or has an invalid lease TTL",
        ));
    }
    if initial.owner != 0 && initial.owner != owner && initial.rank >= command.rank {
        session.close().await;
        return Err(session_error("another operator already holds the lease"));
    }
    let Some(epoch) = initial.lease_epoch.checked_add(1) else {
        session.close().await;
        return Err(session_error("lease epoch exhausted"));
    };
    let route = match origin.route(command.path, moq_net::origin::RouteOptions::hidden()) {
        Ok(route) => route,
        Err(error) => {
            session.close().await;
            return Err(session_error(error));
        }
    };
    let mut track = match route.broadcast().create_track(
        "lease",
        moq_net::track::Info::default()
            .with_priority(127)
            .with_timescale(moq_net::Timescale::MICRO)
            .with_max_age(None),
    ) {
        Some(track) => track,
        None => {
            session.close().await;
            return Err(session_error("lease track already exists"));
        }
    };
    let mut velocity = if motion {
        match route.broadcast().create_datagrams(
            "cmd_vel",
            moq_net::datagram::Info::default()
                .with_timescale(moq_net::Timescale::MICRO)
                .with_priority(120),
        ) {
            Some(datagrams) => Some(datagrams),
            None => {
                session.close().await;
                return Err(session_error("cmd_vel datagram track already exists"));
            }
        }
    } else {
        None
    };
    if let Err(error) = route.announce() {
        session.close().await;
        return Err(session_error(error));
    }
    let mut reader = match crate::LeaseReader::new(ros) {
        Ok(reader) => reader,
        Err(error) => {
            session.close().await;
            return Err(session_error(error));
        }
    };
    let signal = shutdown_signal();
    tokio::pin!(signal);
    let mut demand = track.demand();
    let subscribed = async {
        while !demand.wanted() {
            demand.wanted_changed().await.map_err(session_error)?;
        }
        if let Some(datagrams) = &mut velocity {
            kio::wait(|waiter| {
                while datagrams.priority().is_none() {
                    std::task::ready!(datagrams.poll_priority_changed(waiter));
                }
                std::task::Poll::Ready(())
            })
            .await;
        }
        Ok::<(), CliError>(())
    };
    tokio::select! {
        _ = &mut signal => {
            session.close().await;
            return Ok(true);
        }
        ready = tokio::time::timeout(crate::MAX_DDS_RPC_WAIT, subscribed) => match ready {
            Ok(Ok(())) => {}
            Ok(Err(error)) => {
                session.close().await;
                return Err(error);
            }
            Err(_) => {
                session.close().await;
                return Err(session_error("robot did not subscribe to the command path"));
            }
        },
    }
    let grant_id = crate::grant_id()?;
    let mut clock = crate::MonotonicTimestamp::default();
    let mut send = |kind: &str, epoch: Option<u64>| -> Result<(), CliError> {
        let bytes = crate::encode_command(kind, &initial.broadcast_identity, epoch, grant_id)?;
        track
            .write_frame(moq_net::frame::Frame::new(clock.next()?, bytes))
            .map_err(session_error)
    };
    send("claim", Some(initial.lease_epoch))?;
    let mut confirmed = None;
    let run = async {
        let claim = async {
            loop {
                let snapshot = reader.snapshot().await?.value;
                if snapshot.broadcast_identity != initial.broadcast_identity || snapshot.estop {
                    return Err(session_error("robot restarted or E-stop latched"));
                }
                if snapshot.lease_epoch > initial.lease_epoch {
                    if !lease_matches(&snapshot, owner, command.rank, epoch) {
                        return Err(session_error("another session won the lease"));
                    }
                    return Ok(snapshot);
                }
            }
        };
        let granted = tokio::time::timeout(crate::MAX_DDS_RPC_WAIT, claim)
            .await
            .map_err(|_| session_error("lease claim was rejected or timed out"))??;
        confirmed = Some(epoch);
        let mut heartbeat = tokio::time::interval(Duration::from_millis(initial.ttl_ms / 3));
        let work = publish(granted, velocity.clone());
        tokio::pin!(work);
        loop {
            tokio::select! {
                _ = heartbeat.tick() => send("heartbeat", Some(epoch))?,
                snapshot = reader.snapshot() => {
                    let snapshot = snapshot?.value;
                    if snapshot.estop {
                        return Err(session_error("lease was lost because the robot is e-stopped"));
                    }
                    if snapshot.broadcast_identity != initial.broadcast_identity || !lease_matches(&snapshot, owner, command.rank, epoch) {
                        return Err(session_error("motion lease lost"));
                    }
                }
                result = &mut work => return result,
            }
        }
    };
    let result = tokio::select! {
        _ = &mut signal => Ok(true),
        _ = session.connection.closed() => Err(session_error("command session closed")),
        result = run => result.map(|()| false),
    };
    // The lease subscription shares this session. Stop reading before waiting for idle.
    drop(reader);
    let released = send("release", confirmed);
    let finished = track.finish().map_err(session_error);
    if let Some(datagrams) = velocity {
        datagrams.finish();
    }
    let drained = session.drain(Duration::from_secs(2)).await;
    let interrupted = result?;
    released?;
    let _finished = finished?;
    drained?;
    Ok(interrupted)
}

fn lease_matches(snapshot: &rpc::LeaseSnapshot, owner: u64, rank: u8, epoch: u64) -> bool {
    snapshot.owner == owner
        && snapshot.rank == rank
        && snapshot.lease_epoch == epoch
        && !snapshot.estop
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The owner id the robot derives for operator `alice`.
    const ALICE: u64 = 5803779529149266183;

    fn snapshot(epoch: u64, owner: u64) -> rpc::LeaseSnapshot {
        rpc::LeaseSnapshot {
            broadcast_identity: "robot".into(),
            lease_epoch: epoch,
            owner,
            rank: 0,
            estop: false,
            estop_rank: 0,
            changed_at: 0,
            ttl_ms: 2000,
        }
    }

    #[test]
    fn claim_and_active_echo_require_the_command_rank() {
        let mut snapshot = snapshot(3, ALICE);
        snapshot.rank = 7;
        assert!(lease_matches(&snapshot, ALICE, 7, 3));
        assert!(!lease_matches(&snapshot, ALICE, 3, 3));
        let mut malformed = serde_json::json!(snapshot);
        malformed["rank"] = serde_json::Value::Null;
        assert!(serde_json::from_value::<rpc::LeaseSnapshot>(malformed).is_err());
    }

    use moq_ros_dds::{CatalogDefinition, CatalogDescription, CatalogFieldType};

    fn test_catalog() -> (CatalogDocument, String, Vec<u8>) {
        let definition = CatalogDefinition {
            type_description: CatalogDescription {
                type_name: "geometry_msgs/msg/Twist".into(),
                fields: vec![
                    moq_ros_dds::CatalogField {
                        name: "linear".into(),
                        field_type: CatalogFieldType {
                            type_id: 1,
                            capacity: 0,
                            string_capacity: 0,
                            nested_type_name: "geometry_msgs/msg/Vector3".into(),
                        },
                    },
                    moq_ros_dds::CatalogField {
                        name: "angular".into(),
                        field_type: CatalogFieldType {
                            type_id: 1,
                            capacity: 0,
                            string_capacity: 0,
                            nested_type_name: "geometry_msgs/msg/Vector3".into(),
                        },
                    },
                ],
            },
            referenced_type_descriptions: vec![CatalogDescription {
                type_name: "geometry_msgs/msg/Vector3".into(),
                fields: vec![
                    moq_ros_dds::CatalogField {
                        name: "x".into(),
                        field_type: CatalogFieldType {
                            type_id: 11,
                            capacity: 0,
                            string_capacity: 0,
                            nested_type_name: String::new(),
                        },
                    },
                    moq_ros_dds::CatalogField {
                        name: "y".into(),
                        field_type: CatalogFieldType {
                            type_id: 11,
                            capacity: 0,
                            string_capacity: 0,
                            nested_type_name: String::new(),
                        },
                    },
                    moq_ros_dds::CatalogField {
                        name: "z".into(),
                        field_type: CatalogFieldType {
                            type_id: 11,
                            capacity: 0,
                            string_capacity: 0,
                            nested_type_name: String::new(),
                        },
                    },
                ],
            }],
        };
        let root = "geometry_msgs/msg/Vector3 linear\ngeometry_msgs/msg/Vector3 angular\n";
        let references = "geometry_msgs/msg/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n";
        let hash = moq_ros_dds::ros_schema::hash_msg_with_references_text(
            "geometry_msgs/msg/Twist",
            root,
            references,
        );
        let schema = CompiledSchema::new("geometry_msgs/msg/Twist", root, references).unwrap();
        let cdr = schema
            .encode(r#"{"linear":{"x":0.25,"y":0.0,"z":0.0},"angular":{"x":0.0,"y":0.0,"z":0.1}}"#)
            .unwrap();
        let document = CatalogDocument {
            version: 1,
            clock: None,
            types: vec![CatalogType {
                type_name: "geometry_msgs/msg/Twist".into(),
                type_hash: hash.clone(),
                definition,
            }],
            topics: vec![
                CatalogTopic {
                    name: "/chatter".into(),
                    type_name: "geometry_msgs/msg/Twist".into(),
                    type_hash: hash.clone(),
                    qos_profile: "default".into(),
                    publishable: false,
                },
                CatalogTopic {
                    name: "/cmd_vel".into(),
                    type_name: "geometry_msgs/msg/Twist".into(),
                    type_hash: hash.clone(),
                    qos_profile: "default".into(),
                    publishable: false,
                },
            ],
            services: vec![],
            actions: vec![],
            cameras: vec![],
            audio: vec![],
            qos_profiles: vec!["default".into()],
        };
        (document, hash, cdr)
    }

    fn test_robot_route(
        origin: &moq_net::origin::Producer,
        prefix: &str,
        document: &CatalogDocument,
        cdr: &[u8],
    ) -> (
        moq_net::origin::Route,
        moq_json::snapshot::Producer<serde_json::Value>,
        moq_json::snapshot::Producer<serde_json::Value>,
        moq_net::track::Producer,
    ) {
        let route = origin
            .route(
                prefix,
                moq_net::origin::RouteOptions::default().with_identity("robot".parse().unwrap(), 0),
            )
            .unwrap();
        let info = moq_net::track::Info::default()
            .with_timescale(moq_net::Timescale::MICRO)
            .with_max_age(None);
        let catalog_track = route
            .broadcast()
            .create_track("catalog", info.clone())
            .unwrap();
        let lease_track = route
            .broadcast()
            .create_track("lease", info.clone())
            .unwrap();
        let topic_track = route
            .broadcast()
            .create_track("t/%2Fchatter", info.clone())
            .unwrap();
        let mut catalog = crate::snapshot_producer(catalog_track);
        let mut lease = crate::snapshot_producer(lease_track);
        let value = serde_json::to_value(document).unwrap();
        // Like the real robot, start with an empty catalog and fill it in later.
        let mut empty = document.clone();
        empty.topics.clear();
        empty.types.clear();
        let empty = serde_json::to_value(empty).unwrap();
        for (at, value) in [(1, &empty), (2, &value)] {
            catalog
                .update(value, moq_net::Timestamp::from_millis(at).unwrap())
                .unwrap();
        }
        // An earlier session of the same operator already claimed and released.
        for (epoch, owner) in [(0, 0), (1, ALICE), (2, 0)] {
            lease
                .update(
                    &serde_json::json!(snapshot(epoch, owner)),
                    moq_net::Timestamp::from_millis(epoch + 1).unwrap(),
                )
                .unwrap();
        }
        for index in 0..4 {
            let group = topic_track
                .append_group(moq_net::frame::Frame::new(
                    moq_net::Timestamp::from_millis(100 + index).unwrap(),
                    cdr,
                ))
                .unwrap();
            group.finish().unwrap();
        }
        (route, catalog, lease, topic_track)
    }

    #[tokio::test]
    async fn remote_cli_commands_use_a_live_moq_session() {
        let (document, type_hash, cdr) = test_catalog();
        let robot_origin = moq_tokio::origin::spawn();
        let (_robot_route, _robot_catalog, robot_lease, robot_topic) =
            test_robot_route(&robot_origin, "ros", &document, &cdr);

        let mut listen = moq_tokio::listen::Config::default();
        listen.bind = Some("127.0.0.1:0".parse().unwrap());
        listen.tcp.bind = Some("127.0.0.1:0".parse().unwrap());
        listen.tls.generate = vec!["localhost".into()];
        let mut listener = listen
            .init(Default::default())
            .unwrap()
            .listen()
            .await
            .unwrap();
        let port = listener.local_addr().unwrap().port();
        let command_origin = moq_tokio::origin::spawn();
        let command_consumer = command_origin.clone().consume();
        let publisher = robot_origin.clone();
        let subscriber = command_origin.clone();
        let accept = tokio::spawn(async move {
            loop {
                let request = match listener.accept().await {
                    Ok(request) => request,
                    Err(_) => break,
                };
                let publisher = publisher.clone();
                let subscriber = subscriber.clone();
                tokio::spawn(async move {
                    if let Ok(session) = request
                        .with_publisher(&publisher)
                        .with_subscriber(subscriber)
                        .ok()
                        .await
                    {
                        let _ = session.closed().await;
                    }
                });
            }
        });
        let mut command_lease = robot_lease.clone();
        let command_type_hash = type_hash.clone();
        let command_reader = tokio::spawn(async move {
            let broadcast = command_consumer
                .follow("robot/.ros/cmd/alice", None)
                .unwrap()
                .available()
                .await
                .unwrap()
                .unwrap();
            let track = broadcast.track("lease").unwrap();
            let mut datagrams = broadcast.datagrams("cmd_vel").unwrap();
            let mut reader = track
                .subscribe(moq_net::track::Subscription::default())
                .await
                .unwrap()
                .ordered();
            let mut got_datagram = false;
            let mut got_release = false;
            let mut grant = None;
            // Like the real robot, read both tracks until the CLI ends them.
            let mut lease_open = true;
            let mut datagrams_open = true;
            while lease_open || datagrams_open {
                tokio::select! {
                    group = reader.next_group(), if lease_open => {
                        let Some(mut group) = group.unwrap() else {
                            lease_open = false;
                            continue;
                        };
                        let Some(frame) = group.read_frame().await.unwrap() else { continue };
                        let value: serde_json::Value = serde_json::from_slice(&frame.payload).unwrap();
                        assert_eq!(value["expected_broadcast_identity"], "robot");
                        if value["kind"] == "claim" {
                            assert_eq!(value["expected_lease_epoch"], 2);
                            grant = value["grant_id"].as_u64();
                            assert!(grant.unwrap() > 0);
                            command_lease
                                .update(
                                    &serde_json::json!(snapshot(3, ALICE)),
                                    moq_net::Timestamp::from_millis(4).unwrap(),
                                )
                                .unwrap();
                        }
                        if value["kind"] == "release" {
                            assert_eq!(value["grant_id"].as_u64(), grant);
                            assert_eq!(value["expected_lease_epoch"], 3);
                            got_release = true;
                        }
                    }
                    datagram = datagrams.recv(), if datagrams_open => {
                        let Some(datagram) = datagram.unwrap() else {
                            datagrams_open = false;
                            continue;
                        };
                        let frame = moq_ros_dds::CmdVelFrame::decode(&datagram.payload).unwrap();
                        assert_eq!(frame.lease_epoch, 3);
                        got_datagram = true;
                    }
                }
            }
            assert!(got_datagram && got_release);
            serde_json::json!({"type_hash": command_type_hash})
        });
        let url = RelayUrl::parse(&format!("moqt://127.0.0.1:{port}")).unwrap();
        run(Command::TopicList {
            url: url.clone(),
            token: None,
            token_file: None,
            types: true,
            qos: true,
            json: true,
        })
        .await
        .unwrap();
        run(Command::Graph {
            url: url.clone(),
            token: None,
            token_file: None,
            json: true,
        })
        .await
        .unwrap();
        run(Command::TopicInfo {
            url: url.clone(),
            token: None,
            token_file: None,
            topic: "/chatter".into(),
            json: true,
        })
        .await
        .unwrap();
        let baseline = robot_topic
            .append_group(moq_net::frame::Frame::new(
                moq_net::Timestamp::from_millis(300).unwrap(),
                &cdr,
            ))
            .unwrap();
        let mut baseline_demand = baseline.demand();
        baseline.finish().unwrap();
        let echo_topic = robot_topic.clone();
        let echo_cdr = cdr.clone();
        let echo = tokio::spawn({
            let echo_url = url.clone();
            async move {
                run(Command::TopicEcho {
                    url: echo_url,
                    token: None,
                    token_file: None,
                    topic: "/chatter".into(),
                    once: true,
                    raw_cdr: false,
                    pretty: false,
                    max_delay: None,
                    json: true,
                    msg_paths: vec![],
                })
                .await
            }
        });
        while !baseline_demand.wanted_changed().await.unwrap() {}
        while baseline_demand.wanted_changed().await.unwrap() {}
        assert!(!echo.is_finished(), "echo exited on the retained baseline");
        let group = echo_topic
            .append_group(moq_net::frame::Frame::new(
                moq_net::Timestamp::from_millis(400).unwrap(),
                &echo_cdr,
            ))
            .unwrap();
        group.finish().unwrap();
        echo.await.unwrap().unwrap();
        let denied = run(Command::TopicPub {
            url: url.clone(),
            token: None,
            token_file: None,
            topic: "/chatter".into(),
            type_name: "geometry_msgs/msg/Twist".into(),
            value: r#"{"linear":{"x":0.25,"y":0.0,"z":0.0},"angular":{"x":0.0,"y":0.0,"z":0.1}}"#
                .into(),
            rate: None,
            once: true,
            lease: false,
            command_path: Some("robot/.ros/cmd/bob".into()),
            msg_paths: vec![],
            json: true,
        })
        .await
        .unwrap_err();
        assert!(denied.to_string().contains("TopicNotPublishable"));
        let hz_topic = robot_topic.clone();
        let hz_publisher = tokio::spawn(async move {
            let mut tick = tokio::time::interval(Duration::from_millis(20));
            for index in 0..1_000_000 {
                tick.tick().await;
                let group = hz_topic
                    .append_group(moq_net::frame::Frame::new(
                        moq_net::Timestamp::from_millis(500 + index).unwrap(),
                        &cdr,
                    ))
                    .unwrap();
                group.finish().unwrap();
            }
        });
        run(Command::TopicHz {
            url: url.clone(),
            token: None,
            token_file: None,
            topic: "/chatter".into(),
            window: 2,
            json: true,
        })
        .await
        .unwrap();
        hz_publisher.abort();
        run(Command::TopicPub {
            url: url.clone(),
            token: None,
            token_file: None,
            topic: "/cmd_vel".into(),
            type_name: "geometry_msgs/msg/Twist".into(),
            value: r#"{"linear":{"x":0.25,"y":0.0,"z":0.0},"angular":{"x":0.0,"y":0.0,"z":0.1}}"#
                .into(),
            rate: None,
            once: false,
            lease: true,
            command_path: Some("robot/.ros/cmd/alice".into()),
            msg_paths: vec![],
            json: true,
        })
        .await
        .unwrap();
        assert_eq!(command_reader.await.unwrap()["type_hash"], type_hash);
        accept.abort();
    }

    #[tokio::test]
    async fn cmd_vel_without_lease_fails_before_connecting() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        listener.set_nonblocking(true).unwrap();
        let url = format!("tcp://{}", listener.local_addr().unwrap());
        let parsed = parse([
            "topic",
            "pub",
            url.as_str(),
            "/cmd_vel",
            "geometry_msgs/msg/Twist",
            "{}",
            "--once",
            "--command-path",
            "robot/.ros/cmd/alice",
        ])
        .unwrap();
        let error = run(parsed).await.unwrap_err().to_string();
        assert!(
            error.contains("/cmd_vel requires --lease"),
            "unexpected error: {error}"
        );
        // No connection means neither a claim nor a command can have been sent.
        let accepted = listener.accept().map(|(_, peer)| peer);
        assert_eq!(accepted.unwrap_err().kind(), std::io::ErrorKind::WouldBlock);
    }

    #[tokio::test]
    async fn a_late_reader_starts_at_the_current_snapshot() {
        let route = moq_tokio::origin::spawn()
            .route("ros", moq_net::origin::RouteOptions::default())
            .unwrap();
        let info = moq_net::track::Info::default()
            .with_timescale(moq_net::Timescale::MICRO)
            .with_max_age(None);
        let track = route.broadcast().create_track("lease", info).unwrap();
        let consumer = track.consume();
        let mut producer = crate::snapshot_producer(track);
        for epoch in 0..3 {
            let value = serde_json::json!({"lease_epoch": epoch, "padding": "x".repeat(256)});
            producer
                .update(&value, moq_net::Timestamp::from_millis(epoch + 1).unwrap())
                .unwrap();
        }
        let mut reader =
            moq_json::snapshot::Consumer::<serde_json::Value>::new(consumer, Default::default());
        let first = reader.next().await.unwrap().unwrap().value;
        assert_eq!(first["lease_epoch"], 2);
    }

    #[tokio::test]
    async fn an_empty_track_has_no_retained_group() {
        let route = moq_tokio::origin::spawn()
            .route("ros", moq_net::origin::RouteOptions::default())
            .unwrap();
        let info = moq_net::track::Info::default().with_timescale(moq_net::Timescale::MICRO);
        let track = route.broadcast().create_track("t", info).unwrap();
        let append = |millis| {
            let timestamp = moq_net::Timestamp::from_millis(millis).unwrap();
            let group = track
                .append_group(moq_net::frame::Frame::new(
                    timestamp,
                    Bytes::from_static(b"x"),
                ))
                .unwrap();
            group.finish().unwrap();
        };
        let consumer = track.consume();
        let mut empty = consumer.subscribe(None).await.unwrap();
        assert_eq!(retained_group(&mut empty).await, None);
        // The first sample after an empty baseline is live and must be read.
        append(1);
        let first = empty.ordered().next_group().await.unwrap().unwrap();
        let mut late = consumer.subscribe(None).await.unwrap();
        assert_eq!(retained_group(&mut late).await, Some(first.start));
    }

    #[test]
    fn snapshot_diff_reports_only_new_samples() {
        let mut diff = SnapshotDiff::default();
        let mut group = |frames: &[&'static str], complete: bool| {
            let mut fresh = Vec::new();
            for frame in frames {
                let payload = Bytes::from_static(frame.as_bytes());
                if diff.push(&payload).unwrap() {
                    fresh.push(payload);
                }
            }
            if complete {
                fresh.extend(diff.finish());
            } else {
                diff.abandon();
            }
            fresh
        };
        assert_eq!(group(&["a", "b"], true), ["a", "b"]);
        assert_eq!(group(&["a", "b", "c"], true), ["c"]);
        // A second copy of a retained value is a new sample.
        assert_eq!(group(&["b", "c", "c"], true), ["c"]);
        // Republishing the value that was evicted leaves the group unchanged.
        assert_eq!(group(&["b", "c", "c"], true), ["c"]);
        // A group cut short forgets nothing it did not get to resend.
        assert_eq!(group(&["b"], false), [""; 0]);
        assert_eq!(group(&["b", "c", "c", "d"], true), ["d"]);
        assert!(group(&[], true).is_empty());
    }

    #[test]
    fn snapshot_diff_bounds_a_group() {
        let mut diff = SnapshotDiff::default();
        for _ in 0..MAX_RETAINED_FRAMES {
            diff.push(&Bytes::new()).unwrap();
        }
        assert!(diff.push(&Bytes::new()).is_err());

        // Nor may groups that never complete accumulate.
        let mut diff = SnapshotDiff::default();
        for sample in 0..=MAX_RETAINED_FRAMES {
            diff.push(&Bytes::from(sample.to_le_bytes().to_vec()))
                .unwrap();
            diff.abandon();
        }
        assert!(diff.previous.len() <= MAX_RETAINED_FRAMES);
    }

    #[test]
    fn parses_environment_url_and_topic_options() {
        let parsed = parse([
            "topic",
            "list",
            "https://relay.example/robot",
            "--types",
            "--qos",
            "--json",
        ])
        .unwrap();
        assert!(matches!(
            parsed,
            Command::TopicList {
                types: true,
                qos: true,
                json: true,
                ..
            }
        ));
    }
    #[test]
    fn rejects_invalid_topic_and_window() {
        assert!(
            parse([
                "topic",
                "hz",
                "https://relay.example",
                "/a..b",
                "--window",
                "2"
            ])
            .is_err()
        );
        assert!(
            parse([
                "topic",
                "hz",
                "https://relay.example",
                "/ok",
                "--window",
                "0"
            ])
            .is_err()
        );
    }

    #[test]
    fn reconstructs_catalog_msg_and_checks_rihs01() {
        let definition = CatalogDefinition {
            type_description: CatalogDescription {
                type_name: "std_msgs/msg/String".into(),
                fields: vec![moq_ros_dds::CatalogField {
                    name: "data".into(),
                    field_type: CatalogFieldType {
                        type_id: 17,
                        capacity: 0,
                        string_capacity: 0,
                        nested_type_name: String::new(),
                    },
                }],
            },
            referenced_type_descriptions: vec![],
        };
        let hash = moq_ros_dds::ros_schema::hash_msg_with_references_text(
            "std_msgs/msg/String",
            "string data\n",
            "",
        );
        let entry = CatalogType {
            type_name: "std_msgs/msg/String".into(),
            type_hash: hash,
            definition,
        };
        assert!(catalog_schema(&entry).is_ok());
        let mut wrong = entry;
        wrong.type_hash = format!("RIHS01_{}", "0".repeat(64));
        assert!(catalog_schema(&wrong).is_err());
    }

    #[test]
    fn compiles_official_nested_catalog_descriptions() {
        for (type_name, type_hash, text) in [
            (
                "geometry_msgs/msg/Pose",
                "RIHS01_d501954e9476cea2996984e812054b68026ae0bfae789d9a10b23daf35cc90fa",
                include_str!(
                    "../../../../tests/fixtures/ros_schema/jazzy/canonical/geometry_msgs_Pose.json"
                ),
            ),
            (
                "sensor_msgs/msg/Image",
                "RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47",
                include_str!(
                    "../../../../tests/fixtures/ros_schema/jazzy/canonical/sensor_msgs_Image.json"
                ),
            ),
            (
                "tf2_msgs/msg/TFMessage",
                "RIHS01_e369d0f05a23ae52508854b66f6aa0437f3449d652e8cbf22d5abe85d020f087",
                include_str!(
                    "../../../../tests/fixtures/ros_schema/jazzy/canonical/tf2_msgs_TFMessage.json"
                ),
            ),
        ] {
            let definition: CatalogDefinition = serde_json::from_str(text).unwrap();
            let entry = CatalogType {
                type_name: type_name.into(),
                type_hash: type_hash.into(),
                definition,
            };
            // Keep the assertion tied to the official fixture hash.  The
            // TFMessage value also exercises an unbounded sequence of a nested
            // message, while Image covers byte sequences and transitive Header.
            assert_eq!(entry.type_hash, type_hash);
            assert!(catalog_schema(&entry).is_ok(), "{type_name}");
        }
    }

    #[test]
    fn describes_catalog_types_that_the_codec_refuses() {
        let (name, text) = ("example/msg/Wide", "wstring label\n");
        let entry = CatalogType {
            type_name: name.into(),
            type_hash: moq_ros_dds::ros_schema::hash_msg_with_references_text(name, text, ""),
            definition: serde_json::from_str(
                &moq_ros_dds::ros_schema::canonical_json_with_references_text(name, text, ""),
            )
            .unwrap(),
        };
        assert_eq!(verified_ros2msg(&entry).unwrap(), text);
        assert!(verified_json_schema(&entry).is_ok());
        let error = catalog_schema(&entry).unwrap_err();
        assert_eq!(
            error.to_string(),
            "invalid catalog schema example/msg/Wide: unsupported CDR encoding"
        );
    }

    #[test]
    fn compiles_bounded_catalog_types() {
        let definition = CatalogDefinition {
            type_description: CatalogDescription {
                type_name: "example/msg/Bounded".into(),
                fields: vec![moq_ros_dds::CatalogField {
                    name: "names".into(),
                    field_type: CatalogFieldType {
                        type_id: 117,
                        capacity: 5,
                        string_capacity: 10,
                        nested_type_name: String::new(),
                    },
                }],
            },
            referenced_type_descriptions: vec![],
        };
        let type_hash = moq_ros_dds::ros_schema::hash_msg_with_references_text(
            "example/msg/Bounded",
            "string<=10[<=5] names\n",
            "",
        );
        let entry = CatalogType {
            type_name: "example/msg/Bounded".into(),
            type_hash,
            definition,
        };
        assert!(catalog_schema(&entry).is_ok());
    }

    #[test]
    fn idl_char_type_description_verifies_compiles_and_renders_ros2msg() {
        let idl = "module example { struct CharPacket { char single; char fixed[3]; sequence<char, 4> bounded; sequence<char> stream; }; };";
        let canonical =
            moq_ros_dds::ros_schema::idl_canonical_json_text("example/msg/CharPacket", idl, "")
                .unwrap();
        let idl_hash =
            moq_ros_dds::ros_schema::hash_idl_text("example/msg/CharPacket", idl, "").unwrap();
        let msg_hash = moq_ros_dds::ros_schema::hash_msg_with_references_text(
            "example/msg/CharPacket",
            "char single\nchar[3] fixed\nchar[<=4] bounded\nchar[] stream\n",
            "",
        );
        assert_ne!(idl_hash, msg_hash);

        let entry = CatalogType {
            type_name: "example/msg/CharPacket".into(),
            type_hash: idl_hash.clone(),
            definition: serde_json::from_str(&canonical).unwrap(),
        };
        let mut doc = crate::initial_catalog(None, Vec::new());
        doc.types.push(entry.clone());
        doc.topics.push(CatalogTopic {
            name: "/char_packet".into(),
            type_name: "example/msg/CharPacket".into(),
            type_hash: idl_hash.clone(),
            qos_profile: "reliable".into(),
            publishable: false,
        });
        let wire_catalog = doc.to_json_bytes().unwrap();
        let remote = CatalogDocument::from_json_bytes(&wire_catalog).unwrap();
        let schema = schema_for_topic(&remote, &remote.topics[0], &[]).unwrap();
        let json = r#"{"single":65,"fixed":[66,67,68],"bounded":[69,70],"stream":[71,72]}"#;
        let frame = schema.encode(json).unwrap();
        assert_eq!(schema.decode(&frame).unwrap(), json);
        assert_eq!(
            verified_ros2msg(&remote.types[0]).unwrap(),
            "char single\nchar[3] fixed\nchar[<=4] bounded\nchar[] stream\n"
        );
        assert!(verified_json_schema(&remote.types[0]).is_ok());

        // A tampered hash (including the `.msg` type_id = 3 hash) must fail closed.
        let mut tampered = entry.clone();
        tampered.type_hash = msg_hash;
        assert!(catalog_schema(&tampered).is_err());
        assert!(verified_ros2msg(&tampered).is_err());
        assert!(verified_json_schema(&tampered).is_err());
        assert!(
            catalog_type_schema(
                std::slice::from_ref(&entry),
                "example/msg/CharPacket",
                &tampered.type_hash
            )
            .is_err()
        );
    }
}
