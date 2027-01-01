//! Remote, zero-ROS inspection and publishing commands.
use base64::Engine;
use bytes::Bytes;
use moq_ros_dds::{
    CatalogDefinition, CatalogDescription, CatalogDocument, CatalogFieldType, CatalogTopic,
    CatalogType, CmdVelFrame, MAX_CATALOG_BYTES, SchemaCatalog,
};
use moq_ros_rattle::{CdrError, CompiledSchema};
use std::collections::HashMap;
use std::io::{self, Write};
use std::path::PathBuf;
use std::time::{Duration, Instant};
use url::Url;

use crate::{
    CliError, MAX_RETAINED_FRAMES, RelayUrl, decode_remote_catalog, load_schemas, session_error,
    token_credentials, topic_track_name,
};

#[derive(Clone, Debug, PartialEq)]
pub enum Command {
    Mcp(crate::mcp::Options),
    Foxglove(crate::foxglove::Options),
    TopicList {
        url: RelayUrl,
        token: Option<String>,
        types: bool,
        qos: bool,
        json: bool,
    },
    TopicInfo {
        url: RelayUrl,
        token: Option<String>,
        topic: String,
        json: bool,
    },
    TopicEcho {
        url: RelayUrl,
        token: Option<String>,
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
        topic: String,
        window: usize,
        json: bool,
    },
    TopicPub {
        url: RelayUrl,
        token: Option<String>,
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
) -> Result<(), CliError> {
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--json" => *json = true,
            "--token" => *token = Some(take_value(args, "--token")?),
            _ => return Err(CliError::UnknownArgument(arg)),
        }
    }
    if token.is_none() {
        *token = std::env::var("MOQ_TOKEN").ok();
    }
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
            token: std::env::var("MOQ_TOKEN").ok(),
            listen: ([127, 0, 0, 1], 8765).into(),
            origins: Vec::new(),
            write: false,
            teleop: false,
            command_path: None,
        };
        while let Some(arg) = a.next() {
            match arg.as_str() {
                "--token" => options.token = Some(take_value(&mut a, "--token")?),
                "--listen" => {
                    options.listen = take_value(&mut a, "--listen")?
                        .parse()
                        .map_err(|_| CliError::UnknownArgument("invalid --listen address".into()))?
                }
                "--allow-origin" => options.origins.push(take_value(&mut a, "--allow-origin")?),
                "--allow-write" => options.write = true,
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
        let mut json = false;
        parse_common(&mut a, &mut json, &mut token)?;
        return Ok(Command::Graph { url, token, json });
    }
    if group != "topic" {
        return Err(CliError::UnknownArgument(group));
    }
    let sub = a.next().ok_or(CliError::MissingValue("topic subcommand"))?;
    let url = parse_url(&mut a)?;
    match sub.as_str() {
        "list" => {
            let mut token = None;
            let mut types = false;
            let mut qos = false;
            let mut json = false;
            while let Some(x) = a.next() {
                match x.as_str() {
                    "--types" => types = true,
                    "--qos" => qos = true,
                    "--json" => json = true,
                    "--token" => token = Some(take_value(&mut a, "--token")?),
                    _ => return Err(CliError::UnknownArgument(x)),
                }
            }
            if token.is_none() {
                token = std::env::var("MOQ_TOKEN").ok();
            }
            Ok(Command::TopicList {
                url,
                token,
                types,
                qos,
                json,
            })
        }
        "info" => {
            let topic = take_value(&mut a, "<topic>")?;
            let mut token = None;
            let mut json = false;
            parse_common(&mut a, &mut json, &mut token)?;
            if !valid_topic(&topic) {
                return Err(CliError::UnknownArgument("invalid topic".into()));
            }
            Ok(Command::TopicInfo {
                url,
                token,
                topic,
                json,
            })
        }
        "echo" => {
            let topic = take_value(&mut a, "<topic>")?;
            let mut token = None;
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
                    "--msg-path" => paths.push(PathBuf::from(take_value(&mut a, "--msg-path")?)),
                    _ => return Err(CliError::UnknownArgument(x)),
                }
            }
            if token.is_none() {
                token = std::env::var("MOQ_TOKEN").ok();
            }
            if !valid_topic(&topic) {
                return Err(CliError::UnknownArgument("invalid topic".into()));
            }
            Ok(Command::TopicEcho {
                url,
                token,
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
                    _ => return Err(CliError::UnknownArgument(x)),
                }
            }
            if token.is_none() {
                token = std::env::var("MOQ_TOKEN").ok();
            }
            if window == 0 || window > 4096 || !valid_topic(&topic) {
                return Err(CliError::UnknownArgument("invalid topic or window".into()));
            }
            Ok(Command::TopicHz {
                url,
                token,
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
                    _ => return Err(CliError::UnknownArgument(x)),
                }
            }
            if token.is_none() {
                token = std::env::var("MOQ_TOKEN").ok();
            }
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

pub(super) fn connect(
    url: &RelayUrl,
    token: Option<String>,
) -> impl std::future::Future<
    Output = Result<(moq_tokio::Connection, moq_net::origin::Consumer), CliError>,
> {
    let url = url.clone();
    async move {
        let origin = history_origin();
        let consumer = origin.clone().consume();
        let client_config = {
            let config = moq_tokio::connect::Config::default();
            #[cfg(test)]
            {
                let mut config = config;
                config.tls.insecure = Some(true);
                config
            }
            #[cfg(not(test))]
            {
                config
            }
        };
        let mut cfg = client_config
            .init(Default::default())
            .map_err(session_error)?;
        if let Some(c) = token_credentials(token)? {
            cfg = cfg.with_credentials(c);
        }
        let conn = cfg
            .with_subscriber(origin)
            .connect(Url::parse(url.as_str()).map_err(session_error)?)
            .await
            .map_err(session_error)?;
        Ok((conn, consumer))
    }
}
pub(super) async fn read_catalog(
    broadcast: &moq_net::broadcast::Consumer,
) -> Result<CatalogDocument, CliError> {
    let track = broadcast.track("catalog").map_err(session_error)?;
    let mut config = moq_json::snapshot::consumer::Config::default();
    config.max_size = Some(MAX_CATALOG_BYTES);
    let snapshot = moq_json::snapshot::Consumer::<serde_json::Value>::new(track, config)
        .next()
        .await
        .map_err(session_error)?
        .ok_or_else(|| CliError::Session("catalog ended".into()))?;
    decode_remote_catalog(snapshot.value)
}

async fn catalog(
    url: &RelayUrl,
    token: Option<String>,
) -> Result<
    (
        moq_tokio::Connection,
        moq_net::origin::Consumer,
        CatalogDocument,
    ),
    CliError,
> {
    let (conn, consumer) = connect(url, token).await?;
    let b = consumer
        .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
        .await
        .map_err(session_error)?;
    let document = read_catalog(&b).await?;
    Ok((conn, consumer, document))
}

pub async fn run(command: Command) -> Result<(), CliError> {
    match command {
        Command::Mcp(options) => crate::mcp::run(options).await?,
        Command::Foxglove(options) => crate::foxglove::run(options).await?,
        Command::TopicList {
            url,
            token,
            types,
            qos,
            json,
        } => {
            let (_c, _consumer, doc) = catalog(&url, token).await?;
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
        }
        Command::TopicInfo {
            url,
            token,
            topic,
            json,
        } => {
            let (_c, consumer, doc) = catalog(&url, token).await?;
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
                .find(|x| x.type_name == t.type_name)
                .and_then(|x| {
                    // Validate the reconstructed definition before exposing a
                    // JSON Schema derived from it.  A malformed catalog must
                    // never turn into an apparently valid empty schema.
                    // The codec need not support the type to describe it.
                    let (root, refs) = verified_schema_text(x, &x.definition).ok()?;
                    let text = moq_ros_dds::ros_schema::json_schema_with_references_text(
                        &x.type_name,
                        &root,
                        &refs,
                    );
                    serde_json::from_str::<serde_json::Value>(&text).ok()
                })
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
        }
        Command::TopicEcho {
            url,
            token,
            topic,
            once,
            raw_cdr,
            pretty,
            max_delay,
            json,
            msg_paths,
        } => {
            run_echo(
                url, token, topic, once, raw_cdr, pretty, max_delay, json, msg_paths,
            )
            .await?
        }
        Command::TopicHz {
            url,
            token,
            topic,
            window,
            json,
        } => run_hz(url, token, topic, window, json).await?,
        Command::TopicPub {
            url,
            token,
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
            run_pub(
                url,
                token,
                topic,
                type_name,
                value,
                rate,
                once,
                lease,
                command_path,
                msg_paths,
                json,
            )
            .await?
        }
        Command::Graph { url, token, json } => {
            let (_connection, consumer) = connect(&url, token).await?;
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
                            std::task::Poll::Ready(None) => return std::task::Poll::Ready(()),
                            std::task::Poll::Pending => return announced.poll_synced(waiter),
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
    let refs = moq_ros_dds::schema::references_for(
        name,
        &e.definition,
        &s.iter()
            .map(|entry| {
                (
                    entry.type_name.clone(),
                    (entry.source.clone(), entry.definition.clone()),
                )
            })
            .collect(),
    );
    CompiledSchema::new(name, &e.definition, &refs)
        .map_err(|error| CliError::Session(format!("invalid schema {name}: {error}")))
}

fn primitive_name(type_id: u16) -> Option<&'static str> {
    Some(match type_id {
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
        _ => return None,
    })
}

fn field_type_text(field: &CatalogFieldType) -> Result<String, CliError> {
    let shape = if field.type_id >= 144 {
        "[]".to_owned()
    } else if field.type_id >= 96 {
        format!("[<={}]", field.capacity)
    } else if field.type_id >= 48 {
        format!("[{}]", field.capacity)
    } else {
        String::new()
    };
    let base_id = if field.type_id >= 144 {
        field.type_id - 144
    } else if field.type_id >= 96 {
        field.type_id - 96
    } else if field.type_id >= 48 {
        field.type_id - 48
    } else {
        field.type_id
    };
    // 21 and 22 are the bounded-string scalar IDs.  The bound is carried in
    // `string_capacity`, while the primitive codec still uses string/wstring
    // as the textual ROS type.
    let primitive_id = match base_id {
        21 => 17,
        22 => 18,
        value => value,
    };
    let mut base = if primitive_id == 1 {
        if field.nested_type_name.is_empty() {
            return Err(CliError::Session(
                "catalog nested type is missing its name".into(),
            ));
        }
        field.nested_type_name.clone()
    } else {
        primitive_name(primitive_id)
            .ok_or_else(|| {
                CliError::Session(format!("unsupported catalog type id {}", field.type_id))
            })?
            .to_owned()
    };
    if matches!(base_id, 21 | 22) || (matches!(base_id, 17 | 18) && field.string_capacity != 0) {
        base.push_str("<=");
        base.push_str(&field.string_capacity.to_string());
    }
    base.push_str(&shape);
    Ok(base)
}

fn description_text(description: &CatalogDescription) -> Result<String, CliError> {
    let mut output = String::new();
    for field in &description.fields {
        output.push_str(&field_type_text(&field.field_type)?);
        output.push(' ');
        output.push_str(&field.name);
        output.push('\n');
    }
    Ok(output)
}

/// Reconstruct a catalog definition and its references, and check their RIHS01 hash.
pub(super) fn verified_schema_text(
    entry: &CatalogType,
    definition: &CatalogDefinition,
) -> Result<(String, String), CliError> {
    let (root, refs) = catalog_schema_text(definition)?;
    let hash =
        moq_ros_dds::ros_schema::hash_msg_with_references_text(&entry.type_name, &root, &refs);
    if hash != entry.type_hash {
        return Err(CliError::Session(format!(
            "catalog RIHS01 hash mismatch for {}: reconstructed {hash} != {}",
            entry.type_name, entry.type_hash
        )));
    }
    Ok((root, refs))
}

pub(super) fn catalog_schema(
    entry: &CatalogType,
    definition: &CatalogDefinition,
) -> Result<CompiledSchema, CliError> {
    let (root, refs) = verified_schema_text(entry, definition)?;
    CompiledSchema::new(&entry.type_name, &root, &refs).map_err(|error| {
        CliError::Session(format!(
            "invalid catalog schema {}: {error}",
            entry.type_name
        ))
    })
}

fn catalog_schema_text(definition: &CatalogDefinition) -> Result<(String, String), CliError> {
    let root = description_text(&definition.type_description)?;
    let mut references = definition
        .referenced_type_descriptions
        .iter()
        .filter(|description| description.type_name.contains("/msg/"))
        .cloned()
        .collect::<Vec<_>>();
    references.sort_by(|a, b| a.type_name.cmp(&b.type_name));
    let refs = references
        .iter()
        .map(|description| {
            Ok(format!(
                "{}\n{}",
                description.type_name,
                description_text(description)?
            ))
        })
        .collect::<Result<Vec<_>, CliError>>()?
        .join("\n===\n");
    Ok((root, refs))
}

fn schema_for_topic(
    doc: &CatalogDocument,
    topic: &CatalogTopic,
    paths: &[PathBuf],
) -> Result<CompiledSchema, CliError> {
    let catalog_type = doc
        .types
        .iter()
        .find(|value| value.type_name == topic.type_name)
        .ok_or_else(|| CliError::Session(format!("catalog has no type {}", topic.type_name)))?;
    if catalog_type.type_hash != topic.type_hash {
        return Err(CliError::Session(format!(
            "catalog topic/type RIHS01 hash mismatch for {}",
            topic.name
        )));
    }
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
    // Catalog reconstruction is the zero-ROS default.  A malformed or
    // hash-inconsistent catalog is an error, rather than a silent decode with
    // a different wire layout.
    catalog_schema(catalog_type, &catalog_type.definition)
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
    topic: String,
    once: bool,
    raw: bool,
    pretty: bool,
    max_delay: Option<Duration>,
    _json: bool,
    paths: Vec<PathBuf>,
) -> Result<(), CliError> {
    let (_connection, consumer, doc) = catalog(&url, token).await?;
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
    while let Some(sample) = futures_util::StreamExt::next(&mut samples).await {
        let (_, payload) = sample?;
        let line = format_sample(&payload, schema.as_ref(), &topic, pretty)?;
        if !print_line(&line)? || once {
            return Ok(());
        }
    }
    Ok(())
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
    topic: String,
    window: usize,
    json: bool,
) -> Result<(), CliError> {
    let (_c, consumer, doc) = catalog(&url, token).await?;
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
    while arrivals.len() < window {
        let mut group = match reader.next_group().await {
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
            match group.next_header().await {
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
    Ok(())
}
#[allow(clippy::too_many_arguments)]
async fn run_pub(
    url: RelayUrl,
    token: Option<String>,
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
    let (_catalog_connection, catalog_consumer, doc) = catalog(&url, token.clone()).await?;
    let (schema, target_hash) = if let Some(target) = doc.topics.iter().find(|x| x.name == topic) {
        if target.type_name != type_name {
            return Err(CliError::Session("topic type mismatch".into()));
        }
        (
            schema_for_topic(&doc, target, &paths)?,
            target.type_hash.clone(),
        )
    } else {
        let local = load_schemas(&paths)?;
        let entry = local.get(&type_name).ok_or_else(|| {
            CliError::Session("topic not found and no matching --msg-path schema".into())
        })?;
        (
            compiled(&local, &type_name, &entry.type_hash)?,
            entry.type_hash.clone(),
        )
    };
    if topic == "/cmd_vel" && type_name != "geometry_msgs/msg/Twist" {
        return Err(CliError::Session(
            "/cmd_vel requires geometry_msgs/msg/Twist".into(),
        ));
    }
    // Echo emits byte sequences as base64 strings while the regular encoder
    // accepts numeric JSON arrays. Try both representations so an echoed
    // sample can be published unchanged. Only a value of the wrong kind can be
    // the other representation, so any other error is final.
    let cdr = match schema.encode(&value) {
        Err(CdrError::InvalidJson) => schema.encode_base64(&value),
        result => result,
    }
    .map_err(|error| CliError::Session(format!("JSON could not be encoded as CDR: {error}")))?;
    if cdr.len() > 64 * 1024 {
        return Err(CliError::Session(
            "encoded CDR exceeds the 64 KiB command limit".into(),
        ));
    }
    let path = command_path
        .ok_or_else(|| CliError::Session("--command-path is required for topic pub".into()))?;
    if path.is_empty()
        || path.starts_with('/')
        || path.contains("..")
        || !path.contains("/.ros/cmd/") && !path.starts_with(".ros/cmd/")
    {
        return Err(CliError::Session("invalid command path".into()));
    }
    let producer = moq_tokio::origin::spawn();
    let route = producer
        .route(path.clone(), moq_net::origin::RouteOptions::hidden())
        .map_err(session_error)?;
    let mut info = moq_net::track::Info::default()
        .with_priority(127)
        .with_max_age(None);
    info = info.with_timescale(moq_net::Timescale::MICRO);
    let mut track = route
        .broadcast()
        .create_track("lease", info)
        .ok_or_else(|| CliError::Session("lease track already exists".into()))?;
    let mut demand = track.demand();
    let mut cmd_vel = if topic == "/cmd_vel" {
        Some(
            route
                .broadcast()
                .create_datagrams(
                    "cmd_vel",
                    moq_net::datagram::Info::default()
                        .with_timescale(moq_net::Timescale::MICRO)
                        .with_priority(120),
                )
                .ok_or_else(|| CliError::Session("cmd_vel datagram track already exists".into()))?,
        )
    } else {
        None
    };
    route.announce().map_err(session_error)?;
    let subscriber_origin = moq_tokio::origin::spawn();
    let client_config = {
        let config = moq_tokio::connect::Config::default();
        #[cfg(test)]
        {
            let mut config = config;
            config.tls.insecure = Some(true);
            config
        }
        #[cfg(not(test))]
        {
            config
        }
    };
    let mut config = client_config
        .init(Default::default())
        .map_err(session_error)?;
    if let Some(credentials) = token_credentials(token)? {
        config = config.with_credentials(credentials);
    }
    let connection = config
        .with_publisher(&producer)
        .with_subscriber(subscriber_origin)
        .connect(Url::parse(url.as_str()).map_err(session_error)?)
        .await
        .map_err(session_error)?;
    let mut lease_epoch = 0u64;
    let mut lease_ttl_ms = 2_000u64;
    let mut lease_estop = false;
    let mut expected_owner = 0u64;
    let mut expected_rank = 0u8;
    let mut lease_initial_owner = 0u64;
    let mut lease_initial_rank = 0u8;
    let mut interrupted = false;
    let mut claim_sent = false;
    let signal = shutdown_signal();
    tokio::pin!(signal);
    let mut lease_reader = if lease {
        let ros = catalog_consumer
            .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
            .await
            .map_err(session_error)?;
        let lease_track = ros.track("lease").map_err(session_error)?;
        Some(moq_json::snapshot::Consumer::<serde_json::Value>::new(
            lease_track,
            Default::default(),
        ))
    } else {
        None
    };
    if let Some(reader) = lease_reader.as_mut()
        && !interrupted
    {
        let initial = tokio::select! {
            snapshot = reader.next() => Some(snapshot.map_err(session_error)?.ok_or_else(|| CliError::Session("lease snapshot ended".into()))?.value),
            _ = &mut signal => {
                interrupted = true;
                None
            }
        };
        if let Some(initial) = initial {
            lease_epoch = initial
                .get("lease_epoch")
                .and_then(|v| v.as_u64())
                .unwrap_or(0);
            lease_ttl_ms = initial
                .get("ttl_ms")
                .and_then(|v| v.as_u64())
                .unwrap_or(lease_ttl_ms)
                .max(3);
            lease_estop = initial
                .get("estop")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            lease_initial_owner = initial.get("owner").and_then(|v| v.as_u64()).unwrap_or(0);
            lease_initial_rank = initial
                .get("rank")
                .and_then(|v| v.as_u64())
                .unwrap_or(0)
                .min(u64::from(u8::MAX)) as u8;
        }
    }
    let mut clock = crate::MonotonicTimestamp::default();
    if !interrupted {
        tokio::time::timeout(Duration::from_secs(5), async {
            if demand.wanted() {
                return Ok::<(), CliError>(());
            }
            loop {
                tokio::select! {
                    changed = demand.wanted_changed() => {
                        if changed.map_err(session_error)? {
                            return Ok::<(), CliError>(());
                        }
                    }
                    _ = &mut signal => {
                        interrupted = true;
                        return Ok(());
                    }
                }
            }
        })
        .await
        .map_err(|_| CliError::Session("robot did not subscribe to the command track".into()))??;
    }
    if !interrupted && let Some(datagrams) = cmd_vel.as_mut() {
        let subscribed = tokio::time::timeout(Duration::from_secs(5), async {
            tokio::select! {
                _ = &mut signal => {
                    interrupted = true;
                    false
                }
                _ = kio::wait(|waiter| {
                    loop {
                        if datagrams.priority().is_some() {
                            return std::task::Poll::Ready(());
                        }
                        match datagrams.poll_priority_changed(waiter) {
                            std::task::Poll::Ready(Some(_)) => return std::task::Poll::Ready(()),
                            std::task::Poll::Ready(None) => continue,
                            std::task::Poll::Pending => return std::task::Poll::Pending,
                        }
                    }
                }) => true,
            }
        })
        .await
        .map_err(|_| CliError::Session("robot did not subscribe to cmd_vel datagrams".into()))?;
        if !subscribed {
            interrupted = true;
        }
    }
    let grant_id = lease.then(crate::grant_id).transpose()?;
    let mut send = |kind: &str, epoch: Option<u64>| -> Result<(), CliError> {
        if kind == "publish"
            && let Some(datagrams) = cmd_vel.as_mut()
        {
            let frame = CmdVelFrame::new(
                epoch.ok_or_else(|| session_error("missing velocity epoch"))?,
                cdr.clone(),
            )
            .map_err(|error| CliError::Session(error.to_string()))?
            .encode()
            .map_err(|error| CliError::Session(error.to_string()))?;
            datagrams
                .write(moq_net::datagram::Datagram::new(clock.next()?, frame))
                .map_err(session_error)?;
            return Ok(());
        }
        let payload = if kind == "publish" {
            serde_json::json!({"kind": kind, "topic": topic, "type": type_name, "type_hash": target_hash, "payload": cdr})
        } else {
            serde_json::json!({"kind": kind, "expected_lease_epoch": epoch, "grant_id": grant_id})
        };
        let bytes = serde_json::to_vec(&payload).map_err(session_error)?;
        track
            .write_frame(moq_net::frame::Frame::new(clock.next()?, bytes))
            .map_err(session_error)?;
        Ok(())
    };
    let mut lease_owned = false;
    let run_result: Result<(), CliError> = async {
        if interrupted {
            return Ok(());
        }
        if lease {
            if lease_estop {
                return Err(CliError::Session(
                    "robot is e-stopped and rejected the lease claim".into(),
                ));
            }
            let command = moq_ros_dds::CommandMessage::new(
                path.clone(),
                moq_ros_dds::CommandKind::Claim,
                [],
            )
            .map_err(|error| CliError::Session(error.to_string()))?;
            expected_owner = moq_ros_dds::operator_key(&command.operator);
            expected_rank = command.rank;
            if lease_initial_owner != 0
                && lease_initial_owner != expected_owner
                && lease_initial_rank >= command.rank
            {
                return Err(CliError::Session(
                    "another operator already holds the lease".into(),
                ));
            }
            send("claim", Some(lease_epoch))?;
            claim_sent = true;
            let old_epoch = lease_epoch;
            let reader = lease_reader
                .as_mut()
                .ok_or_else(|| CliError::Session("lease snapshot unavailable".into()))?;
            let claim = async {
                loop {
                    let snapshot = tokio::select! {
                        snapshot = reader.next() => snapshot.map_err(session_error)?.ok_or_else(|| CliError::Session("lease snapshot ended".into()))?.value,
                        _ = &mut signal => return Ok(false),
                    };
                    let next_epoch = snapshot
                        .get("lease_epoch")
                        .and_then(|v| v.as_u64())
                        .unwrap_or(0);
                    let estop = snapshot
                        .get("estop")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(false);
                    if estop {
                        return Err(CliError::Session(
                            "robot is e-stopped and rejected the lease claim".into(),
                        ));
                    }
                    if next_epoch > old_epoch {
                        if old_epoch.checked_add(1) != Some(next_epoch)
                            || !lease_matches(&snapshot, expected_owner, expected_rank, next_epoch)
                        {
                            return Err(session_error("another session won the lease"));
                        }
                        lease_epoch = next_epoch;
                        return Ok(true);
                    }
                }
            };
            let claimed = tokio::time::timeout(Duration::from_secs(5), claim)
                .await
                .map_err(|_| CliError::Session("lease claim was rejected or timed out".into()))??;
            if !claimed {
                interrupted = true;
                return Ok(());
            }
            lease_owned = true;
        }
        send("publish", Some(lease_epoch))?;
        if !once && let Some(rate) = rate {
            let mut publish_tick = tokio::time::interval(Duration::from_secs_f64(1.0 / rate));
            publish_tick.tick().await;
            let mut heartbeat_tick =
                tokio::time::interval(Duration::from_millis((lease_ttl_ms / 3).max(1)));
            loop {
                tokio::select! {
                    _ = publish_tick.tick() => send("publish", Some(lease_epoch))?,
                    _ = heartbeat_tick.tick(), if lease => send("heartbeat", Some(lease_epoch))?,
                    _ = &mut signal => { interrupted = true; break; }
                    snapshot = async {
                        if let Some(reader) = lease_reader.as_mut() {
                            reader.next().await.map_err(session_error)
                        } else {
                            std::future::pending().await
                        }
                    }, if lease => {
                        let snapshot = snapshot?.ok_or_else(|| CliError::Session("lease snapshot ended".into()))?.value;
                        if snapshot.get("estop").and_then(|v| v.as_bool()).unwrap_or(false) {
                            return Err(CliError::Session("lease was lost because the robot is e-stopped".into()));
                        }
                        if !lease_matches(&snapshot, expected_owner, expected_rank, lease_epoch)
                        {
                            return Err(CliError::Session("lease was lost to another operator".into()));
                        }
                    }
                    result = connection.closed() => {
                        return Err(CliError::Session(format!("command session closed: {}", result.map(|_| "peer closed".to_owned()).unwrap_or_else(|error| error.to_string()))));
                    }
                }
            }
        } else if lease {
            tokio::select! {
                _ = tokio::time::sleep(Duration::from_millis(100)) => {},
                _ = &mut signal => { interrupted = true; }
            }
        }
        Ok(())
    }
    .await;
    let released = claim_sent
        .then(|| send("release", lease_owned.then_some(lease_epoch)))
        .transpose();
    // The robot reads both tracks for as long as they are open, so either one
    // left unfinished keeps the session busy until the drain times out.
    let finished = track.finish().map_err(session_error);
    if let Some(track) = cmd_vel.take() {
        track.finish();
    }
    let drained = connection
        .drain(Duration::from_secs(2))
        .await
        .map_err(session_error);
    // Why publishing stopped matters more than how the session closed.
    run_result?;
    released?;
    let _ = finished?;
    drained?;
    if json {
        println!(
            "{}",
            serde_json::json!({"published":true,"topic":topic,"type":type_name,"lease":lease,"interrupted":interrupted})
        );
    }
    Ok(())
}

fn lease_matches(snapshot: &serde_json::Value, owner: u64, rank: u8, epoch: u64) -> bool {
    snapshot["owner"].as_u64() == Some(owner)
        && snapshot["rank"].as_u64() == Some(u64::from(rank))
        && snapshot["lease_epoch"].as_u64() == Some(epoch)
        && snapshot["estop"] == false
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The owner id the robot derives for operator `alice`.
    const ALICE: u64 = 12291101616808316325;

    #[test]
    fn claim_and_active_echo_require_the_command_rank() {
        let mut snapshot =
            serde_json::json!({"lease_epoch":3,"owner":ALICE,"rank":7,"estop":false});
        assert!(lease_matches(&snapshot, ALICE, 7, 3));
        assert!(!lease_matches(&snapshot, ALICE, 3, 3));
        snapshot["rank"] = serde_json::Value::Null;
        assert!(!lease_matches(&snapshot, ALICE, 0, 3));
    }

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
            .route(prefix, moq_net::origin::RouteOptions::default())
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
                    &serde_json::json!({"lease_epoch":epoch,"owner":owner,"rank":0,"estop":false,"ttl_ms":2000}),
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
        let non_motion_consumer = command_consumer.clone();
        let non_motion_reader = tokio::spawn(async move {
            let broadcast = non_motion_consumer
                .follow("robot/.ros/cmd/bob", None)
                .unwrap()
                .available()
                .await
                .unwrap()
                .unwrap();
            let track = broadcast.track("lease").unwrap();
            let mut reader = track
                .subscribe(moq_net::track::Subscription::default())
                .await
                .unwrap()
                .ordered();
            while let Some(mut group) = reader.next_group().await.unwrap() {
                let Some(frame) = group.read_frame().await.unwrap() else {
                    continue;
                };
                let value: serde_json::Value = serde_json::from_slice(&frame.payload).unwrap();
                if value["kind"] == "publish" {
                    return value;
                }
            }
            panic!("non-motion publish track ended before publish")
        });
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
                        if value["kind"] == "claim" {
                            assert_eq!(value["expected_lease_epoch"], 2);
                            grant = value["grant_id"].as_u64();
                            assert!(grant.unwrap() > 0);
                            command_lease
                                .update(
                                    &serde_json::json!({"lease_epoch":3,"owner":ALICE,"rank":0,"estop":false,"ttl_ms":2000}),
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
            types: true,
            qos: true,
            json: true,
        })
        .await
        .unwrap();
        run(Command::Graph {
            url: url.clone(),
            token: None,
            json: true,
        })
        .await
        .unwrap();
        run(Command::TopicInfo {
            url: url.clone(),
            token: None,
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
        run(Command::TopicPub {
            url: url.clone(),
            token: None,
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
        .unwrap();
        let non_motion = non_motion_reader.await.unwrap();
        assert_eq!(non_motion["kind"], "publish");
        assert_eq!(non_motion["topic"], "/chatter");
        assert_eq!(non_motion["type_hash"], type_hash);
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
            definition: definition.clone(),
        };
        assert!(catalog_schema(&entry, &definition).is_ok());
        let mut wrong = entry;
        wrong.type_hash = format!("RIHS01_{}", "0".repeat(64));
        assert!(catalog_schema(&wrong, &definition).is_err());
    }

    #[test]
    fn reconstructs_official_nested_catalog_descriptions() {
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
                definition: definition.clone(),
            };
            // Keep the assertion tied to the official fixture hash.  The
            // TFMessage value also exercises an unbounded sequence of a nested
            // message, while Image covers byte sequences and transitive Header.
            assert_eq!(entry.type_hash, type_hash);
            assert!(catalog_schema(&entry, &definition).is_ok(), "{type_name}");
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
        assert_eq!(
            verified_schema_text(&entry, &entry.definition).unwrap(),
            (text.into(), String::new())
        );
        let error = catalog_schema(&entry, &entry.definition).unwrap_err();
        assert_eq!(
            error.to_string(),
            "invalid catalog schema example/msg/Wide: unsupported CDR encoding"
        );
    }

    #[test]
    fn reconstructs_bounded_catalog_types() {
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
            definition: definition.clone(),
        };
        assert!(catalog_schema(&entry, &definition).is_ok());
    }
}
