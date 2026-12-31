//! Remote, zero-ROS inspection and publishing commands.
use base64::Engine;
use moq_ros_dds::{CatalogDocument, CmdVelFrame, MAX_CATALOG_BYTES, SchemaCatalog};
use moq_ros_rattle::CompiledSchema;
use std::path::PathBuf;
use std::time::{Duration, Instant};
use url::Url;

use crate::{
    CliError, RelayUrl, decode_remote_catalog, session_error, token_credentials, topic_track_name,
};

#[derive(Clone, Debug, PartialEq)]
pub enum Command {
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
fn parse_duration(value: &str) -> Result<Duration, CliError> {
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
            if rate.is_some_and(|v| !v.is_finite() || v <= 0.0) {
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

fn connect(
    url: &RelayUrl,
    token: Option<String>,
) -> impl std::future::Future<
    Output = Result<(moq_tokio::Connection, moq_net::origin::Consumer), CliError>,
> {
    let url = url.clone();
    async move {
        let origin = moq_tokio::origin::spawn();
        let consumer = origin.clone().consume();
        let mut cfg = moq_tokio::connect::Config::default()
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
    let track = b.track("catalog").map_err(session_error)?;
    let mut c = moq_json::snapshot::Consumer::<serde_json::Value>::new(track, {
        let mut config = moq_json::snapshot::consumer::Config::default();
        config.max_size = Some(MAX_CATALOG_BYTES);
        config
    });
    let snap = c
        .next()
        .await
        .map_err(session_error)?
        .ok_or_else(|| CliError::Session("catalog ended".into()))?;
    Ok((conn, consumer, decode_remote_catalog(snap.value)?))
}

pub async fn run(command: Command) -> Result<(), CliError> {
    match command {
        Command::TopicList {
            url,
            token,
            types,
            qos,
            json,
        } => {
            let (_c, _o, doc) = catalog(&url, token).await?;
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
            let (_c, _o, doc) = catalog(&url, token).await?;
            let t = doc
                .topics
                .iter()
                .find(|t| t.name == topic)
                .ok_or_else(|| CliError::Session(format!("topic not found: {topic}")))?;
            let track = topic_track_name(&topic);
            let value = serde_json::json!({"name":t.name,"type_name":t.type_name,"type_hash":t.type_hash,"qos_profile":t.qos_profile,"track":track,"json_schema":doc.types.iter().find(|x|x.type_name==t.type_name).map(|x|serde_json::to_value(&x.definition).unwrap_or_default())});
            if json {
                println!("{value}")
            } else {
                println!(
                    "{} {} {} {} track={}",
                    t.name, t.type_name, t.type_hash, t.qos_profile, track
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
            let (_c, consumer, doc) = catalog(&url, token).await?;
            let value = serde_json::json!({"url":url.redacted(),"broadcast":consumer.clone().request(moq_ros_dds::ros_bridge::broadcast_path(b""),None).await.map_err(session_error)?.info().path.to_string(),"topics":doc.topics.len()});
            if json {
                println!("{value}")
            } else {
                println!("{} topics", doc.topics.len());
            }
        }
    }
    Ok(())
}

fn local_schemas(paths: &[PathBuf]) -> Result<SchemaCatalog, CliError> {
    let mut s = if let Some(v) = std::env::var_os("AMENT_PREFIX_PATH") {
        SchemaCatalog::from_prefixes(
            v.to_string_lossy()
                .split(':')
                .filter(|value| !value.is_empty()),
        )?
    } else {
        SchemaCatalog::new()
    };
    for p in paths {
        s.scan_prefix(p)?;
    }
    Ok(s)
}
fn compiled(s: &SchemaCatalog, name: &str) -> Result<CompiledSchema, CliError> {
    let e = s.get(name).ok_or_else(|| {
        CliError::Session(format!("schema unavailable for {name}, pass --msg-path"))
    })?;
    let refs = s
        .iter()
        .filter(|x| x.type_name != name && x.type_name.contains("/msg/"))
        .map(|x| format!("{}\n{}", x.type_name, x.definition))
        .collect::<Vec<_>>()
        .join("\n===\n");
    CompiledSchema::new(name, &e.definition, &refs)
        .ok_or_else(|| CliError::Session(format!("invalid schema {name}")))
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
    json: bool,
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
        Some(compiled(&local_schemas(&paths)?, &entry.type_name)?)
    };
    let broadcast = consumer
        .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
        .await
        .map_err(session_error)?;
    let track = broadcast
        .track(&topic_track_name(&topic))
        .map_err(session_error)?;
    let mut ordered = track
        .subscribe(None)
        .await
        .map_err(session_error)?
        .ordered();
    loop {
        let Some(mut group) = ordered.next_group().await.map_err(session_error)? else {
            break;
        };
        while let Some(frame) = group.read_frame().await.map_err(session_error)? {
            if max_delay.is_some_and(|delay| {
                frame
                    .timestamp
                    .value()
                    .saturating_add(delay.as_micros() as u64)
                    < crate::now_micros().map(|x| x.value()).unwrap_or(0)
            }) {
                continue;
            }
            let value = if let Some(schema) = &schema {
                let text = schema.decode(&frame.payload);
                serde_json::from_str::<serde_json::Value>(&text)
                    .unwrap_or(serde_json::Value::String(text))
            } else {
                serde_json::json!({"cdr_base64": base64::engine::general_purpose::STANDARD.encode(&frame.payload)})
            };
            if json || pretty {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&value).map_err(session_error)?
                );
            } else {
                println!("{}", serde_json::to_string(&value).map_err(session_error)?);
            }
            if once {
                return Ok(());
            }
        }
    }
    Ok(())
}

async fn run_hz(
    url: RelayUrl,
    token: Option<String>,
    topic: String,
    window: usize,
    json: bool,
) -> Result<(), CliError> {
    let (_c, consumer, doc) = catalog(&url, token).await?;
    if !doc.topics.iter().any(|x| x.name == topic) {
        return Err(CliError::Session("topic not found".into()));
    }
    let track = consumer
        .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
        .await
        .map_err(session_error)?
        .meta(&topic_track_name(&topic))
        .map_err(session_error)?;
    let mut sub = track
        .subscribe(None)
        .await
        .map_err(session_error)?
        .ordered();
    let mut times = Vec::new();
    let start = Instant::now();
    while times.len() < window {
        let Some(mut g) = sub.next_group().await.map_err(session_error)? else {
            break;
        };
        while let Some(_h) = g.next_header().await.map_err(session_error)? {
            times.push(Instant::now());
            if times.len() >= window {
                break;
            }
        }
    }
    let elapsed = start.elapsed().as_secs_f64();
    let rate = if elapsed > 0.0 {
        times.len() as f64 / elapsed
    } else {
        0.0
    };
    let v = serde_json::json!({"topic":topic,"samples":times.len(),"rate_hz":rate,"window":window});
    if json {
        println!("{v}")
    } else {
        println!("{}: {:.3} Hz ({} samples)", topic, rate, times.len());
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
    let schemas = local_schemas(&paths)?;
    let schema = compiled(&schemas, &type_name)?;
    let cdr = schema.encode(&value);
    if cdr.is_empty() {
        return Err(CliError::Session("JSON could not be encoded as CDR".into()));
    }
    if cdr.len() > 64 * 1024 {
        return Err(CliError::Session(
            "encoded CDR exceeds the 64 KiB command limit".into(),
        ));
    }
    let (_catalog_connection, catalog_consumer, doc) = catalog(&url, token.clone()).await?;
    let target = doc
        .topics
        .iter()
        .find(|x| x.name == topic)
        .ok_or_else(|| CliError::Session("topic not found".into()))?;
    if target.type_name != type_name {
        return Err(CliError::Session("topic type mismatch".into()));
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
        .route(path.clone(), moq_net::origin::RouteOptions::default())
        .map_err(session_error)?;
    let mut info = moq_net::track::Info::default()
        .with_priority(127)
        .with_max_age(None);
    info = info.with_timescale(moq_net::Timescale::MICRO);
    let mut track = route
        .broadcast()
        .create_track("lease", info)
        .ok_or_else(|| CliError::Session("lease track already exists".into()))?;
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
    let subscriber_origin = moq_tokio::origin::spawn();
    let mut config = moq_tokio::connect::Config::default()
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
    if lease || topic == "/cmd_vel" {
        let ros = catalog_consumer
            .request(moq_ros_dds::ros_bridge::broadcast_path(b""), None)
            .await
            .map_err(session_error)?;
        let lease_track = ros.track("lease").map_err(session_error)?;
        let mut lease_reader =
            moq_json::snapshot::Consumer::<serde_json::Value>::new(lease_track, Default::default());
        lease_epoch = lease_reader
            .next()
            .await
            .map_err(session_error)?
            .and_then(|snapshot| snapshot.value.get("lease_epoch").and_then(|v| v.as_u64()))
            .unwrap_or(0);
    }
    let mut clock = crate::MonotonicTimestamp::default();
    let mut send = |kind: &str| -> Result<(), CliError> {
        let payload = if kind == "publish" {
            serde_json::json!({"kind": kind, "topic": topic, "type": type_name, "type_hash": target.type_hash, "payload": cdr})
        } else {
            serde_json::json!({"kind": kind, "expected_lease_epoch": lease_epoch})
        };
        if kind == "publish"
            && let Some(datagrams) = cmd_vel.as_mut()
        {
            let frame = CmdVelFrame::new(lease_epoch, cdr.clone())
                .map_err(|error| CliError::Session(error.to_string()))?
                .encode()
                .map_err(|error| CliError::Session(error.to_string()))?;
            datagrams
                .write(moq_net::datagram::Datagram::new(clock.next()?, frame))
                .map_err(session_error)?;
        }
        let bytes = serde_json::to_vec(&payload).map_err(session_error)?;
        track
            .write_frame(moq_net::frame::Frame::new(clock.next()?, bytes))
            .map_err(session_error)?;
        Ok(())
    };
    if lease {
        send("claim")?;
    }
    loop {
        send("publish")?;
        if once || rate.is_none() {
            break;
        }
        tokio::time::sleep(Duration::from_secs_f64(1.0 / rate.unwrap())).await;
        if lease {
            send("heartbeat")?;
        }
    }
    if lease {
        send("release")?;
    }
    let _ = connection;
    if json {
        println!(
            "{}",
            serde_json::json!({"published":true,"topic":topic,"type":type_name,"lease":lease})
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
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
}
