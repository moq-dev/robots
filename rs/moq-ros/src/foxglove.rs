//! Foxglove SDK v1 and legacy WebSocket v1 use the same inline ROS schemas
//! and little-endian binary messages. One socket owns its panel streams.
mod catalog;
mod write;

use crate::bag::{self, Playback};
use crate::{CliError, RelayUrl, cli, rpc, session_error};
use crate::{VIDEO_MSG, VIDEO_REFS, VIDEO_TYPE};
use bytes::{Buf, BufMut, Bytes, BytesMut};
use catalog::{Graph, Source};
use cli::MAX_CDR;
use futures_util::{SinkExt, StreamExt, stream::BoxStream};
use moq_net::{broadcast, origin};
use moq_ros_dds::{CatalogClock, MAX_CATALOG_BYTES};
use moq_ros_rattle::CompiledSchema;
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::{HashMap, HashSet};
use std::net::SocketAddr;
use std::sync::Arc;
use std::time::Duration;
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::Semaphore;
use tokio::time::timeout;
use tokio_stream::StreamMap;
use tokio_tungstenite::{
    WebSocketStream, accept_hdr_async_with_config,
    tungstenite::{
        Message,
        handshake::server,
        http::{HeaderValue, header},
        protocol::WebSocketConfig,
    },
};
use write::{Access, Writer};

type Result<T> = std::result::Result<T, CliError>;
type Socket = WebSocketStream<TcpStream>;

// Service call opcode, two IDs and length-prefixed "cdr".
const MAX_INPUT: usize = rpc::MAX_RPC_FRAME_BYTES + 16;

#[derive(Clone, Debug, PartialEq)]
pub struct Options {
    pub url: RelayUrl,
    pub token: Option<String>,
    pub token_file: Option<std::path::PathBuf>,
    pub listen: SocketAddr,
    pub origins: Vec<String>,
    pub write: bool,
    pub remote_write: bool,
    pub max_delay: Option<Duration>,
    pub teleop: bool,
    pub command_path: Option<String>,
}

impl Options {
    pub(super) fn validate(&self) -> Result<()> {
        if let Some(delay) = self.max_delay {
            if !self.write {
                return Err(session_error(
                    "--max-delay requires --allow-write or --allow-teleop",
                ));
            }
            if delay.is_zero() || tokio::time::Instant::now().checked_add(delay).is_none() {
                return Err(session_error(
                    "--max-delay must be a positive duration within clock range",
                ));
            }
        }
        if (self.write || self.teleop)
            && !self.listen.ip().to_canonical().is_loopback()
            && !self.remote_write
        {
            return Err(session_error(
                "non-loopback Foxglove writes require --allow-remote-write",
            ));
        }
        Ok(())
    }
}

// Check the accepted socket's local address, including when the listener
// was bound to a wildcard or the OS assigned its port.
fn valid_host(
    headers: &tokio_tungstenite::tungstenite::http::HeaderMap,
    address: SocketAddr,
) -> bool {
    // A dual-stack listener accepts IPv4 as mapped IPv6. Browsers can also
    // serialize the printed IPv6 address in hex. Compare addresses by value.
    let canonical = SocketAddr::new(address.ip().to_canonical(), address.port());
    let mut hosts = headers.get_all(header::HOST).iter();
    let Some(host) = hosts.next().and_then(|host| host.to_str().ok()) else {
        return false;
    };
    hosts.next().is_none()
        && (host
            .parse::<SocketAddr>()
            .is_ok_and(|h| h == address || h == canonical)
            || (canonical.ip().is_loopback()
                && host.eq_ignore_ascii_case(&format!("localhost:{}", address.port()))))
}

fn allowed(
    headers: &tokio_tungstenite::tungstenite::http::HeaderMap,
    local: bool,
    extra: &[String],
) -> bool {
    let mut origins = headers.get_all(header::ORIGIN).iter();
    let Some(origin) = origins.next() else {
        return local
            && !headers.contains_key("sec-fetch-mode")
            && !headers.contains_key("sec-fetch-site");
    };
    let Ok(origin) = origin.to_str() else {
        return false;
    };
    origins.next().is_none()
        && (matches!(
            origin,
            "https://app.foxglove.dev"
                | "https://studio.foxglove.dev"
                | "https://lichtblick-suite.github.io"
                | "foxglove://studio"
                | "lichtblick://studio"
        ) || extra.iter().any(|entry| entry == origin))
}

async fn upgrade(stream: TcpStream, local: bool, origins: &[String]) -> Result<Socket> {
    let address = stream.local_addr().map_err(session_error)?;
    let config = WebSocketConfig::default()
        .max_frame_size(Some(MAX_INPUT))
        .max_message_size(Some(MAX_INPUT))
        // One CDR sample, Foxglove envelope and unmasked WebSocket header.
        .max_write_buffer_size(MAX_CDR + 13 + 10);
    #[allow(clippy::result_large_err)]
    let handshake = |req: &server::Request, mut res: server::Response| {
        let reject = |status| {
            let mut error = server::ErrorResponse::new(None);
            *error.status_mut() = status;
            error
        };
        if !valid_host(req.headers(), address) || !allowed(req.headers(), local, origins) {
            return Err(reject(
                tokio_tungstenite::tungstenite::http::StatusCode::FORBIDDEN,
            ));
        }
        let offered = req.headers().get_all(header::SEC_WEBSOCKET_PROTOCOL);
        let protocol = ["foxglove.sdk.v1", "foxglove.websocket.v1"]
            .into_iter()
            .find(|p| {
                offered
                    .iter()
                    .filter_map(|v| v.to_str().ok())
                    .flat_map(|v| v.split(','))
                    .any(|v| v.trim() == *p)
            })
            .ok_or_else(|| reject(tokio_tungstenite::tungstenite::http::StatusCode::BAD_REQUEST))?;
        res.headers_mut().insert(
            header::SEC_WEBSOCKET_PROTOCOL,
            HeaderValue::from_static(protocol),
        );
        Ok(res)
    };
    timeout(
        crate::MAX_DDS_RPC_WAIT,
        accept_hdr_async_with_config(stream, handshake, Some(config)),
    )
    .await
    .map_err(session_error)?
    .map_err(session_error)
}

struct Bridge {
    remote: origin::Consumer,
    ros: broadcast::Consumer,
    access: Option<Access>,
    panels: Arc<Semaphore>,
}

pub(super) async fn run(options: Options) -> Result<()> {
    options.validate()?;
    let credentials =
        crate::token::resolve_credentials(options.token, options.token_file.as_deref())?;
    let listener = TcpListener::bind(options.listen)
        .await
        .map_err(session_error)?;
    let inbound = cli::history_origin();
    let remote = inbound.consume();
    let mut client = crate::token::client_config()
        .init(Default::default())
        .map_err(session_error)?;
    let client_close = client.clone();
    if let Some(credentials) = credentials.clone() {
        client = client.with_credentials(credentials);
    }
    let publisher = if options.write {
        let outbound = moq_tokio::origin::spawn();
        client = client.with_publisher(outbound.consume().with_hidden(true));
        Some((outbound, cli::operator(options.command_path)?))
    } else {
        None
    };
    let connection = match client
        .with_subscriber(inbound)
        .connect(url::Url::parse(options.url.as_str()).map_err(session_error)?)
        .await
    {
        Ok(connection) => connection,
        Err(error) => {
            client_close.close().await;
            return Err(session_error(error));
        }
    };
    let token_reloader = match (options.token_file, credentials) {
        (Some(path), Some(initial)) => {
            crate::token::TokenReloader::spawn(path, connection.tokens(), initial)
        }
        _ => crate::token::TokenReloader::none(),
    };
    let mut robots = crate::relay::Robots::new(remote.clone(), connection.monitor());
    let mut bridge: Option<Arc<Bridge>> = None;
    let origins = Arc::new(options.origins);
    let mut clients = tokio::task::JoinSet::new();
    eprintln!(
        "moq-ros foxglove listening on ws://{}",
        listener.local_addr().map_err(session_error)?
    );
    eprintln!("moq-ros foxglove: waiting for robot");
    let shutdown = cli::shutdown_signal();
    tokio::pin!(shutdown);
    loop {
        tokio::select! {
            biased;
            _ = &mut shutdown => break,
            result = connection.closed() => {
                drop(token_reloader);
                client_close.close().await;
                return result.map_err(session_error);
            }
            robot = robots.available() => {
                // One command broadcast per robot lifetime. In particular a new
                // robot must never subscribe to the previous retained claim.
                clients.shutdown().await;
                drop(bridge.take());
                if let Some(ros) = robot.map_err(session_error)? {
                    let access = publisher.as_ref()
                        .filter(|_| ros.info().identity.as_ref().is_some_and(|id| !id.is_minted()))
                        .map(|(origin,command)|
                        Access::new(origin.clone(),remote.clone(),command,options.teleop,options.max_delay)
                    ).transpose()?;
                    eprintln!("moq-ros foxglove: robot online");
                    bridge = Some(Arc::new(Bridge {
                        ros, remote:remote.clone(), access,
                        panels:Arc::new(Semaphore::new(rpc::MAX_RPC_CONCURRENCY)),
                    }));
                } else {
                    eprintln!("moq-ros foxglove: waiting for robot");
                }
            }
            Some(done) = clients.join_next() => {
                if let Err(e) = done.map_err(session_error)? {
                    eprintln!("moq-ros foxglove: {e}");
                }
            }
            incoming = listener.accept(), if bridge.is_some() && clients.len() < rpc::MAX_RPC_CONCURRENCY => {
                let (stream, peer) = incoming.map_err(session_error)?;
                stream.set_nodelay(true).map_err(session_error)?;
                let Some(bridge) = bridge.clone() else {continue};
                let origins = origins.clone();
                clients.spawn(async move {
                    let socket = upgrade(stream, peer.ip().to_canonical().is_loopback(), &origins).await?;
                    serve(socket, bridge).await
                });
            }
        }
    }
    clients.shutdown().await;
    drop(token_reloader);
    drop(robots);
    if let Some(bridge) = bridge {
        match Arc::try_unwrap(bridge) {
            Ok(Bridge {
                access: Some(access),
                ..
            }) => {
                // Keep the finished tracks routable until the last release drains.
                let finished = access.finish();
                let result = match finished {
                    Ok(_finished) => connection
                        .drain(Duration::from_secs(2))
                        .await
                        .map_err(session_error),
                    Err(error) => {
                        let _ = connection.close().await;
                        Err(error)
                    }
                };
                client_close.close().await;
                return result;
            }
            Ok(Bridge { access: None, .. }) => {}
            Err(_) => {
                let _ = connection.close().await;
                client_close.close().await;
                return Err(session_error("Foxglove client still active"));
            }
        }
    }
    let _ = connection.close().await;
    client_close.close().await;
    Ok(())
}

fn text(value: Value) -> Message {
    Message::Text(value.to_string().into())
}

async fn send(socket: &mut Socket, message: Message) -> Result<()> {
    timeout(crate::MAX_DDS_RPC_WAIT, socket.send(message))
        .await
        .map_err(session_error)?
        .map_err(session_error)
}

// Heartbeats wait for a blocked socket, so release motion before the robot's
// dead-man timeout would latch an E-stop that Foxglove can't clear.
async fn deliver(socket: &mut Socket, writer: &mut Writer<'_>, message: Message) -> Result<()> {
    let limit = writer.limit();
    if !before(limit, send(socket, message), || writer.stop()).await? {
        return Ok(());
    }
    send(
        socket,
        text(json!({"op":"status","level":2,"message":"motion released: client is not reading"})),
    )
    .await
}

/// Finish `work`, calling `expire` if it is still running at `limit`. Returns whether it was.
async fn before(
    limit: Option<tokio::time::Instant>,
    work: impl Future<Output = Result<()>>,
    expire: impl FnOnce(),
) -> Result<bool> {
    tokio::pin!(work);
    let Some(limit) = limit else {
        return work.await.map(|()| false);
    };
    tokio::select! {
        biased;
        result = &mut work => return result.map(|()| false),
        _ = tokio::time::sleep_until(limit) => expire(),
    }
    work.await.map(|()| true)
}

#[derive(Deserialize)]
#[serde(tag = "op", rename_all = "camelCase", rename_all_fields = "camelCase")]
enum Control {
    Subscribe { subscriptions: Vec<Subscription> },
    Unsubscribe { subscription_ids: Vec<u32> },
    Advertise { channels: Vec<write::Advertisement> },
    Unadvertise { channel_ids: Vec<u32> },
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Subscription {
    id: u32,
    channel_id: u32,
}

#[derive(Default)]
struct Panels {
    /// The channel each open subscription shows.
    channels: HashMap<u32, (u32, tokio::sync::OwnedSemaphorePermit)>,
    /// This client's playhead once the robot's catalog has ended.
    playback: Option<Playback>,
    streams: StreamMap<u32, BoxStream<'static, Result<Message>>>,
}

impl Panels {
    fn subscribe(
        &mut self,
        bridge: &Arc<Bridge>,
        graph: &Graph,
        subscriptions: Vec<Subscription>,
    ) -> Result<()> {
        // Reserve at least half the shared panel budget for other clients.
        if self.channels.len() + subscriptions.len() > rpc::MAX_RPC_CONCURRENCY / 2 {
            return Err(session_error("too many panels for one client"));
        }
        let mut ids = HashSet::new();
        let permits = subscriptions
            .iter()
            .map(|sub| {
                if self.channels.contains_key(&sub.id)
                    || !ids.insert(sub.id)
                    || !graph.channels.contains_key(&sub.channel_id)
                {
                    return Err(session_error("duplicate subscription or unknown channel"));
                }
                bridge
                    .panels
                    .clone()
                    .try_acquire_owned()
                    .map_err(|_| session_error("too many panels"))
            })
            .collect::<Result<Vec<_>>>()?;
        for (sub, permit) in subscriptions.into_iter().zip(permits) {
            let source = graph.channels[&sub.channel_id].clone();
            self.channels.insert(sub.id, (sub.channel_id, permit));
            self.streams.insert(
                sub.id,
                panel(
                    bridge.clone(),
                    source,
                    graph.clock,
                    sub.id,
                    self.playback.clone(),
                ),
            );
        }
        Ok(())
    }

    /// The catalog ended, so the broadcast is a recording. Panels opened before
    /// that was known read the live edge, so start them over at the playhead.
    fn play(&mut self, bridge: &Arc<Bridge>, graph: &Graph) {
        let playback = Playback::new(graph.recording(bridge));
        for (id, (channel, _)) in &self.channels {
            let source = graph.channels[channel].clone();
            let stream = panel(
                bridge.clone(),
                source,
                graph.clock,
                *id,
                Some(playback.clone()),
            );
            self.streams.insert(*id, stream);
        }
        self.playback = Some(playback);
    }

    fn remove(&mut self, id: u32) {
        self.channels.remove(&id);
        self.streams.remove(&id);
    }
}

async fn serve(mut socket: Socket, bridge: Arc<Bridge>) -> Result<()> {
    let mut writer = Writer::new(&bridge).await?;
    let mut info = json!({"op":"serverInfo","name":"moq-ros","capabilities":[]});
    if writer.enabled() {
        info["capabilities"] = json!(["services", "clientPublish"]);
        info["supportedEncodings"] = json!(["cdr"]);
    }
    send(&mut socket, text(info)).await?;
    let mut catalogs = crate::catalog_snapshots(&bridge.ros)?;
    let mut graph = Graph::default();
    let mut panels = Panels::default();
    loop {
        let result = tokio::select! {
            catalog = catalogs.next(), if panels.playback.is_none() => {
                let Some(catalog) = catalog.map_err(session_error)? else {
                    panels.play(&bridge, &graph);
                    continue;
                };
                let messages = graph.update(crate::decode_remote_catalog(catalog.value)?, writer.enabled())?;
                panels.channels.retain(|id, (channel, _)| {
                    if graph.channels.contains_key(channel) { return true; }
                    panels.streams.remove(id);
                    false
                });
                writer.refresh(&graph)?;
                for msg in messages { deliver(&mut socket,&mut writer,msg).await?; }
                continue;
            }
            Some((id, sample)) = panels.streams.next(), if !panels.streams.is_empty() => {
                match sample {
                    Ok(msg) => {deliver(&mut socket,&mut writer,msg).await?; continue;}
                    Err(e) => {panels.remove(id); Err(e)}
                }
            }
            event = writer.event() => {
                if let Some(reply) = event? { deliver(&mut socket, &mut writer, reply).await?; }
                continue;
            }
            incoming = socket.next() => match incoming.transpose().map_err(session_error)? {
                None | Some(Message::Close(_)) => return Ok(()),
                Some(Message::Text(data)) if data.len() <= MAX_CATALOG_BYTES => match serde_json::from_str(&data) {
                    Ok(Control::Subscribe{subscriptions}) => panels.subscribe(&bridge,&graph,subscriptions),
                    Ok(Control::Unsubscribe{subscription_ids}) => {
                        for id in subscription_ids {panels.remove(id);}
                        Ok(())
                    }
                    Ok(Control::Advertise{channels}) => writer.advertise(&graph,channels),
                    Ok(Control::Unadvertise{channel_ids}) => writer.unadvertise(channel_ids),
                    Err(_) => Err(session_error("invalid or unsupported Foxglove operation")),
                },
                Some(Message::Binary(data)) => match writer.binary(&graph,data) {
                    Ok(Some(reply)) => {deliver(&mut socket,&mut writer,reply).await?; continue;}
                    Ok(None) => Ok(()),
                    Err(error) => Err(error),
                },
                Some(Message::Pong(data)) => {writer.pong(&data); Ok(())}
                Some(Message::Ping(_)) => {timeout(crate::MAX_DDS_RPC_WAIT,socket.flush()).await.map_err(session_error)?.map_err(session_error)?; Ok(())}
                _ => Err(session_error("invalid Foxglove message")),
            }
        };
        if let Err(error) = result {
            deliver(
                &mut socket,
                &mut writer,
                text(json!({"op":"status","level":2,"message":error.to_string()})),
            )
            .await?;
        }
    }
}

fn sample(id: u32, nanos: u64, cdr: &[u8]) -> Result<Message> {
    if !(4..=MAX_CDR).contains(&cdr.len()) {
        return Err(session_error("invalid CDR sample length"));
    }
    let mut bytes = BytesMut::with_capacity(13 + cdr.len());
    bytes.put_u8(1);
    bytes.put_u32_le(id);
    bytes.put_u64_le(nanos);
    bytes.extend_from_slice(cdr);
    Ok(Message::Binary(bytes.freeze()))
}

fn unix_nanos(clock: Option<CatalogClock>, stamp: moq_net::Timestamp) -> Result<u64> {
    let micros = match clock {
        Some(mapping) => mapping
            .unix_micros(
                stamp
                    .as_micros()
                    .map_err(session_error)?
                    .try_into()
                    .map_err(session_error)?,
            )
            .ok_or_else(|| session_error("ROS time overflow"))?,
        None => crate::now_micros()?.value(),
    };
    micros
        .checked_mul(1000)
        .ok_or_else(|| session_error("ROS time overflow"))
}

/// Panels skip samples this far behind live, like the robot's point clouds.
const MAX_LAG: Duration = Duration::from_secs(1);

fn latched(topic: &moq_ros_dds::CatalogTopic) -> bool {
    topic.qos_profile.contains("transient_local")
}

fn topic_subscription(transient_local: bool) -> moq_net::track::Subscription {
    if transient_local {
        // Every retained sample counts, however old.
        return crate::command_subscription();
    }
    moq_net::track::Subscription::default().with_ranges([moq_net::track::Range::from(
        moq_net::track::Start::Live {
            min: Some(Duration::ZERO),
            max: Some(MAX_LAG),
        },
    )
    .with_order(moq_net::track::Order::Ascending)])
}

/// Foxglove plays Annex B with the parameter sets in each keyframe, while a
/// rendition with a description has them out of band and length-prefixed units.
struct AnnexB {
    length_size: usize,
    prefix: Bytes,
}

impl AnnexB {
    fn new(config: &hang::catalog::VideoConfig) -> Result<Option<Self>> {
        use hang::catalog::VideoCodecKind;
        use moq_mux::codec::{annexb::build_prefix, h264::Avcc, h265::Hvcc};
        let Some(description) = &config.description else {
            return Ok(None);
        };
        Ok(match config.codec.kind() {
            VideoCodecKind::H264 => {
                let avcc = Avcc::parse(description).map_err(session_error)?;
                Some(Self {
                    length_size: avcc.length_size,
                    prefix: build_prefix(avcc.sps.iter().chain(&avcc.pps)),
                })
            }
            VideoCodecKind::H265 => {
                let hvcc = Hvcc::parse(description).map_err(session_error)?;
                Some(Self {
                    length_size: hvcc.length_size,
                    prefix: build_prefix(hvcc.vps.iter().chain(&hvcc.sps).chain(&hvcc.pps)),
                })
            }
            _ => None,
        })
    }

    fn convert(&self, payload: &[u8], keyframe: bool) -> Result<Bytes> {
        moq_mux::codec::annexb::from_length_prefixed(
            payload,
            self.length_size,
            keyframe.then_some(&self.prefix[..]),
        )
        .map_err(session_error)
    }
}

struct Video<'a> {
    annexb: Option<AnnexB>,
    format: &'static str,
    frame_id: &'a str,
    clock: Option<hang::catalog::Clock>,
    ros_clock: Option<CatalogClock>,
    schema: CompiledSchema,
}

impl<'a> Video<'a> {
    fn new(
        track: &'a crate::CameraTrack,
        name: &'a str,
        ros_clock: Option<CatalogClock>,
    ) -> Result<Self> {
        use hang::catalog::VideoCodecKind;
        let format = match track.config.codec.kind() {
            VideoCodecKind::H264 => "h264",
            VideoCodecKind::H265 => "h265",
            VideoCodecKind::AV1 => "av1",
            _ => return Err(session_error("unsupported video codec")),
        };
        Ok(Self {
            annexb: AnnexB::new(&track.config)?,
            format,
            frame_id: track.frame_id.as_deref().unwrap_or(name),
            clock: track.clock,
            ros_clock,
            schema: CompiledSchema::new(VIDEO_TYPE, VIDEO_MSG, VIDEO_REFS)
                .map_err(session_error)?,
        })
    }

    fn message(&self, id: u32, frame: moq_mux::container::Frame) -> Result<Message> {
        let nanos = match self.clock {
            Some(mapping) => mapping
                .wall_clock(frame.timestamp)
                .map_err(session_error)?
                .saturating_duration_since(kio::clock::Wall::UNIX_EPOCH)
                .as_nanos()
                .try_into()
                .map_err(session_error)?,
            None => unix_nanos(self.ros_clock, frame.timestamp)?,
        };
        let payload = match &self.annexb {
            Some(annexb) => annexb.convert(&frame.payload, frame.keyframe)?,
            None => frame.payload,
        };
        let metadata = json!({
            "timestamp":{"sec":nanos/1_000_000_000,"nanosec":nanos%1_000_000_000},
            "frame_id":self.frame_id, "format":self.format,
            "data":{"offset":0,"length":payload.len()}
        });
        let cdr = self
            .schema
            .encode_with_blobs(&metadata.to_string(), &payload)
            .map_err(session_error)?;
        sample(id, nanos, &cdr)
    }
}

type Reader = moq_mux::container::Consumer<moq_mux::catalog::hang::Wire>;

/// `None` once the track is gone: the encoder can replace it at any time.
async fn open_video(
    broadcast: &broadcast::Consumer,
    selected: &crate::CameraTrack,
    playback: Option<(&Playback, u64)>,
) -> Result<Option<Reader>> {
    let wire = moq_mux::catalog::hang::Wire::try_from(&selected.config).map_err(session_error)?;
    let track = match broadcast.track(&selected.name) {
        Err(error) if crate::clean_media_route_error(&error) => return Ok(None),
        track => track.map_err(session_error)?,
    };
    let request = match playback {
        Some((playback, position)) => Some(playback.subscription(&track, Some(position)).await?),
        None => None,
    };
    match track.subscribe(request).await {
        Err(error) if crate::clean_media_route_error(&error) => Ok(None),
        subscriber => Ok(Some(Reader::new(subscriber.map_err(session_error)?, wire))),
    }
}

async fn read_video(reader: &mut Reader) -> Result<Option<moq_mux::container::Frame>> {
    loop {
        return match reader.read().await {
            Ok(Some(moq_mux::container::Read::Frame { frame, .. })) => Ok(Some(frame)),
            Ok(Some(_)) => continue,
            Ok(None) => Ok(None),
            Err(moq_mux::Error::Moq(error)) if crate::clean_media_route_error(&error) => Ok(None),
            Err(error) => Err(session_error(error)),
        };
    }
}

// Dropping the stream drops even a pending catalog lookup or track subscribe.
// Poll only as the socket drains, so no panel can build a queue of samples.
fn panel(
    bridge: Arc<Bridge>,
    source: Source,
    clock: Option<CatalogClock>,
    id: u32,
    playback: Option<Playback>,
) -> BoxStream<'static, Result<Message>> {
    if let Some(playback) = playback {
        return recorded_panel(bridge, source, clock, id, playback);
    }
    Box::pin(async_stream::try_stream! {
        match source {
            Source::Topic(topic) => {
                let track = bridge.ros.track(&crate::topic_track_name(&topic.name)).map_err(session_error)?;
                let transient_local = latched(&topic);
                let subscriber = track.subscribe(topic_subscription(transient_local)).await.map_err(session_error)?;
                let mut samples = cli::topic_samples(subscriber, transient_local, None);
                while let Some(frame) = samples.next().await {
                    let (stamp, payload) = frame?;
                    yield sample(id, unix_nanos(clock, stamp)?, &payload)?;
                }
            }
            Source::Video(camera, _) => {
                // Pin named identities so sibling broadcasts cannot spoof a camera panel,
                // while leaving legacy transports with per-path minted identities unpinned.
                let identity = bridge
                    .ros
                    .info()
                    .identity
                    .clone()
                    .filter(|id| !id.is_minted());
                let mut cameras = bridge
                    .remote
                    .follow(camera.track.clone(), identity)
                    .map_err(session_error)?;
                loop {
                    let Some(broadcast) = cameras.available().await.map_err(session_error)? else {continue};
                    let mut selection = crate::open_camera_catalog(&broadcast,&camera,None).await?;
                    while let Some((selected, catalogs)) = selection {
                        let video = Video::new(&selected, &camera.name, clock)?;
                        if let Some(mut reader) = open_video(&broadcast, &selected, None).await? {
                            while let Some(frame) = read_video(&mut reader).await? {
                                yield video.message(id, frame)?;
                            }
                        }
                        // The encoder replaces the track on a resolution change.
                        // Keep catalog demand while waiting for that generation.
                        selection = crate::next_camera_catalog(catalogs,&camera,None,Some(&selected.name)).await?;
                    }
                }
            }
        }
        Err(session_error("Foxglove subscription ended"))?;
    })
}

/// Plays a finished recording at the client's playhead, then stays open until
/// the client unsubscribes.
fn recorded_panel(
    bridge: Arc<Bridge>,
    source: Source,
    clock: Option<CatalogClock>,
    id: u32,
    playback: Playback,
) -> BoxStream<'static, Result<Message>> {
    Box::pin(async_stream::try_stream! {
        match source {
            Source::Topic(topic) => {
                let track = bridge.ros.track(&crate::topic_track_name(&topic.name)).map_err(session_error)?;
                let subscription = playback.subscription(&track, None).await?;
                let subscriber = track.subscribe(subscription).await.map_err(session_error)?;
                let mut samples = cli::topic_samples(subscriber, latched(&topic), None);
                while let Some(frame) = samples.next().await {
                    let (stamp, payload) = frame?;
                    playback.pace(stamp).await?;
                    yield sample(id, unix_nanos(clock, stamp)?, &payload)?;
                }
            }
            Source::Video(camera, _) => {
                let broadcast = bridge.remote.request(camera.track.clone(), None).await.map_err(session_error)?;
                let tracks = bag::camera_tracks(&broadcast, &camera, None).await?;
                for (index, (_, selected)) in tracks.iter().enumerate() {
                    // The track recorded after this one takes over when it starts.
                    let until = tracks.get(index + 1).map_or(u64::MAX, |(start, _)| *start);
                    let position = playback.position().await?;
                    if until <= position {
                        continue;
                    }
                    let video = Video::new(selected, &camera.name, clock)?;
                    let Some(mut reader) = open_video(&broadcast, selected, Some((&playback, position))).await? else {continue};
                    while let Some(frame) = read_video(&mut reader).await? {
                        if bag::nanos(frame.timestamp)? >= until {
                            break;
                        }
                        playback.pace(frame.timestamp).await?;
                        yield video.message(id, frame)?;
                    }
                }
            }
        }
        std::future::pending::<()>().await;
    })
}

#[cfg(test)]
mod test;
