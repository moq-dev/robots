//! The local middleware boundary. The rest of the bridge owns demand, policy,
//! the catalog, and MoQ tracks regardless of which transport supplied a frame.
use super::*;
use moq_ros_dds::{CatalogAction, CatalogService, DdsQos, Durability, Reliability};
use moq_ros_zenoh as z;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Rmw {
    #[default]
    Auto,
    Dds,
    Zenoh,
}

impl std::str::FromStr for Rmw {
    type Err = CliError;
    fn from_str(value: &str) -> Result<Self, CliError> {
        match value {
            "auto" => Ok(Self::Auto),
            "dds" => Ok(Self::Dds),
            "zenoh" => Ok(Self::Zenoh),
            _ => Err(CliError::UnknownArgument(format!(
                "invalid --rmw {value}, expected auto, dds or zenoh"
            ))),
        }
    }
}

pub(super) type Graph = Arc<dyn LocalGraph>;
type Marker = Arc<tokio::sync::Mutex<RawCdrWriter>>;
#[derive(Clone)]
pub(crate) enum RpcGraph {
    Dds(rustdds::DomainParticipant, Option<Marker>),
    Zenoh(z::Graph),
}

struct Dds {
    participant: rustdds::DomainParticipant,
    publisher: rustdds::Publisher,
    subscriber: rustdds::Subscriber,
    marker: Marker,
}

pub(super) struct Discovery {
    monitor: DiscoveryMonitor,
    marker: Option<RawCdrReader>,
    ignored: BTreeSet<rustdds::GUID>,
    services: Vec<CatalogService>,
    actions: Vec<CatalogAction>,
}

impl Discovery {
    // A joined writer waits for its marker to be acknowledged before writing.
    // Drain these before filtering samples, independently of graph discovery.
    fn observe_markers(&mut self) -> Result<(), CliError> {
        if let Some(reader) = &mut self.marker {
            while let Some(s) = reader.take_next_sample().map_err(session_error)? {
                if let Some(gid) = is_bridge_marker(&s.into_value()) {
                    self.ignored.insert(gid);
                }
            }
        }
        Ok(())
    }
}

pub(super) struct Topic {
    pub name: String,
    pub ty: String,
    pub qos: rustdds::QosPolicies,
    pub retained_limit: usize,
    pub input_only: bool,
}

pub(super) trait LocalGraph: Send + Sync {
    fn rpc(&self) -> RpcGraph;
    fn observe(&self, discovery: &mut Discovery) -> Result<(), CliError>;
    fn discover(
        &self,
        discovery: &Discovery,
        services: &mut Vec<CatalogService>,
        actions: &mut Vec<CatalogAction>,
    ) -> Result<Vec<Topic>, CliError>;
    fn subscribe(&self, topic: &Topic) -> Result<Reader, CliError>;
    fn writers(&self, topic: &Topic) -> BTreeSet<[u8; 16]>;
    fn has_reader(&self, name: &str, ty: &str) -> bool;
    fn publisher(
        &self,
        name: &str,
        ty: &str,
        qos: &rustdds::QosPolicies,
    ) -> Result<Writer, CliError>;
    fn motion_publisher(
        &self,
        name: &str,
        ty: &str,
        qos: &rustdds::QosPolicies,
    ) -> Result<Writer, CliError>;
    fn media(&self, name: &str, ty: &str, depth: u16) -> Result<Media, CliError>;
    fn close(&self) -> futures_util::future::BoxFuture<'_, ()>;
}

async fn select(
    rmw: Rmw,
    domain: u32,
    schemas: &SchemaCatalog,
    port: u16,
) -> Result<Option<z::Graph>, CliError> {
    if rmw == Rmw::Dds {
        return Ok(None);
    }
    z::Graph::open(domain, schemas, port, rmw == Rmw::Auto)
        .await
        .map_err(session_error)
}

pub(super) async fn open(
    rmw: Rmw,
    config: &DdsConfig,
    schemas: &SchemaCatalog,
    up: bool,
) -> Result<(Graph, Discovery), CliError> {
    let mut discovery = Discovery {
        monitor: Default::default(),
        marker: None,
        ignored: Default::default(),
        services: schemas.services(),
        actions: schemas.actions(),
    };
    if let Some(graph) = select(rmw, config.domain_id, schemas, 7447).await? {
        return Ok((Arc::new(graph), discovery));
    }
    let participant = moq_ros_dds::open_rtps_participant(config)?;
    let publisher = participant
        .create_publisher(&topic_qos())
        .map_err(session_error)?;
    let subscriber = participant
        .create_subscriber(&topic_qos())
        .map_err(session_error)?;
    let topic = participant
        .create_topic(
            BRIDGE_MARKER_DDS_TOPIC.into(),
            BRIDGE_MARKER_DDS_TYPE.into(),
            &bridge_marker_qos(),
            rustdds::TopicKind::NoKey,
        )
        .map_err(session_error)?;
    if up {
        discovery.marker = Some(
            subscriber
                .create_datareader_no_key(&topic, Some(bridge_marker_qos()))
                .map_err(session_error)?,
        );
    }
    let marker = Arc::new(tokio::sync::Mutex::new(
        publisher
            .create_datawriter_no_key(&topic, Some(bridge_marker_qos()))
            .map_err(session_error)?,
    ));
    Ok((
        Arc::new(Dds {
            participant,
            publisher,
            subscriber,
            marker,
        }),
        discovery,
    ))
}

fn names(name: &str, ty: &str) -> Result<(String, String), CliError> {
    Ok((
        dds_topic_name(name).ok_or_else(|| session_error("invalid topic"))?,
        dds_type_name(ty).ok_or_else(|| session_error("invalid type"))?,
    ))
}

impl Dds {
    fn topic(
        &self,
        name: &str,
        ty: &str,
        qos: &rustdds::QosPolicies,
    ) -> Result<rustdds::Topic, CliError> {
        let (name, ty) = names(name, ty)?;
        self.participant
            .create_topic(name, ty, qos, rustdds::TopicKind::NoKey)
            .map_err(session_error)
    }
}

impl LocalGraph for Dds {
    fn rpc(&self) -> RpcGraph {
        RpcGraph::Dds(self.participant.clone(), Some(self.marker.clone()))
    }
    fn observe(&self, d: &mut Discovery) -> Result<(), CliError> {
        observe_fastdds_transport(&self.participant, &mut d.monitor);
        d.observe_markers()
    }
    fn discover(
        &self,
        d: &Discovery,
        services: &mut Vec<CatalogService>,
        actions: &mut Vec<CatalogAction>,
    ) -> Result<Vec<Topic>, CliError> {
        merge_discovered_rpc_catalog(
            &self.participant,
            &d.ignored,
            &d.services,
            &d.actions,
            services,
            actions,
        );
        let local_prefix = self.participant.guid().prefix;
        let topic_retained: BTreeMap<String, usize> = self
            .participant
            .discovered_topics()
            .into_iter()
            .map(|t| {
                (
                    t.topic_name().to_owned(),
                    retained_limit(&t.topic_data.qos()),
                )
            })
            .collect();
        let mut live = BTreeMap::<String, Topic>::new();
        for w in self.participant.discovered_writers() {
            let data = &w.publication_topic_data;
            if data.key.prefix == local_prefix
                || d.ignored.contains(&data.key)
                || data.topic_name == BRIDGE_MARKER_DDS_TOPIC
                || action_endpoint(&data.topic_name, &data.type_name, "").is_some()
            {
                continue;
            }
            let (Some(name), Some(ty)) = (
                ros_topic_name(&data.topic_name),
                ros_type_name(&data.type_name),
            ) else {
                continue;
            };
            let raw_qos = data.qos();
            let qos = discovered_qos(&raw_qos);
            let limit = topic_retained
                .get(&data.topic_name)
                .copied()
                .unwrap_or_else(|| retained_limit(&raw_qos));
            live.entry(name.clone())
                .and_modify(|existing| {
                    existing.retained_limit = existing.retained_limit.max(limit);
                    let transient = qos.durability()
                        == Some(rustdds::dds::qos::policy::Durability::TransientLocal)
                        || existing.qos.durability()
                            == Some(rustdds::dds::qos::policy::Durability::TransientLocal);
                    let reliable = matches!(
                        qos.reliability(),
                        Some(rustdds::dds::qos::policy::Reliability::Reliable { .. })
                    ) || matches!(
                        existing.qos.reliability(),
                        Some(rustdds::dds::qos::policy::Reliability::Reliable { .. })
                    );
                    let mut merged = rustdds::QosPolicyBuilder::new();
                    if transient {
                        merged = merged
                            .durability(rustdds::dds::qos::policy::Durability::TransientLocal);
                    }
                    if reliable {
                        merged = merged.reliable(std::time::Duration::from_millis(100).into());
                    } else {
                        merged = merged.best_effort();
                    }
                    existing.qos = discovered_qos(&merged.build());
                })
                .or_insert(Topic {
                    name,
                    ty,
                    qos,
                    retained_limit: limit,
                    input_only: false,
                });
        }
        let mut inputs = BTreeMap::<String, Topic>::new();
        for r in self.participant.discovered_readers() {
            let data = &r.subscription_topic_data;
            if data.key().prefix == local_prefix
                || data.topic_name() == BRIDGE_MARKER_DDS_TOPIC
                || action_endpoint(data.topic_name(), data.type_name(), "").is_some()
            {
                continue;
            }
            let (Some(name), Some(ty)) = (
                ros_topic_name(data.topic_name()),
                ros_type_name(data.type_name()),
            ) else {
                continue;
            };
            if live.contains_key(&name) || inputs.contains_key(&name) {
                continue;
            }
            let raw_qos = data.qos();
            inputs.insert(
                name.clone(),
                Topic {
                    name,
                    ty,
                    qos: discovered_qos(&raw_qos),
                    retained_limit: retained_limit(&raw_qos),
                    input_only: true,
                },
            );
        }
        Ok(live.into_values().chain(inputs.into_values()).collect())
    }
    fn subscribe(&self, t: &Topic) -> Result<Reader, CliError> {
        let topic = self.topic(&t.name, &t.ty, &t.qos)?;
        Ok(Reader::Dds(
            Box::new(
                self.subscriber
                    .create_datareader_no_key(&topic, Some(t.qos.clone()))
                    .map_err(session_error)?
                    .async_sample_stream(),
            ),
            self.participant.guid(),
        ))
    }
    fn writers(&self, t: &Topic) -> BTreeSet<[u8; 16]> {
        let name = format!("rt{}", t.name);
        self.participant
            .discovered_writers()
            .into_iter()
            .filter(|w| w.publication_topic_data.topic_name == name)
            .map(|w| w.publication_topic_data.key.to_bytes())
            .collect()
    }
    fn has_reader(&self, name: &str, _: &str) -> bool {
        has_local_reader(&self.participant, &format!("rt{name}"))
    }
    fn publisher(
        &self,
        name: &str,
        ty: &str,
        qos: &rustdds::QosPolicies,
    ) -> Result<Writer, CliError> {
        let topic = self.topic(name, ty, qos)?;
        Ok(Writer::Dds(Box::new(
            self.publisher
                .create_datawriter_no_key(&topic, Some(qos.clone()))
                .map_err(session_error)?,
        )))
    }
    fn motion_publisher(
        &self,
        name: &str,
        ty: &str,
        qos: &rustdds::QosPolicies,
    ) -> Result<Writer, CliError> {
        self.publisher(name, ty, qos)
    }
    fn media(&self, name: &str, ty: &str, depth: u16) -> Result<Media, CliError> {
        let (name, ty) = names(name, ty)?;
        Ok(Media::Dds(Box::new(MediaWriter::new(
            &self.participant,
            &self.publisher,
            name,
            ty,
            depth,
        )?)))
    }
    fn close(&self) -> futures_util::future::BoxFuture<'_, ()> {
        Box::pin(std::future::ready(()))
    }
}

pub(super) fn profile(q: &rustdds::QosPolicies) -> DdsQos {
    use rustdds::dds::qos::policy;
    DdsQos {
        reliability: if matches!(q.reliability(), Some(policy::Reliability::Reliable { .. })) {
            Reliability::Reliable
        } else {
            Reliability::BestEffort
        },
        durability: if q.durability() == Some(policy::Durability::TransientLocal) {
            Durability::TransientLocal
        } else {
            Durability::Volatile
        },
        history_depth: match q.history() {
            Some(policy::History::KeepLast { depth }) => {
                depth.clamp(1, MAX_RETAINED_FRAMES as i32) as u64
            }
            _ => retained_limit(q) as u64,
        },
    }
}

impl LocalGraph for z::Graph {
    fn rpc(&self) -> RpcGraph {
        RpcGraph::Zenoh(self.clone())
    }
    fn observe(&self, _: &mut Discovery) -> Result<(), CliError> {
        self.check().map_err(session_error)
    }
    fn discover(
        &self,
        d: &Discovery,
        services: &mut Vec<CatalogService>,
        actions: &mut Vec<CatalogAction>,
    ) -> Result<Vec<Topic>, CliError> {
        let snapshot = self.snapshot().map_err(session_error)?;
        *services = snapshot
            .services
            .into_iter()
            .filter_map(|(name, ty)| {
                let def = d
                    .services
                    .iter()
                    .find(|s| s.request_type.strip_suffix("_Request") == Some(&ty))?;
                Some(CatalogService {
                    name,
                    ..def.clone()
                })
            })
            .collect();
        *actions = snapshot
            .actions
            .into_iter()
            .filter_map(|(name, ty)| {
                let def = d
                    .actions
                    .iter()
                    .find(|a| a.goal_type.strip_suffix("_Goal") == Some(&ty))?;
                Some(CatalogAction {
                    name,
                    ..def.clone()
                })
            })
            .collect();
        Ok(snapshot
            .topics
            .into_iter()
            .map(|entry| (entry, false))
            .chain(snapshot.inputs.into_iter().map(|entry| (entry, true)))
            .map(|((name, (ty, q)), input_only)| Topic {
                input_only,
                name,
                ty,
                retained_limit: q.history_depth.clamp(1, MAX_RETAINED_PER_WRITER as u64) as usize,
                qos: remote_topic_qos(
                    (q.durability == Durability::TransientLocal).then_some("transient_local"),
                    (q.reliability == Reliability::Reliable).then_some("reliable"),
                    Some(q.history_depth),
                ),
            })
            .collect())
    }
    fn subscribe(&self, t: &Topic) -> Result<Reader, CliError> {
        Ok(Reader::Zenoh(Box::new(
            self.subscribe(&t.name, &t.ty, profile(&t.qos))
                .map_err(session_error)?,
        )))
    }
    fn writers(&self, t: &Topic) -> BTreeSet<[u8; 16]> {
        self.writers(&t.name, &t.ty).into_iter().collect()
    }
    fn has_reader(&self, name: &str, ty: &str) -> bool {
        self.has_reader(name, ty)
    }
    fn publisher(
        &self,
        name: &str,
        ty: &str,
        qos: &rustdds::QosPolicies,
    ) -> Result<Writer, CliError> {
        Ok(Writer::Zenoh(Box::new(
            self.publisher(name, ty, profile(qos))
                .map_err(session_error)?,
        )))
    }
    fn motion_publisher(
        &self,
        name: &str,
        ty: &str,
        qos: &rustdds::QosPolicies,
    ) -> Result<Writer, CliError> {
        Ok(Writer::ZenohMotion(Box::new(
            self.motion_publisher(name, ty, profile(qos))
                .map_err(session_error)?,
        )))
    }
    fn media(&self, name: &str, ty: &str, depth: u16) -> Result<Media, CliError> {
        Ok(Media::Zenoh(Box::new(
            self.publisher(
                name,
                ty,
                DdsQos {
                    history_depth: depth.into(),
                    reliability: Reliability::Reliable,
                    ..Default::default()
                },
            )
            .map_err(session_error)?,
        )))
    }
    fn close(&self) -> futures_util::future::BoxFuture<'_, ()> {
        Box::pin(self.close())
    }
}

pub(super) enum Reader {
    Dds(
        Box<rustdds::no_key::DataReaderStream<Vec<u8>, RawCdrAdapter>>,
        rustdds::GUID,
    ),
    Zenoh(Box<z::Reader>),
}
pub(super) type Sample = ([u8; 16], i64, Vec<u8>);

impl Discovery {
    pub fn ignored(&mut self, id: [u8; 16]) -> Result<bool, CliError> {
        self.observe_markers()?;
        Ok(self.ignored.contains(&rustdds::GUID::from_bytes(id)))
    }
}

impl Reader {
    pub fn history(&mut self, writers: &BTreeSet<[u8; 16]>) -> Result<(), CliError> {
        if let Self::Zenoh(reader) = self {
            reader.history(writers).map_err(session_error)?;
        }
        Ok(())
    }

    pub async fn next_sample(&mut self) -> Result<Sample, CliError> {
        use futures_util::StreamExt;
        match self {
            Self::Zenoh(r) => std::future::poll_fn(|cx| r.poll_take(cx))
                .await
                .ok_or_else(|| session_error("Zenoh topic reader closed")),
            Self::Dds(r, local) => loop {
                let sample = r
                    .next()
                    .await
                    .ok_or_else(|| session_error("DDS topic reader closed"))?
                    .map_err(session_error)?;
                let info = sample.sample_info();
                let id = info.writer_guid();
                if id.prefix != local.prefix {
                    return Ok((
                        id.to_bytes(),
                        info.sample_identity().sequence_number.into(),
                        sample.into_value(),
                    ));
                }
            },
        }
    }
}

pub(super) enum Writer {
    Dds(Box<RawCdrWriter>),
    Zenoh(Box<z::Publisher>),
    ZenohMotion(Box<z::MotionPublisher>),
}
impl Writer {
    pub fn write(&self, data: Vec<u8>) -> Result<(), CliError> {
        match self {
            Self::Dds(w) => w.write(data, None).map_err(session_error),
            Self::Zenoh(w) => w.write(data).map_err(session_error),
            Self::ZenohMotion(w) => w.write_twist(data).map_err(session_error),
        }
    }
    pub fn write_stop(&self, data: Vec<u8>) -> Result<(), CliError> {
        match self {
            Self::Dds(w) => w.write(data, None).map_err(session_error),
            Self::Zenoh(w) => w.write(data).map_err(session_error),
            Self::ZenohMotion(w) => w.write_stop(data).map_err(session_error),
        }
    }
    pub fn stop_state(&self) -> z::StopState {
        match self {
            Self::ZenohMotion(w) => w.stop_state(),
            Self::Dds(_) | Self::Zenoh(_) => z::StopState::Idle,
        }
    }
    pub async fn stop_failed(&self) -> String {
        match self {
            Self::ZenohMotion(w) => w.stop_failed().await,
            Self::Dds(_) | Self::Zenoh(_) => std::future::pending().await,
        }
    }
    pub fn guid(&self) -> Option<rustdds::GUID> {
        match self {
            Self::Dds(w) => Some(w.guid()),
            Self::Zenoh(_) | Self::ZenohMotion(_) => None,
        }
    }
    /// Wait until every matched reliable reader has acknowledged everything written so far, or
    /// until the dedicated Zenoh motion writer has accepted the latest stop, and return whether it
    /// completed in time.
    pub async fn wait_for_ack(&self, timeout: std::time::Duration) -> bool {
        match self {
            Self::Dds(w) => matches!(
                tokio::time::timeout(timeout, w.async_wait_for_acknowledgments()).await,
                Ok(Ok(true))
            ),
            Self::Zenoh(_) => true,
            Self::ZenohMotion(w) => w.wait_for_stop(timeout).await,
        }
    }
    pub async fn matched(&self) {
        match self {
            Self::Dds(w) => {
                let mut status = w.as_async_status_stream();
                while let Some(event) = futures_util::StreamExt::next(&mut status).await {
                    if let DataWriterStatus::PublicationMatched { current, .. } = event
                        && current.count() > 0
                    {
                        break;
                    }
                }
            }
            Self::Zenoh(w) => {
                let _ = w.wait_matched().await;
            }
            Self::ZenohMotion(w) => {
                let _ = w.wait_matched().await;
            }
        }
    }
}

pub(super) enum Media {
    Dds(Box<MediaWriter>),
    Zenoh(Box<z::Publisher>),
}
impl Media {
    pub fn guid(&self) -> Option<rustdds::GUID> {
        match self {
            Self::Dds(w) => Some(w.guid()),
            Self::Zenoh(_) => None,
        }
    }
    pub fn write(&mut self, data: Vec<u8>, keyframe: bool) -> Result<bool, CliError> {
        match self {
            Self::Dds(w) => w.write(data, keyframe),
            Self::Zenoh(w) => w.write(data).map(|_| true).map_err(session_error),
        }
    }
}
pub(super) async fn announce(
    graph: &Graph,
    name: &str,
    guid: Option<rustdds::GUID>,
) -> Result<bool, CliError> {
    if let Some(id) = guid
        && let RpcGraph::Dds(participant, Some(marker)) = graph.rpc()
    {
        return announce_bridge_writer(&participant, &marker, &format!("rt{name}"), id).await;
    }
    Ok(true)
}
#[cfg(test)]
impl From<rustdds::DomainParticipant> for RpcGraph {
    fn from(p: rustdds::DomainParticipant) -> Self {
        Self::Dds(p, None)
    }
}

#[cfg(test)]
#[path = "graph_test.rs"]
mod test;
