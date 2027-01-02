//! Native rmw_zenoh edge. Zenoh owns transport, Rattle owns graph syntax.
//! Only endpoints matching the local AMENT contract can enter the bridge.
use moq_ros_dds::{
    DdsQos, Durability, MAX_CATALOG_BYTES, MAX_CATALOG_ENTRIES, Reliability, SchemaCatalog,
    dds::MAX_RAW_CDR_BYTES,
};
use moq_ros_rattle::ros_zenoh_core::{self as ros, Kind, Qos, Token};
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::{
        Arc, Mutex,
        atomic::{AtomicI64, AtomicUsize, Ordering},
    },
    time::{SystemTime, UNIX_EPOCH},
};
use tokio::sync::{OwnedSemaphorePermit, Semaphore};
use zenoh::{
    Result, Session, Wait,
    bytes::ZBytes,
    key_expr::KeyExpr,
    liveliness::LivelinessToken,
    qos::{CongestionControl, Priority},
    sample::{Locality, Sample, SampleKind},
};
use zenoh_ext::{AdvancedPublisherBuilderExt, CacheConfig, z_deserialize, z_serialize};

mod rpc;
pub use rpc::{Client, Request, Server};
#[cfg(test)]
mod test;

type Gid = [u8; 16];
type Hashes = BTreeMap<String, String>;
type Attachment = (i64, i64, Gid);

fn attachment(sequence: i64, gid: Gid) -> Result<ZBytes> {
    let now: i64 = SystemTime::now()
        .duration_since(UNIX_EPOCH)?
        .as_nanos()
        .try_into()?;
    Ok(z_serialize(&(sequence, now, gid)))
}

fn decode(bytes: Option<&ZBytes>) -> Option<Attachment> {
    // Two int64 values and a Zenoh length-prefixed, fixed-size rmw_gid_t.
    let bytes = bytes.filter(|b| b.len() == 8 + 8 + 1 + 16)?;
    z_deserialize(bytes).ok()
}

fn rpc_qos() -> Qos {
    // Reliable, volatile, KeepLast(10). An omitted depth would mean 42.
    ros::parse_qos("::,10:,:,:,,").expect("valid static service profile")
}

fn qos(q: DdsQos) -> Qos {
    Qos {
        reliable: q.reliability == Reliability::Reliable,
        transient_local: q.durability == Durability::TransientLocal,
        depth: q.history_depth.clamp(1, MAX_CATALOG_ENTRIES as u64),
        ..rpc_qos()
    }
}

fn local(q: Qos) -> DdsQos {
    DdsQos {
        reliability: if q.reliable {
            Reliability::Reliable
        } else {
            Reliability::BestEffort
        },
        durability: if q.transient_local {
            Durability::TransientLocal
        } else {
            Durability::Volatile
        },
        history_depth: ros::history_depth(q) as u64,
    }
}

#[derive(Debug, Clone)]
struct Endpoint {
    kind: Kind,
    name: String,
    ty: String,
    qos: DdsQos,
    bridge: bool,
    zid: zenoh::session::ZenohId,
}

const NODE: &str = "moq_ros_bridge";
fn node(domain: u32, zid: zenoh::session::ZenohId) -> Token {
    Token {
        domain,
        zid: zid.to_string(),
        nid: 0,
        eid: 0,
        kind: Kind::Node,
        enclave: "/".into(),
        namespace: "/".into(),
        node: NODE.into(),
        name: String::new(),
        ty: String::new(),
        hash: String::new(),
        qos: None,
    }
}

fn parse(key: &KeyExpr, hashes: &Hashes) -> std::result::Result<Endpoint, ros::Error> {
    let e = ros::parse_endpoint(key.as_str())?;
    if hashes.get(&e.ty) != Some(&e.hash) {
        return Err(ros::Error::Invalid);
    }
    Ok(Endpoint {
        kind: e.kind,
        name: e.name,
        ty: e.ty,
        qos: local(e.qos.ok_or(ros::Error::Invalid)?),
        bridge: e.node == NODE,
        zid: e.zid.parse().map_err(|_| ros::Error::Invalid)?,
    })
}

#[derive(Debug, Default)]
struct Discovery {
    endpoints: BTreeMap<Gid, Endpoint>,
    bytes: usize,
    overflow: bool,
}

impl Discovery {
    fn observe(&mut self, s: Sample, hashes: &Hashes) {
        let key = s.key_expr();
        // GIDs cover the original bytes, including any omitted QoS fields.
        let Some(id) = ros::gid(key.as_bytes()) else {
            return;
        };
        if s.kind() == SampleKind::Delete {
            if self.endpoints.remove(&id).is_some() {
                self.bytes -= key.len()
            }
        } else if !self.endpoints.contains_key(&id) {
            let endpoint = match parse(key, hashes) {
                Ok(endpoint) => endpoint,
                Err(ros::Error::OutOfMemory) => {
                    self.overflow = true;
                    return;
                }
                Err(_) => return,
            };
            if self.endpoints.len() >= MAX_CATALOG_ENTRIES
                || self.bytes + key.len() > MAX_CATALOG_BYTES
            {
                self.overflow = true;
                return;
            }
            self.bytes += key.len();
            self.endpoints.insert(id, endpoint);
        }
    }
}

#[derive(Debug, Clone)]
pub struct Graph(Arc<Inner>);
#[derive(Debug)]
struct Inner {
    session: Session,
    node: Token,
    _token: LivelinessToken,
    next: AtomicUsize,
    discovery: Arc<Mutex<Discovery>>,
    hashes: Arc<Hashes>,
    // One full-size frame in transit and one being replaced. Charge the
    // entire graph, not a separate allowance per peer, writer or topic.
    incoming: Arc<Semaphore>,
    outgoing: Arc<Semaphore>,
    requests: Arc<Semaphore>,
}

#[derive(Debug, Default)]
pub struct Snapshot {
    pub topics: BTreeMap<String, (String, DdsQos)>,
    pub inputs: BTreeMap<String, (String, DdsQos)>,
    pub services: BTreeMap<String, String>,
    pub actions: BTreeMap<String, String>,
}

#[derive(Debug)]
struct Declaration {
    _token: LivelinessToken,
    key: String,
    gid: Gid,
    sequence: AtomicI64,
}
impl Declaration {
    fn next(&self) -> Result<(i64, ZBytes)> {
        let seq = self.sequence.fetch_add(1, Ordering::Relaxed);
        Ok((seq, attachment(seq, self.gid)?))
    }
}

impl Graph {
    /// In auto mode only a successful Zenoh handshake with a router is a
    /// positive probe. Keep the probed session to avoid a reconnect race.
    pub async fn open(
        domain: u32,
        schemas: &SchemaCatalog,
        port: u16,
        auto: bool,
    ) -> Result<Option<Self>> {
        let cfg = zenoh::Config::from_json5(&format!(
            r#"{{
            mode:"client",connect:{{endpoints:["tcp/127.0.0.1:{port}"]}},
            scouting:{{multicast:{{enabled:false}},gossip:{{enabled:false}}}},
            transport:{{link:{{protocols:["tcp"],rx:{{max_message_size:{}}}}}}}
        }}"#,
            MAX_RAW_CDR_BYTES + usize::from(u16::MAX)
        ))?;
        let session = match zenoh::open(cfg).await {
            Ok(s) => s,
            Err(_) if auto => return Ok(None),
            Err(e) => return Err(e),
        };
        if auto && session.info().routers_zid().await.next().is_none() {
            return Ok(None);
        }
        let node = node(domain, session.zid());
        let token = session
            .liveliness()
            .declare_token(ros::format_token(&node).map_err(|e| format!("ROS node token: {e:?}"))?)
            .await?;
        let hashes = Arc::new(schemas.endpoint_hashes());
        let discovery = Arc::new(Mutex::new(Discovery::default()));
        let state = discovery.clone();
        let types = hashes.clone();
        session
            .liveliness()
            .declare_subscriber(format!("@ros2_lv/{domain}/**"))
            .history(true)
            .callback(move |s| {
                if let Ok(mut state) = state.lock() {
                    state.observe(s, &types)
                }
            })
            .background()
            .await?;
        Ok(Some(Self(Arc::new(Inner {
            session,
            node,
            _token: token,
            next: AtomicUsize::new(1),
            discovery,
            hashes,
            incoming: Arc::new(Semaphore::new(MAX_RAW_CDR_BYTES * 2)),
            outgoing: Arc::new(Semaphore::new(MAX_RAW_CDR_BYTES * 2)),
            requests: Arc::new(Semaphore::new(MAX_RAW_CDR_BYTES)),
        }))))
    }

    fn declare(&self, kind: Kind, name: &str, ty: &str, qos: Qos) -> Result<Declaration> {
        let hash = self
            .0
            .hashes
            .get(ty)
            .ok_or_else(|| format!("missing RIHS01 for {ty}"))?;
        let key = ros::topic_key(self.0.node.domain, name, ty, hash)
            .map_err(|e| format!("ROS topic key: {e:?}"))?;
        let endpoint = Token {
            eid: self.0.next.fetch_add(1, Ordering::Relaxed) as u64,
            kind,
            name: name.into(),
            ty: ty.into(),
            hash: hash.clone(),
            qos: Some(qos),
            ..self.0.node.clone()
        };
        let lv = ros::format_token(&endpoint).map_err(|e| format!("ROS endpoint token: {e:?}"))?;
        let gid = ros::gid(lv.as_bytes()).ok_or("invalid ROS token length")?;
        let token = self.0.session.liveliness().declare_token(lv).wait()?;
        Ok(Declaration {
            key,
            gid,
            _token: token,
            sequence: AtomicI64::new(1),
        })
    }

    pub fn check(&self) -> Result<()> {
        if self
            .0
            .discovery
            .lock()
            .map_err(|_| "Zenoh discovery poisoned")?
            .overflow
        {
            return Err("Zenoh graph exceeds catalog limits".into());
        }
        Ok(())
    }
    pub fn snapshot(&self) -> Result<Snapshot> {
        let state = self
            .0
            .discovery
            .lock()
            .map_err(|_| "Zenoh discovery poisoned")?;
        if state.overflow {
            return Err("Zenoh graph exceeds catalog limits".into());
        }
        let mut out = Snapshot::default();
        let mut publishers = BTreeMap::new();
        for e in state.endpoints.values().filter(|e| !e.bridge) {
            match e.kind {
                Kind::Service => {
                    out.services.insert(e.name.clone(), e.ty.clone());
                }
                Kind::Publisher => {
                    publishers.insert(&e.name, &e.ty);
                    if !e.name.contains("/_action/") {
                        out.topics.insert(e.name.clone(), (e.ty.clone(), e.qos));
                    }
                }
                // Include command schemas for ROS-free operators, without
                // treating a reader's requested QoS as a writer's offer.
                Kind::Subscriber if e.ty.contains("/msg/") && !e.name.contains("/_action/") => {
                    out.inputs.insert(e.name.clone(), (e.ty.clone(), e.qos));
                }
                _ => {}
            }
        }
        out.inputs.retain(|name, _| !out.topics.contains_key(name));
        for (name, ty) in &out.services {
            if let Some(base) = name.strip_suffix("/_action/send_goal")
                && let Some(action) = ty.strip_suffix("_SendGoal")
                && out.services.get(&format!("{base}/_action/get_result"))
                    == Some(&format!("{action}_GetResult"))
                && out
                    .services
                    .get(&format!("{base}/_action/cancel_goal"))
                    .is_some_and(|v| v == "action_msgs/srv/CancelGoal")
                && publishers
                    .get(&format!("{base}/_action/feedback"))
                    .is_some_and(|v| **v == format!("{action}_FeedbackMessage"))
                && publishers
                    .get(&format!("{base}/_action/status"))
                    .is_some_and(|v| v.as_str() == "action_msgs/msg/GoalStatusArray")
            {
                out.actions.insert(base.to_owned(), action.to_owned());
            }
        }
        out.services.retain(|k, _| !k.contains("/_action/"));
        Ok(out)
    }

    pub fn has_reader(&self, name: &str, ty: &str) -> bool {
        self.0.discovery.lock().is_ok_and(|s| {
            !s.overflow
                && s.endpoints.values().any(|e| {
                    !e.bridge && e.kind == Kind::Subscriber && e.name == name && e.ty == ty
                })
        })
    }

    pub fn writers(&self, name: &str, ty: &str) -> Vec<Gid> {
        self.0
            .discovery
            .lock()
            .map(|s| {
                s.endpoints
                    .iter()
                    .filter(|(_, e)| {
                        !e.bridge && e.kind == Kind::Publisher && e.name == name && e.ty == ty
                    })
                    .map(|(id, _)| *id)
                    .collect()
            })
            .unwrap_or_default()
    }

    pub fn subscribe(&self, name: &str, ty: &str, profile: DdsQos) -> Result<Reader> {
        let qos = qos(profile);
        let declaration = self.declare(Kind::Subscriber, name, ty, qos)?;
        // History can arrive in one burst from several writers, even
        // with KeepLast(1). Allocate channel blocks only as samples arrive.
        let (tx, rx) = tokio::sync::mpsc::channel(MAX_CATALOG_ENTRIES);
        let inbox = Arc::new(Inbox {
            name: name.to_owned(),
            ty: ty.to_owned(),
            key: declaration.key.clone(),
            discovery: self.0.discovery.clone(),
            budget: self.0.incoming.clone(),
            tx,
        });
        let live = inbox.clone();
        // AdvancedSubscriber keeps unbounded per-source maps before delivering
        // to a handler. Subscribe first, then fetch from advanced publishers
        // through the same admission path as live samples.
        let sub = self
            .0
            .session
            .declare_subscriber(declaration.key.clone())
            .callback(move |sample| live.push(sample))
            .wait()?;
        Ok(Reader {
            _declaration: declaration,
            _sub: sub,
            rx,
            inbox,
            session: self.0.session.clone(),
            depth: ros::history_depth(qos),
            known: Default::default(),
            pending: Default::default(),
        })
    }

    /// Close the underlying Zenoh session with a bounded timeout so any queued
    /// final frames (such as a shutdown zero Twist) flush before process exit.
    pub async fn close(&self) {
        if let Err(error) =
            tokio::time::timeout(std::time::Duration::from_secs(2), self.0.session.close())
                .await
                .unwrap_or_else(|_| Err("Zenoh session close timed out".into()))
        {
            eprintln!("moq-ros: Zenoh session close failed: {error}");
        }
    }

    pub fn publisher(&self, name: &str, ty: &str, profile: DdsQos) -> Result<Publisher> {
        let congestion = match profile.reliability {
            Reliability::Reliable => CongestionControl::Block,
            Reliability::BestEffort => CongestionControl::Drop,
        };
        self.declare_publisher(
            name,
            ty,
            profile,
            congestion,
            Priority::DEFAULT,
            Locality::Any,
        )
    }

    /// Dedicated `/cmd_vel` motion publisher on a blocking OS thread with
    /// `Priority::RealTime` and `CongestionControl::Block`.
    ///
    /// Moving Twists coalesce latest-wins off the async bridge loop; a zero
    /// Twist stop preempts any pending moving Twist and reports non-delivery
    /// so `unsent_stop` stays armed until Zenoh accepts the stop.
    pub fn motion_publisher(
        &self,
        name: &str,
        ty: &str,
        profile: DdsQos,
    ) -> Result<MotionPublisher> {
        let publisher = self.declare_publisher(
            name,
            ty,
            profile,
            CongestionControl::Block,
            Priority::RealTime,
            // A match must mean that a robot hears the stop, not that this
            // bridge reads the topic too.
            Locality::Remote,
        )?;
        MotionPublisher::spawn(publisher)
    }

    /// Unacknowledged topic RPCs retain the reliable ROS declaration. On
    /// QoS links use a separate Zenoh queue so the fenced put cannot wait
    /// behind a blocking writer holding the default queue's producer lock.
    pub fn topic_rpc_publisher(&self, name: &str, ty: &str) -> Result<Publisher> {
        let profile = DdsQos {
            reliability: Reliability::Reliable,
            ..Default::default()
        };
        self.declare_publisher(
            name,
            ty,
            profile,
            CongestionControl::Drop,
            Priority::DataLow,
            Locality::Any,
        )
    }

    fn declare_publisher(
        &self,
        name: &str,
        ty: &str,
        profile: DdsQos,
        congestion: CongestionControl,
        priority: Priority,
        destination: Locality,
    ) -> Result<Publisher> {
        let qos = qos(profile);
        let declaration = self.declare(Kind::Publisher, name, ty, qos)?;
        let mut publisher = self
            .0
            .session
            .declare_publisher(declaration.key.clone())
            .congestion_control(congestion)
            .priority(priority)
            .allowed_destination(destination)
            .advanced();
        if profile.durability == Durability::TransientLocal {
            publisher = publisher
                .cache(CacheConfig::default().max_samples(ros::history_depth(qos)))
                .publisher_detection()
                .sample_miss_detection(Default::default());
        }
        Ok(Publisher {
            session: self.0.session.clone(),
            declaration,
            publisher: publisher.wait()?,
            budget: self.0.outgoing.clone(),
        })
    }
}

#[derive(Debug)]
struct Inbox {
    name: String,
    ty: String,
    key: String,
    discovery: Arc<Mutex<Discovery>>,
    budget: Arc<Semaphore>,
    tx: tokio::sync::mpsc::Sender<Queued>,
}
impl Inbox {
    fn push(&self, s: Sample) {
        if s.kind() != SampleKind::Put
            || s.key_expr().as_str() != self.key
            || !(4..=MAX_RAW_CDR_BYTES).contains(&s.payload().len())
        {
            return;
        }
        let Some((seq, _, gid)) = decode(s.attachment()) else {
            return;
        };
        if !self.discovery.lock().is_ok_and(|st| {
            !st.overflow
                && st.endpoints.get(&gid).is_some_and(|e| {
                    !e.bridge && e.kind == Kind::Publisher && e.name == self.name && e.ty == self.ty
                })
        }) {
            return;
        }
        let Ok(permit) = self
            .budget
            .clone()
            .try_acquire_many_owned((s.payload().len() + size_of::<Queued>()) as u32)
        else {
            return;
        };
        let _ = self.tx.try_send(Queued {
            _permit: permit,
            data: s.payload().clone(),
            gid,
            seq,
        });
    }
}
struct Queued {
    _permit: OwnedSemaphorePermit,
    data: ZBytes,
    gid: Gid,
    seq: i64,
}

#[derive(Debug)]
pub struct Reader {
    _declaration: Declaration,
    _sub: zenoh::pubsub::Subscriber<()>,
    rx: tokio::sync::mpsc::Receiver<Queued>,
    inbox: Arc<Inbox>,
    session: Session,
    depth: usize,
    known: BTreeSet<Gid>,
    pending: std::sync::Weak<()>,
}
impl Reader {
    /// Fetch cache history only when a new publisher is discovered. The
    /// callback's lifetime prevents overlapping queries during writer churn.
    pub fn history(&mut self, writers: &BTreeSet<Gid>) -> Result<()> {
        self.known.retain(|id| writers.contains(id));
        if writers.is_subset(&self.known) || self.pending.upgrade().is_some() {
            return Ok(());
        }
        let flight = Arc::new(());
        self.pending = Arc::downgrade(&flight);
        let fresh = writers
            .difference(&self.known)
            .copied()
            .collect::<BTreeSet<_>>();
        let inbox = Arc::downgrade(&self.inbox);
        let selector = format!(
            "{}/{}/**?_max={}",
            self.inbox.key,
            zenoh::KE_ADV_PREFIX,
            self.depth
        );
        self.session
            .get(selector)
            .accept_replies(zenoh::query::ReplyKeyExpr::Any)
            .target(zenoh::query::QueryTarget::All)
            .consolidation(zenoh::query::ConsolidationMode::None)
            .callback(move |reply| {
                let _guard = &flight;
                if let Ok(s) = reply.into_result()
                    && let Some((_, _, gid)) = decode(s.attachment())
                    && fresh.contains(&gid)
                    && let Some(inbox) = inbox.upgrade()
                {
                    inbox.push(s)
                }
            })
            .wait()?;
        self.known.clone_from(writers);
        Ok(())
    }
    /// Register the consumer's waker atomically with checking the inbox.
    pub fn poll_take(
        &mut self,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Option<(Gid, i64, Vec<u8>)>> {
        // A synchronous terminal flush must see the entire queued prefix
        // even after the Tokio task has spent its cooperative budget.
        if let Some(sample) = self.take() {
            return std::task::Poll::Ready(Some(sample));
        }
        self.rx
            .poll_recv(cx)
            .map(|sample| sample.map(|s| (s.gid, s.seq, s.data.to_bytes().into_owned())))
    }

    pub fn take(&mut self) -> Option<(Gid, i64, Vec<u8>)> {
        let s = self.rx.try_recv().ok()?;
        Some((s.gid, s.seq, s.data.to_bytes().into_owned()))
    }
}
struct Outgoing {
    data: Vec<u8>,
    _permit: OwnedSemaphorePermit,
}
impl AsRef<[u8]> for Outgoing {
    fn as_ref(&self) -> &[u8] {
        &self.data
    }
}
#[derive(Debug)]
pub struct Publisher {
    session: Session,
    budget: Arc<Semaphore>,
    declaration: Declaration,
    publisher: zenoh_ext::AdvancedPublisher<'static>,
}
impl Publisher {
    /// Wait for a subscriber without missing a match during registration.
    pub async fn wait_matched(&self) -> Result<()> {
        let listener = self.publisher.matching_listener().await?;
        while !self.matched()? {
            listener.recv_async().await?;
        }
        Ok(())
    }

    pub fn matched(&self) -> Result<bool> {
        Ok(self.publisher.matching_status().wait()?.matching())
    }
    pub fn write(&self, data: Vec<u8>) -> Result<()> {
        if !(4..=MAX_RAW_CDR_BYTES).contains(&data.len()) {
            return Err("invalid CDR frame length".into());
        }
        // Keep the reservation until the last Zenoh cache or transport
        // reference drops, including samples retained for late joiners.
        let permit = self
            .budget
            .clone()
            .try_acquire_many_owned(data.len() as u32)?;
        let bytes = bytes::Bytes::from_owner(Outgoing {
            data,
            _permit: permit,
        });
        self.publisher
            .put(bytes)
            .attachment(self.declaration.next()?.1)
            .wait()
    }

    fn write_direct(&self, data: Vec<u8>) -> Result<()> {
        if !(4..=MAX_RAW_CDR_BYTES).contains(&data.len()) {
            return Err("invalid CDR frame length".into());
        }
        self.publisher
            .put(bytes::Bytes::from(data))
            .attachment(self.declaration.next()?.1)
            .wait()
    }
}

/// Delivery state of the most recent motion stop submitted to [`MotionPublisher`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopState {
    Idle,
    InFlight,
    Failed,
}

#[derive(Debug, Clone, Default)]
struct StopProgress {
    completed_gen: u64,
    error: Option<String>,
}

#[derive(Debug, Default)]
struct MotionQueue {
    pending_stop: Option<(u64, Vec<u8>)>,
    pending_twist: Option<Vec<u8>>,
    requested_stop_gen: u64,
    completed_stop_gen: u64,
    stop_error: Option<String>,
    closed: bool,
    /// The stop in force, until a later moving Twist replaces it.
    stopped: Option<Vec<u8>>,
    /// A subscriber got a moving Twist and no stop since.
    moving: bool,
}

#[derive(Debug)]
struct MotionShared {
    queue: Mutex<MotionQueue>,
    wake: std::sync::Condvar,
    progress: tokio::sync::watch::Sender<StopProgress>,
}

/// Dedicated blocking OS-thread publisher for `/cmd_vel` motion frames.
///
/// Uses `Priority::RealTime` and `CongestionControl::Block` so bulk sensor
/// traffic cannot sit ahead of a stop and Zenoh never silently drops a zero
/// Twist. Moving Twists coalesce latest-wins; stops preempt queued moving
/// Twists and surface delivery errors asynchronously.
///
/// Zenoh also accepts a put while the router is away and then drops it, so the
/// stop in force is sent again whenever a subscriber returns.
#[derive(Debug)]
pub struct MotionPublisher {
    publisher: Arc<Publisher>,
    shared: Arc<MotionShared>,
    progress: tokio::sync::watch::Receiver<StopProgress>,
}

impl MotionShared {
    fn reassert_stop(&self) {
        let mut q = self
            .queue
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if q.pending_stop.is_none()
            && let Some(stop) = q.stopped.clone()
        {
            q.pending_stop = Some((q.requested_stop_gen, stop));
            self.wake.notify_one();
        }
    }
}

impl MotionPublisher {
    fn spawn(publisher: Publisher) -> Result<Self> {
        let publisher = Arc::new(publisher);
        let (progress_tx, progress_rx) = tokio::sync::watch::channel(StopProgress::default());
        let shared = Arc::new(MotionShared {
            queue: Mutex::new(MotionQueue::default()),
            wake: std::sync::Condvar::new(),
            progress: progress_tx,
        });
        let returned = shared.clone();
        publisher
            .publisher
            .matching_listener()
            .callback(move |status| {
                if status.matching() {
                    returned.reassert_stop();
                }
            })
            .background()
            .wait()?;
        let worker_pub = publisher.clone();
        let worker_shared = shared.clone();
        std::thread::Builder::new()
            .name("moq-ros-motion".into())
            .spawn(move || Self::run(worker_pub, worker_shared))
            .map_err(|error| format!("spawn Zenoh motion writer thread: {error}"))?;
        Ok(Self {
            publisher,
            shared,
            progress: progress_rx,
        })
    }

    fn run(publisher: Arc<Publisher>, shared: Arc<MotionShared>) {
        loop {
            let work = {
                let mut q = shared
                    .queue
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                loop {
                    if let Some((generation, stop)) = q.pending_stop.take() {
                        // A zero-Twist stop always preempts queued moving Twists.
                        q.pending_twist = None;
                        break Some((Some(generation), stop));
                    }
                    if let Some(twist) = q.pending_twist.take() {
                        break Some((None, twist));
                    }
                    if q.closed {
                        break None;
                    }
                    q = shared
                        .wake
                        .wait(q)
                        .unwrap_or_else(std::sync::PoisonError::into_inner);
                }
            };
            let Some((stop_gen, data)) = work else {
                break;
            };
            let result = publisher.write_direct(data);
            let matched = publisher.matched().unwrap_or(false);
            let mut q = shared
                .queue
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            match (stop_gen, result) {
                // The robot may still move, and nobody heard the stop. It is
                // sent again once a subscriber returns.
                (Some(_), Ok(())) if q.moving && !matched => {}
                (Some(generation), Ok(())) => {
                    q.moving = false;
                    q.completed_stop_gen = q.completed_stop_gen.max(generation);
                    if q.completed_stop_gen >= q.requested_stop_gen {
                        q.stop_error = None;
                    }
                    let _ = shared.progress.send(StopProgress {
                        completed_gen: q.completed_stop_gen,
                        error: q.stop_error.clone(),
                    });
                }
                (Some(generation), Err(error)) => {
                    if generation >= q.requested_stop_gen {
                        let message = error.to_string();
                        q.stop_error = Some(message.clone());
                        let _ = shared.progress.send(StopProgress {
                            completed_gen: q.completed_stop_gen,
                            error: Some(message),
                        });
                    }
                }
                (None, Ok(())) => q.moving |= matched,
                (None, Err(error)) => {
                    eprintln!("moq-ros: dropping cmd_vel: {error}");
                }
            }
        }
    }

    pub fn priority(&self) -> Priority {
        self.publisher.publisher.priority()
    }

    pub fn congestion_control(&self) -> CongestionControl {
        self.publisher.publisher.congestion_control()
    }

    pub async fn wait_matched(&self) -> Result<()> {
        self.publisher.wait_matched().await
    }

    pub fn matched(&self) -> Result<bool> {
        self.publisher.matched()
    }

    /// Submit a moving Twist without blocking the async event loop. Overwrites
    /// any previously queued moving Twist, and never preempts a pending stop.
    pub fn write_twist(&self, data: Vec<u8>) -> Result<()> {
        if !(4..=MAX_RAW_CDR_BYTES).contains(&data.len()) {
            return Err("invalid CDR frame length".into());
        }
        if self.publisher.session.is_closed() {
            return Err("Zenoh session closed".into());
        }
        let mut q = self
            .shared
            .queue
            .lock()
            .map_err(|_| "motion queue poisoned")?;
        if q.closed {
            return Err("motion writer closed".into());
        }
        if q.pending_stop.is_some() || q.completed_stop_gen < q.requested_stop_gen {
            return Ok(());
        }
        q.stopped = None;
        q.pending_twist = Some(data);
        self.shared.wake.notify_one();
        Ok(())
    }

    /// Submit a zero-Twist stop without blocking the async event loop.
    /// Preempts any queued moving Twist and arms delivery tracking until the
    /// blocking writer thread completes `put().wait()`.
    pub fn write_stop(&self, data: Vec<u8>) -> Result<()> {
        if !(4..=MAX_RAW_CDR_BYTES).contains(&data.len()) {
            return Err("invalid CDR frame length".into());
        }
        if self.publisher.session.is_closed() {
            return Err("Zenoh session closed".into());
        }
        let mut q = self
            .shared
            .queue
            .lock()
            .map_err(|_| "motion queue poisoned")?;
        if q.closed {
            return Err("motion writer closed".into());
        }
        q.requested_stop_gen = q.requested_stop_gen.saturating_add(1);
        q.pending_twist = None;
        q.stopped = Some(data.clone());
        q.pending_stop = Some((q.requested_stop_gen, data));
        q.stop_error = None;
        let _ = self.shared.progress.send(StopProgress {
            completed_gen: q.completed_stop_gen,
            error: None,
        });
        self.shared.wake.notify_one();
        Ok(())
    }

    pub fn stop_state(&self) -> StopState {
        let Ok(q) = self.shared.queue.lock() else {
            return StopState::Failed;
        };
        if q.stop_error.is_some() {
            StopState::Failed
        } else if q.completed_stop_gen < q.requested_stop_gen {
            StopState::InFlight
        } else {
            StopState::Idle
        }
    }

    /// Resolves with the delivery error if a submitted stop fails on the
    /// blocking writer thread.
    pub async fn stop_failed(&self) -> String {
        let mut rx = self.progress.clone();
        loop {
            if let Some(error) = rx.borrow_and_update().error.clone() {
                return error;
            }
            if rx.changed().await.is_err() {
                return "Zenoh motion writer stopped".into();
            }
        }
    }

    /// Wait until the most recently submitted stop has been accepted by Zenoh
    /// (`put().wait()` returned `Ok`), or until `timeout` / a write error occurs.
    pub async fn wait_for_stop(&self, timeout: std::time::Duration) -> bool {
        let target = {
            let Ok(q) = self.shared.queue.lock() else {
                return false;
            };
            if q.stop_error.is_some() {
                return false;
            }
            if q.completed_stop_gen >= q.requested_stop_gen {
                return true;
            }
            q.requested_stop_gen
        };
        let mut rx = self.progress.clone();
        matches!(
            tokio::time::timeout(
                timeout,
                rx.wait_for(|p| p.completed_gen >= target || p.error.is_some()),
            )
            .await,
            Ok(Ok(progress)) if progress.completed_gen >= target && progress.error.is_none()
        )
    }
}

impl Drop for MotionPublisher {
    fn drop(&mut self) {
        let mut q = self
            .shared
            .queue
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        q.closed = true;
        self.shared.wake.notify_one();
    }
}
