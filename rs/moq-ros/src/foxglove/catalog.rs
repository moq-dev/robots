//! Foxglove caches schemas by ID. Keep an ID across DDS discovery updates
//! only while its route and wire contract stay the same.
use super::*;
use crate::schema_store::{ResolvedSchema, SchemaError, SchemaStore};
use futures_util::{future::BoxFuture, stream::FuturesUnordered};
use moq_ros_dds::{CatalogCamera, CatalogClock, CatalogDocument, CatalogService, CatalogTopic};
use std::collections::{BTreeSet, VecDeque};

pub(super) type ResolvedMap = HashMap<(String, String), Result<Arc<ResolvedSchema>>>;

const MAX_SCHEMA_CONCURRENCY: usize = 8;
const COALESCE_WINDOW: Duration = Duration::from_millis(50);
const RETRY_BASE: Duration = Duration::from_millis(500);
const RETRY_MAX: Duration = Duration::from_secs(5);

type FetchFuture = BoxFuture<
    'static,
    (
        (String, String),
        std::result::Result<Arc<ResolvedSchema>, SchemaError>,
    ),
>;

/// Incremental, bounded-concurrency schema resolver for one Foxglove session.
///
/// Advertises ready channels without waiting for slow schemas, keeps in-flight fetches
/// across rapid catalog updates, and retries transient failures with capped backoff
/// while the catalog remains unchanged.
pub(super) struct Resolver {
    store: SchemaStore,
    ros: broadcast::Consumer,
    write: bool,
    doc: Option<CatalogDocument>,
    wanted: BTreeSet<(String, String)>,
    resolved: ResolvedMap,
    in_flight: HashSet<(String, String)>,
    queue: VecDeque<(String, String)>,
    retries: HashMap<(String, String), (tokio::time::Instant, Duration)>,
    tasks: FuturesUnordered<FetchFuture>,
    dirty: bool,
    flush_at: Option<tokio::time::Instant>,
}

impl Resolver {
    pub(super) fn new(store: SchemaStore, ros: broadcast::Consumer, write: bool) -> Self {
        Self {
            store,
            ros,
            write,
            doc: None,
            wanted: BTreeSet::new(),
            resolved: HashMap::new(),
            in_flight: HashSet::new(),
            queue: VecDeque::new(),
            retries: HashMap::new(),
            tasks: FuturesUnordered::new(),
            dirty: false,
            flush_at: None,
        }
    }

    pub(super) fn set_catalog(&mut self, doc: CatalogDocument) {
        let mut keys = BTreeSet::<(String, String)>::new();
        for topic in &doc.topics {
            keys.insert((topic.type_name.clone(), topic.type_hash.clone()));
        }
        if self.write {
            for service in &doc.services {
                keys.insert((service.request_type.clone(), service.request_hash.clone()));
                keys.insert((service.response_type.clone(), service.response_hash.clone()));
            }
        }
        self.resolved.retain(|k, _| keys.contains(k));
        self.retries.retain(|k, _| keys.contains(k));
        self.queue.retain(|k| keys.contains(k));
        self.wanted = keys;
        for key in &self.wanted {
            if matches!(self.resolved.get(key), Some(Ok(_))) {
                continue;
            }
            match self.store.get_cached(&key.0, &key.1) {
                Ok(Some(schema)) => {
                    self.retries.remove(key);
                    self.resolved.insert(key.clone(), Ok(schema));
                }
                Err(error) => {
                    self.retries.remove(key);
                    self.resolved.insert(key.clone(), Err(error));
                }
                Ok(None) => {
                    if !self.resolved.contains_key(key)
                        && !self.in_flight.contains(key)
                        && !self.retries.contains_key(key)
                        && !self.queue.contains(key)
                    {
                        self.queue.push_back(key.clone());
                    }
                }
            }
        }
        self.pump();
        self.doc = Some(doc);
        self.dirty = true;
        self.flush_at
            .get_or_insert_with(|| tokio::time::Instant::now() + COALESCE_WINDOW);
    }

    pub(super) fn has_initial_pending(&self) -> bool {
        self.dirty || !self.tasks.is_empty() || !self.queue.is_empty()
    }

    fn pump(&mut self) {
        while self.tasks.len() < MAX_SCHEMA_CONCURRENCY {
            let Some(key) = self.queue.pop_front() else {
                break;
            };
            if !self.wanted.contains(&key) || !self.in_flight.insert(key.clone()) {
                continue;
            }
            let store = self.store.clone();
            let ros = self.ros.clone();
            let (name, hash) = key.clone();
            self.tasks.push(Box::pin(async move {
                let result = store.resolve_classified(&ros, &name, &hash).await;
                (key, result)
            }));
        }
    }

    fn pending_keys(&self) -> HashSet<(String, String)> {
        self.in_flight
            .iter()
            .chain(self.queue.iter())
            .filter(|k| !self.resolved.contains_key(*k))
            .cloned()
            .collect()
    }

    fn next_retry_at(&self) -> Option<tokio::time::Instant> {
        self.retries.values().map(|(at, _)| *at).min()
    }

    fn take_snapshot(&mut self) -> (CatalogDocument, ResolvedMap, HashSet<(String, String)>) {
        self.dirty = false;
        self.flush_at = None;
        let doc = self.doc.clone().expect("dirty implies catalog present");
        let resolved = self
            .resolved
            .iter()
            .map(|(k, v)| {
                (
                    k.clone(),
                    match v {
                        Ok(s) => Ok(s.clone()),
                        Err(e) => Err(CliError::Session(e.to_string())),
                    },
                )
            })
            .collect();
        (doc, resolved, self.pending_keys())
    }

    /// Wait for the next ready catalog update (coalesced briefly while fast schemas
    /// finish, never blocked by slow schemas, and retrying transient failures).
    pub(super) async fn next_ready(
        &mut self,
    ) -> (CatalogDocument, ResolvedMap, HashSet<(String, String)>) {
        loop {
            if self.dirty && self.tasks.is_empty() && self.queue.is_empty() {
                return self.take_snapshot();
            }
            let flush_at = if self.dirty { self.flush_at } else { None };
            let retry_at = self.next_retry_at();
            tokio::select! {
                Some((key, result)) = self.tasks.next(), if !self.tasks.is_empty() => {
                    self.in_flight.remove(&key);
                    if self.wanted.contains(&key) {
                        match result {
                            Ok(schema) => {
                                self.retries.remove(&key);
                                self.resolved.insert(key, Ok(schema));
                            }
                            Err(SchemaError::Transient(msg)) => {
                                let backoff = self
                                    .retries
                                    .get(&key)
                                    .map(|(_, prev)| (*prev * 2).min(RETRY_MAX))
                                    .unwrap_or(RETRY_BASE);
                                self.retries
                                    .insert(key.clone(), (tokio::time::Instant::now() + backoff, backoff));
                                self.resolved.insert(key, Err(CliError::Session(msg)));
                            }
                            Err(error) => {
                                self.retries.remove(&key);
                                self.resolved.insert(key, Err(error.into_cli()));
                            }
                        }
                        self.dirty = true;
                        self.flush_at
                            .get_or_insert_with(|| tokio::time::Instant::now() + COALESCE_WINDOW);
                    }
                    self.pump();
                }
                _ = async {
                    match flush_at {
                        Some(at) => tokio::time::sleep_until(at).await,
                        None => std::future::pending().await,
                    }
                } => {
                    return self.take_snapshot();
                }
                _ = async {
                    match retry_at {
                        Some(at) => tokio::time::sleep_until(at).await,
                        None => std::future::pending().await,
                    }
                } => {
                    let now = tokio::time::Instant::now();
                    let due: Vec<(String, String)> = self
                        .retries
                        .iter()
                        .filter(|(_, (at, _))| *at <= now)
                        .map(|(k, _)| k.clone())
                        .collect();
                    for key in due {
                        if let Some((at, backoff)) = self.retries.get_mut(&key) {
                            // Keep backoff state until fetch succeeds, disarming timer while in flight.
                            *at = now + Duration::from_secs(3600);
                            let _ = backoff;
                        }
                        if !self.in_flight.contains(&key) && !self.queue.contains(&key) {
                            self.queue.push_back(key);
                        }
                    }
                    self.pump();
                }
            }
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub(super) enum Source {
    Topic(CatalogTopic),
    Video(CatalogCamera, String),
}

impl Source {
    fn name(&self) -> String {
        match self {
            Self::Topic(topic) => topic.name.clone(),
            Self::Video(_, name) => name.clone(),
        }
    }
}

#[derive(Default)]
pub(super) struct Graph {
    next: u32,
    pub clock: Option<CatalogClock>,
    pub channels: HashMap<u32, Source>,
    pub services: HashMap<u32, CatalogService>,
    pub document: Option<CatalogDocument>,
    pub schemas: HashMap<(String, String), Arc<ResolvedSchema>>,
    /// Entries this bridge can't describe, each reported once.
    skipped: HashSet<String>,
}

fn ros2msg(root: &str, refs: &str) -> String {
    let mut text = root.to_owned();
    for reference in refs.split("\n===\n").filter(|s| !s.is_empty()) {
        text.push_str("\n================================================================================\nMSG: ");
        text.push_str(reference);
    }
    text
}

struct Schemas<'a> {
    resolved: &'a ResolvedMap,
    verified: HashMap<(String, String), String>,
    remaining: usize,
}

impl Schemas<'_> {
    fn describe(&mut self, name: &str, hash: &str) -> Result<Value> {
        let key = (name.to_owned(), hash.to_owned());
        if !self.verified.contains_key(&key) {
            let entry = self
                .resolved
                .get(&key)
                .ok_or_else(|| session_error("missing ROS schema definition"))?;
            let schema = match entry {
                Ok(schema) => schema,
                Err(error) => return Err(CliError::Session(error.to_string())),
            };
            self.verified.insert(key.clone(), schema.ros2msg()?);
        }
        self.message(name, &self.verified[&key])
    }

    fn message(&self, name: &str, schema: &str) -> Result<Value> {
        if schema.len() > self.remaining {
            return Err(session_error(
                "expanded Foxglove schemas exceed message limit",
            ));
        }
        Ok(json!({"encoding":"cdr","schemaEncoding":"ros2msg","schemaName":name,"schema":schema}))
    }

    // Many topics can point at a single large type. Charge the expanded
    // wire size before retaining each advertisement in the batch.
    fn charge(&mut self, value: &Value) -> Result<()> {
        self.remaining = self
            .remaining
            .checked_sub(value.to_string().len() + 1)
            .ok_or_else(|| {
                session_error("expanded Foxglove advertisements exceed message limit")
            })?;
        Ok(())
    }
}

impl Graph {
    /// Everything advertised, which decides where a recording starts playing.
    pub fn recording(&self, bridge: &Bridge) -> bag::Sources {
        let mut volatile = std::collections::BTreeSet::new();
        let mut cameras = Vec::new();
        for source in self.channels.values() {
            match source {
                Source::Topic(topic) if latched(topic) => {}
                Source::Topic(topic) => {
                    volatile.insert(crate::topic_track_name(&topic.name));
                }
                Source::Video(camera, _) => cameras.push(camera.clone()),
            }
        }
        bag::Sources {
            ros: bridge.ros.clone(),
            volatile,
            origin: bridge.remote.clone(),
            cameras,
            rendition: None,
        }
    }

    fn allocate(&mut self) -> Result<u32> {
        self.next = self
            .next
            .checked_add(1)
            .ok_or_else(|| session_error("channel IDs exhausted"))?;
        Ok(self.next)
    }

    #[cfg(test)]
    pub fn update(
        &mut self,
        doc: CatalogDocument,
        resolved: ResolvedMap,
        write: bool,
    ) -> Result<Vec<Message>> {
        self.update_with_pending(doc, resolved, &HashSet::new(), write)
    }

    pub fn update_with_pending(
        &mut self,
        doc: CatalogDocument,
        resolved: ResolvedMap,
        pending: &HashSet<(String, String)>,
        write: bool,
    ) -> Result<Vec<Message>> {
        let initial = self.document.is_none();
        let mut messages = Vec::new();
        let mut schemas = Schemas {
            resolved: &resolved,
            verified: HashMap::new(),
            remaining: MAX_CDR,
        };
        let mut names = HashSet::new();
        let mut skipped = HashMap::new();
        let mut channels = Vec::new();
        let mut previous = self
            .channels
            .drain()
            .map(|(id, source)| (source.name(), (id, source)))
            .collect::<HashMap<_, _>>();
        for topic in &doc.topics {
            if !names.insert(topic.name.clone()) {
                return Err(session_error("duplicate Foxglove topic"));
            }
        }
        let videos = doc.cameras.iter().map(|camera| {
            let base = crate::camera_topic_name(camera, false);
            let mut name = base.clone();
            let mut suffix = 1;
            while !names.insert(name.clone()) {
                name = format!("{base}/moq_video_{suffix}");
                suffix += 1;
            }
            Source::Video(camera.clone(), name)
        });
        for source in doc.topics.iter().cloned().map(Source::Topic).chain(videos) {
            let name = source.name();
            if previous
                .get(&name)
                .is_some_and(|(_, old)| old == &source && self.clock == doc.clock)
            {
                if let Some((id, old)) = previous.remove(&name) {
                    self.channels.insert(id, old);
                }
                continue;
            }
            if let Source::Topic(t) = &source
                && pending.contains(&(t.type_name.clone(), t.type_hash.clone()))
            {
                continue;
            }
            let described = match &source {
                Source::Topic(t) => schemas.describe(&t.type_name, &t.type_hash),
                Source::Video(..) => schemas.message(VIDEO_TYPE, &ros2msg(VIDEO_MSG, VIDEO_REFS)),
            };
            // One unusable type must not hide the rest of the robot.
            let mut channel = match described {
                Ok(channel) => channel,
                Err(error) => {
                    skipped.insert(name, error);
                    continue;
                }
            };
            let id = self.allocate()?;
            channel["id"] = id.into();
            channel["topic"] = name.into();
            schemas.charge(&channel)?;
            channels.push(channel);
            self.channels.insert(id, source);
        }
        if !previous.is_empty() {
            let ids: Vec<_> = previous.values().map(|(id, _)| *id).collect();
            messages.push(text(json!({"op":"unadvertise","channelIds":ids})));
        }
        if initial || !channels.is_empty() {
            messages.push(text(json!({"op":"advertise","channels":channels})));
        }
        if write {
            names.clear();
            let mut services = Vec::new();
            let mut previous = self
                .services
                .drain()
                .map(|(id, s)| (s.name.clone(), (id, s)))
                .collect::<HashMap<_, _>>();
            for service in &doc.services {
                if !names.insert(service.name.clone()) {
                    return Err(session_error("duplicate Foxglove service"));
                }
                if previous
                    .get(&service.name)
                    .is_some_and(|(_, old)| old == service)
                {
                    if let Some((id, old)) = previous.remove(&service.name) {
                        self.services.insert(id, old);
                    }
                    continue;
                }
                if pending.contains(&(service.request_type.clone(), service.request_hash.clone()))
                    || pending
                        .contains(&(service.response_type.clone(), service.response_hash.clone()))
                {
                    continue;
                }
                let described = schemas
                    .describe(&service.request_type, &service.request_hash)
                    .and_then(|request| {
                        let response =
                            schemas.describe(&service.response_type, &service.response_hash)?;
                        Ok((request, response))
                    });
                let (request, response) = match described {
                    Ok(described) => described,
                    Err(error) => {
                        skipped.insert(format!("{} service", service.name), error);
                        continue;
                    }
                };
                let id = self.allocate()?;
                let advertisement = json!({
                    "id": id, "name":service.name,
                    "type":service.request_type.trim_end_matches("_Request"),
                    "request":request, "response":response,
                });
                schemas.charge(&advertisement)?;
                services.push(advertisement);
                self.services.insert(id, service.clone());
            }
            if !previous.is_empty() {
                let ids: Vec<_> = previous.values().map(|(id, _)| *id).collect();
                messages.push(text(json!({"op":"unadvertiseServices","serviceIds":ids})));
            }
            if initial || !services.is_empty() {
                messages.push(text(json!({"op":"advertiseServices","services":services})));
            }
        }
        for (name, error) in &skipped {
            if !self.skipped.contains(name) {
                messages.push(text(
                    json!({"op":"status","level":1,"message":format!("skipping {name}: {error}")}),
                ));
            }
        }
        self.skipped = skipped.into_keys().collect();
        self.clock = doc.clock;
        self.document = Some(doc);
        self.schemas = resolved
            .into_iter()
            .filter_map(|(k, v)| v.ok().map(|s| (k, s)))
            .collect();
        Ok(messages)
    }
}
