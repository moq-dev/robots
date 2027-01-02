//! Shared, bounded, RIHS01-verified cache and MoQ fetcher for `schema/<RIHS01>` tracks.
use crate::{CliError, MonotonicTimestamp, session_error};
use moq_net::{broadcast, track};
use moq_ros_dds::{
    CatalogAction, CatalogDocument, CatalogType, MAX_SCHEMA_BYTES, SchemaCatalog, TypeDocument,
    ros_bridge,
};
use moq_ros_rattle::CompiledSchema;
use parking_lot::Mutex;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::{Arc, OnceLock};
use std::time::Duration;
use tokio::sync::watch;

/// Maximum number of compiled schemas retained in one cache.
pub(crate) const MAX_CACHED_SCHEMAS: usize = 512;
/// Maximum total raw schema bytes accounted across one cache (16 MiB).
pub(crate) const MAX_CACHED_SCHEMA_BYTES: usize = 16 * 1024 * 1024;
/// Upper bound on fetching a single `schema/<RIHS01>` track so a slow or missing
/// schema never stalls a consumer indefinitely.
pub(crate) const DEFAULT_SCHEMA_FETCH_TIMEOUT: Duration = Duration::from_secs(5);

#[derive(Clone, Debug)]
pub(crate) struct ResolvedSchema {
    pub(crate) type_doc: TypeDocument,
    pub(crate) definition_json: String,
    pub(crate) compiled: CompiledSchema,
}

impl ResolvedSchema {
    pub(crate) fn catalog_type(&self) -> CatalogType {
        self.type_doc.to_catalog_type()
    }

    pub(crate) fn ros2msg(&self) -> Result<String, CliError> {
        moq_ros_rattle::ros_cdr::ros2msg_from_type_description(&self.definition_json).map_err(
            |error| {
                CliError::Session(format!(
                    "invalid schema {}: {error}",
                    self.type_doc.type_name
                ))
            },
        )
    }

    pub(crate) fn json_schema(&self) -> Result<serde_json::Value, CliError> {
        let text =
            moq_ros_rattle::ros_cdr::json_schema_from_type_description(&self.definition_json)
                .map_err(|error| {
                    CliError::Session(format!(
                        "invalid JSON schema {}: {error}",
                        self.type_doc.type_name
                    ))
                })?;
        serde_json::from_str(&text).map_err(|error| {
            CliError::Session(format!(
                "invalid JSON schema {}: {error}",
                self.type_doc.type_name
            ))
        })
    }
}

/// Validate raw `schema/<RIHS01>` bytes through Rattle (`ros_catalog` + `ros_schema`/`ros_cdr`),
/// verify the computed RIHS01 hash against both the track hash and document hash, and compile once.
pub(crate) fn verify_type_document_bytes_for_hash(
    bytes: &[u8],
    expected_hash: &str,
) -> Result<ResolvedSchema, CliError> {
    if !ros_bridge::valid_canonical_hash(expected_hash.as_bytes()) {
        return Err(CliError::Session(format!(
            "invalid canonical RIHS01 hash: {expected_hash}"
        )));
    }
    if bytes.len() > MAX_SCHEMA_BYTES {
        return Err(CliError::Session(format!(
            "schema {expected_hash} exceeds {MAX_SCHEMA_BYTES} bytes"
        )));
    }
    let type_doc = TypeDocument::from_json_bytes(bytes).map_err(|error| {
        CliError::Session(format!("invalid schema document {expected_hash}: {error}"))
    })?;
    if type_doc.type_hash != expected_hash {
        return Err(CliError::Session(format!(
            "schema track RIHS01 hash mismatch: document {} != expected {expected_hash}",
            type_doc.type_hash
        )));
    }
    verify_type_document(type_doc)
}

/// Verify an already-parsed `TypeDocument`'s RIHS01 hash via proven Rattle and compile it.
pub(crate) fn verify_type_document(type_doc: TypeDocument) -> Result<ResolvedSchema, CliError> {
    if !ros_bridge::valid_canonical_hash(type_doc.type_hash.as_bytes()) {
        return Err(CliError::Session(format!(
            "invalid canonical RIHS01 hash for {}: {}",
            type_doc.type_name, type_doc.type_hash
        )));
    }
    if type_doc.definition.type_description.type_name != type_doc.type_name {
        return Err(CliError::Session(format!(
            "schema type_name mismatch for {}: definition names {}",
            type_doc.type_name, type_doc.definition.type_description.type_name
        )));
    }
    let definition_json = serde_json::to_string(&type_doc.definition).map_err(|error| {
        CliError::Session(format!(
            "invalid schema definition {}: {error}",
            type_doc.type_name
        ))
    })?;
    let computed =
        moq_ros_rattle::ros_cdr::hash_type_description(&definition_json).map_err(|error| {
            CliError::Session(format!(
                "invalid schema definition {}: {error}",
                type_doc.type_name
            ))
        })?;
    if computed != type_doc.type_hash {
        return Err(CliError::Session(format!(
            "schema RIHS01 hash mismatch for {}: computed {computed} != {}",
            type_doc.type_name, type_doc.type_hash
        )));
    }
    let compiled = CompiledSchema::from_type_description(&definition_json).map_err(|error| {
        CliError::Session(format!("invalid schema {}: {error}", type_doc.type_name))
    })?;
    Ok(ResolvedSchema {
        type_doc,
        definition_json,
        compiled,
    })
}

struct CacheEntry {
    schema: Arc<ResolvedSchema>,
    weight: usize,
    last_used: u64,
}

struct Cache {
    entries: HashMap<String, CacheEntry>,
    bytes: usize,
    clock: u64,
    max_entries: usize,
    max_bytes: usize,
}

impl Cache {
    fn new(max_entries: usize, max_bytes: usize) -> Self {
        Self {
            entries: HashMap::new(),
            bytes: 0,
            clock: 0,
            max_entries,
            max_bytes,
        }
    }

    fn get(&mut self, hash: &str) -> Option<Arc<ResolvedSchema>> {
        let entry = self.entries.get_mut(hash)?;
        self.clock = self.clock.wrapping_add(1);
        entry.last_used = self.clock;
        Some(entry.schema.clone())
    }

    fn insert(&mut self, hash: String, schema: Arc<ResolvedSchema>, weight: usize) {
        let weight = weight.max(1);
        if self.max_entries == 0 || weight > self.max_bytes {
            return;
        }
        if let Some(existing) = self.entries.remove(&hash) {
            self.bytes = self.bytes.saturating_sub(existing.weight);
        }
        while self.entries.len() >= self.max_entries
            || self.bytes.saturating_add(weight) > self.max_bytes
        {
            let Some(victim) = self
                .entries
                .iter()
                .min_by_key(|(_, entry)| entry.last_used)
                .map(|(k, _)| k.clone())
            else {
                break;
            };
            if let Some(removed) = self.entries.remove(&victim) {
                self.bytes = self.bytes.saturating_sub(removed.weight);
            }
        }
        self.clock = self.clock.wrapping_add(1);
        self.bytes = self.bytes.saturating_add(weight);
        self.entries.insert(
            hash,
            CacheEntry {
                schema,
                weight,
                last_used: self.clock,
            },
        );
    }
}

/// Classified schema resolution failure so long-lived and export consumers can distinguish
/// absent tracks and transient transport/timeout errors from permanent validation failures.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum SchemaError {
    /// Track does not exist or ended cleanly with no group (e.g., an interrupted archive `.info`).
    Absent(String),
    /// Transient transport or timeout failure — safe to retry with backoff.
    Transient(String),
    /// Permanent validation, RIHS01 mismatch, size limit, or malformed document error — fail closed.
    Invalid(String),
}

impl std::fmt::Display for SchemaError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Absent(msg) | Self::Transient(msg) | Self::Invalid(msg) => f.write_str(msg),
        }
    }
}

impl SchemaError {
    pub(crate) fn into_cli(self) -> CliError {
        CliError::Session(self.to_string())
    }
}

type InFlightKey = (Option<String>, String);
type InFlightResult = Result<Arc<ResolvedSchema>, SchemaError>;

struct Inner {
    cache: Mutex<Cache>,
    in_flight: Mutex<HashMap<InFlightKey, watch::Receiver<Option<InFlightResult>>>>,
    timeout: Duration,
}

struct InFlightGuard {
    inner: Arc<Inner>,
    key: InFlightKey,
}

impl Drop for InFlightGuard {
    fn drop(&mut self) {
        self.inner.in_flight.lock().remove(&self.key);
    }
}

/// Bounded LRU cache of RIHS01-verified schemas shared across topics, services, actions,
/// and robots within a process.
#[derive(Clone)]
pub(crate) struct SchemaStore {
    inner: Arc<Inner>,
}

impl Default for SchemaStore {
    fn default() -> Self {
        Self::new()
    }
}

impl SchemaStore {
    /// Process-wide shared cache, keyed by content-addressed RIHS01 hash so identical types
    /// across robots and subsystems are fetched and compiled once.
    pub(crate) fn shared() -> Self {
        static SHARED: OnceLock<SchemaStore> = OnceLock::new();
        SHARED.get_or_init(Self::new).clone()
    }

    pub(crate) fn new() -> Self {
        Self::with_limits(
            MAX_CACHED_SCHEMAS,
            MAX_CACHED_SCHEMA_BYTES,
            DEFAULT_SCHEMA_FETCH_TIMEOUT,
        )
    }

    pub(crate) fn with_limits(max_entries: usize, max_bytes: usize, timeout: Duration) -> Self {
        Self {
            inner: Arc::new(Inner {
                cache: Mutex::new(Cache::new(max_entries, max_bytes)),
                in_flight: Mutex::new(HashMap::new()),
                timeout,
            }),
        }
    }

    pub(crate) fn get_cached(
        &self,
        type_name: &str,
        type_hash: &str,
    ) -> Result<Option<Arc<ResolvedSchema>>, CliError> {
        let Some(cached) = self.inner.cache.lock().get(type_hash) else {
            return Ok(None);
        };
        if cached.type_doc.type_name != type_name {
            return Err(CliError::Session(format!(
                "schema type_name mismatch for {type_hash}: cached {} != catalog {type_name}",
                cached.type_doc.type_name
            )));
        }
        Ok(Some(cached))
    }

    #[cfg(test)]
    pub(crate) fn cached_len(&self) -> usize {
        self.inner.cache.lock().entries.len()
    }

    #[cfg(test)]
    pub(crate) fn cached_bytes(&self) -> usize {
        self.inner.cache.lock().bytes
    }

    /// Resolve a schema by `(type_name, type_hash)` from cache or by subscribing once to
    /// `schema/<RIHS01>` on `broadcast`.
    pub(crate) async fn resolve(
        &self,
        broadcast: &broadcast::Consumer,
        type_name: &str,
        type_hash: &str,
    ) -> Result<Arc<ResolvedSchema>, CliError> {
        self.resolve_classified(broadcast, type_name, type_hash)
            .await
            .map_err(SchemaError::into_cli)
    }

    /// Resolve a schema by `(type_name, type_hash)`, preserving whether a failure was
    /// `Absent`, `Transient`, or permanent `Invalid`.
    pub(crate) async fn resolve_classified(
        &self,
        broadcast: &broadcast::Consumer,
        type_name: &str,
        type_hash: &str,
    ) -> Result<Arc<ResolvedSchema>, SchemaError> {
        let track_name = ros_bridge::schema_track_name(type_hash.as_bytes());
        if track_name.is_empty() {
            return Err(SchemaError::Invalid(format!(
                "invalid canonical RIHS01 hash for {type_name}: {type_hash}"
            )));
        }
        if let Some(cached) = self
            .get_cached(type_name, type_hash)
            .map_err(|e| SchemaError::Invalid(e.to_string()))?
        {
            return Ok(cached);
        }

        let scope = broadcast.info().identity.as_ref().map(|id| id.to_string());
        let key = (scope, type_hash.to_owned());
        loop {
            let role = {
                let mut map = self.inner.in_flight.lock();
                if let Some(rx) = map.get(&key) {
                    Err(rx.clone())
                } else {
                    let (tx, rx) = watch::channel(None);
                    map.insert(key.clone(), rx);
                    Ok(tx)
                }
            };
            match role {
                Err(mut rx) => {
                    let waited =
                        tokio::time::timeout(self.inner.timeout, rx.wait_for(|v| v.is_some()))
                            .await
                            .map_err(|_| {
                                SchemaError::Transient(format!(
                                    "timed out waiting for schema track {track_name}"
                                ))
                            })?;
                    match waited {
                        Ok(guard) => {
                            let result = guard.as_ref().expect("wait_for checked is_some").clone();
                            return match result {
                                Ok(schema) => {
                                    if schema.type_doc.type_name != type_name {
                                        Err(SchemaError::Invalid(format!(
                                            "schema type_name mismatch for {type_hash}: document {} != catalog {type_name}",
                                            schema.type_doc.type_name
                                        )))
                                    } else {
                                        Ok(schema)
                                    }
                                }
                                Err(err) => Err(err),
                            };
                        }
                        // The leading task was cancelled before finishing; retry so we take over.
                        Err(_) => {
                            if let Some(cached) = self
                                .get_cached(type_name, type_hash)
                                .map_err(|e| SchemaError::Invalid(e.to_string()))?
                            {
                                return Ok(cached);
                            }
                            continue;
                        }
                    }
                }
                Ok(tx) => {
                    let _guard = InFlightGuard {
                        inner: self.inner.clone(),
                        key: key.clone(),
                    };
                    let fetched = self
                        .fetch_and_verify(broadcast, &track_name, type_hash)
                        .await;
                    match fetched {
                        Ok((schema, raw_len)) => {
                            let schema = Arc::new(schema);
                            self.inner.cache.lock().insert(
                                type_hash.to_owned(),
                                schema.clone(),
                                raw_len,
                            );
                            let _ = tx.send(Some(Ok(schema.clone())));
                            if schema.type_doc.type_name != type_name {
                                return Err(SchemaError::Invalid(format!(
                                    "schema type_name mismatch for {type_hash}: document {} != catalog {type_name}",
                                    schema.type_doc.type_name
                                )));
                            }
                            return Ok(schema);
                        }
                        Err(error) => {
                            let _ = tx.send(Some(Err(error.clone())));
                            return Err(error);
                        }
                    }
                }
            }
        }
    }

    async fn fetch_and_verify(
        &self,
        broadcast: &broadcast::Consumer,
        track_name: &str,
        expected_hash: &str,
    ) -> Result<(ResolvedSchema, usize), SchemaError> {
        let map_moq = |error: moq_net::Error| -> SchemaError {
            match error {
                moq_net::Error::Stream(moq_net::StreamError::NotFound) => {
                    SchemaError::Absent(format!("schema track {track_name} not found"))
                }
                other => SchemaError::Transient(session_error(other).to_string()),
            }
        };
        let bytes = tokio::time::timeout(self.inner.timeout, async {
            let track = broadcast.track(track_name).map_err(map_moq)?;
            let subscription = track::Subscription::default()
                .with_ranges([track::Range::ALL.with_order(track::Order::Ascending)]);
            let mut ordered = track
                .subscribe(subscription)
                .await
                .map_err(map_moq)?
                .ordered();
            let mut group = ordered
                .next_group()
                .await
                .map_err(map_moq)?
                .ok_or_else(|| {
                    SchemaError::Absent(format!("schema track {track_name} is empty"))
                })?;
            let mut frame = group.next_frame().await.map_err(map_moq)?.ok_or_else(|| {
                SchemaError::Invalid(format!("schema track {track_name} has no frame"))
            })?;
            if frame.size > MAX_SCHEMA_BYTES as u64 {
                return Err(SchemaError::Invalid(format!(
                    "schema track {track_name} frame is {} bytes, above {MAX_SCHEMA_BYTES}",
                    frame.size
                )));
            }
            let payload = frame.read_all().await.map_err(map_moq)?;
            if payload.len() > MAX_SCHEMA_BYTES {
                return Err(SchemaError::Invalid(format!(
                    "schema track {track_name} exceeded {MAX_SCHEMA_BYTES} bytes"
                )));
            }
            Ok::<_, SchemaError>(payload)
        })
        .await
        .map_err(|_| {
            SchemaError::Transient(format!("timed out fetching schema track {track_name}"))
        })??;
        let raw_len = bytes.len();
        let resolved = verify_type_document_bytes_for_hash(&bytes, expected_hash)
            .map_err(|e| SchemaError::Invalid(e.to_string()))?;
        Ok((resolved, raw_len))
    }
}

/// Publish one immutable, listed `schema/<RIHS01>` track for `doc` (`max_age = None`,
/// `Compression::Deflate`, single group closed cleanly with `group.finish_at(...)`).
pub(crate) fn publish_type_document_track(
    broadcast: &broadcast::Producer,
    track_info: &track::Info,
    clock: &mut MonotonicTimestamp,
    doc: &TypeDocument,
) -> Result<Option<track::Finished>, CliError> {
    let track_name = ros_bridge::schema_track_name(doc.type_hash.as_bytes());
    if track_name.is_empty() {
        return Err(CliError::Session(format!(
            "invalid canonical RIHS01 hash for {}: {}",
            doc.type_name, doc.type_hash
        )));
    }
    let bytes = doc.to_json_bytes().map_err(|error| {
        CliError::Session(format!(
            "invalid schema document {} ({}): {error}",
            doc.type_name, doc.type_hash
        ))
    })?;
    let Some(track) = broadcast.create_track(track_name.as_str(), track_info.clone()) else {
        return Ok(None);
    };
    let ts = clock.next()?;
    let group = track
        .append_group(moq_net::frame::Frame::new(ts, bytes))
        .map_err(session_error)?;
    group.finish_at(ts.value()).map_err(session_error)?;
    let finished = track.finish().map_err(session_error)?;
    Ok(Some(finished))
}

/// Publish immutable listed `schema/<RIHS01>` tracks for every unique RIHS01 hash referenced by
/// `document` that has not already been published on this broadcast.
pub(crate) fn publish_schema_tracks(
    broadcast: &broadcast::Producer,
    track_info: &track::Info,
    clock: &mut MonotonicTimestamp,
    schemas: &SchemaCatalog,
    document: &CatalogDocument,
    published: &mut BTreeMap<String, track::Finished>,
) -> Result<(), CliError> {
    let mut referenced = BTreeSet::<(&str, &str)>::new();
    for topic in &document.topics {
        referenced.insert((topic.type_name.as_str(), topic.type_hash.as_str()));
    }
    for service in &document.services {
        referenced.insert((service.request_type.as_str(), service.request_hash.as_str()));
        referenced.insert((
            service.response_type.as_str(),
            service.response_hash.as_str(),
        ));
    }
    for action in &document.actions {
        referenced.insert((action.goal_type.as_str(), action.goal_hash.as_str()));
        referenced.insert((action.result_type.as_str(), action.result_hash.as_str()));
        referenced.insert((action.feedback_type.as_str(), action.feedback_hash.as_str()));
    }
    for (type_name, type_hash) in referenced {
        if published.contains_key(type_hash) {
            continue;
        }
        let doc = match schemas.type_document(type_name) {
            Ok(Some(doc)) if doc.type_hash == type_hash => doc,
            Ok(Some(doc)) => {
                eprintln!(
                    "moq-ros: skipping schema track for {type_name}: local hash {} != catalog {type_hash}",
                    doc.type_hash
                );
                continue;
            }
            Ok(None) => continue,
            Err(error) => {
                eprintln!("moq-ros: skipping schema track for {type_name} ({type_hash}): {error}");
                continue;
            }
        };
        match publish_type_document_track(broadcast, track_info, clock, &doc) {
            Ok(Some(finished)) => {
                published.insert(type_hash.to_owned(), finished);
            }
            Ok(None) => {}
            Err(error) => {
                eprintln!("moq-ros: skipping schema track for {type_name} ({type_hash}): {error}");
            }
        }
    }
    Ok(())
}

/// Materialize local `CatalogType` definitions for the action result types needed by `Dispatch`.
pub(crate) fn action_result_types(
    schemas: &SchemaCatalog,
    actions: &[CatalogAction],
) -> Vec<CatalogType> {
    let mut seen = BTreeSet::new();
    let mut out = Vec::new();
    for action in actions {
        if !seen.insert((action.result_type.as_str(), action.result_hash.as_str())) {
            continue;
        }
        if let Ok(Some(doc)) = schemas.type_document(&action.result_type)
            && doc.type_hash == action.result_hash
        {
            out.push(doc.into_catalog_type());
        }
    }
    out
}

#[cfg(test)]
mod test {
    use super::*;
    use moq_ros_dds::{
        CatalogAction, CatalogDocument, CatalogService, CatalogTopic, MAX_CATALOG_BYTES,
        SchemaCatalog,
    };

    fn micro_info() -> track::Info {
        track::Info::default()
            .with_timescale(moq_net::Timescale::MICRO)
            .with_max_age(None)
            .with_compression(track::Compression::Deflate)
    }

    #[tokio::test]
    async fn large_graph_above_one_mib_types_publishes_without_truncation() {
        // Build >150 distinct message types plus services and actions whose combined
        // REP-2011 TypeDescriptions exceed 1 MiB, verifying none are dropped from ros/catalog
        // and every schema resolves from its listed `schema/<RIHS01>` track.
        let mut schemas = SchemaCatalog::new();
        let fields: String = (0..50)
            .map(|i| format!("float64 telemetry_sensor_measurement_channel_value_{i:02}\n"))
            .collect();
        let mut topics = Vec::new();
        let mut total_type_bytes = 0usize;
        for i in 0..160 {
            let name = format!("fleet/msg/Sensor{i:03}");
            let body = format!("{fields}string label_{i:03}\n");
            let entry = schemas.insert_msg(&name, &body).unwrap().clone();
            let doc = schemas.type_document(&name).unwrap().unwrap();
            total_type_bytes += doc.to_json_bytes().unwrap().len();
            topics.push(CatalogTopic {
                name: format!("/sensor_{i:03}"),
                type_name: name,
                type_hash: entry.type_hash,
                qos_profile: "reliable".into(),
                publishable: false,
            });
        }
        assert!(
            total_type_bytes > MAX_CATALOG_BYTES,
            "expected combined TypeDescriptions ({total_type_bytes} B) > 1 MiB"
        );

        let tmp = tempfile::tempdir().unwrap();
        for (rel, body) in [
            (
                "share/demo/srv/Trigger.srv",
                "bool enable\n---\nbool ok\nstring message\n",
            ),
            (
                "share/demo/action/Navigate.action",
                "float64 target\n---\nbool reached\n---\nfloat64 distance\n",
            ),
            (
                "share/service_msgs/msg/ServiceEventInfo.msg",
                "uint8 event_type\n",
            ),
            (
                "share/unique_identifier_msgs/msg/UUID.msg",
                "uint8[16] uuid\n",
            ),
        ] {
            let p = tmp.path().join(rel);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, body).unwrap();
        }
        let rpc_schemas = SchemaCatalog::from_prefixes([tmp.path()]).unwrap();
        let services: Vec<CatalogService> = (0..10)
            .map(|i| {
                let mut s = rpc_schemas.services()[0].clone();
                s.name = format!("/trigger_{i}");
                s
            })
            .collect();
        let actions: Vec<CatalogAction> = (0..5)
            .map(|i| {
                let mut a = rpc_schemas.actions()[0].clone();
                a.name = format!("/navigate_{i}");
                a
            })
            .collect();

        let mut document = CatalogDocument {
            version: 1,
            clock: None,
            topics,
            services,
            actions,
            cameras: vec![],
            audio: vec![],
            qos_profiles: vec!["reliable".into()],
        };
        crate::fit_rpc_catalog(&mut document).unwrap();
        assert_eq!(document.topics.len(), 160);
        assert_eq!(document.services.len(), 10);
        assert_eq!(document.actions.len(), 5);
        let catalog_bytes = document.to_json_bytes().unwrap();
        assert!(
            catalog_bytes.len() < 128 * 1024,
            "type-free catalog should stay compact, got {} B",
            catalog_bytes.len()
        );

        let broadcast = broadcast::Info::new().produce();
        let mut clock = MonotonicTimestamp::default();
        let mut published = BTreeMap::new();
        let info = micro_info();
        publish_schema_tracks(
            &broadcast,
            &info,
            &mut clock,
            &schemas,
            &document,
            &mut published,
        )
        .unwrap();
        publish_schema_tracks(
            &broadcast,
            &info,
            &mut clock,
            &rpc_schemas,
            &document,
            &mut published,
        )
        .unwrap();
        assert_eq!(published.len(), 160 + 2 + 3);

        // Spot-check topic, service, and action schemas resolve from the broadcast.
        let consumer = broadcast.consume();
        let store = SchemaStore::new();
        let t0 = &document.topics[0];
        let s0 = &document.services[0];
        let a0 = &document.actions[0];
        assert_eq!(
            store
                .resolve(&consumer, &t0.type_name, &t0.type_hash)
                .await
                .unwrap()
                .type_doc
                .type_name,
            t0.type_name
        );
        assert_eq!(
            store
                .resolve(&consumer, &s0.request_type, &s0.request_hash)
                .await
                .unwrap()
                .type_doc
                .type_name,
            s0.request_type
        );
        assert_eq!(
            store
                .resolve(&consumer, &a0.result_type, &a0.result_hash)
                .await
                .unwrap()
                .type_doc
                .type_name,
            a0.result_type
        );
    }

    #[test]
    fn extreme_service_graph_degrades_parameter_services_first_then_rpcs() {
        let hash = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
        let topic = CatalogTopic {
            name: "/cmd_vel".into(),
            type_name: "geometry_msgs/msg/Twist".into(),
            type_hash: hash.into(),
            qos_profile: "reliable".into(),
            publishable: false,
        };
        // >2,700 services pushing the type-free catalog above 1 MiB: parameter services
        // are omitted first while keeping application services and topics intact.
        let mut services: Vec<CatalogService> = (0..3200)
            .map(|i| CatalogService {
                name: format!("/node_{i:04}/get_parameters_with_very_long_namespace_name"),
                request_type: "rcl_interfaces/srv/GetParameters_Request".into(),
                response_type: "rcl_interfaces/srv/GetParameters_Response".into(),
                request_hash: hash.into(),
                response_hash: hash.into(),
            })
            .collect();
        for i in 0..200 {
            services.push(CatalogService {
                name: format!("/app/service_{i:03}_with_very_long_namespace_name"),
                request_type: "std_srvs/srv/SetBool_Request".into(),
                response_type: "std_srvs/srv/SetBool_Response".into(),
                request_hash: hash.into(),
                response_hash: hash.into(),
            });
        }
        let mut doc = CatalogDocument {
            version: 1,
            clock: None,
            topics: vec![topic.clone()],
            services,
            actions: vec![],
            cameras: vec![],
            audio: vec![],
            qos_profiles: vec!["reliable".into()],
        };
        assert!(doc.to_json_bytes().is_err());
        crate::fit_rpc_catalog(&mut doc).unwrap();
        assert_eq!(doc.topics.len(), 1);
        assert_eq!(doc.services.len(), 200);
        assert!(
            doc.services
                .iter()
                .all(|s| !s.request_type.starts_with("rcl_interfaces/srv/"))
        );
        doc.to_json_bytes().unwrap();

        // If non-parameter services alone still exceed 1 MiB, all RPCs are withheld
        // while keeping topics alive.
        doc.services = (0..3800)
            .map(|i| CatalogService {
                name: format!("/app_{i:04}/custom_service_with_very_long_namespace_name"),
                request_type: "std_srvs/srv/SetBool_Request".into(),
                response_type: "std_srvs/srv/SetBool_Response".into(),
                request_hash: hash.into(),
                response_hash: hash.into(),
            })
            .collect();
        assert!(doc.to_json_bytes().is_err());
        crate::fit_rpc_catalog(&mut doc).unwrap();
        assert!(doc.services.is_empty());
        assert_eq!(doc.topics, vec![topic]);
        doc.to_json_bytes().unwrap();
    }

    #[tokio::test]
    async fn tampered_oversized_and_bad_schema_tracks_fail_closed() {
        let mut schemas = SchemaCatalog::new();
        let entry = schemas
            .insert_msg("std_msgs/msg/String", "string data\n")
            .unwrap()
            .clone();
        let valid_doc = schemas
            .type_document("std_msgs/msg/String")
            .unwrap()
            .unwrap();
        let valid_hash = entry.type_hash;

        // 1. Definition tampered while keeping the claimed hash.
        let mut tampered_def = valid_doc.clone();
        tampered_def.definition.type_description.fields[0].name = "evil".into();
        let tampered_bytes = tampered_def.to_json_bytes().unwrap();
        let broadcast = broadcast::Info::new().produce();
        let info = micro_info();
        let track_name = ros_bridge::schema_track_name(valid_hash.as_bytes());
        let track = broadcast
            .create_track(track_name.as_str(), info.clone())
            .unwrap();
        let ts = moq_net::Timestamp::from_micros(1).unwrap();
        track
            .append_group(moq_net::frame::Frame::new(ts, tampered_bytes))
            .unwrap()
            .finish_at(ts.value())
            .unwrap();
        let _finished = track.finish().unwrap();

        let store =
            SchemaStore::with_limits(8, MAX_CACHED_SCHEMA_BYTES, Duration::from_millis(200));
        let err = store
            .resolve(&broadcast.consume(), "std_msgs/msg/String", &valid_hash)
            .await
            .unwrap_err();
        assert!(err.to_string().contains("RIHS01"), "{err}");
        assert_eq!(store.cached_len(), 0);

        // 2. Non-canonical uppercase hash rejected before subscribing.
        assert!(
            store
                .resolve(
                    &broadcast.consume(),
                    "std_msgs/msg/String",
                    &valid_hash.to_uppercase()
                )
                .await
                .is_err()
        );

        // 3. Oversized frame (>256 KiB) rejected before buffering.
        let big_hash = format!("RIHS01_{}", "b".repeat(64));
        let big_name = ros_bridge::schema_track_name(big_hash.as_bytes());
        let big_track = broadcast
            .create_track(big_name.as_str(), info.clone())
            .unwrap();
        let ts2 = moq_net::Timestamp::from_micros(2).unwrap();
        big_track
            .append_group(moq_net::frame::Frame::new(
                ts2,
                vec![b' '; MAX_SCHEMA_BYTES + 1],
            ))
            .unwrap()
            .finish_at(ts2.value())
            .unwrap();
        let _big_finished = big_track.finish().unwrap();
        let err = store
            .resolve(&broadcast.consume(), "std_msgs/msg/String", &big_hash)
            .await
            .unwrap_err();
        assert!(err.to_string().contains("above"), "{err}");
        assert_eq!(store.cached_len(), 0);

        // 4. Document claims wrong type_hash relative to track name.
        let wrong_hash = format!("RIHS01_{}", "c".repeat(64));
        let wrong_name = ros_bridge::schema_track_name(wrong_hash.as_bytes());
        let wrong_track = broadcast.create_track(wrong_name.as_str(), info).unwrap();
        let ts3 = moq_net::Timestamp::from_micros(3).unwrap();
        wrong_track
            .append_group(moq_net::frame::Frame::new(
                ts3,
                valid_doc.to_json_bytes().unwrap(),
            ))
            .unwrap()
            .finish_at(ts3.value())
            .unwrap();
        let _wrong_finished = wrong_track.finish().unwrap();
        let err = store
            .resolve(&broadcast.consume(), "std_msgs/msg/String", &wrong_hash)
            .await
            .unwrap_err();
        assert!(err.to_string().contains("mismatch"), "{err}");
        assert_eq!(store.cached_len(), 0);
    }

    #[tokio::test]
    async fn cache_hit_avoids_duplicate_subscriptions_and_enforces_lru_bounds() {
        let mut schemas = SchemaCatalog::new();
        let mut docs = Vec::new();
        for i in 0..4 {
            let name = format!("demo/msg/Item{i}");
            let body = format!("uint32 value_{i}\n");
            schemas.insert_msg(&name, &body).unwrap();
            docs.push(schemas.type_document(&name).unwrap().unwrap());
        }

        let broadcast1 = broadcast::Info::new().produce();
        let mut clock = MonotonicTimestamp::default();
        let info = micro_info();
        let mut _tracks = Vec::new();
        for doc in &docs {
            _tracks.push(
                publish_type_document_track(&broadcast1, &info, &mut clock, doc)
                    .unwrap()
                    .unwrap(),
            );
        }

        // Second broadcast has NO schema tracks at all: resolving from it succeeds ONLY on cache hit.
        let broadcast2 = broadcast::Info::new().produce();
        let store =
            SchemaStore::with_limits(2, MAX_CACHED_SCHEMA_BYTES, Duration::from_millis(100));

        // First resolution fetches from broadcast1 and caches Item0.
        let a = store
            .resolve(
                &broadcast1.consume(),
                &docs[0].type_name,
                &docs[0].type_hash,
            )
            .await
            .unwrap();
        assert_eq!(store.cached_len(), 1);
        assert!(store.cached_bytes() > 0);

        // Resolving the same RIHS01 hash on broadcast2 (no schema tracks!) hits cache with 0 subscriptions.
        let b = store
            .resolve(
                &broadcast2.consume(),
                &docs[0].type_name,
                &docs[0].type_hash,
            )
            .await
            .unwrap();
        assert!(Arc::ptr_eq(&a, &b));

        // Filling past max_entries = 2 evicts the least recently used entry (Item1 after touching Item0).
        store
            .resolve(
                &broadcast1.consume(),
                &docs[1].type_name,
                &docs[1].type_hash,
            )
            .await
            .unwrap();
        // Touch Item0 so Item1 becomes LRU.
        store
            .resolve(
                &broadcast2.consume(),
                &docs[0].type_name,
                &docs[0].type_hash,
            )
            .await
            .unwrap();
        store
            .resolve(
                &broadcast1.consume(),
                &docs[2].type_name,
                &docs[2].type_hash,
            )
            .await
            .unwrap();
        assert_eq!(store.cached_len(), 2);
        assert!(
            store
                .get_cached(&docs[0].type_name, &docs[0].type_hash)
                .unwrap()
                .is_some()
        );
        assert!(
            store
                .get_cached(&docs[1].type_name, &docs[1].type_hash)
                .unwrap()
                .is_none(),
            "LRU entry should have been evicted"
        );
        assert!(
            store
                .get_cached(&docs[2].type_name, &docs[2].type_hash)
                .unwrap()
                .is_some()
        );

        // Byte cap prevents unbounded growth even below max_entries.
        let tiny = SchemaStore::with_limits(64, 16, Duration::from_millis(100));
        let resolved = tiny
            .resolve(
                &broadcast1.consume(),
                &docs[0].type_name,
                &docs[0].type_hash,
            )
            .await
            .unwrap();
        assert_eq!(resolved.type_doc.type_name, docs[0].type_name);
        assert_eq!(tiny.cached_len(), 0);
        assert_eq!(tiny.cached_bytes(), 0);
    }

    #[tokio::test]
    async fn slow_or_missing_schema_never_blocks_other_topics_or_lease() {
        let mut schemas = SchemaCatalog::new();
        schemas
            .insert_msg("std_msgs/msg/String", "string data\n")
            .unwrap();
        let good_doc = schemas
            .type_document("std_msgs/msg/String")
            .unwrap()
            .unwrap();
        let slow_hash = format!("RIHS01_{}", "d".repeat(64));
        let missing_hash = format!("RIHS01_{}", "e".repeat(64));

        let broadcast = broadcast::Info::new().produce();
        let info = micro_info();
        let mut clock = MonotonicTimestamp::default();
        let _good = publish_type_document_track(&broadcast, &info, &mut clock, &good_doc)
            .unwrap()
            .unwrap();
        // Stalled schema track: exists, never emits a group.
        let slow_name = ros_bridge::schema_track_name(slow_hash.as_bytes());
        let _slow = broadcast
            .create_track(slow_name.as_str(), info.clone())
            .unwrap();
        // Live lease track on the same broadcast.
        let lease_track = broadcast.create_track("lease", info).unwrap();
        let mut lease_pub = crate::snapshot_producer(lease_track);
        let lease_state = moq_ros_dds::LiveCommandBridge::new(Default::default()).lease();
        crate::publish_lease_snapshot(&mut lease_pub, &mut clock, lease_state, "robot").unwrap();

        let consumer = broadcast.consume();
        let store =
            SchemaStore::with_limits(16, MAX_CACHED_SCHEMA_BYTES, Duration::from_millis(80));
        let (good_res, slow_res, missing_res, lease_res) = tokio::join!(
            store.resolve(&consumer, &good_doc.type_name, &good_doc.type_hash),
            store.resolve(&consumer, "demo/msg/Slow", &slow_hash),
            store.resolve(&consumer, "demo/msg/Missing", &missing_hash),
            async {
                let mut reader = crate::LeaseReader::new(&consumer)?;
                reader.snapshot().await.map_err(session_error)
            }
        );
        assert!(good_res.is_ok(), "good topic schema should resolve");
        assert!(slow_res.is_err(), "slow schema must time out fail-closed");
        assert!(missing_res.is_err(), "missing schema must fail closed");
        assert!(lease_res.is_ok(), "lease must remain unaffected");
    }

    #[test]
    fn ros_type_json_schema_matches_golden_fixtures_and_rattle() {
        let schema: serde_json::Value =
            serde_json::from_str(include_str!("../../../schemas/ros-type.v1.schema.json")).unwrap();
        let validator = jsonschema::draft202012::new(&schema).unwrap();
        let valid: serde_json::Value =
            serde_json::from_str(include_str!("../../../tests/fixtures/ros_type/valid.json"))
                .unwrap();
        validator.validate(&valid).unwrap();
        for bad in [
            include_str!("../../../tests/fixtures/ros_type/malformed.json"),
            include_str!("../../../tests/fixtures/ros_type/uppercase-hash.json"),
            include_str!("../../../tests/fixtures/ros_type/unknown-root-field.json"),
            include_str!("../../../tests/fixtures/ros_type/missing-version.json"),
        ] {
            let value: serde_json::Value = serde_json::from_str(bad).unwrap();
            assert!(!validator.is_valid(&value));
            assert!(moq_ros_dds::TypeDocument::from_json_bytes(bad.as_bytes()).is_err());
        }
    }
}
