use super::mcap::Export;
use super::*;
use anyhow::{Context, Result, ensure};
use futures_util::{StreamExt, TryStreamExt, stream};
use hang::catalog::VideoCodec;
use moq_mux::{
    codec::{annexb, h264::Avcc, h265::Hvcc},
    container::Container,
};
use moq_net::{Timestamp, broadcast, track};
use std::sync::Mutex;

fn writer(export: &Mutex<Export>) -> Result<std::sync::MutexGuard<'_, Export>> {
    export
        .lock()
        .map_err(|_| anyhow::anyhow!("MCAP writer stopped"))
}

pub(super) fn lost_history(error: &moq_net::Error) -> bool {
    matches!(
        error,
        moq_net::Error::Dropped
            | moq_net::Error::Stream(
                moq_net::StreamError::Evicted
                    | moq_net::StreamError::Old
                    | moq_net::StreamError::NotFound
                    | moq_net::StreamError::TooFarBehind
            )
    )
}

#[derive(Debug, PartialEq, Eq)]
enum Read {
    Complete,
    Silent,
    // No frame or edge yet, but the link is busy and other topics are queued.
    Deferred,
}

// Relative to one instant, sampled once for the whole dump. Retain nanoseconds
// through the final filter even when a subscription rounds to whole ticks.
#[derive(Clone, Copy)]
struct Window<'a> {
    // Subscribe concurrently while assembling only one full payload at a time.
    // Increment before reading, including reads that end in a lost group.
    payload: &'a tokio::sync::Mutex<u64>,
    origin: u64,
    range: Option<(u64, u64)>,
    edge_wait: Duration,
    backlog: Option<&'a AtomicBool>,
}

impl<'a> Window<'a> {
    fn new(
        payload: &'a tokio::sync::Mutex<u64>,
        doc: &CatalogDocument,
        offsets: Option<(Duration, Duration)>,
    ) -> Result<Self> {
        let origin = doc
            .clock
            .context("no Unix clock in ros/catalog")?
            .unix_origin_us
            .checked_mul(1000)
            .context("catalog clock overflow")?;
        let range = if let Some((from, to)) = offsets {
            let now = SystemTime::now().duration_since(UNIX_EPOCH)?;
            let ns = |offset| u64::try_from(now.saturating_sub(offset).as_nanos());
            Some((ns(from)?, ns(to)?))
        } else {
            None
        };
        Ok(Self {
            edge_wait: cli::BASELINE_WAIT,
            backlog: None,
            payload,
            origin,
            range,
        })
    }

    async fn assembling(&self) -> tokio::sync::MutexGuard<'_, u64> {
        let mut epoch = self.payload.lock().await;
        *epoch += 1;
        epoch
    }

    fn stamp(&self, ts: Timestamp) -> Result<u64> {
        core_bag::position(self.origin, ts.as_nanos()?.try_into()?).context("timestamp overflow")
    }

    fn includes(&self, ns: u64) -> bool {
        self.range
            .is_none_or(|(from, to)| core_bag::in_window(from, to, ns, false))
    }

    // Start::Time includes the group spanning the lower endpoint. Preserve
    // that predecessor only for state, with its original timestamp.
    fn state(&self, ns: u64) -> bool {
        self.range
            .is_none_or(|(from, to)| core_bag::in_window(from, to, ns, true))
    }

    async fn read(
        &self,
        b: &broadcast::Consumer,
        name: &str,
        limit: usize,
        receive: impl FnMut(bool, moq_net::frame::Frame) -> Result<()>,
    ) -> Result<Read> {
        match self.drain(b, name, limit, receive).await {
            Err(error)
                if self.range.is_some() && error.downcast_ref().is_some_and(lost_history) =>
            {
                eprintln!("moq-ros: {name} ended early, keeping available history: {error}");
                Ok(Read::Complete)
            }
            result => result,
        }
    }

    async fn quiet(&self) -> Read {
        loop {
            let before = *self.payload.lock().await;
            tokio::time::sleep(self.edge_wait).await;
            let after = *self.payload.lock().await;
            if before == after {
                return Read::Silent;
            }
            if self
                .backlog
                .is_some_and(|queued| queued.load(Ordering::Relaxed))
            {
                return Read::Deferred;
            }
        }
    }

    // A bounded time range still names whole groups. The latest lease snapshot
    // and the last GOP can remain open indefinitely. Freeze their inclusive
    // last frame at subscription time rather than waiting for a future update.
    async fn drain(
        &self,
        b: &broadcast::Consumer,
        name: &str,
        limit: usize,
        receive: impl FnMut(bool, moq_net::frame::Frame) -> Result<()>,
    ) -> Result<Read> {
        let track = b.track(name)?;
        let range = if let Some((from, to)) = self.range {
            if to < self.origin {
                return Ok(Read::Complete);
            }
            let scale = track
                .info()
                .await?
                .timescale
                .context("untimed recording track")?;
            let ticks = |ns: u64| -> Result<u64> {
                Ok(Timestamp::from_nanos(ns.saturating_sub(self.origin))?
                    .convert(scale)?
                    .value())
            };
            track::Range::from(track::Start::Time(ticks(from)?)).with_end(ticks(to)?)
        } else {
            track::Range::from(track::Start::Oldest)
        };
        // Ask for the history first. Asked after the edge, it can be answered
        // from the newest group alone, which that join leaves in the cache.
        let sub =
            track::Subscription::default().with_ranges([range.with_order(track::Order::Ascending)]);
        let reader = track.subscribe(sub).await?.ordered();
        // Only the latest-only join identifies the edge. The ascending
        // subscription can deliver an old group first.
        if self.range.is_some() {
            let mut latest = track.subscribe(None).await?;
            self.collect(
                reader,
                async move { latest.largest().await },
                limit,
                receive,
            )
            .await
        } else {
            self.collect(reader, std::future::ready(None), limit, receive)
                .await
        }
    }

    async fn collect(
        &self,
        reader: track::Ordered,
        edge: impl Future<Output = Option<track::Position>>,
        limit: usize,
        receive: impl FnMut(bool, moq_net::frame::Frame) -> Result<()>,
    ) -> Result<Read> {
        let progress = self.frames(reader, limit, receive);
        tokio::pin!(progress, edge);
        let mut waiting = self.range.is_some();
        let mut end = None;
        let mut last = None;
        // Never hold up history for a delayed edge. Once a frame arrives,
        // the track is known active and only its end or edge can stop it.
        loop {
            tokio::select! {
                biased;
                position = &mut edge, if waiting => {
                    waiting = false;
                    end = position.map(|p| (p.group, p.frame));
                },
                item = progress.try_next() => match item? {
                    Some(position) => last = Some(position),
                    None => return Ok(Read::Complete),
                },
                state = self.quiet(), if waiting && last.is_none() => return Ok(state),
            }
            if let (Some(end), Some(last)) = (end, last)
                && last >= end
            {
                return Ok(Read::Complete);
            }
        }
    }

    fn frames(
        &self,
        mut reader: track::Ordered,
        limit: usize,
        mut receive: impl FnMut(bool, moq_net::frame::Frame) -> Result<()>,
    ) -> impl futures_util::Stream<Item = Result<(u64, u64)>> {
        async_stream::try_stream! {
            let name = reader.name().to_owned();
            while let Some(item) = reader.next_item().await? {
                let mut group = match item {
                    track::Item::Group(group) => group,
                    // Archive v2 reports unassigned keys between timestamped
                    // groups as NotFound (moq-archive layout, before v3 skips).
                    track::Item::Gap {
                        error: moq_net::Error::Stream(moq_net::StreamError::NotFound),
                        ..
                    } if self.range.is_none() => continue,
                    track::Item::Gap { error, range, .. }
                        if self.range.is_some() && lost_history(&error) =>
                    {
                        eprintln!("moq-ros: incomplete {name} history at {range:?}: {error}");
                        continue;
                    }
                    track::Item::Gap { error, range, .. } => Err(anyhow::anyhow!("{name} gap {range:?}: {error:?}"))?,
                    _ => Err(anyhow::anyhow!("unexpected history item"))?,
                };
                loop {
                    let mut frame = match group.next_frame().await {
                        Ok(Some(frame)) => frame,
                        Ok(None) => break,
                        Err(error) if self.range.is_some() && lost_history(&error) => {
                            eprintln!("moq-ros: lost {name} group {}: {error}", group.start);
                            break;
                        }
                        Err(error) => Err(error)?,
                    };
                    if frame.size > limit as u64 {
                        Err(anyhow::anyhow!("{name} frame exceeds {limit} bytes"))?;
                    }
                    let index = group
                        .index()
                        .checked_sub(1)
                        .context("invalid frame index")?;
                    let assembly = self.assembling().await;
                    let payload = match frame.read_all().await {
                        Ok(payload) => payload,
                        Err(error) if self.range.is_some() && lost_history(&error) => {
                            eprintln!(
                                "moq-ros: lost {name} frame {}:{index}: {error}",
                                group.start
                            );
                            break;
                        }
                        Err(error) => Err(error)?,
                    };
                    receive(
                        index == 0,
                        moq_net::frame::Frame::new(frame.timestamp, payload),
                    )?;
                    drop(assembly);
                    yield (group.start, index);
                }
            }
        }
    }
}

async fn camera(
    origin: &moq_net::origin::Consumer,
    descriptor: &moq_ros_dds::CatalogCamera,
    window: Window<'_>,
    export: &Mutex<Export>,
    mut warn: impl FnMut(String),
) -> Result<()> {
    let broadcast = origin.request(descriptor.track.clone(), None).await?;
    let mut config = moq_json::snapshot::consumer::Config::default();
    config.max_size = Some(MAX_CATALOG_BYTES);
    let mut decoder =
        moq_json::snapshot::Decoder::<hang::catalog::Catalog<RosCatalogExt>>::new(config);
    let mut tracks = BTreeMap::new();
    let mut ids = BTreeMap::new();
    let mut remaining = MAX_CATALOG_BYTES;
    // Give the catalog and primary track the receiver's cache window to
    // answer alongside bulk transfers.
    let mut window = window;
    window.edge_wait = moq_net::cache::DEFAULT_EXPIRY;
    let found = window
        .read(
            &broadcast,
            moq_mux::catalog::hang::Catalog::DEFAULT_NAME,
            MAX_CATALOG_BYTES,
            |first, frame| {
                if first {
                    decoder.snapshot(&frame.payload)?
                } else {
                    decoder.delta(&frame.payload)?
                }
                let catalog = decoder.decode()?.context("empty hang catalog")?;
                let id = catalog
                    .ext
                    .ros
                    .map(|v| v.frame_id)
                    .unwrap_or_else(|| descriptor.name.clone());
                if ids.last_key_value().is_none_or(|(_, last)| last != &id) {
                    remaining = remaining
                        .checked_sub(id.len() + size_of::<(u64, String)>())
                        .context("camera metadata exceeds catalog limit")?;
                    ids.insert(window.stamp(frame.timestamp)?, id);
                }
                for (name, config) in catalog.video.renditions {
                    // A live join would start an idle scaled encoder after
                    // the incident. Finished archives have no such side effect.
                    if window.range.is_some() && name.starts_with("video/") {
                        continue;
                    }
                    if let std::collections::btree_map::Entry::Vacant(slot) = tracks.entry(name) {
                        remaining = remaining
                            .checked_sub(
                                slot.key().len()
                                    + serde_json::to_vec(&config)?.len()
                                    + size_of::<hang::catalog::VideoConfig>(),
                            )
                            .context("camera track history exceeds catalog limit")?;
                        slot.insert((config, catalog.sync.clock));
                    }
                }
                Ok(())
            },
        )
        .await?;
    if found == Read::Silent {
        eprintln!(
            "moq-ros: skipping camera {}, no catalog reported",
            descriptor.name
        );
    }
    for (name, (cfg, clock)) in tracks {
        // Foxglove needs self-contained Annex B access units. Hang also
        // allows avcC/hvcC parameter sets out of band in the catalog.
        let description = cfg.description.as_deref().filter(|data| !data.is_empty());
        let (format, conversion) = match (&cfg.codec, description) {
            (VideoCodec::H264(_), None) => ("h264", None),
            (VideoCodec::H265(_), None) => ("h265", None),
            (VideoCodec::H264(_), Some(data)) => {
                let avc = Avcc::parse(data)?;
                (
                    "h264",
                    Some((
                        avc.length_size,
                        annexb::build_prefix(avc.sps.iter().chain(&avc.pps)),
                    )),
                )
            }
            (VideoCodec::H265(_), Some(data)) => {
                let hevc = Hvcc::parse(data)?;
                (
                    "h265",
                    Some((
                        hevc.length_size,
                        annexb::build_prefix(hevc.vps.iter().chain(&hevc.sps).chain(&hevc.pps)),
                    )),
                )
            }
            (VideoCodec::AV1(_), _) => ("av1", None),
            _ => {
                warn(format!(
                    "skipping {}/{name}, unsupported camera codec {}",
                    descriptor.track, cfg.codec
                ));
                continue;
            }
        };
        ensure!(cfg.broadcast.is_none(), "external video track");
        let wire = moq_mux::catalog::hang::Wire::try_from(&cfg)?;
        let channel = writer(export)?.camera(&format!("/{}/{}", descriptor.track, name))?;
        let mut media = window;
        if let Some(clock) = clock {
            let wall = clock.wall_clock(Timestamp::from_micros(0)?)?;
            media.origin = wall
                .saturating_duration_since(kio::clock::Wall::UNIX_EPOCH)
                .as_nanos()
                .try_into()?;
        }
        let found = media
            .read(
                &broadcast,
                &name,
                media::MAX_MEDIA_BYTES,
                |first, sample| {
                    for (index, frame) in wire.decode(sample)?.into_iter().enumerate() {
                        if wire.end(&frame).is_some() {
                            continue;
                        }
                        let ns = media.stamp(frame.timestamp)?;
                        if media.includes(ns) {
                            let id = ids
                                .range(..=ns)
                                .next_back()
                                .or_else(|| ids.first_key_value())
                                .context("missing frame id")?;
                            let data = match &conversion {
                                None => frame.payload,
                                Some((size, prefix)) => annexb::from_length_prefixed(
                                    &frame.payload,
                                    *size,
                                    (frame.keyframe || (first && index == 0))
                                        .then_some(prefix.as_ref()),
                                )?,
                            };
                            writer(export)?.video(channel, ns, id.1, format, &data)?;
                        }
                    }
                    Ok(())
                },
            )
            .await
            .with_context(|| format!("reading video {name}"))?;
        if found == Read::Silent {
            eprintln!("moq-ros: skipping video {name}, no live edge reported");
        }
    }
    Ok(())
}

struct Topic {
    name: String,
    channel: u16,
    latched: bool,
}

// Give every topic a turn before letting an unanswered subscription wait
// through unrelated traffic. Only a topic with zero received frames can yield,
// so resuming it cannot duplicate a sample. Never reschedule errors or gaps.
async fn read_topics(
    ros: &broadcast::Consumer,
    topics: Vec<Topic>,
    window: Window<'_>,
    export: &Mutex<Export>,
    parallel: usize,
) -> Result<()> {
    let backlog = AtomicBool::new(topics.len() > parallel);
    let window = Window {
        backlog: Some(&backlog),
        ..window
    };
    let mut fresh = topics.into_iter();
    let mut deferred = std::collections::VecDeque::new();
    let mut active = stream::FuturesUnordered::new();
    loop {
        while active.len() < parallel {
            let Some(topic) = fresh.next().or_else(|| deferred.pop_front()) else {
                break;
            };
            backlog.store(fresh.len() > 0, Ordering::Relaxed);
            active.push(async move {
                let state = window
                    .read(ros, &topic.name, media::MAX_MEDIA_BYTES, |_, frame| {
                        let ns = window.stamp(frame.timestamp)?;
                        if window.includes(ns) || (topic.latched && window.state(ns)) {
                            ensure!(frame.payload.len() >= 4, "missing CDR encapsulation");
                            writer(export)?.message(topic.channel, ns, &frame.payload)?;
                        }
                        Ok(())
                    })
                    .await
                    .with_context(|| format!("reading {}", topic.name))?;
                anyhow::Ok((topic, state))
            });
        }
        let Some((topic, state)) = active.try_next().await? else {
            return Ok(());
        };
        match state {
            Read::Complete => {}
            Read::Deferred => deferred.push_back(topic),
            Read::Silent => eprintln!(
                "moq-ros: skipping {}, empty or no live edge reported",
                topic.name
            ),
        }
    }
}

pub(super) async fn write(
    origin: moq_net::origin::Consumer,
    offsets: Option<(Duration, Duration)>,
    out: PathBuf,
    scratch_dir: Option<PathBuf>,
    zstd: bool,
) -> Result<()> {
    write_with_schemas(
        origin,
        offsets,
        out,
        scratch_dir,
        zstd,
        &crate::schema_store::SchemaStore::shared(),
    )
    .await
}

pub(super) async fn write_with_schemas(
    origin: moq_net::origin::Consumer,
    offsets: Option<(Duration, Duration)>,
    out: PathBuf,
    scratch_dir: Option<PathBuf>,
    zstd: bool,
    schema_store: &crate::schema_store::SchemaStore,
) -> Result<()> {
    // The ring keeps expiring, so refuse before transferring the window.
    // Publishing the file checks again.
    ensure!(!out.try_exists()?, "{} already exists", out.display());
    let ros = origin.request("ros", None).await?;
    let doc = cli::read_catalog(&ros).await?;
    ensure!(
        doc.topics.len() <= MAX_LOCAL_TOPICS,
        "too many recording tracks"
    );
    archive::camera_paths(&doc)?;
    // Resolve unique topic schemas concurrently BEFORE fixing the live dump window so RTTs
    // across large graphs never eat into ring retention.
    let unique_types: BTreeSet<(String, String)> = doc
        .topics
        .iter()
        .map(|topic| (topic.type_name.clone(), topic.type_hash.clone()))
        .collect();
    let resolved_types: BTreeMap<
        (String, String),
        Result<Arc<crate::schema_store::ResolvedSchema>, crate::schema_store::SchemaError>,
    > = stream::iter(unique_types)
        .map(|(name, hash)| {
            let ros = ros.clone();
            async move {
                let result = schema_store.resolve_classified(&ros, &name, &hash).await;
                ((name, hash), result)
            }
        })
        .buffer_unordered(8)
        .collect()
        .await;
    let payload = tokio::sync::Mutex::new(0);
    let window = Window::new(&payload, &doc, offsets)?;
    let directory = out
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let mut export = Export::new(directory, scratch_dir.as_deref().unwrap_or(directory), zstd)?;
    let lease = export.lease()?;
    let mut topics = Vec::new();
    let mut schemas: BTreeMap<(&str, &str), Option<u16>> = BTreeMap::new();
    for topic in &doc.topics {
        let identity = (topic.type_name.as_str(), topic.type_hash.as_str());
        let schema = match schemas.get(&identity) {
            Some(id) => *id,
            None => match resolved_types
                .get(&(topic.type_name.clone(), topic.type_hash.clone()))
                .expect("every topic type was resolved")
            {
                Ok(resolved) => {
                    let definition = resolved.ros2msg()?;
                    let id = export.ros_schema(&topic.type_name, &definition)?;
                    schemas.insert(identity, Some(id));
                    Some(id)
                }
                Err(
                    crate::schema_store::SchemaError::Absent(msg)
                    | crate::schema_store::SchemaError::Transient(msg),
                ) => {
                    eprintln!(
                        "moq-ros: skipping {} ({}): {msg}",
                        topic.name, topic.type_name
                    );
                    schemas.insert(identity, None);
                    None
                }
                Err(crate::schema_store::SchemaError::Invalid(msg)) => {
                    return Err(anyhow::anyhow!("{msg}"));
                }
            },
        };
        let Some(schema) = schema else {
            continue;
        };
        let channel = export.channel(&topic.name, schema)?;
        let name = topic_track_name(&topic.name);
        ensure!(!name.is_empty(), "invalid ROS track name");
        let latched = parse_qos_profile(&topic.qos_profile).0 == Some("transient_local");
        topics.push(Topic {
            name,
            channel,
            latched,
        });
    }
    let export = Mutex::new(export);
    // The lease always has a snapshot, so a late answer means a busy link.
    let mut patient = window;
    patient.edge_wait = moq_net::cache::DEFAULT_EXPIRY;
    let leases = patient.read(
        &ros,
        "lease",
        moq_ros_rattle::ros_catalog::lease_bytes(),
        |first, frame| {
            ensure!(first, "expected full lease snapshots");
            moq_ros_rattle::ros_catalog::decode_lease(&frame.payload)
                .context("invalid ros/lease")?;
            let ns = window.stamp(frame.timestamp)?;
            if window.state(ns) {
                writer(&export)?.message(lease, ns, &frame.payload)?;
            }
            Ok(())
        },
    );
    // Give expiring topics the same bounded fan-out as camera discovery.
    // Stored data can be drained one track at a time.
    // Bound simultaneous metadata histories to the size of one bulk frame.
    let parallel = if offsets.is_some() {
        media::MAX_MEDIA_BYTES / MAX_CATALOG_BYTES
    } else {
        1
    };
    let cdr = read_topics(&ros, topics, window, &export, parallel);
    let cameras =
        stream::iter(&doc.cameras)
            .map(Ok)
            .try_for_each_concurrent(parallel, |descriptor| {
                camera(&origin, descriptor, window, &export, |warning| {
                    eprintln!("moq-ros: {warning}")
                })
            });
    let (leased, (), ()) = tokio::try_join!(leases, cdr, cameras)?;
    ensure!(leased == Read::Complete, "no lease history reported");
    export
        .into_inner()
        .map_err(|_| anyhow::anyhow!("MCAP writer stopped"))?
        .finish(&out)
}

#[cfg(test)]
mod test;
