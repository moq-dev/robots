use super::*;
use anyhow::{Context, Result, bail, ensure};
use futures_util::{StreamExt, TryStreamExt, stream};
use hang::catalog::VideoCodec;
use moq_mux::{
    codec::{annexb, h264::Avcc, h265::Hvcc},
    container::Container,
};
use moq_net::{Timestamp, broadcast, track};
use moq_ros_mcap::Export;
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

// Relative to one instant, sampled once for the whole dump. Retain nanoseconds
// through the final filter even when a subscription rounds to whole ticks.
#[derive(Clone, Copy)]
struct Window<'a> {
    // Subscribe concurrently while assembling only one full payload at a time.
    // Counts the payloads assembled.
    payload: &'a tokio::sync::Mutex<u64>,
    origin: u64,
    range: Option<(u64, u64)>,
    edge_wait: Duration,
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
            payload,
            origin,
            range,
        })
    }

    fn stamp(&self, ts: Timestamp) -> Result<u64> {
        self.origin
            .checked_add(ts.as_nanos()?.try_into()?)
            .context("timestamp overflow")
    }

    fn includes(&self, ns: u64) -> bool {
        self.range
            .is_none_or(|(from, to)| (from..=to).contains(&ns))
    }

    // Start::Time includes the group spanning the lower endpoint. Preserve
    // that predecessor only for state, with its original timestamp.
    fn state(&self, ns: u64) -> bool {
        self.range.is_none_or(|(_, to)| ns <= to)
    }

    /// Returns false when no live edge was reported in time, as for an empty track.
    async fn read(
        &self,
        b: &broadcast::Consumer,
        name: &str,
        limit: usize,
        receive: impl FnMut(bool, moq_net::frame::Frame) -> Result<()>,
    ) -> Result<bool> {
        match self.drain(b, name, limit, receive).await {
            Err(error)
                if self.range.is_some() && error.downcast_ref().is_some_and(lost_history) =>
            {
                eprintln!("moq-ros: {name} ended early, keeping available history: {error}");
                Ok(true)
            }
            result => result,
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
        mut receive: impl FnMut(bool, moq_net::frame::Frame) -> Result<()>,
    ) -> Result<bool> {
        let track = b.track(name)?;
        let range = if let Some((from, to)) = self.range {
            if to < self.origin {
                return Ok(true);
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
        let mut reader = track.subscribe(sub).await?.ordered();
        // Learn the edge through a latest-only join. An ascending history
        // subscription's first arrival can be the oldest stored group.
        let edge = if self.range.is_some() {
            let mut latest = track.subscribe(None).await?;
            // The public API gives no edge answer for an empty live track.
            // An empty topic never answers, and neither does one whose answer is
            // stuck behind bulk transfers. Silence means empty only while
            // nothing else arrives.
            loop {
                let before = self.payload.try_lock().map(|count| *count);
                match tokio::time::timeout(self.edge_wait, latest.largest()).await {
                    Ok(edge) => break edge,
                    Err(_) => {
                        let after = self.payload.try_lock().map(|count| *count);
                        if matches!((before, after), (Ok(before), Ok(after)) if before == after) {
                            return Ok(false);
                        }
                    }
                }
            }
        } else {
            None
        };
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
                track::Item::Gap { error, range, .. } => bail!("{name} gap {range:?}: {error:?}"),
                _ => bail!("unexpected history item"),
            };
            loop {
                let mut frame = match group.next_frame().await {
                    Ok(Some(frame)) => frame,
                    Ok(None) => break,
                    Err(error) if self.range.is_some() && lost_history(&error) => {
                        eprintln!("moq-ros: lost {name} group {}: {error}", group.start);
                        break;
                    }
                    Err(error) => return Err(error.into()),
                };
                ensure!(
                    frame.size <= limit as u64,
                    "{name} frame exceeds {limit} bytes"
                );
                let index = group
                    .index()
                    .checked_sub(1)
                    .context("invalid frame index")?;
                let mut assembled = self.payload.lock().await;
                let payload = match frame.read_all().await {
                    Ok(payload) => payload,
                    Err(error) if self.range.is_some() && lost_history(&error) => {
                        eprintln!(
                            "moq-ros: lost {name} frame {}:{index}: {error}",
                            group.start
                        );
                        break;
                    }
                    Err(error) => return Err(error.into()),
                };
                *assembled += 1;
                receive(
                    index == 0,
                    moq_net::frame::Frame::new(frame.timestamp, payload),
                )?;
                if edge.is_some_and(|p| (group.start, index) >= (p.group, p.frame)) {
                    return Ok(true);
                }
            }
        }
        Ok(true)
    }
}

async fn camera(
    origin: &moq_net::origin::Consumer,
    descriptor: &moq_ros_dds::CatalogCamera,
    window: Window<'_>,
    export: &Mutex<Export>,
) -> Result<()> {
    let broadcast = origin.request(descriptor.track.clone(), None).await?;
    let mut config = moq_json::snapshot::consumer::Config::default();
    config.max_size = Some(MAX_CATALOG_BYTES);
    let mut decoder =
        moq_json::snapshot::Decoder::<hang::catalog::Catalog<RosCatalogExt>>::new(config);
    let mut tracks = BTreeMap::new();
    let mut ids = BTreeMap::new();
    let mut remaining = MAX_CATALOG_BYTES;
    // A camera always has a catalog, and a catalogued rendition has already
    // been produced. Give both the receiver's cache window to answer alongside
    // bulk transfers.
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
                    ensure!(config.broadcast.is_none(), "external video track");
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
    if !found {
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
            _ => bail!("unsupported camera codec {}", cfg.codec),
        };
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
        if !found {
            eprintln!("moq-ros: skipping video {name}, no live edge reported");
        }
    }
    Ok(())
}

pub(super) async fn write(
    origin: moq_net::origin::Consumer,
    offsets: Option<(Duration, Duration)>,
    out: PathBuf,
    zstd: bool,
) -> Result<()> {
    // The ring keeps expiring, so refuse before transferring the window.
    // Publishing the file checks again.
    ensure!(!out.try_exists()?, "{} already exists", out.display());
    let ros = origin.request("ros", None).await?;
    let doc = cli::read_catalog(&ros).await?;
    let payload = tokio::sync::Mutex::new(0);
    let window = Window::new(&payload, &doc, offsets)?;
    let directory = out
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let mut export = Export::new(directory, zstd)?;
    let lease = export.lease()?;
    ensure!(
        doc.topics.len() <= MAX_LOCAL_TOPICS,
        "too many recording tracks"
    );
    archive::camera_paths(&doc)?;
    let mut topics = Vec::new();
    let mut schemas = BTreeMap::new();
    for topic in &doc.topics {
        let ty = doc
            .types
            .iter()
            .find(|v| v.type_name == topic.type_name && v.type_hash == topic.type_hash)
            .context("missing ROS type")?;
        let schema = match schemas.get(&ty.type_name) {
            Some(id) => *id,
            None => {
                let (root, refs) = cli::verified_schema_text(ty, &ty.definition)?;
                let id = export.ros(&ty.type_name, &root, &refs)?;
                schemas.insert(ty.type_name.clone(), id);
                id
            }
        };
        let channel = export.channel(&topic.name, schema)?;
        let name = topic_track_name(&topic.name);
        ensure!(!name.is_empty(), "invalid ROS track name");
        let latched = parse_qos_profile(&topic.qos_profile).0 == Some("transient_local");
        topics.push((name, channel, latched));
    }
    let export = Mutex::new(export);
    // The lease always has a snapshot, so a late answer means a busy link.
    let mut patient = window;
    patient.edge_wait = moq_net::cache::DEFAULT_EXPIRY;
    let leases = patient.read(&ros, "lease", MAX_CATALOG_BYTES, |first, frame| {
        ensure!(first, "expected full lease snapshots");
        parse_rpc_lease(serde_json::from_slice(&frame.payload)?)?;
        let ns = window.stamp(frame.timestamp)?;
        if window.state(ns) {
            writer(&export)?.message(lease, ns, &frame.payload)?;
        }
        Ok(())
    });
    // Live history is expiring. Issue its subscriptions together, including
    // camera discovery. Stored data can be drained one track at a time.
    let cdr = stream::iter(topics).map(Ok).try_for_each_concurrent(
        offsets.is_none().then_some(1),
        |(name, channel, latched)| {
            let (ros, export) = (&ros, &export);
            async move {
                let found = window
                    .read(ros, &name, media::MAX_MEDIA_BYTES, |_, frame| {
                        let ns = window.stamp(frame.timestamp)?;
                        if window.includes(ns) || (latched && window.state(ns)) {
                            ensure!(frame.payload.len() >= 4, "missing CDR encapsulation");
                            writer(export)?.message(channel, ns, &frame.payload)?;
                        }
                        Ok(())
                    })
                    .await
                    .with_context(|| format!("reading {name}"))?;
                if !found {
                    eprintln!("moq-ros: skipping {name}, empty or no live edge reported");
                }
                anyhow::Ok(())
            }
        },
    );
    // Bound simultaneous metadata histories to the size of one bulk frame.
    let parallel = if offsets.is_some() {
        media::MAX_MEDIA_BYTES / MAX_CATALOG_BYTES
    } else {
        1
    };
    let cameras = stream::iter(&doc.cameras)
        .map(Ok)
        .try_for_each_concurrent(parallel, |descriptor| {
            camera(&origin, descriptor, window, &export)
        });
    let (leased, (), ()) = tokio::try_join!(leases, cdr, cameras)?;
    ensure!(leased, "no lease history reported");
    export
        .into_inner()
        .map_err(|_| anyhow::anyhow!("MCAP writer stopped"))?
        .finish(&out)
}

#[cfg(test)]
mod test;
