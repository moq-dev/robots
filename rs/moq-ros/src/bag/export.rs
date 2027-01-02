use super::mcap::Export;
use super::*;
use anyhow::{Context, Result, ensure};
use bytes::Bytes;
use futures_util::{StreamExt, TryStreamExt, stream};
use hang::catalog::VideoCodec;
use moq_mux::{
    codec::{annexb, h264::Avcc, h265::Hvcc},
    container::Container,
};
use moq_net::{Timestamp, broadcast, track};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};

// Bound total simultaneously assembled and queued-for-export frame bytes to one
// bulk frame (64 MiB), matching the existing single-frame upper bound while
// allowing concurrent tracks to stream in parallel.
const ASSEMBLY_BUDGET_BYTES: usize = media::MAX_MEDIA_BYTES;
// Fixed per-frame permit overhead so tiny frames cannot admit unbounded
// concurrent tasks, while a full MAX_MEDIA_BYTES frame still fits the budget.
const FRAME_OVERHEAD_BYTES: u64 = 1024;
const EXPORT_CHANNEL_CAPACITY: usize = 512;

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

struct AssemblyBudget {
    permits: Arc<tokio::sync::Semaphore>,
    capacity: usize,
    progress: AtomicU64,
    in_flight: AtomicUsize,
}

impl AssemblyBudget {
    fn new(capacity: usize) -> Arc<Self> {
        Arc::new(Self {
            permits: Arc::new(tokio::sync::Semaphore::new(capacity)),
            capacity,
            progress: AtomicU64::new(0),
            in_flight: AtomicUsize::new(0),
        })
    }

    fn charge(&self, size: u64) -> u32 {
        size.saturating_add(FRAME_OVERHEAD_BYTES)
            .min(self.capacity as u64) as u32
    }

    async fn acquire(self: &Arc<Self>, size: u64) -> Result<FramePermit> {
        let count = self.charge(size);
        let permit = Arc::clone(&self.permits)
            .acquire_many_owned(count)
            .await
            .map_err(|_| anyhow::anyhow!("frame assembly budget closed"))?;
        self.note_progress();
        Ok(FramePermit {
            budget: Arc::clone(self),
            _permit: permit,
        })
    }

    fn start_read(self: &Arc<Self>) -> ReadGuard {
        self.in_flight.fetch_add(1, Ordering::AcqRel);
        self.note_progress();
        ReadGuard {
            budget: Arc::clone(self),
        }
    }

    fn note_progress(&self) {
        self.progress.fetch_add(1, Ordering::Release);
    }

    fn progress(&self) -> u64 {
        self.progress.load(Ordering::Acquire)
    }

    fn is_busy(&self) -> bool {
        self.in_flight.load(Ordering::Acquire) > 0
            || self.permits.available_permits() < self.capacity
    }
}

struct FramePermit {
    budget: Arc<AssemblyBudget>,
    _permit: tokio::sync::OwnedSemaphorePermit,
}

impl Drop for FramePermit {
    fn drop(&mut self) {
        self.budget.note_progress();
    }
}

struct ReadGuard {
    budget: Arc<AssemblyBudget>,
}

impl Drop for ReadGuard {
    fn drop(&mut self) {
        self.budget.in_flight.fetch_sub(1, Ordering::AcqRel);
        self.budget.note_progress();
    }
}

/// One track's frame on its way in. Sets that track's flag for as long as it
/// lives, so a frame that is lost clears it like one that is delivered.
struct Arrival<'a> {
    _read: ReadGuard,
    own: &'a AtomicBool,
}

impl<'a> Arrival<'a> {
    fn new(budget: &Arc<AssemblyBudget>, own: &'a AtomicBool) -> Self {
        own.store(true, Ordering::Relaxed);
        Self {
            _read: budget.start_read(),
            own,
        }
    }
}

impl Drop for Arrival<'_> {
    fn drop(&mut self) {
        self.own.store(false, Ordering::Relaxed);
    }
}

enum HeldPermit {
    Owned { _permit: FramePermit },
    Shared { _permit: Arc<FramePermit> },
}

enum ExportCommand {
    Message {
        channel: u16,
        ns: u64,
        payload: Bytes,
        _permit: FramePermit,
    },
    Camera {
        topic: String,
        reply: tokio::sync::oneshot::Sender<Result<u16>>,
    },
    Video {
        channel: u16,
        ns: u64,
        frame_id: Arc<str>,
        format: &'static str,
        payload: Bytes,
        _permit: HeldPermit,
    },
    Finish {
        out: PathBuf,
    },
}

#[derive(Clone)]
struct ExportSink {
    tx: tokio::sync::mpsc::Sender<ExportCommand>,
}

impl ExportSink {
    async fn message(
        &self,
        channel: u16,
        ns: u64,
        payload: Bytes,
        permit: FramePermit,
    ) -> Result<()> {
        self.tx
            .send(ExportCommand::Message {
                channel,
                ns,
                payload,
                _permit: permit,
            })
            .await
            .map_err(|_| anyhow::anyhow!("MCAP writer stopped"))
    }

    async fn camera(&self, topic: String) -> Result<u16> {
        let (reply, rx) = tokio::sync::oneshot::channel();
        self.tx
            .send(ExportCommand::Camera { topic, reply })
            .await
            .map_err(|_| anyhow::anyhow!("MCAP writer stopped"))?;
        rx.await
            .map_err(|_| anyhow::anyhow!("MCAP writer stopped"))?
    }

    async fn video(
        &self,
        channel: u16,
        ns: u64,
        frame_id: Arc<str>,
        format: &'static str,
        payload: Bytes,
        permit: HeldPermit,
    ) -> Result<()> {
        self.tx
            .send(ExportCommand::Video {
                channel,
                ns,
                frame_id,
                format,
                payload,
                _permit: permit,
            })
            .await
            .map_err(|_| anyhow::anyhow!("MCAP writer stopped"))
    }
}

struct ExportHandle {
    sink: Option<ExportSink>,
    done: tokio::sync::oneshot::Receiver<Result<()>>,
    thread: Option<std::thread::JoinHandle<()>>,
}

fn run_export_worker(
    mut export: Export,
    rx: &mut tokio::sync::mpsc::Receiver<ExportCommand>,
) -> Result<()> {
    while let Some(cmd) = rx.blocking_recv() {
        match cmd {
            ExportCommand::Message {
                channel,
                ns,
                payload,
                _permit,
            } => {
                export.message(channel, ns, &payload)?;
            }
            ExportCommand::Camera { topic, reply } => {
                let _ = reply.send(export.camera(&topic));
            }
            ExportCommand::Video {
                channel,
                ns,
                frame_id,
                format,
                payload,
                _permit,
            } => {
                export.video(channel, ns, &frame_id, format, &payload)?;
            }
            ExportCommand::Finish { out } => {
                return export.finish(&out);
            }
        }
    }
    // Channel closed without Finish: caller failed or cancelled.
    // Dropping `export` cleans up its temp file and scratch runs.
    Ok(())
}

impl ExportHandle {
    fn spawn(export: Export) -> Result<Self> {
        let (tx, mut rx) = tokio::sync::mpsc::channel::<ExportCommand>(EXPORT_CHANNEL_CAPACITY);
        let (done_tx, done_rx) = tokio::sync::oneshot::channel();
        let thread = std::thread::Builder::new()
            .name("mcap-export".into())
            .spawn(move || {
                let result = run_export_worker(export, &mut rx);
                let _ = done_tx.send(result);
            })
            .context("spawn MCAP export worker")?;
        Ok(Self {
            sink: Some(ExportSink { tx }),
            done: done_rx,
            thread: Some(thread),
        })
    }

    fn sink(&self) -> ExportSink {
        self.sink.as_ref().expect("export handle active").clone()
    }

    async fn finish(mut self, out: PathBuf) -> Result<()> {
        let send_err = match self.sink.take() {
            Some(sink) => sink.tx.send(ExportCommand::Finish { out }).await.is_err(),
            None => true,
        };
        let result = (&mut self.done)
            .await
            .map_err(|_| anyhow::anyhow!("MCAP writer panicked"))?;
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
        result?;
        ensure!(!send_err, "MCAP writer stopped before finishing");
        Ok(())
    }

    async fn abort(mut self, err: anyhow::Error) -> anyhow::Error {
        self.sink.take();
        let outcome = match (&mut self.done).await {
            Ok(Err(worker_err)) => worker_err,
            Err(_) => anyhow::anyhow!("MCAP writer panicked"),
            Ok(Ok(())) => err,
        };
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
        outcome
    }
}

impl Drop for ExportHandle {
    fn drop(&mut self) {
        self.sink.take();
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

enum ReadFrameError {
    Net(moq_net::Error),
    Limit,
    Alloc,
}

async fn read_frame(
    frame: &mut moq_net::frame::Consumer,
    limit: usize,
    budget: &AssemblyBudget,
) -> std::result::Result<Bytes, ReadFrameError> {
    let Some(first) = frame.read_chunk().await.map_err(ReadFrameError::Net)? else {
        return Ok(Bytes::new());
    };
    if first.len() > limit {
        return Err(ReadFrameError::Limit);
    }
    if !first.is_empty() {
        budget.note_progress();
    }
    let Some(second) = frame.read_chunk().await.map_err(ReadFrameError::Net)? else {
        return Ok(first);
    };
    let initial = first
        .len()
        .checked_add(second.len())
        .filter(|&len| len <= limit)
        .ok_or(ReadFrameError::Limit)?;
    if !second.is_empty() {
        budget.note_progress();
    }
    let mut out = Vec::new();
    // Preallocate up to declared frame.size when bounded to 1 MiB; for larger
    // multi-chunk frames grow fallibly as bytes actually arrive so an untrusted
    // size header cannot force an upfront allocation.
    let reserve = usize::try_from(frame.size)
        .unwrap_or(limit)
        .min(limit)
        .min(1024 * 1024)
        .max(initial);
    out.try_reserve(reserve)
        .map_err(|_| ReadFrameError::Alloc)?;
    out.extend_from_slice(&first);
    out.extend_from_slice(&second);
    while let Some(chunk) = frame.read_chunk().await.map_err(ReadFrameError::Net)? {
        let next_len = out
            .len()
            .checked_add(chunk.len())
            .filter(|&len| len <= limit)
            .ok_or(ReadFrameError::Limit)?;
        if !chunk.is_empty() {
            budget.note_progress();
            out.try_reserve(next_len - out.len())
                .map_err(|_| ReadFrameError::Alloc)?;
            out.extend_from_slice(&chunk);
        }
    }
    Ok(Bytes::from(out))
}

trait Receive {
    fn receive(
        &mut self,
        first: bool,
        frame: moq_net::frame::Frame,
        permit: FramePermit,
    ) -> impl Future<Output = Result<()>> + Send;
}

struct SyncReceive<F>(F);

fn sync_receive<F>(f: F) -> SyncReceive<F>
where
    F: FnMut(bool, moq_net::frame::Frame) -> Result<()> + Send,
{
    SyncReceive(f)
}

impl<F> Receive for SyncReceive<F>
where
    F: FnMut(bool, moq_net::frame::Frame) -> Result<()> + Send,
{
    fn receive(
        &mut self,
        first: bool,
        frame: moq_net::frame::Frame,
        _permit: FramePermit,
    ) -> impl Future<Output = Result<()>> + Send {
        std::future::ready((self.0)(first, frame))
    }
}

// Relative to one instant, sampled once for the whole dump. Retain nanoseconds
// through the final filter even when a subscription rounds to whole ticks.
#[derive(Clone, Copy)]
struct Window<'a> {
    // Bound concurrent in-flight and queued frame bytes while tracking active
    // chunk progress so slow large transfers keep waiting tracks alive.
    budget: &'a Arc<AssemblyBudget>,
    origin: u64,
    range: Option<(u64, u64)>,
    edge_wait: Duration,
    backlog: Option<&'a AtomicBool>,
    // The archive cache to share and the broadcast read from it, when stored.
    shelf: Option<(&'a archive::Shelf, &'a str)>,
}

impl<'a> Window<'a> {
    fn new(
        budget: &'a Arc<AssemblyBudget>,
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
            shelf: None,
            budget,
            origin,
            range,
        })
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
        receive: impl Receive,
    ) -> Result<Read> {
        let _room = match self.shelf {
            Some((shelf, path)) => Some(shelf.reserve(path, name).await?),
            None => None,
        };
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

    // `own` is set while this track's own frame arrives, when yielding would
    // throw away the partial transfer.
    async fn quiet(&self, own: &AtomicBool) -> Read {
        loop {
            let before = self.budget.progress();
            tokio::time::sleep(self.edge_wait).await;
            let after = self.budget.progress();
            let busy = self.budget.is_busy();
            if own.load(Ordering::Relaxed) {
                continue;
            }
            if before == after && !busy {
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
        receive: impl Receive,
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
        mut receive: impl Receive,
    ) -> Result<Read> {
        let own = AtomicBool::new(false);
        let progress = self.frames(reader, limit, &own);
        tokio::pin!(progress, edge);
        let mut waiting = self.range.is_some();
        let mut end = None;
        let mut last = None;
        // Never hold up history for a delayed edge. Once a frame arrives,
        // the track is known active and only its end or edge can stop it.
        loop {
            let delivered = tokio::select! {
                biased;
                position = &mut edge, if waiting => {
                    waiting = false;
                    end = position.map(|p| (p.group, p.frame));
                    None
                },
                item = progress.try_next() => match item? {
                    Some(delivered) => Some(delivered),
                    None => return Ok(Read::Complete),
                },
                state = self.quiet(&own), if waiting && last.is_none() => return Ok(state),
            };
            if let Some((position, first, frame, permit)) = delivered {
                last = Some(position);
                receive.receive(first, frame, permit).await?;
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
        own: &AtomicBool,
    ) -> impl futures_util::Stream<Item = Result<((u64, u64), bool, moq_net::frame::Frame, FramePermit)>>
    {
        let budget = Arc::clone(self.budget);
        let range = self.range;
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
                    } if range.is_none() => continue,
                    track::Item::Gap { error, range: gap, .. }
                        if range.is_some() && lost_history(&error) =>
                    {
                        eprintln!("moq-ros: incomplete {name} history at {gap:?}: {error}");
                        continue;
                    }
                    track::Item::Gap { error, range: gap, .. } => Err(anyhow::anyhow!("{name} gap {gap:?}: {error:?}"))?,
                    _ => Err(anyhow::anyhow!("unexpected history item"))?,
                };
                loop {
                    // moq-net holds a compressed frame back until all of it has
                    // arrived. Count it as active from its header on.
                    let mut arriving = None;
                    let next = kio::wait(|waiter| {
                        let next = group.poll_next_frame(waiter);
                        if next.is_pending() && group.frame_count() as u64 > group.index() {
                            arriving.get_or_insert_with(|| Arrival::new(&budget, own));
                        }
                        next
                    })
                    .await;
                    let mut frame = match next {
                        Ok(Some(frame)) => frame,
                        Ok(None) => break,
                        Err(error) if range.is_some() && lost_history(&error) => {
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
                    let arriving = arriving.unwrap_or_else(|| Arrival::new(&budget, own));
                    let permit = budget.acquire(frame.size).await?;
                    let payload = match read_frame(&mut frame, limit, &budget).await {
                        Ok(payload) => payload,
                        Err(ReadFrameError::Net(error))
                            if range.is_some() && lost_history(&error) =>
                        {
                            eprintln!(
                                "moq-ros: lost {name} frame {}:{index}: {error}",
                                group.start
                            );
                            break;
                        }
                        Err(ReadFrameError::Net(error)) => Err(error)?,
                        Err(ReadFrameError::Limit) => {
                            Err(anyhow::anyhow!("{name} frame exceeds {limit} bytes"))?
                        }
                        Err(ReadFrameError::Alloc) => {
                            Err(anyhow::anyhow!("{name} frame allocation failed"))?
                        }
                    };
                    drop(arriving);
                    yield (
                        (group.start, index),
                        index == 0,
                        moq_net::frame::Frame::new(frame.timestamp, payload),
                        permit,
                    );
                }
            }
        }
    }
}

struct CameraTrackPlan {
    name: String,
    format: &'static str,
    conversion: Option<(usize, Bytes)>,
    wire: moq_mux::catalog::hang::Wire,
    clock: Option<hang::catalog::Clock>,
}

struct DiscoveredCamera {
    track: String,
    broadcast: broadcast::Consumer,
    ids: Arc<BTreeMap<u64, Arc<str>>>,
    tracks: Vec<CameraTrackPlan>,
    warnings: Vec<String>,
}

async fn discover_camera(
    origin: &moq_net::origin::Consumer,
    descriptor: &moq_ros_dds::CatalogCamera,
    window: Window<'_>,
) -> Result<DiscoveredCamera> {
    let broadcast = origin.request(descriptor.track.clone(), None).await?;
    let mut config = moq_json::snapshot::consumer::Config::default();
    config.max_size = Some(MAX_CATALOG_BYTES);
    let mut decoder =
        moq_json::snapshot::Decoder::<hang::catalog::Catalog<RosCatalogExt>>::new(config);
    let mut tracks = BTreeMap::new();
    let mut ids: BTreeMap<u64, Arc<str>> = BTreeMap::new();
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
            sync_receive(|first, frame| {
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
                if ids
                    .last_key_value()
                    .is_none_or(|(_, last)| last.as_ref() != id.as_str())
                {
                    remaining = remaining
                        .checked_sub(id.len() + size_of::<(u64, String)>())
                        .context("camera metadata exceeds catalog limit")?;
                    ids.insert(window.stamp(frame.timestamp)?, Arc::from(id));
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
            }),
        )
        .await?;
    if found == Read::Silent {
        eprintln!(
            "moq-ros: skipping camera {}, no catalog reported",
            descriptor.name
        );
    }
    let mut plans = Vec::with_capacity(tracks.len());
    let mut warnings = Vec::new();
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
                warnings.push(format!(
                    "skipping {}/{name}, unsupported camera codec {}",
                    descriptor.track, cfg.codec
                ));
                continue;
            }
        };
        ensure!(cfg.broadcast.is_none(), "external video track");
        let wire = moq_mux::catalog::hang::Wire::try_from(&cfg)?;
        plans.push(CameraTrackPlan {
            name,
            format,
            conversion,
            wire,
            clock,
        });
    }
    Ok(DiscoveredCamera {
        track: descriptor.track.clone(),
        broadcast,
        ids: Arc::new(ids),
        tracks: plans,
        warnings,
    })
}

struct VideoSink<'a> {
    export: ExportSink,
    media: Window<'a>,
    channel: u16,
    wire: moq_mux::catalog::hang::Wire,
    conversion: Option<(usize, Bytes)>,
    ids: Arc<BTreeMap<u64, Arc<str>>>,
    format: &'static str,
}

impl Receive for VideoSink<'_> {
    async fn receive(
        &mut self,
        first: bool,
        sample: moq_net::frame::Frame,
        permit: FramePermit,
    ) -> Result<()> {
        let frames = self.wire.decode(sample)?;
        let mut iter = frames.into_iter().enumerate().peekable();
        let mut single_permit = Some(permit);
        let mut shared_permit: Option<Arc<FramePermit>> = None;
        while let Some((index, frame)) = iter.next() {
            if self.wire.end(&frame).is_some() {
                continue;
            }
            let ns = self.media.stamp(frame.timestamp)?;
            if self.media.includes(ns) {
                let id = self
                    .ids
                    .range(..=ns)
                    .next_back()
                    .or_else(|| self.ids.first_key_value())
                    .context("missing frame id")?;
                let data = match &self.conversion {
                    None => frame.payload,
                    Some((size, prefix)) => annexb::from_length_prefixed(
                        &frame.payload,
                        *size,
                        (frame.keyframe || (first && index == 0)).then_some(prefix.as_ref()),
                    )?,
                };
                let held = if let Some(shared) = &shared_permit {
                    HeldPermit::Shared {
                        _permit: Arc::clone(shared),
                    }
                } else if iter.peek().is_none() {
                    HeldPermit::Owned {
                        _permit: single_permit.take().expect("unused permit"),
                    }
                } else {
                    let shared = Arc::new(single_permit.take().expect("unused permit"));
                    shared_permit = Some(Arc::clone(&shared));
                    HeldPermit::Shared { _permit: shared }
                };
                self.export
                    .video(self.channel, ns, Arc::clone(id.1), self.format, data, held)
                    .await?;
            }
        }
        Ok(())
    }
}

async fn read_camera_track(
    broadcast: broadcast::Consumer,
    ids: Arc<BTreeMap<u64, Arc<str>>>,
    plan: CameraTrackPlan,
    channel: u16,
    window: Window<'_>,
    export: ExportSink,
) -> Result<()> {
    let mut media = window;
    media.edge_wait = moq_net::cache::DEFAULT_EXPIRY;
    if let Some(clock) = plan.clock {
        let wall = clock.wall_clock(Timestamp::from_micros(0)?)?;
        media.origin = wall
            .saturating_duration_since(kio::clock::Wall::UNIX_EPOCH)
            .as_nanos()
            .try_into()?;
    }
    let name = plan.name;
    let sink = VideoSink {
        export,
        media,
        channel,
        wire: plan.wire,
        conversion: plan.conversion,
        ids,
        format: plan.format,
    };
    let found = media
        .read(&broadcast, &name, media::MAX_MEDIA_BYTES, sink)
        .await
        .with_context(|| format!("reading video {name}"))?;
    if found == Read::Silent {
        eprintln!("moq-ros: skipping video {name}, no live edge reported");
    }
    Ok(())
}

async fn camera(
    origin: &moq_net::origin::Consumer,
    descriptor: &moq_ros_dds::CatalogCamera,
    window: Window<'_>,
    export: &ExportSink,
    parallel: usize,
    turn: Option<(&tokio::sync::watch::Sender<usize>, usize)>,
    mut warn: impl FnMut(String),
) -> Result<()> {
    let window = Window {
        shelf: window
            .shelf
            .map(|(shelf, _)| (shelf, descriptor.track.as_str())),
        ..window
    };
    let discovered = discover_camera(origin, descriptor, window).await?;
    // Every earlier camera is already running, and nothing is reserved here.
    if let Some((turns, index)) = turn {
        turns.subscribe().wait_for(|&next| next == index).await?;
    }
    for warning in discovered.warnings {
        warn(warning);
    }
    let mut tasks = Vec::with_capacity(discovered.tracks.len());
    for plan in discovered.tracks {
        let channel = export
            .camera(format!("/{}/{}", discovered.track, plan.name))
            .await?;
        tasks.push((plan, channel));
    }
    if let Some((turns, index)) = turn {
        turns.send_replace(index + 1);
    }
    let broadcast = &discovered.broadcast;
    let ids = &discovered.ids;
    stream::iter(tasks)
        .map(Ok)
        .try_for_each_concurrent(parallel, |(plan, channel)| {
            read_camera_track(
                broadcast.clone(),
                Arc::clone(ids),
                plan,
                channel,
                window,
                export.clone(),
            )
        })
        .await
}

struct Topic {
    name: String,
    channel: u16,
    latched: bool,
}

struct TopicSink<'a> {
    export: ExportSink,
    window: Window<'a>,
    channel: u16,
    latched: bool,
}

impl Receive for TopicSink<'_> {
    async fn receive(
        &mut self,
        _first: bool,
        frame: moq_net::frame::Frame,
        permit: FramePermit,
    ) -> Result<()> {
        let ns = self.window.stamp(frame.timestamp)?;
        if self.window.includes(ns) || (self.latched && self.window.state(ns)) {
            ensure!(frame.payload.len() >= 4, "missing CDR encapsulation");
            self.export
                .message(self.channel, ns, frame.payload, permit)
                .await?;
        }
        Ok(())
    }
}

struct LeaseSink<'a> {
    export: ExportSink,
    window: Window<'a>,
    channel: u16,
}

impl Receive for LeaseSink<'_> {
    async fn receive(
        &mut self,
        first: bool,
        frame: moq_net::frame::Frame,
        permit: FramePermit,
    ) -> Result<()> {
        ensure!(first, "expected full lease snapshots");
        moq_ros_rattle::ros_catalog::decode_lease(&frame.payload).context("invalid ros/lease")?;
        let ns = self.window.stamp(frame.timestamp)?;
        if self.window.state(ns) {
            self.export
                .message(self.channel, ns, frame.payload, permit)
                .await?;
        }
        Ok(())
    }
}

// Give every topic a turn before letting an unanswered subscription wait
// through unrelated traffic. Only a topic with zero received frames can yield,
// so resuming it cannot duplicate a sample. Never reschedule errors or gaps.
async fn read_topics(
    ros: &broadcast::Consumer,
    topics: Vec<Topic>,
    window: Window<'_>,
    export: &ExportSink,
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
            let export = export.clone();
            active.push(async move {
                let sink = TopicSink {
                    export,
                    window,
                    channel: topic.channel,
                    latched: topic.latched,
                };
                let state = window
                    .read(ros, &topic.name, media::MAX_MEDIA_BYTES, sink)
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

pub async fn write(
    origin: moq_net::origin::Consumer,
    offsets: Option<(Duration, Duration)>,
    shelf: Option<Arc<archive::Shelf>>,
    out: PathBuf,
    scratch_dir: Option<PathBuf>,
    zstd: bool,
) -> Result<()> {
    // The ring keeps expiring, so refuse before transferring the window.
    // Publishing the file checks again.
    ensure!(
        !tokio::fs::try_exists(&out).await?,
        "{} already exists",
        out.display()
    );
    let ros = origin.request("ros", None).await?;
    let doc = cli::read_catalog(&ros).await?;
    ensure!(
        doc.topics.len() <= MAX_LOCAL_TOPICS,
        "too many recording tracks"
    );
    archive::camera_paths(&doc)?;
    let budget = AssemblyBudget::new(ASSEMBLY_BUDGET_BYTES);
    let mut window = Window::new(&budget, &doc, offsets)?;
    window.shelf = shelf.as_deref().map(|shelf| (shelf, "ros"));
    let directory = out
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."))
        .to_path_buf();
    let scratch = scratch_dir.unwrap_or_else(|| directory.clone());
    let (export, lease, topics, cameras_doc) = tokio::task::spawn_blocking(move || -> Result<_> {
        let mut export = Export::new(&directory, &scratch, zstd)?;
        let lease = export.lease()?;
        let mut topics = Vec::with_capacity(doc.topics.len());
        let mut schemas = BTreeMap::new();
        for topic in &doc.topics {
            let ty = doc
                .types
                .iter()
                .find(|v| v.type_name == topic.type_name && v.type_hash == topic.type_hash)
                .context("missing ROS type")?;
            let identity = (&ty.type_name, &ty.type_hash);
            let schema = match schemas.get(&identity) {
                Some(id) => *id,
                None => {
                    let definition = cli::verified_ros2msg(ty)?;
                    let id = export.ros_schema(&ty.type_name, &definition)?;
                    schemas.insert(identity, id);
                    id
                }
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
        Ok((export, lease, topics, doc.cameras))
    })
    .await
    .map_err(|err| anyhow::anyhow!("MCAP setup panicked: {err}"))??;

    let handle = ExportHandle::spawn(export)?;
    let sink = handle.sink();
    // The lease always has a snapshot, so a late answer means a busy link.
    let mut patient = window;
    patient.edge_wait = moq_net::cache::DEFAULT_EXPIRY;
    let leases = patient.read(
        &ros,
        "lease",
        moq_ros_rattle::ros_catalog::lease_bytes(),
        LeaseSink {
            export: sink.clone(),
            window,
            channel: lease,
        },
    );
    // Give expiring topics the same bounded fan-out as camera discovery.
    // Bound simultaneous metadata histories to the size of one bulk frame.
    let parallel = media::MAX_MEDIA_BYTES / MAX_CATALOG_BYTES;
    let cdr = read_topics(&ros, topics, window, &sink, parallel);
    // Number a recording's camera channels in catalog order, so exporting it
    // again writes the same bytes. Live, waiting for a camera that is slow to
    // answer would let the others' history expire.
    let turns = tokio::sync::watch::Sender::new(0);
    let cameras = stream::iter(cameras_doc.iter().enumerate())
        .map(Ok)
        .try_for_each_concurrent(parallel, |(index, descriptor)| {
            let turn = offsets.is_none().then_some((&turns, index));
            camera(
                &origin,
                descriptor,
                window,
                &sink,
                parallel,
                turn,
                |warning| eprintln!("moq-ros: {warning}"),
            )
        });
    let transfer = tokio::try_join!(leases, cdr, cameras);
    drop(sink);
    let (leased, (), ()) = match transfer {
        Ok(done) => done,
        Err(err) => return Err(handle.abort(err).await),
    };
    if leased != Read::Complete {
        return Err(handle
            .abort(anyhow::anyhow!("no lease history reported"))
            .await);
    }
    handle.finish(out).await
}

#[cfg(test)]
mod test;
