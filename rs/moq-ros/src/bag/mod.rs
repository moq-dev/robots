//! A recording is one moq-archive prefix per broadcast, rooted at the store URL.
mod archive;
mod cache;
mod export;
mod mcap;
pub(super) mod ring;

use super::*;
use moq_ros_rattle::ros_bag_core as core_bag;
pub(super) use ring::Budget;
pub use ring::Ring;
use std::time::Duration;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Command {
    Dump {
        url: RelayUrl,
        token: Option<String>,
        token_file: Option<PathBuf>,
        from: Duration,
        to: Duration,
        out: PathBuf,
        scratch_dir: Option<PathBuf>,
        zstd: bool,
    },
    Record {
        url: RelayUrl,
        token: Option<String>,
        token_file: Option<PathBuf>,
        store: Url,
        retention: Option<Duration>,
    },
    Replay {
        store: Url,
        url: RelayUrl,
        token: Option<String>,
        token_file: Option<PathBuf>,
    },
    Export {
        store: Url,
        out: PathBuf,
        scratch_dir: Option<PathBuf>,
        zstd: bool,
    },
}

fn duration(value: &str) -> Result<Duration, CliError> {
    let d = cli::parse_duration(value)?;
    if d.is_zero()
        || u64::try_from(d.as_micros()).is_err()
        || Instant::now().checked_add(d).is_none()
    {
        return Err(CliError::UnknownArgument("duration out of range".into()));
    }
    Ok(d)
}

fn offset(value: &str) -> Result<Duration, CliError> {
    match value {
        "now" | "0" => Ok(Duration::ZERO),
        v if v.starts_with('-') => duration(&v[1..]),
        _ => Err(CliError::UnknownArgument(
            "expected now or a negative offset".into(),
        )),
    }
}

pub(super) fn parse(
    cmd: &str,
    mut args: impl Iterator<Item = String>,
) -> Result<Command, CliError> {
    if cmd == "export" && args.next().as_deref() != Some("mcap") {
        return Err(CliError::MissingValue("mcap"));
    }
    let first = args.next().ok_or(CliError::MissingValue("<url>"))?;
    let mut out = None;
    let mut scratch_dir = None;
    let mut store = None;
    let mut url = None;
    let mut token = None;
    let mut token_file = None;
    let mut retention = None;
    let mut from = None;
    let mut to = Duration::ZERO;
    let mut zstd = false;
    while let Some(arg) = args.next() {
        let mut value = |name| args.next().ok_or(CliError::MissingValue(name));
        match (cmd, arg.as_str()) {
            ("record" | "dump" | "replay", "--token") => token = Some(value("--token")?),
            ("record" | "dump" | "replay", "--token-file") => {
                token_file = Some(PathBuf::from(value("--token-file")?))
            }
            ("record", "--store") => store = Some(value("--store")?),
            ("record", "--retention") => retention = Some(duration(&value("--retention")?)?),
            ("replay", "--url") => url = Some(value("--url")?),
            ("dump", "--from") => from = Some(offset(&value("--from")?)?),
            ("dump", "--to") => to = offset(&value("--to")?)?,
            ("dump" | "export", "--out") => out = Some(PathBuf::from(value("--out")?)),
            ("dump" | "export", "--scratch-dir") => {
                scratch_dir = Some(PathBuf::from(value("--scratch-dir")?))
            }
            ("dump" | "export", "--zstd") => zstd = true,
            _ => return Err(CliError::UnknownArgument(arg)),
        }
    }
    let parse_store = |s: &str| Url::parse(s).map_err(|_| CliError::InvalidUrl);
    let token = token::default_env_token(token, token_file.as_deref())?;
    let output = || out.ok_or(CliError::MissingValue("--out"));
    Ok(match cmd {
        "record" => Command::Record {
            url: RelayUrl::parse(&first)?,
            token,
            token_file,
            store: parse_store(&store.ok_or(CliError::MissingValue("--store"))?)?,
            retention,
        },
        "replay" => Command::Replay {
            store: parse_store(&first)?,
            url: RelayUrl::parse(
                &url.or_else(|| std::env::var("MOQ_URL").ok())
                    .ok_or(CliError::MissingValue("--url"))?,
            )?,
            token,
            token_file,
        },
        "export" => Command::Export {
            store: parse_store(&first)?,
            out: output()?,
            scratch_dir,
            zstd,
        },
        "dump" => {
            let from = from.ok_or(CliError::MissingValue("--from"))?;
            if from <= to {
                return Err(CliError::UnknownArgument("--from must precede --to".into()));
            }
            Command::Dump {
                url: RelayUrl::parse(&first)?,
                token,
                token_file,
                from,
                to,
                out: output()?,
                scratch_dir,
                zstd,
            }
        }
        _ => return Err(CliError::UnknownArgument(cmd.to_string())),
    })
}

pub(super) async fn run(cmd: Command) -> anyhow::Result<()> {
    match cmd {
        Command::Dump {
            url,
            token,
            token_file,
            from,
            to,
            out,
            scratch_dir,
            zstd,
        } => {
            let (relay_session, origin) = cli::connect(&url, token, token_file).await?;
            let result = export::write(origin, Some((from, to)), out, scratch_dir, zstd).await;
            relay_session.close().await;
            result
        }
        Command::Record {
            url,
            token,
            token_file,
            store,
            retention,
        } => {
            let (relay_session, origin) = cli::connect(&url, token, token_file).await?;
            archive::record(origin, store, retention, relay_session).await
        }
        Command::Replay {
            store,
            url,
            token,
            token_file,
        } => {
            let credentials = token::resolve_credentials(token, token_file.as_deref())?;
            let session = archive::open(store).await?;
            let mut client = token::client_config().init(Default::default())?;
            let client_close = client.clone();
            if let Some(credentials) = credentials.clone() {
                client = client.with_credentials(credentials);
            }
            let connection = match client
                .with_publisher(session.origin.consume())
                .connect(Url::parse(url.as_str())?)
                .await
            {
                Ok(connection) => connection,
                Err(error) => {
                    client_close.close().await;
                    return Err(error.into());
                }
            };
            let reloader = match (token_file, credentials) {
                (Some(path), Some(initial)) => {
                    token::TokenReloader::spawn(path, connection.tokens(), initial)
                }
                _ => token::TokenReloader::none(),
            };
            let relay_session = token::RelaySession::new(client_close, connection, reloader);
            eprintln!("moq-ros replay connected {}", url.redacted());
            let result = session
                .serve(async {
                    tokio::select! {
                        biased;
                        _ = cli::shutdown_signal() => Ok(()),
                        res = relay_session.connection.closed() => {
                            res?;
                            Ok(())
                        }
                    }
                })
                .await;
            relay_session.close().await;
            result
        }
        Command::Export {
            store,
            out,
            scratch_dir,
            zstd,
        } => {
            let session = archive::open(store).await?;
            let origin = session.origin.consume();
            session
                .serve(export::write(origin, None, out, scratch_dir, zstd))
                .await
        }
    }
}

#[cfg(test)]
mod test;

/// Everything one join session forwards, which decides where playback starts.
pub(super) struct Sources {
    pub(super) ros: moq_net::broadcast::Consumer,
    /// Topics that are not latched: their first sample is an event in time.
    pub(super) volatile: BTreeSet<String>,
    pub(super) origin: moq_net::origin::Consumer,
    pub(super) cameras: Vec<moq_ros_dds::CatalogCamera>,
    pub(super) rendition: Option<String>,
}

impl Sources {
    /// The earliest retained sample or camera frame. Leases and latched topics
    /// can predate the retained history by hours and are delivered as the state
    /// at the playhead, so a lease starts only a recording with nothing else.
    async fn epoch(&self) -> Result<core_bag::Activity, CliError> {
        // The same fan-out as the forwarders, but headers alone.
        let topics = futures_util::future::try_join_all(
            self.volatile
                .iter()
                .map(|name| Headers::open(&self.ros, name)),
        );
        let cameras =
            futures_util::future::join_all(self.cameras.iter().map(|camera| async move {
                // A broken camera reports and retries in its own forwarder
                // without stopping the topics.
                self.camera(camera).await.unwrap_or_else(|error| {
                    eprintln!(
                        "moq-ros: starting playback without camera {}: {error}",
                        camera.name
                    );
                    vec![]
                })
            }));
        let (topics, cameras) = tokio::join!(topics, cameras);
        let tracks = topics?.into_iter().chain(cameras.into_iter().flatten());
        if let Some(activity) = first_activity(tracks.flatten().collect()).await? {
            return Ok(activity);
        }
        Headers::open(&self.ros, "lease")
            .await?
            .map(|lease| core_bag::begin(lease.head))
            .ok_or_else(|| session_error("missing initial recorded lease"))
    }

    async fn camera(
        &self,
        camera: &moq_ros_dds::CatalogCamera,
    ) -> Result<Vec<Option<Headers>>, CliError> {
        let broadcast = match self.origin.request(camera.track.clone(), None).await {
            Err(error) if clean_media_route_error(&error) => return Ok(vec![]),
            result => result.map_err(session_error)?,
        };
        let tracks = camera_tracks(&broadcast, camera, self.rendition.as_deref()).await?;
        futures_util::future::try_join_all(
            tracks
                .iter()
                .map(|(_, track)| Headers::open(&broadcast, &track.name)),
        )
        .await
    }
}

/// Drive one header at a time. Promotion resets the per-track markers but
/// leaves the first header of the new activity available for reconsideration.
async fn first_activity(mut tracks: Vec<Headers>) -> Result<Option<core_bag::Activity>, CliError> {
    let Some(start) = tracks.iter().map(|track| track.head).min() else {
        return Ok(None);
    };
    let mut activity = core_bag::begin(start);
    while let Some(index) = (0..tracks.len()).min_by_key(|i| tracks[*i].head) {
        let track = &mut tracks[index];
        let head = track.head;
        let (next, action) =
            core_bag::observe(activity, head, track.since.unwrap_or(head), track.skipped);
        match action {
            core_bag::Step::Stop => break,
            core_bag::Step::Advance => {
                track.since.get_or_insert(head);
                if !track.advance().await? {
                    tracks.swap_remove(index);
                }
            }
            core_bag::Step::Promote => {
                eprintln!(
                    "moq-ros: skipping {}s of silence before the recorded activity",
                    (next.epoch - activity.epoch) / 1_000_000_000
                );
                for track in &mut tracks {
                    track.skipped |= track.since.take().is_some();
                }
            }
        }
        activity = next;
    }
    Ok(Some(activity))
}

/// Every track that carried `rendition` during a recording, by when its first
/// frame was produced. A capture restart or resolution change starts another
/// and drops the last from the catalog, so only the history names them all.
pub(super) async fn camera_tracks(
    broadcast: &moq_net::broadcast::Consumer,
    camera: &moq_ros_dds::CatalogCamera,
    rendition: Option<&str>,
) -> Result<Vec<(u64, CameraTrack)>, CliError> {
    scan_camera_catalog(broadcast, camera, rendition, None).await
}

/// Stop at a captured live edge for a ring. On a finished recording the
/// entire catalog is authoritative, including changes still in flight.
pub(super) async fn scan_camera_catalog(
    broadcast: &moq_net::broadcast::Consumer,
    camera: &moq_ros_dds::CatalogCamera,
    rendition: Option<&str>,
    edge: Option<moq_net::track::Position>,
) -> Result<Vec<(u64, CameraTrack)>, CliError> {
    let mut config = moq_json::snapshot::consumer::Config::default();
    config.max_size = Some(MAX_CATALOG_BYTES);
    let mut decoder =
        moq_json::snapshot::Decoder::<hang::catalog::Catalog<RosCatalogExt>>::new(config);
    let mut groups = broadcast
        .track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME)
        .map_err(session_error)?
        .subscribe(history())
        .await
        .map_err(session_error)?
        .ordered();
    let mut names = BTreeSet::new();
    let mut remaining = MAX_CATALOG_BYTES;
    let mut tracks = Vec::new();
    let mut done = false;
    while !done && let Some(mut group) = groups.next_group().await.map_err(session_error)? {
        let mut first = true;
        while !done && let Some(frame) = group.read_frame().await.map_err(session_error)? {
            done = edge.is_some_and(|p| (group.start, group.index() - 1) >= (p.group, p.frame));
            if std::mem::take(&mut first) {
                decoder.snapshot(&frame.payload).map_err(session_error)?;
            } else {
                decoder.delta(&frame.payload).map_err(session_error)?;
            }
            let Some(catalog) = decoder.decode().map_err(session_error)? else {
                continue;
            };
            let Some((name, config)) =
                select_rendition(&catalog.video.renditions, camera, rendition)
            else {
                continue;
            };
            if !names.insert(name.clone()) {
                continue;
            }
            let frame_id = catalog.ext.ros.as_ref().map(|ros| &ros.frame_id);
            remaining = serde_json::to_vec(config)
                .ok()
                .and_then(|config| {
                    let frame_id = frame_id.map_or(0, String::len);
                    remaining.checked_sub(config.len() + name.len() + frame_id)
                })
                .ok_or_else(|| session_error("camera track history exceeds the catalog limit"))?;
            if let Some(headers) = Headers::open(broadcast, name).await? {
                tracks.push((
                    headers.head,
                    CameraTrack {
                        name: name.clone(),
                        config: config.clone(),
                        clock: catalog.sync.clock,
                        frame_id: frame_id.cloned(),
                    },
                ));
            }
        }
    }
    tracks.sort_by_key(|(start, _)| *start);
    Ok(tracks)
}

fn history() -> moq_net::track::Subscription {
    use moq_net::track::{Order, Range, Subscription};
    Subscription::default().with_ranges([Range::ALL.with_order(Order::Ascending)])
}

/// Walks when each retained frame of a track was produced, in nanoseconds,
/// without asking for a payload.
struct Headers {
    groups: moq_net::meta::Ordered,
    group: Option<moq_net::meta::Group>,
    head: u64,
    /// Its first sample in the activity being measured.
    since: Option<u64>,
    /// Whether it already contributed a leftover.
    skipped: bool,
}

impl Headers {
    /// `None` when nothing of the track is retained.
    async fn open(
        broadcast: &moq_net::broadcast::Consumer,
        name: &str,
    ) -> Result<Option<Self>, CliError> {
        let gone =
            |error: &moq_net::Error| export::lost_history(error) || clean_media_route_error(error);
        let track = match broadcast.meta(name) {
            Err(error) if gone(&error) => return Ok(None),
            result => result.map_err(session_error)?,
        };
        let groups = match track.subscribe(history()).await {
            Err(error) if gone(&error) => return Ok(None),
            result => result.map_err(session_error)?.ordered(),
        };
        let mut headers = Self {
            groups,
            group: None,
            head: 0,
            since: None,
            skipped: false,
        };
        Ok(headers.advance().await?.then_some(headers))
    }

    /// Move to the next frame, returning whether there is one.
    async fn advance(&mut self) -> Result<bool, CliError> {
        loop {
            if let Some(group) = &mut self.group {
                match group.next_header().await {
                    Ok(Some(header)) => {
                        self.head = nanos(header.timestamp)?;
                        return Ok(true);
                    }
                    Ok(None) => {}
                    // Retention can prune a group between its listing and read.
                    Err(error) if export::lost_history(&error) => {}
                    Err(error) => return Err(session_error(error)),
                }
            }
            self.group = match self.groups.next_group().await {
                Ok(None) => return Ok(false),
                Err(error) if export::lost_history(&error) => return Ok(false),
                result => result.map_err(session_error)?,
            };
        }
    }
}

fn untimed_track() -> CliError {
    session_error(
        "track lacks trusted media timestamps. Timed replay requires a relay supporting moq-lite-07",
    )
}

pub(super) fn nanos(timestamp: moq_net::Timestamp) -> Result<u64, CliError> {
    u64::try_from(timestamp.as_nanos().map_err(|_| untimed_track())?).map_err(session_error)
}

/// A join session has one playhead, shared by every topic and camera. It
/// resolves its epoch and starts advancing when the first local reader
/// requests playback.
#[derive(Clone)]
pub(super) struct Playback(Arc<Playhead>);

struct Playhead {
    sources: Sources,
    start: tokio::sync::OnceCell<Anchor>,
}

/// The recorded time `epoch` plays at the local time `at`.
#[derive(Clone, Copy, Debug)]
struct Anchor {
    epoch: u64,
    before: Option<(u64, u64)>,
    at: tokio::time::Instant,
}

impl Playback {
    pub(super) fn new(sources: Sources) -> Self {
        Self(Arc::new(Playhead {
            sources,
            start: Default::default(),
        }))
    }

    async fn anchor(&self) -> Result<Anchor, CliError> {
        self.0
            .start
            .get_or_try_init(|| async {
                let activity = self.0.sources.epoch().await?;
                Ok(Anchor {
                    epoch: activity.epoch,
                    before: activity.before,
                    at: tokio::time::Instant::now(),
                })
            })
            .await
            .copied()
    }

    /// The recorded time playing now, in nanoseconds.
    pub(super) async fn position(&self) -> Result<u64, CliError> {
        self.position_at(tokio::time::Instant::now()).await
    }

    async fn position_at(&self, now: tokio::time::Instant) -> Result<u64, CliError> {
        // A reader that starts the clock is present at the exact epoch.
        let anchor = self.anchor().await?;
        let elapsed = now.saturating_duration_since(anchor.at);
        core_bag::position(
            anchor.epoch,
            u64::try_from(elapsed.as_nanos()).map_err(session_error)?,
        )
        .ok_or_else(|| session_error("playback position overflow"))
    }

    /// A camera uses the position that selected this capture, even if resolving
    /// its track takes longer than the opening group.
    pub(super) async fn subscription(
        &self,
        track: &moq_net::track::Consumer,
        camera_position: Option<u64>,
    ) -> Result<moq_net::track::Subscription, CliError> {
        use moq_net::track::{Order, Range, Start, Subscription};
        // Another reader can start playback while this one waits for track info.
        let requested = tokio::time::Instant::now();
        let scale = track
            .info()
            .await
            .map_err(session_error)?
            .timescale
            .ok_or_else(untimed_track)?;
        let (position, reader) = match camera_position {
            Some(position) => (position, core_bag::Reader::Camera),
            None => {
                let reader = if self.0.sources.volatile.contains(track.name()) {
                    core_bag::Reader::Volatile
                } else {
                    core_bag::Reader::Latched
                };
                (self.position_at(requested).await?, reader)
            }
        };
        let ticks = |nanos| -> Result<u64, CliError> {
            Ok(moq_net::Timestamp::from_nanos(nanos)
                .map_err(session_error)?
                .convert(scale)
                .map_err(session_error)?
                .value())
        };
        let from = |nanos| -> Result<Range, CliError> {
            Ok(Range::from(Start::Time(ticks(nanos)?)).with_order(Order::Ascending))
        };
        let anchor = self.anchor().await?;
        if core_bag::full_history(anchor.epoch, position, anchor.before, reader) {
            return Ok(history());
        }
        // Time includes the group covering the playhead: a complete latched
        // snapshot or a decodable GOP, followed by the rest in order.
        let mut ranges = vec![from(position)?];
        // The skipped silence can also lie between two events of a sparse topic,
        // so a reader there from the start gets the samples before it, at once.
        // Latched topics arrive as the state at the playhead instead.
        if let Some((oldest, newest)) =
            core_bag::include_before(anchor.epoch, position, anchor.before, reader)
        {
            ranges.push(from(oldest)?.with_end(ticks(newest)?));
        }
        Ok(Subscription::default().with_ranges(ranges))
    }

    pub(super) async fn pace(&self, timestamp: moq_net::Timestamp) -> Result<(), CliError> {
        let anchor = self.anchor().await?;
        let ahead = core_bag::delay(anchor.epoch, nanos(timestamp)?);
        let deadline = anchor
            .at
            .checked_add(Duration::from_nanos(ahead))
            .ok_or_else(|| session_error("playback time overflow"))?;
        tokio::time::sleep_until(deadline).await;
        Ok(())
    }
}

/// Passes on the decoded pictures a recorded camera should show. The decoder
/// has to start at the oldest GOP, so a late reader would otherwise convert and
/// write every picture since then. Holding one picture back tells whether its
/// successor was already due, and keeps the one covering the playhead.
///
/// The playhead is sampled after each picture shown, not for each one read: a
/// decoder slower than real time then still shows a picture per catch-up round.
pub(super) struct Current<T> {
    playhead: u64,
    held: Option<T>,
}

impl<T> Current<T> {
    pub(super) fn new(playhead: u64) -> Self {
        Self {
            playhead,
            held: None,
        }
    }

    /// Take the next picture, returning the previous one unless it is stale.
    pub(super) fn push(
        &mut self,
        timestamp: moq_net::Timestamp,
        picture: T,
    ) -> Result<Option<T>, CliError> {
        let show = core_bag::show_previous(self.playhead, nanos(timestamp)?);
        Ok(self.held.replace(picture).filter(|_| show))
    }

    /// The last picture, once no successor can replace it.
    pub(super) fn finish(&mut self) -> Option<T> {
        self.held.take()
    }

    pub(super) fn shown(&mut self, playhead: u64) {
        self.playhead = playhead;
    }
}
