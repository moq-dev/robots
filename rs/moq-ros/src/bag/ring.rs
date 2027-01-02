use super::*;
use moq_net::{
    broadcast::{Listed, TracksEvent},
    cache,
};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Ring {
    pub(crate) age: Duration,
    bytes: u64,
}

pub(super) const DEFAULT_BYTES: u64 = 256 * 1024 * 1024;

impl Ring {
    pub(crate) fn parse(
        age: Option<String>,
        bytes: Option<String>,
    ) -> Result<Option<Self>, CliError> {
        let Some(age) = age else {
            if bytes.is_some() {
                return Err(CliError::MissingValue("--ring"));
            }
            return Ok(None);
        };
        let bytes = match bytes {
            None => DEFAULT_BYTES,
            Some(s) => {
                let (n, factor) = [
                    ("GiB", 1 << 30),
                    ("MiB", 1 << 20),
                    ("KiB", 1 << 10),
                    ("B", 1),
                ]
                .into_iter()
                .find_map(|(suffix, k)| s.strip_suffix(suffix).map(|v| (v, k)))
                .unwrap_or((&s, 1));
                n.parse::<u64>()
                    .ok()
                    .and_then(|v| v.checked_mul(factor))
                    .filter(|v| *v > 0 && *v <= isize::MAX as u64)
                    .ok_or(CliError::UnknownArgument("invalid --ring-bytes".into()))?
            }
        };
        Ok(Some(Self {
            // Keep a second window for a full-window transfer at source rate.
            // Byte pressure can still shorten either window.
            age: duration(&age)?
                .checked_mul(2)
                .filter(|d| {
                    u64::try_from(d.as_micros()).is_ok() && Instant::now().checked_add(*d).is_some()
                })
                .ok_or_else(|| CliError::UnknownArgument("ring duration overflow".into()))?,
            bytes,
        }))
    }
}

#[derive(Clone)]
pub(crate) struct Budget {
    pool: cache::Pool,
    bytes: u64,
}

impl Budget {
    pub(crate) fn origin(ring: Option<Ring>) -> (moq_net::origin::Producer, Option<Self>) {
        let Some(ring) = ring else {
            return (moq_tokio::origin::spawn(), None);
        };
        let mut config = moq_net::origin::Config::default();
        config.pool = cache::Pool::new(
            cache::Config::default()
                .with_capacity(ring.bytes)
                .with_expiry(ring.age),
        );
        let budget = Self {
            pool: config.pool.clone(),
            bytes: ring.bytes,
        };
        (moq_tokio::origin::spawn_config(config), Some(budget))
    }

    // The DDS drain bounds its own in-flight batch. Admission must not shrink
    // the shared pool under camera writers: MoQ charges the batch on publish
    // and wakes the monitor to reclaim history, including from idle tracks.
    // A replacement may temporarily coexist with the edge it supersedes.
    pub(crate) fn prepare(&self, bytes: u64) -> Result<(), CliError> {
        if !core_bag::fits(self.bytes, bytes) {
            return Err(CliError::Session("sample exceeds --ring-bytes".into()));
        }
        Ok(())
    }

    // Resize reclaims evictable history across tracks. The newest camera
    // group can stay over target until the next keyframe replaces it.
    pub(crate) fn enforce(&self) -> Result<(), CliError> {
        if !core_bag::fits(self.bytes, self.pool.used()) {
            self.pool.resize(self.bytes);
            if core_bag::history_target(self.bytes, self.pool.pinned()) == 0 {
                self.disable();
                return Err(CliError::Session("live tracks exceed --ring-bytes".into()));
            }
        }
        Ok(())
    }

    pub(crate) fn disable(&self) {
        // Release all optional history. Only live subscribers and the
        // underlying transport's protected live edges remain.
        self.pool.resize(0);
    }

    pub(crate) async fn monitor(&self) -> Result<(), CliError> {
        let weak = self.pool.downgrade();
        loop {
            let charged = self.pool.charged();
            if !core_bag::fits(self.bytes, self.pool.used()) {
                static WARN: std::sync::Once = std::sync::Once::new();
                WARN.call_once(|| {
                    eprintln!("moq-ros: ring byte pressure may shorten the requested history")
                });
                self.enforce()?;
            }
            weak.charged(core_bag::wake_at(charged, self.pool.used(), self.bytes))
                .await;
        }
    }
}

// The primary track is "video" for passthrough or a publisher-selected
// name for capture (including replacement generations). Like select_rendition,
// leave video/<name> scales on demand so the ring never starts extra encoders.
pub(crate) async fn watch(
    workers: &mut tokio::task::JoinSet<Result<(), CliError>>,
    broadcast: moq_net::broadcast::Consumer,
) -> Result<(), CliError> {
    // Establish demand before the first DDS sample can arrive. The video
    // track itself may only be created by processing that first sample.
    let catalog = moq_mux::catalog::hang::Catalog::DEFAULT_NAME;
    let subscription = broadcast
        .track(catalog)
        .map_err(session_error)?
        .unmetered()
        .subscribe(None)
        .await
        .map_err(session_error)?;
    workers.spawn(async move {
        let _catalog = subscription;
        let mut tracks = broadcast.tracks().map_err(session_error)?;
        let mut demand = BTreeMap::new();
        while let Some(event) = tracks.next().await.map_err(session_error)? {
            match event {
                TracksEvent::Added {
                    name,
                    info: Listed::Track(_),
                    ..
                } if name.as_ref() != catalog && !name.starts_with("video/") => {
                    let sub = match broadcast.track(&name) {
                        Ok(track) => track.unmetered().subscribe(None).await,
                        Err(error) => Err(error),
                    };
                    match sub {
                        Ok(sub) => {
                            demand.insert(name, sub);
                        }
                        // A capture that fails to open drops its tracks at
                        // once. The listing reports the next attempt's.
                        Err(error)
                            if export::lost_history(&error) || clean_media_route_error(&error) => {}
                        Err(error) => return Err(session_error(error)),
                    }
                }
                TracksEvent::Removed { name, .. } | TracksEvent::Finished { name, .. } => {
                    demand.remove(&name);
                }
                _ => {}
            }
        }
        Ok(())
    });
    Ok(())
}
