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

    // A batch of transient-local samples lives outside the pool until the
    // snapshot is published. Reserve room before retaining any of its bytes.
    pub(crate) fn prepare(&self, bytes: u64) -> Result<(), CliError> {
        let capacity = self
            .bytes
            .checked_sub(bytes)
            .ok_or_else(|| CliError::Session("sample exceeds --ring-bytes".into()))?;
        // Live edges can leave too little room, including the one this sample
        // replaces. Publish it regardless: dropping it would freeze the topic,
        // and `enforce` ends history if the edges still don't fit afterwards.
        if self.pool.used() > capacity {
            self.pool.resize(capacity);
            self.pool.resize(self.bytes);
        }
        Ok(())
    }

    // Pool capacity alone is a target. Repay any eviction debt synchronously,
    // including idle tracks, and stop if protected live edges alone won't fit.
    pub(crate) fn enforce(&self) -> Result<(), CliError> {
        if self.pool.used() > self.bytes {
            self.pool.resize(self.bytes);
            if self.pool.pinned() > self.bytes {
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
            if self.pool.used() > self.bytes {
                static WARN: std::sync::Once = std::sync::Once::new();
                WARN.call_once(|| {
                    eprintln!("moq-ros: ring byte pressure may shorten the requested history")
                });
                self.enforce()?;
            }
            let remaining = self.bytes.saturating_sub(self.pool.used());
            weak.charged(charged.saturating_add(remaining).saturating_add(1))
                .await;
        }
    }
}

// Hold demand on every local rendition, including replacement tracks after a
// resolution change. No second copy of a GOP or remote subscription is needed.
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
                } if name.as_ref() != catalog => {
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
