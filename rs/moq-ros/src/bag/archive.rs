use super::*;
use anyhow::{Context, Result, bail, ensure};
use futures_util::TryStreamExt;
use moq_archive::{Consumer, Producer, Store, producer};
use moq_net::{broadcast, origin};
use object_store::{ObjectStore, ObjectStoreExt, path::Path};
use tokio::task::JoinSet;

struct Session {
    store: Arc<dyn ObjectStore>,
    root: Path,
}

fn provider_key(key: &str) -> bool {
    ["AWS_", "GOOGLE_", "AZURE_", "OBJECT_STORE_"]
        .iter()
        .any(|prefix| key.starts_with(prefix))
}

impl Session {
    fn new(url: Url) -> Result<Self> {
        let (store, root) = object_store::parse_url_opts(
            &url,
            std::env::vars_os().filter_map(|(k, v)| {
                let key = k.into_string().ok()?;
                if !provider_key(&key) {
                    return None;
                }
                Some((key, v.into_string().ok()?))
            }),
        )?;
        Ok(Self {
            store: store.into(),
            root,
        })
    }

    fn broadcast(&self, path: &str) -> Store<Arc<dyn ObjectStore>> {
        let prefix = path
            .split('/')
            .fold(self.root.clone(), |prefix, part| prefix.join(part));
        Store::new(self.store.clone(), prefix)
    }

    async fn empty(&self, path: &str) -> Result<bool> {
        let prefix = self.broadcast(path).prefix().clone();
        Ok(self.store.list(Some(&prefix)).try_next().await?.is_none())
    }

    async fn sealed(&self, path: &str) -> Result<bool> {
        match self
            .store
            .head(&self.broadcast(path).prefix().clone().join(".end"))
            .await
        {
            Ok(_) => Ok(true),
            Err(object_store::Error::NotFound { .. }) => Ok(false),
            Err(e) => Err(e.into()),
        }
    }
}

// Only let a routing descriptor name the sibling the bridge itself would publish.
// Neither object-store paths nor relay requests are free-form catalog input.
pub(super) fn camera_paths(doc: &CatalogDocument) -> Result<BTreeSet<String>> {
    let mut paths = BTreeSet::new();
    for camera in &doc.cameras {
        ensure!(
            camera.track == media_route_path(&camera.name)?,
            "invalid camera route"
        );
        ensure!(paths.insert(camera.track.clone()), "duplicate camera route");
    }
    Ok(paths)
}

struct Recording {
    store: Session,
    config: producer::Config,
    writers: JoinSet<Result<String>>,
    finishers: BTreeMap<String, producer::Finisher>,
}

impl Recording {
    async fn add(&mut self, path: String, broadcast: broadcast::Consumer) -> Result<()> {
        // A restarted bridge restarts its clock, so samples appended to an older
        // session would be dropped until it catches up.
        ensure!(
            self.store.empty(&path).await?,
            "store already holds a recording of {path}, use a fresh prefix"
        );
        let writer = Producer::new(self.store.broadcast(&path), broadcast, self.config.clone());
        self.finishers.insert(path.clone(), writer.finisher());
        self.writers.spawn(async move {
            match writer.run().await {
                Ok(()) => (),
                Err(moq_archive::Error::Source(reason)) if path != "ros" => {
                    eprintln!("moq-ros: camera {path} ended: {reason}");
                }
                Err(error) => return Err(error.into()),
            }
            Ok(path)
        });
        Ok(())
    }

    async fn finish(mut self) -> Result<()> {
        for finisher in self.finishers.into_values() {
            finisher.finish();
        }
        let mut status = Ok(());
        while let Some(result) = self.writers.join_next().await {
            if let Err(error) = result.map_err(anyhow::Error::from).and_then(|v| v) {
                status = Err(error);
            }
        }
        status
    }
}

// An outage can withdraw the robot for good, which looks like a clean end.
// Exit with an error so a supervisor starts a fresh recording.
const ENDED: &str = "robot broadcast ended during recording";

pub(super) async fn record(
    origin: origin::Consumer,
    url: Url,
    retention: Option<Duration>,
    relay_session: crate::token::RelaySession,
) -> Result<()> {
    // Batch writes by media time. The wall-clock flush also runs when the
    // producer clock is stationary. Report receive-cache pressure separately.
    let config = producer::Config::default();
    let dvr = retention.map(|age| producer::Dvr::new(age, config.flush));
    let mut session = Recording {
        store: Session::new(url)?,
        config: config.with_dvr(dvr),
        writers: JoinSet::new(),
        finishers: BTreeMap::new(),
    };
    let mut relay = crate::relay::Relay::new(relay_session.connection.monitor());
    let ros = match origin.request("ros", None).await {
        Ok(ros) => ros,
        Err(error) => {
            relay_session.close().await;
            return Err(error.into());
        }
    };
    let mut catalogs = match catalog_snapshots(&ros) {
        Ok(catalogs) => catalogs,
        Err(error) => {
            drop(ros);
            drop(origin);
            relay_session.close().await;
            return Err(error.into());
        }
    };
    let pool = ros.info().pool.clone();
    let flush = session.config.flush;
    session.add("ros".into(), ros).await?;
    let result = tokio::select! {
        biased;
        lost = relay.lost() => match lost {
            Ok(None) => Err(anyhow::anyhow!("record relay disconnected")),
            Ok(Some(error)) | Err(error) => Err(anyhow::anyhow!("record relay disconnected: {error}")),
        },
        _ = cli::shutdown_signal() => Ok(()),
        result = report_pressure(pool, flush) => result,
        result = async {
            loop {
                tokio::select! {
                    Some(result) = session.writers.join_next() => {
                        ensure!(result?? != "ros", ENDED);
                    }
                    snapshot = catalogs.next() => {
                        let Some(snapshot) = snapshot? else { bail!(ENDED) };
                        let doc = decode_remote_catalog(snapshot.value)?;
                        for path in camera_paths(&doc)? {
                            if !session.finishers.contains_key(&path) {
                                ensure!(session.finishers.len() <= MAX_LOCAL_TOPICS, "too many recorded cameras");
                                let broadcast = match origin.request(path.clone(), None).await {
                                    Err(error) if clean_media_route_error(&error) => {
                                        eprintln!("moq-ros: camera {path} left before recording: {error}");
                                        continue;
                                    }
                                    result => result?,
                                };
                                session.add(path, broadcast).await?;
                            }
                        }
                        eprintln!("moq-ros recording {} broadcasts", session.finishers.len());
                    }
                }
            }
        } => result,
    };
    // A source error can beat the monitor. Finish every remaining writer
    // and give the same recovery instruction even if flushing failed.
    let finished = session
        .finish()
        .await
        .and(result)
        .context("recording interrupted, restart with a fresh prefix");
    drop(catalogs);
    drop(origin);
    relay_session.close().await;
    finished
}

// Charges include bytes already flushed and evicted. A burst above the
// receive pool capacity can be a normal catch-up, not a reason to seal.
async fn report_pressure(pool: moq_net::cache::Pool, flush: Duration) -> Result<()> {
    let mut previous = pool.charged();
    loop {
        tokio::time::sleep(flush).await;
        let next = pool.charged();
        if pool
            .capacity()
            .is_some_and(|cap| next.saturating_sub(previous) > cap)
        {
            eprintln!(
                "moq-ros: more than one cache of input per flush, slow stores may lose history"
            );
        }
        previous = next;
    }
}

pub(super) struct Replay {
    pub(super) origin: origin::Producer,
    routes: Vec<origin::Route>,
    readers: JoinSet<Result<(), moq_archive::Error>>,
    config: moq_archive::consumer::Config,
}

impl Replay {
    async fn add(&mut self, store: &Session, path: &str) -> Result<broadcast::Consumer> {
        if !store.sealed(path).await? {
            eprintln!(
                "moq-ros: recovering {path} from flushed objects without a completion marker"
            );
        }
        let route = self.origin.route(path, origin::RouteOptions::hidden())?;
        let reader = Consumer::open(
            store.broadcast(path),
            route.broadcast().clone(),
            self.config.clone(),
        )
        .await?;
        let broadcast = route.broadcast().consume();
        self.readers.spawn(reader.run());
        route.announce()?;
        self.routes.push(route);
        Ok(broadcast)
    }

    pub(super) async fn serve(mut self, work: impl Future<Output = Result<()>>) -> Result<()> {
        tokio::select! {
            Some(result)=self.readers.join_next()=>{result??;bail!("archive reader stopped")}
            result=work=>result,
        }
    }
}

// One budget covers the whole replay. Most of it is one cache of encoded
// objects, which has to fit seconds of bulk samples in a single entry. The rest
// is split between the native caches, which spare small objects holding many
// groups a decode per group but cannot admit large ones.
const DECODED_BYTES: u64 = ring::DEFAULT_BYTES / 4;

pub(super) async fn open(url: Url) -> Result<Replay> {
    replay(Session::new(url)?).await
}

async fn replay(mut store: Session) -> Result<Replay> {
    store.store = Arc::new(cache::Cached::new(
        store.store,
        ring::DEFAULT_BYTES - DECODED_BYTES,
    ));
    let mut config = origin::Config::default();
    config.pool = moq_net::cache::Pool::new(
        moq_net::cache::Config::default()
            .with_capacity(ring::DEFAULT_BYTES)
            .with_expiry(moq_net::cache::DEFAULT_EXPIRY),
    );
    let mut session = Replay {
        origin: moq_tokio::origin::spawn_config(config),
        routes: vec![],
        readers: JoinSet::new(),
        config: moq_archive::consumer::Config::default().with_finished(true),
    };
    session.config.cache = DECODED_BYTES / 2;
    let ros = session.add(&store, "ros").await?;
    let doc = cli::read_catalog(&ros).await?;
    session.config.cache = DECODED_BYTES / 2 / doc.cameras.len().max(1) as u64;
    for path in camera_paths(&doc)? {
        session.add(&store, &path).await?;
    }
    Ok(session)
}

#[cfg(test)]
mod test;
