//! A process owns one MoQ connection. Session-local handles can only observe
//! their own Actions, but the motion interlock spans every local MCP client.
mod fence;
mod resources;
#[cfg(test)]
mod test;
mod tools;
mod transport;

use crate::{CliError, RelayUrl, cli, rpc, session_error};
use anyhow::{Context, Result, bail, ensure};
use moq_net::{broadcast, origin, track};
use moq_ros_dds::{CatalogDocument, CommandKind, CommandMessage, MAX_CATALOG_BYTES, ros_bridge};
use parking_lot::Mutex;
use rpc::{LeaseSnapshot as Lease, MAX_RPC_CONCURRENCY as LIMIT};
use serde_json::{Value, json};
use std::{
    collections::HashMap,
    net::SocketAddr,
    sync::{Arc, Weak},
    time::Duration,
};
use tokio::sync::{RwLock, Semaphore, mpsc};
use tokio_util::sync::CancellationToken;

#[derive(Clone, Debug, PartialEq)]
pub struct Options {
    url: RelayUrl,
    token: Option<String>,
    token_file: Option<std::path::PathBuf>,
    listen: Option<SocketAddr>,
    origins: Vec<String>,
    fleet: bool,
    write: bool,
    command: Option<CommandMessage>,
}

impl Options {
    pub(super) fn parse(
        url: RelayUrl,
        mut args: impl Iterator<Item = String>,
    ) -> Result<Self, CliError> {
        let mut options = Self {
            url,
            token: None,
            token_file: None,
            listen: None,
            origins: vec![],
            fleet: false,
            write: false,
            command: None,
        };
        let (mut path, mut suffix, mut teleop) = (None, None, false);
        while let Some(arg) = args.next() {
            let mut value = |key| args.next().ok_or(CliError::MissingValue(key));
            match arg.as_str() {
                "--fleet" => options.fleet = true,
                "--allow-write" => options.write = true,
                "--allow-teleop" => {
                    options.write = true;
                    teleop = true;
                }
                "--token" => options.token = Some(value("--token")?),
                "--token-file" => {
                    options.token_file = Some(std::path::PathBuf::from(value("--token-file")?))
                }
                "--command-path" => path = Some(value("--command-path")?),
                "--command-suffix" => suffix = Some(value("--command-suffix")?),
                "--listen" => {
                    let addr: SocketAddr = value("--listen")?.parse().map_err(session_error)?;
                    if !addr.ip().is_loopback() {
                        return Err(session_error("MCP requires a loopback address"));
                    }
                    options.listen = Some(addr);
                }
                "--allow-origin" => {
                    let origin = value("--allow-origin")?;
                    let parsed = url::Url::parse(&origin).map_err(session_error)?;
                    if !matches!(parsed.scheme(), "http" | "https")
                        || parsed.origin().ascii_serialization() != origin
                    {
                        return Err(session_error("expected an exact HTTP(S) origin"));
                    }
                    options.origins.push(origin);
                }
                _ => return Err(CliError::UnknownArgument(arg)),
            }
        }
        options.token =
            crate::token::default_env_token(options.token, options.token_file.as_deref())?;
        if (options.fleet && path.is_some())
            || (!options.fleet && suffix.is_some())
            || (!teleop && (path.is_some() || suffix.is_some()))
        {
            return Err(session_error(
                "use --allow-teleop with --command-path for one robot or --command-suffix for --fleet",
            ));
        }
        if teleop {
            let path = if options.fleet {
                let suffix = suffix.ok_or(CliError::MissingValue("--command-suffix"))?;
                if !suffix.starts_with("rank-") || !suffix.contains('/') {
                    return Err(session_error("expected rank-n/operator-id"));
                }
                format!(".ros/cmd/{suffix}")
            } else {
                let path = path.ok_or(CliError::MissingValue("--command-path"))?;
                let url = url::Url::parse(options.url.as_str()).map_err(session_error)?;
                let prefix = if url.scheme() == "unix" {
                    url.query_pairs()
                        .find_map(|(k, v)| (k == "path").then(|| v.trim_matches('/').to_owned()))
                        .unwrap_or_default()
                } else {
                    url.path().trim_matches('/').to_owned()
                };
                if path.starts_with(".ros/cmd/") {
                    path
                } else {
                    (!prefix.is_empty())
                        .then(|| path.strip_prefix(prefix.as_str()))
                        .flatten()
                        .and_then(|s| s.strip_prefix('/'))
                        .filter(|s| s.starts_with(".ros/cmd/"))
                        .ok_or_else(|| session_error("command path outside robot URL"))?
                        .to_owned()
                }
            };
            if !ros_bridge::check_path(path.as_bytes()).valid {
                return Err(session_error("invalid command path"));
            }
            options.command =
                Some(CommandMessage::new(path, CommandKind::Claim, []).map_err(session_error)?);
        }
        Ok(options)
    }
}

struct Bridge {
    monitor: moq_tokio::connection::Monitor,
    options: Options,
    remote: origin::Consumer,
    outbound: origin::Producer,
    rpc: Option<rpc::MoqSocketTransport>,
    tools: Vec<tools::Tool>,
    shutdown: CancellationToken,
    operations: Semaphore,
    subscriptions: Arc<Semaphore>,
    motion: Mutex<HashMap<String, Weak<RwLock<()>>>>,
    commands: Mutex<HashMap<String, Arc<fence::Commands>>>,
}

struct Robot {
    prefix: String,
    ros: broadcast::Consumer,
    remote: origin::Consumer,
}

impl Bridge {
    fn prefix(&self, args: &Value) -> Result<String> {
        if !self.options.fleet {
            return Ok(String::new());
        }
        let prefix = args["robot"]
            .as_str()
            .context("robot required in fleet mode")?;
        ensure!(
            !prefix.is_empty()
                && !ros_bridge::broadcast_path(prefix.as_bytes()).is_empty()
                && ros_bridge::check_path(prefix.as_bytes()).valid,
            "invalid robot"
        );
        Ok(prefix.to_owned())
    }
    async fn robot(&self, prefix: String) -> Result<Robot> {
        let ros = self
            .remote
            .request(ros_bridge::broadcast_path(prefix.as_bytes()), None)
            .await?;
        let remote = self
            .remote
            .scope(prefix.as_str(), &moq_net::Prefixes::all())?;
        Ok(Robot {
            prefix,
            ros,
            remote,
        })
    }
    fn interlock(&self, prefix: &str) -> Arc<RwLock<()>> {
        let mut locks = self.motion.lock();
        locks.retain(|_, v| v.strong_count() != 0);
        if let Some(lock) = locks.get(prefix).and_then(Weak::upgrade) {
            return lock;
        }
        let lock = Arc::new(RwLock::new(()));
        locks.insert(prefix.to_owned(), Arc::downgrade(&lock));
        lock
    }
    async fn graph(&self) -> Result<Vec<String>> {
        let mut events = self.remote.announced();
        let mut robots = std::collections::BTreeSet::new();
        kio::wait(|w| {
            use moq_net::announce::Event;
            use std::task::Poll;
            loop {
                let (entry, present) = match events.poll_next(w) {
                    Poll::Ready(Some(Event::Present(a))) => (a, true),
                    Poll::Ready(Some(Event::Absent(a))) => (a, false),
                    Poll::Ready(Some(_)) => continue,
                    Poll::Ready(None) => return Poll::Ready(()),
                    Poll::Pending => return events.poll_synced(w),
                };
                let path = entry.prefix.as_str();
                let robot = if self.options.fleet {
                    path.strip_suffix("/ros")
                } else {
                    (path == "ros").then_some("robot")
                };
                if let Some(robot) = robot {
                    if present {
                        robots.insert(robot.to_owned());
                    } else {
                        robots.remove(robot);
                    }
                    if robots.len() > crate::MAX_LOCAL_TOPICS {
                        return Poll::Ready(());
                    }
                }
            }
        })
        .await;
        ensure!(
            robots.len() <= crate::MAX_LOCAL_TOPICS,
            "fleet listing too large"
        );
        let robots: Vec<_> = robots.into_iter().collect();
        ensure!(
            serde_json::to_vec(&robots)?.len() <= MAX_CATALOG_BYTES,
            "fleet listing exceeds 1 MiB"
        );
        Ok(robots)
    }
}

// Keep completed operations and detached goals from counting as idle
// while they were running. Update the timestamp before returning the slot.
struct Activity {
    _slot: tokio::sync::OwnedSemaphorePermit,
    touched: Arc<Mutex<tokio::time::Instant>>,
}

impl Drop for Activity {
    fn drop(&mut self) {
        *self.touched.lock() = tokio::time::Instant::now();
    }
}

struct Session {
    touched: Arc<Mutex<tokio::time::Instant>>,
    bridge: Arc<Bridge>,
    closed: CancellationToken,
    events: mpsc::Sender<Value>,
    action_slots: Arc<Semaphore>,
    actions: Mutex<HashMap<String, tools::Action>>,
    resources: Mutex<HashMap<String, resources::Watch>>,
}

impl Session {
    fn new(bridge: Arc<Bridge>) -> (Arc<Self>, mpsc::Receiver<Value>) {
        let (events, rx) = mpsc::channel(LIMIT);
        (
            Arc::new(Self {
                touched: Arc::new(Mutex::new(tokio::time::Instant::now())),
                closed: bridge.shutdown.child_token(),
                bridge,
                events,
                action_slots: Arc::new(Semaphore::new(LIMIT)),
                actions: Mutex::default(),
                resources: Mutex::default(),
            }),
            rx,
        )
    }
    fn reserve(&self, pool: &Arc<Semaphore>) -> Result<Activity> {
        Ok(Activity {
            _slot: pool.clone().try_acquire_owned()?,
            touched: self.touched.clone(),
        })
    }
    fn close(&self) {
        self.closed.cancel();
        self.resources.lock().clear();
        self.actions.lock().clear();
    }
}
impl Drop for Session {
    fn drop(&mut self) {
        self.close()
    }
}

pub(super) async fn run(options: Options) -> Result<(), CliError> {
    serve(options).await.map_err(session_error)
}

async fn serve(mut options: Options) -> Result<()> {
    let credentials =
        crate::token::resolve_credentials(options.token.take(), options.token_file.as_deref())?;
    let inbound = cli::history_origin();
    let remote = inbound.consume();
    let outbound = moq_tokio::origin::spawn();
    let mut client = crate::token::client_config().init(Default::default())?;
    let client_close = client.clone();
    if let Some(credentials) = credentials.clone() {
        client = client.with_credentials(credentials);
    }
    let rpc = if options.write {
        client = client.with_publisher(outbound.consume().with_hidden(true));
        Some(if let Some(command) = &options.command {
            rpc::MoqSocketTransport::new(outbound.clone(), remote.clone(), &command.operator)?
        } else {
            crate::rpc_transport(outbound.clone(), remote.clone())?
        })
    } else {
        None
    };
    let connection = match client
        .with_subscriber(inbound)
        .connect(url::Url::parse(options.url.as_str())?)
        .await
    {
        Ok(connection) => connection,
        Err(error) => {
            client_close.close().await;
            return Err(error.into());
        }
    };
    let token_reloader = match (options.token_file.take(), credentials) {
        (Some(path), Some(initial)) => {
            crate::token::TokenReloader::spawn(path, connection.tokens(), initial)
        }
        _ => crate::token::TokenReloader::none(),
    };
    let listen = options.listen;
    let bridge = Arc::new(Bridge {
        monitor: connection.monitor(),
        tools: tools::list(&options)?,
        options,
        remote,
        outbound,
        rpc,
        shutdown: CancellationToken::new(),
        operations: Semaphore::new(LIMIT),
        subscriptions: Arc::new(Semaphore::new(LIMIT)),
        motion: Mutex::default(),
        commands: Mutex::default(),
    });
    let result = tokio::select! {
        result=connection.closed()=>{
            bridge.shutdown.cancel();
            drop(token_reloader);
            client_close.close().await;
            return result.map_err(Into::into)
        },
        _=cli::shutdown_signal()=>Ok(()),
        result=transport::serve(bridge.clone(),listen)=>result,
    };
    bridge.shutdown.cancel();
    drop(token_reloader);
    if bridge.options.write {
        // Wait for every request guard (notably Motion::drop) before closing
        // the reliable stream carrying the release.
        let finish = async {
            let _drained = bridge.operations.acquire_many(LIMIT as u32).await?;
            let commands = std::mem::take(&mut *bridge.commands.lock());
            let finished = commands
                .values()
                .map(|c| c.finish())
                .collect::<Result<Vec<_>>>()?;
            Ok::<_, anyhow::Error>((commands, finished))
        }
        .await;
        let drain = match finish {
            Ok((_commands, _finished)) => connection
                .drain(crate::MAX_DDS_RPC_WAIT)
                .await
                .map_err(anyhow::Error::from),
            Err(error) => {
                let _ = connection.close().await;
                Err(error)
            }
        };
        client_close.close().await;
        drain?;
    } else {
        let _ = connection.close().await;
        client_close.close().await;
    }
    result
}
