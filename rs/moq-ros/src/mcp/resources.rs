//! Subscriptions watch for invalidation only. Decoding and camera capture for
//! resource reads go through exactly the same bounded paths as tool calls.
mod camera;
mod sample;
#[cfg(test)]
mod test;
use super::*;
pub(super) use camera::subscribe_camera;
use tools::{Output, number, text};

fn escape(value: &str) -> String {
    ros_bridge::escape_topic(value.as_bytes())
}
fn unescape(value: &str) -> Result<String> {
    let decoded = ros_bridge::unescape_topic(value.as_bytes());
    ensure!(
        !decoded.is_empty() && escape(&decoded) == value,
        "invalid resource segment"
    );
    Ok(decoded)
}

/// A subscription's place in its session and in the server.
type Slot = Arc<[tokio::sync::OwnedSemaphorePermit; 2]>;

pub(super) struct Watch {
    task: tokio::task::JoinHandle<()>,
    slot: Slot,
}
impl Drop for Watch {
    fn drop(&mut self) {
        self.task.abort()
    }
}

impl Session {
    pub(super) async fn resource(&self, method: &str, params: &Value) -> Result<Value> {
        if method == "resources/templates/list" {
            return Ok(json!({"resourceTemplates":[
                {"uriTemplate":"ros://{robot}/topic/{topic}","name":"Topic sample"},
                {"uriTemplate":"ros://{robot}/cam/{name}","name":"Camera snapshot"}
            ]}));
        }
        if method == "resources/list" {
            let mut resources = vec![];
            let mut budget = MAX_CATALOG_BYTES;
            for robot in self.bridge.graph().await? {
                let id = escape(&robot);
                ensure!(!id.is_empty(), "robot name too long");
                for kind in ["catalog", "lease"] {
                    let entry = json!({"name":format!("{robot} {kind}"),"_meta":{"untrusted":true},"uri":format!("ros://{id}/{kind}"),"mimeType":"application/json"});
                    budget = budget
                        .checked_sub(entry.to_string().len())
                        .context("resource listing too large")?;
                    resources.push(entry);
                }
            }
            return Ok(json!({"resources":resources}));
        }
        let uri = text(params, "uri")?;
        ensure!(uri.len() <= 2 * 4096 + 32, "URI too long");
        if method == "resources/unsubscribe" {
            self.resources.lock().remove(uri);
            return Ok(json!({}));
        }
        let (robot, resource) = uri
            .strip_prefix("ros://")
            .and_then(|s| s.split_once('/'))
            .context("invalid ros URI")?;
        let robot = unescape(robot)?;
        ensure!(self.bridge.options.fleet || robot == "robot", "wrong robot");
        let prefix = self.bridge.prefix(&json!({"robot":robot}))?;
        let (tool, args) = match resource.split_once('/') {
            None if resource == "catalog" => ("topic_list", json!({})),
            None if resource == "lease" => ("lease_status", json!({})),
            Some(("topic", t)) => ("topic_sample", json!({"topic":unescape(t)?})),
            Some(("cam", c)) => ("camera_snapshot", json!({"camera":unescape(c)?})),
            _ => bail!("unknown resource"),
        };
        if method == "resources/read" {
            let robot = self.bridge.robot(prefix).await?;
            let mut output = robot.read(tool, &args).await?;
            output.data["untrusted"] = json!(true);
            let mut contents = vec![
                json!({"uri":uri,"mimeType":"application/json","text":output.data.to_string()}),
            ];
            for image in output.images {
                contents.push(json!({"uri":uri,"mimeType":image["mimeType"],"blob":image["data"]}));
            }
            return Ok(json!({"contents":contents}));
        }
        // Subscribing again restarts a watch whose track ended, in the slot it has.
        let held = {
            let mut resources = self.resources.lock();
            resources.retain(|_, watch| !watch.task.is_finished());
            resources.get(uri).map(|watch| watch.slot.clone())
        };
        let slot = match held {
            Some(slot) => slot,
            None => {
                let session = self.subscriptions.clone().try_acquire_owned();
                let server = self.bridge.subscriptions.clone().try_acquire_owned();
                Arc::new([
                    session.context("session subscription limit")?,
                    server.context("server subscription limit")?,
                ])
            }
        };
        let remote = self
            .bridge
            .remote
            .scope(prefix.as_str(), &moq_net::Prefixes::all())?;
        let mut robots = crate::relay::Robots::new(remote.clone(), self.bridge.monitor.clone());
        let robot = move |ros| Robot {
            ros,
            remote: remote.clone(),
            prefix: prefix.clone(),
        };
        let first = robots.current().await?.context("robot offline")?;
        let initial = robot(first).subscribe(tool, &args, false).await?;
        let event = json!({"jsonrpc":"2.0","method":"notifications/resources/updated","params":{"uri":uri}});
        let events = self.events.clone();
        let mut resources = self.resources.lock();
        ensure!(!self.closed.is_cancelled(), "session closed");
        let task = tokio::spawn(async move {
            // Drain the track while a notification is pending. A single
            // dirty bit coalesces bursts, including while the host is slow.
            let dirty = tokio::sync::Notify::new();
            // A route change interrupts even a pending camera lookup.
            // If a track ends, wait for a new route before subscribing again.
            let drain = async {
                use futures_util::FutureExt;
                let mut current = Some(std::future::ready(Ok(initial)).left_future());
                loop {
                    tokio::select! {
                        biased;
                        next = robots.available() => {
                            match next {
                                Ok(ros) => current = ros.map(|ros| robot(ros).subscribe(tool, &args, true).right_future()),
                                Err(error) => {
                                    eprintln!("MCP resource watch ended: {error}");
                                    return;
                                }
                            }
                        },
                        result = async {
                            let watch = current.take().unwrap().await?;
                            watch.drain(&dirty).await
                        }, if current.is_some() => {
                            if let Err(error) = result {
                                eprintln!("MCP resource interrupted: {error}");
                            }
                        }
                    }
                }
            };
            let send = async {
                loop {
                    dirty.notified().await;
                    if events.send(event.clone()).await.is_err() {
                        return;
                    }
                    tokio::time::sleep(Duration::from_millis(500)).await;
                }
            };
            tokio::select! {
                _=drain=>{},
                _=send=>{}
            }
        });
        resources.insert(uri.to_owned(), Watch { task, slot });
        Ok(json!({}))
    }
}

struct Subscription {
    _robot: Robot,
    reader: track::Ordered,
    generation: Option<(camera::Camera, crate::MediaCatalogs, String)>,
}

async fn subscribe_topic(
    ros: &broadcast::Consumer,
    name: &str,
) -> Result<track::Subscriber, moq_net::Error> {
    // A track handle is lazy. The relay may first report its absence on
    // subscribe. Keep one listing so each retry consumes a fresh Added.
    let mut tracks = ros.tracks()?;
    loop {
        let subscribe = async { ros.track(name)?.subscribe(None).await };
        match subscribe.await {
            Err(moq_net::Error::Stream(moq_net::StreamError::NotFound)) => {
                crate::track_added(&mut tracks, name, broadcast::Kind::Track).await?;
            }
            result => return result,
        }
    }
}

impl Robot {
    // A replacement robot announces before DDS discovery finishes. Only an
    // established watch waits for a missing resource to enter the catalog.
    async fn watch_catalog(
        &self,
        rebind: bool,
        listed: impl Fn(&CatalogDocument) -> bool,
    ) -> Result<CatalogDocument> {
        let mut catalogs = crate::catalog_snapshots(&self.ros)?;
        while let Some(snapshot) = catalogs.next().await? {
            let catalog = crate::decode_remote_catalog(snapshot.value)?;
            if !rebind || listed(&catalog) {
                return Ok(catalog);
            }
        }
        bail!("catalog ended")
    }

    async fn subscribe(self, tool: &str, args: &Value, rebind: bool) -> Result<Subscription> {
        let (subscriber, generation) = match tool {
            "topic_sample" => {
                let name = text(args, "topic")?;
                let catalog = self
                    .watch_catalog(rebind, |doc| tools::topic(doc, name).is_ok())
                    .await?;
                let topic = tools::topic(&catalog, name)?;
                let track_name = crate::topic_track_name(&topic.name);
                (subscribe_topic(&self.ros, &track_name).await?, None)
            }
            "camera_snapshot" => {
                let name = text(args, "camera")?;
                let catalog = self
                    .watch_catalog(rebind, |doc| doc.cameras.iter().any(|c| c.name == name))
                    .await?;
                let camera = self.open_camera(&catalog, name, false).await?;
                let selection =
                    crate::open_camera_catalog(&camera.broadcast, &camera.source, None).await?;
                let (selected, catalogs, subscriber) =
                    subscribe_camera(&camera.broadcast, &camera.source, selection, None).await?;
                (subscriber, Some((camera, catalogs, selected.name)))
            }
            "topic_list" => (self.ros.track("catalog")?.subscribe(None).await?, None),
            "lease_status" => (self.ros.track("lease")?.subscribe(None).await?, None),
            _ => bail!("unknown resource"),
        };

        Ok(Subscription {
            _robot: self,
            reader: subscriber.ordered(),
            generation,
        })
    }
}

impl Subscription {
    async fn drain(self, dirty: &tokio::sync::Notify) -> Result<()> {
        let Self {
            _robot,
            mut reader,
            mut generation,
        } = self;
        loop {
            while let Some(mut group) = reader.next_group().await? {
                while let Some(mut frame) = group.next_frame().await? {
                    ensure!(frame.size <= cli::MAX_CDR as u64, "oversized frame");
                    while frame.read_chunk().await?.is_some() {}
                    dirty.notify_one();
                }
            }
            let Some((camera, catalogs, last)) = generation.take() else {
                break;
            };
            let selection =
                crate::next_camera_catalog(catalogs, &camera.source, None, Some(&last)).await?;
            if selection.is_none() {
                break;
            }
            let (next, catalogs, subscriber) =
                subscribe_camera(&camera.broadcast, &camera.source, selection, None).await?;
            reader = subscriber.ordered();
            generation = Some((camera, catalogs, next.name));
        }
        Ok(())
    }
}

pub(super) fn micros(timestamp: moq_net::Timestamp) -> Result<u64> {
    Ok(timestamp.convert(moq_net::Timescale::MICRO)?.value())
}

struct Window {
    from: Option<u64>,
    to: u64,
}
impl Window {
    fn new(args: &Value) -> Result<Self> {
        let from = args
            .get("from")
            .map(|_| number(args, "from", 0))
            .transpose()?;
        let to = number(args, "to", u64::MAX)?;
        ensure!(from.is_none_or(|f| f <= to), "inverted time range");
        Ok(Self { from, to })
    }
    async fn subscribe(&self, t: &track::Consumer) -> Result<track::Subscriber> {
        let Some(from) = self.from else {
            return Ok(t.subscribe(crate::command_subscription()).await?);
        };
        let scale = t.info().await?.timescale.context("untimed track")?;
        let ticks =
            |v| -> Result<u64> { Ok(moq_net::Timestamp::from_micros(v)?.convert(scale)?.value()) };
        let mut range = track::Range::from(track::Start::Time(ticks(from)?))
            .with_order(track::Order::Ascending);
        if self.to != u64::MAX {
            range = range.with_end(ticks(self.to)?)
        }
        Ok(
            t.subscribe(track::Subscription::default().with_ranges([range]))
                .await?,
        )
    }
}

impl Robot {
    pub(super) async fn read(&self, tool: &str, args: &Value) -> Result<Output> {
        let window = Window::new(args)?;
        let history = window.from.is_some();
        // Acquire the observed epoch before even looking up the data track.
        let before = if history {
            None
        } else {
            Some(self.lease().await?)
        };
        let (mut output, oldest) = match tool {
            "lease_status" if !history => {
                let lease = before.as_ref().context("missing lease")?;
                let mut data = json!(lease);
                data["lease"] = json!(lease);
                (Output::from(data), Some(u64::MAX))
            }
            "topic_list" => {
                let sample = crate::catalog_snapshots(&self.ros)?
                    .next()
                    .await?
                    .context("catalog ended")?;
                let mut doc = crate::decode_remote_catalog(sample.value)?;
                doc.types.clear();
                let mut data = json!(doc);
                data.as_object_mut().context("catalog")?.remove("types");
                data["media_ts"] = json!(micros(sample.at)?);
                (Output::from(data), Some(micros(sample.at)?))
            }
            "topic_sample" | "topic_history" | "lease_status" => {
                self.samples(args, &window, tool == "lease_status").await?
            }
            "camera_snapshot" => {
                self.pictures(args, &window, before.as_ref().is_some_and(|l| self.live(l)))
                    .await?
            }
            _ => bail!("unknown read tool"),
        };
        if let Some(before) = before {
            self.observe(&mut output.data, &before, oldest).await?
        } else {
            fence::historical(&mut output.data)
        }
        Ok(output)
    }
}
