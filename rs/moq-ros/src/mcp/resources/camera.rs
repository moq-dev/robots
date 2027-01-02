use super::*;
use base64::Engine;
use moq_mux::container::Container;
use moq_video::decode::Decoder;
use tokio::time::Instant;

// up encodes at 30 fps with moq-video's default two-second join interval.
// Allow one GOP of preroll plus the tool's entire eight-image strip.
const MAX_FRAMES: usize = 30 * 2 + 8;

fn dimensions(width: u32, height: u32) -> Result<()> {
    // One RGBA surface must fit in the bridge's 64 MiB raw image budget.
    ensure!(
        width > 0 && height > 0 && u64::from(width) * u64::from(height) <= cli::MAX_CDR as u64 / 4,
        "invalid or oversized image dimensions"
    );
    Ok(())
}

struct Capture {
    cancel: CancellationToken,
    deadline: Instant,
}

impl Capture {
    fn check(&self) -> Result<()> {
        ensure!(!self.cancel.is_cancelled(), "capture canceled");
        ensure!(Instant::now() < self.deadline, "capture timed out");
        Ok(())
    }

    fn encode(
        &self,
        image: &image::DynamicImage,
        format: image::ImageFormat,
        budget: &mut usize,
    ) -> Result<String> {
        // Padded base64 consumes four bytes per three input bytes.
        let mut out = Bounded {
            bytes: Default::default(),
            limit: *budget as u64 / 4 * 3,
            full: false,
        };
        let written = image.write_to(&mut out, format);
        self.check()?;
        ensure!(!out.full, "snapshot limit exceeded");
        written?;
        let data = base64::engine::general_purpose::STANDARD.encode(out.bytes.into_inner());
        charge(budget, data.len())?;
        Ok(data)
    }
}

/// A buffer that grows up to `limit`. PNG writes its last chunk in Drop and
/// swallows the error, so `full` records a refused write.
struct Bounded {
    bytes: std::io::Cursor<Vec<u8>>,
    limit: u64,
    full: bool,
}

impl std::io::Write for Bounded {
    fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
        if self.bytes.position().saturating_add(data.len() as u64) > self.limit {
            self.full = true;
            return Err(std::io::ErrorKind::FileTooLarge.into());
        }
        self.bytes.write(data)
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl std::io::Seek for Bounded {
    fn seek(&mut self, to: std::io::SeekFrom) -> std::io::Result<u64> {
        self.bytes.seek(to)
    }
}

fn charge(remaining: &mut usize, amount: usize) -> Result<()> {
    *remaining = remaining
        .checked_sub(amount)
        .context("snapshot limit exceeded")?;
    Ok(())
}

pub(super) struct Camera {
    pub broadcast: broadcast::Consumer,
    pub source: moq_ros_dds::CatalogCamera,
    retained: bool,
}

/// Subscribe to the live track of a camera `selection`. A relay can first list
/// one that `up` already retired, which the catalog then replaces.
pub(in crate::mcp) async fn subscribe_camera(
    broadcast: &broadcast::Consumer,
    source: &moq_ros_dds::CatalogCamera,
    mut selection: Option<(crate::CameraTrack, crate::MediaCatalogs)>,
    range: impl Into<Option<track::Subscription>> + Clone,
) -> Result<(crate::CameraTrack, crate::MediaCatalogs, track::Subscriber)> {
    loop {
        let (selected, catalogs) = selection.context("camera ended")?;
        let range = range.clone();
        let subscribed = async { broadcast.track(&selected.name)?.subscribe(range).await };
        match subscribed.await {
            Err(error) if crate::clean_media_route_error(&error) => {
                let last = Some(selected.name.as_str());
                selection = crate::next_camera_catalog(catalogs, source, None, last).await?;
            }
            subscriber => return Ok((selected, catalogs, subscriber?)),
        }
    }
}

/// Subscribe to the next picture of a camera, and keep it if a newer one comes.
async fn live_track(
    broadcast: &broadcast::Consumer,
    source: &moq_ros_dds::CatalogCamera,
) -> Result<(crate::CameraTrack, track::Subscriber)> {
    let selection = crate::open_camera_catalog(broadcast, source, None).await?;
    let range = crate::command_subscription();
    let (selected, _, subscriber) = subscribe_camera(broadcast, source, selection, range).await?;
    Ok((selected, subscriber))
}

impl Robot {
    pub(super) async fn camera(&self, name: &str, live: bool) -> Result<Camera> {
        let catalog = cli::read_catalog(&self.ros).await?;
        self.open_camera(&catalog, name, live).await
    }

    pub(super) async fn open_camera(
        &self,
        catalog: &CatalogDocument,
        name: &str,
        live: bool,
    ) -> Result<Camera> {
        let camera = catalog
            .cameras
            .iter()
            .find(|c| c.name == name)
            .context("unknown camera")?;
        ensure!(
            camera.track == crate::media_route_path(name)?,
            "camera path mismatch"
        );
        let identity = if live {
            self.ros.info().identity.clone()
        } else {
            None
        };
        let broadcast = match self
            .remote
            .request(camera.track.clone(), identity.clone())
            .await
        {
            Ok(broadcast) => broadcast,
            Err(error) if crate::clean_media_route_error(&error) => {
                // Catalog and camera route announcements are independent.
                // Following resolves the broadcast when the camera returns.
                let mut following = self.remote.follow(camera.track.clone(), identity)?;
                following.available().await?.context("camera route ended")?
            }
            Err(error) => return Err(error.into()),
        };
        // A late camera viewer can trigger a fresh encode of a retained
        // DDS image. Its new presentation timestamp is not a capture time.
        let retained = camera.source_kind.as_deref() != Some("device")
            && camera
                .source
                .as_deref()
                .and_then(|topic| tools::topic(catalog, topic).ok())
                .is_none_or(|topic| topic.qos_profile.contains("transient_local"));
        Ok(Camera {
            broadcast,
            source: camera.clone(),
            retained,
        })
    }

    pub(super) async fn pictures(
        &self,
        args: &Value,
        window: &Window,
        live: bool,
    ) -> Result<(Output, Option<u64>)> {
        let live = if window.from.is_some() {
            self.live(&self.lease().await?)
        } else {
            live
        };
        let Camera {
            broadcast,
            source,
            retained,
        } = self.camera(text(args, "camera")?, live).await?;
        let (tracks, mut opened) = if window.from.is_some() {
            (
                if live {
                    let edge = broadcast
                        .track(moq_mux::catalog::hang::Catalog::DEFAULT_NAME)?
                        .subscribe(None)
                        .await?
                        .largest()
                        .await
                        .context("empty catalog")?;
                    crate::bag::scan_camera_catalog(&broadcast, &source, None, Some(edge)).await?
                } else {
                    crate::bag::camera_tracks(&broadcast, &source, None).await?
                },
                None,
            )
        } else {
            let (selected, subscriber) = live_track(&broadcast, &source).await?;
            (vec![(0, selected)], Some(subscriber))
        };
        let max = if window.from.is_none() {
            1
        } else {
            number(args, "max_frames", 1)? as usize
        };
        let width = number(args, "max_width", 1024)? as u32;
        let png = args["format"] == "png";
        // Native decoders are thread-affine. A dropped request must also
        // interrupt a worker waiting for its next frame.
        static DECODERS: Semaphore = Semaphore::const_new(2);
        let permit = DECODERS
            .try_acquire()
            .context("camera decoders are busy, try again")?;
        let cancel = CancellationToken::new();
        let _cancel = cancel.clone().drop_guard();
        let window = Window {
            from: window.from,
            to: window.to,
        };
        let capture = Capture {
            cancel,
            deadline: Instant::now() + crate::MAX_DDS_RPC_WAIT,
        };
        let handle = tokio::runtime::Handle::current();
        tokio::task::spawn_blocking(move || {
            let _permit = permit;

            let mut strip = Strip {
                frames: vec![],
                images: vec![],
                oldest: None,
                width,
                png,
                capture: &capture,
                outputs: MAX_FRAMES,
                budget: rpc::MAX_RPC_FRAME_BYTES,
                max,
            };
            let read = async {
                // Bound both the wire objects and access units (a container
                // can carry several), and admit at most one CDR budget in total.
                let mut packets = MAX_FRAMES;
                let mut inputs = MAX_FRAMES;
                let mut bytes = cli::MAX_CDR;
                for (index, (start_ns, selected)) in tracks.iter().enumerate() {
                    capture.check()?;
                    let from = window.from.unwrap_or(0);
                    let next = tracks.get(index + 1).map(|(start, _)| start / 1000);
                    if next.is_some_and(|end| end <= from) || start_ns / 1000 > window.to {
                        continue;
                    }
                    let range = Window {
                        from: window.from.map(|t| t.max(start_ns / 1000)),
                        to: next.map_or(window.to, |end| window.to.min(end.saturating_sub(1))),
                    };
                    let track = broadcast.track(&selected.name)?;
                    // A live snapshot reads the subscription that found its track.
                    let mut reader = match opened.take() {
                        Some(subscriber) => subscriber,
                        None => range.subscribe(&track).await?,
                    }
                    .ordered();
                    let edge = if live && range.from.is_some() {
                        track.subscribe(None).await?.largest().await
                    } else {
                        None
                    };
                    dimensions(
                        selected.config.coded_width.unwrap_or(0),
                        selected.config.coded_height.unwrap_or(0),
                    )?;
                    let wire = moq_mux::catalog::hang::Wire::try_from(&selected.config)?;
                    let mut decoder = Decoder::new(&selected.config, &Default::default())?;
                    // Decode the enclosing GOP from frame zero, even if only a
                    // later picture is in range. Keep the edge in wire positions.
                    'groups: while let Some(item) = reader.next_item().await? {
                        capture.check()?;
                        let mut group = match item {
                            track::Item::Group(g) => g,
                            track::Item::Gap { error, .. } => bail!("SUBSCRIBE_DROP: {error}"),
                            _ => bail!("unexpected video item"),
                        };
                        while let Some(mut input) = group.next_frame().await? {
                            capture.check()?;
                            charge(&mut packets, 1)?;
                            charge(&mut bytes, usize::try_from(input.size)?)?;
                            let packet = moq_net::frame::Frame::new(
                                input.timestamp,
                                input.read_all().await?,
                            );
                            capture.check()?;
                            for frame in wire.decode(packet)? {
                                capture.check()?;
                                charge(&mut inputs, 1)?;
                                if wire.end(&frame).is_some() {
                                    continue;
                                }
                                if micros(frame.timestamp)? > range.to {
                                    break 'groups;
                                }
                                decoder.decode(
                                    &frame.payload,
                                    frame.timestamp,
                                    group.index() == 1 || frame.keyframe,
                                )?;
                                if strip.receive(&mut decoder, &range)? {
                                    return Ok(());
                                }
                                if window.from.is_none() {
                                    break 'groups;
                                }
                            }
                            if edge.is_some_and(|p| {
                                (group.start, group.index() - 1) >= (p.group, p.frame)
                            }) {
                                break 'groups;
                            }
                        }
                    }
                    // B-frame capable decoders may buffer even the last IDR.
                    capture.check()?;
                    decoder.flush()?;
                    if strip.receive(&mut decoder, &range)? {
                        break;
                    }
                }
                Ok::<_, anyhow::Error>(())
            };
            handle.block_on(async {
                tokio::select! {
                    _ = capture.cancel.cancelled() => bail!("capture canceled"),
                    result = tokio::time::timeout_at(capture.deadline,read) => result??,
                }
                Ok::<_, anyhow::Error>(())
            })?;
            capture.check()?;
            ensure!(!strip.images.is_empty(), "no decodable frame in range");
            let data = json!({"frames":strip.frames,"media_ts":strip.oldest});
            Ok((
                Output {
                    data,
                    images: strip.images,
                },
                if retained { None } else { strip.oldest },
            ))
        })
        .await?
    }
}

struct Strip<'a> {
    capture: &'a Capture,
    outputs: usize,
    frames: Vec<Value>,
    images: Vec<Value>,
    oldest: Option<u64>,
    width: u32,
    png: bool,
    budget: usize,
    max: usize,
}

impl Strip<'_> {
    fn receive(&mut self, decoder: &mut Decoder, window: &Window) -> Result<bool> {
        loop {
            self.capture.check()?;
            let Some(frame) = decoder.receive()? else {
                return Ok(false);
            };
            charge(&mut self.outputs, 1)?;
            let size = frame.size();
            dimensions(size.width, size.height)?;
            let ts = micros(frame.timestamp)?;
            if ts > window.to || ts < window.from.unwrap_or(0) {
                continue;
            }
            self.capture.check()?;
            let rgba = frame.surface.to_rgba(&Default::default())?;
            self.capture.check()?;
            let bitmap = image::RgbaImage::from_raw(rgba.width(), rgba.height(), rgba.into_data())
                .context("invalid image")?;
            let mut image = image::DynamicImage::ImageRgba8(bitmap);
            if image.width() > self.width || image.height() > 1920 {
                image = image.resize(self.width, 1920, image::imageops::FilterType::Triangle);
            }
            self.capture.check()?;
            let format = if self.png {
                image::ImageFormat::Png
            } else {
                image::ImageFormat::Jpeg
            };
            let data = self.capture.encode(&image, format, &mut self.budget)?;
            self.images.push(json!({
                "type":"image","data":data,"mimeType":format.to_mime_type(),
                "_meta":{"media_ts":ts,"untrusted":true}
            }));
            self.frames
                .push(json!({"media_ts":ts,"width":image.width(),"height":image.height()}));
            self.oldest = Some(self.oldest.map_or(ts, |old| old.min(ts)));
            if self.images.len() == self.max {
                return Ok(true);
            }
        }
    }
}

#[cfg(test)]
mod test;
