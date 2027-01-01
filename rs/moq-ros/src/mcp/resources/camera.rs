use super::*;
use base64::Engine;
use moq_mux::container::Container;
use moq_video::decode::Decoder;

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
) -> Result<(crate::CameraTrack, crate::MediaCatalogs, track::Subscriber)> {
    loop {
        let (selected, catalogs) = selection.context("camera ended")?;
        let subscribed = async { broadcast.track(&selected.name)?.subscribe(None).await };
        match subscribed.await {
            Err(error) if crate::clean_media_route_error(&error) => {
                let last = Some(selected.name.as_str());
                selection = crate::next_camera_catalog(catalogs, source, None, last).await?;
            }
            subscriber => return Ok((selected, catalogs, subscriber?)),
        }
    }
}

impl Robot {
    pub(super) async fn camera(&self, name: &str, live: bool) -> Result<Camera> {
        let catalog = cli::read_catalog(&self.ros).await?;
        let camera = catalog
            .cameras
            .iter()
            .find(|c| c.name == name)
            .context("unknown camera")?;
        ensure!(
            camera.track == crate::media_route_path(name)?,
            "camera path mismatch"
        );
        let broadcast = self
            .remote
            .request(
                camera.track.clone(),
                if live {
                    self.ros.info().identity.clone()
                } else {
                    None
                },
            )
            .await?;
        // A late camera viewer can trigger a fresh encode of a retained
        // DDS image. Its new presentation timestamp is not a capture time.
        let retained = camera.source_kind.as_deref() != Some("device")
            && camera
                .source
                .as_deref()
                .and_then(|topic| tools::topic(&catalog, topic).ok())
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
        let (tracks, _live) = if window.from.is_some() {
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
            let selection = crate::open_camera_catalog(&broadcast, &source, None).await?;
            let (selected, catalogs, subscriber) =
                subscribe_camera(&broadcast, &source, selection).await?;
            (vec![(0, selected)], Some((catalogs, subscriber)))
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
        let permit = DECODERS.try_acquire()?;
        let cancel = CancellationToken::new();
        let _cancel = cancel.clone().drop_guard();
        let window = Window {
            from: window.from,
            to: window.to,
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
                budget: rpc::MAX_RPC_FRAME_BYTES,
                max,
            };
            let read = async {
                let mut examined = 0;
                for (index, (start_ns, selected)) in tracks.iter().enumerate() {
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
                    let mut reader = range.subscribe(&track).await?.ordered();
                    let edge = if live && range.from.is_some() {
                        track.subscribe(None).await?.largest().await
                    } else {
                        None
                    };
                    let wire = moq_mux::catalog::hang::Wire::try_from(&selected.config)?;
                    let mut decoder = Decoder::new(&selected.config, &Default::default())?;
                    // Decode the enclosing GOP from frame zero, even if only a
                    // later picture is in range. Keep the edge in wire positions.
                    'groups: while let Some(item) = reader.next_item().await? {
                        let mut group = match item {
                            track::Item::Group(g) => g,
                            track::Item::Gap { error, .. } => bail!("SUBSCRIBE_DROP: {error}"),
                            _ => bail!("unexpected video item"),
                        };
                        while let Some(mut input) = group.next_frame().await? {
                            examined += 1;
                            ensure!(
                                examined <= crate::MAX_RETAINED_FRAMES,
                                "too many video frames"
                            );
                            ensure!(input.size <= cli::MAX_CDR as u64, "oversized video frame");
                            let packet = moq_net::frame::Frame::new(
                                input.timestamp,
                                input.read_all().await?,
                            );
                            for frame in wire.decode(packet)? {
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
                    decoder.flush()?;
                    if strip.receive(&mut decoder, &range)? {
                        break;
                    }
                }
                Ok::<_, anyhow::Error>(())
            };
            handle.block_on(async {
                tokio::select! {
                    _ = cancel.cancelled() => bail!("capture canceled"),
                    result = tokio::time::timeout(crate::MAX_DDS_RPC_WAIT,read) => result??,
                }
                Ok::<_, anyhow::Error>(())
            })?;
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

struct Strip {
    frames: Vec<Value>,
    images: Vec<Value>,
    oldest: Option<u64>,
    width: u32,
    png: bool,
    budget: usize,
    max: usize,
}

impl Strip {
    fn receive(&mut self, decoder: &mut Decoder, window: &Window) -> Result<bool> {
        while let Some(frame) = decoder.receive()? {
            let ts = micros(frame.timestamp)?;
            if ts > window.to || ts < window.from.unwrap_or(0) {
                continue;
            }
            ensure!(
                frame.size().pixels() <= cli::MAX_CDR as u64 / 4,
                "decoded image too large"
            );
            let rgba = frame.surface.to_rgba(&Default::default())?;
            let bitmap = image::RgbaImage::from_raw(rgba.width(), rgba.height(), rgba.into_data())
                .context("invalid image")?;
            let mut image = image::DynamicImage::ImageRgba8(bitmap);
            if image.width() > self.width || image.height() > 1920 {
                image = image.resize(self.width, 1920, image::imageops::FilterType::Triangle);
            }
            let format = if self.png {
                image::ImageFormat::Png
            } else {
                image::ImageFormat::Jpeg
            };
            let mut out = std::io::Cursor::new(Vec::new());
            image.write_to(&mut out, format)?;
            let bytes = out.into_inner();
            self.budget = self
                .budget
                .checked_sub(bytes.len())
                .context("snapshot byte limit")?;
            let data = base64::engine::general_purpose::STANDARD.encode(bytes);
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
        Ok(false)
    }
}
