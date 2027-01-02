use super::*;
use moq_net::{Error, StreamError};
use moq_ros_rattle::CompiledSchema;

fn gap(error: &Error) -> Option<&'static str> {
    match error {
        Error::Stream(StreamError::Evicted | StreamError::Old) => Some("EVICTED"),
        Error::Dropped | Error::Stream(StreamError::NotFound | StreamError::TooFarBehind) => {
            Some("SUBSCRIBE_DROP")
        }
        _ => None,
    }
}

struct Batch {
    samples: Vec<Value>,
    gaps: Vec<Value>,
    remaining: usize,
    total: usize,
    oldest: Option<u64>,
}

impl Batch {
    /// Count a frame, and keep its sample if it fits. A frame too large to
    /// decode has no payload.
    fn push(
        &mut self,
        ts: u64,
        payload: Option<&[u8]>,
        codec: Option<&CompiledSchema>,
    ) -> Result<()> {
        self.total += 1;
        let Some(payload) = payload else {
            return Ok(());
        };
        if self.remaining == 0 {
            return Ok(());
        }
        let data = if let Some(codec) = codec {
            let decoded = match codec.decode(payload) {
                Ok(decoded) => decoded,
                Err(moq_ros_rattle::CdrError::PayloadTooLarge) => return Ok(()),
                Err(e) => return Err(e.into()),
            };
            if decoded.len() > self.remaining {
                return Ok(());
            }
            serde_json::from_str(&decoded)?
        } else {
            json!(moq_ros_rattle::ros_catalog::decode_lease(payload).context("invalid ros/lease")?)
        };
        let sample = json!({"media_ts":ts,"data":data});
        let bytes = sample.to_string().len() + usize::from(!self.samples.is_empty());
        if let Some(left) = self.remaining.checked_sub(bytes) {
            self.remaining = left;
            self.oldest = Some(self.oldest.map_or(ts, |old| old.min(ts)));
            self.samples.push(sample);
        }
        Ok(())
    }
}

impl Robot {
    pub(super) async fn samples(
        &self,
        args: &Value,
        window: &Window,
        lease: bool,
    ) -> Result<(Output, Option<u64>)> {
        let (track, codec, latched) = if lease {
            (self.ros.track("lease")?, None, false)
        } else {
            let doc = cli::read_catalog(&self.ros).await?;
            let t = tools::topic(&doc, text(args, "topic")?)?;
            let ty = doc
                .types
                .iter()
                .find(|v| v.type_name == t.type_name && v.type_hash == t.type_hash)
                .context("topic hash mismatch")?;
            (
                self.ros.track(&crate::topic_track_name(&t.name))?,
                Some(cli::catalog_schema(ty, &ty.definition)?),
                t.qos_profile.contains("transient_local"),
            )
        };
        let history = window.from.is_some();
        let snapshot = latched && !history;
        let max = if snapshot {
            crate::MAX_RETAINED_FRAMES
        } else if history {
            number(args, "max_samples", 64)? as usize
        } else {
            number(args, "count", 1)? as usize
        };
        let bytes = number(
            args,
            "max_bytes",
            if lease { 256 * 1024 } else { 64 * 1024 },
        )? as usize;
        let mut batch = Batch {
            samples: vec![],
            gaps: vec![],
            total: 0,
            remaining: bytes.saturating_sub(2),
            oldest: None,
        };
        let drain = async {
            let mut reader = window.subscribe(&track).await?.ordered();
            // Freeze the edge after starting the ranged request. A live lease
            // group may remain open indefinitely after its only frame.
            let edge = if history {
                track.subscribe(None).await?.largest().await
            } else {
                None
            };
            let mut examined = 0;
            while let Some(item) = reader.next_item().await? {
                let mut group = match item {
                    track::Item::Group(g) => g,
                    track::Item::Gap { error, range, .. } if history => {
                        if let Some(code) = gap(&error) {
                            batch
                                .gaps
                                .push(json!({"code":code,"range":format!("{range:?}")}));
                            ensure!(batch.gaps.len() <= max, "too many gaps");
                            continue;
                        }
                        return Err(error.into());
                    }
                    track::Item::Gap { error, .. } => return Err(error.into()),
                    _ => bail!("unexpected track item"),
                };
                while let Some(mut frame) = group.next_frame().await? {
                    examined += 1;
                    ensure!(
                        examined <= crate::MAX_RETAINED_FRAMES + max,
                        "too many frames"
                    );
                    let ts = micros(frame.timestamp)?;
                    if ts > window.to {
                        return Ok(());
                    }
                    ensure!(
                        frame.size
                            <= if lease {
                                crate::MAX_LIVE_LEASE_BYTES
                            } else {
                                cli::MAX_CDR as u64
                            },
                        "frame too large"
                    );
                    // Count a frame the codec refuses without buffering it.
                    let data = if frame.size <= moq_ros_rattle::MAX_DECODE_BYTES as u64 {
                        Some(frame.read_all().await?)
                    } else {
                        None
                    };
                    if ts >= window.from.unwrap_or(0) {
                        batch.push(ts, data.as_deref(), codec.as_ref())?;
                        if !snapshot && batch.total >= max {
                            return Ok(());
                        }
                        ensure!(batch.total <= max, "oversized latched group");
                    }
                    if edge.is_some_and(|end| {
                        (group.start, group.index() - 1) >= (end.group, end.frame)
                    }) {
                        return Ok(());
                    }
                }
                if snapshot {
                    break;
                }
            }
            Ok::<_, anyhow::Error>(())
        };
        let wait = Duration::from_millis(number(args, "max_wait_ms", 5000)?);
        match tokio::time::timeout(wait, drain).await {
            Ok(Ok(())) => {}
            Ok(Err(e)) if history && e.downcast_ref().and_then(gap).is_some() => batch
                .gaps
                .push(json!({"code":e.downcast_ref().and_then(gap)})),
            Ok(Err(e)) => return Err(e),
            Err(_) if history => batch.gaps.push(json!({"code":"TIMEOUT"})),
            Err(_) if snapshot || batch.total == 0 => bail!("sample timeout"),
            Err(_) => {}
        }
        let returned = batch.samples.len();
        let output = json!({"samples":batch.samples,"gaps":batch.gaps,"total_frames":batch.total,"returned_frames":returned,"omitted_frames":batch.total-returned,"truncated":returned<batch.total});
        // A new writer update restamps the whole retained group, including
        // old payloads. Its publication time cannot prove capture order.
        Ok((output.into(), if snapshot { None } else { batch.oldest }))
    }
}
