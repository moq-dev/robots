//! One transient-local topic. The graph shares a single maximum CDR frame
//! of memory across topics, even without a recorder or a subscriber.
use super::{Bytes, MAX_RETAINED_FRAMES};
use moq_ros_rattle::ros_bridge::{SnapshotBounds, snapshot_add, snapshot_remove, snapshot_replace};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

type Writer = [u8; 16];
const LIMIT: u64 = MAX_RETAINED_FRAMES as u64;
const BYTES: u64 = moq_ros_dds::dds::MAX_RAW_CDR_BYTES as u64;

pub(super) struct Retained {
    writers: BTreeMap<Writer, VecDeque<(i64, Bytes)>>,
    bounds: SnapshotBounds,
}

impl Retained {
    pub fn new() -> Self {
        Self {
            writers: BTreeMap::new(),
            bounds: SnapshotBounds {
                writers: 0,
                frames: 0,
                bytes: 0,
            },
        }
    }

    pub fn samples(&self) -> impl Iterator<Item = &Bytes> {
        self.writers.values().flatten().map(|(_, bytes)| bytes)
    }

    pub fn contains(&self, writer: &Writer, sequence: i64) -> bool {
        self.writers
            .get(writer)
            .is_some_and(|q| q.binary_search_by_key(&sequence, |s| s.0).is_ok())
    }

    pub fn prune(&mut self, live: &BTreeSet<Writer>, graph_bytes: &mut u64) {
        self.writers.retain(|id, samples| {
            if live.contains(id) {
                return true;
            }
            let bytes = samples.iter().map(|(_, b)| b.len() as u64).sum();
            let removed = snapshot_remove(self.bounds, samples.len() as u64, bytes);
            if removed.accepted
                && *graph_bytes <= BYTES
                && let Some(other) = graph_bytes.checked_sub(self.bounds.bytes)
            {
                self.bounds = removed.snapshot;
                *graph_bytes = other + removed.snapshot.bytes;
            } else {
                // Still evict departed writers. A corrupt total must never free
                // capacity anywhere on this graph, even on a later prune.
                *graph_bytes = u64::MAX;
                eprintln!("inconsistent retained history accounting");
            }
            false
        });
    }

    /// Plan before committing. A late history reply may only evict older
    /// sequences of its own writer. Never sacrifice another writer's last
    /// value to fit a replacement or discard a good group on rejection.
    pub fn insert(
        &mut self,
        graph_bytes: &mut u64,
        writer: Writer,
        depth: usize,
        sequence: i64,
        payload: Bytes,
        prepare: impl FnOnce(u64) -> Result<(), super::CliError>,
    ) -> Result<bool, super::CliError> {
        let size = payload.len() as u64;
        let invalid =
            || super::CliError::Session("inconsistent retained history accounting".into());
        let other = graph_bytes
            .checked_sub(self.bounds.bytes)
            .ok_or_else(invalid)?;
        let available = BYTES.checked_sub(other).ok_or_else(invalid)?;
        if self.bounds.bytes > available {
            return Err(invalid());
        }
        let full = || super::CliError::Session("transient history full".into());
        let mut drop_count = 0;
        let next = if let Some(samples) = self.writers.get(&writer) {
            let old_frames = samples.len() as u64;
            let old_bytes = samples.iter().map(|(_, b)| b.len() as u64).sum::<u64>();
            let mut bytes = old_bytes + size;
            loop {
                let result = snapshot_replace(
                    self.bounds,
                    old_frames,
                    old_bytes,
                    old_frames + 1 - drop_count as u64,
                    bytes,
                    depth as u64,
                    LIMIT,
                    LIMIT,
                    available,
                );
                if result.accepted {
                    break result.snapshot;
                }
                let (sn, old) = samples.get(drop_count).ok_or_else(full)?;
                if *sn >= sequence {
                    return Ok(false);
                }
                drop_count += 1;
                bytes -= old.len() as u64;
            }
        } else {
            let result = snapshot_add(self.bounds, 1, size, depth as u64, LIMIT, LIMIT, available);
            if !result.accepted {
                return Err(full());
            }
            result.snapshot
        };
        prepare(next.bytes)?;
        let samples = self.writers.entry(writer).or_default();
        samples.drain(..drop_count);
        let pos = samples.partition_point(|(sn, _)| *sn < sequence);
        samples.insert(pos, (sequence, payload));
        *graph_bytes = other + next.bytes;
        self.bounds = next;
        Ok(true)
    }
}

#[cfg(test)]
mod test;
