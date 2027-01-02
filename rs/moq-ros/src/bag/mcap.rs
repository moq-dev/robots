//! Sort track-at-a-time input without keeping a full payload per track or run.
use crate::{VIDEO_MSG, VIDEO_REFS, VIDEO_TYPE};
use anyhow::{Context, Result, ensure};
mod writer;
use moq_ros_rattle::CompiledSchema;
use moq_ros_rattle::ros_mcap as wire;
use std::{
    collections::BTreeMap,
    fs::File,
    io::{BufReader, Read, Seek, Write},
    ops::Range,
    path::{Path, PathBuf},
};
use tempfile::{NamedTempFile, tempfile_in};

pub struct Export {
    samples: Sort,
    file: NamedTempFile,
    writer: writer::Writer,
    sequences: BTreeMap<u16, u32>,
    video: CompiledSchema,
}

impl std::fmt::Debug for Export {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Export")
            .field("channels", &self.sequences.len())
            .field("runs", &self.samples.runs.count)
            .finish_non_exhaustive()
    }
}

impl Export {
    pub fn new(directory: &Path, scratch: &Path, zstd: bool) -> Result<Self> {
        let file = NamedTempFile::new_in(directory)?;
        let writer = writer::Writer::new(file.reopen()?, scratch, zstd)?;
        Ok(Self {
            samples: Sort::new(scratch)?,
            file,
            writer,
            sequences: BTreeMap::new(),
            video: CompiledSchema::new(VIDEO_TYPE, VIDEO_MSG, VIDEO_REFS)?,
        })
    }

    /// Register a pre-rendered `ros2msg` schema directly (e.g. from Rattle's
    /// verified `ros2msg_from_type_description`).
    pub(super) fn ros_schema(&mut self, name: &str, definition: &str) -> Result<u16> {
        self.writer.schema(name, definition)
    }

    /// Emit the complete ROS message definition for an internal `.msg` source.
    pub fn ros(&mut self, name: &str, root: &str, refs: &str) -> Result<u16> {
        let mut definition = root.replace("/msg/", "/");
        for reference in refs.split("\n===\n").filter(|s| !s.is_empty()) {
            let (ty, body) = reference
                .split_once('\n')
                .context("missing ROS definition")?;
            definition.push_str(&format!(
                "\n{}\nMSG: {}\n{}",
                "=".repeat(80),
                ty,
                body.replace("/msg/", "/")
            ));
        }
        self.writer.schema(name, &definition)
    }

    pub fn channel(&mut self, topic: &str, schema: u16) -> Result<u16> {
        self.writer.channel(topic, schema)
    }

    pub fn lease(&mut self) -> Result<u16> {
        self.writer.channel("/moq/lease", 0)
    }

    pub fn camera(&mut self, topic: &str) -> Result<u16> {
        let schema = self.ros(VIDEO_TYPE, VIDEO_MSG, VIDEO_REFS)?;
        self.channel(topic, schema)
    }

    pub fn video(
        &mut self,
        channel: u16,
        ns: u64,
        frame_id: &str,
        format: &str,
        payload: &[u8],
    ) -> Result<()> {
        let metadata = serde_json::json!({
            "timestamp": {"sec": i32::try_from(ns / 1_000_000_000)?, "nanosec": ns % 1_000_000_000},
            "frame_id": frame_id, "format": format,
            "data": {"offset": 0, "length": payload.len()}
        });
        let bytes = self
            .video
            .encode_with_blobs(&metadata.to_string(), payload)?;
        self.message(channel, ns, &bytes)
    }

    pub fn message(&mut self, channel: u16, ns: u64, payload: &[u8]) -> Result<()> {
        let seq = self.sequences.entry(channel).or_default();
        *seq = seq
            .checked_add(1)
            .context("MCAP channel sequence overflow")?;
        self.samples.push((ns, channel, *seq), payload)
    }

    /// Only publish a complete file. Never overwrite an existing incident.
    pub fn finish(mut self, output: &Path) -> Result<()> {
        self.samples
            .finish(|key, payload| self.writer.message(key, payload))?;
        self.writer.finish(&self.sequences)?;
        self.file.as_file().sync_all()?;
        self.file.persist_noclobber(output)?;
        Ok(())
    }
}

type Key = (u64, u16, u32);
type Sample = (Key, Range<usize>);

fn sort_key((log_time, channel_id, sequence): Key) -> wire::Key {
    wire::Key {
        log_time,
        channel_id,
        sequence,
    }
}

// Use the merge coordinator’s ordering for in-memory runs too.
#[derive(Clone, Copy, Eq, PartialEq)]
struct Head(Key);

impl Ord for Head {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        if self == other {
            std::cmp::Ordering::Equal
        } else if wire::ordered(sort_key(self.0), sort_key(other.0)) {
            std::cmp::Ordering::Less
        } else {
            std::cmp::Ordering::Greater
        }
    }
}

impl PartialOrd for Head {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

// Split half a bulk frame equally between payload and sortable offsets.
// Neither a stream of tiny messages nor a single point cloud grows the arenas.
const ARENA: usize = crate::media::MAX_MEDIA_BYTES / 4;
const SAMPLES: usize = ARENA / size_of::<Sample>();
const SCRATCH_WRITE_BUF: usize = 512 * 1024;
const SCRATCH_READ_BUDGET: usize = 1024 * 1024;
const SCRATCH_READ_MAX: usize = 512 * 1024;
const SCRATCH_HEADER_BYTES: usize = 18;

struct Sort {
    data: Vec<u8>,
    index: Vec<Sample>,
    directory: PathBuf,
    runs: Runs,
    largest: usize,
}

impl Sort {
    fn new(scratch: &Path) -> Result<Self> {
        let mut data = Vec::new();
        data.try_reserve_exact(ARENA)?;
        let mut index = Vec::new();
        index.try_reserve_exact(SAMPLES)?;
        Ok(Self {
            data,
            index,
            directory: scratch.to_owned(),
            runs: Runs::new(scratch)?,
            largest: 0,
        })
    }

    fn push(&mut self, key: Key, payload: &[u8]) -> Result<()> {
        ensure!(
            payload.len() <= crate::media::MAX_MEDIA_BYTES,
            "oversized scratch record"
        );
        self.largest = self.largest.max(payload.len());
        match wire::run(
            self.data.len() as u64,
            self.index.len() as u64,
            payload.len() as u64,
            ARENA as u64,
            SAMPLES as u64,
        ) {
            wire::Run::Direct => {
                // Already assembled by the reader. Spill directly without a second copy.
                let mut run = self.runs.append(&self.directory, 1)?;
                write_sample(&mut run, key, payload)?;
                run.flush()?;
                return Ok(());
            }
            wire::Run::Spill => self.spill()?,
            wire::Run::Append => (),
        }
        let offset = self.data.len();
        self.data.extend_from_slice(payload);
        self.index.push((key, offset..self.data.len()));
        Ok(())
    }

    fn sorted(
        data: &mut Vec<u8>,
        index: &mut Vec<Sample>,
        mut emit: impl FnMut(Key, &[u8]) -> Result<()>,
    ) -> Result<()> {
        index.sort_unstable_by_key(|(key, _)| Head(*key));
        let mut previous = sort_key((0, 0, 0));
        let mut remaining = index.len() as u64;
        for (key, range) in index.drain(..) {
            remaining = wire::pop(previous, sort_key(key), remaining)?;
            previous = sort_key(key);
            emit(key, &data[range])?;
        }
        data.clear();
        Ok(())
    }

    fn spill(&mut self) -> Result<()> {
        let mut run = self.runs.append(&self.directory, self.index.len() as u64)?;
        Self::sorted(&mut self.data, &mut self.index, |key, payload| {
            write_sample(&mut run, key, payload)
        })?;
        run.flush()
    }

    fn finish(mut self, emit: impl FnMut(Key, &[u8]) -> Result<()>) -> Result<()> {
        if self.runs.count == 0 {
            return Self::sorted(&mut self.data, &mut self.index, emit);
        }
        if !self.index.is_empty() {
            self.spill()?;
        }
        // Drop the offsets before making room for a possible oversized frame.
        drop(self.index);
        self.data.try_reserve_exact(self.largest)?;
        self.data.resize(self.largest, 0);
        loop {
            let total_runs = self.runs.count;
            let mut step = wire::batch(total_runs, total_runs)?;
            let mut readers = self.runs.readers()?;
            if step.emit {
                let sizes = lengths(&mut readers)?;
                return merge(&mut readers, sizes, &mut self.data, emit);
            }
            self.runs = Runs::new(&self.directory)?;
            loop {
                let batch = &mut readers[..step.width];
                let sizes = lengths(batch)?;
                let total = sizes
                    .iter()
                    .try_fold(0u64, |n, &size| n.checked_add(size))
                    .context("scratch run count overflow")?;
                let mut run = self.runs.append(&self.directory, total)?;
                merge(batch, sizes, &mut self.data, |key, payload| {
                    write_sample(&mut run, key, payload)
                })?;
                run.flush()?;
                if step.remaining == 0 {
                    break;
                }
                step = wire::batch(total_runs, step.remaining)?;
            }
        }
    }
}

struct ScratchWriter<'a> {
    file: &'a mut File,
    buf: &'a mut Vec<u8>,
}

impl ScratchWriter<'_> {
    fn write_bytes(&mut self, data: &[u8]) -> Result<()> {
        if data.len() >= SCRATCH_WRITE_BUF {
            self.flush()?;
            self.file.write_all(data)?;
            return Ok(());
        }
        if self.buf.len() + data.len() > SCRATCH_WRITE_BUF {
            self.flush()?;
        }
        self.buf.extend_from_slice(data);
        Ok(())
    }

    fn flush(&mut self) -> Result<()> {
        if !self.buf.is_empty() {
            self.file.write_all(self.buf)?;
            self.buf.clear();
        }
        Ok(())
    }
}

// Distribute runs round-robin across anonymous files. The OS releases the
// scratch space even on SIGKILL. Each pass reads one run per file at a time,
// so neither descriptors nor run metadata grow with recording length.
struct Runs {
    files: Vec<File>,
    count: usize,
    write_buf: Vec<u8>,
}

impl Runs {
    fn new(directory: &Path) -> Result<Self> {
        Ok(Self {
            files: vec![tempfile_in(directory)?],
            count: 0,
            write_buf: Vec::new(),
        })
    }

    fn append(&mut self, directory: &Path, messages: u64) -> Result<ScratchWriter<'_>> {
        let slot = wire::file_slot(self.count);
        if slot == self.files.len() {
            self.files.push(tempfile_in(directory)?);
        }
        self.count += 1;
        if self.write_buf.capacity() < SCRATCH_WRITE_BUF {
            self.write_buf
                .try_reserve_exact(SCRATCH_WRITE_BUF - self.write_buf.capacity())?;
        }
        self.write_buf.clear();
        let mut out = ScratchWriter {
            file: &mut self.files[slot],
            buf: &mut self.write_buf,
        };
        out.write_bytes(&messages.to_le_bytes())?;
        Ok(out)
    }

    fn readers(self) -> Result<Vec<BufReader<File>>> {
        let active = self.files.len().max(1);
        let cap = (SCRATCH_READ_BUDGET / active).min(SCRATCH_READ_MAX);
        self.files
            .into_iter()
            .map(|mut file| {
                file.rewind()?;
                Ok(BufReader::with_capacity(cap, file))
            })
            .collect()
    }
}

fn lengths(readers: &mut [BufReader<File>]) -> Result<Vec<u64>> {
    readers
        .iter_mut()
        .map(|reader| {
            let mut bytes = [0; 8];
            reader.read_exact(&mut bytes)?;
            let count = u64::from_le_bytes(bytes);
            ensure!(count > 0, "empty scratch run");
            Ok(count)
        })
        .collect()
}

fn merge(
    readers: &mut [BufReader<File>],
    sizes: Vec<u64>,
    data: &mut [u8],
    mut emit: impl FnMut(Key, &[u8]) -> Result<()>,
) -> Result<()> {
    let mut heads = Vec::with_capacity(readers.len());
    for (reader, remaining) in readers.iter_mut().zip(sizes) {
        heads.push(header(reader, remaining)?);
    }
    let mut previous = sort_key((0, 0, 0));
    while let Some(step) = wire::next(previous, &mut heads)? {
        previous = step.key;
        let reader = &mut readers[step.slot];
        let payload = data
            .get_mut(..step.size as usize)
            .context("invalid scratch record length")?;
        reader.read_exact(payload)?;
        emit(
            (step.key.log_time, step.key.channel_id, step.key.sequence),
            payload,
        )?;
        if step.refill {
            let head = &mut heads[step.slot];
            *head = header(reader, head.remaining)?;
        }
    }
    Ok(())
}

fn write_sample(
    out: &mut ScratchWriter<'_>,
    (ns, channel, seq): Key,
    payload: &[u8],
) -> Result<()> {
    let mut hdr = [0u8; SCRATCH_HEADER_BYTES];
    hdr[0..8].copy_from_slice(&ns.to_le_bytes());
    hdr[8..10].copy_from_slice(&channel.to_le_bytes());
    hdr[10..14].copy_from_slice(&seq.to_le_bytes());
    hdr[14..18].copy_from_slice(&u32::try_from(payload.len())?.to_le_bytes());
    out.write_bytes(&hdr)?;
    out.write_bytes(payload)
}

fn header(input: &mut impl Read, remaining: u64) -> Result<wire::RunHead> {
    let mut hdr = [0u8; SCRATCH_HEADER_BYTES];
    input.read_exact(&mut hdr)?;
    let ns = u64::from_le_bytes(hdr[0..8].try_into().unwrap());
    let channel = u16::from_le_bytes(hdr[8..10].try_into().unwrap());
    let seq = u32::from_le_bytes(hdr[10..14].try_into().unwrap());
    let size = u32::from_le_bytes(hdr[14..18].try_into().unwrap());
    Ok(wire::RunHead {
        key: sort_key((ns, channel, seq)),
        size,
        remaining,
    })
}

#[cfg(test)]
mod test;
