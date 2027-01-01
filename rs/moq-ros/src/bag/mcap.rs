//! Sort track-at-a-time input without keeping a full payload per track or run.
use crate::{VIDEO_MSG, VIDEO_REFS, VIDEO_TYPE};
use anyhow::{Context, Result, ensure};
use mcap::{Compression, WriteOptions, records::MessageHeader};
use moq_ros_rattle::CompiledSchema;
use std::{
    cmp::Reverse,
    collections::{BTreeMap, BinaryHeap},
    fs::File,
    io::{BufReader, BufWriter, Read, Seek, Write},
    ops::Range,
    path::{Path, PathBuf},
};
use tempfile::{NamedTempFile, tempfile_in};

pub(super) struct Export {
    samples: Sort,
    file: NamedTempFile,
    writer: mcap::Writer<BufWriter<File>>,
    sequences: BTreeMap<u16, u32>,
    video: CompiledSchema,
}

impl Export {
    pub(super) fn new(directory: &Path, scratch: &Path, zstd: bool) -> Result<Self> {
        let file = NamedTempFile::new_in(directory)?;
        let writer = WriteOptions::new()
            .compression(zstd.then_some(Compression::Zstd))
            .compression_threads(0)
            .create(BufWriter::new(file.reopen()?))?;
        Ok(Self {
            samples: Sort::new(scratch)?,
            file,
            writer,
            sequences: BTreeMap::new(),
            video: CompiledSchema::new(VIDEO_TYPE, VIDEO_MSG, VIDEO_REFS)?,
        })
    }

    /// The ROS catalog carries normalized type descriptions, including for
    /// IDL sources. Emit the equivalent complete ROS message definition.
    pub(super) fn ros(&mut self, name: &str, root: &str, refs: &str) -> Result<u16> {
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
        Ok(self
            .writer
            .add_schema(name, "ros2msg", definition.as_bytes())?)
    }

    pub(super) fn channel(&mut self, topic: &str, schema: u16) -> Result<u16> {
        Ok(self
            .writer
            .add_channel(schema, topic, "cdr", &BTreeMap::new())?)
    }

    pub(super) fn lease(&mut self) -> Result<u16> {
        Ok(self
            .writer
            .add_channel(0, "/moq/lease", "json", &BTreeMap::new())?)
    }

    pub(super) fn camera(&mut self, topic: &str) -> Result<u16> {
        let schema = self.ros(VIDEO_TYPE, VIDEO_MSG, VIDEO_REFS)?;
        self.channel(topic, schema)
    }

    pub(super) fn video(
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

    pub(super) fn message(&mut self, channel: u16, ns: u64, payload: &[u8]) -> Result<()> {
        let seq = self.sequences.entry(channel).or_default();
        *seq = seq
            .checked_add(1)
            .context("MCAP channel sequence overflow")?;
        self.samples.push((ns, channel, *seq), payload)
    }

    /// Only publish a complete file. Never overwrite an existing incident.
    pub(super) fn finish(mut self, output: &Path) -> Result<()> {
        self.samples.finish(|(ns, channel_id, sequence), payload| {
            self.writer.write_to_known_channel(
                &MessageHeader {
                    channel_id,
                    sequence,
                    log_time: ns,
                    publish_time: ns,
                },
                payload,
            )?;
            Ok(())
        })?;
        let summary = self.writer.finish()?;
        let expected: u64 = self.sequences.values().copied().map(u64::from).sum();
        ensure!(
            summary.stats.is_some_and(|s| s.message_count == expected),
            "incomplete MCAP export"
        );
        self.writer.into_inner().flush()?;
        self.file.as_file().sync_all()?;
        self.file.persist_noclobber(output)?;
        Ok(())
    }
}

type Key = (u64, u16, u32);
type Sample = (Key, Range<usize>);

// Split half a bulk frame equally between payload and sortable offsets.
// Neither a stream of tiny messages nor a single point cloud grows the arenas.
const ARENA: usize = crate::media::MAX_MEDIA_BYTES / 4;
const SAMPLES: usize = ARENA / size_of::<Sample>();
// Merge at most 32 buffered files (one MiB of read-ahead in total).
const FAN_IN: usize = 32;

struct Sort {
    data: Vec<u8>,
    index: Vec<Sample>,
    directory: PathBuf,
    runs: Runs,
    largest: usize,
}

impl Sort {
    fn new(scratch: &Path) -> Result<Self> {
        Ok(Self {
            data: Vec::with_capacity(ARENA),
            index: Vec::with_capacity(SAMPLES),
            directory: scratch.to_owned(),
            runs: Runs::new(scratch)?,
            largest: 0,
        })
    }

    fn push(&mut self, key: Key, payload: &[u8]) -> Result<()> {
        self.largest = self.largest.max(payload.len());
        if payload.len() > ARENA {
            // Already assembled by the reader. Spill directly without a second copy.
            let mut run = self.runs.append(&self.directory, 1)?;
            write_sample(&mut run, key, payload)?;
            run.flush()?;
            return Ok(());
        }
        if self.index.len() == SAMPLES || payload.len() > ARENA - self.data.len() {
            self.spill()?;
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
        index.sort_unstable_by_key(|(key, _)| *key);
        for (key, range) in index.drain(..) {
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
        Ok(run.flush()?)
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
        self.data.reserve_exact(self.largest);
        self.data.resize(self.largest, 0);
        loop {
            let mut count = self.runs.count;
            let mut readers = self.runs.readers()?;
            if count <= FAN_IN {
                let sizes = lengths(&mut readers)?;
                return merge(&mut readers, sizes, &mut self.data, emit);
            }
            self.runs = Runs::new(&self.directory)?;
            while count > 0 {
                let n = count.min(FAN_IN);
                let batch = &mut readers[..n];
                let sizes = lengths(batch)?;
                let mut run = self.runs.append(&self.directory, sizes.iter().sum())?;
                merge(batch, sizes, &mut self.data, |key, payload| {
                    write_sample(&mut run, key, payload)
                })?;
                run.flush()?;
                count -= n;
            }
        }
    }
}

// Distribute runs round-robin across anonymous files. The OS releases the
// scratch space even on SIGKILL. Each pass reads one run per file at a time,
// so neither descriptors nor run metadata grow with recording length.
struct Runs {
    files: Vec<File>,
    count: usize,
}

impl Runs {
    fn new(directory: &Path) -> Result<Self> {
        Ok(Self {
            files: vec![tempfile_in(directory)?],
            count: 0,
        })
    }

    fn append(&mut self, directory: &Path, messages: u64) -> Result<BufWriter<&mut File>> {
        let slot = self.count % FAN_IN;
        if slot == self.files.len() {
            self.files.push(tempfile_in(directory)?);
        }
        self.count += 1;
        let mut out = BufWriter::new(&mut self.files[slot]);
        out.write_all(&messages.to_le_bytes())?;
        Ok(out)
    }

    fn readers(self) -> Result<Vec<BufReader<File>>> {
        self.files
            .into_iter()
            .map(|mut file| {
                file.rewind()?;
                Ok(BufReader::with_capacity(1024 * 1024 / FAN_IN, file))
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
    let mut heads = BinaryHeap::new();
    for (i, (reader, remaining)) in readers.iter_mut().zip(sizes).enumerate() {
        let (key, len) = header(reader)?;
        heads.push(Reverse((key, i, len, remaining)));
    }
    while let Some(Reverse((key, i, len, remaining))) = heads.pop() {
        let reader = &mut readers[i];
        let payload = data
            .get_mut(..len)
            .context("invalid scratch record length")?;
        reader.read_exact(payload)?;
        emit(key, payload)?;
        if remaining > 1 {
            let (key, len) = header(reader)?;
            heads.push(Reverse((key, i, len, remaining - 1)));
        }
    }
    Ok(())
}

fn write_sample(out: &mut impl Write, (ns, channel, seq): Key, payload: &[u8]) -> Result<()> {
    out.write_all(&ns.to_le_bytes())?;
    out.write_all(&channel.to_le_bytes())?;
    out.write_all(&seq.to_le_bytes())?;
    out.write_all(&u32::try_from(payload.len())?.to_le_bytes())?;
    Ok(out.write_all(payload)?)
}

fn header(input: &mut impl Read) -> Result<(Key, usize)> {
    fn read<const N: usize>(input: &mut impl Read) -> std::io::Result<[u8; N]> {
        let mut bytes = [0; N];
        input.read_exact(&mut bytes)?;
        Ok(bytes)
    }
    let ns = u64::from_le_bytes(read(input)?);
    let channel = u16::from_le_bytes(read(input)?);
    let seq = u32::from_le_bytes(read(input)?);
    let len = u32::from_le_bytes(read(input)?) as usize;
    Ok(((ns, channel, seq), len))
}

#[cfg(test)]
mod test;
