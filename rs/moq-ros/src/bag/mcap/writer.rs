//! Drives the MCAP encoder. Chunk CRC32 and Zstandard compression run in a
//! bounded worker pool while preserving exact deterministic chunk order,
//! message indexes, and summary layout on disk.
use super::*;
use std::{
    io::{self, BufWriter},
    sync::{Arc, Condvar, Mutex, mpsc},
    thread::{self, JoinHandle},
};

const CHUNK_TARGET: usize = 1024 * 1024;
const CHUNK_INITIAL_RESERVE: usize = CHUNK_TARGET + 4096;
const OUT_BUF_BYTES: usize = 1024 * 1024;
const INDEX_BUF_BYTES: usize = 256 * 1024;
const MAX_WORKERS: usize = 4;
// Oversized chunks (up to 64 MiB bulk frames) drain in-flight chunks first and
// run directly so peak memory never multiplies across worker threads.
const OVERSIZED_CHUNK_BYTES: usize = 4 * 1024 * 1024;

struct Section {
    out: BufWriter<File>,
    offset: u64,
    crc: u32,
}

impl Section {
    fn put(&mut self, bytes: &[u8]) -> Result<()> {
        self.offset = self
            .offset
            .checked_add(bytes.len() as u64)
            .context("MCAP file overflow")?;
        self.out.write_all(bytes)?;
        self.crc = wire::crc32(self.crc, bytes);
        Ok(())
    }

    fn put_prehashed(&mut self, bytes: &[u8]) -> Result<()> {
        self.offset = self
            .offset
            .checked_add(bytes.len() as u64)
            .context("MCAP file overflow")?;
        self.out.write_all(bytes)?;
        Ok(())
    }

    fn combine_crc(&mut self, chunk_crc: u32, chunk_len: u64) {
        self.crc = wire::combine(self.crc, chunk_crc, chunk_len);
    }
}

struct ChunkJob {
    seq: u32,
    first: u64,
    last: u64,
    raw: Vec<u8>,
    locations: Vec<(u16, Vec<u8>)>,
}

struct CompletedChunk {
    seq: u32,
    info: wire::Chunk,
    header: Vec<u8>,
    stored: Vec<u8>,
    message_indexes: Vec<(u16, Vec<u8>)>,
    data_crc: u32,
    data_len: u64,
}

struct Slots {
    in_flight: usize,
    limit: usize,
    aborted: bool,
}

struct DirectSink {
    section: Section,
    indexes: BufWriter<File>,
    chunks: u32,
    compressor: Option<zstd::bulk::Compressor<'static>>,
    encoded: Vec<u8>,
}

type WriterOutput = (Section, BufWriter<File>, u32);

struct Pipeline {
    work_tx: Option<mpsc::Sender<ChunkJob>>,
    recycle_raw_rx: mpsc::Receiver<Vec<u8>>,
    slots: Arc<(Mutex<Slots>, Condvar)>,
    workers: Vec<JoinHandle<()>>,
    writer: Option<JoinHandle<Result<WriterOutput>>>,
    next_seq: u32,
}

impl Pipeline {
    fn start(direct: DirectSink, zstd: bool, worker_count: usize) -> Result<Self> {
        let limit = worker_count + 2;
        let slots = Arc::new((
            Mutex::new(Slots {
                in_flight: 0,
                limit,
                aborted: false,
            }),
            Condvar::new(),
        ));
        let (work_tx, work_rx) = mpsc::channel::<ChunkJob>();
        let work_rx = Arc::new(Mutex::new(work_rx));
        let (done_tx, done_rx) = mpsc::channel::<Result<CompletedChunk>>();
        let (recycle_raw_tx, recycle_raw_rx) = mpsc::sync_channel::<Vec<u8>>(limit);
        let (recycle_stored_tx, recycle_stored_rx) = mpsc::sync_channel::<Vec<u8>>(limit);
        let recycle_stored_rx = Arc::new(Mutex::new(recycle_stored_rx));

        let mut workers = Vec::with_capacity(worker_count);
        for _ in 0..worker_count {
            let work_rx = Arc::clone(&work_rx);
            let done_tx = done_tx.clone();
            let recycle_raw_tx = recycle_raw_tx.clone();
            let recycle_stored_rx = Arc::clone(&recycle_stored_rx);
            let guard = AbortOnPanic(Arc::clone(&slots));
            let handle = thread::Builder::new()
                .name("mcap-chunk".into())
                .spawn(move || {
                    let _guard = guard;
                    let mut compressor =
                        match zstd.then(|| zstd::bulk::Compressor::new(0)).transpose() {
                            Ok(compressor) => compressor,
                            Err(error) => {
                                let _ = done_tx.send(Err(error.into()));
                                return;
                            }
                        };
                    loop {
                        let job = {
                            let Ok(rx) = work_rx.lock() else { return };
                            match rx.recv() {
                                Ok(job) => job,
                                Err(_) => return,
                            }
                        };
                        let encoded = if zstd {
                            recycle_stored_rx
                                .lock()
                                .ok()
                                .and_then(|rx| rx.try_recv().ok())
                                .unwrap_or_default()
                        } else {
                            Vec::new()
                        };
                        let raw_pool = if zstd { Some(&recycle_raw_tx) } else { None };
                        let result = process_chunk(job, &mut compressor, encoded, raw_pool);
                        let is_err = result.is_err();
                        if done_tx.send(result).is_err() || is_err {
                            return;
                        }
                    }
                })
                .context("spawn MCAP chunk worker")?;
            workers.push(handle);
        }
        drop(done_tx);

        let mut section = direct.section;
        let mut indexes = direct.indexes;
        let mut chunks = direct.chunks;
        let writer_slots = Arc::clone(&slots);
        let recycle_after_write = if zstd {
            recycle_stored_tx
        } else {
            recycle_raw_tx
        };
        let writer = thread::Builder::new()
            .name("mcap-writer".into())
            .spawn(move || -> Result<WriterOutput> {
                let _guard = AbortOnPanic(Arc::clone(&writer_slots));
                let mut pending = BTreeMap::<u32, CompletedChunk>::new();
                let mut expected_seq = 0u32;
                let mut status: Result<()> = Ok(());
                while let Ok(item) = done_rx.recv() {
                    match item {
                        Ok(done) => {
                            pending.insert(done.seq, done);
                            while let Some(ready) = pending.remove(&expected_seq) {
                                if let Err(error) = write_completed_chunk(
                                    &mut section,
                                    &mut indexes,
                                    &mut chunks,
                                    ready,
                                    Some(&recycle_after_write),
                                ) {
                                    status = Err(error);
                                    break;
                                }
                                expected_seq += 1;
                                release_slot(&writer_slots);
                            }
                            if status.is_err() {
                                break;
                            }
                        }
                        Err(error) => {
                            status = Err(error);
                            break;
                        }
                    }
                }
                if let Err(err) = status {
                    abort_slots(&writer_slots);
                    return Err(err);
                }
                ensure!(pending.is_empty(), "missing MCAP chunk in pipeline");
                Ok((section, indexes, chunks))
            })
            .context("spawn MCAP writer thread")?;

        Ok(Self {
            work_tx: Some(work_tx),
            recycle_raw_rx,
            slots,
            workers,
            writer: Some(writer),
            next_seq: 0,
        })
    }

    fn take_raw_buffer(&self) -> Vec<u8> {
        self.recycle_raw_rx.try_recv().unwrap_or_default()
    }

    fn submit(&mut self, mut job: ChunkJob) -> Result<()> {
        let (lock, cvar) = &*self.slots;
        let mut guard = lock
            .lock()
            .map_err(|_| anyhow::anyhow!("MCAP pipeline state poisoned"))?;
        while guard.in_flight >= guard.limit && !guard.aborted {
            guard = cvar
                .wait(guard)
                .map_err(|_| anyhow::anyhow!("MCAP pipeline state poisoned"))?;
        }
        if guard.aborted {
            drop(guard);
            return Err(anyhow::anyhow!("MCAP chunk worker failed"));
        }
        guard.in_flight += 1;
        drop(guard);

        job.seq = self.next_seq;
        self.next_seq = self
            .next_seq
            .checked_add(1)
            .context("MCAP chunk count overflow")?;
        if let Some(tx) = &self.work_tx
            && tx.send(job).is_ok()
        {
            return Ok(());
        }
        Err(anyhow::anyhow!("MCAP chunk worker stopped"))
    }

    fn finish(mut self) -> Result<DirectSink> {
        self.work_tx.take();
        for worker in self.workers.drain(..) {
            worker
                .join()
                .map_err(|_| anyhow::anyhow!("MCAP chunk worker panicked"))?;
        }
        let writer = self
            .writer
            .take()
            .context("MCAP writer thread already joined")?;
        let (section, indexes, chunks) = writer
            .join()
            .map_err(|_| anyhow::anyhow!("MCAP writer thread panicked"))??;
        Ok(DirectSink {
            section,
            indexes,
            chunks,
            compressor: None,
            encoded: Vec::new(),
        })
    }
}

impl Drop for Pipeline {
    fn drop(&mut self) {
        self.work_tx.take();
        abort_slots(&self.slots);
        for worker in self.workers.drain(..) {
            let _ = worker.join();
        }
        if let Some(writer) = self.writer.take() {
            let _ = writer.join();
        }
    }
}

// A panicking thread never releases its slot, so wake `submit` instead of
// leaving it waiting for one.
struct AbortOnPanic(Arc<(Mutex<Slots>, Condvar)>);

impl Drop for AbortOnPanic {
    fn drop(&mut self) {
        if thread::panicking() {
            abort_slots(&self.0);
        }
    }
}

fn release_slot(slots: &(Mutex<Slots>, Condvar)) {
    let (lock, cvar) = slots;
    if let Ok(mut guard) = lock.lock() {
        guard.in_flight = guard.in_flight.saturating_sub(1);
        cvar.notify_one();
    }
}

fn abort_slots(slots: &(Mutex<Slots>, Condvar)) {
    let (lock, cvar) = slots;
    if let Ok(mut guard) = lock.lock() {
        guard.aborted = true;
        cvar.notify_all();
    }
}

enum Sink {
    Direct(DirectSink),
    Pipelined(Pipeline),
    Empty,
}

pub(super) struct Writer {
    sink: Sink,
    zstd: bool,
    worker_count: usize,
    schemas: Vec<Vec<u8>>,
    channels: Vec<Vec<u8>>,
    types: BTreeMap<(String, String), u16>,
    topics: BTreeMap<(String, u16), u16>,
    declarations: usize,
    counts: Vec<u32>,
    chunk: Vec<u8>,
    locations: Vec<Vec<u8>>,
    first: Option<u64>,
    chunk_start: Option<u64>,
    last: u64,
}

fn append(out: &mut Vec<u8>, bytes: &[u8]) -> Result<()> {
    out.try_reserve(bytes.len())?;
    out.extend_from_slice(bytes);
    Ok(())
}

fn process_chunk(
    job: ChunkJob,
    compressor: &mut Option<zstd::bulk::Compressor<'static>>,
    mut encoded: Vec<u8>,
    recycle_raw: Option<&mpsc::SyncSender<Vec<u8>>>,
) -> Result<CompletedChunk> {
    let raw_len = job.raw.len() as u64;
    let raw_crc = wire::crc32(0, &job.raw);
    let (stored, stored_crc) = if let Some(compressor) = compressor {
        encoded.clear();
        let bound = zstd::compress_bound(job.raw.len());
        if encoded.capacity() < bound {
            encoded.try_reserve_exact(bound - encoded.capacity())?;
        }
        compressor.compress_to_buffer(&job.raw, &mut encoded)?;
        if let Some(pool) = recycle_raw {
            let mut raw = job.raw;
            if raw.capacity() <= OVERSIZED_CHUNK_BYTES {
                raw.clear();
                let _ = pool.try_send(raw);
            }
        }
        let crc = wire::crc32(0, &encoded);
        (encoded, crc)
    } else {
        (job.raw, raw_crc)
    };
    let info = wire::Chunk {
        first: job.first,
        last: job.last,
        raw: raw_len,
        stored: stored.len() as u64,
        zstd: compressor.is_some(),
    };
    let header = wire::chunk(info, raw_crc)?;
    let mut data_crc = wire::crc32(0, &header);
    let mut data_len = header.len() as u64;
    data_crc = wire::combine(data_crc, stored_crc, stored.len() as u64);
    data_len = data_len
        .checked_add(stored.len() as u64)
        .context("MCAP chunk length overflow")?;
    let mut message_indexes = Vec::with_capacity(job.locations.len());
    for (channel, entries) in job.locations {
        let record = wire::message_index(channel, &entries)?;
        data_crc = wire::crc32(data_crc, &record);
        data_len = data_len
            .checked_add(record.len() as u64)
            .context("MCAP chunk length overflow")?;
        message_indexes.push((channel, record));
    }
    Ok(CompletedChunk {
        seq: job.seq,
        info,
        header,
        stored,
        message_indexes,
        data_crc,
        data_len,
    })
}

fn write_completed_chunk(
    section: &mut Section,
    indexes: &mut BufWriter<File>,
    chunks: &mut u32,
    done: CompletedChunk,
    recycle_stored: Option<&mpsc::SyncSender<Vec<u8>>>,
) -> Result<()> {
    let start = section.offset;
    section.put_prehashed(&done.header)?;
    section.put_prehashed(&done.stored)?;
    let index_start = section.offset;
    let mut offsets = Vec::with_capacity(done.message_indexes.len() * 10);
    for (channel, record) in &done.message_indexes {
        append(
            &mut offsets,
            &wire::channel_value(*channel, section.offset)?,
        )?;
        section.put_prehashed(record)?;
    }
    section.combine_crc(done.data_crc, done.data_len);
    indexes.write_all(&wire::chunk_index(
        done.info,
        start,
        index_start - start,
        &offsets,
        section.offset - index_start,
    )?)?;
    *chunks = chunks.checked_add(1).context("MCAP chunk count overflow")?;
    if let Some(pool) = recycle_stored {
        let mut buf = done.stored;
        if buf.capacity() <= OVERSIZED_CHUNK_BYTES {
            buf.clear();
            let _ = pool.try_send(buf);
        }
    }
    Ok(())
}

impl Writer {
    pub(super) fn new(file: File, scratch: &Path, zstd: bool) -> Result<Self> {
        let worker_count = thread::available_parallelism()
            .map(usize::from)
            .unwrap_or(1)
            .clamp(1, MAX_WORKERS);
        Self::with_workers(file, scratch, zstd, worker_count)
    }

    #[cfg(test)]
    pub(super) fn new_with_workers(
        file: File,
        scratch: &Path,
        zstd: bool,
        worker_count: usize,
    ) -> Result<Self> {
        Self::with_workers(file, scratch, zstd, worker_count.clamp(1, MAX_WORKERS))
    }

    fn with_workers(file: File, scratch: &Path, zstd: bool, worker_count: usize) -> Result<Self> {
        let mut section = Section {
            out: BufWriter::with_capacity(OUT_BUF_BYTES, file),
            offset: 0,
            crc: 0,
        };
        section.put(&wire::header()?)?;
        Ok(Self {
            sink: Sink::Direct(DirectSink {
                section,
                indexes: BufWriter::with_capacity(INDEX_BUF_BYTES, tempfile_in(scratch)?),
                chunks: 0,
                compressor: None,
                encoded: Vec::new(),
            }),
            zstd,
            worker_count,
            schemas: Vec::new(),
            channels: Vec::new(),
            types: BTreeMap::new(),
            topics: BTreeMap::new(),
            declarations: 0,
            counts: Vec::new(),
            chunk: Vec::new(),
            locations: Vec::new(),
            first: None,
            chunk_start: None,
            last: 0,
        })
    }

    fn ensure_direct(&mut self) -> Result<&mut DirectSink> {
        if matches!(self.sink, Sink::Pipelined(_)) {
            let Sink::Pipelined(pipeline) = std::mem::replace(&mut self.sink, Sink::Empty) else {
                unreachable!()
            };
            self.sink = Sink::Direct(pipeline.finish()?);
        }
        match &mut self.sink {
            Sink::Direct(direct) => Ok(direct),
            Sink::Pipelined(_) | Sink::Empty => unreachable!(),
        }
    }

    // The catalog bounds source text. Also bound expanded ROS definitions
    // (a nested type may occur in many schemas) by one bulk frame.
    fn declare(&mut self, record: &[u8]) -> Result<()> {
        self.declarations += record.len();
        ensure!(
            self.declarations <= crate::media::MAX_MEDIA_BYTES,
            "MCAP declarations exceed a bulk frame"
        );
        self.ensure_direct()?.section.put(record)
    }

    pub(super) fn schema(&mut self, name: &str, definition: &str) -> Result<u16> {
        // Raw and derived video can use the same name with different bounds.
        let key = (name.to_owned(), definition.to_owned());
        if let Some(&id) = self.types.get(&key) {
            return Ok(id);
        }
        let id = u16::try_from(self.schemas.len() + 1)?;
        let record = wire::schema(id, name, definition)?;
        self.declare(&record)?;
        self.schemas.push(record);
        self.types.insert(key, id);
        Ok(id)
    }

    pub(super) fn channel(&mut self, topic: &str, schema: u16) -> Result<u16> {
        ensure!(
            usize::from(schema) <= self.schemas.len(),
            "unknown MCAP schema"
        );
        let key = (topic.to_owned(), schema);
        if let Some(&id) = self.topics.get(&key) {
            return Ok(id);
        }
        let id = u16::try_from(self.channels.len() + 1)?;
        let record = wire::channel(id, schema, topic)?;
        self.declare(&record)?;
        self.channels.push(record);
        self.counts.push(0);
        self.locations.push(Vec::new());
        self.topics.insert(key, id);
        Ok(id)
    }

    pub(super) fn message(&mut self, key: Key, payload: &[u8]) -> Result<()> {
        let (time, channel, _) = key;
        ensure!(
            channel != 0 && usize::from(channel) <= self.channels.len(),
            "unknown MCAP channel"
        );
        // Preserve mcap 0.26's 1 MiB target, checked before the next message.
        if self.chunk.len() > CHUNK_TARGET {
            self.flush(true)?;
        }
        self.first.get_or_insert(time);
        self.chunk_start.get_or_insert(time);
        self.last = time;
        let idx = usize::from(channel) - 1;
        let count = &mut self.counts[idx];
        *count = count
            .checked_add(1)
            .context("MCAP channel count overflow")?;
        if self.chunk.capacity() < CHUNK_INITIAL_RESERVE && payload.len() <= CHUNK_TARGET {
            self.chunk
                .try_reserve(CHUNK_INITIAL_RESERVE - self.chunk.len())?;
        }
        let offset = self.chunk.len() as u64;
        let loc = wire::location_bytes(time, offset);
        append(&mut self.locations[idx], &loc)?;
        let hdr = wire::message_header(sort_key(key), payload.len() as u64)?;
        let needed = hdr.len() + payload.len();
        self.chunk.try_reserve(needed)?;
        self.chunk.extend_from_slice(&hdr);
        self.chunk.extend_from_slice(payload);
        Ok(())
    }

    fn take_locations(&mut self) -> Vec<(u16, Vec<u8>)> {
        let mut out = Vec::new();
        for (idx, entries) in self.locations.iter_mut().enumerate() {
            if !entries.is_empty() {
                out.push(((idx + 1) as u16, std::mem::take(entries)));
            }
        }
        out
    }

    fn flush(&mut self, allow_pipeline: bool) -> Result<()> {
        let Some(first) = self.chunk_start.take() else {
            return Ok(());
        };
        let oversized = self.chunk.len() > OVERSIZED_CHUNK_BYTES;
        let use_pipeline = allow_pipeline && self.worker_count >= 2 && !oversized;

        if use_pipeline {
            if matches!(self.sink, Sink::Direct(_)) {
                let Sink::Direct(direct) = std::mem::replace(&mut self.sink, Sink::Empty) else {
                    unreachable!()
                };
                self.sink = Sink::Pipelined(Pipeline::start(direct, self.zstd, self.worker_count)?);
            }
            let locations = self.take_locations();
            let Sink::Pipelined(pipeline) = &mut self.sink else {
                unreachable!()
            };
            let next_buf = pipeline.take_raw_buffer();
            let raw = std::mem::replace(&mut self.chunk, next_buf);
            let job = ChunkJob {
                seq: 0,
                first,
                last: self.last,
                raw,
                locations,
            };
            if let Err(err) = pipeline.submit(job) {
                // Surface the real worker/writer error if the pipeline aborted.
                let Sink::Pipelined(pipeline) = std::mem::replace(&mut self.sink, Sink::Empty)
                else {
                    unreachable!()
                };
                pipeline.finish()?;
                return Err(err);
            }
            return Ok(());
        }

        // Single-chunk recording, single-core host, or oversized >4 MiB chunk.
        let zstd = self.zstd;
        let raw = std::mem::take(&mut self.chunk);
        let locations = self.take_locations();
        let last = self.last;
        let direct = self.ensure_direct()?;
        if zstd && direct.compressor.is_none() {
            direct.compressor = Some(zstd::bulk::Compressor::new(0)?);
        }
        let encoded = std::mem::take(&mut direct.encoded);
        let done = process_chunk(
            ChunkJob {
                seq: 0,
                first,
                last,
                raw,
                locations,
            },
            &mut direct.compressor,
            encoded,
            None,
        )?;
        let recycle = if zstd {
            Some(mpsc::sync_channel::<Vec<u8>>(1))
        } else {
            None
        };
        write_completed_chunk(
            &mut direct.section,
            &mut direct.indexes,
            &mut direct.chunks,
            done,
            recycle.as_ref().map(|(tx, _)| tx),
        )?;
        if let Some((_, rx)) = recycle
            && let Ok(buf) = rx.try_recv()
        {
            direct.encoded = buf;
        }
        Ok(())
    }

    pub(super) fn finish(mut self, expected: &BTreeMap<u16, u32>) -> Result<()> {
        // Keep submitting to an already-active pipeline; avoid spawning threads
        // for a tiny recording that fits in a single chunk.
        let has_pipeline = matches!(self.sink, Sink::Pipelined(_));
        self.flush(has_pipeline)?;
        let mut direct = match std::mem::replace(&mut self.sink, Sink::Empty) {
            Sink::Direct(direct) => direct,
            Sink::Pipelined(pipeline) => pipeline.finish()?,
            Sink::Empty => unreachable!(),
        };
        let actual: BTreeMap<u16, u32> = self
            .counts
            .iter()
            .enumerate()
            .filter_map(|(idx, &count)| (count > 0).then_some(((idx + 1) as u16, count)))
            .collect();
        ensure!(&actual == expected, "incomplete MCAP export");
        let section = &mut direct.section;
        section.put(&wire::data_end(section.crc)?)?;
        let summary = section.offset;
        section.crc = 0;
        let mut offsets = Vec::new();
        for (op, records) in [(3, &self.schemas), (4, &self.channels)] {
            let start = section.offset;
            for record in records {
                section.put(record)?;
            }
            if section.offset != start {
                offsets.push(wire::summary_offset(op, start, section.offset - start)?);
            }
        }

        let mut counts = Vec::new();
        let mut total = 0;
        for (id, count) in actual {
            total += u64::from(count);
            append(&mut counts, &wire::channel_value(id, count.into())?)?;
        }
        let stats = section.offset;
        section.put(&wire::statistics(
            total,
            self.schemas.len().try_into()?,
            self.channels.len().try_into()?,
            direct.chunks,
            self.first.unwrap_or(0),
            self.last,
            &counts,
        )?)?;
        offsets.push(wire::summary_offset(11, stats, section.offset - stats)?);
        let indexes = section.offset;
        direct.indexes.flush()?;
        let mut file = direct
            .indexes
            .into_inner()
            .map_err(io::IntoInnerError::into_error)?;
        file.rewind()?;
        let mut buffer = vec![0u8; INDEX_BUF_BYTES];
        loop {
            let n = file.read(&mut buffer)?;
            if n == 0 {
                break;
            }
            section.put(&buffer[..n])?;
        }
        if section.offset != indexes {
            offsets.push(wire::summary_offset(8, indexes, section.offset - indexes)?);
        }
        let offset_start = section.offset;
        for record in offsets {
            section.put(&record)?;
        }
        section
            .out
            .write_all(&wire::footer(summary, offset_start, section.crc)?)?;
        Ok(section.out.flush()?)
    }
}

#[cfg(test)]
mod test;
