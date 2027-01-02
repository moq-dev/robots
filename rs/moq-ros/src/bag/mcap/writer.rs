//! Drives the MCAP encoder. Only one chunk and its message indexes are
//! resident. Chunk indexes spool to an anonymous file until the summary.
use super::*;
use std::io;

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
}

pub(super) struct Writer {
    section: Section,
    schemas: Vec<Vec<u8>>,
    channels: Vec<Vec<u8>>,
    types: BTreeMap<(String, String), u16>,
    topics: BTreeMap<(String, u16), u16>,
    declarations: usize,
    counts: BTreeMap<u16, u32>,
    chunk: Vec<u8>,
    locations: BTreeMap<u16, Vec<u8>>,
    compressor: Option<zstd::bulk::Compressor<'static>>,
    indexes: BufWriter<File>,
    chunks: u32,
    first: Option<u64>,
    chunk_start: Option<u64>,
    last: u64,
}

fn append(out: &mut Vec<u8>, bytes: &[u8]) -> Result<()> {
    out.try_reserve(bytes.len())?;
    out.extend_from_slice(bytes);
    Ok(())
}

impl Writer {
    pub(super) fn new(file: File, scratch: &Path, zstd: bool) -> Result<Self> {
        let mut section = Section {
            out: BufWriter::new(file),
            offset: 0,
            crc: 0,
        };
        section.put(&wire::header()?)?;
        Ok(Self {
            section,
            schemas: Vec::new(),
            channels: Vec::new(),
            types: BTreeMap::new(),
            topics: BTreeMap::new(),
            declarations: 0,
            counts: BTreeMap::new(),
            chunk: Vec::new(),
            locations: BTreeMap::new(),
            compressor: zstd.then(|| zstd::bulk::Compressor::new(0)).transpose()?,
            indexes: BufWriter::new(tempfile_in(scratch)?),
            chunks: 0,
            first: None,
            chunk_start: None,
            last: 0,
        })
    }

    // The catalog bounds source text. Also bound expanded ROS definitions
    // (a nested type may occur in many schemas) by one bulk frame.
    fn declare(&mut self, record: &[u8]) -> Result<()> {
        self.declarations += record.len();
        ensure!(
            self.declarations <= crate::media::MAX_MEDIA_BYTES,
            "MCAP declarations exceed a bulk frame"
        );
        self.section.put(record)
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
        if self.chunk.len() > 1024 * 1024 {
            self.flush()?;
        }
        self.first.get_or_insert(time);
        self.chunk_start.get_or_insert(time);
        self.last = time;
        let count = self.counts.entry(channel).or_default();
        *count = count
            .checked_add(1)
            .context("MCAP channel count overflow")?;
        let index = self.locations.entry(channel).or_default();
        append(index, &wire::location(time, self.chunk.len() as u64)?)?;
        append(
            &mut self.chunk,
            &wire::message(sort_key(key), payload.len() as u64)?,
        )?;
        append(&mut self.chunk, payload)
    }

    fn flush(&mut self) -> Result<()> {
        let Some(first) = self.chunk_start.take() else {
            return Ok(());
        };
        let mut encoded = Vec::new();
        let stored = if let Some(compressor) = &mut self.compressor {
            encoded.try_reserve_exact(zstd::compress_bound(self.chunk.len()))?;
            compressor.compress_to_buffer(&self.chunk, &mut encoded)?;
            &encoded
        } else {
            &self.chunk
        };
        let info = wire::Chunk {
            first,
            last: self.last,
            raw: self.chunk.len() as u64,
            stored: stored.len() as u64,
            zstd: self.compressor.is_some(),
        };
        let start = self.section.offset;
        self.section
            .put(&wire::chunk(info, wire::crc32(0, &self.chunk))?)?;
        self.section.put(stored)?;
        self.chunk.clear();
        let indexes = self.section.offset;
        let mut offsets = Vec::new();
        for (channel, entries) in std::mem::take(&mut self.locations) {
            append(
                &mut offsets,
                &wire::channel_value(channel, self.section.offset)?,
            )?;
            self.section.put(&wire::message_index(channel, &entries)?)?;
        }
        self.indexes.write_all(&wire::chunk_index(
            info,
            start,
            indexes - start,
            &offsets,
            self.section.offset - indexes,
        )?)?;
        self.chunks = self
            .chunks
            .checked_add(1)
            .context("MCAP chunk count overflow")?;
        Ok(())
    }

    pub(super) fn finish(mut self, expected: &BTreeMap<u16, u32>) -> Result<()> {
        self.flush()?;
        ensure!(&self.counts == expected, "incomplete MCAP export");
        let section = &mut self.section;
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
        for (id, count) in self.counts {
            total += u64::from(count);
            append(&mut counts, &wire::channel_value(id, count.into())?)?;
        }
        let stats = section.offset;
        section.put(&wire::statistics(
            total,
            self.schemas.len().try_into()?,
            self.channels.len().try_into()?,
            self.chunks,
            self.first.unwrap_or(0),
            self.last,
            &counts,
        )?)?;
        offsets.push(wire::summary_offset(11, stats, section.offset - stats)?);
        let indexes = section.offset;
        self.indexes.flush()?;
        let mut file = self
            .indexes
            .into_inner()
            .map_err(io::IntoInnerError::into_error)?;
        file.rewind()?;
        let mut buffer = [0; 8192];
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
