//! Lossless ROS 2 MCAP output. Sources can drain one track at a time, even for
//! multi-hour recordings. Sort on disk so the working set doesn't grow by one
//! full camera or point cloud frame per channel.
use anyhow::{Context, Result, ensure};
use mcap::{Compression, WriteOptions, records::MessageHeader};
use moq_ros_rattle::CompiledSchema;
use redb::{Database, ReadableDatabase, ReadableTable, TableDefinition};
use std::{collections::BTreeMap, path::Path};
use tempfile::NamedTempFile;

pub const VIDEO_TYPE: &str = "foxglove_msgs/msg/CompressedVideo";
pub const VIDEO_MSG: &str =
    "builtin_interfaces/Time timestamp\nstring frame_id\nuint8[] data\nstring format\n";
const TIME: &str = "builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec\n";

// Channel and sequence break ties, including identical messages in a snapshot.
const SAMPLES: TableDefinition<(u64, u16, u32), &[u8]> = TableDefinition::new("messages");

pub struct Export {
    samples: Database,
    file: NamedTempFile,
    writer: mcap::Writer<std::fs::File>,
    sequences: BTreeMap<u16, u32>,
    video: CompiledSchema,
}

impl std::fmt::Debug for Export {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Export")
            .field("channels", &self.sequences.len())
            .finish_non_exhaustive()
    }
}

impl Export {
    pub fn new(directory: &Path, zstd: bool) -> Result<Self> {
        let file = NamedTempFile::new_in(directory)?;
        let writer = WriteOptions::new()
            .compression(zstd.then_some(Compression::Zstd))
            .compression_threads(0)
            .create(file.reopen()?)?;
        let samples = Database::builder()
            // One maximum-size Rattle bulk frame.
            .set_cache_size(64 * 1024 * 1024)
            .create_with_backend(redb::backends::FileBackend::new(tempfile::tempfile_in(
                directory,
            )?)?)?;
        Ok(Self {
            samples,
            file,
            writer,
            sequences: BTreeMap::new(),
            video: CompiledSchema::new(VIDEO_TYPE, VIDEO_MSG, TIME)?,
        })
    }

    /// The ROS catalog carries normalized type descriptions, including for
    /// IDL sources. Emit the equivalent complete ROS message definition.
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
        self.cdr(name, "ros2msg", definition.as_bytes())
    }

    pub fn cdr(&mut self, name: &str, encoding: &str, definition: &[u8]) -> Result<u16> {
        ensure!(
            matches!(encoding, "ros2msg" | "ros2idl"),
            "invalid ROS schema encoding"
        );
        Ok(self.writer.add_schema(name, encoding, definition)?)
    }
    pub fn channel(&mut self, topic: &str, schema: u16) -> Result<u16> {
        Ok(self
            .writer
            .add_channel(schema, topic, "cdr", &BTreeMap::new())?)
    }

    pub fn lease(&mut self) -> Result<u16> {
        Ok(self
            .writer
            .add_channel(0, "/moq/lease", "json", &BTreeMap::new())?)
    }

    pub fn camera(&mut self, topic: &str) -> Result<u16> {
        let schema = self.ros(VIDEO_TYPE, VIDEO_MSG, TIME)?;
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
        let mut tx = self.samples.begin_write()?;
        tx.set_durability(redb::Durability::None)?;
        tx.open_table(SAMPLES)?
            .insert((ns, channel, *seq), payload)?;
        tx.commit()?;
        Ok(())
    }

    /// Only publish a complete file. Never overwrite an existing incident.
    pub fn finish(mut self, output: &Path) -> Result<()> {
        if !self.sequences.is_empty() {
            let tx = self.samples.begin_read()?;
            for item in tx.open_table(SAMPLES)?.iter()? {
                let (key, payload) = item?;
                let (ns, channel_id, sequence) = key.value();
                self.writer.write_to_known_channel(
                    &MessageHeader {
                        channel_id,
                        sequence,
                        log_time: ns,
                        publish_time: ns,
                    },
                    payload.value(),
                )?;
            }
        }
        self.writer.finish()?;
        drop(self.writer);
        self.file.as_file().sync_all()?;
        self.file.persist_noclobber(output)?;
        Ok(())
    }
}
