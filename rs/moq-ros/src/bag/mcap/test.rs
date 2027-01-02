use super::*;
use std::fs;

#[test]
fn sorted_mcap_across_runs_with_bounded_scratch() -> Result<()> {
    let output = tempfile::tempdir()?;
    let scratch = tempfile::tempdir()?;
    let file = output.path().join("incident.mcap");
    let mut export = Export::new(output.path(), scratch.path(), true)?;
    let schema = export.ros("std_msgs/msg/UInt32", "uint32 data", "")?;
    let channels = [
        export.channel("/left", schema)?,
        export.channel("/right", schema)?,
    ];
    let mut expected = Vec::new();
    for i in 0..100_002u32 {
        // Descending time with ties both within and across channels and runs.
        let ns = 1_000_000 - u64::from(i % 251);
        let channel = channels[(i % 2) as usize];
        let mut payload = [0u8; 384];
        payload[..4].copy_from_slice(&i.to_le_bytes());
        export.message(channel, ns, &payload)?;
        expected.push((ns, channel, i / 2 + 1, i));
        let sort = &export.samples;
        assert!(sort.data.capacity() + sort.index.capacity() * size_of::<Sample>() <= 32 << 20);
    }
    assert!(export.samples.runs.count >= 2);
    assert_eq!(export.samples.directory, scratch.path());
    #[cfg(unix)]
    assert_eq!(scratch.path().read_dir()?.count(), 0);
    assert!(!file.exists());
    export.finish(&file)?;
    assert_eq!(scratch.path().read_dir()?.count(), 0);
    expected.sort_unstable();
    let bytes = fs::read(&file)?;
    let mut messages = mcap::MessageStream::new(&bytes)?;
    for (ns, channel, seq, i) in expected {
        let message = messages.next().unwrap()?;
        assert_eq!((message.log_time, message.publish_time), (ns, ns));
        assert_eq!((message.channel.id, message.sequence), (channel, seq));
        assert_eq!(message.data.len(), 384);
        assert_eq!(message.data[..4], i.to_le_bytes());
    }
    assert!(messages.next().is_none());
    Ok(())
}

#[test]
fn merge_many_runs_and_an_oversized_frame() -> Result<()> {
    let scratch = tempfile::tempdir()?;
    let mut sort = Sort::new(scratch.path())?;
    for ns in (1..=2 * wire::fan_in() as u64).rev() {
        sort.push((ns, 1, 1), &ns.to_le_bytes())?;
        sort.spill()?;
    }
    sort.push((0, 1, 1), &vec![42; ARENA + 1])?;
    assert_eq!(sort.data.capacity(), ARENA);
    let mut next = 0;
    sort.finish(|(ns, _, _), payload| {
        assert_eq!(ns, next);
        if ns == 0 {
            assert_eq!(payload.len(), ARENA + 1);
            assert!(payload.iter().all(|b| *b == 42));
        } else {
            assert_eq!(payload, ns.to_le_bytes());
        }
        next += 1;
        Ok(())
    })?;
    assert_eq!(next, 2 * wire::fan_in() as u64 + 1);
    assert_eq!(scratch.path().read_dir()?.count(), 0);
    Ok(())
}

#[test]
fn raw_and_derived_video_keep_distinct_definitions() -> Result<()> {
    let directory = tempfile::tempdir()?;
    let file = directory.path().join("video.mcap");
    let mut export = Export::new(directory.path(), directory.path(), true)?;
    let bounded = VIDEO_MSG.replace("uint8[]", "uint8[<=4096]");
    let raw = export.ros(VIDEO_TYPE, &bounded, VIDEO_REFS)?;
    let source = export.channel("/video", raw)?;
    let camera = export.camera("/cam/video")?;
    let derived = export.ros(VIDEO_TYPE, VIDEO_MSG, VIDEO_REFS)?;
    assert_ne!(raw, derived);
    assert_eq!(export.ros(VIDEO_TYPE, &bounded, VIDEO_REFS)?, raw);
    for id in [source, camera] {
        export.video(id, 1, "camera", "h264", &[0, 0, 0, 1, 0x65])?;
    }
    export.finish(&file)?;
    let bytes = fs::read(file)?;
    let messages = mcap::MessageStream::new(&bytes)?.collect::<Result<Vec<_>, _>>()?;
    assert_eq!(messages.len(), 2);
    assert_eq!(mcap::Summary::read(&bytes)?.unwrap().schemas.len(), 2);
    for (message, (id, definition)) in messages
        .iter()
        .zip([(raw, bounded.as_str()), (derived, VIDEO_MSG)])
    {
        let schema = message.channel.schema.as_ref().unwrap();
        assert_eq!((schema.id, schema.name.as_str()), (id, VIDEO_TYPE));
        let full = format!(
            "{definition}\n{}\nMSG: builtin_interfaces/msg/Time\nint32 sec\nuint32 nanosec\n",
            "=".repeat(80)
        );
        assert_eq!(&*schema.data, full.as_bytes());
    }
    Ok(())
}

#[test]
fn racing_output_wins_and_scratch_is_removed() -> Result<()> {
    let directory = tempfile::tempdir()?;
    let file = directory.path().join("incident.mcap");
    let mut export = Export::new(directory.path(), directory.path(), false)?;
    let lease = export.lease()?;
    export.message(lease, 0, b"{}")?;
    export.samples.spill()?;
    fs::write(&file, b"original incident")?;
    let err = export.finish(&file).unwrap_err();
    assert_eq!(
        err.downcast_ref::<tempfile::PersistError>()
            .unwrap()
            .error
            .kind(),
        std::io::ErrorKind::AlreadyExists
    );
    drop(err);
    assert_eq!(fs::read(&file)?, b"original incident");
    assert_eq!(directory.path().read_dir()?.count(), 1);
    Ok(())
}

// Read the original and regenerated incidents through all three paths. A
// successful sequential read alone does not exercise summary/index offsets.
fn check_recording(bytes: &[u8], expected: &[mcap::Message<'_>]) -> Result<()> {
    let actual = mcap::MessageStream::new(bytes)?.collect::<Result<Vec<_>, _>>()?;
    assert_eq!(actual, expected);
    let summary = mcap::Summary::read(bytes)?.context("missing summary")?;
    assert_eq!(
        summary.stats.as_ref().unwrap().message_count,
        expected.len() as u64
    );
    let mut indexed = Vec::new();
    let mut indexes = 0;
    for chunk in &summary.chunk_indexes {
        indexes += summary
            .read_message_indexes(bytes, chunk)?
            .values()
            .map(Vec::len)
            .sum::<usize>();
        indexed.extend(
            summary
                .stream_chunk(bytes, chunk)?
                .collect::<Result<Vec<_>, _>>()?,
        );
    }
    assert_eq!(indexes, expected.len());
    assert_eq!(indexed, expected);

    let mut state = wire::start(&bytes[..8])?;
    let mut rest = &bytes[8..];
    let mut samples = expected.iter();
    while !state.done {
        let n = wire::record_size(rest)?;
        let frame = rest.get(..n).context("truncated outer record")?;
        let mut scratch = Vec::new();
        let mut raw = &[][..];
        if let wire::Record::Chunk { info, data, .. } = wire::decode(frame)? {
            let payload = &frame[data.start..data.end];
            raw = if info.zstd {
                // Rattle checked raw before the callback. Never reserve the
                // size advertised inside a compressed frame.
                scratch.try_reserve_exact(usize::try_from(info.raw)?)?;
                zstd::bulk::Decompressor::new()?.decompress_to_buffer(payload, &mut scratch)?;
                &scratch
            } else {
                payload
            };
        }
        state = wire::advance(state, frame, raw)?;
        while !raw.is_empty() {
            let (inner, next) = raw.split_at(wire::record_size(raw)?);
            if let wire::Record::Message {
                key,
                published,
                data,
            } = wire::decode(inner)?
            {
                let sample = samples.next().unwrap();
                assert_eq!(
                    key,
                    sort_key((sample.log_time, sample.channel.id, sample.sequence))
                );
                assert_eq!(published, sample.publish_time);
                assert_eq!(&inner[data.start..data.end], sample.data.as_ref());
            }
            raw = next;
        }
        rest = &rest[n..];
    }
    assert!(wire::end(state, rest));
    assert_eq!(samples.next(), None);
    Ok(())
}

#[test]
fn replay_pre_cutover_incidents_through_both_codecs() -> Result<()> {
    let original = include_bytes!("../../../../../tests/fixtures/ros_mcap/dump.mcap");
    let compressed = include_bytes!("../../../../../tests/fixtures/ros_mcap/export.mcap");
    let expected = mcap::MessageStream::new(original)?.collect::<Result<Vec<_>, _>>()?;
    assert_eq!(expected.len(), 8);
    check_recording(original, &expected)?;
    check_recording(compressed, &expected)?;
    let summary = mcap::Summary::read(original)?.unwrap();
    for zstd in [false, true] {
        let directory = tempfile::tempdir()?;
        let mut writer = Export::new(directory.path(), directory.path(), zstd)?;
        for id in 1..=summary.schemas.len() as u16 {
            let schema = &summary.schemas[&id];
            assert_eq!(
                writer
                    .writer
                    .schema(&schema.name, std::str::from_utf8(&schema.data)?)?,
                id
            );
        }
        for id in 1..=summary.channels.len() as u16 {
            let channel = &summary.channels[&id];
            let actual = if let Some(schema) = &channel.schema {
                writer.channel(&channel.topic, schema.id)?
            } else {
                assert_eq!(channel.topic, "/moq/lease");
                assert_eq!(channel.message_encoding, "json");
                writer.lease()?
            };
            assert_eq!(actual, id);
        }
        for m in &expected {
            writer.message(m.channel.id, m.log_time, &m.data)?;
        }
        let path = directory.path().join("round-trip.mcap");
        writer.finish(&path)?;
        check_recording(&fs::read(path)?, &expected)?;
    }
    Ok(())
}

#[test]
fn parallel_writer_matches_serial_writer_byte_for_byte() -> Result<()> {
    for zstd in [false, true] {
        let dir = tempfile::tempdir()?;
        let mut outputs = Vec::new();
        for workers in [1usize, 4usize] {
            let file = NamedTempFile::new_in(dir.path())?;
            let mut w =
                writer::Writer::new_with_workers(file.reopen()?, dir.path(), zstd, workers)?;
            let schema = w.schema("std_msgs/msg/UInt32", "uint32 data\n")?;
            let ch1 = w.channel("/a", schema)?;
            let ch2 = w.channel("/b", schema)?;
            let mut counts = BTreeMap::new();
            // Mix normal 1 MiB chunks, an oversized >4 MiB chunk, and trailing chunks.
            for i in 0..8_000u32 {
                let ch = if i % 2 == 0 { ch1 } else { ch2 };
                let seq = counts.entry(ch).or_insert(0);
                *seq += 1;
                let mut payload = [0u8; 512];
                payload[..4].copy_from_slice(&i.to_le_bytes());
                w.message((1_000 + u64::from(i), ch, *seq), &payload)?;
                if i == 4_000 {
                    let big_seq = counts.entry(ch1).or_insert(0);
                    *big_seq += 1;
                    let big = vec![0x5au8; 5 * 1024 * 1024];
                    w.message((1_000 + u64::from(i), ch1, *big_seq), &big)?;
                }
            }
            w.finish(&counts)?;
            outputs.push(fs::read(file.path())?);
        }
        assert_eq!(
            outputs[0], outputs[1],
            "zstd={zstd} parallel MCAP output differed from serial output"
        );
        let expected = mcap::MessageStream::new(&outputs[0])?.collect::<Result<Vec<_>, _>>()?;
        assert_eq!(expected.len(), 8_001);
        check_recording(&outputs[0], &expected)?;
    }
    Ok(())
}

// Compressed output buffers are reused, and camera data does not compress. A
// buffer from a small chunk must grow to hold a larger one.
#[test]
fn reused_zstd_buffers_grow_for_larger_incompressible_chunks() -> Result<()> {
    for workers in [1usize, 4] {
        let dir = tempfile::tempdir()?;
        let file = NamedTempFile::new_in(dir.path())?;
        let mut w = writer::Writer::new_with_workers(file.reopen()?, dir.path(), true, workers)?;
        let schema = w.schema("std_msgs/msg/UInt8MultiArray", "uint8[] data\n")?;
        let channel = w.channel("/camera", schema)?;
        let mut payloads = Vec::new();
        for size in [1100, 1500, 2000, 3000] {
            // Enough of each size for every worker to have a buffer to reuse.
            for _ in 0..8 {
                let mut payload = vec![0; size * 1024];
                getrandom::fill(&mut payload).unwrap();
                payloads.push(payload);
            }
        }
        for (i, payload) in payloads.iter().enumerate() {
            w.message((1_000 + i as u64, channel, i as u32 + 1), payload)?;
        }
        w.finish(&BTreeMap::from([(channel, payloads.len() as u32)]))?;
        let bytes = fs::read(file.path())?;
        let read = mcap::MessageStream::new(&bytes)?.collect::<Result<Vec<_>, _>>()?;
        assert!(
            read.iter()
                .map(|m| &*m.data)
                .eq(payloads.iter().map(|p| &p[..]))
        );
    }
    Ok(())
}

#[test]
fn mcap_export_writes_verified_idl_char_ros2msg_schema() -> Result<()> {
    let idl = "module demo { struct CharSample { char code; sequence<char> data; }; };";
    let canonical =
        moq_ros_dds::ros_schema::idl_canonical_json_text("demo/msg/CharSample", idl, "").unwrap();
    let hash = moq_ros_dds::ros_schema::hash_idl_text("demo/msg/CharSample", idl, "").unwrap();
    let entry = moq_ros_dds::CatalogType {
        type_name: "demo/msg/CharSample".into(),
        type_hash: hash,
        definition: serde_json::from_str(&canonical)?,
    };
    let schema_text = crate::cli::verified_ros2msg(&entry)?;
    let codec = crate::cli::catalog_schema(&entry)?;
    let payload = codec.encode(r#"{"code":65,"data":[66,67]}"#)?;

    let directory = tempfile::tempdir()?;
    let file = directory.path().join("idl-char.mcap");
    let mut export = Export::new(directory.path(), directory.path(), false)?;
    let schema_id = export.ros_schema(&entry.type_name, &schema_text)?;
    let channel_id = export.channel("/char_sample", schema_id)?;
    export.message(channel_id, 1_000, &payload)?;
    export.finish(&file)?;

    let bytes = fs::read(&file)?;
    let messages = mcap::MessageStream::new(&bytes)?.collect::<Result<Vec<_>, _>>()?;
    assert_eq!(messages.len(), 1);
    let schema = messages[0].channel.schema.as_ref().unwrap();
    assert_eq!(schema.name, "demo/msg/CharSample");
    assert_eq!(schema.encoding, "ros2msg");
    assert_eq!(&*schema.data, b"char code\nchar[] data\n");
    assert_eq!(
        codec.decode(&messages[0].data).unwrap(),
        r#"{"code":65,"data":[66,67]}"#
    );
    Ok(())
}
