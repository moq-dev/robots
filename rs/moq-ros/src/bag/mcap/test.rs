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
    for ns in (1..=2 * FAN_IN as u64).rev() {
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
    assert_eq!(next, 2 * FAN_IN as u64 + 1);
    assert_eq!(scratch.path().read_dir()?.count(), 0);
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
