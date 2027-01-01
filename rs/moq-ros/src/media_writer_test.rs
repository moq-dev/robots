use super::*;

/// Write frames of `bytes` at `fps` for 30 s to a RustDDS that frees all but the
/// newest frame every cleaning period, and return when each was admitted.
fn simulate(bytes: usize, fps: u32, peak: &mut usize) -> Vec<Duration> {
    let start = Instant::now();
    // The video may start long after the writer.
    let budget = Budget::new(start - Duration::from_secs(60));
    let (mut queue, mut admitted, mut cleaned) = (Vec::new(), Vec::new(), Duration::ZERO);
    for index in 0..30 * fps {
        let at = Duration::from_secs(1) * index / fps;
        if at - cleaned >= CLEANING_PERIOD {
            cleaned = at;
            queue.drain(..queue.len().saturating_sub(1));
            budget.lock().freed = start + at;
        }
        // The pages of a zeroed buffer that nothing reads take no memory.
        if let Some(frame) = budget.admit(vec![0; bytes], start + at) {
            queue.push(frame);
            admitted.push(at);
        }
        *peak = budget.lock().bytes.max(*peak);
    }
    drop(queue);
    assert_eq!(budget.lock().bytes, 0);
    admitted
}

#[test]
fn held_bytes_are_bounded_and_skips_are_even() {
    for (width, height, at_least) in [(1920, 1080, 30.0), (2560, 1440, 17.0), (3840, 2160, 7.0)] {
        let bytes = width * height * 4 + 64;
        let mut peak = 0;
        let admitted = simulate(bytes, 30, &mut peak);
        assert!(peak <= MAX_HELD_BYTES, "{width}x{height}: {peak}");
        let rate = admitted.len() as f64 / 30.0;
        assert!(rate >= at_least, "{width}x{height}: {rate} fps");
        // The pace is 8 fps at 4K, so no gap may look like a freeze.
        let gap = admitted.windows(2).map(|pair| pair[1] - pair[0]).max();
        assert!(
            gap < Some(Duration::from_millis(250)),
            "{width}x{height}: {gap:?}"
        );
    }
}

#[test]
fn a_reader_that_stalls_stops_the_writer_at_the_bound() {
    let start = Instant::now();
    let budget = Budget::new(start);
    let bytes = 64 * 1024 * 1024;
    let held: Vec<_> = (0..1_000)
        .filter_map(|second| budget.admit(vec![0; bytes], start + Duration::from_secs(second)))
        .collect();
    assert_eq!(held.len(), MAX_HELD_BYTES / bytes);
    drop(held);
    let now = Instant::now();
    assert!(budget.admit(vec![0; bytes], now).is_some());
}

/// RustDDS refuses a frame while a reliable reader is behind, and frees nothing
/// then. The allowance has to go on from where it was, or a short stall would
/// stop the video until the next cleaning.
#[test]
fn a_refused_frame_does_not_shrink_the_allowance() {
    let now = Instant::now();
    let cleaned = now - Duration::from_secs(4);
    let budget = Budget::new(cleaned);
    let bytes = 8 * 1024 * 1024;
    let admit = || budget.admit(vec![0; bytes], now);
    let mut held = Vec::new();
    // Far over what a writer may hold right after a cleaning.
    while held.len() * bytes < 3 * MIN_ALLOWANCE {
        held.push(admit().unwrap());
        // The first frames start the allowance, as if they were sent now.
        budget.lock().freed = cleaned;
    }
    for _ in 0..3 {
        drop(admit().unwrap());
        assert_eq!(budget.lock().bytes, held.len() * bytes);
    }
    held.push(admit().unwrap());
    // A cleaning frees the oldest ones, and starts the allowance again.
    held.remove(0);
    assert!(budget.lock().freed >= now);
    assert!(admit().is_none());
}

#[test]
fn frames_reach_dds_without_a_copy_and_count_until_it_drops_them() {
    let budget = Budget::new(Instant::now());
    let frame = vec![0, 1, 0, 0, 7, 8];
    let body = frame[4..].as_ptr();
    let frame = budget.admit(frame, Instant::now()).unwrap();
    let sent = MediaFrameAdapter::to_bytes(&frame).unwrap();
    assert_eq!((sent.as_ref(), sent.as_ptr()), (&[7, 8][..], body));
    drop(frame);
    let fragment = sent.slice(1..);
    drop(sent);
    assert_eq!(budget.lock().bytes, 6);
    drop(fragment);
    assert_eq!(budget.lock().bytes, 0);
    for bad in [vec![], vec![0, 1], vec![0, 0, 0, 0], vec![0, 7, 0, 0, 1]] {
        let frame = budget.admit(bad, Instant::now()).unwrap();
        assert!(MediaFrameAdapter::to_bytes(&frame).is_err());
    }
}

#[test]
fn video_goes_on_at_a_keyframe_after_a_skipped_frame() {
    let config = moq_ros_dds::DdsConfig {
        domain_id: 95,
        localhost_only: true,
        ..Default::default()
    };
    let participant = moq_ros_dds::open_rtps_participant(&config).unwrap();
    let publisher = participant.create_publisher(&media_qos(64)).unwrap();
    let name = format!("rt/gap_{}", std::process::id());
    let ty = "foxglove_msgs::msg::dds_::CompressedVideo_".to_owned();
    let mut writer = MediaWriter::new(&participant, &publisher, name, ty, 64).unwrap();
    let mut write = |full: bool, keyframe: bool| {
        let others = if full { MAX_HELD_BYTES } else { 0 };
        writer.budget.lock().bytes += others;
        let written = writer.write(vec![0, 1, 0, 0, 7], keyframe).unwrap();
        writer.budget.lock().bytes -= others;
        written
    };
    assert!(write(false, true));
    assert!(write(false, false));
    assert!(!write(true, false));
    assert!(!write(false, false));
    assert!(!write(true, true));
    assert!(!write(false, false));
    assert!(write(false, true));
    assert!(write(false, false));
}

/// A best-effort reader never acknowledges. Beside a reliable one, it keeps
/// RustDDS from freeing anything that `max_samples` doesn't.
#[test]
fn readers_of_mixed_reliability_do_not_pin_frames() {
    use moq_ros_dds::RawCdrAdapter;

    let config = moq_ros_dds::DdsConfig {
        domain_id: 95,
        localhost_only: true,
        ..Default::default()
    };
    let (ours, theirs) = (
        moq_ros_dds::open_rtps_participant(&config).unwrap(),
        moq_ros_dds::open_rtps_participant(&config).unwrap(),
    );
    // Other runs on this host share the domain.
    let name = &*format!("rt/mixed_{}", std::process::id());
    let ty = "sensor_msgs::msg::dds_::Image_";
    let publisher = ours.create_publisher(&media_qos(1)).unwrap();
    let mut writer = MediaWriter::new(&ours, &publisher, name.into(), ty.into(), 1).unwrap();
    let mut readers = [true, false].map(|reliable| {
        let qos = rustdds::QosPolicyBuilder::new()
            .history(policy::History::KeepLast { depth: 64 })
            .durability(policy::Durability::Volatile);
        let qos = if reliable {
            qos.reliable(Duration::from_millis(100).into()).build()
        } else {
            qos.best_effort().build()
        };
        let topic = theirs
            .create_topic(name.into(), ty.into(), &qos, rustdds::TopicKind::NoKey)
            .unwrap();
        theirs
            .create_subscriber(&qos)
            .unwrap()
            .create_datareader_no_key::<Vec<u8>, RawCdrAdapter>(&topic, Some(qos))
            .unwrap()
    });
    let until = |limit: u64, done: &mut dyn FnMut() -> bool| {
        let start = Instant::now();
        while !done() {
            assert!(start.elapsed() < Duration::from_secs(limit), "timed out");
            std::thread::sleep(Duration::from_millis(20));
        }
    };
    until(10, &mut || {
        let found = ours.discovered_readers();
        let named = found
            .iter()
            .filter(|reader| reader.subscription_topic_data.topic_name() == name);
        named.count() == 2
    });
    let bytes = 1024;
    let mut frame = vec![0; bytes];
    frame[1] = 1;
    let (mut written, mut received, mut most) = (0, [0; 2], 0);
    let mut receive = |received: &mut [usize; 2]| {
        for (reader, count) in readers.iter_mut().zip(received) {
            while let Ok(Some(sample)) = reader.take_next_sample() {
                assert_eq!(sample.into_value().len(), bytes);
                *count += 1;
            }
        }
    };
    // Without the limit every one of these would be held.
    until(20, &mut || {
        written += usize::from(writer.write(frame.clone(), true).unwrap());
        receive(&mut received);
        let held = writer.budget.lock().bytes / bytes;
        most = held.max(most);
        // The timer leaves 9, and a few more may come before this looks.
        most > 100 && held < 20
    });
    // Both readers still get new frames after the cleaning.
    let (before, sent) = (received, written);
    until(10, &mut || {
        written += usize::from(writer.write(frame.clone(), true).unwrap());
        receive(&mut received);
        received[0] > before[0] && received[1] > before[1] && written > sent
    });
}
