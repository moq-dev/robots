use super::*;
use moq_net::{Timescale, frame::Frame};

#[tokio::test]
async fn exact_subgroup_nanosecond_windows() {
    let payload = tokio::sync::Mutex::new(0);
    let b = broadcast::Info::new().produce();
    let track = b
        .create_track(
            "t/test",
            track::Info::default()
                .with_timescale(Timescale::NANO)
                .with_max_age(None),
        )
        .unwrap();
    let sample = |ts| Frame::new(Timestamp::from_nanos(ts).unwrap(), b"test".as_slice());
    let mut first = track.append_group(sample(12)).unwrap();
    first.write_frame(sample(14)).unwrap();
    first.finish().unwrap();
    let mut latest = track.append_group(sample(20)).unwrap();
    latest.write_frame(sample(21)).unwrap();
    latest.write_frame(sample(30)).unwrap();

    // The last group stays open, as a lease or a paused camera does.
    for (from, to) in [
        (0, 31),
        (12, 14),
        (13, 21),
        (14, 20),
        (15, 19),
        (20, 21),
        (21, 30),
        (31, 40),
    ] {
        let window = Window {
            payload: &payload,
            edge_wait: cli::BASELINE_WAIT,
            origin: 100,
            range: Some((100 + from, 100 + to)),
        };
        let mut times = vec![];
        window
            .read(&b.consume(), "t/test", 4, |_, frame| {
                let ns = window.stamp(frame.timestamp)?;
                if window.includes(ns) {
                    times.push(ns);
                }
                Ok(())
            })
            .await
            .unwrap();
        let expected = [112, 114, 120, 121, 130]
            .into_iter()
            .filter(|n| (100 + from..=100 + to).contains(n))
            .collect::<Vec<_>>();
        assert_eq!(times, expected);
    }
    let all = Window {
        payload: &payload,
        edge_wait: cli::BASELINE_WAIT,
        origin: 0,
        range: Some((0, 30)),
    };
    assert!(
        all.read(&b.consume(), "t/test", 3, |_, _| panic!(
            "oversize frame delivered"
        ))
        .await
        .is_err()
    );
}

#[tokio::test]
async fn state_includes_only_the_predecessor_before_the_requested_window() {
    let b = broadcast::Info::new().produce();
    let mut track = b
        .create_track(
            "lease",
            track::Info::default()
                .with_timescale(Timescale::NANO)
                .with_max_age(None),
        )
        .unwrap();
    for ts in [1, 12, 20, 24, 45] {
        track
            .write_frame(Frame::new(
                Timestamp::from_nanos(ts).unwrap(),
                b"test".as_slice(),
            ))
            .unwrap();
    }
    let payload = tokio::sync::Mutex::new(0);
    let window = Window {
        payload: &payload,
        edge_wait: cli::BASELINE_WAIT,
        origin: 0,
        range: Some((18, 25)),
    };
    let mut state = vec![];
    let mut samples = vec![];
    window
        .read(&b.consume(), "lease", 4, |_, frame| {
            let ns = window.stamp(frame.timestamp)?;
            if window.state(ns) {
                state.push(ns);
            }
            if window.includes(ns) {
                samples.push(ns);
            }
            Ok(())
        })
        .await
        .unwrap();
    assert_eq!(state, [12, 20, 24]);
    assert_eq!(samples, [20, 24]);
}

#[tokio::test]
async fn an_existing_output_is_refused_before_any_transfer() {
    let file = tempfile::NamedTempFile::new().unwrap();
    // The origin holds no robot, so reaching it would fail differently.
    let origin = moq_tokio::origin::spawn().consume();
    let error = write(origin, None, file.path().into(), false)
        .await
        .unwrap_err();
    assert!(error.to_string().ends_with("already exists"), "{error}");
}

#[tokio::test]
async fn a_late_edge_is_awaited_only_while_other_payloads_arrive() {
    let b = broadcast::Info::new().produce();
    let info = track::Info::default()
        .with_timescale(Timescale::NANO)
        .with_max_age(None);
    let mut late = b.create_track("t/late", info).unwrap();
    let payload = tokio::sync::Mutex::new(0);
    let window = Window {
        payload: &payload,
        edge_wait: Duration::from_millis(50),
        origin: 0,
        range: Some((0, 30)),
    };
    let consumer = b.consume();
    let mut samples = 0;
    let transfers = async {
        // Another track delivers for several waits before the edge shows up.
        for _ in 0..30 {
            tokio::time::sleep(Duration::from_millis(10)).await;
            *payload.lock().await += 1;
        }
        late.write_frame(Frame::new(
            Timestamp::from_nanos(30).unwrap(),
            b"test".as_slice(),
        ))
        .unwrap();
    };
    let read = window.read(&consumer, "t/late", 4, |_, _| {
        samples += 1;
        Ok(())
    });
    let (found, ()) = tokio::join!(read, transfers);
    assert!(found.unwrap());
    assert_eq!(samples, 1);

    let _idle = b
        .create_track(
            "t/idle",
            track::Info::default().with_timescale(Timescale::NANO),
        )
        .unwrap();
    assert!(
        !window
            .read(&consumer, "t/idle", 4, |_, _| Ok(()))
            .await
            .unwrap()
    );
}
