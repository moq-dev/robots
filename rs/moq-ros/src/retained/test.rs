use super::*;

#[test]
fn no_ring_evicts_by_bytes_before_depth_and_reclaims_departed_writers() {
    // Leave six bytes of the shared cap for this topic.
    let mut used = BYTES - 6;
    let mut topic = Retained::new();
    let a = [1; 16];
    let b = [2; 16];
    for (id, sn, payload) in [(a, 1, "a"), (a, 2, "bb"), (b, 1, "ccc"), (a, 3, "ddd")] {
        assert!(
            topic
                .insert(
                    &mut used,
                    id,
                    4,
                    sn,
                    Bytes::from_static(payload.as_bytes()),
                    |_| Ok(())
                )
                .unwrap()
        );
    }
    assert_eq!(used, BYTES);
    assert_eq!(
        topic.samples().map(Bytes::as_ref).collect::<Vec<_>>(),
        [b"ddd", b"ccc"]
    );
    assert!(
        !topic
            .insert(&mut used, a, 4, 2, Bytes::from_static(b"z"), |_| Ok(()))
            .unwrap()
    );
    assert!(
        topic
            .insert(&mut used, a, 4, 4, Bytes::from_static(b"zzzz"), |_| Ok(()))
            .is_err()
    );
    assert_eq!(used, BYTES);
    assert!(topic.contains(&a, 3));
    topic.prune(&BTreeSet::from([a]), &mut used);
    assert_eq!(used, BYTES - 3);
    assert!(
        topic
            .insert(&mut used, a, 4, 2, Bytes::from_static(b"old"), |_| Ok(()))
            .unwrap()
    );
    assert_eq!(
        topic.samples().map(Bytes::as_ref).collect::<Vec<_>>(),
        [b"old", b"ddd"]
    );
    topic.prune(&BTreeSet::new(), &mut used);
    assert_eq!(used, BYTES - 6);
}

#[test]
fn rejected_ring_preparation_does_not_evict_the_previous_group() {
    let mut used = 0;
    let mut topic = Retained::new();
    let writer = [1; 16];
    assert!(
        topic
            .insert(&mut used, writer, 1, 1, Bytes::from_static(b"old"), |_| Ok(
                ()
            ))
            .unwrap()
    );
    assert!(
        topic
            .insert(
                &mut used,
                writer,
                1,
                2,
                Bytes::from_static(b"next"),
                |size| {
                    assert_eq!(size, 4);
                    Err(crate::CliError::Session("full".into()))
                }
            )
            .is_err()
    );
    assert_eq!(used, 3);
    assert!(topic.contains(&writer, 1));
}

#[test]
fn corrupt_totals_never_create_capacity_or_replay_departed_samples() {
    let mut topic = Retained::new();
    let mut used = 0;
    let writer = [1; 16];
    topic
        .insert(&mut used, writer, 1, 1, Bytes::from_static(b"old"), |_| {
            Ok(())
        })
        .unwrap();
    for mut corrupt in [2, BYTES + 1, u64::MAX] {
        assert!(
            topic
                .insert(
                    &mut corrupt,
                    writer,
                    1,
                    2,
                    Bytes::from_static(b"x"),
                    |_| unreachable!()
                )
                .is_err()
        );
        assert!(topic.contains(&writer, 1));
    }
    used = 2;
    topic.prune(&BTreeSet::new(), &mut used);
    assert_eq!(topic.samples().count(), 0);
    assert!(
        Retained::new()
            .insert(
                &mut used,
                writer,
                1,
                1,
                Bytes::from_static(b"x"),
                |_| unreachable!()
            )
            .is_err()
    );
}
