use ros_bridge::*;
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ptr;

struct FailAlloc;
thread_local! { static FAIL_ALLOCATIONS: Cell<bool> = const { Cell::new(false) }; }
unsafe impl GlobalAlloc for FailAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if FAIL_ALLOCATIONS.with(Cell::get) {
            ptr::null_mut()
        } else {
            unsafe { System.alloc(layout) }
        }
    }
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) }
    }
}
#[global_allocator]
static ALLOCATOR: FailAlloc = FailAlloc;

#[test]
fn paths_are_bounded_and_fail_closed() {
    assert!(!check_path(&[]).valid);
    assert!(check_path(&[b'a']).valid);
    assert!(check_path(b"a%2Fb").valid);
    assert!(!check_path(b"fleet/../other//ros").valid);
    assert!(!check_path(b"a\\q").valid);
    assert_eq!(escape_topic(b"/"), "%2F");
    assert_eq!(unescape_topic(b"%2F"), "/");
    assert!(unescape_topic(b"%2Fcamera%2Fimage").len() > 0);
    assert_eq!(unescape_topic(b"%2fcamera"), "");
    assert_eq!(broadcast_path(b"fleet/bot-42"), "fleet/bot-42/ros");
    assert_eq!(broadcast_path(b""), "ros");
    assert_eq!(track_path(b"", b"/scan"), "ros/t/%2Fscan");
    assert_eq!(track_path(b"/bad", b"/scan"), "");
    assert_eq!(service_path(b"", b"/srv"), ".ros/srv/%2Fsrv");
    assert_eq!(camera_path(b"", b"front"), "cam/front.hang");
    assert_eq!(
        command_path(b"", 7, b"operator"),
        ".ros/cmd/rank-7/operator"
    );
    assert_eq!(unranked_command_path(b"", b"operator"), ".ros/cmd/operator");
    assert_eq!(unranked_command_path(b"fleet/bot-42", b"rank-255"), "");
    assert_eq!(command_path(b"", 0, b"rank-5"), "");
    assert!(!parse_command_path(b"rank-0/operator").valid);
    assert_eq!(escape_topic("café".as_bytes()), "caf%C3%A9");
    assert_eq!(unescape_topic(b"caf%C3%A9"), "café");
    assert_eq!(broadcast_path("café".as_bytes()), "café/ros");
    assert_eq!(track_path(b"../evil", b"/scan"), "");
    assert_eq!(action_path(b"", b"/do"), ".ros/act/%2Fdo");
    assert_eq!(publish_path(b"", b"/out"), ".ros/pub/%2Fout");
    assert_eq!(escape_topic(&[b'/'; 2000]), "");
    assert_eq!(broadcast_path(&[b'a'; 4096]), "");
    assert_eq!(parse_command_path(b"rank-7/operator").rank, 7);
    assert!(!parse_command_path(b"rank-300/operator").valid);
    assert!(!parse_command_path(b"rank-7/a/b").valid);
    assert!(!parse_command_path(b"rank-7/../x").valid);
    assert!(!parse_command_path(b"rank-7/%zz").valid);
    let huge = [0u8; 4097];
    assert_eq!(escape_topic(&huge), "");
    assert_eq!(unescape_topic(&huge), "");
}
#[test]
fn allocating_paths_fail_closed_on_oom() {
    FAIL_ALLOCATIONS.with(|flag| flag.set(true));
    assert_eq!(escape_topic(b"/scan"), "");
    assert_eq!(unescape_topic(b"%2Fscan"), "");
    assert_eq!(track_path(b"fleet", b"/scan"), "");
    assert_eq!(camera_path(b"fleet", b"front"), "");
    FAIL_ALLOCATIONS.with(|flag| flag.set(false));
}

#[test]
fn qos_preserves_control_priority_and_latching() {
    let lease = policy(
        Reliability::BestEffort,
        Durability::Volatile,
        TopicClass::Lease,
        10,
        10,
    );
    assert_eq!(lease.priority, 127);
    assert!(lease.reliable && lease.latched && lease.kind == TrackKind::LatchedSnapshot);
    let cmd = policy(
        Reliability::Reliable,
        Durability::Volatile,
        TopicClass::CmdVel,
        1201,
        0,
    );
    assert_eq!(cmd.priority, 120);
    assert_eq!(cmd.kind, TrackKind::Descending);
    let tf = policy(
        Reliability::Reliable,
        Durability::Volatile,
        TopicClass::Transform,
        1,
        1,
    );
    assert_eq!(tf.kind, TrackKind::Ascending);
    let static_tf = policy(
        Reliability::Reliable,
        Durability::TransientLocal,
        TopicClass::Transform,
        1,
        10,
    );
    assert_eq!(static_tf.kind, TrackKind::LatchedSnapshot);
    assert!(static_tf.latched);
    assert!(snapshot_within_bounds(
        SnapshotBounds {
            writers: 2,
            frames: 4,
            bytes: 100
        },
        2,
        4,
        100
    ));
    assert!(!snapshot_within_bounds(
        SnapshotBounds {
            writers: 3,
            frames: 4,
            bytes: 100
        },
        2,
        4,
        100
    ));
    let kept = snapshot_add(
        SnapshotBounds {
            writers: 1,
            frames: 1,
            bytes: 10,
        },
        2,
        20,
        2,
        2,
        4,
        100,
    );
    assert!(kept.accepted);
    let rejected = snapshot_add(kept.snapshot, 2, 20, 2, 2, 4, 100);
    assert!(!rejected.accepted && rejected.snapshot == kept.snapshot);
    let override_policy = PolicyOverride {
        allowed: true,
        max_age_ms: Some(10),
        max_rate_hz: Some(20),
        priority: Some(42),
        transport: TransportOverride::Datagram,
    };
    let overridden = policy_with_override(lease, override_policy);
    assert_eq!(overridden.kind, TrackKind::LatchedSnapshot);
    assert!(overridden.reliable && overridden.latched);
    assert_eq!(overridden.priority, 127);
    assert_eq!(overridden.max_rate_hz, 0);
    let high_priority = policy_with_override(
        tf,
        PolicyOverride {
            allowed: true,
            max_age_ms: Some(10),
            max_rate_hz: Some(20),
            priority: Some(200),
            transport: TransportOverride::Inherit,
        },
    );
    assert_eq!(high_priority.priority, 126);
    assert_eq!(high_priority.max_rate_hz, tf.max_rate_hz);
    let reliable_other = policy(
        Reliability::Reliable,
        Durability::Volatile,
        TopicClass::Other,
        1,
        0,
    );
    let reliable_other_override = policy_with_override(
        reliable_other,
        PolicyOverride {
            allowed: true,
            max_age_ms: Some(10),
            max_rate_hz: Some(20),
            priority: None,
            transport: TransportOverride::Inherit,
        },
    );
    assert_eq!(reliable_other_override.max_rate_hz, 20);
    assert_eq!(reliable_other_override.max_age_ms, 10);
    assert!(
        !policy_with_override(
            lease,
            PolicyOverride {
                allowed: false,
                max_age_ms: None,
                max_rate_hz: None,
                priority: None,
                transport: TransportOverride::Inherit,
            }
        )
        .allowed
    );
    assert!(prefix_matches(b"/scan/raw", b"/scan"));
    assert!(!prefix_matches(b"/scanner", b"/scan"));
    assert!(!prefix_matches(b"/scan", b""));
    let oversize = snapshot_add(
        SnapshotBounds {
            writers: 0,
            frames: 0,
            bytes: 0,
        },
        5,
        101,
        2,
        2,
        4,
        100,
    );
    assert!(!oversize.accepted);
    let oversize_replace = snapshot_replace(
        SnapshotBounds {
            writers: 1,
            frames: 1,
            bytes: 10,
        },
        1,
        10,
        5,
        101,
        2,
        1,
        4,
        100,
    );
    assert!(!oversize_replace.accepted);
    let replaced = snapshot_replace(kept.snapshot, 2, 20, 3, 30, 4, 4, 4, 100);
    assert!(replaced.accepted && replaced.snapshot.frames == 4 && replaced.snapshot.bytes == 40);
    let slot = WriterSlot {
        gid: 7,
        frames: 4,
        bytes: 40,
        live: true,
    };
    let updated = writer_update(replaced.snapshot, slot, 7, 1, 10, 4, 2, 4, 100);
    assert!(updated.accepted && updated.snapshot.frames == 1 && updated.snapshot.bytes == 10);
    assert_eq!(
        snapshot_remove(kept.snapshot, 2, 20),
        SnapshotBounds {
            writers: 1,
            frames: 1,
            bytes: 10
        }
    );
}

#[test]
fn lease_fences_rank_epoch_and_dead_man() {
    let empty = empty_lease(100);
    let first = claim(empty, 7, 5, 9, Some(0), None, 10);
    assert!(first.accepted);
    assert_eq!(first.state.owner_rank, 5);
    assert_eq!(first.state.lease_epoch, 1);
    let lowered = claim(empty_lease(100), 8, 5, 2, None, None, 10);
    assert!(lowered.accepted);
    assert_eq!(lowered.state.owner_rank, 2);
    let fenced_again = claim(
        first.state,
        7,
        5,
        1,
        Some(first.state.lease_epoch),
        None,
        20,
    );
    assert!(fenced_again.accepted && fenced_again.emit_zero_twist);
    assert_eq!(fenced_again.event, LeaseEvent::Claim);
    assert_eq!(fenced_again.state.lease_epoch, first.state.lease_epoch + 1);
    let expired_takeover = claim(
        first.state,
        8,
        9,
        9,
        Some(first.state.lease_epoch),
        None,
        111,
    );
    assert!(!expired_takeover.accepted && expired_takeover.state.estop);
    assert_eq!(expired_takeover.event, LeaseEvent::Timeout);
    let low_payload = claim(empty_lease(100), 11, 9, 2, Some(0), None, 1);
    let low_payload_timeout = timeout(low_payload.state, 102);
    assert_eq!(low_payload_timeout.state.estop_rank, 9);
    assert!(!claim(first.state, 8, 4, 4, Some(0), None, 11).accepted);
    assert!(!claim(first.state, 8, 9, 9, Some(0), None, 11).accepted);
    assert!(
        !claim(
            first.state,
            8,
            9,
            9,
            Some(first.state.lease_epoch + 1),
            None,
            11
        )
        .accepted
    );
    let beat = heartbeat(first.state, 7, None, None, 20);
    assert_eq!(beat.state.lease_epoch, 1);
    let supervisor = estop(beat.state, 99, 10, 21);
    assert!(supervisor.accepted && supervisor.emit_zero_twist);
    assert!(!admit_cmd_at(
        supervisor.state,
        7,
        5,
        supervisor.state.lease_epoch,
        21
    ));
    let repeated = estop(supervisor.state, 99, 10, 22);
    assert!(repeated.accepted && repeated.emit_zero_twist);
    assert_eq!(repeated.state.lease_epoch, supervisor.state.lease_epoch + 1);
    let stopped = timeout(beat.state, 121);
    assert!(stopped.accepted && stopped.state.estop && stopped.emit_zero_twist);
    assert_eq!(stopped.state.estop_rank, 5);
    assert!(!clear_estop(stopped.state, 9, 4, Some(stopped.state.lease_epoch), 122).accepted);
    let clear = clear_estop(stopped.state, 9, 5, Some(stopped.state.lease_epoch), 123);
    assert!(clear.accepted && !clear.state.estop);
    assert_eq!(clear.state.owner, 0);
    assert_eq!(clear.state.estop_rank, 0);
    let held = claim(clear.state, 9, 3, 1, None, None, 124);
    assert!(held.accepted);
    let released = release(held.state, 9, None, None, 125);
    assert!(released.accepted && released.emit_zero_twist);
    assert!(!admit_cmd_at(
        released.state,
        9,
        1,
        released.state.lease_epoch,
        125
    ));
    assert!(!claim(released.state, 0, 9, 9, None, None, 126).accepted);
}

#[test]
fn disconnect_latches_owner_rank() {
    let first = claim(empty_lease(100), 4, 7, 7, Some(0), None, 1);
    let lost = disconnect(first.state, 4, 2);
    assert!(lost.accepted && lost.emit_zero_twist);
    assert_eq!(lost.state.estop_rank, 7);
    for epoch in [None, Some(first.state.lease_epoch)] {
        let refused = clear_estop(lost.state, 5, 7, epoch, 3);
        assert!(!refused.accepted && !refused.state_changed && !refused.emit_zero_twist);
        assert!(refused.state == lost.state);
    }
    let current = Some(lost.state.lease_epoch);
    assert!(!clear_estop(lost.state, 5, 6, current, 3).accepted);
    assert!(clear_estop(lost.state, 5, 7, current, 3).accepted);
}

#[test]
fn randomized_lease_sequences_never_admit_estop_motion() {
    fn fold_digest(digest: u64, result: LeaseResult, admitted: bool) -> u64 {
        let mut value = digest
            .wrapping_mul(6364136223846793005)
            .wrapping_add(result.accepted as u64 + (result.emit_zero_twist as u64) * 2);
        value ^= result.state.lease_epoch;
        value = value.rotate_left(11);
        value ^= result.state.owner;
        value = value.wrapping_add((result.state.owner_rank as u64) << 8);
        value = value.wrapping_add((result.state.verified_owner_rank as u64) << 16);
        value = value.wrapping_add((result.state.estop_rank as u64) << 24);
        value = value.wrapping_add((result.state.estop as u64) << 40);
        value ^ ((admitted as u64) << 41)
    }

    let mut state = empty_lease(17);
    let mut digest = 0x0123_4567_89ab_cdefu64;
    let first = claim(state, 1, 5, 5, Some(0), None, 0);
    digest = fold_digest(
        digest,
        first,
        admit_cmd_at(
            first.state,
            1,
            first.state.owner_rank,
            first.state.lease_epoch,
            0,
        ),
    );
    state = first.state;
    let beat = heartbeat(state, 1, None, None, 1);
    digest = fold_digest(
        digest,
        beat,
        admit_cmd_at(
            beat.state,
            1,
            beat.state.owner_rank,
            beat.state.lease_epoch,
            1,
        ),
    );
    state = beat.state;
    let lost = disconnect(state, 1, 2);
    digest = fold_digest(
        digest,
        lost,
        admit_cmd_at(
            lost.state,
            1,
            lost.state.owner_rank,
            lost.state.lease_epoch,
            2,
        ),
    );
    state = lost.state;
    let mut seed = 0x1234_5678_9abc_def0u64;
    for now in 3..131u64 {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        let operator = ((seed >> 32) % 4) + 1;
        let rank = ((seed >> 8) & 0xff) as u8;
        let result = match (seed >> 16) % 6 {
            0 => claim(
                state,
                operator,
                rank,
                rank,
                Some(state.lease_epoch),
                None,
                now,
            ),
            1 => heartbeat(state, operator, None, None, now),
            2 => estop(state, operator, rank, now),
            3 => timeout(state, now),
            4 => {
                if state.estop {
                    clear_estop(
                        state,
                        operator,
                        state.estop_rank,
                        Some(state.lease_epoch),
                        now,
                    )
                } else {
                    release(state, operator, None, None, now)
                }
            }
            _ => disconnect(state, operator, now),
        };
        let admitted = admit_cmd_at(
            result.state,
            operator,
            result.state.owner_rank,
            result.state.lease_epoch,
            now,
        );
        digest = fold_digest(digest, result, admitted);
        if result.accepted || result.state_changed {
            match result.event {
                LeaseEvent::Heartbeat | LeaseEvent::Noop => {
                    assert_eq!(result.state.lease_epoch, state.lease_epoch)
                }
                _ => assert!(result.state.lease_epoch > state.lease_epoch),
            }
            state = result.state;
        }
        assert!(
            !admit_cmd_at(state, operator, rank, state.lease_epoch, now)
                || (!state.estop && state.owner == operator)
        );
        if state.estop {
            assert!(!admit_cmd_at(
                state,
                state.owner,
                state.owner_rank,
                state.lease_epoch,
                now
            ));
        }
    }
    assert_eq!(digest, 0x989b_b723_d4a1_6818);
}

const PREFIX_BUILDERS: [fn(&[u8]) -> String; 8] = [
    broadcast_path,
    |prefix| track_path(prefix, b"/scan"),
    |prefix| service_path(prefix, b"/srv"),
    |prefix| action_path(prefix, b"/do"),
    |prefix| publish_path(prefix, b"/out"),
    |prefix| camera_path(prefix, b"front"),
    |prefix| command_path(prefix, 7, b"operator"),
    |prefix| unranked_command_path(prefix, b"operator"),
];

#[test]
fn hostile_prefixes_fail_closed_in_every_builder() {
    let hostile: [&[u8]; 28] = [
        b"fleet/%2e%2e/other",
        b"fleet/%2E%2E/other",
        b"fleet/%2e/bot",
        b"fleet/.%2e/bot",
        b"fleet/a%2fb",
        b"fleet/a%2Fb",
        b"fleet/a%5cb",
        b"fleet/a%5Cb",
        b"fleet/%00/bot",
        b"fleet/%1f/bot",
        b"fleet/%7f/bot",
        b"fleet/%7F/bot",
        b"fleet/\x00/bot",
        b"fleet/\x7f/bot",
        b"fleet/%ff/bot",
        b"fleet/%C3/bot",
        b"fleet/%C0%AF/bot",
        b"fleet/%ED%A0%80/bot",
        b"fleet/\xff/bot",
        b"fleet/\xc3%A9/bot",
        b"fleet/%",
        b"fleet/%2",
        b"fleet/%zz",
        b"fleet/../bot",
        b"fleet/./bot",
        b"fleet//bot",
        b"/fleet",
        b"fleet/",
    ];
    for build in PREFIX_BUILDERS {
        for prefix in hostile {
            assert_eq!(build(prefix), "", "{}", prefix.escape_ascii());
        }
        for prefix in [
            "fleet/bot-42",
            "caf%C3%A9/bot",
            "café",
            "v1.2/...",
            "a%252e",
        ] {
            assert!(build(prefix.as_bytes()).starts_with(prefix), "{prefix}");
        }
    }
}

#[test]
fn paths_reject_encoded_controls_but_keep_canonical_separators() {
    for byte in 0..=0x7fu8 {
        let control = byte < 0x20 || byte == 0x7f;
        for path in [format!("a/%{byte:02x}b"), format!("a/%{byte:02X}b")] {
            assert_eq!(check_path(path.as_bytes()).valid, !control, "{path}");
        }
        if control {
            assert!(check_path(&[b'a', byte]).error == PathError::ControlChar);
            assert_eq!(escape_topic(&[b'/', byte]), "");
            assert_eq!(unescape_topic(&[b'a', byte]), "");
            assert_eq!(unescape_topic(format!("%{byte:02X}").as_bytes()), "");
        }
    }
    assert_eq!(service_path(b"", b"/a/b"), ".ros/srv/%2Fa%2Fb");
    assert_eq!(action_path(b"", b"/a/b"), ".ros/act/%2Fa%2Fb");
    assert_eq!(publish_path(b"", b"/a/b"), ".ros/pub/%2Fa%2Fb");
    assert!(!parse_command_path(b"rank-7/%FF").valid);
    let deep = |segments: usize| vec!["a"; segments].join("/");
    assert_eq!(check_path(deep(32).as_bytes()).segments, 32);
    assert!(check_path(deep(33).as_bytes()).error == PathError::TooDeep);
    assert!(check_path(&[b'a'; 4096]).valid);
    assert!(check_path(&[b'a'; 4097]).error == PathError::TooLong);
}

/// Decide `check_path` a second way, by splitting and decoding whole segments with the standard library.
fn oracle(path: &[u8]) -> bool {
    fn decode(mut bytes: &[u8]) -> Option<Vec<u8>> {
        let mut out = Vec::new();
        while let Some((&byte, rest)) = bytes.split_first() {
            bytes = rest;
            if byte == b'%' {
                let digits = rest.get(..2)?;
                if !digits.iter().all(u8::is_ascii_hexdigit) {
                    return None;
                }
                out.push(u8::from_str_radix(std::str::from_utf8(digits).ok()?, 16).ok()?);
                bytes = &rest[2..];
            } else {
                out.push(byte);
            }
        }
        Some(out)
    }
    std::str::from_utf8(path).is_ok()
        && !path.contains(&b'\\')
        && path.split(|byte| *byte == b'/').count() <= 32
        && path.split(|byte| *byte == b'/').all(|segment| {
            !matches!(segment, b"" | b"." | b"..")
                && decode(segment).is_some_and(|text| {
                    std::str::from_utf8(&text).is_ok()
                        && !text.iter().any(|byte| byte.is_ascii_control())
                })
        })
}

fn next(seed: &mut u64) -> u64 {
    *seed ^= *seed << 13;
    *seed ^= *seed >> 7;
    *seed ^= *seed << 17;
    *seed
}

#[test]
fn check_path_matches_a_decoding_oracle() {
    const PIECES: [&[u8]; 24] = [
        b"a",
        b"/",
        b".",
        b"..",
        b"%",
        b"%2",
        b"%2F",
        b"%2e",
        b"%00",
        b"%7F",
        b"\x7f",
        b"\\",
        "é".as_bytes(),
        "\u{d7ff}".as_bytes(),
        "\u{10ffff}".as_bytes(),
        b"%C3",
        b"%A9",
        b"%E0%A0%80",
        b"%ED%A0%80",
        b"%F4%8F%BF%BF",
        b"%F4%90%80%80",
        b"\xc3",
        b"\xa9",
        b"%f0%9F%98%80",
    ];
    let (mut seed, mut valid) = (0x9e37_79b9_7f4a_7c15u64, 0);
    for _ in 0..200_000 {
        let mut path = Vec::new();
        for _ in 0..next(&mut seed) % 7 + 1 {
            path.extend_from_slice(PIECES[(next(&mut seed) >> 20) as usize % PIECES.len()]);
        }
        let expected = oracle(&path);
        valid += expected as u32;
        assert_eq!(check_path(&path).valid, expected, "{}", path.escape_ascii());
    }
    assert!(
        valid > 1_000,
        "the generator reached only {valid} valid paths"
    );
    // Every two-byte and three-byte lead, raw and encoded, against the standard library.
    for lead in 0x80..=0xffu8 {
        for second in 0x70..=0xffu8 {
            for tail in [
                &[][..],
                &[0x80],
                &[0x80, 0x80],
                &[0xbf, 0xbf],
                &[0x80, 0x7e],
            ] {
                let raw = [&[lead, second], tail].concat();
                let encoded: String = raw.iter().map(|byte| format!("%{byte:02X}")).collect();
                assert_eq!(check_path(&raw).valid, oracle(&raw), "{encoded}");
                assert_eq!(
                    check_path(encoded.as_bytes()).valid,
                    oracle(encoded.as_bytes()),
                    "{encoded}"
                );
            }
        }
    }
}

#[test]
fn transport_override_moves_only_unlatched_tracks() {
    let base = |class, durability| policy(Reliability::BestEffort, durability, class, 5000, 1);
    let with = |base, transport| {
        policy_with_override(
            base,
            PolicyOverride {
                allowed: true,
                max_age_ms: None,
                max_rate_hz: None,
                priority: None,
                transport,
            },
        )
    };
    let sensor = base(TopicClass::Sensor, Durability::Volatile);
    assert!(with(sensor, TransportOverride::Inherit) == sensor);
    let datagram = with(sensor, TransportOverride::Datagram);
    assert!(datagram.kind == TrackKind::Datagram && !datagram.reliable && !datagram.latched);
    let reliable = with(sensor, TransportOverride::Reliable);
    assert!(reliable.kind == TrackKind::Ascending && reliable.reliable && !reliable.latched);
    let latched = base(TopicClass::Sensor, Durability::TransientLocal);
    let lease = base(TopicClass::Lease, Durability::Volatile);
    for transport in [
        TransportOverride::Inherit,
        TransportOverride::Datagram,
        TransportOverride::Reliable,
    ] {
        assert!(with(latched, transport) == latched);
        assert!(with(lease, transport) == lease);
    }
}

#[test]
fn prefix_matches_fails_closed_on_empty_grants() {
    for topic in [&b""[..], b"/", b"/cmd_vel", b"/scan/raw"] {
        assert!(!prefix_matches(topic, b""));
    }
    assert!(prefix_matches(b"/cmd_vel", b"/"));
    assert!(prefix_matches(b"/scan/raw", b"/scan/"));
    assert!(!prefix_matches(b"/scan", b"/scan/"));
}

#[test]
fn snapshot_accounting_rejects_underflow() {
    let snapshot = SnapshotBounds {
        writers: 2,
        frames: 5,
        bytes: 50,
    };
    let replace = |snapshot, frames, bytes, max_writers| {
        snapshot_replace(snapshot, frames, bytes, 1, 10, 0, max_writers, 100, 1000)
    };
    let accepted = replace(snapshot, 5, 50, 2);
    assert!(accepted.accepted);
    assert_eq!(accepted.snapshot.frames, 1);
    for rejected in [
        replace(snapshot, 6, 50, 2),
        replace(snapshot, 5, 51, 2),
        replace(snapshot, 5, 50, 1),
    ] {
        assert!(!rejected.accepted && rejected.snapshot == snapshot);
    }
    let empty = SnapshotBounds {
        writers: 0,
        frames: 5,
        bytes: 50,
    };
    let rejected = replace(empty, 0, 0, 2);
    assert!(!rejected.accepted && rejected.snapshot == empty);
    let slot = WriterSlot {
        gid: 7,
        frames: 6,
        bytes: 50,
        live: true,
    };
    assert!(!writer_update(snapshot, slot, 7, 1, 10, 0, 2, 100, 1000).accepted);
    assert!(!snapshot_upsert(snapshot, 7, 7, 6, 50, 1, 10, 0, 2, 100, 1000).accepted);
    let added = snapshot_add(snapshot, 3, 30, 0, 3, 100, 1000);
    assert!(added.accepted && snapshot_remove(added.snapshot, 3, 30) == snapshot);
}

#[test]
fn regressed_clocks_never_rewind_or_suppress_a_stop() {
    let claimed = claim(empty_lease(100), 7, 5, 5, None, None, 1000).state;
    let state = heartbeat(claimed, 7, None, None, 1050).state;
    let epoch = state.lease_epoch;
    for now in [0, 1000, 1049] {
        for result in [
            heartbeat(state, 7, None, None, now),
            claim(state, 7, 5, 5, None, None, now),
            claim(state, 8, 9, 9, Some(epoch), None, now),
            timeout(state, now),
        ] {
            assert!(!result.accepted && !result.state_changed && result.state == state);
        }
        assert!(!admit_cmd_at(state, 7, 5, epoch, now));
        for (result, event, latched) in [
            (disconnect(state, 7, now), LeaseEvent::Disconnect, true),
            (estop(state, 9, 9, now), LeaseEvent::Estop, true),
            (
                release(state, 7, None, None, now),
                LeaseEvent::Release,
                false,
            ),
        ] {
            assert!(result.accepted && result.emit_zero_twist && result.event == event);
            assert!(result.state.owner == 0 && result.state.estop == latched);
            assert_eq!(result.state.last_heartbeat, 1050);
            assert_eq!(result.state.changed_at, 1050);
            assert!(!admit_cmd_at(
                result.state,
                7,
                5,
                result.state.lease_epoch,
                now
            ));
        }
    }
    assert!(admit_cmd_at(state, 7, 5, epoch, 1050));
    let stopped = disconnect(state, 7, 1060).state;
    let epoch = Some(stopped.lease_epoch);
    assert!(!clear_estop(stopped, 9, 9, epoch, 1059).accepted);
    assert!(clear_estop(stopped, 9, 9, epoch, 1060).accepted);
}

#[test]
fn randomized_clocks_keep_leases_monotonic() {
    let mut seed = 0x0dd0_5eed_0dd0_5eedu64;
    let (mut state, mut now) = (empty_lease(17), 100u64);
    let (mut admissions, mut regressions, mut clamped) = (0, 0, 0);
    for _ in 0..200_000 {
        let roll = next(&mut seed);
        now = if roll & 15 == 0 {
            now.saturating_sub((roll >> 4) % 40)
        } else {
            now + (roll >> 4) % 6
        };
        let operator = (roll >> 20) % 3 + 1;
        let rank = ((roll >> 24) % 8) as u8;
        let kind = (roll >> 32) % 8;
        let result = match kind {
            0 | 1 => claim(state, operator, rank, rank, None, None, now),
            2 | 3 => heartbeat(state, operator, None, None, now),
            4 => estop(state, operator, rank, now),
            5 => timeout(state, now),
            6 if state.estop => clear_estop(state, operator, 255, Some(state.lease_epoch), now),
            6 => release(state, operator, None, None, now),
            _ => disconnect(state, operator, now),
        };
        assert!(result.state.last_heartbeat >= state.last_heartbeat);
        let regressed = now < state.last_heartbeat;
        let stops = kind == 4 || (kind == 6 && !state.estop) || kind == 7;
        if regressed && !stops {
            regressions += 1;
            assert!(!result.accepted && result.state == state);
        }
        if stops && (kind == 4 || (state.owner != 0 && state.owner == operator)) {
            clamped += regressed as u32;
            assert!(result.accepted && result.emit_zero_twist);
            assert_eq!(result.state.last_heartbeat, now.max(state.last_heartbeat));
        }
        state = result.state;
        let admitted = admit_cmd_at(state, operator, state.owner_rank, state.lease_epoch, now);
        admissions += admitted as u32;
        assert!(
            !admitted || (!state.estop && state.owner == operator && now >= state.last_heartbeat)
        );
    }
    assert!(
        admissions > 1_000 && regressions > 1_000 && clamped > 1_000,
        "{admissions} admissions, {regressions} refusals, {clamped} clamped stops"
    );
}

#[test]
fn longest_paths_fit_a_small_stack() {
    let check = || {
        assert!(check_path(&[b'a'; 4096]).valid);
        assert!(check_path("%2F".repeat(1365).as_bytes()).valid);
        assert_eq!(unescape_topic(&[b'a'; 4096]).len(), 4096);
        assert_eq!(unescape_topic("%2F".repeat(1365).as_bytes()).len(), 1365);
        assert_eq!(broadcast_path(&[b'a'; 4079]).len(), 4083);
        assert_eq!(parse_command_path(&[b'a'; 4096]).operator_bytes, 4096);
        assert!(!parse_command_path(format!("rank-{}/a", "0".repeat(4000)).as_bytes()).valid);
        assert!(!parse_command_path(format!("rank-{}/a", "1".repeat(4000)).as_bytes()).valid);
    };
    let thread = std::thread::Builder::new().stack_size(128 * 1024);
    thread.spawn(check).unwrap().join().unwrap();
}

#[test]
fn grant_and_epoch_fences_precede_expiry_and_survive_reordering() {
    fn rejected(state: Lease, result: LeaseResult) {
        assert_eq!(
            result,
            LeaseResult {
                state,
                accepted: false,
                state_changed: false,
                emit_zero_twist: false,
                event: LeaseEvent::Rejected,
            }
        );
    }
    let empty = empty_lease(10);
    let id = Some(u64::MAX);
    rejected(empty, claim(empty, 7, 5, 5, None, Some(0), 0));
    let held = claim(empty, 7, 5, 5, Some(0), id, 1).state;
    assert_eq!(held.grant_id, u64::MAX);
    assert!(admit_cmd_at(held, 7, 5, 1, 2));
    assert!(!admit_cmd_at(held, 7, 6, 1, 2));
    for now in [2, 12] {
        for (epoch, grant) in [
            (None, None),
            (None, Some(0)),
            (None, Some(1)),
            (Some(0), id),
            (Some(1), Some(1)),
        ] {
            rejected(held, release(held, 7, epoch, grant, now));
            rejected(held, heartbeat(held, 7, epoch, grant, now));
        }
        rejected(held, release(held, 8, None, id, now));
        rejected(held, claim(held, 7, 5, 5, None, Some(0), now));
        rejected(held, claim(held, 7, 5, 5, Some(0), Some(1), now));
    }
    let beat = heartbeat(held, 7, Some(1), id, 3);
    assert!(beat.accepted);
    assert_eq!(
        beat.state,
        Lease {
            last_heartbeat: 3,
            ..held
        }
    );
    for (operator, rank) in [(7, 5), (7, 6), (8, 6)] {
        let next = claim(held, operator, rank, rank, Some(1), Some(1), 2);
        assert!(next.accepted && next.emit_zero_twist);
        assert_eq!(next.state.grant_id, 1);
        rejected(next.state, release(next.state, 7, None, id, 3));
        rejected(next.state, heartbeat(next.state, 7, None, id, 3));
    }
    for ended in [
        release(held, 7, None, id, 2),
        release(held, 7, Some(1), id, 12),
        disconnect(held, 7, 0),
        timeout(held, 12),
        estop(held, 9, 8, 2),
    ] {
        assert!(ended.accepted && ended.state_changed && ended.emit_zero_twist);
        let state = ended.state;
        assert_eq!((state.owner, state.grant_id, state.lease_epoch), (0, 0, 2));
        rejected(state, release(state, 7, None, id, 13));
        rejected(state, claim(state, 7, 5, 5, Some(0), id, 13));
        if state.estop {
            assert!(state.estop_rank >= 5);
            let clear = clear_estop(state, 7, state.estop_rank, Some(2), 13);
            assert!(clear.accepted && clear.state.grant_id == 0);
            let new = claim(clear.state, 7, 5, 5, Some(3), Some(2), 14).state;
            assert_eq!(new.grant_id, 2);
            rejected(new, release(new, 7, None, id, 15));
        }
    }
    let last = Lease {
        lease_epoch: u64::MAX - 1,
        ..held
    };
    assert_eq!(release(last, 7, None, id, 2).state.lease_epoch, u64::MAX);
    let exhausted = claim(last, 7, 5, 5, None, id, 2).state;
    assert_eq!(exhausted.lease_epoch, u64::MAX);
    rejected(exhausted, release(exhausted, 7, Some(u64::MAX), id, 3));
    rejected(exhausted, claim(exhausted, 7, 5, 5, None, Some(1), 3));
    rejected(exhausted, timeout(exhausted, 13));
    rejected(exhausted, disconnect(exhausted, 7, 3));
    rejected(exhausted, estop(exhausted, 7, 5, 3));
}

#[test]
fn every_rank_and_the_last_broadcast_byte_fit() {
    for rank in 0..=255 {
        let suffix = if rank == 0 {
            "op".to_owned()
        } else {
            format!("rank-{rank}/op")
        };
        assert_eq!(command_path(b"", rank, b"op"), format!(".ros/cmd/{suffix}"));
        let decoded = parse_command_path(suffix.as_bytes());
        assert!(decoded.valid);
        assert_eq!(decoded.rank, rank);
    }
    assert_eq!(
        broadcast_path(&[b'a'; 4092]),
        format!("{}/ros", "a".repeat(4092))
    );
    assert_eq!(broadcast_path(&[b'a'; 4093]), "");
}

#[test]
fn operator_keys_use_standard_fnv1a_without_allocating() {
    FAIL_ALLOCATIONS.with(|flag| flag.set(true));
    let keys = [
        operator_key(""),
        operator_key("foobar"),
        operator_key("robot-é"),
    ];
    FAIL_ALLOCATIONS.with(|flag| flag.set(false));
    assert_eq!(
        keys,
        [0xcbf29ce484222325, 0x85944171f73967e8, 0x27ae41bd015e07d2]
    );
}

#[test]
fn mrpc_fixture_roundtrips_and_refuses_truncations() {
    // This harness builds with rustc alone. The host suites deserialize all
    // JSON fields, including invalid status and lease cases.
    let fixture = include_str!("fixtures/ros_rpc/mrpc.json");
    let valid = fixture.split_once("\"invalid\"").unwrap().0;
    let mut kinds = [false; 9];
    for row in valid.split("\"hex\": \"").skip(1) {
        let hex = row.split_once('"').unwrap().0;
        let bytes = (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
            .collect::<Vec<_>>();
        for end in 0..bytes.len() {
            assert!(decode_frame(&bytes[..end]).is_err());
        }
        FAIL_ALLOCATIONS.with(|flag| flag.set(true));
        let decoded = decode_frame(&bytes);
        FAIL_ALLOCATIONS.with(|flag| flag.set(false));
        let f = decoded.unwrap();
        kinds[usize::from(f.kind) - 1] = true;
        let code = if f.has_status {
            row.split_once("\"code\": \"")
                .unwrap()
                .1
                .split_once('"')
                .unwrap()
                .0
        } else {
            ""
        };
        assert!(decode_status(f.kind, f.has_status, code));
        let encode = || {
            encode_frame(
                f.kind,
                &bytes[f.hash_start..f.hash_end],
                &bytes[f.identity_start..f.identity_end],
                f.epoch,
                &bytes[f.payload_start..f.payload_end],
                &bytes[f.status_start..],
                code,
            )
        };
        assert_eq!(encode().unwrap(), bytes);
        FAIL_ALLOCATIONS.with(|flag| flag.set(true));
        let failed = encode();
        FAIL_ALLOCATIONS.with(|flag| flag.set(false));
        assert_eq!(failed, Err(FrameError::OutOfMemory));
    }
    assert_eq!(kinds, [true; 9]);
    assert!(!decode_status(6, true, "OK"));
    assert!(!decode_status(6, false, "CANCELLED"));
    assert!(decode_status(6, true, "ABORTED"));
}

#[test]
fn mrpc_length_excludes_only_the_length_word() {
    let hash = format!("RIHS01_{}", "0".repeat(64));
    let max = 4 * 1024 * 1024;
    let payload = vec![0; max];
    let encode = |n| {
        encode_frame(
            1,
            hash.as_bytes(),
            b"r",
            u64::MAX,
            &payload[..n],
            b"null",
            "",
        )
    };
    let available = max + 4 - encode(0).unwrap().len();
    let bytes = encode(available).unwrap();
    assert_eq!(bytes.len(), max + 4);
    assert_eq!(decode_frame(&bytes).unwrap().epoch, u64::MAX);
    assert_eq!(encode(available + 1), Err(FrameError::TooLarge));
}

fn hex_bytes(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

#[test]
fn publish_v1_goldens() {
    const STAMP: u64 = (1 << 55) + 123;
    let digest = hex_bytes("df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18");
    let payload = hex_bytes("000100000600000068656c6c6f00");
    for row in include_str!("fixtures/ros_publish/v1.tsv").lines() {
        let (kind, hex) = row.split_once('\t').unwrap();
        let b = hex_bytes(hex);
        match kind.split('/').next().unwrap() {
            "BadSample" => assert!(decode_sample(&b).is_err(), "{kind}"),
            "BadRecord" => assert!(decode_record(&b).is_err(), "{kind}"),
            "Sample" => {
                for end in 0..b.len() - payload.len() + 4 {
                    assert!(decode_sample(&b[..end]).is_err(), "{end}");
                }
                FAIL_ALLOCATIONS.set(true);
                let decoded = decode_sample(&b);
                FAIL_ALLOCATIONS.set(false);
                let s = decoded.unwrap();
                assert_eq!(&b[s.digest_start..s.digest_start + 32], digest);
                assert_eq!(&b[s.identity_start..s.identity_end], b"robot-1");
                assert_eq!(&b[s.payload_start..], payload);
                assert_eq!((s.header.epoch, s.header.deadline), (7, STAMP + 5_000_000));
                let encode = || encode_sample(&digest, b"robot-1", s.header, &payload);
                assert_eq!(encode().unwrap(), b);
                FAIL_ALLOCATIONS.set(true);
                let failed = encode();
                FAIL_ALLOCATIONS.set(false);
                assert_eq!(failed, Err(FrameError::OutOfMemory));
            }
            _ => {
                for end in 0..b.len() {
                    assert!(decode_record(&b[..end]).is_err(), "{kind} {end}");
                }
                FAIL_ALLOCATIONS.set(true);
                let decoded = decode_record(&b);
                FAIL_ALLOCATIONS.set(false);
                let r = decoded.unwrap();
                assert_eq!(r.stamp, STAMP);
                let topic = &b[r.topic_start..];
                assert_eq!(topic, if kind == "Clock" { &b""[..] } else { b"/lamp" });
                match r.record {
                    Record::Clock => assert_eq!(kind, "Clock"),
                    Record::Opening(limit, state) => {
                        assert_eq!(limit, 5_000_000);
                        assert_eq!(kind, format!("Opening/{state:?}"));
                    }
                    Record::Outcome(range) => {
                        assert_eq!((range.first, range.last), ((1 << 53) + 1, u64::MAX));
                        assert_eq!(kind, format!("Outcome/{:?}", range.code));
                    }
                }
                let encode = || encode_record(STAMP, r.record, topic);
                assert_eq!(encode().unwrap(), b);
                FAIL_ALLOCATIONS.set(true);
                let failed = encode();
                FAIL_ALLOCATIONS.set(false);
                assert_eq!(failed, Err(FrameError::OutOfMemory));
            }
        }
    }
}

#[test]
fn publish_maxima_and_overflow() {
    let header = SampleHeader {
        epoch: u64::MAX,
        deadline: u64::MAX,
    };
    let max = 4 * 1024 * 1024;
    let payload = vec![0; max];
    let encode = |n| encode_sample(&[1; 32], &[b'r'; 256], header, &payload[..n]);
    let available = max - 51 - 256;
    let mut full = encode(available).unwrap();
    assert_eq!(full.len(), max);
    assert_eq!(decode_sample(&full).unwrap().payload_start, 307);
    full.push(0);
    assert!(matches!(decode_sample(&full), Err(FrameError::TooLarge)));
    assert_eq!(encode(available + 1), Err(FrameError::TooLarge));
    assert_eq!(
        encode_sample(&[0; 32], &[b'r'; 257], header, &payload),
        Err(FrameError::InvalidFence)
    );
    assert_eq!(
        encode_sample(&[0; 31], b"r", header, &payload),
        Err(FrameError::InvalidHash)
    );
    assert_eq!(
        encode_record(0, Record::Opening(0, Readiness::Ready), b"/lamp"),
        Err(FrameError::Invalid)
    );
    assert_eq!(
        encode_record(0, Record::Clock, b"/lamp"),
        Err(FrameError::Invalid)
    );
    assert_eq!(
        publish_deadline(1, 0, 0, 0, 0),
        Err(DeadlineError::InvalidLimit)
    );
    assert_eq!(
        publish_deadline(1, 0, 1, 0, 2),
        Err(DeadlineError::RoundTripTooLong)
    );
    assert_eq!(
        publish_deadline(u64::MAX, 0, 1, 0, 0),
        Err(DeadlineError::Overflow)
    );
    assert_eq!(publish_deadline(0, 0, 50, u64::MAX, 50), Ok(50));
    assert_eq!(
        estimate_clock(0, u64::MAX),
        ((u64::MAX as u128) * 999 / 1000) as u64
    );
    assert_eq!(estimate_clock(u64::MAX, 1000), u64::MAX);
}

#[test]
fn publish_discovery_uses_canonical_grant_segments() {
    let id = "0123456789abcdef0123456789abcdef";
    let sender = id.as_bytes();
    for (path, segment, results) in [
        (
            samples_path(b"robot", b"/a/b", b"x/y", sender),
            "%2Fa%2Fb",
            false,
        ),
        (results_path(b"robot", b"x/y", sender), ".results", true),
    ] {
        let suffix = format!("{segment}/x%2Fy/{id}");
        assert_eq!(path, format!("robot/.ros/pub/{suffix}"));
        let p = parse_sender_path(&suffix).unwrap();
        assert_eq!(p.results, results);
        assert_eq!(&suffix[p.operator_start..p.sender_start - 1], "x%2Fy");
        assert_eq!(&suffix[p.sender_start..], id);
    }
    for prefix in [
        "%2Fa/%2Eop",
        ".results/.op",
        "%2fa/op",
        "%2Fa/%6Fp",
        "extra/%2Fa/op",
        ".results/op/a",
        "%2Fa/%FF",
    ] {
        assert!(parse_sender_path(&format!("{prefix}/{id}")).is_none());
    }
    for (prefix, op, s) in [
        ("", "op", "a"),
        ("", ".hidden", id),
        ("a%2fb", "op", id),
        ("", "op", "0123456789ABCDEF0123456789ABCDEF"),
    ] {
        assert_eq!(
            samples_path(prefix.as_bytes(), b"/lamp", op.as_bytes(), s.as_bytes()),
            ""
        );
        assert_eq!(
            results_path(prefix.as_bytes(), op.as_bytes(), s.as_bytes()),
            ""
        );
    }
    FAIL_ALLOCATIONS.set(true);
    let path = samples_path(b"", b"/a", b"op", sender);
    let results = results_path(b"", b"op", sender);
    FAIL_ALLOCATIONS.set(false);
    assert_eq!(path, "");
    assert_eq!(results, "");
}

#[test]
fn publish_ranges_conserve_numbers_and_codes() {
    use PublishCode::*;
    let range = |first, last, code| PublishRange { first, last, code };
    let mut pending = range(0, 0, Written);
    let mut expected = vec![(0, Written)];
    let mut actual = Vec::new();
    let mut seed = 9841;
    for _ in 0..1000 {
        let first = pending.last + 1 + next(&mut seed) % 2;
        let last = first + next(&mut seed) % 5;
        let code = if next(&mut seed) % 2 == 0 {
            Written
        } else {
            Skipped
        };
        let update = append_range(pending, range(first, last, code)).unwrap();
        assert_eq!(
            update.flush,
            first > pending.last + 1 || code != pending.code
        );
        if update.flush {
            actual.extend((pending.first..=pending.last).map(|n| (n, pending.code)));
        }
        expected.extend((first..=last).map(|n| (n, code)));
        pending = update.pending;
    }
    actual.extend((pending.first..=pending.last).map(|n| (n, pending.code)));
    assert_eq!(actual, expected);
    let max = range(u64::MAX, u64::MAX, Written);
    assert!(append_range(max, max).is_none());
    assert!(append_range(max, range(0, 1, Skipped)).is_none());
    assert!(append_range(range(1, 2, Skipped), range(2, 3, Written)).is_none());
    assert!(append_range(range(1, 2, Skipped), range(5, 4, Written)).is_none());
}

#[test]
fn publish_stream_matches_oracle() {
    use PublishCode::*;
    let mut seed = 0xbeef;
    let mut last = None;
    let mut lease = PublishLease {
        epoch: 0,
        owner: 0,
        estop: false,
    };
    let mut dispatched = 0;
    let policy = PublishPolicy {
        publishable: true,
        limit: 5_000_000,
    };
    for (name, ty) in [
        ("/cmd_vel", "T"),
        ("/bot/cmd_vel", "T"),
        ("/bot/cmd_vel///", "T"),
        ("/x", "geometry_msgs/msg/Twist"),
        ("/x", "geometry_msgs/msg/TwistStamped"),
    ] {
        assert!(!publishable_topic(name, ty, policy));
    }
    for i in 0..10000 {
        let mut random = || next(&mut seed);
        if random() % 7 == 0 {
            lease.epoch += 1;
            lease.estop = random() % 4 == 0;
            lease.owner = random() % 3;
        }
        let stamp = random() >> 4;
        let elapsed = random() % 600_000_001;
        let ppm = random() % 2001;
        let robot = stamp + elapsed * (999_000 + ppm) / 1_000_000 + random() % 1000;
        let estimate = stamp + elapsed * 999 / 1000;
        assert_eq!(estimate_clock(stamp, elapsed), estimate);
        assert!(estimate <= robot);
        let delay = if random() % 4 == 0 {
            0
        } else {
            random() % 7_000_000
        };
        let rtt = random() % 5_000_001;
        let budget = if delay == 0 {
            policy.limit
        } else {
            (delay + rtt).min(policy.limit)
        };
        assert_eq!(
            publish_deadline(stamp, elapsed, policy.limit, delay, rtt),
            Ok(estimate + budget)
        );
        let deadline = match random() % 6 {
            0 => robot,
            1 => robot + policy.limit + 1,
            2 => robot + policy.limit,
            _ => estimate + budget,
        };
        let header = SampleHeader {
            deadline,
            epoch: lease.epoch + random() % 2,
        };
        let identity = if random() % 6 == 0 { b"old" } else { b"bot" };
        let digest = [(random() % 7 == 0) as u8; 32];
        let policy = PublishPolicy {
            publishable: random() % 8 != 0,
            ..policy
        };
        let number = (i + random() % 16).saturating_sub(8);
        let expected = if !policy.publishable {
            Err(NotPublishable)
        } else if digest != [0; 32] {
            Err(TypeMismatch)
        } else if lease.estop {
            Err(Estop)
        } else if lease.owner == 2 || identity != b"bot" || lease.epoch != header.epoch {
            Err(StaleFence)
        } else if deadline <= robot {
            Err(Expired)
        } else if deadline > robot + policy.limit {
            Err(DeadlineTooFar)
        } else if last.is_some_and(|n| n >= number) {
            Err(Duplicate)
        } else {
            Ok(number)
        };
        let result = admit_publish(
            robot,
            lease,
            b"bot",
            1,
            "/lamp",
            "std_msgs/msg/String",
            &[0; 32],
            policy,
            last,
            number,
            header,
            identity,
            &digest,
        );
        assert_eq!(result, expected);
        if let Ok(n) = result {
            assert!(last.is_none_or(|prev| prev < n));
            dispatched += 1;
            last = Some(n);
        }
    }
    assert!(dispatched > 0);
}
