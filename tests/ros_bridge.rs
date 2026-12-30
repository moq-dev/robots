use ros_bridge::*;

#[test]
fn paths_are_bounded_and_fail_closed() {
    assert!(!check_path(&[]).valid);
    assert!(check_path(&[b'a']).valid);
    assert!(check_path(b"a%2Fb").valid);
    assert!(!check_path(b"fleet/../other//ros").valid);
    assert!(!check_path(b"a\\q").valid);
    assert_eq!(unescape_code(escape_code(b'/')), b'/');
    assert_eq!(unescape_code(escape_code(b'x')), b'x');
    assert_eq!(escape_byte_at(b'/', 0), b'%');
    assert_eq!(escape_byte_at(b'/', 1), b'2');
    assert_eq!(escape_byte_at(b'/', 2), b'F');
    assert_eq!(decode_escape(b'%', b'2', b'F').byte, b'/');
    assert!(decode_escape(b'%', b'2', b'F').valid);
    assert!(!decode_escape(b'%', b'Z', b'F').valid);
    for value in 0..=255u16 {
        let byte = value as u8;
        if byte < 0x20 {
            continue;
        }
        let width = escaped_byte_len(byte);
        if width == 1 {
            assert_eq!(escape_byte_at(byte, 0), byte);
        } else {
            let decoded = decode_escape(
                escape_byte_at(byte, 0),
                escape_byte_at(byte, 1),
                escape_byte_at(byte, 2),
            );
            assert!(decoded.valid);
            assert_eq!(decoded.byte, byte);
        }
    }
    let escaped = escape_topic(b"/camera/image");
    assert!(escaped.valid && escaped.segments == 1 && escaped.bytes > 13);
    assert!(unescape_topic(b"%2Fcamera%2Fimage").valid);
    assert_eq!(parse_command_path(b"rank-7/operator").rank, 7);
    assert!(parse_command_path(b"rank-300/operator").valid == false);
    assert!(broadcast_path(b"fleet/bot-42").valid);
    assert!(track_path(b"fleet/bot-42", b"/scan").valid);
    assert!(command_path(b"fleet/bot-42", 7, b"operator").valid);
    assert!(command_path(b"fleet/bot-42", 0, b"operator").valid);
    assert!(unranked_command_path(b"fleet/bot-42", b"operator").valid);
    assert!(publish_path(b"fleet/bot-42", b"/scan").valid);
    assert!(camera_path(b"fleet/bot-42", b"front").valid);
    assert!(!parse_command_path(b"rank-7/a/b").valid);
    assert!(!parse_command_path(b"rank-7/../x").valid);
    assert!(!parse_command_path(b"rank-7/%zz").valid);
    assert!(!check_segments(4097, 1).valid);
    assert!(!check_segments(2, 33).valid);
    let huge = [0u8; 4097];
    assert!(!check_path(&huge).valid);
    assert!(!check_path_contract(2, 1, false, true, false).valid);
    assert!(!check_path_contract(2, 1, false, false, true).valid);
    assert!(check_segments(7, 2).valid);
}

#[test]
fn demand_edges_conserve_subscriptions() {
    let state = Demand {
        remote_subscribers: 0,
        local_readers: 0,
        local_attached: false,
        remote_attached: false,
        latched: false,
        ring: false,
        origin: DemandOrigin::Local,
        local_pub_advertised: false,
    };
    let (next, actions) = demand_step(state, 1, 1);
    assert!(actions.attach_local && !actions.subscribe_remote);
    let mirrored = Demand {
        origin: DemandOrigin::Remote,
        ..state
    };
    let (remote, remote_actions) = demand_step(mirrored, 1, 1);
    assert!(!remote_actions.attach_local && remote_actions.subscribe_remote);
    assert!(next.local_attached && remote.remote_attached);
    let (gone, _) = demand_step(next, 0, 0);
    assert!(!gone.local_attached && !gone.remote_attached);
}

#[test]
fn latched_and_ring_topics_keep_local_subscription() {
    for state in [
        Demand {
            remote_subscribers: 0,
            local_readers: 0,
            local_attached: false,
            remote_attached: false,
            latched: true,
            ring: false,
            origin: DemandOrigin::Local,
            local_pub_advertised: false,
        },
        Demand {
            remote_subscribers: 0,
            local_readers: 0,
            local_attached: false,
            remote_attached: false,
            latched: false,
            ring: true,
            origin: DemandOrigin::Local,
            local_pub_advertised: false,
        },
    ] {
        let (next, _) = demand_step(state, 0, 0);
        assert!(next.local_attached);
    }
}

#[test]
fn qos_preserves_control_priority_and_latching() {
    let lease = policy(
        Reliability::BestEffort,
        Durability::Volatile,
        TopicClass::Lease,
        10,
    );
    assert_eq!(lease.priority, 127);
    assert!(lease.reliable && lease.latched && lease.kind == TrackKind::LatchedSnapshot);
    let cmd = policy(
        Reliability::Reliable,
        Durability::Volatile,
        TopicClass::CmdVel,
        1201,
    );
    assert_eq!(cmd.priority, 120);
    assert_eq!(cmd.kind, TrackKind::Descending);
    let tf = policy(
        Reliability::Reliable,
        Durability::Volatile,
        TopicClass::Transform,
        1,
    );
    assert_eq!(tf.kind, TrackKind::Ascending);
    let static_tf = policy(
        Reliability::Reliable,
        Durability::TransientLocal,
        TopicClass::Transform,
        1,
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
        4,
        100,
    );
    assert!(kept.accepted);
    let rejected = snapshot_add(kept.snapshot, 2, 20, 2, 4, 100);
    assert!(!rejected.accepted && rejected.snapshot == kept.snapshot);
    let override_policy = PolicyOverride {
        allowed: true,
        max_age_ms: Some(10),
        max_rate_hz: Some(20),
        priority: Some(42),
        force_datagram: true,
        force_reliable: false,
    };
    let overridden = policy_with_override(lease, override_policy);
    assert_eq!(overridden.kind, TrackKind::LatchedSnapshot);
    assert!(overridden.reliable && overridden.latched);
    assert_eq!(overridden.priority, 42);
    assert_eq!(overridden.max_rate_hz, 20);
    assert!(
        !policy_with_override(
            lease,
            PolicyOverride {
                allowed: false,
                max_age_ms: None,
                max_rate_hz: None,
                priority: None,
                force_datagram: false,
                force_reliable: false
            }
        )
        .allowed
    );
    assert!(prefix_matches(b"/scan/raw", b"/scan"));
    assert!(!prefix_matches(b"/scanner", b"/scan"));
    assert!(!topic_allowed(b"/scan/raw", b"/scan", b"/scan/raw"));
    assert!(topic_allowed(b"/scan/raw", b"", b""));
    assert!(topic_allowed(b"/scan/raw", b"/scan", b""));
    assert!(!policy_for_topic(lease, b"/cmd_vel", b"/scan", b"", override_policy).allowed);
    let oversize = snapshot_add(
        SnapshotBounds {
            writers: 0,
            frames: 0,
            bytes: 0,
        },
        5,
        101,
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
        4,
        100,
    );
    assert!(!oversize_replace.accepted);
    let replaced = snapshot_replace(kept.snapshot, 2, 20, 3, 30, 4, 100);
    assert!(replaced.accepted && replaced.snapshot.frames == 4 && replaced.snapshot.bytes == 40);
    let slot = WriterSlot {
        gid: 7,
        frames: 4,
        bytes: 40,
        live: true,
    };
    let updated = writer_update(replaced.snapshot, slot, 7, 1, 10, 2, 4, 100);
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
    let first = claim(empty, 7, 5, 9, Some(0), 10);
    assert!(first.accepted);
    assert_eq!(first.state.owner_rank, 5);
    assert_eq!(first.state.lease_epoch, 1);
    let lowered = claim(empty_lease(100), 8, 5, 2, None, 10);
    assert!(lowered.accepted);
    assert_eq!(lowered.state.owner_rank, 2);
    assert!(!claim(first.state, 8, 4, 4, Some(0), 11).accepted);
    assert!(!claim(first.state, 8, 9, 9, Some(0), 11).accepted);
    assert!(!claim(first.state, 8, 9, 9, Some(first.state.lease_epoch + 1), 11).accepted);
    let beat = heartbeat(first.state, 7, 20);
    assert_eq!(beat.state.lease_epoch, 1);
    let supervisor = estop(beat.state, 99, 10, 21);
    assert!(supervisor.accepted && supervisor.emit_zero_twist);
    assert!(!admit_cmd_at(
        supervisor.state,
        7,
        supervisor.state.lease_epoch,
        21
    ));
    let stopped = timeout(beat.state, 121);
    assert!(stopped.accepted && stopped.state.estop && stopped.emit_zero_twist);
    assert_eq!(stopped.state.estop_rank, 5);
    assert!(!clear_estop(stopped.state, 9, 4, Some(stopped.state.lease_epoch), 122).accepted);
    let clear = clear_estop(stopped.state, 9, 5, Some(stopped.state.lease_epoch), 123);
    assert!(clear.accepted && !clear.state.estop);
    assert_eq!(clear.state.owner, 0);
    assert_eq!(clear.state.estop_rank, 0);
    let held = claim(clear.state, 9, 3, 1, None, 124);
    assert!(held.accepted);
    let released = release(held.state, 9, 125);
    assert!(released.accepted && released.emit_zero_twist);
    assert!(!admit_cmd_at(
        released.state,
        9,
        released.state.lease_epoch,
        125
    ));
    assert!(!claim(released.state, 0, 9, 9, None, 126).accepted);
}

#[test]
fn disconnect_preserves_expired_owner_rank() {
    let first = claim(empty_lease(100), 4, 7, 7, Some(0), 1);
    let lost = disconnect(first.state, 4, 2);
    assert!(lost.accepted && lost.emit_zero_twist);
    assert_eq!(lost.state.expired_owner_rank, 7);
    assert_eq!(lost.state.estop_rank, 7);
    assert!(!clear_estop(lost.state, 5, 6, Some(lost.state.lease_epoch), 3).accepted);
}

#[test]
fn randomized_lease_sequences_never_admit_estop_motion() {
    let mut state = empty_lease(17);
    let mut seed = 0x1234_5678_9abc_def0u64;
    for now in 0..512u64 {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        let operator = (seed % 4) + 1;
        let rank = (seed >> 8) as u8;
        let result = match seed % 6 {
            0 => claim(state, operator, rank, rank, Some(state.lease_epoch), now),
            1 => heartbeat(state, operator, now),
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
                    release(state, operator, now)
                }
            }
            _ => disconnect(state, operator, now),
        };
        if result.accepted {
            match result.event {
                LeaseEvent::Heartbeat | LeaseEvent::Noop => {
                    assert_eq!(result.state.lease_epoch, state.lease_epoch)
                }
                _ => assert!(result.state.lease_epoch > state.lease_epoch),
            }
            state = result.state;
        }
        assert!(
            !admit_cmd_at(state, operator, state.lease_epoch, now)
                || (!state.estop && state.owner == operator)
        );
        if state.estop {
            assert!(!admit_cmd_at(state, state.owner, state.lease_epoch, now));
        }
    }
}
