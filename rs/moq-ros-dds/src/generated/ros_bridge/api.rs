// Written by mir2rs. Don't edit it.
#![allow(
    clippy::all,
    dead_code,
    non_camel_case_types,
    non_snake_case,
    non_upper_case_globals,
    unsafe_op_in_unsafe_fn
)]
#![allow(
    mismatched_lifetime_syntaxes,
    unreachable_code,
    unused_assignments,
    unused_braces,
    unused_comparisons,
    unused_imports,
    unused_labels,
    unused_mut,
    unused_parens,
    unused_unsafe,
    unused_variables
)]
#![warn(clippy::incompatible_msrv)]
#![allow(rustdoc::all)]

use super::mir::{self, *};
use super::rt;

/// `ros_bridge::paths::check_path`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn check_path(bytes: &[u8]) -> PathCheck {
    let (a0,) = (bytes,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        PathCheck__from_mir(mir::f0_check_path(T0_RefSlice {
            f1: a0.len(),
            f0: a0.as_ptr().cast_mut().cast(),
        }))
    }
}

/// `ros_bridge::paths::check_segments`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn check_segments(bytes: u64, segments: u64) -> PathCheck {
    let (a0, a1) = (bytes, segments);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { PathCheck__from_mir(mir::f1_check_segments(a0, a1)) }
}

/// `ros_bridge::paths::check_path_contract`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn check_path_contract(
    bytes: u64,
    segments: u64,
    empty_segment: bool,
    navigation: bool,
    invalid_escape: bool,
) -> PathCheck {
    let (a0, a1, a2, a3, a4) = (bytes, segments, empty_segment, navigation, invalid_escape);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { PathCheck__from_mir(mir::f2_check_path_contract(a0, a1, a2, a3, a4)) }
}

/// Return the canonical one-segment wire representation size for a ROS name.
///
/// `ros_bridge::paths::escape_topic`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn escape_topic(bytes: &[u8]) -> PathCheck {
    let (a0,) = (bytes,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        PathCheck__from_mir(mir::f3_escape_topic(T0_RefSlice {
            f1: a0.len(),
            f0: a0.as_ptr().cast_mut().cast(),
        }))
    }
}

/// Validate an escaped topic as one MoQ segment.
///
/// `ros_bridge::paths::unescape_topic`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn unescape_topic(bytes: &[u8]) -> PathCheck {
    let (a0,) = (bytes,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        PathCheck__from_mir(mir::f4_unescape_topic(T0_RefSlice {
            f1: a0.len(),
            f0: a0.as_ptr().cast_mut().cast(),
        }))
    }
}

/// `ros_bridge::paths::broadcast_path`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn broadcast_path(prefix: &[u8]) -> PathCheck {
    let (a0,) = (prefix,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        PathCheck__from_mir(mir::f5_broadcast_path(T0_RefSlice {
            f1: a0.len(),
            f0: a0.as_ptr().cast_mut().cast(),
        }))
    }
}

/// `ros_bridge::paths::track_path`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn track_path(prefix: &[u8], topic: &[u8]) -> PathCheck {
    let (a0, a1) = (prefix, topic);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        PathCheck__from_mir(mir::f6_track_path(
            T0_RefSlice {
                f1: a0.len(),
                f0: a0.as_ptr().cast_mut().cast(),
            },
            T0_RefSlice {
                f1: a1.len(),
                f0: a1.as_ptr().cast_mut().cast(),
            },
        ))
    }
}

/// `ros_bridge::paths::service_path`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn service_path(prefix: &[u8], service: &[u8]) -> PathCheck {
    let (a0, a1) = (prefix, service);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        PathCheck__from_mir(mir::f7_service_path(
            T0_RefSlice {
                f1: a0.len(),
                f0: a0.as_ptr().cast_mut().cast(),
            },
            T0_RefSlice {
                f1: a1.len(),
                f0: a1.as_ptr().cast_mut().cast(),
            },
        ))
    }
}

/// `ros_bridge::paths::action_path`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn action_path(prefix: &[u8], action: &[u8]) -> PathCheck {
    let (a0, a1) = (prefix, action);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        PathCheck__from_mir(mir::f7_service_path(
            T0_RefSlice {
                f1: a0.len(),
                f0: a0.as_ptr().cast_mut().cast(),
            },
            T0_RefSlice {
                f1: a1.len(),
                f0: a1.as_ptr().cast_mut().cast(),
            },
        ))
    }
}

/// `ros_bridge::paths::publish_path`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn publish_path(prefix: &[u8], topic: &[u8]) -> PathCheck {
    let (a0, a1) = (prefix, topic);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        PathCheck__from_mir(mir::f7_service_path(
            T0_RefSlice {
                f1: a0.len(),
                f0: a0.as_ptr().cast_mut().cast(),
            },
            T0_RefSlice {
                f1: a1.len(),
                f0: a1.as_ptr().cast_mut().cast(),
            },
        ))
    }
}

/// `ros_bridge::paths::camera_path`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn camera_path(prefix: &[u8], name: &[u8]) -> PathCheck {
    let (a0, a1) = (prefix, name);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        PathCheck__from_mir(mir::f10_camera_path(
            T0_RefSlice {
                f1: a0.len(),
                f0: a0.as_ptr().cast_mut().cast(),
            },
            T0_RefSlice {
                f1: a1.len(),
                f0: a1.as_ptr().cast_mut().cast(),
            },
        ))
    }
}

/// `ros_bridge::paths::command_path`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn command_path(prefix: &[u8], rank: u8, operator: &[u8]) -> PathCheck {
    let (a0, a1, a2) = (prefix, rank, operator);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        PathCheck__from_mir(mir::f11_command_path(
            T0_RefSlice {
                f1: a0.len(),
                f0: a0.as_ptr().cast_mut().cast(),
            },
            a1,
            T0_RefSlice {
                f1: a2.len(),
                f0: a2.as_ptr().cast_mut().cast(),
            },
        ))
    }
}

/// `ros_bridge::paths::unranked_command_path`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn unranked_command_path(prefix: &[u8], operator: &[u8]) -> PathCheck {
    let (a0, a1) = (prefix, operator);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        PathCheck__from_mir(mir::f12_unranked_command_path(
            T0_RefSlice {
                f1: a0.len(),
                f0: a0.as_ptr().cast_mut().cast(),
            },
            T0_RefSlice {
                f1: a1.len(),
                f0: a1.as_ptr().cast_mut().cast(),
            },
        ))
    }
}

/// Parse the `.ros/cmd` suffix after relay prefix authorization.
///
/// `ros_bridge::paths::parse_command_path`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn parse_command_path(bytes: &[u8]) -> CommandPath {
    let (a0,) = (bytes,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        CommandPath__from_mir(mir::f13_parse_command_path(T0_RefSlice {
            f1: a0.len(),
            f0: a0.as_ptr().cast_mut().cast(),
        }))
    }
}

/// `ros_bridge::paths::escape_code`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn escape_code(byte: u8) -> u16 {
    let (a0,) = (byte,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { mir::f14_escape_code(a0) }
}

/// `ros_bridge::paths::unescape_code`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn unescape_code(code: u16) -> u8 {
    let (a0,) = (code,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { mir::f15_unescape_code(a0) }
}

/// `ros_bridge::paths::escaped_byte_len`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn escaped_byte_len(byte: u8) -> u8 {
    let (a0,) = (byte,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { mir::f16_escaped_byte_len(a0) }
}

/// Return one byte of the canonical percent encoding. `offset` is 0, 1, or 2
/// for an escaped byte and 0 for a safe byte. Other offsets fail closed.
///
/// `ros_bridge::paths::escape_byte_at`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn escape_byte_at(byte: u8, offset: u8) -> u8 {
    let (a0, a1) = (byte, offset);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { mir::f17_escape_byte_at(a0, a1) }
}

/// Decode one `%HH` triplet. The returned byte is zero when the triplet is
/// malformed, while `valid` carries the fail-closed result.
///
/// `ros_bridge::paths::decode_escape`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn decode_escape(percent: u8, high: u8, low: u8) -> DecodedByte {
    let (a0, a1, a2) = (percent, high, low);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { DecodedByte__from_mir(mir::f18_decode_escape(a0, a1, a2)) }
}

/// Return one byte from a canonical wire path. `kind` is 0 for broadcast, 1
/// for track, 2 for service, 3 for action, 4 for publish, 5 for camera, and 6
/// for command. The command uses the unranked layout when `rank == 0`.
///
/// `ros_bridge::paths::path_byte_at`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn path_byte_at(prefix: &[u8], kind: u8, rank: u8, name: &[u8], offset: u64) -> u8 {
    let (a0, a1, a2, a3, a4) = (prefix, kind, rank, name, offset);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f19_path_byte_at(
            T0_RefSlice {
                f1: a0.len(),
                f0: a0.as_ptr().cast_mut().cast(),
            },
            a1,
            a2,
            T0_RefSlice {
                f1: a3.len(),
                f0: a3.as_ptr().cast_mut().cast(),
            },
            a4,
        )
    }
}

/// `ros_bridge::demand::demand_step`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn demand_step(
    state: Demand,
    remote_subscribers: u64,
    local_readers: u64,
) -> (Demand, DemandActions) {
    let (a0, a1, a2) = (state, remote_subscribers, local_readers);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        {
            let all: T7_generated_5515cc7a453fbe40 =
                mir::f20_demand_step(Demand__into_mir(a0), a1, a2);
            (Demand__from_mir(all.f0), DemandActions__from_mir(all.f1))
        }
    }
}

/// Compute every edge action without losing simultaneous local and remote transitions. A local topic only attaches DDS,
/// while a mirrored topic only subscribes upstream. This origin fence is the loop-prevention boundary.
///
/// `ros_bridge::demand::demand_actions`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn demand_actions(state: Demand, remote_subscribers: u64, local_readers: u64) -> DemandActions {
    let (a0, a1, a2) = (state, remote_subscribers, local_readers);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { DemandActions__from_mir(mir::f21_demand_actions(Demand__into_mir(a0), a1, a2)) }
}

/// `ros_bridge::demand::loop_allowed`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn loop_allowed(origin: u64, bridge: u64) -> bool {
    let (a0, a1) = (origin, bridge);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { mir::f22_loop_allowed(a0, a1) }
}

/// `ros_bridge::qos::policy`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn policy(
    reliability: Reliability,
    durability: Durability,
    class: TopicClass,
    payload_bytes: u64,
    history_depth: u64,
) -> TrackPolicy {
    let (a0, a1, a2, a3, a4) = (reliability, durability, class, payload_bytes, history_depth);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        TrackPolicy__from_mir(mir::f23_policy(
            Reliability__into_mir(a0),
            Durability__into_mir(a1),
            TopicClass__into_mir(a2),
            a3,
            a4,
        ))
    }
}

/// `ros_bridge::qos::policy_with_override`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn policy_with_override(base: TrackPolicy, override_policy: PolicyOverride) -> TrackPolicy {
    let (a0, a1) = (base, override_policy);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        TrackPolicy__from_mir(mir::f24_policy_with_override(
            TrackPolicy__into_mir(a0),
            PolicyOverride__into_mir(a1),
        ))
    }
}

/// Prefix grants are segment-aware. `/scan` matches `/scan` and `/scan/raw`,
/// while it does not match `/scanner`.
///
/// `ros_bridge::qos::prefix_matches`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn prefix_matches(topic: &[u8], prefix: &[u8]) -> bool {
    let (a0, a1) = (topic, prefix);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f25_prefix_matches(
            T0_RefSlice {
                f1: a0.len(),
                f0: a0.as_ptr().cast_mut().cast(),
            },
            T0_RefSlice {
                f1: a1.len(),
                f0: a1.as_ptr().cast_mut().cast(),
            },
        )
    }
}

/// `ros_bridge::qos::topic_allowed`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn topic_allowed(topic: &[u8], allow_prefix: &[u8], deny_prefix: &[u8]) -> bool {
    let (a0, a1, a2) = (topic, allow_prefix, deny_prefix);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f26_topic_allowed(
            T0_RefSlice {
                f1: a0.len(),
                f0: a0.as_ptr().cast_mut().cast(),
            },
            T0_RefSlice {
                f1: a1.len(),
                f0: a1.as_ptr().cast_mut().cast(),
            },
            T0_RefSlice {
                f1: a2.len(),
                f0: a2.as_ptr().cast_mut().cast(),
            },
        )
    }
}

/// `ros_bridge::qos::policy_for_topic`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn policy_for_topic(
    base: TrackPolicy,
    topic: &[u8],
    allow_prefix: &[u8],
    deny_prefix: &[u8],
    override_policy: PolicyOverride,
) -> TrackPolicy {
    let (a0, a1, a2, a3, a4) = (base, topic, allow_prefix, deny_prefix, override_policy);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        TrackPolicy__from_mir(mir::f27_policy_for_topic(
            TrackPolicy__into_mir(a0),
            T0_RefSlice {
                f1: a1.len(),
                f0: a1.as_ptr().cast_mut().cast(),
            },
            T0_RefSlice {
                f1: a2.len(),
                f0: a2.as_ptr().cast_mut().cast(),
            },
            T0_RefSlice {
                f1: a3.len(),
                f0: a3.as_ptr().cast_mut().cast(),
            },
            PolicyOverride__into_mir(a4),
        ))
    }
}

/// `ros_bridge::qos::snapshot_within_bounds`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn snapshot_within_bounds(
    bounds: SnapshotBounds,
    max_writers: u64,
    max_frames: u64,
    max_bytes: u64,
) -> bool {
    let (a0, a1, a2, a3) = (bounds, max_writers, max_frames, max_bytes);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { mir::f28_snapshot_within_bounds(SnapshotBounds__into_mir(a0), a1, a2, a3) }
}

/// Add one live writer's retained frames atomically. A rejected update returns the old snapshot, so a late joiner never sees
/// a partially evicted multi-writer group.
///
/// `ros_bridge::qos::snapshot_add`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn snapshot_add(
    snapshot: SnapshotBounds,
    frames: u64,
    bytes: u64,
    writer_depth: u64,
    max_writers: u64,
    max_frames: u64,
    max_bytes: u64,
) -> SnapshotResult {
    let (a0, a1, a2, a3, a4, a5, a6) = (
        snapshot,
        frames,
        bytes,
        writer_depth,
        max_writers,
        max_frames,
        max_bytes,
    );
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        SnapshotResult__from_mir(mir::f29_snapshot_add(
            SnapshotBounds__into_mir(a0),
            a1,
            a2,
            a3,
            a4,
            a5,
            a6,
        ))
    }
}

/// `ros_bridge::qos::snapshot_remove`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn snapshot_remove(snapshot: SnapshotBounds, frames: u64, bytes: u64) -> SnapshotBounds {
    let (a0, a1, a2) = (snapshot, frames, bytes);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        SnapshotBounds__from_mir(mir::f30_snapshot_remove(
            SnapshotBounds__into_mir(a0),
            a1,
            a2,
        ))
    }
}

/// `ros_bridge::qos::snapshot_replace`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn snapshot_replace(
    snapshot: SnapshotBounds,
    old_frames: u64,
    old_bytes: u64,
    frames: u64,
    bytes: u64,
    writer_depth: u64,
    max_frames: u64,
    max_bytes: u64,
) -> SnapshotResult {
    let (a0, a1, a2, a3, a4, a5, a6, a7) = (
        snapshot,
        old_frames,
        old_bytes,
        frames,
        bytes,
        writer_depth,
        max_frames,
        max_bytes,
    );
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        SnapshotResult__from_mir(mir::f31_snapshot_replace(
            SnapshotBounds__into_mir(a0),
            a1,
            a2,
            a3,
            a4,
            a5,
            a6,
            a7,
        ))
    }
}

/// `ros_bridge::qos::snapshot_upsert`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn snapshot_upsert(
    snapshot: SnapshotBounds,
    existing_gid: u64,
    gid: u64,
    old_frames: u64,
    old_bytes: u64,
    frames: u64,
    bytes: u64,
    writer_depth: u64,
    max_writers: u64,
    max_frames: u64,
    max_bytes: u64,
) -> SnapshotResult {
    let (a0, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10) = (
        snapshot,
        existing_gid,
        gid,
        old_frames,
        old_bytes,
        frames,
        bytes,
        writer_depth,
        max_writers,
        max_frames,
        max_bytes,
    );
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        SnapshotResult__from_mir(mir::f32_snapshot_upsert(
            SnapshotBounds__into_mir(a0),
            a1,
            a2,
            a3,
            a4,
            a5,
            a6,
            a7,
            a8,
            a9,
            a10,
        ))
    }
}

/// `ros_bridge::qos::writer_update`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn writer_update(
    snapshot: SnapshotBounds,
    slot: WriterSlot,
    gid: u64,
    frames: u64,
    bytes: u64,
    writer_depth: u64,
    max_writers: u64,
    max_frames: u64,
    max_bytes: u64,
) -> SnapshotResult {
    let (a0, a1, a2, a3, a4, a5, a6, a7, a8) = (
        snapshot,
        slot,
        gid,
        frames,
        bytes,
        writer_depth,
        max_writers,
        max_frames,
        max_bytes,
    );
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        SnapshotResult__from_mir(mir::f33_writer_update(
            SnapshotBounds__into_mir(a0),
            WriterSlot__into_mir(a1),
            a2,
            a3,
            a4,
            a5,
            a6,
            a7,
            a8,
        ))
    }
}

/// `ros_bridge::lease::empty_lease`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn empty_lease(ttl_ms: u64) -> Lease {
    let (a0,) = (ttl_ms,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { Lease__from_mir(mir::f34_empty_lease(a0)) }
}

/// `ros_bridge::lease::max_rank`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn max_rank(a: u8, b: u8) -> u8 {
    let (a0, a1) = (a, b);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { mir::f35_max_rank(a0, a1) }
}

/// `ros_bridge::lease::clamp_rank`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn clamp_rank(payload: u8, verified: u8) -> u8 {
    let (a0, a1) = (payload, verified);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { mir::f36_clamp_rank(a0, a1) }
}

/// `ros_bridge::lease::claim`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn claim(
    state: Lease,
    operator: u64,
    verified_rank: u8,
    payload_rank: u8,
    expected_epoch: Option<u64>,
    now: u64,
) -> LeaseResult {
    let (a0, a1, a2, a3, a4, a5) = (
        state,
        operator,
        verified_rank,
        payload_rank,
        expected_epoch,
        now,
    );
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        LeaseResult__from_mir(mir::f37_claim(
            Lease__into_mir(a0),
            a1,
            a2,
            a3,
            match a4 {
                None => T15_Option::v0(),
                Some(it) => T15_Option::v1(it),
            },
            a5,
        ))
    }
}

/// `ros_bridge::lease::heartbeat`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn heartbeat(state: Lease, operator: u64, now: u64) -> LeaseResult {
    let (a0, a1, a2) = (state, operator, now);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { LeaseResult__from_mir(mir::f38_heartbeat(Lease__into_mir(a0), a1, a2)) }
}

/// `ros_bridge::lease::estop`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn estop(state: Lease, operator: u64, verified_rank: u8, now: u64) -> LeaseResult {
    let (a0, a1, a2, a3) = (state, operator, verified_rank, now);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { LeaseResult__from_mir(mir::f39_estop(Lease__into_mir(a0), a1, a2, a3)) }
}

/// `ros_bridge::lease::clear_estop`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn clear_estop(
    state: Lease,
    operator: u64,
    verified_rank: u8,
    expected_epoch: Option<u64>,
    now: u64,
) -> LeaseResult {
    let (a0, a1, a2, a3, a4) = (state, operator, verified_rank, expected_epoch, now);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        LeaseResult__from_mir(mir::f40_clear_estop(
            Lease__into_mir(a0),
            a1,
            a2,
            match a3 {
                None => T15_Option::v0(),
                Some(it) => T15_Option::v1(it),
            },
            a4,
        ))
    }
}

/// `ros_bridge::lease::release`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn release(state: Lease, operator: u64, now: u64) -> LeaseResult {
    let (a0, a1, a2) = (state, operator, now);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { LeaseResult__from_mir(mir::f41_release(Lease__into_mir(a0), a1, a2)) }
}

/// `ros_bridge::lease::timeout`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn timeout(state: Lease, now: u64) -> LeaseResult {
    let (a0, a1) = (state, now);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { LeaseResult__from_mir(mir::f42_timeout(Lease__into_mir(a0), a1)) }
}

/// `ros_bridge::lease::disconnect`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn disconnect(state: Lease, operator: u64, now: u64) -> LeaseResult {
    let (a0, a1, a2) = (state, operator, now);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { LeaseResult__from_mir(mir::f43_disconnect(Lease__into_mir(a0), a1, a2)) }
}

/// `ros_bridge::lease::admit_cmd_at`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn admit_cmd_at(state: Lease, operator: u64, epoch: u64, now: u64) -> bool {
    let (a0, a1, a2, a3) = (state, operator, epoch, now);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { mir::f44_admit_cmd_at(Lease__into_mir(a0), a1, a2, a3) }
}

/// `ros_bridge::paths::PathCheck`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(C)]
pub struct PathCheck {
    pub segments: u64,
    pub bytes: u64,
    pub error: PathError,
    pub valid: bool,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<PathCheck>(
        const { rt::pick_layout(20, 24, 24) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(PathCheck, segments) == 0);
    assert!(core::mem::offset_of!(PathCheck, bytes) == 8);
    assert!(core::mem::offset_of!(PathCheck, error) == 16);
    assert!(core::mem::offset_of!(PathCheck, valid) == 17);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn PathCheck__into_mir(it: PathCheck) -> mir::T1_PathCheck {
    match it {
        PathCheck {
            valid: f0,
            segments: f1,
            bytes: f2,
            error: f3,
        } => T1_PathCheck {
            f0: f0,
            f1: f1,
            f2: f2,
            f3: PathError__into_mir(f3),
        },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn PathCheck__from_mir(it: mir::T1_PathCheck) -> PathCheck {
    match 0 {
        0 => PathCheck {
            valid: it.f0,
            segments: it.f1,
            bytes: it.f2,
            error: PathError__from_mir(it.f3),
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::paths::CommandPath`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(C)]
pub struct CommandPath {
    pub operator_bytes: u64,
    pub rank: u8,
    pub error: PathError,
    pub valid: bool,
    pub ranked: bool,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<CommandPath>(
        const { rt::pick_layout(12, 16, 16) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(CommandPath, operator_bytes) == 0);
    assert!(core::mem::offset_of!(CommandPath, rank) == 8);
    assert!(core::mem::offset_of!(CommandPath, error) == 9);
    assert!(core::mem::offset_of!(CommandPath, valid) == 10);
    assert!(core::mem::offset_of!(CommandPath, ranked) == 11);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn CommandPath__into_mir(it: CommandPath) -> mir::T3_CommandPath {
    match it {
        CommandPath {
            valid: f0,
            rank: f1,
            ranked: f2,
            operator_bytes: f3,
            error: f4,
        } => T3_CommandPath {
            f0: f0,
            f1: f1,
            f2: f2,
            f3: f3,
            f4: PathError__into_mir(f4),
        },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn CommandPath__from_mir(it: mir::T3_CommandPath) -> CommandPath {
    match 0 {
        0 => CommandPath {
            valid: it.f0,
            rank: it.f1,
            ranked: it.f2,
            operator_bytes: it.f3,
            error: PathError__from_mir(it.f4),
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::paths::DecodedByte`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(C)]
pub struct DecodedByte {
    pub valid: bool,
    pub byte: u8,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<DecodedByte>(2, 1);
    assert!(core::mem::offset_of!(DecodedByte, valid) == 0);
    assert!(core::mem::offset_of!(DecodedByte, byte) == 1);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn DecodedByte__into_mir(it: DecodedByte) -> mir::T4_DecodedByte {
    match it {
        DecodedByte {
            valid: f0,
            byte: f1,
        } => T4_DecodedByte { f0: f0, f1: f1 },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn DecodedByte__from_mir(it: mir::T4_DecodedByte) -> DecodedByte {
    match 0 {
        0 => DecodedByte {
            valid: it.f0,
            byte: it.f1,
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::demand::Demand`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(C)]
pub struct Demand {
    pub remote_subscribers: u64,
    pub local_readers: u64,
    pub local_attached: bool,
    pub remote_attached: bool,
    pub latched: bool,
    pub ring: bool,
    pub origin: DemandOrigin,
    pub local_pub_advertised: bool,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<Demand>(24, const { rt::pick_layout(4, 8, 8) });
    assert!(core::mem::offset_of!(Demand, remote_subscribers) == 0);
    assert!(core::mem::offset_of!(Demand, local_readers) == 8);
    assert!(core::mem::offset_of!(Demand, local_attached) == 16);
    assert!(core::mem::offset_of!(Demand, remote_attached) == 17);
    assert!(core::mem::offset_of!(Demand, latched) == 18);
    assert!(core::mem::offset_of!(Demand, ring) == 19);
    assert!(core::mem::offset_of!(Demand, origin) == 20);
    assert!(core::mem::offset_of!(Demand, local_pub_advertised) == 21);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn Demand__into_mir(it: Demand) -> mir::T5_Demand {
    match it {
        Demand {
            remote_subscribers: f0,
            local_readers: f1,
            local_attached: f2,
            remote_attached: f3,
            latched: f4,
            ring: f5,
            origin: f6,
            local_pub_advertised: f7,
        } => T5_Demand {
            f0: f0,
            f1: f1,
            f2: f2,
            f3: f3,
            f4: f4,
            f5: f5,
            f6: DemandOrigin__into_mir(f6),
            f7: f7,
        },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn Demand__from_mir(it: mir::T5_Demand) -> Demand {
    match 0 {
        0 => Demand {
            remote_subscribers: it.f0,
            local_readers: it.f1,
            local_attached: it.f2,
            remote_attached: it.f3,
            latched: it.f4,
            ring: it.f5,
            origin: DemandOrigin__from_mir(it.f6),
            local_pub_advertised: it.f7,
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::demand::DemandActions`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(C)]
pub struct DemandActions {
    pub attach_local: bool,
    pub detach_local: bool,
    pub subscribe_remote: bool,
    pub unsubscribe_remote: bool,
    pub advertise_local_pub: bool,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<DemandActions>(5, 1);
    assert!(core::mem::offset_of!(DemandActions, attach_local) == 0);
    assert!(core::mem::offset_of!(DemandActions, detach_local) == 1);
    assert!(core::mem::offset_of!(DemandActions, subscribe_remote) == 2);
    assert!(core::mem::offset_of!(DemandActions, unsubscribe_remote) == 3);
    assert!(core::mem::offset_of!(DemandActions, advertise_local_pub) == 4);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn DemandActions__into_mir(it: DemandActions) -> mir::T8_DemandActions {
    match it {
        DemandActions {
            attach_local: f0,
            detach_local: f1,
            subscribe_remote: f2,
            unsubscribe_remote: f3,
            advertise_local_pub: f4,
        } => T8_DemandActions {
            f0: f0,
            f1: f1,
            f2: f2,
            f3: f3,
            f4: f4,
        },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn DemandActions__from_mir(it: mir::T8_DemandActions) -> DemandActions {
    match 0 {
        0 => DemandActions {
            attach_local: it.f0,
            detach_local: it.f1,
            subscribe_remote: it.f2,
            unsubscribe_remote: it.f3,
            advertise_local_pub: it.f4,
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::qos::Reliability`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum Reliability {
    BestEffort = 0,
    Reliable = 1,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<Reliability>(1, 1);
    #[repr(C)]
    struct Reliability__v0(u8);
    #[repr(C)]
    struct Reliability__v1(u8);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn Reliability__into_mir(it: Reliability) -> mir::T6_DemandOrigin {
    match it {
        Reliability::BestEffort => T6_DemandOrigin::v0(),
        Reliability::Reliable => T6_DemandOrigin::v1(),
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn Reliability__from_mir(it: mir::T6_DemandOrigin) -> Reliability {
    match rt::Enum::variant_of(&it) {
        0 => Reliability::BestEffort,
        1 => Reliability::Reliable,
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::qos::Durability`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum Durability {
    Volatile = 0,
    TransientLocal = 1,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<Durability>(1, 1);
    #[repr(C)]
    struct Durability__v0(u8);
    #[repr(C)]
    struct Durability__v1(u8);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn Durability__into_mir(it: Durability) -> mir::T6_DemandOrigin {
    match it {
        Durability::Volatile => T6_DemandOrigin::v0(),
        Durability::TransientLocal => T6_DemandOrigin::v1(),
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn Durability__from_mir(it: mir::T6_DemandOrigin) -> Durability {
    match rt::Enum::variant_of(&it) {
        0 => Durability::Volatile,
        1 => Durability::TransientLocal,
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::qos::TopicClass`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum TopicClass {
    Lease = 0,
    CmdVel = 1,
    Transform = 2,
    Sensor = 3,
    PointCloud = 4,
    Other = 5,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<TopicClass>(1, 1);
    #[repr(C)]
    struct TopicClass__v0(u8);
    #[repr(C)]
    struct TopicClass__v1(u8);
    #[repr(C)]
    struct TopicClass__v2(u8);
    #[repr(C)]
    struct TopicClass__v3(u8);
    #[repr(C)]
    struct TopicClass__v4(u8);
    #[repr(C)]
    struct TopicClass__v5(u8);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn TopicClass__into_mir(it: TopicClass) -> mir::T11_TopicClass {
    match it {
        TopicClass::Lease => T11_TopicClass::v0(),
        TopicClass::CmdVel => T11_TopicClass::v1(),
        TopicClass::Transform => T11_TopicClass::v2(),
        TopicClass::Sensor => T11_TopicClass::v3(),
        TopicClass::PointCloud => T11_TopicClass::v4(),
        TopicClass::Other => T11_TopicClass::v5(),
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn TopicClass__from_mir(it: mir::T11_TopicClass) -> TopicClass {
    match rt::Enum::variant_of(&it) {
        0 => TopicClass::Lease,
        1 => TopicClass::CmdVel,
        2 => TopicClass::Transform,
        3 => TopicClass::Sensor,
        4 => TopicClass::PointCloud,
        5 => TopicClass::Other,
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::qos::TrackPolicy`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(C)]
pub struct TrackPolicy {
    pub max_age_ms: u64,
    pub max_rate_hz: u64,
    pub history_depth: u64,
    pub priority: u8,
    pub kind: TrackKind,
    pub allowed: bool,
    pub rate_protected: bool,
    pub reliable: bool,
    pub latched: bool,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<TrackPolicy>(32, const { rt::pick_layout(4, 8, 8) });
    assert!(core::mem::offset_of!(TrackPolicy, max_age_ms) == 0);
    assert!(core::mem::offset_of!(TrackPolicy, max_rate_hz) == 8);
    assert!(core::mem::offset_of!(TrackPolicy, history_depth) == 16);
    assert!(core::mem::offset_of!(TrackPolicy, priority) == 24);
    assert!(core::mem::offset_of!(TrackPolicy, kind) == 25);
    assert!(core::mem::offset_of!(TrackPolicy, allowed) == 26);
    assert!(core::mem::offset_of!(TrackPolicy, rate_protected) == 27);
    assert!(core::mem::offset_of!(TrackPolicy, reliable) == 28);
    assert!(core::mem::offset_of!(TrackPolicy, latched) == 29);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn TrackPolicy__into_mir(it: TrackPolicy) -> mir::T12_TrackPolicy {
    match it {
        TrackPolicy {
            allowed: f0,
            kind: f1,
            priority: f2,
            max_age_ms: f3,
            max_rate_hz: f4,
            history_depth: f5,
            rate_protected: f6,
            reliable: f7,
            latched: f8,
        } => T12_TrackPolicy {
            f0: f0,
            f1: TrackKind__into_mir(f1),
            f2: f2,
            f3: f3,
            f4: f4,
            f5: f5,
            f6: f6,
            f7: f7,
            f8: f8,
        },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn TrackPolicy__from_mir(it: mir::T12_TrackPolicy) -> TrackPolicy {
    match 0 {
        0 => TrackPolicy {
            allowed: it.f0,
            kind: TrackKind__from_mir(it.f1),
            priority: it.f2,
            max_age_ms: it.f3,
            max_rate_hz: it.f4,
            history_depth: it.f5,
            rate_protected: it.f6,
            reliable: it.f7,
            latched: it.f8,
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::qos::PolicyOverride`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct PolicyOverride {
    pub allowed: bool,
    pub max_age_ms: Option<u64>,
    pub max_rate_hz: Option<u64>,
    pub priority: Option<u8>,
    pub force_datagram: bool,
    pub force_reliable: bool,
}

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn PolicyOverride__into_mir(it: PolicyOverride) -> mir::T14_PolicyOverride {
    match it {
        PolicyOverride {
            allowed: f0,
            max_age_ms: f1,
            max_rate_hz: f2,
            priority: f3,
            force_datagram: f4,
            force_reliable: f5,
        } => T14_PolicyOverride {
            f0: f0,
            f1: match f1 {
                None => T15_Option::v0(),
                Some(it) => T15_Option::v1(it),
            },
            f2: match f2 {
                None => T15_Option::v0(),
                Some(it) => T15_Option::v1(it),
            },
            f3: match f3 {
                None => T16_Option::v0(),
                Some(it) => T16_Option::v1(it),
            },
            f4: f4,
            f5: f5,
        },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn PolicyOverride__from_mir(it: mir::T14_PolicyOverride) -> PolicyOverride {
    match 0 {
        0 => PolicyOverride {
            allowed: it.f0,
            max_age_ms: {
                let it: T15_Option = it.f1;
                match rt::Enum::variant_of(&it) {
                    0 => None,
                    _ => Some(rt::field::<_, u64>(
                        &it,
                        1,
                        const { rt::pick_layout(4, 8, 8) },
                    )),
                }
            },
            max_rate_hz: {
                let it: T15_Option = it.f2;
                match rt::Enum::variant_of(&it) {
                    0 => None,
                    _ => Some(rt::field::<_, u64>(
                        &it,
                        1,
                        const { rt::pick_layout(4, 8, 8) },
                    )),
                }
            },
            priority: {
                let it: T16_Option = it.f3;
                match rt::Enum::variant_of(&it) {
                    0 => None,
                    _ => Some(rt::field::<_, u8>(&it, 1, 1)),
                }
            },
            force_datagram: it.f4,
            force_reliable: it.f5,
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::qos::SnapshotBounds`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(C)]
pub struct SnapshotBounds {
    pub writers: u64,
    pub frames: u64,
    pub bytes: u64,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<SnapshotBounds>(24, const { rt::pick_layout(4, 8, 8) });
    assert!(core::mem::offset_of!(SnapshotBounds, writers) == 0);
    assert!(core::mem::offset_of!(SnapshotBounds, frames) == 8);
    assert!(core::mem::offset_of!(SnapshotBounds, bytes) == 16);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn SnapshotBounds__into_mir(it: SnapshotBounds) -> mir::T17_SnapshotBounds {
    match it {
        SnapshotBounds {
            writers: f0,
            frames: f1,
            bytes: f2,
        } => T17_SnapshotBounds {
            f0: f0,
            f1: f1,
            f2: f2,
        },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn SnapshotBounds__from_mir(it: mir::T17_SnapshotBounds) -> SnapshotBounds {
    match 0 {
        0 => SnapshotBounds {
            writers: it.f0,
            frames: it.f1,
            bytes: it.f2,
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::qos::SnapshotResult`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(C)]
pub struct SnapshotResult {
    pub snapshot: SnapshotBounds,
    pub accepted: bool,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<SnapshotResult>(
        const { rt::pick_layout(28, 32, 32) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(SnapshotResult, snapshot) == 0);
    assert!(core::mem::offset_of!(SnapshotResult, accepted) == 24);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn SnapshotResult__into_mir(it: SnapshotResult) -> mir::T18_SnapshotResult {
    match it {
        SnapshotResult {
            snapshot: f0,
            accepted: f1,
        } => T18_SnapshotResult {
            f0: SnapshotBounds__into_mir(f0),
            f1: f1,
        },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn SnapshotResult__from_mir(it: mir::T18_SnapshotResult) -> SnapshotResult {
    match 0 {
        0 => SnapshotResult {
            snapshot: SnapshotBounds__from_mir(it.f0),
            accepted: it.f1,
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::qos::WriterSlot`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(C)]
pub struct WriterSlot {
    pub gid: u64,
    pub frames: u64,
    pub bytes: u64,
    pub live: bool,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<WriterSlot>(
        const { rt::pick_layout(28, 32, 32) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(WriterSlot, gid) == 0);
    assert!(core::mem::offset_of!(WriterSlot, frames) == 8);
    assert!(core::mem::offset_of!(WriterSlot, bytes) == 16);
    assert!(core::mem::offset_of!(WriterSlot, live) == 24);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn WriterSlot__into_mir(it: WriterSlot) -> mir::T19_WriterSlot {
    match it {
        WriterSlot {
            gid: f0,
            frames: f1,
            bytes: f2,
            live: f3,
        } => T19_WriterSlot {
            f0: f0,
            f1: f1,
            f2: f2,
            f3: f3,
        },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn WriterSlot__from_mir(it: mir::T19_WriterSlot) -> WriterSlot {
    match 0 {
        0 => WriterSlot {
            gid: it.f0,
            frames: it.f1,
            bytes: it.f2,
            live: it.f3,
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::lease::Lease`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(C)]
pub struct Lease {
    pub lease_epoch: u64,
    pub owner: u64,
    pub changed_at: u64,
    pub ttl_ms: u64,
    pub last_heartbeat: u64,
    pub owner_rank: u8,
    pub verified_owner_rank: u8,
    pub estop_rank: u8,
    pub expired_owner_rank: u8,
    pub estop: bool,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<Lease>(48, const { rt::pick_layout(4, 8, 8) });
    assert!(core::mem::offset_of!(Lease, lease_epoch) == 0);
    assert!(core::mem::offset_of!(Lease, owner) == 8);
    assert!(core::mem::offset_of!(Lease, changed_at) == 16);
    assert!(core::mem::offset_of!(Lease, ttl_ms) == 24);
    assert!(core::mem::offset_of!(Lease, last_heartbeat) == 32);
    assert!(core::mem::offset_of!(Lease, owner_rank) == 40);
    assert!(core::mem::offset_of!(Lease, verified_owner_rank) == 41);
    assert!(core::mem::offset_of!(Lease, estop_rank) == 42);
    assert!(core::mem::offset_of!(Lease, expired_owner_rank) == 43);
    assert!(core::mem::offset_of!(Lease, estop) == 44);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn Lease__into_mir(it: Lease) -> mir::T20_Lease {
    match it {
        Lease {
            lease_epoch: f0,
            owner: f1,
            owner_rank: f2,
            verified_owner_rank: f3,
            estop: f4,
            estop_rank: f5,
            changed_at: f6,
            ttl_ms: f7,
            last_heartbeat: f8,
            expired_owner_rank: f9,
        } => T20_Lease {
            f0: f0,
            f1: f1,
            f2: f2,
            f3: f3,
            f4: f4,
            f5: f5,
            f6: f6,
            f7: f7,
            f8: f8,
            f9: f9,
        },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn Lease__from_mir(it: mir::T20_Lease) -> Lease {
    match 0 {
        0 => Lease {
            lease_epoch: it.f0,
            owner: it.f1,
            owner_rank: it.f2,
            verified_owner_rank: it.f3,
            estop: it.f4,
            estop_rank: it.f5,
            changed_at: it.f6,
            ttl_ms: it.f7,
            last_heartbeat: it.f8,
            expired_owner_rank: it.f9,
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::lease::LeaseResult`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(C)]
pub struct LeaseResult {
    pub state: Lease,
    pub event: LeaseEvent,
    pub emit_zero_twist: bool,
    pub accepted: bool,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<LeaseResult>(
        const { rt::pick_layout(52, 56, 56) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(LeaseResult, state) == 0);
    assert!(core::mem::offset_of!(LeaseResult, event) == 48);
    assert!(core::mem::offset_of!(LeaseResult, emit_zero_twist) == 49);
    assert!(core::mem::offset_of!(LeaseResult, accepted) == 50);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn LeaseResult__into_mir(it: LeaseResult) -> mir::T21_LeaseResult {
    match it {
        LeaseResult {
            state: f0,
            event: f1,
            emit_zero_twist: f2,
            accepted: f3,
        } => T21_LeaseResult {
            f0: Lease__into_mir(f0),
            f1: LeaseEvent__into_mir(f1),
            f2: f2,
            f3: f3,
        },
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn LeaseResult__from_mir(it: mir::T21_LeaseResult) -> LeaseResult {
    match 0 {
        0 => LeaseResult {
            state: Lease__from_mir(it.f0),
            event: LeaseEvent__from_mir(it.f1),
            emit_zero_twist: it.f2,
            accepted: it.f3,
        },
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::paths::PathError`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum PathError {
    Empty = 0,
    EmptySegment = 1,
    Navigation = 2,
    TooLong = 3,
    TooDeep = 4,
    InvalidEscape = 5,
    ControlChar = 6,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<PathError>(1, 1);
    #[repr(C)]
    struct PathError__v0(u8);
    #[repr(C)]
    struct PathError__v1(u8);
    #[repr(C)]
    struct PathError__v2(u8);
    #[repr(C)]
    struct PathError__v3(u8);
    #[repr(C)]
    struct PathError__v4(u8);
    #[repr(C)]
    struct PathError__v5(u8);
    #[repr(C)]
    struct PathError__v6(u8);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn PathError__into_mir(it: PathError) -> mir::T2_PathError {
    match it {
        PathError::Empty => T2_PathError::v0(),
        PathError::EmptySegment => T2_PathError::v1(),
        PathError::Navigation => T2_PathError::v2(),
        PathError::TooLong => T2_PathError::v3(),
        PathError::TooDeep => T2_PathError::v4(),
        PathError::InvalidEscape => T2_PathError::v5(),
        PathError::ControlChar => T2_PathError::v6(),
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn PathError__from_mir(it: mir::T2_PathError) -> PathError {
    match rt::Enum::variant_of(&it) {
        0 => PathError::Empty,
        1 => PathError::EmptySegment,
        2 => PathError::Navigation,
        3 => PathError::TooLong,
        4 => PathError::TooDeep,
        5 => PathError::InvalidEscape,
        6 => PathError::ControlChar,
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::demand::DemandOrigin`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum DemandOrigin {
    Local = 0,
    Remote = 1,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<DemandOrigin>(1, 1);
    #[repr(C)]
    struct DemandOrigin__v0(u8);
    #[repr(C)]
    struct DemandOrigin__v1(u8);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn DemandOrigin__into_mir(it: DemandOrigin) -> mir::T6_DemandOrigin {
    match it {
        DemandOrigin::Local => T6_DemandOrigin::v0(),
        DemandOrigin::Remote => T6_DemandOrigin::v1(),
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn DemandOrigin__from_mir(it: mir::T6_DemandOrigin) -> DemandOrigin {
    match rt::Enum::variant_of(&it) {
        0 => DemandOrigin::Local,
        1 => DemandOrigin::Remote,
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::qos::TrackKind`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum TrackKind {
    Datagram = 0,
    Ascending = 1,
    Descending = 2,
    LatchedSnapshot = 3,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<TrackKind>(1, 1);
    #[repr(C)]
    struct TrackKind__v0(u8);
    #[repr(C)]
    struct TrackKind__v1(u8);
    #[repr(C)]
    struct TrackKind__v2(u8);
    #[repr(C)]
    struct TrackKind__v3(u8);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn TrackKind__into_mir(it: TrackKind) -> mir::T13_TrackKind {
    match it {
        TrackKind::Datagram => T13_TrackKind::v0(),
        TrackKind::Ascending => T13_TrackKind::v1(),
        TrackKind::Descending => T13_TrackKind::v2(),
        TrackKind::LatchedSnapshot => T13_TrackKind::v3(),
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn TrackKind__from_mir(it: mir::T13_TrackKind) -> TrackKind {
    match rt::Enum::variant_of(&it) {
        0 => TrackKind::Datagram,
        1 => TrackKind::Ascending,
        2 => TrackKind::Descending,
        3 => TrackKind::LatchedSnapshot,
        _ => rt::unreachable(),
    }
}

/// `ros_bridge::lease::LeaseEvent`. It has no invariant, so any value will do.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum LeaseEvent {
    Claim = 0,
    Heartbeat = 1,
    Estop = 2,
    ClearEstop = 3,
    Release = 4,
    Takeover = 5,
    Timeout = 6,
    Disconnect = 7,
    Rejected = 8,
    Noop = 9,
}

// MIR and Rust use each other's addresses of one.
const _: () = {
    rt::check_layout::<LeaseEvent>(1, 1);
    #[repr(C)]
    struct LeaseEvent__v0(u8);
    #[repr(C)]
    struct LeaseEvent__v1(u8);
    #[repr(C)]
    struct LeaseEvent__v2(u8);
    #[repr(C)]
    struct LeaseEvent__v3(u8);
    #[repr(C)]
    struct LeaseEvent__v4(u8);
    #[repr(C)]
    struct LeaseEvent__v5(u8);
    #[repr(C)]
    struct LeaseEvent__v6(u8);
    #[repr(C)]
    struct LeaseEvent__v7(u8);
    #[repr(C)]
    struct LeaseEvent__v8(u8);
    #[repr(C)]
    struct LeaseEvent__v9(u8);
};

/// # Safety
/// Only MIR may have the result, which owns what this did.
#[inline]
unsafe fn LeaseEvent__into_mir(it: LeaseEvent) -> mir::T22_LeaseEvent {
    match it {
        LeaseEvent::Claim => T22_LeaseEvent::v0(),
        LeaseEvent::Heartbeat => T22_LeaseEvent::v1(),
        LeaseEvent::Estop => T22_LeaseEvent::v2(),
        LeaseEvent::ClearEstop => T22_LeaseEvent::v3(),
        LeaseEvent::Release => T22_LeaseEvent::v4(),
        LeaseEvent::Takeover => T22_LeaseEvent::v5(),
        LeaseEvent::Timeout => T22_LeaseEvent::v6(),
        LeaseEvent::Disconnect => T22_LeaseEvent::v7(),
        LeaseEvent::Rejected => T22_LeaseEvent::v8(),
        LeaseEvent::Noop => T22_LeaseEvent::v9(),
    }
}

/// # Safety
/// The value has to be MIR's, which may not use it again.
#[inline]
unsafe fn LeaseEvent__from_mir(it: mir::T22_LeaseEvent) -> LeaseEvent {
    match rt::Enum::variant_of(&it) {
        0 => LeaseEvent::Claim,
        1 => LeaseEvent::Heartbeat,
        2 => LeaseEvent::Estop,
        3 => LeaseEvent::ClearEstop,
        4 => LeaseEvent::Release,
        5 => LeaseEvent::Takeover,
        6 => LeaseEvent::Timeout,
        7 => LeaseEvent::Disconnect,
        8 => LeaseEvent::Rejected,
        9 => LeaseEvent::Noop,
        _ => rt::unreachable(),
    }
}
