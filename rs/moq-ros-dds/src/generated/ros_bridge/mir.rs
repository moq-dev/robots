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
#![allow(clippy::undocumented_unsafe_blocks)]

use super::{rt, simd};
use simd::BUILD as SET;

#[cfg(not(any(target_pointer_width = "32", target_pointer_width = "64")))]
compile_error!("mir2rs requires 32-bit or 64-bit pointers");
#[cfg(all(target_arch = "x86", not(target_feature = "sse2")))]
compile_error!("mir2rs requires SSE2 on 32-bit x86 to avoid x87 double rounding");

const _: () = {
    let align = align_of::<u64>();
    assert!(
        matches!((size_of::<usize>(), align), (4, 4 | 8) | (8, 8)),
        "unsupported mir2rs target layout"
    );
    rt::check_layout::<u64>(8, align);
    rt::check_layout::<f64>(8, align);
};

/// `core::slice::RefSlice<u8>`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T0_RefSlice {
    pub f0: *mut u8,
    pub f1: usize,
}
const _: () = {
    rt::check_layout::<T0_RefSlice>(const { rt::pick(8, 16) }, const { rt::pick(4, 8) });
    assert!(core::mem::offset_of!(T0_RefSlice, f0) == 0);
    assert!(core::mem::offset_of!(T0_RefSlice, f1) == const { rt::pick(4, 8) });
};

/// `ros_bridge::paths::PathError`
#[derive(Clone, Copy)]
#[repr(transparent)]
pub struct T2_PathError(rt::Blob<{ 1 }, { 1 }, false>);
const _: () = {
    rt::check_layout::<T2_PathError>(1, 1);
};

impl T2_PathError {
    #[inline(always)]
    pub const unsafe fn v0() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 0, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v1() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 1, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v2() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 2, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v3() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 3, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v4() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 4, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v5() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 5, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v6() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 6, true);
        it
    }
}

impl rt::Enum for T2_PathError {
    #[inline(always)]
    unsafe fn variant(start: *const u8, is_aligned: bool) -> u32 {
        match rt::tag(start, 0, 1, is_aligned) {
            0 => 0,
            1 => 1,
            2 => 2,
            3 => 3,
            4 => 4,
            5 => 5,
            6 => 6,
            _ => rt::unreachable(),
        }
    }
}

/// `ros_bridge::paths::PathCheck`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T1_PathCheck {
    pub f1: u64,
    pub f2: u64,
    pub f3: T2_PathError,
    pub f0: bool,
}
const _: () = {
    rt::check_layout::<T1_PathCheck>(
        const { rt::pick_layout(20, 24, 24) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(T1_PathCheck, f1) == 0);
    assert!(core::mem::offset_of!(T1_PathCheck, f2) == 8);
    assert!(core::mem::offset_of!(T1_PathCheck, f3) == 16);
    assert!(core::mem::offset_of!(T1_PathCheck, f0) == 17);
};

/// `ros_bridge::paths::CommandPath`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T3_CommandPath {
    pub f3: u64,
    pub f1: u8,
    pub f4: T2_PathError,
    pub f0: bool,
    pub f2: bool,
}
const _: () = {
    rt::check_layout::<T3_CommandPath>(
        const { rt::pick_layout(12, 16, 16) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(T3_CommandPath, f3) == 0);
    assert!(core::mem::offset_of!(T3_CommandPath, f1) == 8);
    assert!(core::mem::offset_of!(T3_CommandPath, f4) == 9);
    assert!(core::mem::offset_of!(T3_CommandPath, f0) == 10);
    assert!(core::mem::offset_of!(T3_CommandPath, f2) == 11);
};

/// `ros_bridge::paths::DecodedByte`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T4_DecodedByte {
    pub f0: bool,
    pub f1: u8,
}
const _: () = {
    rt::check_layout::<T4_DecodedByte>(2, 1);
    assert!(core::mem::offset_of!(T4_DecodedByte, f0) == 0);
    assert!(core::mem::offset_of!(T4_DecodedByte, f1) == 1);
};

/// `ros_bridge::demand::DemandOrigin`
#[derive(Clone, Copy)]
#[repr(transparent)]
pub struct T6_DemandOrigin(rt::Blob<{ 1 }, { 1 }, false>);
const _: () = {
    rt::check_layout::<T6_DemandOrigin>(1, 1);
};

impl T6_DemandOrigin {
    #[inline(always)]
    pub const unsafe fn v0() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 0, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v1() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 1, true);
        it
    }
}

impl rt::Enum for T6_DemandOrigin {
    #[inline(always)]
    unsafe fn variant(start: *const u8, is_aligned: bool) -> u32 {
        match rt::tag(start, 0, 1, is_aligned) {
            0 => 0,
            1 => 1,
            _ => rt::unreachable(),
        }
    }
}

/// `ros_bridge::demand::Demand`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T5_Demand {
    pub f0: u64,
    pub f1: u64,
    pub f2: bool,
    pub f3: bool,
    pub f4: bool,
    pub f5: bool,
    pub f6: T6_DemandOrigin,
    pub f7: bool,
}
const _: () = {
    rt::check_layout::<T5_Demand>(24, const { rt::pick_layout(4, 8, 8) });
    assert!(core::mem::offset_of!(T5_Demand, f0) == 0);
    assert!(core::mem::offset_of!(T5_Demand, f1) == 8);
    assert!(core::mem::offset_of!(T5_Demand, f2) == 16);
    assert!(core::mem::offset_of!(T5_Demand, f3) == 17);
    assert!(core::mem::offset_of!(T5_Demand, f4) == 18);
    assert!(core::mem::offset_of!(T5_Demand, f5) == 19);
    assert!(core::mem::offset_of!(T5_Demand, f6) == 20);
    assert!(core::mem::offset_of!(T5_Demand, f7) == 21);
};

/// `ros_bridge::demand::DemandActions`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T8_DemandActions {
    pub f0: bool,
    pub f1: bool,
    pub f2: bool,
    pub f3: bool,
    pub f4: bool,
}
const _: () = {
    rt::check_layout::<T8_DemandActions>(5, 1);
    assert!(core::mem::offset_of!(T8_DemandActions, f0) == 0);
    assert!(core::mem::offset_of!(T8_DemandActions, f1) == 1);
    assert!(core::mem::offset_of!(T8_DemandActions, f2) == 2);
    assert!(core::mem::offset_of!(T8_DemandActions, f3) == 3);
    assert!(core::mem::offset_of!(T8_DemandActions, f4) == 4);
};

/// `generated_5515cc7a453fbe40<ros_bridge::demand::Demand, ros_bridge::demand::DemandActions>`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T7_generated_5515cc7a453fbe40 {
    pub f0: T5_Demand,
    pub f1: T8_DemandActions,
}
const _: () = {
    rt::check_layout::<T7_generated_5515cc7a453fbe40>(32, const { rt::pick_layout(4, 8, 8) });
    assert!(core::mem::offset_of!(T7_generated_5515cc7a453fbe40, f0) == 0);
    assert!(core::mem::offset_of!(T7_generated_5515cc7a453fbe40, f1) == 24);
};

/// `ros_bridge::qos::TopicClass`
#[derive(Clone, Copy)]
#[repr(transparent)]
pub struct T11_TopicClass(rt::Blob<{ 1 }, { 1 }, false>);
const _: () = {
    rt::check_layout::<T11_TopicClass>(1, 1);
};

impl T11_TopicClass {
    #[inline(always)]
    pub const unsafe fn v0() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 0, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v1() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 1, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v2() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 2, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v3() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 3, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v4() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 4, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v5() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 5, true);
        it
    }
}

impl rt::Enum for T11_TopicClass {
    #[inline(always)]
    unsafe fn variant(start: *const u8, is_aligned: bool) -> u32 {
        match rt::tag(start, 0, 1, is_aligned) {
            0 => 0,
            1 => 1,
            2 => 2,
            3 => 3,
            4 => 4,
            5 => 5,
            _ => rt::unreachable(),
        }
    }
}

/// `ros_bridge::qos::TrackKind`
#[derive(Clone, Copy)]
#[repr(transparent)]
pub struct T13_TrackKind(rt::Blob<{ 1 }, { 1 }, false>);
const _: () = {
    rt::check_layout::<T13_TrackKind>(1, 1);
};

impl T13_TrackKind {
    #[inline(always)]
    pub const unsafe fn v0() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 0, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v1() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 1, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v2() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 2, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v3() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 3, true);
        it
    }
}

impl rt::Enum for T13_TrackKind {
    #[inline(always)]
    unsafe fn variant(start: *const u8, is_aligned: bool) -> u32 {
        match rt::tag(start, 0, 1, is_aligned) {
            0 => 0,
            1 => 1,
            2 => 2,
            3 => 3,
            _ => rt::unreachable(),
        }
    }
}

/// `ros_bridge::qos::TrackPolicy`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T12_TrackPolicy {
    pub f3: u64,
    pub f4: u64,
    pub f5: u64,
    pub f2: u8,
    pub f1: T13_TrackKind,
    pub f0: bool,
    pub f6: bool,
    pub f7: bool,
    pub f8: bool,
}
const _: () = {
    rt::check_layout::<T12_TrackPolicy>(32, const { rt::pick_layout(4, 8, 8) });
    assert!(core::mem::offset_of!(T12_TrackPolicy, f3) == 0);
    assert!(core::mem::offset_of!(T12_TrackPolicy, f4) == 8);
    assert!(core::mem::offset_of!(T12_TrackPolicy, f5) == 16);
    assert!(core::mem::offset_of!(T12_TrackPolicy, f2) == 24);
    assert!(core::mem::offset_of!(T12_TrackPolicy, f1) == 25);
    assert!(core::mem::offset_of!(T12_TrackPolicy, f0) == 26);
    assert!(core::mem::offset_of!(T12_TrackPolicy, f6) == 27);
    assert!(core::mem::offset_of!(T12_TrackPolicy, f7) == 28);
    assert!(core::mem::offset_of!(T12_TrackPolicy, f8) == 29);
};

/// `core::option::Option<u64>`
#[derive(Clone, Copy)]
#[repr(transparent)]
pub struct T15_Option(
    rt::Blob<{ const { rt::pick_layout(4, 8, 8) } }, { const { rt::pick_layout(3, 2, 2) } }, false>,
);
const _: () = {
    rt::check_layout::<T15_Option>(
        const { rt::pick_layout(12, 16, 16) },
        const { rt::pick_layout(4, 8, 8) },
    );
};

impl T15_Option {
    #[inline(always)]
    pub const unsafe fn v0() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        if const { align_of::<u64>() == 4 } {
            rt::put_tag(start, 0, 4, 0, true);
        } else {
            rt::put_tag(start, 0, 8, 0, true);
        }
        it
    }

    #[inline(always)]
    pub const unsafe fn v1(f0: u64) -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        if const { align_of::<u64>() == 4 } {
            rt::put(start, 4, f0);
            rt::put_tag(start, 0, 4, 1, true);
        } else {
            rt::put(start, 8, f0);
            rt::put_tag(start, 0, 8, 1, true);
        }
        it
    }
}

impl rt::Enum for T15_Option {
    #[inline(always)]
    unsafe fn variant(start: *const u8, is_aligned: bool) -> u32 {
        if const { size_of::<usize>() == 4 } {
            if const { align_of::<u64>() == 4 } {
                match rt::tag(start, 0, 4, is_aligned) {
                    0 => 0,
                    1 => 1,
                    _ => rt::unreachable(),
                }
            } else {
                match rt::tag(start, 0, 8, false) {
                    0 => 0,
                    1 => 1,
                    _ => rt::unreachable(),
                }
            }
        } else {
            match rt::tag(start, 0, 8, is_aligned) {
                0 => 0,
                1 => 1,
                _ => rt::unreachable(),
            }
        }
    }
}

/// `core::option::Option<u8>`
#[derive(Clone, Copy)]
#[repr(transparent)]
pub struct T16_Option(rt::TwoBytes);
const _: () = {
    rt::check_layout::<T16_Option>(2, 1);
};

impl T16_Option {
    #[inline(always)]
    pub const unsafe fn v0() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 0, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v1(f0: u8) -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put(start, 1, f0);
        rt::put_tag(start, 0, 1, 1, true);
        it
    }
}

impl rt::Enum for T16_Option {
    #[inline(always)]
    unsafe fn variant(start: *const u8, is_aligned: bool) -> u32 {
        match rt::tag(start, 0, 1, is_aligned) {
            0 => 0,
            1 => 1,
            _ => rt::unreachable(),
        }
    }
}

/// `ros_bridge::qos::PolicyOverride`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T14_PolicyOverride {
    pub f1: T15_Option,
    pub f2: T15_Option,
    pub f3: T16_Option,
    pub f0: bool,
    pub f4: bool,
    pub f5: bool,
}
const _: () = {
    rt::check_layout::<T14_PolicyOverride>(
        const { rt::pick_layout(32, 40, 40) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(T14_PolicyOverride, f1) == 0);
    assert!(core::mem::offset_of!(T14_PolicyOverride, f2) == const { rt::pick_layout(12, 16, 16) });
    assert!(core::mem::offset_of!(T14_PolicyOverride, f3) == const { rt::pick_layout(24, 32, 32) });
    assert!(core::mem::offset_of!(T14_PolicyOverride, f0) == const { rt::pick_layout(26, 34, 34) });
    assert!(core::mem::offset_of!(T14_PolicyOverride, f4) == const { rt::pick_layout(27, 35, 35) });
    assert!(core::mem::offset_of!(T14_PolicyOverride, f5) == const { rt::pick_layout(28, 36, 36) });
};

/// `ros_bridge::qos::SnapshotBounds`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T17_SnapshotBounds {
    pub f0: u64,
    pub f1: u64,
    pub f2: u64,
}
const _: () = {
    rt::check_layout::<T17_SnapshotBounds>(24, const { rt::pick_layout(4, 8, 8) });
    assert!(core::mem::offset_of!(T17_SnapshotBounds, f0) == 0);
    assert!(core::mem::offset_of!(T17_SnapshotBounds, f1) == 8);
    assert!(core::mem::offset_of!(T17_SnapshotBounds, f2) == 16);
};

/// `ros_bridge::qos::SnapshotResult`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T18_SnapshotResult {
    pub f0: T17_SnapshotBounds,
    pub f1: bool,
}
const _: () = {
    rt::check_layout::<T18_SnapshotResult>(
        const { rt::pick_layout(28, 32, 32) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(T18_SnapshotResult, f0) == 0);
    assert!(core::mem::offset_of!(T18_SnapshotResult, f1) == 24);
};

/// `ros_bridge::qos::WriterSlot`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T19_WriterSlot {
    pub f0: u64,
    pub f1: u64,
    pub f2: u64,
    pub f3: bool,
}
const _: () = {
    rt::check_layout::<T19_WriterSlot>(
        const { rt::pick_layout(28, 32, 32) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(T19_WriterSlot, f0) == 0);
    assert!(core::mem::offset_of!(T19_WriterSlot, f1) == 8);
    assert!(core::mem::offset_of!(T19_WriterSlot, f2) == 16);
    assert!(core::mem::offset_of!(T19_WriterSlot, f3) == 24);
};

/// `ros_bridge::lease::Lease`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T20_Lease {
    pub f0: u64,
    pub f1: u64,
    pub f6: u64,
    pub f7: u64,
    pub f8: u64,
    pub f2: u8,
    pub f3: u8,
    pub f5: u8,
    pub f9: u8,
    pub f4: bool,
}
const _: () = {
    rt::check_layout::<T20_Lease>(48, const { rt::pick_layout(4, 8, 8) });
    assert!(core::mem::offset_of!(T20_Lease, f0) == 0);
    assert!(core::mem::offset_of!(T20_Lease, f1) == 8);
    assert!(core::mem::offset_of!(T20_Lease, f6) == 16);
    assert!(core::mem::offset_of!(T20_Lease, f7) == 24);
    assert!(core::mem::offset_of!(T20_Lease, f8) == 32);
    assert!(core::mem::offset_of!(T20_Lease, f2) == 40);
    assert!(core::mem::offset_of!(T20_Lease, f3) == 41);
    assert!(core::mem::offset_of!(T20_Lease, f5) == 42);
    assert!(core::mem::offset_of!(T20_Lease, f9) == 43);
    assert!(core::mem::offset_of!(T20_Lease, f4) == 44);
};

/// `ros_bridge::lease::LeaseEvent`
#[derive(Clone, Copy)]
#[repr(transparent)]
pub struct T22_LeaseEvent(rt::Blob<{ 1 }, { 1 }, false>);
const _: () = {
    rt::check_layout::<T22_LeaseEvent>(1, 1);
};

impl T22_LeaseEvent {
    #[inline(always)]
    pub const unsafe fn v0() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 0, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v1() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 1, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v2() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 2, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v3() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 3, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v4() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 4, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v5() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 5, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v6() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 6, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v7() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 7, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v8() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 8, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v9() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put_tag(start, 0, 1, 9, true);
        it
    }
}

impl rt::Enum for T22_LeaseEvent {
    #[inline(always)]
    unsafe fn variant(start: *const u8, is_aligned: bool) -> u32 {
        match rt::tag(start, 0, 1, is_aligned) {
            0 => 0,
            1 => 1,
            2 => 2,
            3 => 3,
            4 => 4,
            5 => 5,
            6 => 6,
            7 => 7,
            8 => 8,
            9 => 9,
            _ => rt::unreachable(),
        }
    }
}

/// `ros_bridge::lease::LeaseResult`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T21_LeaseResult {
    pub f0: T20_Lease,
    pub f1: T22_LeaseEvent,
    pub f2: bool,
    pub f3: bool,
}
const _: () = {
    rt::check_layout::<T21_LeaseResult>(
        const { rt::pick_layout(52, 56, 56) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(T21_LeaseResult, f0) == 0);
    assert!(core::mem::offset_of!(T21_LeaseResult, f1) == 48);
    assert!(core::mem::offset_of!(T21_LeaseResult, f2) == 49);
    assert!(core::mem::offset_of!(T21_LeaseResult, f3) == 50);
};

/// `generated_5515cc7a453fbe40<non_null, core::slice::RefSlice<u8>>`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T24_generated_5515cc7a453fbe40 {
    pub f0: *mut u8,
    pub f1: T0_RefSlice,
}
const _: () = {
    rt::check_layout::<T24_generated_5515cc7a453fbe40>(
        const { rt::pick(12, 24) },
        const { rt::pick(4, 8) },
    );
    assert!(core::mem::offset_of!(T24_generated_5515cc7a453fbe40, f0) == 0);
    assert!(core::mem::offset_of!(T24_generated_5515cc7a453fbe40, f1) == const { rt::pick(4, 8) });
};

/// `core::option::Option<generated_5515cc7a453fbe40<non_null, core::slice::RefSlice<u8>>>`
#[derive(Clone, Copy)]
#[repr(transparent)]
pub struct T23_Option(rt::Blob<{ const { rt::pick(4, 8) } }, { 3 }, true>);
const _: () = {
    rt::check_layout::<T23_Option>(const { rt::pick(12, 24) }, const { rt::pick(4, 8) });
};

impl T23_Option {
    #[inline(always)]
    pub const unsafe fn v0() -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        if const { size_of::<usize>() == 4 } {
            rt::put_tag(start, 0, 4, 0, true);
        } else {
            rt::put_tag(start, 0, 8, 0, true);
        }
        it
    }

    #[inline(always)]
    pub const unsafe fn v1(f0: T24_generated_5515cc7a453fbe40) -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put(start, 0, f0);
        it
    }
}

impl rt::Enum for T23_Option {
    #[inline(always)]
    unsafe fn variant(start: *const u8, is_aligned: bool) -> u32 {
        if const { size_of::<usize>() == 4 } {
            match rt::tag(start, 0, 4, is_aligned) {
                0 => 0,
                _ => 1,
            }
        } else {
            match rt::tag(start, 0, 8, is_aligned) {
                0 => 0,
                _ => 1,
            }
        }
    }
}

/// `generated_5515cc7a453fbe40<core::slice::RefSlice<u8>, core::slice::RefSlice<u8>>`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T25_generated_5515cc7a453fbe40 {
    pub f0: T0_RefSlice,
    pub f1: T0_RefSlice,
}
const _: () = {
    rt::check_layout::<T25_generated_5515cc7a453fbe40>(
        const { rt::pick(16, 32) },
        const { rt::pick(4, 8) },
    );
    assert!(core::mem::offset_of!(T25_generated_5515cc7a453fbe40, f0) == 0);
    assert!(core::mem::offset_of!(T25_generated_5515cc7a453fbe40, f1) == const { rt::pick(8, 16) });
};

/// `core::result::Result<bool, bool>`
#[derive(Clone, Copy)]
#[repr(transparent)]
pub struct T26_Result(rt::TwoBytes);
const _: () = {
    rt::check_layout::<T26_Result>(2, 1);
};

impl T26_Result {
    #[inline(always)]
    pub const unsafe fn v0(f0: bool) -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put(start, 1, f0);
        rt::put_tag(start, 0, 1, 0, true);
        it
    }

    #[inline(always)]
    pub const unsafe fn v1(f0: bool) -> Self {
        let mut it = rt::uninit::<Self>();
        let start = (&raw mut it).cast::<u8>();
        rt::put(start, 1, f0);
        rt::put_tag(start, 0, 1, 1, true);
        it
    }
}

impl rt::Enum for T26_Result {
    #[inline(always)]
    unsafe fn variant(start: *const u8, is_aligned: bool) -> u32 {
        match rt::tag(start, 0, 1, is_aligned) {
            0 => 0,
            1 => 1,
            _ => rt::unreachable(),
        }
    }
}

/// `generated_5515cc7a453fbe40<usize, bool>`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T27_generated_5515cc7a453fbe40 {
    pub f0: usize,
    pub f1: bool,
}
const _: () = {
    rt::check_layout::<T27_generated_5515cc7a453fbe40>(
        const { rt::pick(8, 16) },
        const { rt::pick(4, 8) },
    );
    assert!(core::mem::offset_of!(T27_generated_5515cc7a453fbe40, f0) == 0);
    assert!(core::mem::offset_of!(T27_generated_5515cc7a453fbe40, f1) == const { rt::pick(4, 8) });
};

/// `generated_5515cc7a453fbe40<usize, usize>`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T28_generated_5515cc7a453fbe40 {
    pub f0: usize,
    pub f1: usize,
}
const _: () = {
    rt::check_layout::<T28_generated_5515cc7a453fbe40>(
        const { rt::pick(8, 16) },
        const { rt::pick(4, 8) },
    );
    assert!(core::mem::offset_of!(T28_generated_5515cc7a453fbe40, f0) == 0);
    assert!(core::mem::offset_of!(T28_generated_5515cc7a453fbe40, f1) == const { rt::pick(4, 8) });
};

/// `generated_2ddfb47c19085556<usize, usize, u64>`
#[derive(Clone, Copy)]
#[repr(C)]
pub struct T29_generated_2ddfb47c19085556 {
    pub f0: usize,
    pub f1: usize,
    pub f2: u64,
}
const _: () = {
    rt::check_layout::<T29_generated_2ddfb47c19085556>(
        const { rt::pick(16, 24) },
        const { rt::pick_layout(4, 8, 8) },
    );
    assert!(core::mem::offset_of!(T29_generated_2ddfb47c19085556, f0) == 0);
    assert!(core::mem::offset_of!(T29_generated_2ddfb47c19085556, f1) == const { rt::pick(4, 8) });
    assert!(core::mem::offset_of!(T29_generated_2ddfb47c19085556, f2) == const { rt::pick(8, 16) });
};

/// `ros_bridge::paths::check_path`
pub unsafe fn f0_check_path(mut _0: T0_RefSlice) -> T1_PathCheck {
    let mut _1: T1_PathCheck;
    let mut _2: u64;
    let mut _3: usize;
    let mut _4: bool;
    let mut _5: T2_PathError;
    let mut _6: bool;
    let mut _7: T2_PathError;
    let mut _8: T0_RefSlice;
    let mut _9: u64;
    let mut _10: *mut u8;
    let mut _12: usize;
    _3 = f45_len(_0);
    _2 = _3 as u64;
    _4 = _2 > 4096u64;
    if _4 {
        _5 = T2_PathError::v3();
        _1 = f46_result(false, 0u64, _2, _5);
    } else {
        _6 = _2 == 0u64;
        if _6 {
            _7 = T2_PathError::v0();
            _1 = f46_result(false, 0u64, 0u64, _7);
        } else {
            _12 = _0.f1;
            _10 = _0.f0;
            _8 = T0_RefSlice {
                f0: rt::non_null_field(_10),
                f1: _12,
            };
            _9 = f47_saturating_add(_2, 1u64);
            _1 = f48_scan(_8, 1u64, 0u64, 0u64, 0u64, false, 0u64, _9);
        }
    }
    return _1;
}

/// `ros_bridge::paths::check_segments`
pub unsafe fn f1_check_segments(mut _0: u64, mut _1: u64) -> T1_PathCheck {
    let mut _2: T1_PathCheck;
    _2 = f2_check_path_contract(_0, _1, false, false, false);
    return _2;
}

/// `ros_bridge::paths::check_path_contract`
pub unsafe fn f2_check_path_contract(
    mut _0: u64,
    mut _1: u64,
    mut _2: bool,
    mut _3: bool,
    mut _4: bool,
) -> T1_PathCheck {
    let mut _5: T1_PathCheck;
    let mut _6: bool;
    let mut _7: T2_PathError;
    let mut _8: bool;
    let mut _9: T2_PathError;
    let mut _10: T2_PathError;
    let mut _11: T2_PathError;
    let mut _12: bool;
    let mut _13: T2_PathError;
    let mut _14: bool;
    let mut _15: T2_PathError;
    let mut _16: T2_PathError;
    _6 = _0 > 4096u64;
    if _6 {
        _7 = T2_PathError::v3();
        _5 = f46_result(false, _1, _0, _7);
    } else {
        _8 = _0 == 0u64;
        if _8 {
            _9 = T2_PathError::v0();
            _5 = f46_result(false, _1, _0, _9);
        } else {
            if _4 {
                _10 = T2_PathError::v5();
                _5 = f46_result(false, _1, _0, _10);
            } else {
                if _3 {
                    _11 = T2_PathError::v2();
                    _5 = f46_result(false, _1, _0, _11);
                } else {
                    'b0: {
                        'b1: {
                            'b2: {
                                'b3: {
                                    if _2 {
                                    } else {
                                        break 'b3;
                                    }
                                    break 'b2;
                                }
                                _12 = _1 == 0u64;
                                if _12 {
                                } else {
                                    break 'b1;
                                }
                            }
                            _13 = T2_PathError::v1();
                            _5 = f46_result(false, _1, _0, _13);
                            break 'b0;
                        }
                        _14 = _1 > 32u64;
                        if _14 {
                            _15 = T2_PathError::v4();
                            _5 = f46_result(false, _1, _0, _15);
                        } else {
                            _16 = T2_PathError::v0();
                            _5 = f46_result(true, _1, _0, _16);
                        }
                    }
                }
            }
        }
    }
    return _5;
}

/// `ros_bridge::paths::escape_topic`
pub unsafe fn f3_escape_topic(mut _0: T0_RefSlice) -> T1_PathCheck {
    let mut _1: T1_PathCheck;
    let mut _2: T0_RefSlice;
    let mut _3: u64;
    let mut _4: u64;
    let mut _5: usize;
    let mut _6: *mut u8;
    let mut _8: usize;
    _8 = _0.f1;
    _6 = _0.f0;
    _2 = T0_RefSlice {
        f0: rt::non_null_field(_6),
        f1: _8,
    };
    _5 = f45_len(_0);
    _4 = _5 as u64;
    _3 = f47_saturating_add(_4, 1u64);
    _1 = f49_escaped_topic(_2, 0u64, _3);
    return _1;
}

/// `ros_bridge::paths::unescape_topic`
pub unsafe fn f4_unescape_topic(mut _0: T0_RefSlice) -> T1_PathCheck {
    let mut _1: T1_PathCheck;
    let mut _2: bool;
    let mut _3: u64;
    let mut _4: usize;
    let mut _5: u64;
    let mut _6: usize;
    let mut _7: T2_PathError;
    let mut _8: T0_RefSlice;
    let mut _9: u64;
    let mut _10: u64;
    let mut _11: usize;
    let mut _12: *mut u8;
    let mut _14: usize;
    _4 = f45_len(_0);
    _3 = _4 as u64;
    _2 = _3 > 4096u64;
    if _2 {
        _6 = f45_len(_0);
        _5 = _6 as u64;
        _7 = T2_PathError::v3();
        _1 = f46_result(false, 1u64, _5, _7);
    } else {
        _14 = _0.f1;
        _12 = _0.f0;
        _8 = T0_RefSlice {
            f0: rt::non_null_field(_12),
            f1: _14,
        };
        _11 = f45_len(_0);
        _10 = _11 as u64;
        _9 = f47_saturating_add(_10, 1u64);
        _1 = f50_canonical_topic(_8, 0u64, _9);
    }
    return _1;
}

/// `ros_bridge::paths::broadcast_path`
pub unsafe fn f5_broadcast_path(mut _0: T0_RefSlice) -> T1_PathCheck {
    let mut _1: T1_PathCheck;
    let mut _2: T0_RefSlice;
    let mut _3: *mut u8;
    let mut _5: usize;
    _5 = _0.f1;
    _3 = _0.f0;
    _2 = T0_RefSlice {
        f0: rt::non_null_field(_3),
        f1: _5,
    };
    _1 = f51_append(_2, 4u64, 1u64);
    return _1;
}

/// `ros_bridge::paths::track_path`
pub unsafe fn f6_track_path(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> T1_PathCheck {
    let mut _2: T1_PathCheck;
    let mut _3: T1_PathCheck;
    let mut _4: T0_RefSlice;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: T0_RefSlice;
    let mut _8: u64;
    let mut _9: u64;
    let mut _10: *mut u8;
    let mut _12: usize;
    _12 = _1.f1;
    _10 = _1.f0;
    _4 = T0_RefSlice {
        f0: rt::non_null_field(_10),
        f1: _12,
    };
    _3 = f3_escape_topic(_4);
    _6 = _3.f0;
    _5 = !_6;
    if _5 {
        _2 = _3;
    } else {
        _12 = _0.f1;
        _10 = _0.f0;
        _7 = T0_RefSlice {
            f0: rt::non_null_field(_10),
            f1: _12,
        };
        _9 = _3.f2;
        _8 = f47_saturating_add(7u64, _9);
        _2 = f51_append(_7, _8, 3u64);
    }
    return _2;
}

/// `ros_bridge::paths::service_path`
/// `ros_bridge::paths::action_path`
/// `ros_bridge::paths::publish_path`
pub unsafe fn f7_service_path(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> T1_PathCheck {
    let mut _2: T1_PathCheck;
    let mut _3: T1_PathCheck;
    let mut _4: T0_RefSlice;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: T0_RefSlice;
    let mut _8: u64;
    let mut _9: u64;
    let mut _10: *mut u8;
    let mut _12: usize;
    _12 = _1.f1;
    _10 = _1.f0;
    _4 = T0_RefSlice {
        f0: rt::non_null_field(_10),
        f1: _12,
    };
    _3 = f3_escape_topic(_4);
    _6 = _3.f0;
    _5 = !_6;
    if _5 {
        _2 = _3;
    } else {
        _12 = _0.f1;
        _10 = _0.f0;
        _7 = T0_RefSlice {
            f0: rt::non_null_field(_10),
            f1: _12,
        };
        _9 = _3.f2;
        _8 = f47_saturating_add(10u64, _9);
        _2 = f51_append(_7, _8, 3u64);
    }
    return _2;
}

/// `ros_bridge::paths::camera_path`
pub unsafe fn f10_camera_path(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> T1_PathCheck {
    let mut _2: T1_PathCheck;
    let mut _3: T1_PathCheck;
    let mut _4: T0_RefSlice;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: T0_RefSlice;
    let mut _8: u64;
    let mut _9: u64;
    let mut _10: *mut u8;
    let mut _12: usize;
    _12 = _1.f1;
    _10 = _1.f0;
    _4 = T0_RefSlice {
        f0: rt::non_null_field(_10),
        f1: _12,
    };
    _3 = f3_escape_topic(_4);
    _6 = _3.f0;
    _5 = !_6;
    if _5 {
        _2 = _3;
    } else {
        _12 = _0.f1;
        _10 = _0.f0;
        _7 = T0_RefSlice {
            f0: rt::non_null_field(_10),
            f1: _12,
        };
        _9 = _3.f2;
        _8 = f47_saturating_add(10u64, _9);
        _2 = f51_append(_7, _8, 2u64);
    }
    return _2;
}

/// `ros_bridge::paths::command_path`
pub unsafe fn f11_command_path(
    mut _0: T0_RefSlice,
    mut _1: u8,
    mut _2: T0_RefSlice,
) -> T1_PathCheck {
    let mut _3: T1_PathCheck;
    let mut _4: bool;
    let mut _5: T0_RefSlice;
    let mut _6: T0_RefSlice;
    let mut _7: T1_PathCheck;
    let mut _8: T0_RefSlice;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: T0_RefSlice;
    let mut _12: u64;
    let mut _13: u64;
    let mut _14: u64;
    let mut _15: u64;
    let mut _16: u64;
    let mut _17: *mut u8;
    let mut _19: usize;
    _4 = _1 == 0u8;
    if _4 {
        _19 = _0.f1;
        _17 = _0.f0;
        _5 = T0_RefSlice {
            f0: rt::non_null_field(_17),
            f1: _19,
        };
        _19 = _2.f1;
        _17 = _2.f0;
        _6 = T0_RefSlice {
            f0: rt::non_null_field(_17),
            f1: _19,
        };
        _3 = f12_unranked_command_path(_5, _6);
    } else {
        _19 = _2.f1;
        _17 = _2.f0;
        _8 = T0_RefSlice {
            f0: rt::non_null_field(_17),
            f1: _19,
        };
        _7 = f3_escape_topic(_8);
        _10 = _7.f0;
        _9 = !_10;
        if _9 {
            _3 = _7;
        } else {
            _19 = _0.f1;
            _17 = _0.f0;
            _11 = T0_RefSlice {
                f0: rt::non_null_field(_17),
                f1: _19,
            };
            _15 = _1 as u64;
            _14 = f52_decimal_digits(_15);
            _13 = f47_saturating_add(16u64, _14);
            _16 = _7.f2;
            _12 = f47_saturating_add(_13, _16);
            _3 = f51_append(_11, _12, 4u64);
        }
    }
    return _3;
}

/// `ros_bridge::paths::unranked_command_path`
pub unsafe fn f12_unranked_command_path(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> T1_PathCheck {
    let mut _2: T1_PathCheck;
    let mut _3: T1_PathCheck;
    let mut _4: T0_RefSlice;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: T0_RefSlice;
    let mut _9: T2_PathError;
    let mut _10: T0_RefSlice;
    let mut _11: u64;
    let mut _12: u64;
    let mut _13: *mut u8;
    let mut _15: usize;
    _15 = _1.f1;
    _13 = _1.f0;
    _4 = T0_RefSlice {
        f0: rt::non_null_field(_13),
        f1: _15,
    };
    _3 = f3_escape_topic(_4);
    _6 = _3.f0;
    _5 = !_6;
    if _5 {
        _2 = _3;
    } else {
        _15 = _1.f1;
        _13 = _1.f0;
        _8 = T0_RefSlice {
            f0: rt::non_null_field(_13),
            f1: _15,
        };
        _7 = f53_rank_prefix(_8, 0u64);
        if _7 {
            _9 = T2_PathError::v5();
            _2 = f46_result(false, 0u64, 0u64, _9);
        } else {
            _15 = _0.f1;
            _13 = _0.f0;
            _10 = T0_RefSlice {
                f0: rt::non_null_field(_13),
                f1: _15,
            };
            _12 = _3.f2;
            _11 = f47_saturating_add(10u64, _12);
            _2 = f51_append(_10, _11, 3u64);
        }
    }
    return _2;
}

/// `ros_bridge::paths::parse_command_path`
pub unsafe fn f13_parse_command_path(mut _0: T0_RefSlice) -> T3_CommandPath {
    let mut _1: T3_CommandPath;
    let mut _2: T1_PathCheck;
    let mut _3: bool;
    let mut _4: usize;
    let mut _5: T3_CommandPath;
    let mut _6: T2_PathError;
    let mut _7: T0_RefSlice;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: T0_RefSlice;
    let mut _12: T2_PathError;
    let mut _13: bool;
    let mut _14: bool;
    let mut _15: T0_RefSlice;
    let mut _16: u64;
    let mut _17: T0_RefSlice;
    let mut _18: T0_RefSlice;
    let mut _19: T0_RefSlice;
    let mut _20: u64;
    let mut _21: usize;
    let mut _22: bool;
    let mut _23: bool;
    let mut _24: bool;
    let mut _25: T0_RefSlice;
    let mut _26: u64;
    let mut _27: T1_PathCheck;
    let mut _28: T0_RefSlice;
    let mut _29: bool;
    let mut _30: u64;
    let mut _31: T2_PathError;
    let mut _32: T2_PathError;
    let mut _33: bool;
    let mut _34: T0_RefSlice;
    let mut _35: T2_PathError;
    let mut _36: *mut u8;
    let mut _38: usize;
    _4 = f45_len(_0);
    _3 = _4 == 0usize;
    if _3 {
        _6 = T2_PathError::v0();
        _5 = T3_CommandPath {
            f0: false,
            f1: 0u8,
            f2: false,
            f3: 0u64,
            f4: _6,
        };
        return _5;
    }
    _38 = _0.f1;
    _36 = _0.f0;
    _7 = T0_RefSlice {
        f0: rt::non_null_field(_36),
        f1: _38,
    };
    _2 = f0_check_path(_7);
    _9 = _2.f0;
    _8 = !_9;
    if _8 {
        _38 = _0.f1;
        _36 = _0.f0;
        _11 = T0_RefSlice {
            f0: rt::non_null_field(_36),
            f1: _38,
        };
        _10 = f53_rank_prefix(_11, 0u64);
        _12 = _2.f3;
        _1 = T3_CommandPath {
            f0: false,
            f1: 0u8,
            f2: _10,
            f3: 0u64,
            f4: _12,
        };
    } else {
        'b0: {
            'b1: {
                _38 = _0.f1;
                _36 = _0.f0;
                _15 = T0_RefSlice {
                    f0: rt::non_null_field(_36),
                    f1: _38,
                };
                _13 = f53_rank_prefix(_15, 0u64);
                if _13 {
                } else {
                    break 'b1;
                }
                _16 = _2.f1;
                _14 = _16 == 2u64;
                if _14 {
                } else {
                    break 'b1;
                }
                _38 = _0.f1;
                _36 = _0.f0;
                _18 = T0_RefSlice {
                    f0: rt::non_null_field(_36),
                    f1: _38,
                };
                _17 = f54_skip(_18, 5u64);
                _38 = _17.f1;
                _36 = _17.f0;
                _19 = T0_RefSlice {
                    f0: rt::non_null_field(_36),
                    f1: _38,
                };
                _21 = f45_len(_0);
                _20 = _21 as u64;
                _1 = f55_parse_rank(_19, 0u64, 0u64, false, _20);
                break 'b0;
            }
            'b2: {
                'b3: {
                    _38 = _0.f1;
                    _36 = _0.f0;
                    _25 = T0_RefSlice {
                        f0: rt::non_null_field(_36),
                        f1: _38,
                    };
                    _24 = f53_rank_prefix(_25, 0u64);
                    _22 = !_24;
                    if _22 {
                    } else {
                        break 'b3;
                    }
                    _26 = _2.f1;
                    _23 = _26 == 1u64;
                    if _23 {
                    } else {
                        break 'b3;
                    }
                    _38 = _0.f1;
                    _36 = _0.f0;
                    _28 = T0_RefSlice {
                        f0: rt::non_null_field(_36),
                        f1: _38,
                    };
                    _27 = f4_unescape_topic(_28);
                    _29 = _27.f0;
                    if _29 {
                        _30 = _27.f2;
                        _31 = T2_PathError::v0();
                        _1 = T3_CommandPath {
                            f0: true,
                            f1: 0u8,
                            f2: false,
                            f3: _30,
                            f4: _31,
                        };
                    } else {
                        _32 = _27.f3;
                        _1 = T3_CommandPath {
                            f0: false,
                            f1: 0u8,
                            f2: false,
                            f3: 0u64,
                            f4: _32,
                        };
                    }
                    break 'b2;
                }
                _38 = _0.f1;
                _36 = _0.f0;
                _34 = T0_RefSlice {
                    f0: rt::non_null_field(_36),
                    f1: _38,
                };
                _33 = f53_rank_prefix(_34, 0u64);
                _35 = T2_PathError::v1();
                _1 = T3_CommandPath {
                    f0: false,
                    f1: 0u8,
                    f2: _33,
                    f3: 0u64,
                    f4: _35,
                };
            }
        }
    }
    return _1;
}

/// `ros_bridge::paths::escape_code`
pub unsafe fn f14_escape_code(mut _0: u8) -> u16 {
    let mut _1: u16;
    let mut _2: bool;
    let mut _3: u8;
    let mut _4: u16;
    _3 = f16_escaped_byte_len(_0);
    _2 = _3 == 3u8;
    if _2 {
        _4 = _0 as u16;
        _1 = 4096u16 | _4;
    } else {
        _1 = _0 as u16;
    }
    return _1;
}

/// `ros_bridge::paths::unescape_code`
pub unsafe fn f15_unescape_code(mut _0: u16) -> u8 {
    let mut _1: u8;
    let mut _2: bool;
    let mut _3: u16;
    let mut _4: u16;
    let mut _5: u16;
    _3 = _0 & 61440u16;
    _2 = _3 == 4096u16;
    if _2 {
        _4 = _0 & 255u16;
        _1 = rt::exact!(_4, u16, u8);
    } else {
        _5 = _0 & 255u16;
        _1 = rt::exact!(_5, u16, u8);
    }
    return _1;
}

/// `ros_bridge::paths::escaped_byte_len`
pub unsafe fn f16_escaped_byte_len(mut _0: u8) -> u8 {
    let mut _1: u8;
    let mut _2: bool;
    _2 = f56_is_safe_topic_byte(_0);
    if _2 {
        _1 = 1u8;
    } else {
        _1 = 3u8;
    }
    return _1;
}

/// `ros_bridge::paths::escape_byte_at`
pub unsafe fn f17_escape_byte_at(mut _0: u8, mut _1: u8) -> u8 {
    let mut _2: u8;
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: u8;
    let mut _8: bool;
    let mut _9: u8;
    _3 = f56_is_safe_topic_byte(_0);
    if _3 {
        _4 = _1 == 0u8;
        if _4 {
            _2 = _0;
        } else {
            _2 = 0u8;
        }
    } else {
        _5 = _1 == 0u8;
        if _5 {
            _2 = 37u8;
        } else {
            _6 = _1 == 1u8;
            if _6 {
                _7 = rt::Int::shr(_0, 4i32 as u64);
                _2 = f57_hex_digit(_7);
            } else {
                _8 = _1 == 2u8;
                if _8 {
                    _9 = _0 & 15u8;
                    _2 = f57_hex_digit(_9);
                } else {
                    _2 = 0u8;
                }
            }
        }
    }
    return _2;
}

/// `ros_bridge::paths::decode_escape`
pub unsafe fn f18_decode_escape(mut _0: u8, mut _1: u8, mut _2: u8) -> T4_DecodedByte {
    let mut _3: T4_DecodedByte;
    let mut _4: T4_DecodedByte;
    let mut _5: T4_DecodedByte;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: u8;
    let mut _12: u8;
    let mut _13: u8;
    let mut _14: u8;
    _4 = f58_decode_hex(_1);
    _5 = f58_decode_hex(_2);
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    'b4: {
                        'b5: {
                            _6 = _0 != 37u8;
                            if _6 {
                            } else {
                                break 'b5;
                            }
                            break 'b4;
                        }
                        _9 = _4.f0;
                        _7 = !_9;
                        if _7 {
                        } else {
                            break 'b3;
                        }
                    }
                    break 'b2;
                }
                _10 = _5.f0;
                _8 = !_10;
                if _8 {
                } else {
                    break 'b1;
                }
            }
            _3 = T4_DecodedByte { f0: false, f1: 0u8 };
            break 'b0;
        }
        _13 = _4.f1;
        _12 = rt::Int::shl(_13, 4i32 as u64);
        _14 = _5.f1;
        _11 = _12 | _14;
        _3 = T4_DecodedByte { f0: true, f1: _11 };
    }
    return _3;
}

/// `ros_bridge::paths::path_byte_at`
pub unsafe fn f19_path_byte_at(
    mut _0: T0_RefSlice,
    mut _1: u8,
    mut _2: u8,
    mut _3: T0_RefSlice,
    mut _4: u64,
) -> u8 {
    let mut _5: u8;
    let mut _6: T1_PathCheck;
    let mut _7: T0_RefSlice;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: bool;
    let mut _12: bool;
    let mut _13: bool;
    let mut _14: bool;
    let mut _15: T0_RefSlice;
    let mut _16: bool;
    let mut _17: u64;
    let mut _18: usize;
    let mut _19: usize;
    let mut _20: u64;
    let mut _21: u64;
    let mut _22: u64;
    let mut _23: usize;
    let mut _24: bool;
    let mut _25: bool;
    let mut _26: bool;
    let mut _27: u64;
    let mut _28: u64;
    let mut _29: T0_RefSlice;
    let mut _30: u64;
    let mut _31: u64;
    let mut _32: u64;
    let mut _33: usize;
    let mut _34: bool;
    let mut _35: u64;
    let mut _36: u64;
    let mut _37: bool;
    let mut _38: u64;
    let mut _39: u64;
    let mut _40: u64;
    let mut _41: bool;
    let mut _42: u64;
    let mut _43: u64;
    let mut _44: u64;
    let mut _45: bool;
    let mut _46: u64;
    let mut _47: u64;
    let mut _48: u64;
    let mut _49: bool;
    let mut _50: u64;
    let mut _51: u64;
    let mut _52: u64;
    let mut _53: bool;
    let mut _54: bool;
    let mut _55: bool;
    let mut _56: bool;
    let mut _57: u64;
    let mut _58: u64;
    let mut _59: T0_RefSlice;
    let mut _60: u64;
    let mut _61: u64;
    let mut _62: u64;
    let mut _63: usize;
    let mut _64: *mut u8;
    let mut _66: usize;
    let mut _70: *mut u8;
    _66 = _3.f1;
    _64 = _3.f0;
    _7 = T0_RefSlice {
        f0: rt::non_null_field(_64),
        f1: _66,
    };
    _6 = f3_escape_topic(_7);
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    'b4: {
                        'b5: {
                            _8 = _1 > 6u8;
                            if _8 {
                            } else {
                                break 'b5;
                            }
                            break 'b4;
                        }
                        _9 = _1 != 0u8;
                        if _9 {
                        } else {
                            break 'b3;
                        }
                        _14 = _6.f0;
                        _10 = !_14;
                        if _10 {
                        } else {
                            break 'b3;
                        }
                    }
                    break 'b2;
                }
                _11 = _1 == 6u8;
                if _11 {
                } else {
                    break 'b1;
                }
                _12 = _2 == 0u8;
                if _12 {
                } else {
                    break 'b1;
                }
                _66 = _3.f1;
                _64 = _3.f0;
                _15 = T0_RefSlice {
                    f0: rt::non_null_field(_64),
                    f1: _66,
                };
                _13 = f53_rank_prefix(_15, 0u64);
                if _13 {
                } else {
                    break 'b1;
                }
            }
            _5 = 0u8;
            break 'b0;
        }
        _18 = f45_len(_0);
        _17 = _18 as u64;
        _16 = _4 < _17;
        if _16 {
            _19 = rt::exact!(_4, u64, usize);
            _66 = _0.f1;
            _64 = _0.f0;
            _66 = rt::Int::sub(_66, _19);
            _66 = rt::Int::sub(_66, 1usize);
            _70 = _64.wrapping_add(_19);
            _5 = _70.read();
        } else {
            _23 = f45_len(_0);
            _22 = _23 as u64;
            _20 = f59_saturating_sub(_4, _22);
            _21 = f60_path_literal_len(_1, _2);
            _24 = _1 == 5u8;
            if _24 {
                _25 = _20 < _21;
                if _25 {
                    _5 = f61_path_literal_byte(_1, _2, _20);
                } else {
                    _28 = _6.f2;
                    _27 = f47_saturating_add(_21, _28);
                    _26 = _20 < _27;
                    if _26 {
                        _66 = _3.f1;
                        _64 = _3.f0;
                        _29 = T0_RefSlice {
                            f0: rt::non_null_field(_64),
                            f1: _66,
                        };
                        _30 = f59_saturating_sub(_20, _21);
                        _33 = f45_len(_3);
                        _32 = _33 as u64;
                        _31 = f47_saturating_add(_32, 1u64);
                        _5 = f62_escaped_name_byte(_29, _30, _31);
                    } else {
                        _36 = _6.f2;
                        _35 = f47_saturating_add(_21, _36);
                        _34 = _20 == _35;
                        if _34 {
                            _5 = 46u8;
                        } else {
                            _40 = _6.f2;
                            _39 = f47_saturating_add(_21, _40);
                            _38 = f47_saturating_add(_39, 1u64);
                            _37 = _20 == _38;
                            if _37 {
                                _5 = 104u8;
                            } else {
                                _44 = _6.f2;
                                _43 = f47_saturating_add(_21, _44);
                                _42 = f47_saturating_add(_43, 2u64);
                                _41 = _20 == _42;
                                if _41 {
                                    _5 = 97u8;
                                } else {
                                    _48 = _6.f2;
                                    _47 = f47_saturating_add(_21, _48);
                                    _46 = f47_saturating_add(_47, 3u64);
                                    _45 = _20 == _46;
                                    if _45 {
                                        _5 = 110u8;
                                    } else {
                                        _52 = _6.f2;
                                        _51 = f47_saturating_add(_21, _52);
                                        _50 = f47_saturating_add(_51, 4u64);
                                        _49 = _20 == _50;
                                        if _49 {
                                            _5 = 103u8;
                                        } else {
                                            _5 = 0u8;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            } else {
                _53 = _1 == 0u8;
                if _53 {
                    _54 = _20 < _21;
                    if _54 {
                        _5 = f61_path_literal_byte(_1, _2, _20);
                    } else {
                        _5 = 0u8;
                    }
                } else {
                    _55 = _20 < _21;
                    if _55 {
                        _5 = f61_path_literal_byte(_1, _2, _20);
                    } else {
                        _58 = _6.f2;
                        _57 = f47_saturating_add(_21, _58);
                        _56 = _20 < _57;
                        if _56 {
                            _66 = _3.f1;
                            _64 = _3.f0;
                            _59 = T0_RefSlice {
                                f0: rt::non_null_field(_64),
                                f1: _66,
                            };
                            _60 = f59_saturating_sub(_20, _21);
                            _63 = f45_len(_3);
                            _62 = _63 as u64;
                            _61 = f47_saturating_add(_62, 1u64);
                            _5 = f62_escaped_name_byte(_59, _60, _61);
                        } else {
                            _5 = 0u8;
                        }
                    }
                }
            }
        }
    }
    return _5;
}

/// `ros_bridge::demand::demand_step`
pub unsafe fn f20_demand_step(
    mut _0: T5_Demand,
    mut _1: u64,
    mut _2: u64,
) -> T7_generated_5515cc7a453fbe40 {
    let mut _3: *mut u8;
    let mut _4: T7_generated_5515cc7a453fbe40;
    let mut _5: bool;
    let mut _6: T8_DemandActions;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: T5_Demand;
    let mut _12: bool;
    let mut _13: bool;
    let mut _14: *mut u8;
    let mut _15: *mut u8;
    let mut _16: *mut u8;
    let mut _17: bool;
    let mut _18: bool;
    let mut _19: *mut u8;
    let mut _20: *mut u8;
    let mut _21: *mut u8;
    let mut _22: T5_Demand;
    let mut _23: bool;
    let mut _24: bool;
    let mut _25: T6_DemandOrigin;
    let mut _26: bool;
    let mut _27: bool;
    let mut _28: bool;
    {
        let mut storage = core::mem::MaybeUninit::<T5_Demand>::uninit();
        _3 = (&raw mut storage).cast::<u8>();
        _3.cast::<T5_Demand>().write(_0);
        'b0: {
            'b1: {
                'b2: {
                    'b3: {
                        _9 = _3.wrapping_add(18).cast::<bool>().read();
                        if _9 {
                        } else {
                            break 'b3;
                        }
                        break 'b2;
                    }
                    _10 = _3.wrapping_add(19).cast::<bool>().read();
                    if _10 {
                    } else {
                        break 'b1;
                    }
                }
                _5 = true;
                break 'b0;
            }
            _5 = false;
        }
        _11 = _3.cast::<T5_Demand>().read();
        _6 = f21_demand_actions(_11, _1, _2);
        'b4: {
            'b5: {
                _14 = _3.wrapping_add(20);
                _16 = S0_promoted_0.get();
                _15 = _16;
                _12 = f63_eq(_14, _15);
                if _12 {
                } else {
                    break 'b5;
                }
                'b6: {
                    'b7: {
                        if _5 {
                        } else {
                            break 'b7;
                        }
                        break 'b6;
                    }
                    _13 = _1 > 0u64;
                    if _13 {
                    } else {
                        break 'b5;
                    }
                }
                _7 = true;
                break 'b4;
            }
            _7 = false;
        }
        'b8: {
            'b9: {
                _19 = _3.wrapping_add(20);
                _21 = S1_promoted_1.get();
                _20 = _21;
                _17 = f63_eq(_19, _20);
                if _17 {
                } else {
                    break 'b9;
                }
                _18 = _2 > 0u64;
                if _18 {
                } else {
                    break 'b9;
                }
                _8 = true;
                break 'b8;
            }
            _8 = false;
        }
        _23 = _3.wrapping_add(18).cast::<bool>().read();
        _24 = _3.wrapping_add(19).cast::<bool>().read();
        _25 = _3.wrapping_add(20).cast::<T6_DemandOrigin>().read();
        'b10: {
            'b11: {
                'b12: {
                    'b13: {
                        _27 = _3.wrapping_add(21).cast::<bool>().read();
                        if _27 {
                        } else {
                            break 'b13;
                        }
                        break 'b12;
                    }
                    _28 = _6.f4;
                    if _28 {
                    } else {
                        break 'b11;
                    }
                }
                _26 = true;
                break 'b10;
            }
            _26 = false;
        }
        _22 = T5_Demand {
            f0: _1,
            f1: _2,
            f2: _7,
            f3: _8,
            f4: _23,
            f5: _24,
            f6: _25,
            f7: _26,
        };
        _4 = T7_generated_5515cc7a453fbe40 { f0: _22, f1: _6 };
        return _4;
    }
    rt::unreachable()
}

/// `ros_bridge::demand::demand_actions`
pub unsafe fn f21_demand_actions(mut _0: T5_Demand, mut _1: u64, mut _2: u64) -> T8_DemandActions {
    let mut _3: *mut u8;
    let mut _4: T8_DemandActions;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: bool;
    let mut _12: *mut u8;
    let mut _13: *mut u8;
    let mut _14: *mut u8;
    let mut _15: bool;
    let mut _16: bool;
    let mut _17: *mut u8;
    let mut _18: *mut u8;
    let mut _19: *mut u8;
    let mut _20: bool;
    let mut _21: bool;
    let mut _22: bool;
    let mut _23: bool;
    let mut _24: bool;
    let mut _25: bool;
    let mut _26: bool;
    let mut _27: bool;
    let mut _28: bool;
    let mut _29: bool;
    let mut _30: bool;
    let mut _31: bool;
    let mut _32: bool;
    let mut _33: bool;
    let mut _34: bool;
    let mut _35: *mut u8;
    let mut _36: *mut u8;
    let mut _37: *mut u8;
    let mut _38: bool;
    {
        let mut storage = core::mem::MaybeUninit::<T5_Demand>::uninit();
        _3 = (&raw mut storage).cast::<u8>();
        _3.cast::<T5_Demand>().write(_0);
        'b0: {
            'b1: {
                'b2: {
                    'b3: {
                        _8 = _3.wrapping_add(18).cast::<bool>().read();
                        if _8 {
                        } else {
                            break 'b3;
                        }
                        break 'b2;
                    }
                    _9 = _3.wrapping_add(19).cast::<bool>().read();
                    if _9 {
                    } else {
                        break 'b1;
                    }
                }
                _5 = true;
                break 'b0;
            }
            _5 = false;
        }
        'b4: {
            'b5: {
                _12 = _3.wrapping_add(20);
                _14 = S2_promoted_0.get();
                _13 = _14;
                _10 = f63_eq(_12, _13);
                if _10 {
                } else {
                    break 'b5;
                }
                'b6: {
                    'b7: {
                        if _5 {
                        } else {
                            break 'b7;
                        }
                        break 'b6;
                    }
                    _11 = _1 > 0u64;
                    if _11 {
                    } else {
                        break 'b5;
                    }
                }
                _6 = true;
                break 'b4;
            }
            _6 = false;
        }
        'b8: {
            'b9: {
                _17 = _3.wrapping_add(20);
                _19 = S3_promoted_1.get();
                _18 = _19;
                _15 = f63_eq(_17, _18);
                if _15 {
                } else {
                    break 'b9;
                }
                _16 = _2 > 0u64;
                if _16 {
                } else {
                    break 'b9;
                }
                _7 = true;
                break 'b8;
            }
            _7 = false;
        }
        'b10: {
            'b11: {
                _33 = _3.wrapping_add(16).cast::<bool>().read();
                _21 = !_33;
                if _21 {
                } else {
                    break 'b11;
                }
                if _6 {
                } else {
                    break 'b11;
                }
                _20 = true;
                break 'b10;
            }
            _20 = false;
        }
        'b12: {
            'b13: {
                _23 = _3.wrapping_add(16).cast::<bool>().read();
                if _23 {
                } else {
                    break 'b13;
                }
                _24 = !_6;
                if _24 {
                } else {
                    break 'b13;
                }
                _22 = true;
                break 'b12;
            }
            _22 = false;
        }
        'b14: {
            'b15: {
                _34 = _3.wrapping_add(17).cast::<bool>().read();
                _26 = !_34;
                if _26 {
                } else {
                    break 'b15;
                }
                if _7 {
                } else {
                    break 'b15;
                }
                _25 = true;
                break 'b14;
            }
            _25 = false;
        }
        'b16: {
            'b17: {
                _28 = _3.wrapping_add(17).cast::<bool>().read();
                if _28 {
                } else {
                    break 'b17;
                }
                _29 = !_7;
                if _29 {
                } else {
                    break 'b17;
                }
                _27 = true;
                break 'b16;
            }
            _27 = false;
        }
        'b18: {
            'b19: {
                _35 = _3.wrapping_add(20);
                _37 = S4_promoted_2.get();
                _36 = _37;
                _31 = f63_eq(_35, _36);
                if _31 {
                } else {
                    break 'b19;
                }
                _38 = _3.wrapping_add(21).cast::<bool>().read();
                _32 = !_38;
                if _32 {
                } else {
                    break 'b19;
                }
                _30 = true;
                break 'b18;
            }
            _30 = false;
        }
        _4 = T8_DemandActions {
            f0: _20,
            f1: _22,
            f2: _25,
            f3: _27,
            f4: _30,
        };
        return _4;
    }
    rt::unreachable()
}

/// `ros_bridge::demand::loop_allowed`
pub unsafe fn f22_loop_allowed(mut _0: u64, mut _1: u64) -> bool {
    let mut _2: bool;
    _2 = _0 != _1;
    return _2;
}

/// `ros_bridge::qos::policy`
pub unsafe fn f23_policy(
    mut _0: T6_DemandOrigin,
    mut _1: T6_DemandOrigin,
    mut _2: T11_TopicClass,
    mut _3: u64,
    mut _4: u64,
) -> T12_TrackPolicy {
    let mut _5: *mut u8;
    let mut _6: *mut u8;
    let mut _7: *mut u8;
    let mut _8: T12_TrackPolicy;
    let mut _9: bool;
    let mut _10: *mut u8;
    let mut _11: *mut u8;
    let mut _12: *mut u8;
    let mut _13: T12_TrackPolicy;
    let mut _14: T13_TrackKind;
    let mut _15: bool;
    let mut _16: *mut u8;
    let mut _17: *mut u8;
    let mut _18: *mut u8;
    let mut _19: T12_TrackPolicy;
    let mut _20: T13_TrackKind;
    let mut _21: bool;
    let mut _22: bool;
    let mut _23: *mut u8;
    let mut _24: *mut u8;
    let mut _25: *mut u8;
    let mut _26: u8;
    let mut _27: bool;
    let mut _28: *mut u8;
    let mut _29: *mut u8;
    let mut _30: *mut u8;
    let mut _31: bool;
    let mut _32: *mut u8;
    let mut _33: *mut u8;
    let mut _34: *mut u8;
    let mut _35: T13_TrackKind;
    let mut _36: bool;
    let mut _37: *mut u8;
    let mut _38: *mut u8;
    let mut _39: *mut u8;
    let mut _40: T13_TrackKind;
    let mut _41: bool;
    let mut _42: *mut u8;
    let mut _43: *mut u8;
    let mut _44: *mut u8;
    let mut _45: T13_TrackKind;
    let mut _46: bool;
    let mut _47: *mut u8;
    let mut _48: *mut u8;
    let mut _49: *mut u8;
    let mut _50: T13_TrackKind;
    let mut _51: T13_TrackKind;
    let mut _52: bool;
    {
        let mut storage = core::mem::MaybeUninit::<T6_DemandOrigin>::uninit();
        _5 = (&raw mut storage).cast::<u8>();
        {
            let mut storage = core::mem::MaybeUninit::<T6_DemandOrigin>::uninit();
            _6 = (&raw mut storage).cast::<u8>();
            {
                let mut storage = core::mem::MaybeUninit::<T11_TopicClass>::uninit();
                _7 = (&raw mut storage).cast::<u8>();
                _5.cast::<T6_DemandOrigin>().write(_0);
                _6.cast::<T6_DemandOrigin>().write(_1);
                _7.cast::<T11_TopicClass>().write(_2);
                _10 = _7;
                _12 = S5_promoted_0.get();
                _11 = _12;
                _9 = f64_eq(_10, _11);
                if _9 {
                    _14 = T13_TrackKind::v3();
                    _13 = T12_TrackPolicy {
                        f0: true,
                        f1: _14,
                        f2: 127u8,
                        f3: 0u64,
                        f4: 0u64,
                        f5: _4,
                        f6: true,
                        f7: true,
                        f8: true,
                    };
                    return _13;
                }
                _16 = _7;
                _18 = S6_promoted_1.get();
                _17 = _18;
                _15 = f64_eq(_16, _17);
                if _15 {
                    _21 = _3 <= 1200u64;
                    if _21 {
                        _20 = T13_TrackKind::v0();
                    } else {
                        _20 = T13_TrackKind::v2();
                    }
                    _19 = T12_TrackPolicy {
                        f0: true,
                        f1: _20,
                        f2: 120u8,
                        f3: 0u64,
                        f4: 0u64,
                        f5: _4,
                        f6: false,
                        f7: false,
                        f8: false,
                    };
                    return _19;
                }
                _23 = _6;
                _25 = S7_promoted_2.get();
                _24 = _25;
                _22 = f63_eq(_23, _24);
                if _22 {
                    _28 = _7;
                    _30 = S8_promoted_3.get();
                    _29 = _30;
                    _27 = f64_eq(_28, _29);
                    if _27 {
                        _26 = 100u8;
                    } else {
                        _32 = _7;
                        _34 = S9_promoted_4.get();
                        _33 = _34;
                        _31 = f64_eq(_32, _33);
                        if _31 {
                            _26 = 20u8;
                        } else {
                            _26 = 60u8;
                        }
                    }
                    _35 = T13_TrackKind::v3();
                    _8 = T12_TrackPolicy {
                        f0: true,
                        f1: _35,
                        f2: _26,
                        f3: 0u64,
                        f4: 0u64,
                        f5: _4,
                        f6: true,
                        f7: true,
                        f8: true,
                    };
                } else {
                    _37 = _7;
                    _39 = S10_promoted_5.get();
                    _38 = _39;
                    _36 = f64_eq(_37, _38);
                    if _36 {
                        _40 = T13_TrackKind::v1();
                        _8 = T12_TrackPolicy {
                            f0: true,
                            f1: _40,
                            f2: 100u8,
                            f3: 0u64,
                            f4: 0u64,
                            f5: _4,
                            f6: true,
                            f7: true,
                            f8: false,
                        };
                    } else {
                        _42 = _7;
                        _44 = S11_promoted_6.get();
                        _43 = _44;
                        _41 = f64_eq(_42, _43);
                        if _41 {
                            _45 = T13_TrackKind::v2();
                            _8 = T12_TrackPolicy {
                                f0: true,
                                f1: _45,
                                f2: 20u8,
                                f3: 1000u64,
                                f4: 0u64,
                                f5: _4,
                                f6: false,
                                f7: false,
                                f8: false,
                            };
                        } else {
                            _47 = _5;
                            _49 = S12_promoted_7.get();
                            _48 = _49;
                            _46 = f63_eq(_47, _48);
                            if _46 {
                                _50 = T13_TrackKind::v1();
                                _8 = T12_TrackPolicy {
                                    f0: true,
                                    f1: _50,
                                    f2: 60u8,
                                    f3: 0u64,
                                    f4: 0u64,
                                    f5: _4,
                                    f6: false,
                                    f7: true,
                                    f8: false,
                                };
                            } else {
                                _52 = _3 <= 1200u64;
                                if _52 {
                                    _51 = T13_TrackKind::v0();
                                } else {
                                    _51 = T13_TrackKind::v2();
                                }
                                _8 = T12_TrackPolicy {
                                    f0: true,
                                    f1: _51,
                                    f2: 60u8,
                                    f3: 0u64,
                                    f4: 0u64,
                                    f5: _4,
                                    f6: false,
                                    f7: false,
                                    f8: false,
                                };
                            }
                        }
                    }
                }
                return _8;
            }
        }
    }
    rt::unreachable()
}

/// `ros_bridge::qos::policy_with_override`
pub unsafe fn f24_policy_with_override(
    mut _0: T12_TrackPolicy,
    mut _1: T14_PolicyOverride,
) -> T12_TrackPolicy {
    let mut _2: *mut u8;
    let mut _3: T12_TrackPolicy;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: T13_TrackKind;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: u8;
    let mut _11: u8;
    let mut _12: bool;
    let mut _13: u64;
    let mut _14: u64;
    let mut _15: bool;
    let mut _16: bool;
    let mut _17: T12_TrackPolicy;
    let mut _18: T13_TrackKind;
    let mut _19: u64;
    let mut _20: bool;
    let mut _21: u8;
    let mut _22: bool;
    let mut _23: bool;
    let mut _24: bool;
    let mut _25: bool;
    let mut _26: *mut u8;
    let mut _27: *mut u8;
    let mut _28: *mut u8;
    let mut _29: bool;
    let mut _30: bool;
    let mut _31: bool;
    let mut _32: bool;
    let mut _33: *mut u8;
    let mut _34: *mut u8;
    let mut _35: *mut u8;
    let mut _36: bool;
    let mut _37: bool;
    let mut _38: bool;
    let mut _39: *mut u8;
    let mut _40: *mut u8;
    let mut _41: *mut u8;
    let mut _42: T16_Option;
    let mut _43: u8;
    let mut _44: bool;
    let mut _45: T15_Option;
    let mut _46: u64;
    let mut _47: T15_Option;
    let mut _48: u64;
    let mut _49: T13_TrackKind;
    let mut _50: u64;
    let mut _51: bool;
    {
        let mut storage = core::mem::MaybeUninit::<T12_TrackPolicy>::uninit();
        _2 = (&raw mut storage).cast::<u8>();
        _2.cast::<T12_TrackPolicy>().write(_0);
        _16 = _1.f0;
        _15 = !_16;
        if _15 {
            _18 = T13_TrackKind::v2();
            _19 = _2.wrapping_add(16).cast::<u64>().read();
            _20 = _2.wrapping_add(27).cast::<bool>().read();
            _17 = T12_TrackPolicy {
                f0: false,
                f1: _18,
                f2: 0u8,
                f3: 0u64,
                f4: 0u64,
                f5: _19,
                f6: _20,
                f7: false,
                f8: false,
            };
            return _17;
        }
        _21 = _2.wrapping_add(24).read();
        _4 = _21 == 127u8;
        'b0: {
            'b1: {
                _22 = _1.f4;
                if _22 {
                } else {
                    break 'b1;
                }
                _26 = _2.wrapping_add(25);
                _28 = S13_promoted_0.get();
                _27 = _28;
                _25 = f67_eq(_26, _27);
                _23 = !_25;
                if _23 {
                } else {
                    break 'b1;
                }
                _24 = !_4;
                if _24 {
                } else {
                    break 'b1;
                }
                _5 = true;
                break 'b0;
            }
            _5 = false;
        }
        'b2: {
            'b3: {
                _29 = _1.f5;
                if _29 {
                } else {
                    break 'b3;
                }
                _33 = _2.wrapping_add(25);
                _35 = S14_promoted_1.get();
                _34 = _35;
                _32 = f67_eq(_33, _34);
                _30 = !_32;
                if _30 {
                } else {
                    break 'b3;
                }
                _31 = !_4;
                if _31 {
                } else {
                    break 'b3;
                }
                _6 = true;
                break 'b2;
            }
            _6 = false;
        }
        if _4 {
            _7 = T13_TrackKind::v3();
        } else {
            if _5 {
                _7 = T13_TrackKind::v0();
            } else {
                if _6 {
                    _7 = T13_TrackKind::v1();
                } else {
                    _7 = _2.wrapping_add(25).cast::<T13_TrackKind>().read();
                }
            }
        }
        if _4 {
            _8 = true;
        } else {
            if _5 {
                _8 = false;
            } else {
                'b4: {
                    'b5: {
                        'b6: {
                            'b7: {
                                _36 = _2.wrapping_add(28).cast::<bool>().read();
                                if _36 {
                                } else {
                                    break 'b7;
                                }
                                break 'b6;
                            }
                            if _6 {
                            } else {
                                break 'b5;
                            }
                        }
                        _8 = true;
                        break 'b4;
                    }
                    _8 = false;
                }
            }
        }
        if _4 {
            _9 = true;
        } else {
            if _5 {
                _9 = false;
            } else {
                'b8: {
                    'b9: {
                        _37 = _2.wrapping_add(29).cast::<bool>().read();
                        if _37 {
                        } else {
                            break 'b9;
                        }
                        _39 = _2.wrapping_add(25);
                        _41 = S15_promoted_2.get();
                        _40 = _41;
                        _38 = f67_eq(_39, _40);
                        if _38 {
                        } else {
                            break 'b9;
                        }
                        _9 = true;
                        break 'b8;
                    }
                    _9 = false;
                }
            }
        }
        _42 = _1.f3;
        _43 = _2.wrapping_add(24).read();
        _10 = f68_unwrap_or(_42, _43);
        if _4 {
            _11 = 127u8;
        } else {
            _44 = _10 > 126u8;
            if _44 {
                _11 = 126u8;
            } else {
                _11 = _10;
            }
        }
        _12 = _2.wrapping_add(27).cast::<bool>().read();
        'b10: {
            'b11: {
                'b12: {
                    'b13: {
                        if _4 {
                        } else {
                            break 'b13;
                        }
                        break 'b12;
                    }
                    if _12 {
                    } else {
                        break 'b11;
                    }
                }
                _13 = _2.cast::<u64>().read();
                break 'b10;
            }
            _45 = _1.f1;
            _46 = _2.cast::<u64>().read();
            _13 = f69_unwrap_or(_45, _46);
        }
        'b14: {
            'b15: {
                'b16: {
                    'b17: {
                        if _4 {
                        } else {
                            break 'b17;
                        }
                        break 'b16;
                    }
                    if _12 {
                    } else {
                        break 'b15;
                    }
                }
                _14 = _2.wrapping_add(8).cast::<u64>().read();
                break 'b14;
            }
            _47 = _1.f2;
            _48 = _2.wrapping_add(8).cast::<u64>().read();
            _14 = f69_unwrap_or(_47, _48);
        }
        _49 = _7;
        _50 = _2.wrapping_add(16).cast::<u64>().read();
        _51 = _2.wrapping_add(27).cast::<bool>().read();
        _3 = T12_TrackPolicy {
            f0: true,
            f1: _49,
            f2: _11,
            f3: _13,
            f4: _14,
            f5: _50,
            f6: _51,
            f7: _8,
            f8: _9,
        };
        return _3;
    }
    rt::unreachable()
}

/// `ros_bridge::qos::prefix_matches`
pub unsafe fn f25_prefix_matches(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> bool {
    let mut _2: *mut u8;
    let mut _3: *mut u8;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: bool;
    let mut _12: *mut u8;
    let mut _13: *mut u8;
    let mut _14: usize;
    let mut _15: T0_RefSlice;
    let mut _16: usize;
    let mut _17: usize;
    let mut _18: T0_RefSlice;
    let mut _19: u8;
    let mut _20: T0_RefSlice;
    let mut _21: T0_RefSlice;
    let mut _22: T0_RefSlice;
    let mut _23: T0_RefSlice;
    let mut _24: usize;
    let mut _25: usize;
    let mut _26: T0_RefSlice;
    let mut _27: T0_RefSlice;
    let mut _28: usize;
    let mut _29: T0_RefSlice;
    let mut _30: u8;
    let mut _31: *mut u8;
    let mut _33: usize;
    let mut _37: *mut u8;
    {
        let mut storage = core::mem::MaybeUninit::<T0_RefSlice>::uninit();
        _2 = (&raw mut storage).cast::<u8>();
        {
            let mut storage = core::mem::MaybeUninit::<T0_RefSlice>::uninit();
            _3 = (&raw mut storage).cast::<u8>();
            _2.cast::<T0_RefSlice>().write(_0);
            _3.cast::<T0_RefSlice>().write(_1);
            'b0: {
                'b1: {
                    'b2: {
                        'b3: {
                            'b4: {
                                'b5: {
                                    _12 = _2;
                                    _13 = _3;
                                    _5 = f70_eq(_12, _13);
                                    if _5 {
                                    } else {
                                        break 'b5;
                                    }
                                    break 'b4;
                                }
                                _15 = _3.cast::<T0_RefSlice>().read();
                                _14 = f45_len(_15);
                                _6 = _14 > 0usize;
                                if _6 {
                                } else {
                                    break 'b3;
                                }
                                _18 = _3.cast::<T0_RefSlice>().read();
                                _17 = f45_len(_18);
                                _16 = f71_saturating_sub(_17, 1usize);
                                _33 = _3
                                    .wrapping_add(const { rt::pick(4, 8) })
                                    .cast::<usize>()
                                    .read();
                                _31 = rt::non_null(_3.cast::<*mut u8>().read());
                                _33 = rt::Int::sub(_33, _16);
                                _33 = rt::Int::sub(_33, 1usize);
                                _37 = _31.wrapping_add(_16);
                                _19 = _37.read();
                                _7 = _19 == 47u8;
                                if _7 {
                                } else {
                                    break 'b3;
                                }
                                _20 = _2.cast::<T0_RefSlice>().read();
                                _33 = _3
                                    .wrapping_add(const { rt::pick(4, 8) })
                                    .cast::<usize>()
                                    .read();
                                _31 = rt::non_null(_3.cast::<*mut u8>().read());
                                _21 = T0_RefSlice {
                                    f0: rt::non_null_field(_31),
                                    f1: _33,
                                };
                                _8 = f72_starts_with(_20, _21);
                                if _8 {
                                } else {
                                    break 'b3;
                                }
                            }
                            break 'b2;
                        }
                        _22 = _2.cast::<T0_RefSlice>().read();
                        _33 = _3
                            .wrapping_add(const { rt::pick(4, 8) })
                            .cast::<usize>()
                            .read();
                        _31 = rt::non_null(_3.cast::<*mut u8>().read());
                        _23 = T0_RefSlice {
                            f0: rt::non_null_field(_31),
                            f1: _33,
                        };
                        _9 = f72_starts_with(_22, _23);
                        if _9 {
                        } else {
                            break 'b1;
                        }
                        _26 = _2.cast::<T0_RefSlice>().read();
                        _24 = f45_len(_26);
                        _27 = _3.cast::<T0_RefSlice>().read();
                        _25 = f45_len(_27);
                        _10 = _24 > _25;
                        if _10 {
                        } else {
                            break 'b1;
                        }
                        _29 = _3.cast::<T0_RefSlice>().read();
                        _28 = f45_len(_29);
                        _33 = _2
                            .wrapping_add(const { rt::pick(4, 8) })
                            .cast::<usize>()
                            .read();
                        _31 = rt::non_null(_2.cast::<*mut u8>().read());
                        _33 = rt::Int::sub(_33, _28);
                        _33 = rt::Int::sub(_33, 1usize);
                        _37 = _31.wrapping_add(_28);
                        _30 = _37.read();
                        _11 = _30 == 47u8;
                        if _11 {
                        } else {
                            break 'b1;
                        }
                    }
                    _4 = true;
                    break 'b0;
                }
                _4 = false;
            }
            return _4;
        }
    }
    rt::unreachable()
}

/// `ros_bridge::qos::topic_allowed`
pub unsafe fn f26_topic_allowed(
    mut _0: T0_RefSlice,
    mut _1: T0_RefSlice,
    mut _2: T0_RefSlice,
) -> bool {
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: usize;
    let mut _9: bool;
    let mut _10: T0_RefSlice;
    let mut _11: T0_RefSlice;
    let mut _12: usize;
    let mut _13: T0_RefSlice;
    let mut _14: T0_RefSlice;
    let mut _15: *mut u8;
    let mut _17: usize;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    _8 = f45_len(_2);
                    _4 = _8 == 0usize;
                    if _4 {
                    } else {
                        break 'b3;
                    }
                    break 'b2;
                }
                _17 = _0.f1;
                _15 = _0.f0;
                _10 = T0_RefSlice {
                    f0: rt::non_null_field(_15),
                    f1: _17,
                };
                _17 = _2.f1;
                _15 = _2.f0;
                _11 = T0_RefSlice {
                    f0: rt::non_null_field(_15),
                    f1: _17,
                };
                _9 = f25_prefix_matches(_10, _11);
                _5 = !_9;
                if _5 {
                } else {
                    break 'b1;
                }
            }
            'b4: {
                'b5: {
                    _12 = f45_len(_1);
                    _6 = _12 == 0usize;
                    if _6 {
                    } else {
                        break 'b5;
                    }
                    break 'b4;
                }
                _17 = _0.f1;
                _15 = _0.f0;
                _13 = T0_RefSlice {
                    f0: rt::non_null_field(_15),
                    f1: _17,
                };
                _17 = _1.f1;
                _15 = _1.f0;
                _14 = T0_RefSlice {
                    f0: rt::non_null_field(_15),
                    f1: _17,
                };
                _7 = f25_prefix_matches(_13, _14);
                if _7 {
                } else {
                    break 'b1;
                }
            }
            _3 = true;
            break 'b0;
        }
        _3 = false;
    }
    return _3;
}

/// `ros_bridge::qos::policy_for_topic`
pub unsafe fn f27_policy_for_topic(
    mut _0: T12_TrackPolicy,
    mut _1: T0_RefSlice,
    mut _2: T0_RefSlice,
    mut _3: T0_RefSlice,
    mut _4: T14_PolicyOverride,
) -> T12_TrackPolicy {
    let mut _5: T12_TrackPolicy;
    let mut _6: T12_TrackPolicy;
    let mut _7: T14_PolicyOverride;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: T0_RefSlice;
    let mut _12: T0_RefSlice;
    let mut _13: T0_RefSlice;
    let mut _14: T15_Option;
    let mut _15: T15_Option;
    let mut _16: T16_Option;
    let mut _17: bool;
    let mut _18: bool;
    let mut _19: *mut u8;
    let mut _21: usize;
    _6 = _0;
    'b0: {
        'b1: {
            _9 = _4.f0;
            if _9 {
            } else {
                break 'b1;
            }
            _21 = _1.f1;
            _19 = _1.f0;
            _11 = T0_RefSlice {
                f0: rt::non_null_field(_19),
                f1: _21,
            };
            _21 = _2.f1;
            _19 = _2.f0;
            _12 = T0_RefSlice {
                f0: rt::non_null_field(_19),
                f1: _21,
            };
            _21 = _3.f1;
            _19 = _3.f0;
            _13 = T0_RefSlice {
                f0: rt::non_null_field(_19),
                f1: _21,
            };
            _10 = f26_topic_allowed(_11, _12, _13);
            if _10 {
            } else {
                break 'b1;
            }
            _8 = true;
            break 'b0;
        }
        _8 = false;
    }
    _14 = _4.f1;
    _15 = _4.f2;
    _16 = _4.f3;
    _17 = _4.f4;
    _18 = _4.f5;
    _7 = T14_PolicyOverride {
        f0: _8,
        f1: _14,
        f2: _15,
        f3: _16,
        f4: _17,
        f5: _18,
    };
    _5 = f24_policy_with_override(_6, _7);
    return _5;
}

/// `ros_bridge::qos::snapshot_within_bounds`
pub unsafe fn f28_snapshot_within_bounds(
    mut _0: T17_SnapshotBounds,
    mut _1: u64,
    mut _2: u64,
    mut _3: u64,
) -> bool {
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: u64;
    let mut _9: u64;
    let mut _10: u64;
    'b0: {
        'b1: {
            _8 = _0.f0;
            _5 = _8 <= _1;
            if _5 {
            } else {
                break 'b1;
            }
            _9 = _0.f1;
            _6 = _9 <= _2;
            if _6 {
            } else {
                break 'b1;
            }
            _10 = _0.f2;
            _7 = _10 <= _3;
            if _7 {
            } else {
                break 'b1;
            }
            _4 = true;
            break 'b0;
        }
        _4 = false;
    }
    return _4;
}

/// `ros_bridge::qos::snapshot_add`
pub unsafe fn f29_snapshot_add(
    mut _0: T17_SnapshotBounds,
    mut _1: u64,
    mut _2: u64,
    mut _3: u64,
    mut _4: u64,
    mut _5: u64,
    mut _6: u64,
) -> T18_SnapshotResult {
    let mut _7: T18_SnapshotResult;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: bool;
    let mut _12: bool;
    let mut _13: bool;
    let mut _14: bool;
    let mut _15: u64;
    let mut _16: u64;
    let mut _17: u64;
    let mut _18: u64;
    let mut _19: u64;
    let mut _20: T17_SnapshotBounds;
    let mut _21: u64;
    let mut _22: u64;
    let mut _23: u64;
    let mut _24: u64;
    let mut _25: u64;
    let mut _26: u64;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    'b4: {
                        'b5: {
                            'b6: {
                                'b7: {
                                    'b8: {
                                        'b9: {
                                            'b10: {
                                                'b11: {
                                                    _15 = _0.f0;
                                                    _8 = _15 >= _4;
                                                    if _8 {
                                                    } else {
                                                        break 'b11;
                                                    }
                                                    break 'b10;
                                                }
                                                _9 = _3 != 0u64;
                                                if _9 {
                                                } else {
                                                    break 'b9;
                                                }
                                                _10 = _1 > _3;
                                                if _10 {
                                                } else {
                                                    break 'b9;
                                                }
                                            }
                                            break 'b8;
                                        }
                                        _11 = _1 > _5;
                                        if _11 {
                                        } else {
                                            break 'b7;
                                        }
                                    }
                                    break 'b6;
                                }
                                _12 = _2 > _6;
                                if _12 {
                                } else {
                                    break 'b5;
                                }
                            }
                            break 'b4;
                        }
                        _16 = _0.f1;
                        _17 = f59_saturating_sub(_5, _1);
                        _13 = _16 > _17;
                        if _13 {
                        } else {
                            break 'b3;
                        }
                    }
                    break 'b2;
                }
                _18 = _0.f2;
                _19 = f59_saturating_sub(_6, _2);
                _14 = _18 > _19;
                if _14 {
                } else {
                    break 'b1;
                }
            }
            _7 = T18_SnapshotResult { f0: _0, f1: false };
            break 'b0;
        }
        _24 = _0.f0;
        _21 = rt::Int::add(_24, 1u64);
        _25 = _0.f1;
        _22 = rt::Int::add(_25, _1);
        _26 = _0.f2;
        _23 = rt::Int::add(_26, _2);
        _20 = T17_SnapshotBounds {
            f0: _21,
            f1: _22,
            f2: _23,
        };
        _7 = T18_SnapshotResult { f0: _20, f1: true };
    }
    return _7;
}

/// `ros_bridge::qos::snapshot_remove`
pub unsafe fn f30_snapshot_remove(
    mut _0: T17_SnapshotBounds,
    mut _1: u64,
    mut _2: u64,
) -> T17_SnapshotBounds {
    let mut _3: T17_SnapshotBounds;
    let mut _4: u64;
    let mut _5: u64;
    let mut _6: u64;
    let mut _7: u64;
    let mut _8: u64;
    let mut _9: u64;
    _5 = _0.f0;
    _4 = f59_saturating_sub(_5, 1u64);
    _7 = _0.f1;
    _6 = f59_saturating_sub(_7, _1);
    _9 = _0.f2;
    _8 = f59_saturating_sub(_9, _2);
    _3 = T17_SnapshotBounds {
        f0: _4,
        f1: _6,
        f2: _8,
    };
    return _3;
}

/// `ros_bridge::qos::snapshot_replace`
pub unsafe fn f31_snapshot_replace(
    mut _0: T17_SnapshotBounds,
    mut _1: u64,
    mut _2: u64,
    mut _3: u64,
    mut _4: u64,
    mut _5: u64,
    mut _6: u64,
    mut _7: u64,
) -> T18_SnapshotResult {
    let mut _8: T18_SnapshotResult;
    let mut _9: T17_SnapshotBounds;
    let mut _10: u64;
    let mut _11: u64;
    let mut _12: u64;
    let mut _13: u64;
    let mut _14: u64;
    let mut _15: bool;
    let mut _16: bool;
    let mut _17: bool;
    let mut _18: bool;
    let mut _19: bool;
    let mut _20: bool;
    let mut _21: u64;
    let mut _22: u64;
    let mut _23: u64;
    let mut _24: u64;
    let mut _25: T17_SnapshotBounds;
    let mut _26: u64;
    let mut _27: u64;
    let mut _28: u64;
    let mut _29: u64;
    let mut _30: u64;
    _10 = _0.f0;
    _12 = _0.f1;
    _11 = f59_saturating_sub(_12, _1);
    _14 = _0.f2;
    _13 = f59_saturating_sub(_14, _2);
    _9 = T17_SnapshotBounds {
        f0: _10,
        f1: _11,
        f2: _13,
    };
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    'b4: {
                        'b5: {
                            'b6: {
                                'b7: {
                                    'b8: {
                                        'b9: {
                                            _15 = _5 != 0u64;
                                            if _15 {
                                            } else {
                                                break 'b9;
                                            }
                                            _16 = _3 > _5;
                                            if _16 {
                                            } else {
                                                break 'b9;
                                            }
                                            break 'b8;
                                        }
                                        _17 = _3 > _6;
                                        if _17 {
                                        } else {
                                            break 'b7;
                                        }
                                    }
                                    break 'b6;
                                }
                                _18 = _4 > _7;
                                if _18 {
                                } else {
                                    break 'b5;
                                }
                            }
                            break 'b4;
                        }
                        _21 = _9.f1;
                        _22 = f59_saturating_sub(_6, _3);
                        _19 = _21 > _22;
                        if _19 {
                        } else {
                            break 'b3;
                        }
                    }
                    break 'b2;
                }
                _23 = _9.f2;
                _24 = f59_saturating_sub(_7, _4);
                _20 = _23 > _24;
                if _20 {
                } else {
                    break 'b1;
                }
            }
            _8 = T18_SnapshotResult { f0: _0, f1: false };
            break 'b0;
        }
        _26 = _9.f0;
        _29 = _9.f1;
        _27 = rt::Int::add(_29, _3);
        _30 = _9.f2;
        _28 = rt::Int::add(_30, _4);
        _25 = T17_SnapshotBounds {
            f0: _26,
            f1: _27,
            f2: _28,
        };
        _8 = T18_SnapshotResult { f0: _25, f1: true };
    }
    return _8;
}

/// `ros_bridge::qos::snapshot_upsert`
pub unsafe fn f32_snapshot_upsert(
    mut _0: T17_SnapshotBounds,
    mut _1: u64,
    mut _2: u64,
    mut _3: u64,
    mut _4: u64,
    mut _5: u64,
    mut _6: u64,
    mut _7: u64,
    mut _8: u64,
    mut _9: u64,
    mut _10: u64,
) -> T18_SnapshotResult {
    let mut _11: T18_SnapshotResult;
    let mut _12: bool;
    _12 = _1 == _2;
    if _12 {
        _11 = f31_snapshot_replace(_0, _3, _4, _5, _6, _7, _9, _10);
    } else {
        _11 = f29_snapshot_add(_0, _5, _6, _7, _8, _9, _10);
    }
    return _11;
}

/// `ros_bridge::qos::writer_update`
pub unsafe fn f33_writer_update(
    mut _0: T17_SnapshotBounds,
    mut _1: T19_WriterSlot,
    mut _2: u64,
    mut _3: u64,
    mut _4: u64,
    mut _5: u64,
    mut _6: u64,
    mut _7: u64,
    mut _8: u64,
) -> T18_SnapshotResult {
    let mut _9: T18_SnapshotResult;
    let mut _10: bool;
    let mut _11: bool;
    let mut _12: u64;
    let mut _13: T17_SnapshotBounds;
    let mut _14: u64;
    let mut _15: u64;
    'b0: {
        'b1: {
            _10 = _1.f3;
            if _10 {
            } else {
                break 'b1;
            }
            _12 = _1.f0;
            _11 = _12 == _2;
            if _11 {
            } else {
                break 'b1;
            }
            _13 = _0;
            _14 = _1.f1;
            _15 = _1.f2;
            _9 = f31_snapshot_replace(_13, _14, _15, _3, _4, _5, _7, _8);
            break 'b0;
        }
        _9 = f29_snapshot_add(_0, _3, _4, _5, _6, _7, _8);
    }
    return _9;
}

/// `ros_bridge::lease::empty_lease`
pub unsafe fn f34_empty_lease(mut _0: u64) -> T20_Lease {
    let mut _1: T20_Lease;
    _1 = T20_Lease {
        f0: 0u64,
        f1: 0u64,
        f2: 0u8,
        f3: 0u8,
        f4: false,
        f5: 0u8,
        f6: 0u64,
        f7: _0,
        f8: 0u64,
        f9: 0u8,
    };
    return _1;
}

/// `ros_bridge::lease::max_rank`
pub unsafe fn f35_max_rank(mut _0: u8, mut _1: u8) -> u8 {
    let mut _2: u8;
    let mut _3: bool;
    _3 = _0 > _1;
    if _3 {
        _2 = _0;
    } else {
        _2 = _1;
    }
    return _2;
}

/// `ros_bridge::lease::clamp_rank`
pub unsafe fn f36_clamp_rank(mut _0: u8, mut _1: u8) -> u8 {
    let mut _2: u8;
    let mut _3: bool;
    _3 = _0 < _1;
    if _3 {
        _2 = _0;
    } else {
        _2 = _1;
    }
    return _2;
}

/// `ros_bridge::lease::claim`
pub unsafe fn f37_claim(
    mut _0: T20_Lease,
    mut _1: u64,
    mut _2: u8,
    mut _3: u8,
    mut _4: T15_Option,
    mut _5: u64,
) -> T21_LeaseResult {
    let mut _6: T21_LeaseResult;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: u64;
    let mut _10: bool;
    let mut _11: u64;
    let mut _15: u32;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    _7 = _1 == 0u64;
                    if _7 {
                    } else {
                        break 'b3;
                    }
                    break 'b2;
                }
                _8 = _0.f4;
                if _8 {
                } else {
                    break 'b1;
                }
            }
            _6 = f73_rejected(_0);
            break 'b0;
        }
        _15 = rt::Enum::variant_of(&_4);
        match _15 as u32 {
            0 => {
                _6 = f74_claim_eligible(_0, _1, _2, _3, _5);
            }
            1 => {
                _9 = rt::field::<_, u64>(&_4, 1, const { rt::pick_layout(4, 8, 8) });
                _11 = _0.f0;
                _10 = _11 != _9;
                if _10 {
                    _6 = f73_rejected(_0);
                } else {
                    _6 = f74_claim_eligible(_0, _1, _2, _3, _5);
                }
            }
            _ => {
                rt::unreachable();
            }
        }
    }
    return _6;
}

/// `ros_bridge::lease::heartbeat`
pub unsafe fn f38_heartbeat(mut _0: T20_Lease, mut _1: u64, mut _2: u64) -> T21_LeaseResult {
    let mut _3: T21_LeaseResult;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: u64;
    let mut _9: u64;
    let mut _10: u64;
    let mut _11: u64;
    let mut _12: u64;
    let mut _13: T20_Lease;
    let mut _14: T22_LeaseEvent;
    let mut _15: u64;
    let mut _16: u64;
    let mut _17: u8;
    let mut _18: u8;
    let mut _19: bool;
    let mut _20: u8;
    let mut _21: u64;
    let mut _22: u64;
    let mut _23: u8;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    'b4: {
                        'b5: {
                            'b6: {
                                'b7: {
                                    _8 = _0.f1;
                                    _4 = _8 == 0u64;
                                    if _4 {
                                    } else {
                                        break 'b7;
                                    }
                                    break 'b6;
                                }
                                _9 = _0.f1;
                                _5 = _9 != _1;
                                if _5 {
                                } else {
                                    break 'b5;
                                }
                            }
                            break 'b4;
                        }
                        _6 = _0.f4;
                        if _6 {
                        } else {
                            break 'b3;
                        }
                    }
                    break 'b2;
                }
                _11 = _0.f8;
                _10 = f59_saturating_sub(_2, _11);
                _12 = _0.f7;
                _7 = _10 > _12;
                if _7 {
                } else {
                    break 'b1;
                }
            }
            _3 = f73_rejected(_0);
            break 'b0;
        }
        _15 = _0.f0;
        _16 = _0.f1;
        _17 = _0.f2;
        _18 = _0.f3;
        _19 = _0.f4;
        _20 = _0.f5;
        _21 = _0.f6;
        _22 = _0.f7;
        _23 = _0.f9;
        _13 = T20_Lease {
            f0: _15,
            f1: _16,
            f2: _17,
            f3: _18,
            f4: _19,
            f5: _20,
            f6: _21,
            f7: _22,
            f8: _2,
            f9: _23,
        };
        _14 = T22_LeaseEvent::v1();
        _3 = T21_LeaseResult {
            f0: _13,
            f1: _14,
            f2: false,
            f3: true,
        };
    }
    return _3;
}

/// `ros_bridge::lease::estop`
pub unsafe fn f39_estop(
    mut _0: T20_Lease,
    mut _1: u64,
    mut _2: u8,
    mut _3: u64,
) -> T21_LeaseResult {
    let mut _4: T21_LeaseResult;
    let mut _5: bool;
    let mut _6: u8;
    let mut _7: u8;
    let mut _8: u8;
    let mut _9: u8;
    let mut _10: u8;
    let mut _11: u8;
    let mut _12: u8;
    let mut _13: u8;
    let mut _14: u8;
    let mut _15: u8;
    let mut _16: u8;
    let mut _17: T20_Lease;
    let mut _18: T22_LeaseEvent;
    _5 = _1 == 0u64;
    if _5 {
        _4 = f73_rejected(_0);
    } else {
        _8 = _0.f5;
        _11 = _0.f2;
        _12 = _0.f3;
        _10 = f35_max_rank(_11, _12);
        _9 = f35_max_rank(_2, _10);
        _6 = f35_max_rank(_8, _9);
        _13 = _0.f9;
        _15 = _0.f2;
        _16 = _0.f3;
        _14 = f35_max_rank(_15, _16);
        _7 = f35_max_rank(_13, _14);
        _17 = _0;
        _18 = T22_LeaseEvent::v2();
        _4 = f75_transition(_17, 0u64, 0u8, 0u8, true, _6, _7, _3, _18, true);
    }
    return _4;
}

/// `ros_bridge::lease::clear_estop`
pub unsafe fn f40_clear_estop(
    mut _0: T20_Lease,
    mut _1: u64,
    mut _2: u8,
    mut _3: T15_Option,
    mut _4: u64,
) -> T21_LeaseResult {
    let mut _5: T21_LeaseResult;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: u8;
    let mut _11: T20_Lease;
    let mut _12: T22_LeaseEvent;
    let mut _13: u64;
    let mut _14: bool;
    let mut _15: u64;
    let mut _16: T20_Lease;
    let mut _17: T22_LeaseEvent;
    let mut _21: u32;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    'b4: {
                        'b5: {
                            _6 = _1 == 0u64;
                            if _6 {
                            } else {
                                break 'b5;
                            }
                            break 'b4;
                        }
                        _9 = _0.f4;
                        _7 = !_9;
                        if _7 {
                        } else {
                            break 'b3;
                        }
                    }
                    break 'b2;
                }
                _10 = _0.f5;
                _8 = _2 < _10;
                if _8 {
                } else {
                    break 'b1;
                }
            }
            _5 = f73_rejected(_0);
            break 'b0;
        }
        _21 = rt::Enum::variant_of(&_3);
        match _21 as u32 {
            0 => {
                _11 = _0;
                _12 = T22_LeaseEvent::v3();
                _5 = f75_transition(_11, 0u64, 0u8, 0u8, false, 0u8, 0u8, _4, _12, false);
            }
            1 => {
                _13 = rt::field::<_, u64>(&_3, 1, const { rt::pick_layout(4, 8, 8) });
                _15 = _0.f0;
                _14 = _15 != _13;
                if _14 {
                    _5 = f73_rejected(_0);
                } else {
                    _16 = _0;
                    _17 = T22_LeaseEvent::v3();
                    _5 = f75_transition(_16, 0u64, 0u8, 0u8, false, 0u8, 0u8, _4, _17, false);
                }
            }
            _ => {
                rt::unreachable();
            }
        }
    }
    return _5;
}

/// `ros_bridge::lease::release`
pub unsafe fn f41_release(mut _0: T20_Lease, mut _1: u64, mut _2: u64) -> T21_LeaseResult {
    let mut _3: T21_LeaseResult;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: u64;
    let mut _7: u64;
    let mut _8: bool;
    let mut _9: u64;
    let mut _10: u64;
    let mut _11: u64;
    let mut _12: u8;
    let mut _13: u8;
    let mut _14: u8;
    let mut _15: u8;
    let mut _16: u8;
    let mut _17: u8;
    let mut _18: u8;
    let mut _19: u8;
    let mut _20: u8;
    let mut _21: u8;
    let mut _22: T20_Lease;
    let mut _23: T22_LeaseEvent;
    let mut _24: T20_Lease;
    let mut _25: bool;
    let mut _26: u8;
    let mut _27: u8;
    let mut _28: u8;
    let mut _29: u8;
    let mut _30: u8;
    let mut _31: T22_LeaseEvent;
    let mut _32: u8;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    _6 = _0.f1;
                    _4 = _6 == 0u64;
                    if _4 {
                    } else {
                        break 'b3;
                    }
                    break 'b2;
                }
                _7 = _0.f1;
                _5 = _7 != _1;
                if _5 {
                } else {
                    break 'b1;
                }
            }
            _3 = f73_rejected(_0);
            break 'b0;
        }
        _10 = _0.f8;
        _9 = f59_saturating_sub(_2, _10);
        _11 = _0.f7;
        _8 = _9 > _11;
        if _8 {
            _14 = _0.f5;
            _16 = _0.f2;
            _17 = _0.f3;
            _15 = f35_max_rank(_16, _17);
            _12 = f35_max_rank(_14, _15);
            _18 = _0.f9;
            _20 = _0.f2;
            _21 = _0.f3;
            _19 = f35_max_rank(_20, _21);
            _13 = f35_max_rank(_18, _19);
            _22 = _0;
            _23 = T22_LeaseEvent::v6();
            _3 = f75_transition(_22, 0u64, 0u8, 0u8, true, _12, _13, _2, _23, true);
        } else {
            _24 = _0;
            _25 = _0.f4;
            _26 = _0.f5;
            _28 = _0.f9;
            _30 = _0.f2;
            _32 = _0.f3;
            _29 = f35_max_rank(_30, _32);
            _27 = f35_max_rank(_28, _29);
            _31 = T22_LeaseEvent::v4();
            _3 = f75_transition(_24, 0u64, 0u8, 0u8, _25, _26, _27, _2, _31, true);
        }
    }
    return _3;
}

/// `ros_bridge::lease::timeout`
pub unsafe fn f42_timeout(mut _0: T20_Lease, mut _1: u64) -> T21_LeaseResult {
    let mut _2: T21_LeaseResult;
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: u64;
    let mut _6: u64;
    let mut _7: u64;
    let mut _8: u64;
    let mut _9: u8;
    let mut _10: u8;
    let mut _11: u8;
    let mut _12: u8;
    let mut _13: u8;
    let mut _14: T20_Lease;
    let mut _15: u8;
    let mut _16: u8;
    let mut _17: u8;
    let mut _18: u8;
    let mut _19: T22_LeaseEvent;
    let mut _20: u8;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    _5 = _0.f1;
                    _3 = _5 == 0u64;
                    if _3 {
                    } else {
                        break 'b3;
                    }
                    break 'b2;
                }
                _7 = _0.f8;
                _6 = f59_saturating_sub(_1, _7);
                _8 = _0.f7;
                _4 = _6 <= _8;
                if _4 {
                } else {
                    break 'b1;
                }
            }
            _2 = f73_rejected(_0);
            break 'b0;
        }
        _10 = _0.f5;
        _12 = _0.f2;
        _13 = _0.f3;
        _11 = f35_max_rank(_12, _13);
        _9 = f35_max_rank(_10, _11);
        _14 = _0;
        _16 = _0.f9;
        _18 = _0.f2;
        _20 = _0.f3;
        _17 = f35_max_rank(_18, _20);
        _15 = f35_max_rank(_16, _17);
        _19 = T22_LeaseEvent::v6();
        _2 = f75_transition(_14, 0u64, 0u8, 0u8, true, _9, _15, _1, _19, true);
    }
    return _2;
}

/// `ros_bridge::lease::disconnect`
pub unsafe fn f43_disconnect(mut _0: T20_Lease, mut _1: u64, mut _2: u64) -> T21_LeaseResult {
    let mut _3: T21_LeaseResult;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: u64;
    let mut _7: u64;
    let mut _8: u8;
    let mut _9: u8;
    let mut _10: u8;
    let mut _11: u8;
    let mut _12: u8;
    let mut _13: T20_Lease;
    let mut _14: u8;
    let mut _15: u8;
    let mut _16: u8;
    let mut _17: u8;
    let mut _18: T22_LeaseEvent;
    let mut _19: u8;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    _6 = _0.f1;
                    _4 = _6 == 0u64;
                    if _4 {
                    } else {
                        break 'b3;
                    }
                    break 'b2;
                }
                _7 = _0.f1;
                _5 = _7 != _1;
                if _5 {
                } else {
                    break 'b1;
                }
            }
            _3 = f73_rejected(_0);
            break 'b0;
        }
        _9 = _0.f5;
        _11 = _0.f2;
        _12 = _0.f3;
        _10 = f35_max_rank(_11, _12);
        _8 = f35_max_rank(_9, _10);
        _13 = _0;
        _15 = _0.f9;
        _17 = _0.f2;
        _19 = _0.f3;
        _16 = f35_max_rank(_17, _19);
        _14 = f35_max_rank(_15, _16);
        _18 = T22_LeaseEvent::v7();
        _3 = f75_transition(_13, 0u64, 0u8, 0u8, true, _8, _14, _2, _18, true);
    }
    return _3;
}

/// `ros_bridge::lease::admit_cmd_at`
pub unsafe fn f44_admit_cmd_at(mut _0: T20_Lease, mut _1: u64, mut _2: u64, mut _3: u64) -> bool {
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: u64;
    let mut _11: u64;
    let mut _12: u64;
    let mut _13: bool;
    let mut _14: u64;
    let mut _15: u64;
    let mut _16: u64;
    'b0: {
        'b1: {
            _10 = _0.f1;
            _5 = _10 != 0u64;
            if _5 {
            } else {
                break 'b1;
            }
            _11 = _0.f1;
            _6 = _11 == _1;
            if _6 {
            } else {
                break 'b1;
            }
            _12 = _0.f0;
            _7 = _12 == _2;
            if _7 {
            } else {
                break 'b1;
            }
            _13 = _0.f4;
            _8 = !_13;
            if _8 {
            } else {
                break 'b1;
            }
            _15 = _0.f8;
            _14 = f59_saturating_sub(_3, _15);
            _16 = _0.f7;
            _9 = _14 <= _16;
            if _9 {
            } else {
                break 'b1;
            }
            _4 = true;
            break 'b0;
        }
        _4 = false;
    }
    return _4;
}

/// `core::slice::impl-RefSlice-a-T-3::len<u8>`
#[inline]
pub unsafe fn f45_len(mut _0: T0_RefSlice) -> usize {
    let mut _1: usize;
    _1 = _0.f1;
    return _1;
}

/// `ros_bridge::paths::result`
pub unsafe fn f46_result(
    mut _0: bool,
    mut _1: u64,
    mut _2: u64,
    mut _3: T2_PathError,
) -> T1_PathCheck {
    let mut _4: T1_PathCheck;
    _4 = T1_PathCheck {
        f0: _0,
        f1: _1,
        f2: _2,
        f3: _3,
    };
    return _4;
}

/// `core::num::unsigned::arithmetic::impl-u64::saturating_add`
#[inline]
pub unsafe fn f47_saturating_add(mut _0: u64, mut _1: u64) -> u64 {
    let mut _2: u64;
    _2 = _0.saturating_add(_1);
    return _2;
}

/// `ros_bridge::paths::scan`
pub unsafe fn f48_scan(
    mut _0: T0_RefSlice,
    mut _1: u64,
    mut _2: u64,
    mut _3: u64,
    mut _4: u64,
    mut _5: bool,
    mut _6: u64,
    mut _7: u64,
) -> T1_PathCheck {
    let mut _8: T1_PathCheck;
    let mut _9: bool;
    let mut _10: T1_PathCheck;
    let mut _11: T2_PathError;
    let mut _12: *mut u8;
    let mut _13: T23_Option;
    let mut _14: *mut u8;
    let mut _15: T0_RefSlice;
    let mut _16: u8;
    let mut _17: bool;
    let mut _18: T2_PathError;
    let mut _19: bool;
    let mut _20: bool;
    let mut _21: bool;
    let mut _22: T2_PathError;
    let mut _23: T0_RefSlice;
    let mut _24: u64;
    let mut _25: u64;
    let mut _26: u64;
    let mut _27: bool;
    let mut _28: u64;
    let mut _29: u64;
    let mut _30: bool;
    let mut _31: T2_PathError;
    let mut _32: bool;
    let mut _33: T0_RefSlice;
    let mut _34: u64;
    let mut _35: u64;
    let mut _36: bool;
    let mut _37: bool;
    let mut _38: T2_PathError;
    let mut _39: bool;
    let mut _40: bool;
    let mut _41: bool;
    let mut _42: bool;
    let mut _43: T2_PathError;
    let mut _44: bool;
    let mut _45: u64;
    let mut _46: T2_PathError;
    let mut _47: T0_RefSlice;
    let mut _48: u64;
    let mut _49: u64;
    let mut _50: u64;
    let mut _51: T0_RefSlice;
    let mut _52: u64;
    let mut _53: u64;
    let mut _54: u64;
    let mut _55: u64;
    let mut _56: bool;
    let mut _57: bool;
    let mut _58: bool;
    let mut _59: u64;
    let mut _60: *mut u8;
    let mut _62: usize;
    let mut _63: u32;
    _9 = _7 == 0u64;
    if _9 {
        _11 = T2_PathError::v3();
        _10 = f46_result(false, _1, _2, _11);
        return _10;
    }
    {
        let mut storage = core::mem::MaybeUninit::<T23_Option>::uninit();
        _12 = (&raw mut storage).cast::<u8>();
        _13 = f76_split_first(_0);
        _12.cast::<T23_Option>().write(_13);
        _63 = <T23_Option as rt::Enum>::variant(_12, true);
        match _63 as u32 {
            0 => {
                _8 = f77_finish(_1, _2, _3, _4, _5, _6);
            }
            1 => {
                _14 = rt::non_null(_12.cast::<*mut u8>().read());
                _15 = _12
                    .wrapping_add(const { rt::pick(4, 8) })
                    .cast::<T0_RefSlice>()
                    .read();
                _16 = _14.read();
                _17 = _16 < 32u8;
                if _17 {
                    _18 = T2_PathError::v6();
                    _8 = f46_result(false, _1, _2, _18);
                } else {
                    _19 = _6 != 0u64;
                    if _19 {
                        _21 = f78_is_hex(_16);
                        _20 = !_21;
                        if _20 {
                            _22 = T2_PathError::v5();
                            _8 = f46_result(false, _1, _2, _22);
                        } else {
                            _62 = _15.f1;
                            _60 = _15.f0;
                            _23 = T0_RefSlice {
                                f0: rt::non_null_field(_60),
                                f1: _62,
                            };
                            _24 = f47_saturating_add(_2, 1u64);
                            _27 = _6 == 1u64;
                            if _27 {
                                _26 = 1u64;
                            } else {
                                _26 = 0u64;
                            }
                            _25 = f47_saturating_add(_3, _26);
                            _28 = f59_saturating_sub(_6, 1u64);
                            _29 = f59_saturating_sub(_7, 1u64);
                            _8 = f48_scan(_23, _1, _24, _25, _4, _5, _28, _29);
                        }
                    } else {
                        _30 = _16 == 92u8;
                        if _30 {
                            _31 = T2_PathError::v5();
                            _8 = f46_result(false, _1, _2, _31);
                        } else {
                            _32 = _16 == 37u8;
                            if _32 {
                                _62 = _15.f1;
                                _60 = _15.f0;
                                _33 = T0_RefSlice {
                                    f0: rt::non_null_field(_60),
                                    f1: _62,
                                };
                                _34 = f47_saturating_add(_2, 1u64);
                                _35 = f59_saturating_sub(_7, 1u64);
                                _8 = f48_scan(_33, _1, _34, _3, _4, _5, 2u64, _35);
                            } else {
                                _36 = _16 == 47u8;
                                if _36 {
                                    _37 = _3 == 0u64;
                                    if _37 {
                                        _38 = T2_PathError::v1();
                                        _8 = f46_result(false, _1, _2, _38);
                                    } else {
                                        'b0: {
                                            'b1: {
                                                _39 = !_5;
                                                if _39 {
                                                } else {
                                                    break 'b1;
                                                }
                                                'b2: {
                                                    'b3: {
                                                        _40 = _3 == 1u64;
                                                        if _40 {
                                                        } else {
                                                            break 'b3;
                                                        }
                                                        break 'b2;
                                                    }
                                                    _41 = _3 == 2u64;
                                                    if _41 {
                                                    } else {
                                                        break 'b1;
                                                    }
                                                }
                                                _42 = _4 == _3;
                                                if _42 {
                                                } else {
                                                    break 'b1;
                                                }
                                                _43 = T2_PathError::v2();
                                                _8 = f46_result(false, _1, _2, _43);
                                                break 'b0;
                                            }
                                            _44 = _1 >= 32u64;
                                            if _44 {
                                                _45 = f47_saturating_add(_1, 1u64);
                                                _46 = T2_PathError::v4();
                                                _8 = f46_result(false, _45, _2, _46);
                                            } else {
                                                _62 = _15.f1;
                                                _60 = _15.f0;
                                                _47 = T0_RefSlice {
                                                    f0: rt::non_null_field(_60),
                                                    f1: _62,
                                                };
                                                _48 = f47_saturating_add(_1, 1u64);
                                                _49 = f47_saturating_add(_2, 1u64);
                                                _50 = f59_saturating_sub(_7, 1u64);
                                                _8 = f48_scan(
                                                    _47, _48, _49, 0u64, 0u64, false, 0u64, _50,
                                                );
                                            }
                                        }
                                    }
                                } else {
                                    _62 = _15.f1;
                                    _60 = _15.f0;
                                    _51 = T0_RefSlice {
                                        f0: rt::non_null_field(_60),
                                        f1: _62,
                                    };
                                    _52 = f47_saturating_add(_2, 1u64);
                                    _53 = f47_saturating_add(_3, 1u64);
                                    _56 = _16 == 46u8;
                                    if _56 {
                                        _55 = 1u64;
                                    } else {
                                        _55 = 0u64;
                                    }
                                    _54 = f47_saturating_add(_4, _55);
                                    'b4: {
                                        'b5: {
                                            'b6: {
                                                'b7: {
                                                    if _5 {
                                                    } else {
                                                        break 'b7;
                                                    }
                                                    break 'b6;
                                                }
                                                _58 = _16 != 46u8;
                                                if _58 {
                                                } else {
                                                    break 'b5;
                                                }
                                            }
                                            _57 = true;
                                            break 'b4;
                                        }
                                        _57 = false;
                                    }
                                    _59 = f59_saturating_sub(_7, 1u64);
                                    _8 = f48_scan(_51, _1, _52, _53, _54, _57, 0u64, _59);
                                }
                            }
                        }
                    }
                }
            }
            _ => {
                rt::unreachable();
            }
        }
    }
    return _8;
}

/// `ros_bridge::paths::escaped_topic`
pub unsafe fn f49_escaped_topic(mut _0: T0_RefSlice, mut _1: u64, mut _2: u64) -> T1_PathCheck {
    let mut _3: T1_PathCheck;
    let mut _4: bool;
    let mut _5: T1_PathCheck;
    let mut _6: T2_PathError;
    let mut _7: *mut u8;
    let mut _8: T23_Option;
    let mut _9: bool;
    let mut _10: T2_PathError;
    let mut _11: bool;
    let mut _12: T2_PathError;
    let mut _13: T2_PathError;
    let mut _14: *mut u8;
    let mut _15: T0_RefSlice;
    let mut _16: u8;
    let mut _17: bool;
    let mut _18: T2_PathError;
    let mut _19: u64;
    let mut _20: u64;
    let mut _21: u8;
    let mut _22: bool;
    let mut _23: T2_PathError;
    let mut _24: T0_RefSlice;
    let mut _25: u64;
    let mut _26: *mut u8;
    let mut _28: usize;
    let mut _29: u32;
    _4 = _2 == 0u64;
    if _4 {
        _6 = T2_PathError::v3();
        _5 = f46_result(false, 1u64, _1, _6);
        return _5;
    }
    {
        let mut storage = core::mem::MaybeUninit::<T23_Option>::uninit();
        _7 = (&raw mut storage).cast::<u8>();
        _8 = f76_split_first(_0);
        _7.cast::<T23_Option>().write(_8);
        _29 = <T23_Option as rt::Enum>::variant(_7, true);
        match _29 as u32 {
            0 => {
                _9 = _1 == 0u64;
                if _9 {
                    _10 = T2_PathError::v0();
                    _3 = f46_result(false, 1u64, 0u64, _10);
                } else {
                    _11 = _1 > 4096u64;
                    if _11 {
                        _12 = T2_PathError::v3();
                        _3 = f46_result(false, 1u64, _1, _12);
                    } else {
                        _13 = T2_PathError::v0();
                        _3 = f46_result(true, 1u64, _1, _13);
                    }
                }
            }
            1 => {
                _14 = rt::non_null(_7.cast::<*mut u8>().read());
                _15 = _7
                    .wrapping_add(const { rt::pick(4, 8) })
                    .cast::<T0_RefSlice>()
                    .read();
                _16 = _14.read();
                _17 = _16 < 32u8;
                if _17 {
                    _18 = T2_PathError::v6();
                    _3 = f46_result(false, 1u64, _1, _18);
                } else {
                    _21 = f16_escaped_byte_len(_16);
                    _19 = _21 as u64;
                    _20 = f47_saturating_add(_1, _19);
                    _22 = _20 > 4096u64;
                    if _22 {
                        _23 = T2_PathError::v3();
                        _3 = f46_result(false, 1u64, _20, _23);
                    } else {
                        _28 = _15.f1;
                        _26 = _15.f0;
                        _24 = T0_RefSlice {
                            f0: rt::non_null_field(_26),
                            f1: _28,
                        };
                        _25 = f59_saturating_sub(_2, 1u64);
                        _3 = f49_escaped_topic(_24, _20, _25);
                    }
                }
            }
            _ => {
                rt::unreachable();
            }
        }
    }
    return _3;
}

/// `ros_bridge::paths::canonical_topic`
pub unsafe fn f50_canonical_topic(mut _0: T0_RefSlice, mut _1: u64, mut _2: u64) -> T1_PathCheck {
    let mut _3: T1_PathCheck;
    let mut _4: bool;
    let mut _5: T1_PathCheck;
    let mut _6: T2_PathError;
    let mut _7: *mut u8;
    let mut _8: T23_Option;
    let mut _9: bool;
    let mut _10: T2_PathError;
    let mut _11: T2_PathError;
    let mut _12: *mut u8;
    let mut _13: T0_RefSlice;
    let mut _14: u8;
    let mut _15: bool;
    let mut _16: *mut u8;
    let mut _17: T23_Option;
    let mut _18: T2_PathError;
    let mut _19: *mut u8;
    let mut _20: T0_RefSlice;
    let mut _21: *mut u8;
    let mut _22: T23_Option;
    let mut _23: T2_PathError;
    let mut _24: *mut u8;
    let mut _25: T0_RefSlice;
    let mut _26: T4_DecodedByte;
    let mut _27: u8;
    let mut _28: u8;
    let mut _29: bool;
    let mut _30: bool;
    let mut _31: bool;
    let mut _32: bool;
    let mut _33: u8;
    let mut _34: bool;
    let mut _35: u8;
    let mut _36: bool;
    let mut _37: T2_PathError;
    let mut _38: bool;
    let mut _39: u8;
    let mut _40: T2_PathError;
    let mut _41: bool;
    let mut _42: u8;
    let mut _43: T2_PathError;
    let mut _44: T0_RefSlice;
    let mut _45: u64;
    let mut _46: u64;
    let mut _47: bool;
    let mut _48: T0_RefSlice;
    let mut _49: u64;
    let mut _50: u64;
    let mut _51: bool;
    let mut _52: T2_PathError;
    let mut _53: T2_PathError;
    let mut _54: *mut u8;
    let mut _56: usize;
    let mut _57: u32;
    _4 = _2 == 0u64;
    if _4 {
        _6 = T2_PathError::v3();
        _5 = f46_result(false, 1u64, _1, _6);
        return _5;
    }
    {
        let mut storage = core::mem::MaybeUninit::<T23_Option>::uninit();
        _7 = (&raw mut storage).cast::<u8>();
        _8 = f76_split_first(_0);
        _7.cast::<T23_Option>().write(_8);
        _57 = <T23_Option as rt::Enum>::variant(_7, true);
        match _57 as u32 {
            0 => {
                _9 = _1 == 0u64;
                if _9 {
                    _10 = T2_PathError::v0();
                    _3 = f46_result(false, 1u64, 0u64, _10);
                } else {
                    _11 = T2_PathError::v0();
                    _3 = f46_result(true, 1u64, _1, _11);
                }
            }
            1 => {
                _12 = rt::non_null(_7.cast::<*mut u8>().read());
                _13 = _7
                    .wrapping_add(const { rt::pick(4, 8) })
                    .cast::<T0_RefSlice>()
                    .read();
                _14 = _12.read();
                _15 = _14 == 37u8;
                if _15 {
                    {
                        let mut storage = core::mem::MaybeUninit::<T23_Option>::uninit();
                        _16 = (&raw mut storage).cast::<u8>();
                        _17 = f76_split_first(_13);
                        _16.cast::<T23_Option>().write(_17);
                        _57 = <T23_Option as rt::Enum>::variant(_16, true);
                        match _57 as u32 {
                            0 => {
                                _18 = T2_PathError::v5();
                                _3 = f46_result(false, 1u64, _1, _18);
                            }
                            1 => {
                                _19 = rt::non_null(_16.cast::<*mut u8>().read());
                                _20 = _16
                                    .wrapping_add(const { rt::pick(4, 8) })
                                    .cast::<T0_RefSlice>()
                                    .read();
                                {
                                    let mut storage =
                                        core::mem::MaybeUninit::<T23_Option>::uninit();
                                    _21 = (&raw mut storage).cast::<u8>();
                                    _22 = f76_split_first(_20);
                                    _21.cast::<T23_Option>().write(_22);
                                    _57 = <T23_Option as rt::Enum>::variant(_21, true);
                                    match _57 as u32 {
                                        0 => {
                                            _23 = T2_PathError::v5();
                                            _3 = f46_result(false, 1u64, _1, _23);
                                        }
                                        1 => {
                                            _24 = rt::non_null(_21.cast::<*mut u8>().read());
                                            _25 = _21
                                                .wrapping_add(const { rt::pick(4, 8) })
                                                .cast::<T0_RefSlice>()
                                                .read();
                                            _27 = _19.read();
                                            _28 = _24.read();
                                            _26 = f18_decode_escape(37u8, _27, _28);
                                            'b0: {
                                                'b1: {
                                                    'b2: {
                                                        'b3: {
                                                            'b4: {
                                                                'b5: {
                                                                    _33 = _19.read();
                                                                    _32 = f79_is_upper_hex(_33);
                                                                    _29 = !_32;
                                                                    if _29 {
                                                                    } else {
                                                                        break 'b5;
                                                                    }
                                                                    break 'b4;
                                                                }
                                                                _35 = _24.read();
                                                                _34 = f79_is_upper_hex(_35);
                                                                _30 = !_34;
                                                                if _30 {
                                                                } else {
                                                                    break 'b3;
                                                                }
                                                            }
                                                            break 'b2;
                                                        }
                                                        _36 = _26.f0;
                                                        _31 = !_36;
                                                        if _31 {
                                                        } else {
                                                            break 'b1;
                                                        }
                                                    }
                                                    _37 = T2_PathError::v5();
                                                    _3 = f46_result(false, 1u64, _1, _37);
                                                    break 'b0;
                                                }
                                                _39 = _26.f1;
                                                _38 = _39 < 32u8;
                                                if _38 {
                                                    _40 = T2_PathError::v6();
                                                    _3 = f46_result(false, 1u64, _1, _40);
                                                } else {
                                                    _42 = _26.f1;
                                                    _41 = f56_is_safe_topic_byte(_42);
                                                    if _41 {
                                                        _43 = T2_PathError::v5();
                                                        _3 = f46_result(false, 1u64, _1, _43);
                                                    } else {
                                                        _56 = _25.f1;
                                                        _54 = _25.f0;
                                                        _44 = T0_RefSlice {
                                                            f0: rt::non_null_field(_54),
                                                            f1: _56,
                                                        };
                                                        _45 = f47_saturating_add(_1, 3u64);
                                                        _46 = f59_saturating_sub(_2, 3u64);
                                                        _3 = f50_canonical_topic(_44, _45, _46);
                                                    }
                                                }
                                            }
                                        }
                                        _ => {
                                            rt::unreachable();
                                        }
                                    }
                                }
                            }
                            _ => {
                                rt::unreachable();
                            }
                        }
                    }
                } else {
                    _47 = f56_is_safe_topic_byte(_14);
                    if _47 {
                        _56 = _13.f1;
                        _54 = _13.f0;
                        _48 = T0_RefSlice {
                            f0: rt::non_null_field(_54),
                            f1: _56,
                        };
                        _49 = f47_saturating_add(_1, 1u64);
                        _50 = f59_saturating_sub(_2, 1u64);
                        _3 = f50_canonical_topic(_48, _49, _50);
                    } else {
                        _51 = _14 < 32u8;
                        if _51 {
                            _52 = T2_PathError::v6();
                            _3 = f46_result(false, 1u64, _1, _52);
                        } else {
                            _53 = T2_PathError::v5();
                            _3 = f46_result(false, 1u64, _1, _53);
                        }
                    }
                }
            }
            _ => {
                rt::unreachable();
            }
        }
    }
    return _3;
}

/// `ros_bridge::paths::append`
pub unsafe fn f51_append(mut _0: T0_RefSlice, mut _1: u64, mut _2: u64) -> T1_PathCheck {
    let mut _3: T1_PathCheck;
    let mut _4: T1_PathCheck;
    let mut _5: T0_RefSlice;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: u64;
    let mut _10: u64;
    let mut _11: u64;
    let mut _12: u64;
    let mut _13: u64;
    let mut _14: T2_PathError;
    let mut _15: bool;
    let mut _16: u64;
    let mut _17: u64;
    let mut _18: u64;
    let mut _19: u64;
    let mut _20: u64;
    let mut _21: u64;
    let mut _22: T2_PathError;
    let mut _23: u64;
    let mut _24: u64;
    let mut _25: u64;
    let mut _26: u64;
    let mut _27: T2_PathError;
    let mut _28: *mut u8;
    let mut _30: usize;
    _30 = _0.f1;
    _28 = _0.f0;
    _5 = T0_RefSlice {
        f0: rt::non_null_field(_28),
        f1: _30,
    };
    _4 = f0_check_path(_5);
    _7 = _4.f0;
    _6 = !_7;
    if _6 {
        _3 = _4;
    } else {
        _10 = _4.f1;
        _9 = f47_saturating_add(_10, _2);
        _8 = _9 > 32u64;
        if _8 {
            _12 = _4.f1;
            _11 = f47_saturating_add(_12, _2);
            _13 = _4.f2;
            _14 = T2_PathError::v4();
            _3 = f46_result(false, _11, _13, _14);
        } else {
            _17 = _4.f2;
            _16 = f47_saturating_add(_17, _1);
            _15 = _16 > 4096u64;
            if _15 {
                _19 = _4.f1;
                _18 = f47_saturating_add(_19, _2);
                _21 = _4.f2;
                _20 = f47_saturating_add(_21, _1);
                _22 = T2_PathError::v3();
                _3 = f46_result(false, _18, _20, _22);
            } else {
                _24 = _4.f1;
                _23 = f47_saturating_add(_24, _2);
                _26 = _4.f2;
                _25 = f47_saturating_add(_26, _1);
                _27 = T2_PathError::v0();
                _3 = f46_result(true, _23, _25, _27);
            }
        }
    }
    return _3;
}

/// `ros_bridge::paths::decimal_digits`
pub unsafe fn f52_decimal_digits(mut _0: u64) -> u64 {
    let mut _1: u64;
    let mut _2: bool;
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: bool;
    let mut _12: bool;
    let mut _13: bool;
    let mut _14: bool;
    let mut _15: bool;
    let mut _16: bool;
    let mut _17: bool;
    let mut _18: bool;
    let mut _19: bool;
    _2 = _0 < 10u64;
    if _2 {
        _1 = 1u64;
    } else {
        _3 = _0 < 100u64;
        if _3 {
            _1 = 2u64;
        } else {
            _4 = _0 < 1000u64;
            if _4 {
                _1 = 3u64;
            } else {
                _5 = _0 < 10000u64;
                if _5 {
                    _1 = 4u64;
                } else {
                    _6 = _0 < 100000u64;
                    if _6 {
                        _1 = 5u64;
                    } else {
                        _7 = _0 < 1000000u64;
                        if _7 {
                            _1 = 6u64;
                        } else {
                            _8 = _0 < 10000000u64;
                            if _8 {
                                _1 = 7u64;
                            } else {
                                _9 = _0 < 100000000u64;
                                if _9 {
                                    _1 = 8u64;
                                } else {
                                    _10 = _0 < 1000000000u64;
                                    if _10 {
                                        _1 = 9u64;
                                    } else {
                                        _11 = _0 < 10000000000u64;
                                        if _11 {
                                            _1 = 10u64;
                                        } else {
                                            _12 = _0 < 100000000000u64;
                                            if _12 {
                                                _1 = 11u64;
                                            } else {
                                                _13 = _0 < 1000000000000u64;
                                                if _13 {
                                                    _1 = 12u64;
                                                } else {
                                                    _14 = _0 < 10000000000000u64;
                                                    if _14 {
                                                        _1 = 13u64;
                                                    } else {
                                                        _15 = _0 < 100000000000000u64;
                                                        if _15 {
                                                            _1 = 14u64;
                                                        } else {
                                                            _16 = _0 < 1000000000000000u64;
                                                            if _16 {
                                                                _1 = 15u64;
                                                            } else {
                                                                _17 = _0 < 10000000000000000u64;
                                                                if _17 {
                                                                    _1 = 16u64;
                                                                } else {
                                                                    _18 =
                                                                        _0 < 100000000000000000u64;
                                                                    if _18 {
                                                                        _1 = 17u64;
                                                                    } else {
                                                                        _19 = _0 < 1000000000000000000u64;
                                                                        if _19 {
                                                                            _1 = 18u64;
                                                                        } else {
                                                                            _1 = 19u64;
                                                                        }
                                                                    }
                                                                }
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    return _1;
}

/// `ros_bridge::paths::rank_prefix`
pub unsafe fn f53_rank_prefix(mut _0: T0_RefSlice, mut _1: u64) -> bool {
    let mut _2: bool;
    let mut _3: bool;
    let mut _4: *mut u8;
    let mut _5: T23_Option;
    let mut _6: *mut u8;
    let mut _7: T0_RefSlice;
    let mut _8: u8;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: bool;
    let mut _12: bool;
    let mut _13: bool;
    let mut _14: bool;
    let mut _15: u8;
    let mut _16: T0_RefSlice;
    let mut _17: u64;
    let mut _18: *mut u8;
    let mut _20: usize;
    let mut _21: u32;
    _3 = _1 >= 5u64;
    if _3 {
        _2 = true;
    } else {
        {
            let mut storage = core::mem::MaybeUninit::<T23_Option>::uninit();
            _4 = (&raw mut storage).cast::<u8>();
            _5 = f76_split_first(_0);
            _4.cast::<T23_Option>().write(_5);
            _21 = <T23_Option as rt::Enum>::variant(_4, true);
            match _21 as u32 {
                0 => {
                    _2 = false;
                }
                1 => {
                    _6 = rt::non_null(_4.cast::<*mut u8>().read());
                    _7 = _4
                        .wrapping_add(const { rt::pick(4, 8) })
                        .cast::<T0_RefSlice>()
                        .read();
                    _9 = _1 == 0u64;
                    if _9 {
                        _8 = 114u8;
                    } else {
                        _10 = _1 == 1u64;
                        if _10 {
                            _8 = 97u8;
                        } else {
                            _11 = _1 == 2u64;
                            if _11 {
                                _8 = 110u8;
                            } else {
                                _12 = _1 == 3u64;
                                if _12 {
                                    _8 = 107u8;
                                } else {
                                    _8 = 45u8;
                                }
                            }
                        }
                    }
                    'b0: {
                        'b1: {
                            _15 = _6.read();
                            _13 = _15 == _8;
                            if _13 {
                            } else {
                                break 'b1;
                            }
                            _20 = _7.f1;
                            _18 = _7.f0;
                            _16 = T0_RefSlice {
                                f0: rt::non_null_field(_18),
                                f1: _20,
                            };
                            _17 = f47_saturating_add(_1, 1u64);
                            _14 = f53_rank_prefix(_16, _17);
                            if _14 {
                            } else {
                                break 'b1;
                            }
                            _2 = true;
                            break 'b0;
                        }
                        _2 = false;
                    }
                }
                _ => {
                    rt::unreachable();
                }
            }
        }
    }
    return _2;
}

/// `ros_bridge::paths::skip`
pub unsafe fn f54_skip(mut _0: T0_RefSlice, mut _1: u64) -> T0_RefSlice {
    let mut _2: T0_RefSlice;
    let mut _3: T0_RefSlice;
    let mut _4: T0_RefSlice;
    let mut _5: bool;
    let mut _6: T0_RefSlice;
    let mut _7: T0_RefSlice;
    let mut _8: T0_RefSlice;
    let mut _9: *mut u8;
    let mut _10: T23_Option;
    let mut _11: *mut u8;
    let mut _12: *mut u8;
    let mut _13: *mut u8;
    let mut _14: T0_RefSlice;
    let mut _15: T0_RefSlice;
    let mut _16: T0_RefSlice;
    let mut _17: u64;
    let mut _18: *mut u8;
    let mut _20: usize;
    let mut _21: u32;
    _5 = _1 == 0u64;
    if _5 {
        _20 = _0.f1;
        _18 = _0.f0;
        _6 = T0_RefSlice {
            f0: rt::non_null_field(_18),
            f1: _20,
        };
        _20 = _6.f1;
        _18 = _6.f0;
        _4 = T0_RefSlice {
            f0: rt::non_null_field(_18),
            f1: _20,
        };
    } else {
        {
            let mut storage = core::mem::MaybeUninit::<T23_Option>::uninit();
            _9 = (&raw mut storage).cast::<u8>();
            _10 = f76_split_first(_0);
            _9.cast::<T23_Option>().write(_10);
            _21 = <T23_Option as rt::Enum>::variant(_9, true);
            match _21 as u32 {
                0 => {
                    _13 = S16_promoted_0.get();
                    _12 = _13;
                    _11 = _12;
                    _20 = 0usize;
                    _8 = T0_RefSlice {
                        f0: rt::non_null_field(_11),
                        f1: _20,
                    };
                }
                1 => {
                    _14 = _9
                        .wrapping_add(const { rt::pick(4, 8) })
                        .cast::<T0_RefSlice>()
                        .read();
                    _20 = _14.f1;
                    _18 = _14.f0;
                    _16 = T0_RefSlice {
                        f0: rt::non_null_field(_18),
                        f1: _20,
                    };
                    _17 = f59_saturating_sub(_1, 1u64);
                    _15 = f54_skip(_16, _17);
                    _20 = _15.f1;
                    _18 = _15.f0;
                    _8 = T0_RefSlice {
                        f0: rt::non_null_field(_18),
                        f1: _20,
                    };
                }
                _ => {
                    rt::unreachable();
                }
            }
            _20 = _8.f1;
            _18 = _8.f0;
            _7 = T0_RefSlice {
                f0: rt::non_null_field(_18),
                f1: _20,
            };
        }
        _20 = _7.f1;
        _18 = _7.f0;
        _4 = T0_RefSlice {
            f0: rt::non_null_field(_18),
            f1: _20,
        };
    }
    _20 = _4.f1;
    _18 = _4.f0;
    _3 = T0_RefSlice {
        f0: rt::non_null_field(_18),
        f1: _20,
    };
    _20 = _3.f1;
    _18 = _3.f0;
    _2 = T0_RefSlice {
        f0: rt::non_null_field(_18),
        f1: _20,
    };
    return _2;
}

/// `ros_bridge::paths::parse_rank`
pub unsafe fn f55_parse_rank(
    mut _0: T0_RefSlice,
    mut _1: u64,
    mut _2: u64,
    mut _3: bool,
    mut _4: u64,
) -> T3_CommandPath {
    let mut _5: T3_CommandPath;
    let mut _6: bool;
    let mut _7: T3_CommandPath;
    let mut _8: T2_PathError;
    let mut _9: *mut u8;
    let mut _10: T23_Option;
    let mut _11: T2_PathError;
    let mut _12: *mut u8;
    let mut _13: T0_RefSlice;
    let mut _14: u8;
    let mut _15: bool;
    let mut _16: bool;
    let mut _17: bool;
    let mut _18: usize;
    let mut _19: T2_PathError;
    let mut _20: bool;
    let mut _21: T2_PathError;
    let mut _22: bool;
    let mut _23: T2_PathError;
    let mut _24: T1_PathCheck;
    let mut _25: T0_RefSlice;
    let mut _26: bool;
    let mut _27: bool;
    let mut _28: T2_PathError;
    let mut _29: u8;
    let mut _30: u64;
    let mut _31: T2_PathError;
    let mut _32: bool;
    let mut _33: bool;
    let mut _34: T2_PathError;
    let mut _35: T0_RefSlice;
    let mut _36: u64;
    let mut _37: u64;
    let mut _38: u64;
    let mut _39: u8;
    let mut _40: u64;
    let mut _41: bool;
    let mut _42: bool;
    let mut _43: u64;
    let mut _44: *mut u8;
    let mut _46: usize;
    let mut _47: u32;
    _6 = _4 == 0u64;
    if _6 {
        _8 = T2_PathError::v3();
        _7 = T3_CommandPath {
            f0: false,
            f1: 0u8,
            f2: true,
            f3: 0u64,
            f4: _8,
        };
        return _7;
    }
    {
        let mut storage = core::mem::MaybeUninit::<T23_Option>::uninit();
        _9 = (&raw mut storage).cast::<u8>();
        _10 = f76_split_first(_0);
        _9.cast::<T23_Option>().write(_10);
        _47 = <T23_Option as rt::Enum>::variant(_9, true);
        match _47 as u32 {
            0 => {
                _11 = T2_PathError::v1();
                _5 = T3_CommandPath {
                    f0: false,
                    f1: 0u8,
                    f2: true,
                    f3: 0u64,
                    f4: _11,
                };
            }
            1 => {
                _12 = rt::non_null(_9.cast::<*mut u8>().read());
                _13 = _9
                    .wrapping_add(const { rt::pick(4, 8) })
                    .cast::<T0_RefSlice>()
                    .read();
                _14 = _12.read();
                _15 = _14 == 47u8;
                if _15 {
                    'b0: {
                        'b1: {
                            'b2: {
                                'b3: {
                                    _16 = _2 == 0u64;
                                    if _16 {
                                    } else {
                                        break 'b3;
                                    }
                                    break 'b2;
                                }
                                _18 = f45_len(_13);
                                _17 = _18 == 0usize;
                                if _17 {
                                } else {
                                    break 'b1;
                                }
                            }
                            _19 = T2_PathError::v1();
                            _5 = T3_CommandPath {
                                f0: false,
                                f1: 0u8,
                                f2: true,
                                f3: 0u64,
                                f4: _19,
                            };
                            break 'b0;
                        }
                        'b4: {
                            'b5: {
                                if _3 {
                                } else {
                                    break 'b5;
                                }
                                _20 = _2 > 1u64;
                                if _20 {
                                } else {
                                    break 'b5;
                                }
                                _21 = T2_PathError::v5();
                                _5 = T3_CommandPath {
                                    f0: false,
                                    f1: 0u8,
                                    f2: true,
                                    f3: 0u64,
                                    f4: _21,
                                };
                                break 'b4;
                            }
                            _22 = _1 > 255u64;
                            if _22 {
                                _23 = T2_PathError::v4();
                                _5 = T3_CommandPath {
                                    f0: false,
                                    f1: 0u8,
                                    f2: true,
                                    f3: 0u64,
                                    f4: _23,
                                };
                            } else {
                                _46 = _13.f1;
                                _44 = _13.f0;
                                _25 = T0_RefSlice {
                                    f0: rt::non_null_field(_44),
                                    f1: _46,
                                };
                                _24 = f4_unescape_topic(_25);
                                _27 = _24.f0;
                                _26 = !_27;
                                if _26 {
                                    _28 = _24.f3;
                                    _5 = T3_CommandPath {
                                        f0: false,
                                        f1: 0u8,
                                        f2: true,
                                        f3: 0u64,
                                        f4: _28,
                                    };
                                } else {
                                    _29 = rt::exact!(_1, u64, u8);
                                    _30 = _24.f2;
                                    _31 = T2_PathError::v0();
                                    _5 = T3_CommandPath {
                                        f0: true,
                                        f1: _29,
                                        f2: true,
                                        f3: _30,
                                        f4: _31,
                                    };
                                }
                            }
                        }
                    }
                } else {
                    'b6: {
                        'b7: {
                            'b8: {
                                'b9: {
                                    _32 = _14 < 48u8;
                                    if _32 {
                                    } else {
                                        break 'b9;
                                    }
                                    break 'b8;
                                }
                                _33 = _14 > 57u8;
                                if _33 {
                                } else {
                                    break 'b7;
                                }
                            }
                            _34 = T2_PathError::v5();
                            _5 = T3_CommandPath {
                                f0: false,
                                f1: 0u8,
                                f2: true,
                                f3: 0u64,
                                f4: _34,
                            };
                            break 'b6;
                        }
                        _46 = _13.f1;
                        _44 = _13.f0;
                        _35 = T0_RefSlice {
                            f0: rt::non_null_field(_44),
                            f1: _46,
                        };
                        _37 = f80_saturating_mul(_1, 10u64);
                        _39 = rt::Int::sub(_14, 48u8);
                        _38 = _39 as u64;
                        _36 = f47_saturating_add(_37, _38);
                        _40 = f47_saturating_add(_2, 1u64);
                        _42 = _2 == 0u64;
                        if _42 {
                            _41 = _14 == 48u8;
                        } else {
                            _41 = _3;
                        }
                        _43 = f59_saturating_sub(_4, 1u64);
                        _5 = f55_parse_rank(_35, _36, _40, _41, _43);
                    }
                }
            }
            _ => {
                rt::unreachable();
            }
        }
    }
    return _5;
}

/// `ros_bridge::paths::is_safe_topic_byte`
pub unsafe fn f56_is_safe_topic_byte(mut _0: u8) -> bool {
    let mut _1: bool;
    let mut _2: bool;
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    'b4: {
                        'b5: {
                            'b6: {
                                'b7: {
                                    'b8: {
                                        'b9: {
                                            'b10: {
                                                'b11: {
                                                    _2 = _0 >= 97u8;
                                                    if _2 {
                                                    } else {
                                                        break 'b11;
                                                    }
                                                    _3 = _0 <= 122u8;
                                                    if _3 {
                                                    } else {
                                                        break 'b11;
                                                    }
                                                    break 'b10;
                                                }
                                                _4 = _0 >= 65u8;
                                                if _4 {
                                                } else {
                                                    break 'b9;
                                                }
                                                _5 = _0 <= 90u8;
                                                if _5 {
                                                } else {
                                                    break 'b9;
                                                }
                                            }
                                            break 'b8;
                                        }
                                        _6 = _0 >= 48u8;
                                        if _6 {
                                        } else {
                                            break 'b7;
                                        }
                                        _7 = _0 <= 57u8;
                                        if _7 {
                                        } else {
                                            break 'b7;
                                        }
                                    }
                                    break 'b6;
                                }
                                _8 = _0 == 45u8;
                                if _8 {
                                } else {
                                    break 'b5;
                                }
                            }
                            break 'b4;
                        }
                        _9 = _0 == 95u8;
                        if _9 {
                        } else {
                            break 'b3;
                        }
                    }
                    break 'b2;
                }
                _10 = _0 == 126u8;
                if _10 {
                } else {
                    break 'b1;
                }
            }
            _1 = true;
            break 'b0;
        }
        _1 = false;
    }
    return _1;
}

/// `ros_bridge::paths::hex_digit`
pub unsafe fn f57_hex_digit(mut _0: u8) -> u8 {
    let mut _1: u8;
    let mut _2: bool;
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    _2 = _0 < 10u8;
    if _2 {
        _1 = rt::Int::add(48u8, _0);
    } else {
        _3 = _0 == 10u8;
        if _3 {
            _1 = 65u8;
        } else {
            _4 = _0 == 11u8;
            if _4 {
                _1 = 66u8;
            } else {
                _5 = _0 == 12u8;
                if _5 {
                    _1 = 67u8;
                } else {
                    _6 = _0 == 13u8;
                    if _6 {
                        _1 = 68u8;
                    } else {
                        _7 = _0 == 14u8;
                        if _7 {
                            _1 = 69u8;
                        } else {
                            _1 = 70u8;
                        }
                    }
                }
            }
        }
    }
    return _1;
}

/// `ros_bridge::paths::decode_hex`
pub unsafe fn f58_decode_hex(mut _0: u8) -> T4_DecodedByte {
    let mut _1: T4_DecodedByte;
    let mut _2: bool;
    let mut _3: bool;
    let mut _4: u8;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: u8;
    let mut _8: u8;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: u8;
    let mut _12: u8;
    'b0: {
        'b1: {
            _2 = _0 >= 48u8;
            if _2 {
            } else {
                break 'b1;
            }
            _3 = _0 <= 57u8;
            if _3 {
            } else {
                break 'b1;
            }
            _4 = rt::Int::sub(_0, 48u8);
            _1 = T4_DecodedByte { f0: true, f1: _4 };
            break 'b0;
        }
        'b2: {
            'b3: {
                _5 = _0 >= 97u8;
                if _5 {
                } else {
                    break 'b3;
                }
                _6 = _0 <= 102u8;
                if _6 {
                } else {
                    break 'b3;
                }
                _8 = rt::Int::sub(_0, 97u8);
                _7 = rt::Int::add(_8, 10u8);
                _1 = T4_DecodedByte { f0: true, f1: _7 };
                break 'b2;
            }
            'b4: {
                'b5: {
                    _9 = _0 >= 65u8;
                    if _9 {
                    } else {
                        break 'b5;
                    }
                    _10 = _0 <= 70u8;
                    if _10 {
                    } else {
                        break 'b5;
                    }
                    _12 = rt::Int::sub(_0, 65u8);
                    _11 = rt::Int::add(_12, 10u8);
                    _1 = T4_DecodedByte { f0: true, f1: _11 };
                    break 'b4;
                }
                _1 = T4_DecodedByte { f0: false, f1: 0u8 };
            }
        }
    }
    return _1;
}

/// `core::num::unsigned::arithmetic::impl-u64::saturating_sub`
#[inline]
pub unsafe fn f59_saturating_sub(mut _0: u64, mut _1: u64) -> u64 {
    let mut _2: u64;
    _2 = _0.saturating_sub(_1);
    return _2;
}

/// `ros_bridge::paths::path_literal_len`
pub unsafe fn f60_path_literal_len(mut _0: u8, mut _1: u8) -> u64 {
    let mut _2: u64;
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: u64;
    let mut _12: u64;
    _3 = _0 == 0u8;
    if _3 {
        _2 = 4u64;
    } else {
        _4 = _0 == 1u8;
        if _4 {
            _2 = 7u64;
        } else {
            'b0: {
                'b1: {
                    'b2: {
                        'b3: {
                            'b4: {
                                'b5: {
                                    _5 = _0 == 2u8;
                                    if _5 {
                                    } else {
                                        break 'b5;
                                    }
                                    break 'b4;
                                }
                                _6 = _0 == 3u8;
                                if _6 {
                                } else {
                                    break 'b3;
                                }
                            }
                            break 'b2;
                        }
                        _7 = _0 == 4u8;
                        if _7 {
                        } else {
                            break 'b1;
                        }
                    }
                    _2 = 10u64;
                    break 'b0;
                }
                _8 = _0 == 5u8;
                if _8 {
                    _2 = 5u64;
                } else {
                    _9 = _0 == 6u8;
                    if _9 {
                        _10 = _1 == 0u8;
                        if _10 {
                            _2 = 10u64;
                        } else {
                            _12 = _1 as u64;
                            _11 = f52_decimal_digits(_12);
                            _2 = f47_saturating_add(16u64, _11);
                        }
                    } else {
                        _2 = 0u64;
                    }
                }
            }
        }
    }
    return _2;
}

/// `ros_bridge::paths::path_literal_byte`
pub unsafe fn f61_path_literal_byte(mut _0: u8, mut _1: u8, mut _2: u64) -> u8 {
    let mut _3: u8;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: bool;
    let mut _12: bool;
    let mut _13: bool;
    let mut _14: bool;
    let mut _15: bool;
    let mut _16: bool;
    let mut _17: bool;
    let mut _18: bool;
    let mut _19: bool;
    let mut _20: bool;
    let mut _21: bool;
    let mut _22: bool;
    let mut _23: bool;
    let mut _24: bool;
    let mut _25: bool;
    let mut _26: bool;
    let mut _27: bool;
    let mut _28: bool;
    let mut _29: bool;
    let mut _30: bool;
    let mut _31: bool;
    let mut _32: bool;
    let mut _33: bool;
    let mut _34: bool;
    let mut _35: bool;
    let mut _36: bool;
    let mut _37: bool;
    let mut _38: bool;
    let mut _39: bool;
    let mut _40: bool;
    let mut _41: bool;
    let mut _42: bool;
    let mut _43: bool;
    let mut _44: bool;
    let mut _45: bool;
    let mut _46: bool;
    let mut _47: bool;
    let mut _48: bool;
    let mut _49: bool;
    let mut _50: bool;
    let mut _51: bool;
    let mut _52: bool;
    let mut _53: bool;
    let mut _54: u64;
    let mut _55: u64;
    let mut _56: bool;
    let mut _57: bool;
    let mut _58: bool;
    let mut _59: bool;
    let mut _60: bool;
    let mut _61: bool;
    let mut _62: bool;
    let mut _63: bool;
    let mut _64: bool;
    let mut _65: bool;
    let mut _66: bool;
    let mut _67: bool;
    let mut _68: bool;
    let mut _69: bool;
    let mut _70: bool;
    let mut _71: bool;
    let mut _72: u64;
    let mut _73: u64;
    let mut _74: bool;
    let mut _75: u64;
    _4 = _0 == 0u8;
    if _4 {
        _5 = _2 == 0u64;
        if _5 {
            _3 = 47u8;
        } else {
            _6 = _2 == 1u64;
            if _6 {
                _3 = 114u8;
            } else {
                _7 = _2 == 2u64;
                if _7 {
                    _3 = 111u8;
                } else {
                    _8 = _2 == 3u64;
                    if _8 {
                        _3 = 115u8;
                    } else {
                        _3 = 0u8;
                    }
                }
            }
        }
    } else {
        _9 = _0 == 1u8;
        if _9 {
            _10 = _2 == 0u64;
            if _10 {
                _3 = 47u8;
            } else {
                _11 = _2 == 1u64;
                if _11 {
                    _3 = 114u8;
                } else {
                    _12 = _2 == 2u64;
                    if _12 {
                        _3 = 111u8;
                    } else {
                        _13 = _2 == 3u64;
                        if _13 {
                            _3 = 115u8;
                        } else {
                            _14 = _2 == 4u64;
                            if _14 {
                                _3 = 47u8;
                            } else {
                                _15 = _2 == 5u64;
                                if _15 {
                                    _3 = 116u8;
                                } else {
                                    _16 = _2 == 6u64;
                                    if _16 {
                                        _3 = 47u8;
                                    } else {
                                        _3 = 0u8;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        } else {
            'b0: {
                'b1: {
                    'b2: {
                        'b3: {
                            'b4: {
                                'b5: {
                                    _17 = _0 == 2u8;
                                    if _17 {
                                    } else {
                                        break 'b5;
                                    }
                                    break 'b4;
                                }
                                _18 = _0 == 3u8;
                                if _18 {
                                } else {
                                    break 'b3;
                                }
                            }
                            break 'b2;
                        }
                        _19 = _0 == 4u8;
                        if _19 {
                        } else {
                            break 'b1;
                        }
                    }
                    _20 = _2 == 0u64;
                    if _20 {
                        _3 = 47u8;
                    } else {
                        _21 = _2 == 1u64;
                        if _21 {
                            _3 = 46u8;
                        } else {
                            _22 = _2 == 2u64;
                            if _22 {
                                _3 = 114u8;
                            } else {
                                _23 = _2 == 3u64;
                                if _23 {
                                    _3 = 111u8;
                                } else {
                                    _24 = _2 == 4u64;
                                    if _24 {
                                        _3 = 115u8;
                                    } else {
                                        _25 = _2 == 5u64;
                                        if _25 {
                                            _3 = 47u8;
                                        } else {
                                            _26 = _2 == 6u64;
                                            if _26 {
                                                _27 = _0 == 2u8;
                                                if _27 {
                                                    _3 = 115u8;
                                                } else {
                                                    _28 = _0 == 3u8;
                                                    if _28 {
                                                        _3 = 97u8;
                                                    } else {
                                                        _3 = 112u8;
                                                    }
                                                }
                                            } else {
                                                _29 = _2 == 7u64;
                                                if _29 {
                                                    _30 = _0 == 2u8;
                                                    if _30 {
                                                        _3 = 114u8;
                                                    } else {
                                                        _31 = _0 == 3u8;
                                                        if _31 {
                                                            _3 = 99u8;
                                                        } else {
                                                            _3 = 117u8;
                                                        }
                                                    }
                                                } else {
                                                    _32 = _2 == 8u64;
                                                    if _32 {
                                                        _33 = _0 == 2u8;
                                                        if _33 {
                                                            _3 = 118u8;
                                                        } else {
                                                            _34 = _0 == 3u8;
                                                            if _34 {
                                                                _3 = 116u8;
                                                            } else {
                                                                _3 = 98u8;
                                                            }
                                                        }
                                                    } else {
                                                        _35 = _2 == 9u64;
                                                        if _35 {
                                                            _3 = 47u8;
                                                        } else {
                                                            _3 = 0u8;
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    break 'b0;
                }
                _36 = _0 == 5u8;
                if _36 {
                    _37 = _2 == 0u64;
                    if _37 {
                        _3 = 47u8;
                    } else {
                        _38 = _2 == 1u64;
                        if _38 {
                            _3 = 99u8;
                        } else {
                            _39 = _2 == 2u64;
                            if _39 {
                                _3 = 97u8;
                            } else {
                                _40 = _2 == 3u64;
                                if _40 {
                                    _3 = 109u8;
                                } else {
                                    _41 = _2 == 4u64;
                                    if _41 {
                                        _3 = 47u8;
                                    } else {
                                        _3 = 0u8;
                                    }
                                }
                            }
                        }
                    }
                } else {
                    _42 = _0 == 6u8;
                    if _42 {
                        _43 = _1 == 0u8;
                        if _43 {
                            _44 = _2 == 0u64;
                            if _44 {
                                _3 = 47u8;
                            } else {
                                _45 = _2 == 1u64;
                                if _45 {
                                    _3 = 46u8;
                                } else {
                                    _46 = _2 == 2u64;
                                    if _46 {
                                        _3 = 114u8;
                                    } else {
                                        _47 = _2 == 3u64;
                                        if _47 {
                                            _3 = 111u8;
                                        } else {
                                            _48 = _2 == 4u64;
                                            if _48 {
                                                _3 = 115u8;
                                            } else {
                                                _49 = _2 == 5u64;
                                                if _49 {
                                                    _3 = 47u8;
                                                } else {
                                                    _50 = _2 == 6u64;
                                                    if _50 {
                                                        _3 = 99u8;
                                                    } else {
                                                        _51 = _2 == 7u64;
                                                        if _51 {
                                                            _3 = 109u8;
                                                        } else {
                                                            _52 = _2 == 8u64;
                                                            if _52 {
                                                                _3 = 100u8;
                                                            } else {
                                                                _53 = _2 == 9u64;
                                                                if _53 {
                                                                    _3 = 47u8;
                                                                } else {
                                                                    _3 = 0u8;
                                                                }
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        } else {
                            _55 = _1 as u64;
                            _54 = f52_decimal_digits(_55);
                            _56 = _2 < 15u64;
                            if _56 {
                                _57 = _2 == 0u64;
                                if _57 {
                                    _3 = 47u8;
                                } else {
                                    _58 = _2 == 1u64;
                                    if _58 {
                                        _3 = 46u8;
                                    } else {
                                        _59 = _2 == 2u64;
                                        if _59 {
                                            _3 = 114u8;
                                        } else {
                                            _60 = _2 == 3u64;
                                            if _60 {
                                                _3 = 111u8;
                                            } else {
                                                _61 = _2 == 4u64;
                                                if _61 {
                                                    _3 = 115u8;
                                                } else {
                                                    _62 = _2 == 5u64;
                                                    if _62 {
                                                        _3 = 47u8;
                                                    } else {
                                                        _63 = _2 == 6u64;
                                                        if _63 {
                                                            _3 = 99u8;
                                                        } else {
                                                            _64 = _2 == 7u64;
                                                            if _64 {
                                                                _3 = 109u8;
                                                            } else {
                                                                _65 = _2 == 8u64;
                                                                if _65 {
                                                                    _3 = 100u8;
                                                                } else {
                                                                    _66 = _2 == 9u64;
                                                                    if _66 {
                                                                        _3 = 47u8;
                                                                    } else {
                                                                        _67 = _2 == 10u64;
                                                                        if _67 {
                                                                            _3 = 114u8;
                                                                        } else {
                                                                            _68 = _2 == 11u64;
                                                                            if _68 {
                                                                                _3 = 97u8;
                                                                            } else {
                                                                                _69 = _2 == 12u64;
                                                                                if _69 {
                                                                                    _3 = 110u8;
                                                                                } else {
                                                                                    _70 =
                                                                                        _2 == 13u64;
                                                                                    if _70 {
                                                                                        _3 = 107u8;
                                                                                    } else {
                                                                                        _3 = 45u8;
                                                                                    }
                                                                                }
                                                                            }
                                                                        }
                                                                    }
                                                                }
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            } else {
                                _72 = f47_saturating_add(15u64, _54);
                                _71 = _2 < _72;
                                if _71 {
                                    _73 = f59_saturating_sub(_2, 15u64);
                                    _3 = f81_rank_digit(_1, _73);
                                } else {
                                    _75 = f47_saturating_add(15u64, _54);
                                    _74 = _2 == _75;
                                    if _74 {
                                        _3 = 47u8;
                                    } else {
                                        _3 = 0u8;
                                    }
                                }
                            }
                        }
                    } else {
                        _3 = 0u8;
                    }
                }
            }
        }
    }
    return _3;
}

/// `ros_bridge::paths::escaped_name_byte`
pub unsafe fn f62_escaped_name_byte(mut _0: T0_RefSlice, mut _1: u64, mut _2: u64) -> u8 {
    let mut _3: u8;
    let mut _4: bool;
    let mut _5: *mut u8;
    let mut _6: T23_Option;
    let mut _7: *mut u8;
    let mut _8: T0_RefSlice;
    let mut _9: u64;
    let mut _10: u8;
    let mut _11: u8;
    let mut _12: bool;
    let mut _13: u8;
    let mut _14: u8;
    let mut _15: T0_RefSlice;
    let mut _16: u64;
    let mut _17: u64;
    let mut _18: *mut u8;
    let mut _20: usize;
    let mut _21: u32;
    _4 = _2 == 0u64;
    if _4 {
        _3 = 0u8;
    } else {
        {
            let mut storage = core::mem::MaybeUninit::<T23_Option>::uninit();
            _5 = (&raw mut storage).cast::<u8>();
            _6 = f76_split_first(_0);
            _5.cast::<T23_Option>().write(_6);
            _21 = <T23_Option as rt::Enum>::variant(_5, true);
            match _21 as u32 {
                0 => {
                    _3 = 0u8;
                }
                1 => {
                    _7 = rt::non_null(_5.cast::<*mut u8>().read());
                    _8 = _5
                        .wrapping_add(const { rt::pick(4, 8) })
                        .cast::<T0_RefSlice>()
                        .read();
                    _11 = _7.read();
                    _10 = f16_escaped_byte_len(_11);
                    _9 = _10 as u64;
                    _12 = _1 < _9;
                    if _12 {
                        _13 = _7.read();
                        _14 = rt::exact!(_1, u64, u8);
                        _3 = f17_escape_byte_at(_13, _14);
                    } else {
                        _20 = _8.f1;
                        _18 = _8.f0;
                        _15 = T0_RefSlice {
                            f0: rt::non_null_field(_18),
                            f1: _20,
                        };
                        _16 = f59_saturating_sub(_1, _9);
                        _17 = f59_saturating_sub(_2, 1u64);
                        _3 = f62_escaped_name_byte(_15, _16, _17);
                    }
                }
                _ => {
                    rt::unreachable();
                }
            }
        }
    }
    return _3;
}

/// `ros_bridge::demand::demand_step::promoted-0`
pub static S0_promoted_0: rt::Static<T6_DemandOrigin> =
    rt::Static::new(unsafe { T6_DemandOrigin::v0() });

/// `ros_bridge::demand::DemandOrigin::impl-PartialEq::eq`
/// `ros_bridge::qos::Durability::impl-PartialEq::eq`
/// `ros_bridge::qos::Reliability::impl-PartialEq::eq`
#[inline]
pub unsafe fn f63_eq(mut _0: *mut u8, mut _1: *mut u8) -> bool {
    let mut _3: u32;
    let mut _4: u32;
    let mut _5: bool;
    _3 = <T6_DemandOrigin as rt::Enum>::variant(_0, true);
    _4 = <T6_DemandOrigin as rt::Enum>::variant(_1, true);
    _5 = _3 == _4;
    return _5;
}

/// `ros_bridge::demand::demand_step::promoted-1`
pub static S1_promoted_1: rt::Static<T6_DemandOrigin> =
    rt::Static::new(unsafe { T6_DemandOrigin::v1() });

/// `ros_bridge::demand::demand_actions::promoted-0`
pub static S2_promoted_0: rt::Static<T6_DemandOrigin> =
    rt::Static::new(unsafe { T6_DemandOrigin::v0() });

/// `ros_bridge::demand::demand_actions::promoted-1`
pub static S3_promoted_1: rt::Static<T6_DemandOrigin> =
    rt::Static::new(unsafe { T6_DemandOrigin::v1() });

/// `ros_bridge::demand::demand_actions::promoted-2`
pub static S4_promoted_2: rt::Static<T6_DemandOrigin> =
    rt::Static::new(unsafe { T6_DemandOrigin::v1() });

/// `ros_bridge::qos::policy::promoted-0`
pub static S5_promoted_0: rt::Static<T11_TopicClass> =
    rt::Static::new(unsafe { T11_TopicClass::v0() });

/// `ros_bridge::qos::TopicClass::impl-PartialEq::eq`
#[inline]
pub unsafe fn f64_eq(mut _0: *mut u8, mut _1: *mut u8) -> bool {
    let mut _3: u32;
    let mut _4: u32;
    let mut _5: bool;
    _3 = <T11_TopicClass as rt::Enum>::variant(_0, true);
    _4 = <T11_TopicClass as rt::Enum>::variant(_1, true);
    _5 = _3 == _4;
    return _5;
}

/// `ros_bridge::qos::policy::promoted-1`
pub static S6_promoted_1: rt::Static<T11_TopicClass> =
    rt::Static::new(unsafe { T11_TopicClass::v1() });

/// `ros_bridge::qos::policy::promoted-2`
pub static S7_promoted_2: rt::Static<T6_DemandOrigin> =
    rt::Static::new(unsafe { T6_DemandOrigin::v1() });

/// `ros_bridge::qos::policy::promoted-3`
pub static S8_promoted_3: rt::Static<T11_TopicClass> =
    rt::Static::new(unsafe { T11_TopicClass::v2() });

/// `ros_bridge::qos::policy::promoted-4`
pub static S9_promoted_4: rt::Static<T11_TopicClass> =
    rt::Static::new(unsafe { T11_TopicClass::v4() });

/// `ros_bridge::qos::policy::promoted-5`
pub static S10_promoted_5: rt::Static<T11_TopicClass> =
    rt::Static::new(unsafe { T11_TopicClass::v2() });

/// `ros_bridge::qos::policy::promoted-6`
pub static S11_promoted_6: rt::Static<T11_TopicClass> =
    rt::Static::new(unsafe { T11_TopicClass::v4() });

/// `ros_bridge::qos::policy::promoted-7`
pub static S12_promoted_7: rt::Static<T6_DemandOrigin> =
    rt::Static::new(unsafe { T6_DemandOrigin::v1() });

/// `ros_bridge::qos::policy_with_override::promoted-0`
pub static S13_promoted_0: rt::Static<T13_TrackKind> =
    rt::Static::new(unsafe { T13_TrackKind::v3() });

/// `ros_bridge::qos::TrackKind::impl-PartialEq::eq`
#[inline]
pub unsafe fn f67_eq(mut _0: *mut u8, mut _1: *mut u8) -> bool {
    let mut _3: u32;
    let mut _4: u32;
    let mut _5: bool;
    _3 = <T13_TrackKind as rt::Enum>::variant(_0, true);
    _4 = <T13_TrackKind as rt::Enum>::variant(_1, true);
    _5 = _3 == _4;
    return _5;
}

/// `ros_bridge::qos::policy_with_override::promoted-1`
pub static S14_promoted_1: rt::Static<T13_TrackKind> =
    rt::Static::new(unsafe { T13_TrackKind::v3() });

/// `ros_bridge::qos::policy_with_override::promoted-2`
pub static S15_promoted_2: rt::Static<T13_TrackKind> =
    rt::Static::new(unsafe { T13_TrackKind::v3() });

/// `core::option::impl-Option-T-2::unwrap_or<u8, impl core::ops::impl-Drop-for-T<u8>>`
#[inline]
pub unsafe fn f68_unwrap_or(mut _0: T16_Option, mut _1: u8) -> u8 {
    let mut _2: *mut u8;
    let mut _3: u8;
    let mut _4: u8;
    let mut _5: ();
    let mut _6: bool;
    let mut _7: *mut u8;
    let mut _10: u32;
    let mut _11: ();
    {
        let mut storage = core::mem::MaybeUninit::<T16_Option>::uninit();
        _2 = (&raw mut storage).cast::<u8>();
        _6 = false;
        _2.cast::<T16_Option>().write(_0);
        _6 = true;
        _10 = <T16_Option as rt::Enum>::variant(_2, true);
        match _10 as u32 {
            1 => {
                _6 = false;
                _4 = _2.wrapping_add(1).read();
                _5 = f82_drop(_1);
                _3 = _4;
            }
            0 => {
                _3 = _1;
            }
            _ => {
                rt::unreachable();
            }
        }
        if _6 {
            _7 = _2;
            _11 = f83_drop(_7);
        }
        _6 = false;
        return _3;
    }
    rt::unreachable()
}

/// `core::option::impl-Option-T-2::unwrap_or<u64, impl core::ops::impl-Drop-for-T<u64>>`
#[inline]
pub unsafe fn f69_unwrap_or(mut _0: T15_Option, mut _1: u64) -> u64 {
    let mut _2: *mut u8;
    let mut _3: u64;
    let mut _4: u64;
    let mut _5: ();
    let mut _6: bool;
    let mut _7: *mut u8;
    let mut _10: u32;
    let mut _11: ();
    {
        let mut storage = core::mem::MaybeUninit::<T15_Option>::uninit();
        _2 = (&raw mut storage).cast::<u8>();
        _6 = false;
        _2.cast::<T15_Option>().write(_0);
        _6 = true;
        _10 = <T15_Option as rt::Enum>::variant(_2, true);
        match _10 as u32 {
            1 => {
                _6 = false;
                _4 = _2
                    .wrapping_add(const { rt::pick_layout(4, 8, 8) })
                    .cast::<u64>()
                    .read();
                _5 = f84_drop(_1);
                _3 = _4;
            }
            0 => {
                _3 = _1;
            }
            _ => {
                rt::unreachable();
            }
        }
        if _6 {
            _7 = _2;
            _11 = f85_drop(_7);
        }
        _6 = false;
        return _3;
    }
    rt::unreachable()
}

/// `core::cmp::impl-PartialEq-for-A-2::eq<u8, impl core::cmp::scalars::impl-PartialEq-for-u8>`
pub unsafe fn f70_eq(mut _0: *mut u8, mut _1: *mut u8) -> bool {
    let mut _2: bool;
    let mut _3: T0_RefSlice;
    let mut _4: T0_RefSlice;
    let mut _5: *mut u8;
    let mut _7: usize;
    _7 = _0
        .wrapping_add(const { rt::pick(4, 8) })
        .cast::<usize>()
        .read();
    _5 = rt::non_null(_0.cast::<*mut u8>().read());
    _3 = T0_RefSlice {
        f0: rt::non_null_field(_5),
        f1: _7,
    };
    _7 = _1
        .wrapping_add(const { rt::pick(4, 8) })
        .cast::<usize>()
        .read();
    _5 = rt::non_null(_1.cast::<*mut u8>().read());
    _4 = T0_RefSlice {
        f0: rt::non_null_field(_5),
        f1: _7,
    };
    _2 = f86_are_equal(_3, _4);
    return _2;
}

/// `core::num::unsigned::arithmetic::impl-usize::saturating_sub`
#[inline]
pub unsafe fn f71_saturating_sub(mut _0: usize, mut _1: usize) -> usize {
    let mut _2: usize;
    _2 = _0.saturating_sub(_1);
    return _2;
}

/// `core::slice::search::impl-RefSlice-a-T::starts_with<u8, impl core::cmp::scalars::impl-PartialEq-for-u8>`
pub unsafe fn f72_starts_with(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> bool {
    let mut _2: bool;
    let mut _3: usize;
    let mut _4: T0_RefSlice;
    let mut _5: bool;
    let mut _6: usize;
    let mut _7: T25_generated_5515cc7a453fbe40;
    let mut _8: T0_RefSlice;
    let mut _9: T0_RefSlice;
    let mut _10: *mut u8;
    let mut _12: usize;
    _3 = f45_len(_1);
    _6 = f45_len(_0);
    _5 = _6 < _3;
    if _5 {
        return false;
    }
    _7 = f87_split_at(_0, _3);
    _4 = _7.f0;
    _12 = _1.f1;
    _10 = _1.f0;
    _8 = T0_RefSlice {
        f0: rt::non_null_field(_10),
        f1: _12,
    };
    _12 = _4.f1;
    _10 = _4.f0;
    _9 = T0_RefSlice {
        f0: rt::non_null_field(_10),
        f1: _12,
    };
    _2 = f86_are_equal(_8, _9);
    return _2;
}

/// `ros_bridge::lease::rejected`
pub unsafe fn f73_rejected(mut _0: T20_Lease) -> T21_LeaseResult {
    let mut _1: T21_LeaseResult;
    let mut _2: T20_Lease;
    let mut _3: T22_LeaseEvent;
    _2 = _0;
    _3 = T22_LeaseEvent::v8();
    _1 = T21_LeaseResult {
        f0: _2,
        f1: _3,
        f2: false,
        f3: false,
    };
    return _1;
}

/// `ros_bridge::lease::claim_eligible`
pub unsafe fn f74_claim_eligible(
    mut _0: T20_Lease,
    mut _1: u64,
    mut _2: u8,
    mut _3: u8,
    mut _4: u64,
) -> T21_LeaseResult {
    let mut _5: T21_LeaseResult;
    let mut _6: u8;
    let mut _7: bool;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: u64;
    let mut _12: u64;
    let mut _13: u64;
    let mut _14: u64;
    let mut _15: u8;
    let mut _16: u8;
    let mut _17: u8;
    let mut _18: u8;
    let mut _19: u8;
    let mut _20: u8;
    let mut _21: u8;
    let mut _22: u8;
    let mut _23: u8;
    let mut _24: u8;
    let mut _25: T20_Lease;
    let mut _26: T22_LeaseEvent;
    let mut _27: bool;
    let mut _28: u64;
    let mut _29: bool;
    let mut _30: bool;
    let mut _31: u8;
    let mut _32: u8;
    let mut _33: T20_Lease;
    let mut _34: u8;
    let mut _35: u8;
    let mut _36: T22_LeaseEvent;
    let mut _37: bool;
    let mut _38: bool;
    let mut _39: u64;
    let mut _40: u8;
    let mut _41: bool;
    let mut _42: u64;
    let mut _43: T20_Lease;
    let mut _44: u8;
    let mut _45: u8;
    let mut _46: T22_LeaseEvent;
    let mut _47: bool;
    let mut _48: bool;
    let mut _49: u64;
    let mut _50: u64;
    _6 = f36_clamp_rank(_3, _2);
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    _7 = _1 == 0u64;
                    if _7 {
                    } else {
                        break 'b3;
                    }
                    break 'b2;
                }
                _8 = _0.f4;
                if _8 {
                } else {
                    break 'b1;
                }
            }
            _5 = f73_rejected(_0);
            break 'b0;
        }
        'b4: {
            'b5: {
                _11 = _0.f1;
                _9 = _11 != 0u64;
                if _9 {
                } else {
                    break 'b5;
                }
                _13 = _0.f8;
                _12 = f59_saturating_sub(_4, _13);
                _14 = _0.f7;
                _10 = _12 > _14;
                if _10 {
                } else {
                    break 'b5;
                }
                _17 = _0.f5;
                _19 = _0.f2;
                _20 = _0.f3;
                _18 = f35_max_rank(_19, _20);
                _15 = f35_max_rank(_17, _18);
                _21 = _0.f9;
                _23 = _0.f2;
                _24 = _0.f3;
                _22 = f35_max_rank(_23, _24);
                _16 = f35_max_rank(_21, _22);
                _25 = _0;
                _26 = T22_LeaseEvent::v6();
                _5 = f75_transition(_25, 0u64, 0u8, 0u8, true, _15, _16, _4, _26, true);
                break 'b4;
            }
            _28 = _0.f1;
            _27 = _28 == _1;
            if _27 {
                'b6: {
                    'b7: {
                        'b8: {
                            'b9: {
                                _31 = _0.f2;
                                _29 = _31 > _2;
                                if _29 {
                                } else {
                                    break 'b9;
                                }
                                break 'b8;
                            }
                            _32 = _0.f3;
                            _30 = _32 > _2;
                            if _30 {
                            } else {
                                break 'b7;
                            }
                        }
                        _5 = f73_rejected(_0);
                        break 'b6;
                    }
                    _33 = _0;
                    _34 = _0.f5;
                    _35 = _0.f9;
                    _36 = T22_LeaseEvent::v0();
                    _5 = f75_transition(_33, _1, _6, _2, false, _34, _35, _4, _36, true);
                }
            } else {
                'b10: {
                    'b11: {
                        _39 = _0.f1;
                        _37 = _39 != 0u64;
                        if _37 {
                        } else {
                            break 'b11;
                        }
                        _40 = _0.f2;
                        _38 = _40 >= _6;
                        if _38 {
                        } else {
                            break 'b11;
                        }
                        _5 = f73_rejected(_0);
                        break 'b10;
                    }
                    _42 = _0.f0;
                    _41 = _42 == 18446744073709551615u64;
                    if _41 {
                        _5 = f73_rejected(_0);
                    } else {
                        _43 = _0;
                        _44 = _0.f5;
                        _45 = _0.f9;
                        _49 = _0.f1;
                        _47 = _49 == 0u64;
                        if _47 {
                            _46 = T22_LeaseEvent::v0();
                        } else {
                            _46 = T22_LeaseEvent::v5();
                        }
                        _50 = _0.f1;
                        _48 = _50 != 0u64;
                        _5 = f75_transition(_43, _1, _6, _2, false, _44, _45, _4, _46, _48);
                    }
                }
            }
        }
    }
    return _5;
}

/// `ros_bridge::lease::transition`
pub unsafe fn f75_transition(
    mut _0: T20_Lease,
    mut _1: u64,
    mut _2: u8,
    mut _3: u8,
    mut _4: bool,
    mut _5: u8,
    mut _6: u8,
    mut _7: u64,
    mut _8: T22_LeaseEvent,
    mut _9: bool,
) -> T21_LeaseResult {
    let mut _10: T21_LeaseResult;
    let mut _11: bool;
    let mut _12: u64;
    let mut _13: T20_Lease;
    let mut _14: T22_LeaseEvent;
    let mut _15: T20_Lease;
    let mut _16: u64;
    let mut _17: u64;
    let mut _18: u64;
    _12 = _0.f0;
    _11 = _12 == 18446744073709551615u64;
    if _11 {
        _13 = _0;
        _14 = T22_LeaseEvent::v8();
        _10 = T21_LeaseResult {
            f0: _13,
            f1: _14,
            f2: false,
            f3: false,
        };
    } else {
        _17 = _0.f0;
        _16 = f47_saturating_add(_17, 1u64);
        _18 = _0.f7;
        _15 = T20_Lease {
            f0: _16,
            f1: _1,
            f2: _2,
            f3: _3,
            f4: _4,
            f5: _5,
            f6: _7,
            f7: _18,
            f8: _7,
            f9: _6,
        };
        _10 = T21_LeaseResult {
            f0: _15,
            f1: _8,
            f2: _9,
            f3: true,
        };
    }
    return _10;
}

/// `core::slice::ends::impl-RefSlice-a-T::split_first<u8>`
pub unsafe fn f76_split_first(mut _0: T0_RefSlice) -> T23_Option {
    let mut _1: T23_Option;
    let mut _2: bool;
    let mut _3: usize;
    let mut _4: T23_Option;
    let mut _5: T24_generated_5515cc7a453fbe40;
    let mut _6: *mut u8;
    let mut _7: usize;
    let mut _8: T0_RefSlice;
    let mut _9: *mut u8;
    let mut _10: T25_generated_5515cc7a453fbe40;
    let mut _11: *mut u8;
    let mut _13: usize;
    let mut _17: *mut u8;
    _3 = f45_len(_0);
    _2 = _3 == 0usize;
    if _2 {
        _4 = T23_Option::v0();
        return _4;
    }
    {
        let mut storage = core::mem::MaybeUninit::<T25_generated_5515cc7a453fbe40>::uninit();
        _9 = (&raw mut storage).cast::<u8>();
        _7 = 0usize;
        _13 = _0.f1;
        _11 = _0.f0;
        _13 = rt::Int::sub(_13, _7);
        _13 = rt::Int::sub(_13, 1usize);
        _17 = _11.wrapping_add(_7);
        _6 = _17;
        _10 = f87_split_at(_0, 1usize);
        _9.cast::<T25_generated_5515cc7a453fbe40>().write(_10);
        _13 = _9
            .wrapping_add(const { rt::pick(12, 24) })
            .cast::<usize>()
            .read();
        _11 = rt::non_null(
            _9.wrapping_add(const { rt::pick(8, 16) })
                .cast::<*mut u8>()
                .read(),
        );
        _8 = T0_RefSlice {
            f0: rt::non_null_field(_11),
            f1: _13,
        };
        _5 = T24_generated_5515cc7a453fbe40 {
            f0: rt::non_null_field(_6),
            f1: _8,
        };
        _1 = T23_Option::v1(_5);
    }
    return _1;
}

/// `ros_bridge::paths::finish`
pub unsafe fn f77_finish(
    mut _0: u64,
    mut _1: u64,
    mut _2: u64,
    mut _3: u64,
    mut _4: bool,
    mut _5: u64,
) -> T1_PathCheck {
    let mut _6: T1_PathCheck;
    let mut _7: bool;
    let mut _8: T2_PathError;
    let mut _9: bool;
    let mut _10: T2_PathError;
    let mut _11: bool;
    let mut _12: bool;
    let mut _13: bool;
    let mut _14: bool;
    let mut _15: T2_PathError;
    let mut _16: T2_PathError;
    _7 = _5 != 0u64;
    if _7 {
        _8 = T2_PathError::v5();
        _6 = f46_result(false, _0, _1, _8);
    } else {
        _9 = _2 == 0u64;
        if _9 {
            _10 = T2_PathError::v1();
            _6 = f46_result(false, _0, _1, _10);
        } else {
            'b0: {
                'b1: {
                    _11 = !_4;
                    if _11 {
                    } else {
                        break 'b1;
                    }
                    'b2: {
                        'b3: {
                            _12 = _2 == 1u64;
                            if _12 {
                            } else {
                                break 'b3;
                            }
                            break 'b2;
                        }
                        _13 = _2 == 2u64;
                        if _13 {
                        } else {
                            break 'b1;
                        }
                    }
                    _14 = _3 == _2;
                    if _14 {
                    } else {
                        break 'b1;
                    }
                    _15 = T2_PathError::v2();
                    _6 = f46_result(false, _0, _1, _15);
                    break 'b0;
                }
                _16 = T2_PathError::v0();
                _6 = f46_result(true, _0, _1, _16);
            }
        }
    }
    return _6;
}

/// `ros_bridge::paths::is_hex`
pub unsafe fn f78_is_hex(mut _0: u8) -> bool {
    let mut _1: bool;
    let mut _2: bool;
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: bool;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    'b4: {
                        'b5: {
                            _2 = _0 >= 48u8;
                            if _2 {
                            } else {
                                break 'b5;
                            }
                            _3 = _0 <= 57u8;
                            if _3 {
                            } else {
                                break 'b5;
                            }
                            break 'b4;
                        }
                        _4 = _0 >= 97u8;
                        if _4 {
                        } else {
                            break 'b3;
                        }
                        _5 = _0 <= 102u8;
                        if _5 {
                        } else {
                            break 'b3;
                        }
                    }
                    break 'b2;
                }
                _6 = _0 >= 65u8;
                if _6 {
                } else {
                    break 'b1;
                }
                _7 = _0 <= 70u8;
                if _7 {
                } else {
                    break 'b1;
                }
            }
            _1 = true;
            break 'b0;
        }
        _1 = false;
    }
    return _1;
}

/// `ros_bridge::paths::is_upper_hex`
pub unsafe fn f79_is_upper_hex(mut _0: u8) -> bool {
    let mut _1: bool;
    let mut _2: bool;
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: bool;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    _2 = _0 >= 48u8;
                    if _2 {
                    } else {
                        break 'b3;
                    }
                    _3 = _0 <= 57u8;
                    if _3 {
                    } else {
                        break 'b3;
                    }
                    break 'b2;
                }
                _4 = _0 >= 65u8;
                if _4 {
                } else {
                    break 'b1;
                }
                _5 = _0 <= 70u8;
                if _5 {
                } else {
                    break 'b1;
                }
            }
            _1 = true;
            break 'b0;
        }
        _1 = false;
    }
    return _1;
}

/// `ros_bridge::paths::skip::promoted-0`
pub static S16_promoted_0: rt::Static<[u8; 0]> = rt::Static::new(unsafe { [] });

/// `core::num::unsigned::arithmetic::impl-u64::saturating_mul`
#[inline]
pub unsafe fn f80_saturating_mul(mut _0: u64, mut _1: u64) -> u64 {
    let mut _2: u64;
    _2 = _0.saturating_mul(_1);
    return _2;
}

/// `ros_bridge::paths::rank_digit`
pub unsafe fn f81_rank_digit(mut _0: u8, mut _1: u64) -> u8 {
    let mut _2: u8;
    let mut _3: u64;
    let mut _4: u64;
    let mut _5: u64;
    let mut _6: u64;
    let mut _7: u64;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: u8;
    let mut _11: u64;
    let mut _12: u64;
    _3 = _0 as u64;
    _4 = f52_decimal_digits(_3);
    _7 = f47_saturating_add(_1, 1u64);
    _5 = f59_saturating_sub(_4, _7);
    _8 = _5 == 0u64;
    if _8 {
        _6 = 1u64;
    } else {
        _9 = _5 == 1u64;
        if _9 {
            _6 = 10u64;
        } else {
            _6 = 100u64;
        }
    }
    _12 = rt::Int::div(_3, _6);
    _11 = rt::Int::rem(_12, 10u64);
    _10 = rt::exact!(_11, u64, u8);
    _2 = rt::Int::add(48u8, _10);
    return _2;
}

/// `core::mem::drop<u8, impl core::ops::impl-Drop-for-T<u8>>`
#[inline]
pub unsafe fn f82_drop(mut _0: u8) -> () {
    let mut _1: *mut u8;
    let mut _2: *mut u8;
    let mut _6: ();
    {
        let mut storage = core::mem::MaybeUninit::<u8>::uninit();
        _1 = (&raw mut storage).cast::<u8>();
        _1.write(_0);
        _2 = _1;
        _6 = f88_drop(_2);
        return ();
    }
    rt::unreachable()
}

/// `core::option::Option::impl-Drop::drop<u8, impl core::ops::impl-Drop-for-T<u8>>`
#[inline]
pub unsafe fn f83_drop(mut _0: *mut u8) -> () {
    let mut _1: *mut u8;
    let mut _4: u32;
    let mut _5: ();
    _4 = <T16_Option as rt::Enum>::variant(_0, true);
    match _4 as u32 {
        0 => {
            return ();
        }
        1 => {
            _1 = _0.wrapping_add(1);
            _5 = f88_drop(_1);
            return ();
        }
        _ => {
            rt::unreachable();
        }
    }
    rt::unreachable()
}

/// `core::mem::drop<u64, impl core::ops::impl-Drop-for-T<u64>>`
#[inline]
pub unsafe fn f84_drop(mut _0: u64) -> () {
    let mut _1: *mut u8;
    let mut _2: *mut u8;
    let mut _6: ();
    {
        let mut storage = core::mem::MaybeUninit::<u64>::uninit();
        _1 = (&raw mut storage).cast::<u8>();
        _1.cast::<u64>().write(_0);
        _2 = _1;
        _6 = f88_drop(_2);
        return ();
    }
    rt::unreachable()
}

/// `core::option::Option::impl-Drop::drop<u64, impl core::ops::impl-Drop-for-T<u64>>`
#[inline]
pub unsafe fn f85_drop(mut _0: *mut u8) -> () {
    let mut _1: *mut u8;
    let mut _4: u32;
    let mut _5: ();
    _4 = <T15_Option as rt::Enum>::variant(_0, true);
    match _4 as u32 {
        0 => {
            return ();
        }
        1 => {
            _1 = _0.wrapping_add(const { rt::pick_layout(4, 8, 8) });
            _5 = f88_drop(_1);
            return ();
        }
        _ => {
            rt::unreachable();
        }
    }
    rt::unreachable()
}

/// `core::cmp::are_equal<u8, impl core::cmp::scalars::impl-PartialEq-for-u8>`
#[inline(always)]
pub unsafe fn f86_are_equal(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> bool {
    let mut _2: bool;
    let mut _3: usize;
    let mut _4: usize;
    let mut _5: T26_Result;
    let mut _6: T0_RefSlice;
    let mut _7: T0_RefSlice;
    let mut _8: bool;
    let mut _9: bool;
    let mut _10: bool;
    let mut _11: usize;
    let mut _12: bool;
    let mut _13: bool;
    let mut _14: bool;
    let mut _15: *mut u8;
    let mut _16: usize;
    let mut _17: *mut u8;
    let mut _18: usize;
    let mut _19: *mut u8;
    let mut _21: usize;
    let mut _22: u32;
    let mut _25: *mut u8;
    'b0: {
        'b1: {
            _21 = _0.f1;
            _19 = _0.f0;
            _6 = T0_RefSlice {
                f0: rt::non_null_field(_19),
                f1: _21,
            };
            _21 = _1.f1;
            _19 = _1.f0;
            _7 = T0_RefSlice {
                f0: rt::non_null_field(_19),
                f1: _21,
            };
            _5 = f90_eq_in_bulk(_6, _7);
            _22 = rt::Enum::variant_of(&_5);
            match _22 as u32 {
                0 => {}
                _ => {
                    break 'b1;
                }
            }
            _8 = rt::field::<_, bool>(&_5, 0, 1);
            _9 = _8;
            return _9;
        }
    }
    _3 = f45_len(_0);
    _11 = f45_len(_1);
    _10 = _3 != _11;
    if _10 {
        return false;
    }
    _4 = 0usize;
    'b2: {
        'l3: loop {
            _12 = _4 < _3;
            if _12 {
                _16 = _4;
                _21 = _0.f1;
                _19 = _0.f0;
                _21 = rt::Int::sub(_21, _16);
                _21 = rt::Int::sub(_21, 1usize);
                _25 = _19.wrapping_add(_16);
                _15 = _25;
                _18 = _4;
                _21 = _1.f1;
                _19 = _1.f0;
                _21 = rt::Int::sub(_21, _18);
                _21 = rt::Int::sub(_21, 1usize);
                _25 = _19.wrapping_add(_18);
                _17 = _25;
                _14 = f91_eq(_15, _17);
                _13 = !_14;
                if _13 {
                    return false;
                }
                _4 = rt::Int::add(_4, 1usize);
            } else {
                break 'b2;
            }
        }
    }
    _2 = true;
    return _2;
}

/// `core::slice::impl-RefSlice-a-T::split_at<u8>`
#[inline]
pub unsafe fn f87_split_at(mut _0: T0_RefSlice, mut _1: usize) -> T25_generated_5515cc7a453fbe40 {
    let mut _2: T25_generated_5515cc7a453fbe40;
    let mut _3: *mut u8;
    let mut _4: usize;
    let mut _5: *mut u8;
    let mut _6: T0_RefSlice;
    let mut _7: T0_RefSlice;
    let mut _8: T0_RefSlice;
    let mut _9: T0_RefSlice;
    let mut _10: *mut u8;
    let mut _11: usize;
    let mut _12: *mut u8;
    let mut _14: usize;
    _3 = _0.f0;
    _4 = _0.f1;
    _5 = f92_element(_3, _1);
    _7 = T0_RefSlice {
        f0: rt::non_null_field(_3),
        f1: _1,
    };
    _14 = _7.f1;
    _12 = _7.f0;
    _6 = T0_RefSlice {
        f0: rt::non_null_field(_12),
        f1: _14,
    };
    _10 = _5;
    _11 = rt::Int::sub(_4, _1);
    _9 = T0_RefSlice {
        f0: rt::non_null_field(_10),
        f1: _11,
    };
    _14 = _9.f1;
    _12 = _9.f0;
    _8 = T0_RefSlice {
        f0: rt::non_null_field(_12),
        f1: _14,
    };
    _2 = T25_generated_5515cc7a453fbe40 { f0: _6, f1: _8 };
    return _2;
}

/// `core::ops::impl-Drop-for-T::drop<u8>`
/// `core::ops::impl-Drop-for-T::drop<u64>`
#[inline]
pub unsafe fn f88_drop(mut _0: *mut u8) -> () {
    return ();
}

/// `core::cmp::scalars::impl-PartialEq-for-u8::eq_in_bulk`
#[inline(always)]
pub unsafe fn f90_eq_in_bulk(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> T26_Result {
    let mut _2: T26_Result;
    let mut _3: bool;
    let mut _4: T0_RefSlice;
    let mut _5: T0_RefSlice;
    let mut _6: T26_Result;
    let mut _7: T0_RefSlice;
    let mut _8: T0_RefSlice;
    let mut _9: bool;
    let mut _10: T0_RefSlice;
    let mut _11: T0_RefSlice;
    let mut _12: *mut u8;
    let mut _14: usize;
    _14 = _0.f1;
    _12 = _0.f0;
    _4 = T0_RefSlice {
        f0: rt::non_null_field(_12),
        f1: _14,
    };
    _14 = _1.f1;
    _12 = _1.f0;
    _5 = T0_RefSlice {
        f0: rt::non_null_field(_12),
        f1: _14,
    };
    _3 = f93_are_long(_4, _5);
    if _3 {
        _14 = _0.f1;
        _12 = _0.f0;
        _7 = T0_RefSlice {
            f0: rt::non_null_field(_12),
            f1: _14,
        };
        _14 = _1.f1;
        _12 = _1.f0;
        _8 = T0_RefSlice {
            f0: rt::non_null_field(_12),
            f1: _14,
        };
        _6 = f94_eq_by_blocks(_7, _8);
        return _6;
    }
    _14 = _0.f1;
    _12 = _0.f0;
    _10 = T0_RefSlice {
        f0: rt::non_null_field(_12),
        f1: _14,
    };
    _14 = _1.f1;
    _12 = _1.f0;
    _11 = T0_RefSlice {
        f0: rt::non_null_field(_12),
        f1: _14,
    };
    _9 = f95_are_equal(_10, _11);
    _2 = T26_Result::v0(_9);
    return _2;
}

/// `core::cmp::scalars::impl-PartialEq-for-u8::eq`
/// `core::cmp::scalars::impl-Scalar-for-u8::same`
#[inline]
pub unsafe fn f91_eq(mut _0: *mut u8, mut _1: *mut u8) -> bool {
    let mut _2: bool;
    let mut _3: u8;
    let mut _4: u8;
    _3 = _0.read();
    _4 = _1.read();
    _2 = _3 == _4;
    return _2;
}

/// `core::slice::element<u8>`
#[inline]
pub unsafe fn f92_element(mut _0: *mut u8, mut _1: usize) -> *mut u8 {
    let mut _2: *mut u8;
    let mut _3: *mut u8;
    let mut _4: usize;
    let mut _5: usize;
    let mut _6: usize;
    let mut _7: usize;
    let mut _8: *mut u8;
    _3 = _0;
    _5 = _3.addr();
    _7 = size_of::<u8>();
    _6 = rt::Int::mul(_1, _7);
    _4 = rt::Int::add(_5, _6);
    _8 = _3.with_addr(_4);
    _2 = _8;
    return _2;
}

/// `core::cmp::scalars::are_long`
#[inline]
pub unsafe fn f93_are_long(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> bool {
    let mut _2: bool;
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: usize;
    let mut _6: usize;
    'b0: {
        'b1: {
            _5 = f45_len(_0);
            _3 = 256usize <= _5;
            if _3 {
            } else {
                break 'b1;
            }
            _6 = f45_len(_1);
            _4 = 256usize <= _6;
            if _4 {
            } else {
                break 'b1;
            }
            _2 = true;
            break 'b0;
        }
        _2 = false;
    }
    return _2;
}

/// `core::cmp::scalars::eq_by_blocks<u8, impl core::cmp::scalars::impl-Runs-for-u8>`
#[inline]
pub unsafe fn f94_eq_by_blocks(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> T26_Result {
    let mut _2: T26_Result;
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: usize;
    let mut _6: usize;
    let mut _7: usize;
    let mut _8: T26_Result;
    let mut _9: bool;
    let mut _10: T0_RefSlice;
    let mut _11: T0_RefSlice;
    let mut _12: *mut u8;
    let mut _14: usize;
    'b0: {
        'b1: {
            'b2: {
                'b3: {
                    _5 = f45_len(_0);
                    _3 = _5 < 16usize;
                    if _3 {
                    } else {
                        break 'b3;
                    }
                    break 'b2;
                }
                _6 = f45_len(_0);
                _7 = f45_len(_1);
                _4 = _6 != _7;
                if _4 {
                } else {
                    break 'b1;
                }
            }
            _8 = T26_Result::v1(true);
            return _8;
        }
    }
    _14 = _0.f1;
    _12 = _0.f0;
    _10 = T0_RefSlice {
        f0: rt::non_null_field(_12),
        f1: _14,
    };
    _14 = _1.f1;
    _12 = _1.f0;
    _11 = T0_RefSlice {
        f0: rt::non_null_field(_12),
        f1: _14,
    };
    _9 = f96_are_equal(_10, _11);
    _2 = T26_Result::v0(_9);
    return _2;
}

/// `core::slice::comparing::are_equal`
#[inline]
pub unsafe fn f95_are_equal(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> bool {
    let mut _2: bool;
    let mut _3: usize;
    let mut _4: bool;
    let mut _5: usize;
    let mut _6: i8;
    let mut _7: T0_RefSlice;
    let mut _8: T0_RefSlice;
    let mut _9: *mut u8;
    let mut _11: usize;
    _3 = f45_len(_0);
    _5 = f45_len(_1);
    _4 = _3 != _5;
    if _4 {
        return false;
    }
    _11 = _0.f1;
    _9 = _0.f0;
    _7 = T0_RefSlice {
        f0: rt::non_null_field(_9),
        f1: _11,
    };
    _11 = _1.f1;
    _9 = _1.f0;
    _8 = T0_RefSlice {
        f0: rt::non_null_field(_9),
        f1: _11,
    };
    _6 = f97_compare_starts(_7, _8, _3);
    _2 = _6 == 0i8;
    return _2;
}

/// `core::cmp::scalars::impl-Runs-for-u8::are_equal`
#[inline(never)]
pub unsafe fn f96_are_equal(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> bool {
    let mut _2: bool;
    let mut _3: T0_RefSlice;
    let mut _4: T0_RefSlice;
    let mut _5: *mut u8;
    let mut _7: usize;
    _7 = _0.f1;
    _5 = _0.f0;
    _3 = T0_RefSlice {
        f0: rt::non_null_field(_5),
        f1: _7,
    };
    _7 = _1.f1;
    _5 = _1.f0;
    _4 = T0_RefSlice {
        f0: rt::non_null_field(_5),
        f1: _7,
    };
    _2 = f98_are_equal(_3, _4);
    return _2;
}

/// `core::slice::comparing::compare_starts`
#[inline]
pub unsafe fn f97_compare_starts(mut _0: T0_RefSlice, mut _1: T0_RefSlice, mut _2: usize) -> i8 {
    let mut _3: i8;
    let mut _4: *mut u8;
    let mut _5: *mut u8;
    let mut _6: *mut u8;
    let mut _7: *mut u8;
    _4 = _0.f0;
    _5 = _1.f0;
    _6 = _4;
    _7 = _5;
    _3 = rt::compare_bytes(_6, _7, _2);
    return _3;
}

/// `core::cmp::blocks::are_equal<u8, impl core::cmp::scalars::impl-Scalar-for-u8>`
#[inline]
pub unsafe fn f98_are_equal(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> bool {
    let mut _2: bool;
    let mut _3: usize;
    let mut _4: bool;
    let mut _5: usize;
    let mut _6: T27_generated_5515cc7a453fbe40;
    let mut _7: bool;
    let mut _8: T0_RefSlice;
    let mut _9: T0_RefSlice;
    let mut _10: T0_RefSlice;
    let mut _11: T0_RefSlice;
    let mut _12: bool;
    let mut _13: bool;
    let mut _14: bool;
    let mut _15: *mut u8;
    let mut _16: usize;
    let mut _17: *mut u8;
    let mut _18: usize;
    let mut _19: *mut u8;
    let mut _21: usize;
    let mut _25: *mut u8;
    _21 = _0.f1;
    _19 = _0.f0;
    _8 = T0_RefSlice {
        f0: rt::non_null_field(_19),
        f1: _21,
    };
    _21 = _1.f1;
    _19 = _1.f0;
    _9 = T0_RefSlice {
        f0: rt::non_null_field(_19),
        f1: _21,
    };
    _7 = f99_start_alike(_8, _9);
    if _7 {
        _21 = _0.f1;
        _19 = _0.f0;
        _10 = T0_RefSlice {
            f0: rt::non_null_field(_19),
            f1: _21,
        };
        _21 = _1.f1;
        _19 = _1.f0;
        _11 = T0_RefSlice {
            f0: rt::non_null_field(_19),
            f1: _21,
        };
        _6 = f100_pass_equal(_10, _11, false);
    } else {
        _6 = T27_generated_5515cc7a453fbe40 {
            f0: 0usize,
            f1: false,
        };
    }
    _3 = _6.f0;
    _4 = _6.f1;
    if _4 {
        return false;
    }
    _5 = f45_len(_0);
    'b0: {
        'l1: loop {
            _12 = _3 < _5;
            if _12 {
                _16 = _3;
                _21 = _0.f1;
                _19 = _0.f0;
                _21 = rt::Int::sub(_21, _16);
                _21 = rt::Int::sub(_21, 1usize);
                _25 = _19.wrapping_add(_16);
                _15 = _25;
                _18 = _3;
                _21 = _1.f1;
                _19 = _1.f0;
                _21 = rt::Int::sub(_21, _18);
                _21 = rt::Int::sub(_21, 1usize);
                _25 = _19.wrapping_add(_18);
                _17 = _25;
                _14 = f91_eq(_15, _17);
                _13 = !_14;
                if _13 {
                    return false;
                }
                _3 = rt::Int::add(_3, 1usize);
            } else {
                break 'b0;
            }
        }
    }
    _2 = true;
    return _2;
}

/// `core::cmp::blocks::start_alike<u8, impl core::cmp::scalars::impl-Scalar-for-u8>`
#[inline]
pub unsafe fn f99_start_alike(mut _0: T0_RefSlice, mut _1: T0_RefSlice) -> bool {
    let mut _2: bool;
    let mut _3: bool;
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: bool;
    let mut _7: *mut u8;
    let mut _8: usize;
    let mut _9: *mut u8;
    let mut _10: usize;
    let mut _11: *mut u8;
    let mut _12: usize;
    let mut _13: *mut u8;
    let mut _14: usize;
    let mut _15: *mut u8;
    let mut _16: usize;
    let mut _17: *mut u8;
    let mut _18: usize;
    let mut _19: *mut u8;
    let mut _20: usize;
    let mut _21: *mut u8;
    let mut _22: usize;
    let mut _23: *mut u8;
    let mut _25: usize;
    let mut _29: *mut u8;
    'b0: {
        'b1: {
            _8 = 0usize;
            _25 = _0.f1;
            _23 = _0.f0;
            _25 = rt::Int::sub(_25, _8);
            _25 = rt::Int::sub(_25, 1usize);
            _29 = _23.wrapping_add(_8);
            _7 = _29;
            _10 = 0usize;
            _25 = _1.f1;
            _23 = _1.f0;
            _25 = rt::Int::sub(_25, _10);
            _25 = rt::Int::sub(_25, 1usize);
            _29 = _23.wrapping_add(_10);
            _9 = _29;
            _3 = f91_eq(_7, _9);
            if _3 {
            } else {
                break 'b1;
            }
            _12 = 1usize;
            _25 = _0.f1;
            _23 = _0.f0;
            _25 = rt::Int::sub(_25, _12);
            _25 = rt::Int::sub(_25, 1usize);
            _29 = _23.wrapping_add(_12);
            _11 = _29;
            _14 = 1usize;
            _25 = _1.f1;
            _23 = _1.f0;
            _25 = rt::Int::sub(_25, _14);
            _25 = rt::Int::sub(_25, 1usize);
            _29 = _23.wrapping_add(_14);
            _13 = _29;
            _4 = f91_eq(_11, _13);
            if _4 {
            } else {
                break 'b1;
            }
            _16 = 2usize;
            _25 = _0.f1;
            _23 = _0.f0;
            _25 = rt::Int::sub(_25, _16);
            _25 = rt::Int::sub(_25, 1usize);
            _29 = _23.wrapping_add(_16);
            _15 = _29;
            _18 = 2usize;
            _25 = _1.f1;
            _23 = _1.f0;
            _25 = rt::Int::sub(_25, _18);
            _25 = rt::Int::sub(_25, 1usize);
            _29 = _23.wrapping_add(_18);
            _17 = _29;
            _5 = f91_eq(_15, _17);
            if _5 {
            } else {
                break 'b1;
            }
            _20 = 3usize;
            _25 = _0.f1;
            _23 = _0.f0;
            _25 = rt::Int::sub(_25, _20);
            _25 = rt::Int::sub(_25, 1usize);
            _29 = _23.wrapping_add(_20);
            _19 = _29;
            _22 = 3usize;
            _25 = _1.f1;
            _23 = _1.f0;
            _25 = rt::Int::sub(_25, _22);
            _25 = rt::Int::sub(_25, 1usize);
            _29 = _23.wrapping_add(_22);
            _21 = _29;
            _6 = f91_eq(_19, _21);
            if _6 {
            } else {
                break 'b1;
            }
            _2 = true;
            break 'b0;
        }
        _2 = false;
    }
    return _2;
}

/// `core::cmp::blocks::pass_equal<u8, impl core::cmp::scalars::impl-Scalar-for-u8>`
#[inline]
pub unsafe fn f100_pass_equal(
    mut _0: T0_RefSlice,
    mut _1: T0_RefSlice,
    mut _2: bool,
) -> T27_generated_5515cc7a453fbe40 {
    let mut _3: T27_generated_5515cc7a453fbe40;
    let mut _4: usize;
    let mut _5: usize;
    let mut _6: usize;
    let mut _7: bool;
    let mut _8: T28_generated_5515cc7a453fbe40;
    let mut _9: usize;
    let mut _10: usize;
    let mut _11: usize;
    let mut _12: usize;
    let mut _13: T27_generated_5515cc7a453fbe40;
    let mut _14: bool;
    let mut _15: bool;
    let mut _16: bool;
    let mut _17: usize;
    let mut _18: usize;
    let mut _19: usize;
    let mut _20: bool;
    let mut _21: bool;
    let mut _22: usize;
    let mut _23: bool;
    let mut _24: bool;
    let mut _25: T0_RefSlice;
    let mut _26: T0_RefSlice;
    let mut _27: usize;
    let mut _28: usize;
    let mut _29: bool;
    let mut _30: T27_generated_5515cc7a453fbe40;
    let mut _31: usize;
    let mut _32: usize;
    let mut _33: bool;
    let mut _34: T0_RefSlice;
    let mut _35: T0_RefSlice;
    let mut _36: usize;
    let mut _37: T27_generated_5515cc7a453fbe40;
    let mut _38: *mut u8;
    let mut _40: usize;
    _10 = f45_len(_0);
    _11 = f45_len(_1);
    _9 = f102_min(_10, _11);
    _12 = f103_block_len();
    _8 = T28_generated_5515cc7a453fbe40 { f0: _9, f1: _12 };
    _4 = _8.f0;
    _5 = _8.f1;
    _15 = f104_is_word();
    _14 = !_15;
    _13 = T27_generated_5515cc7a453fbe40 {
        f0: 0usize,
        f1: _14,
    };
    _6 = _13.f0;
    _7 = _13.f1;
    'b0: {
        'l1: loop {
            _17 = rt::Int::div(16usize, 2usize);
            _18 = rt::Int::sub(_4, _6);
            _16 = _17 <= _18;
            if _16 {
                'b2: {
                    'b3: {
                        if _7 {
                        } else {
                            break 'b3;
                        }
                        _20 = _5 <= _6;
                        if _20 {
                        } else {
                            break 'b3;
                        }
                        _22 = rt::Int::sub(_4, _6);
                        _21 = _5 <= _22;
                        if _21 {
                        } else {
                            break 'b3;
                        }
                        _40 = _0.f1;
                        _38 = _0.f0;
                        _25 = T0_RefSlice {
                            f0: rt::non_null_field(_38),
                            f1: _40,
                        };
                        _40 = _1.f1;
                        _38 = _1.f0;
                        _26 = T0_RefSlice {
                            f0: rt::non_null_field(_38),
                            f1: _40,
                        };
                        _27 = _6;
                        _28 = rt::Int::add(_6, _5);
                        _24 = f105_any_differs(_25, _26, _27, _28);
                        _23 = !_24;
                        if _23 {
                            _6 = rt::Int::add(_6, _5);
                            continue 'l1;
                        }
                        _29 = !_2;
                        if _29 {
                            _30 = T27_generated_5515cc7a453fbe40 { f0: _6, f1: true };
                            return _30;
                        }
                        _7 = false;
                        break 'b2;
                    }
                }
                _31 = _6;
                _32 = rt::Int::sub(_4, 16usize);
                _19 = f102_min(_31, _32);
                _40 = _0.f1;
                _38 = _0.f0;
                _34 = T0_RefSlice {
                    f0: rt::non_null_field(_38),
                    f1: _40,
                };
                _40 = _1.f1;
                _38 = _1.f0;
                _35 = T0_RefSlice {
                    f0: rt::non_null_field(_38),
                    f1: _40,
                };
                _36 = rt::Int::add(_19, 16usize);
                _33 = f105_any_differs(_34, _35, _19, _36);
                if _33 {
                    _37 = T27_generated_5515cc7a453fbe40 { f0: _6, f1: true };
                    return _37;
                }
                _6 = rt::Int::add(_19, 16usize);
            } else {
                break 'b0;
            }
        }
    }
    _3 = T27_generated_5515cc7a453fbe40 { f0: _6, f1: false };
    return _3;
}

/// `core::cmp::impl-usize::min`
#[inline]
pub unsafe fn f102_min(mut _0: usize, mut _1: usize) -> usize {
    let mut _2: usize;
    _2 = Ord::min(_0, _1);
    return _2;
}

/// `core::cmp::blocks::block_len<u8>`
#[inline]
pub unsafe fn f103_block_len() -> usize {
    let mut _0: usize;
    let mut _1: usize;
    let mut _2: usize;
    _1 = f106_size();
    _2 = _1;
    match _2 as u64 {
        1 => {
            _0 = 128usize;
        }
        2 => {
            _0 = 64usize;
        }
        _ => {
            _0 = 32usize;
        }
    }
    return _0;
}

/// `core::cmp::blocks::is_word<u8>`
#[inline]
pub unsafe fn f104_is_word() -> bool {
    let mut _0: bool;
    let mut _1: usize;
    _1 = f106_size();
    _0 = _1 == 8usize;
    return _0;
}

/// `core::cmp::blocks::any_differs<u8, impl core::cmp::scalars::impl-Scalar-for-u8>`
#[inline]
pub unsafe fn f105_any_differs(
    mut _0: T0_RefSlice,
    mut _1: T0_RefSlice,
    mut _2: usize,
    mut _3: usize,
) -> bool {
    let mut _4: bool;
    let mut _5: bool;
    let mut _6: usize;
    let mut _7: T0_RefSlice;
    let mut _8: T0_RefSlice;
    let mut _9: usize;
    let mut _10: usize;
    let mut _11: u64;
    let mut _12: T25_generated_5515cc7a453fbe40;
    let mut _13: T0_RefSlice;
    let mut _14: T25_generated_5515cc7a453fbe40;
    let mut _15: T25_generated_5515cc7a453fbe40;
    let mut _16: T0_RefSlice;
    let mut _17: T29_generated_2ddfb47c19085556;
    let mut _18: usize;
    let mut _19: usize;
    let mut _20: bool;
    let mut _21: bool;
    let mut _22: bool;
    let mut _23: *mut u8;
    let mut _24: usize;
    let mut _25: *mut u8;
    let mut _26: usize;
    let mut _27: u64;
    let mut _28: bool;
    let mut _29: *mut u8;
    let mut _31: usize;
    let mut _35: *mut u8;
    _5 = f104_is_word();
    if _5 {
        _6 = 0usize;
    } else {
        _6 = _2;
    }
    _14 = f87_split_at(_0, _6);
    _13 = _14.f1;
    _15 = f87_split_at(_1, _6);
    _16 = _15.f1;
    _12 = T25_generated_5515cc7a453fbe40 { f0: _13, f1: _16 };
    _7 = _12.f0;
    _8 = _12.f1;
    _18 = rt::Int::sub(_2, _6);
    _19 = rt::Int::sub(_3, _6);
    _17 = T29_generated_2ddfb47c19085556 {
        f0: _18,
        f1: _19,
        f2: 0u64,
    };
    _9 = _17.f0;
    _10 = _17.f1;
    _11 = _17.f2;
    'b0: {
        'l1: loop {
            _20 = _9 < _10;
            if _20 {
                _24 = _9;
                _31 = _7.f1;
                _29 = _7.f0;
                _31 = rt::Int::sub(_31, _24);
                _31 = rt::Int::sub(_31, 1usize);
                _35 = _29.wrapping_add(_24);
                _23 = _35;
                _26 = _9;
                _31 = _8.f1;
                _29 = _8.f0;
                _31 = rt::Int::sub(_31, _26);
                _31 = rt::Int::sub(_31, 1usize);
                _35 = _29.wrapping_add(_26);
                _25 = _35;
                _22 = f91_eq(_23, _25);
                _21 = !_22;
                _28 = !_5;
                if _28 {
                    _27 = _21 as u64;
                } else {
                    if _21 {
                        _27 = 18446744073709551615u64;
                    } else {
                        _27 = 0u64;
                    }
                }
                _11 = _11 | _27;
                _9 = rt::Int::add(_9, 1usize);
            } else {
                break 'b0;
            }
        }
    }
    _4 = _11 != 0u64;
    return _4;
}

/// `core::cmp::blocks::size<u8>`
#[inline]
pub unsafe fn f106_size() -> usize {
    let mut _0: usize;
    _0 = size_of::<u8>();
    return _0;
}
