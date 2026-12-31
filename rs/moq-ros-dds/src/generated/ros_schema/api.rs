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

/// Canonical JSON binding for Rust and WASM callers.
///
/// `ros_schema::rihs01::canonical_json_msg`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn canonical_json_msg(type_name: &str, input: &str) -> String {
    let (a0, a1) = (type_name, input);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f0_canonical_json_msg(
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a0.len(),
                        f0: a0.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a1.len(),
                        f0: a1.as_ptr().cast_mut(),
                    },
                },
            )
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// Hash an already canonical REP-2011 TypeDescription document. This is the
/// narrow differential boundary used when an official ROS generator supplies
/// the resolved reference graph.
///
/// `ros_schema::rihs01::hash_canonical_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn hash_canonical_text(text: &str) -> String {
    let (a0,) = (text,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f1_hash_canonical_text(T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            })
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// Parse a root definition and newline-delimited reference definitions. Each
/// reference record is `pkg/msg/Type\n<msg text>`, separated by `\n===\n`,
/// and records must already be lexicographically ordered by type name.
///
/// `ros_schema::rihs01::hash_msg_with_references_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn hash_msg_with_references_text(
    type_name: &str,
    input: &str,
    references_text: &str,
) -> String {
    let (a0, a1, a2) = (type_name, input, references_text);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f2_hash_msg_with_references_text(
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a0.len(),
                        f0: a0.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a1.len(),
                        f0: a1.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a2.len(),
                        f0: a2.as_ptr().cast_mut(),
                    },
                },
            )
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// Emit the canonical RIHS01 document for a root and newline-delimited
/// reference set. This is the differential boundary used by official ROS
/// TypeDescription fixtures.
///
/// `ros_schema::rihs01::canonical_json_with_references_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn canonical_json_with_references_text(
    type_name: &str,
    input: &str,
    references_text: &str,
) -> String {
    let (a0, a1, a2) = (type_name, input, references_text);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f3_canonical_json_with_references_text(
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a0.len(),
                        f0: a0.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a1.len(),
                        f0: a1.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a2.len(),
                        f0: a2.as_ptr().cast_mut(),
                    },
                },
            )
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// Fallible-free binding for Rust and WASM callers. Invalid or over-budget
/// definitions return the empty string instead of crossing an error ABI.
///
/// `ros_schema::rihs01::hash_msg_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn hash_msg_text(type_name: &str, input: &str) -> String {
    let (a0, a1) = (type_name, input);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f4_hash_msg_text(
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a0.len(),
                        f0: a0.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a1.len(),
                        f0: a1.as_ptr().cast_mut(),
                    },
                },
            )
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// Exercise the canonical catalog encode/decode invariant at the generated
/// Rust and WASM boundary.
///
/// `ros_schema::catalog::catalog_round_trip_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn catalog_round_trip_text(type_name: &str, input: &str, version: u16) -> bool {
    let (a0, a1, a2) = (type_name, input, version);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f5_catalog_round_trip_text(
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a1.len(),
                    f0: a1.as_ptr().cast_mut(),
                },
            },
            a2,
        )
    }
}

/// `ros_schema::catalog::catalog_encode_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn catalog_encode_text(type_name: &str, input: &str, version: u16) -> String {
    let (a0, a1, a2) = (type_name, input, version);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f6_catalog_encode_text(
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a0.len(),
                        f0: a0.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a1.len(),
                        f0: a1.as_ptr().cast_mut(),
                    },
                },
                a2,
            )
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// `ros_schema::catalog::catalog_decode_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn catalog_decode_text(value: &str) -> bool {
    let (a0,) = (value,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f7_catalog_decode_text(T0_RefStr {
            f0: T1_RefSlice {
                f1: a0.len(),
                f0: a0.as_ptr().cast_mut(),
            },
        })
    }
}

/// `ros_schema::catalog::catalog_encode_with_references_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn catalog_encode_with_references_text(
    type_name: &str,
    input: &str,
    references_text: &str,
    version: u16,
) -> String {
    let (a0, a1, a2, a3) = (type_name, input, references_text, version);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f8_catalog_encode_with_references_text(
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a0.len(),
                        f0: a0.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a1.len(),
                        f0: a1.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a2.len(),
                        f0: a2.as_ptr().cast_mut(),
                    },
                },
                a3,
            )
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// Canonicalize a complete catalog document at the text boundary. The input
/// contains every catalog section, including empty sections, and the result
/// preserves all decoded entries in the canonical field order.
///
/// `ros_schema::catalog::catalog_encode_full_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn catalog_encode_full_text(value: &str) -> String {
    let (a0,) = (value,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f9_catalog_encode_full_text(T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            })
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// Decode a complete catalog document and return its canonical data rather
/// than only a validity bit.
///
/// `ros_schema::catalog::catalog_decode_full_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn catalog_decode_full_text(value: &str) -> String {
    let (a0,) = (value,);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f10_catalog_decode_full_text(T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            })
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// `ros_schema::catalog::catalog_round_trip_multi_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn catalog_round_trip_multi_text(
    type_name: &str,
    input: &str,
    second_type_name: &str,
    second_input: &str,
    version: u16,
) -> bool {
    let (a0, a1, a2, a3, a4) = (type_name, input, second_type_name, second_input, version);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f11_catalog_round_trip_multi_text(
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a1.len(),
                    f0: a1.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a2.len(),
                    f0: a2.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a3.len(),
                    f0: a3.as_ptr().cast_mut(),
                },
            },
            a4,
        )
    }
}

/// `ros_schema::catalog::catalog_round_trip_with_references_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn catalog_round_trip_with_references_text(
    type_name: &str,
    input: &str,
    references_text: &str,
    version: u16,
) -> bool {
    let (a0, a1, a2, a3) = (type_name, input, references_text, version);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f12_catalog_round_trip_with_references_text(
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a1.len(),
                    f0: a1.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a2.len(),
                    f0: a2.as_ptr().cast_mut(),
                },
            },
            a3,
        )
    }
}

/// `ros_schema::catalog::catalog_round_trip_populated_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn catalog_round_trip_populated_text(type_name: &str, input: &str, version: u16) -> bool {
    let (a0, a1, a2) = (type_name, input, version);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f13_catalog_round_trip_populated_text(
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a1.len(),
                    f0: a1.as_ptr().cast_mut(),
                },
            },
            a2,
        )
    }
}

/// `ros_schema::catalog::catalog_round_trip_escaped_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn catalog_round_trip_escaped_text() -> bool {
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe { mir::f14_catalog_round_trip_escaped_text() }
}

/// `ros_schema::catalog::json_schema_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn json_schema_text(type_name: &str, input: &str) -> String {
    let (a0, a1) = (type_name, input);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f15_json_schema_text(
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a0.len(),
                        f0: a0.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a1.len(),
                        f0: a1.as_ptr().cast_mut(),
                    },
                },
            )
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// `ros_schema::catalog::json_schema_with_references_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn json_schema_with_references_text(
    type_name: &str,
    input: &str,
    references_text: &str,
) -> String {
    let (a0, a1, a2) = (type_name, input, references_text);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f16_json_schema_with_references_text(
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a0.len(),
                        f0: a0.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a1.len(),
                        f0: a1.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a2.len(),
                        f0: a2.as_ptr().cast_mut(),
                    },
                },
            )
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// `ros_schema::ast::parse_srv_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn parse_srv_text(type_name: &str, input: &str) -> bool {
    let (a0, a1) = (type_name, input);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f17_parse_srv_text(
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a1.len(),
                    f0: a1.as_ptr().cast_mut(),
                },
            },
        )
    }
}

/// `ros_schema::ast::parse_srv_wrappers_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn parse_srv_wrappers_text(type_name: &str, input: &str) -> bool {
    let (a0, a1) = (type_name, input);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f18_parse_srv_wrappers_text(
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a1.len(),
                    f0: a1.as_ptr().cast_mut(),
                },
            },
        )
    }
}

/// `ros_schema::ast::hash_srv_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn hash_srv_text(type_name: &str, input: &str, references_text: &str) -> String {
    let (a0, a1, a2) = (type_name, input, references_text);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f19_hash_srv_text(
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a0.len(),
                        f0: a0.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a1.len(),
                        f0: a1.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a2.len(),
                        f0: a2.as_ptr().cast_mut(),
                    },
                },
            )
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// `ros_schema::ast::parse_action_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn parse_action_text(type_name: &str, input: &str) -> bool {
    let (a0, a1) = (type_name, input);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f20_parse_action_text(
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a1.len(),
                    f0: a1.as_ptr().cast_mut(),
                },
            },
        )
    }
}

/// `ros_schema::ast::parse_action_wrappers_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn parse_action_wrappers_text(type_name: &str, input: &str) -> bool {
    let (a0, a1) = (type_name, input);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f21_parse_action_wrappers_text(
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a1.len(),
                    f0: a1.as_ptr().cast_mut(),
                },
            },
        )
    }
}

/// `ros_schema::ast::hash_action_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn hash_action_text(type_name: &str, input: &str, references_text: &str) -> String {
    let (a0, a1, a2) = (type_name, input, references_text);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f22_hash_action_text(
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a0.len(),
                        f0: a0.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a1.len(),
                        f0: a1.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a2.len(),
                        f0: a2.as_ptr().cast_mut(),
                    },
                },
            )
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}

/// `ros_schema::ast::parse_idl_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn parse_idl_text(type_name: &str, input: &str) -> bool {
    let (a0, a1) = (type_name, input);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f23_parse_idl_text(
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a1.len(),
                    f0: a1.as_ptr().cast_mut(),
                },
            },
        )
    }
}

/// `ros_schema::ast::parse_msg_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn parse_msg_text(type_name: &str, input: &str) -> bool {
    let (a0, a1) = (type_name, input);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        mir::f24_parse_msg_text(
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a0.len(),
                    f0: a0.as_ptr().cast_mut(),
                },
            },
            T0_RefStr {
                f0: T1_RefSlice {
                    f1: a1.len(),
                    f0: a1.as_ptr().cast_mut(),
                },
            },
        )
    }
}

/// `ros_schema::ast::hash_idl_text`. Rattle proved that its MIR has no undefined behavior, and that it ends, whatever the arguments.
#[inline]
pub fn hash_idl_text(type_name: &str, input: &str, references_text: &str) -> String {
    let (a0, a1, a2) = (type_name, input, references_text);
    // SAFETY: Rattle proved the MIR for all values of these types, and tests check the translation.
    unsafe {
        String::from_utf8_unchecked({
            let it = mir::f25_hash_idl_text(
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a0.len(),
                        f0: a0.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a1.len(),
                        f0: a1.as_ptr().cast_mut(),
                    },
                },
                T0_RefStr {
                    f0: T1_RefSlice {
                        f1: a2.len(),
                        f0: a2.as_ptr().cast_mut(),
                    },
                },
            )
            .f0
            .f0;
            rt::vec_from::<u8>(it.f0, it.f1, it.f2)
        })
    }
}
