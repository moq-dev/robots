// Written by mir2rs. Don't edit it.
// Rattle proved the MIR that this is made of, for a 64-bit `core` and `alloc`. mir2rs and rustc are only tested.
mod api;
mod mir;
#[allow(dead_code, improper_ctypes_definitions, unused_imports, unused_macros)]
mod rt;
#[allow(dead_code, unused_unsafe)]
mod simd;

pub use api::*;
