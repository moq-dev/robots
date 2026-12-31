/// Rust bindings generated from the proven `ros_schema` Rattle crate.
pub mod ros_schema {
    #![allow(
        clippy::all,
        unreachable_patterns,
        dead_code,
        improper_ctypes_definitions,
        rustdoc::all,
        unused_imports,
        unused_macros,
        unused_unsafe
    )]

    include!(concat!(env!("OUT_DIR"), "/ros_schema/lib.rs"));
}

/// Rust bindings generated from the proven `ros_bridge` Rattle crate.
pub mod ros_bridge {
    #![allow(
        clippy::all,
        unreachable_patterns,
        dead_code,
        improper_ctypes_definitions,
        rustdoc::all,
        unused_imports,
        unused_macros,
        unused_unsafe
    )]

    include!(concat!(env!("OUT_DIR"), "/ros_bridge/lib.rs"));
}

/// Rust bindings generated from the proven `ros_cdr` Rattle crate.
pub mod ros_cdr {
    #![allow(
        clippy::all,
        unreachable_patterns,
        dead_code,
        improper_ctypes_definitions,
        rustdoc::all,
        unused_imports,
        unused_macros,
        unused_unsafe
    )]

    include!(concat!(env!("OUT_DIR"), "/ros_cdr/lib.rs"));
}

/// A schema compiled once for repeated CDR frame conversion.
#[derive(Clone, Debug)]
pub struct CompiledSchema {
    descriptor: Vec<u8>,
}

impl CompiledSchema {
    /// Parse the root and references once and retain the bounded descriptor.
    pub fn new(type_name: &str, definition: &str, references: &str) -> Option<Self> {
        let descriptor = ros_cdr::compile_schema_text(type_name, definition, references);
        if descriptor.is_empty() {
            None
        } else {
            Some(Self { descriptor })
        }
    }

    pub fn decode(&self, bytes: &[u8]) -> String {
        ros_cdr::cdr_to_json_compiled(&self.descriptor, bytes)
    }

    pub fn decode_base64(&self, bytes: &[u8]) -> String {
        ros_cdr::cdr_to_json_compiled_base64(&self.descriptor, bytes)
    }

    pub fn decode_metadata(&self, bytes: &[u8]) -> String {
        ros_cdr::cdr_to_json_compiled_metadata(&self.descriptor, bytes)
    }

    pub fn encode(&self, value: &str) -> Vec<u8> {
        ros_cdr::json_to_cdr_compiled(&self.descriptor, value)
    }

    pub fn encode_base64(&self, value: &str) -> Vec<u8> {
        ros_cdr::json_to_cdr_compiled_base64(&self.descriptor, value)
    }
}
