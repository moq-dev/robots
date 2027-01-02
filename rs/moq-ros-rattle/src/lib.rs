macro_rules! bindings {
    ($name:ident) => {
        /// Rust bindings generated from proven Rattle MIR.
        pub mod $name {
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
            include!(concat!(env!("OUT_DIR"), "/", stringify!($name), "/lib.rs"));
        }
    };
}
bindings!(ros_schema);
bindings!(ros_bridge);
bindings!(ros_cdr);
bindings!(ros_catalog);
bindings!(ros_bag_core);
bindings!(ros_mcap);

impl core::fmt::Display for ros_mcap::Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "MCAP {self:?}")
    }
}

impl std::error::Error for ros_mcap::Error {}

/// Rust bindings generated from the proven `rtps` Rattle crate.
pub mod rtps {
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

    include!(concat!(env!("OUT_DIR"), "/rtps/lib.rs"));
}

impl core::fmt::Debug for rtps::Writer {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Writer")
            .field("retained_bytes", &rtps::retained(self))
            .finish_non_exhaustive()
    }
}

pub use ros_cdr::CdrError;

impl core::fmt::Display for CdrError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        formatter.write_str(match self {
            Self::InvalidSchema => "invalid ROS schema",
            Self::UnsupportedEncoding => "unsupported CDR encoding",
            Self::InvalidFrame => "invalid CDR frame",
            Self::InvalidJson => "invalid JSON value",
            Self::UnknownField => "unknown field in JSON object",
            Self::DuplicateField => "duplicate field in JSON object",
            Self::MissingField => "missing field in JSON object",
            Self::PayloadTooLarge => "CDR or JSON payload too large",
            Self::OutOfMemory => "out of memory",
        })
    }
}

impl std::error::Error for CdrError {}

/// A schema compiled once for repeated CDR frame conversion.
///
/// All byte formats apply to sequences (`uint8[]`, `int8[]`) and fixed arrays
/// (`uint8[N]`, `int8[N]`), including base64 strings and metadata or blob spans.
#[derive(Clone, Debug)]
pub struct CompiledSchema {
    descriptor: triomphe::Arc<ros_cdr::CompiledSchema>,
}

impl core::fmt::Debug for ros_cdr::CompiledSchema {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("CompiledSchema").finish_non_exhaustive()
    }
}

impl CompiledSchema {
    fn open(bytes: &[u8]) -> Result<Self, CdrError> {
        Ok(Self {
            descriptor: triomphe::Arc::try_new(ros_cdr::open_schema(bytes)?)
                .map_err(|_| CdrError::OutOfMemory)?,
        })
    }

    /// Parse and check a root definition and the `name\ndefinition` records that it refers to.
    ///
    /// The records are separated by `\n===\n` lines and may come in any order.
    pub fn new(type_name: &str, definition: &str, references: &str) -> Result<Self, CdrError> {
        let descriptor = ros_cdr::compile_schema_text(type_name, definition, references)?;
        Self::open(&descriptor)
    }

    /// Parse and check a root `.idl` definition and its references, preserving IDL `char` (`type_id = 13`).
    pub fn from_idl(type_name: &str, definition: &str, references: &str) -> Result<Self, CdrError> {
        let descriptor = ros_cdr::compile_idl_text(type_name, definition, references)?;
        Self::open(&descriptor)
    }

    /// Compile a canonical REP-2011 `TypeDescription` JSON document directly into a descriptor.
    pub fn from_type_description(definition_json: &str) -> Result<Self, CdrError> {
        let descriptor = ros_cdr::compile_type_description(definition_json)?;
        Self::open(&descriptor)
    }

    /// Wrap this Result payload in a GetResult_Response, realigning nested fields.
    pub fn wrap_result(&self, frame: &[u8], status: i8) -> Result<Vec<u8>, CdrError> {
        ros_cdr::wrap_result(&self.descriptor, frame, status)
    }

    /// Return the status and standalone Result CDR1 payload of a GetResult_Response.
    pub fn unwrap_result(&self, frame: &[u8]) -> Result<(i8, Vec<u8>), CdrError> {
        let result = ros_cdr::unwrap_result(&self.descriptor, frame)?;
        Ok((result.status, result.data))
    }

    /// Decode a frame to JSON, with each byte sequence or fixed array as an array of numbers.
    pub fn decode(&self, frame: &[u8]) -> Result<String, CdrError> {
        ros_cdr::cdr_to_json(&self.descriptor, frame)
    }

    /// Decode a frame to JSON, with each byte sequence or fixed array as a base64 string.
    pub fn decode_base64(&self, frame: &[u8]) -> Result<String, CdrError> {
        ros_cdr::cdr_to_json_base64(&self.descriptor, frame)
    }

    /// Decode a frame to JSON, with each byte sequence or fixed array as its `offset` and `length` in the frame, which may
    /// have up to 64 MiB. The other formats take 16 MiB.
    pub fn decode_metadata(&self, frame: &[u8]) -> Result<String, CdrError> {
        ros_cdr::cdr_to_json_metadata(&self.descriptor, frame)
    }

    /// Encode JSON as a CDR1 frame, with each byte sequence or fixed array as an array of numbers.
    pub fn encode(&self, json: &str) -> Result<Vec<u8>, CdrError> {
        ros_cdr::json_to_cdr(&self.descriptor, json)
    }

    /// Encode JSON as a CDR1 frame, with each byte sequence or fixed array as a base64 string.
    pub fn encode_base64(&self, json: &str) -> Result<Vec<u8>, CdrError> {
        ros_cdr::json_to_cdr_base64(&self.descriptor, json)
    }

    /// Encode JSON as a CDR1 frame of up to 64 MiB, with each byte sequence or fixed array as its `offset` and `length` in `blobs`.
    ///
    /// The JSON of [`Self::decode_metadata`] is one, with the frame that it came from as the blobs.
    pub fn encode_with_blobs(&self, json: &str, blobs: &[u8]) -> Result<Vec<u8>, CdrError> {
        ros_cdr::json_to_cdr_with_blobs(&self.descriptor, json, blobs)
    }
}

/// Sans-IO TCP session and Zenoh v9 message codecs.
pub mod zenoh_wire {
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
    include!(concat!(env!("OUT_DIR"), "/zenoh_wire/lib.rs"));
}

/// rmw_zenoh liveliness, graph routing and attachment codecs.
pub mod ros_zenoh_core {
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
    include!(concat!(env!("OUT_DIR"), "/ros_zenoh_core/lib.rs"));
}

// The snapshot producer uses serde_json::Value, while MRPC nests the
// same envelope in its status JSON. Preserve integer tokens in both.
impl serde::Serialize for ros_catalog::LeaseSnapshot {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let bytes = ros_catalog::encode_lease(self)
            .ok_or_else(|| serde::ser::Error::custom("invalid ros/lease snapshot"))?;
        let json = serde_json::value::RawValue::from_string(
            String::from_utf8(bytes).map_err(serde::ser::Error::custom)?,
        )
        .map_err(serde::ser::Error::custom)?;
        json.serialize(serializer)
    }
}

impl<'de> serde::Deserialize<'de> for ros_catalog::LeaseSnapshot {
    fn deserialize<D: serde::Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        let json = Box::<serde_json::value::RawValue>::deserialize(de)?;
        ros_catalog::decode_lease(json.get().as_bytes())
            .ok_or_else(|| serde::de::Error::custom("invalid ros/lease snapshot"))
    }
}
