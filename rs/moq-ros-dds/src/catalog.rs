//! The bounded `ros/catalog` and `schema/<RIHS01>` wire documents.
//!
//! Serde projects the host structs. The generated core gates both directions.
use crate::ros_catalog;
use serde::{Deserialize, Serialize};
use std::fmt;

pub const MAX_CATALOG_BYTES: usize = 1024 * 1024;
pub const MAX_SCHEMA_BYTES: usize = 256 * 1024;
pub const MAX_CATALOG_ENTRIES: usize = 4096;

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogDocument {
    pub version: u8,
    /// Omitted while the robot's wall clock is unset, when its timestamps only
    /// order and space events.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clock: Option<CatalogClock>,
    pub topics: Vec<CatalogTopic>,
    pub services: Vec<CatalogService>,
    pub actions: Vec<CatalogAction>,
    pub cameras: Vec<CatalogCamera>,
    /// Active Opus tracks.  This is optional on the wire so catalogs produced
    /// by the original ROS bridge remain readable by newer clients.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub audio: Vec<CatalogAudio>,
    pub qos_profiles: Vec<String>,
}

/// Maps the bridge clock to Unix time. Every `ros/*` frame timestamp and
/// `lease.changed_at` reads that clock, as do the `cam/*.hang` broadcasts.
#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogClock {
    /// Unix time in microseconds at which the bridge clock reads zero.
    pub unix_origin_us: u64,
}

impl CatalogClock {
    /// The Unix time in microseconds of a bridge clock reading in microseconds,
    /// or `None` past the `u64` range. `lease.changed_at` is in milliseconds.
    pub fn unix_micros(&self, bridge_micros: u64) -> Option<u64> {
        self.unix_origin_us.checked_add(bridge_micros)
    }
}

/// A standalone content-addressed `schema/<RIHS01>` wire document
/// (`schemas/ros-type.v1.schema.json`).
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct TypeDocument {
    pub version: u8,
    pub type_name: String,
    pub type_hash: String,
    pub definition: CatalogDefinition,
}

impl TypeDocument {
    pub fn from_catalog_type(ty: CatalogType) -> Self {
        Self {
            version: 1,
            type_name: ty.type_name,
            type_hash: ty.type_hash,
            definition: ty.definition,
        }
    }

    pub fn to_catalog_type(&self) -> CatalogType {
        CatalogType {
            type_name: self.type_name.clone(),
            type_hash: self.type_hash.clone(),
            definition: self.definition.clone(),
        }
    }

    pub fn into_catalog_type(self) -> CatalogType {
        CatalogType {
            type_name: self.type_name,
            type_hash: self.type_hash,
            definition: self.definition,
        }
    }

    pub fn from_json_bytes(bytes: &[u8]) -> Result<Self, CatalogError> {
        Self::check(bytes)?;
        serde_json::from_slice(bytes).map_err(CatalogError::InvalidJson)
    }

    fn check(bytes: &[u8]) -> Result<(), CatalogError> {
        use ros_catalog::CatalogStatus;
        match ros_catalog::type_status(bytes) {
            CatalogStatus::Valid => Ok(()),
            CatalogStatus::TooLarge => Err(CatalogError::TooLarge),
            CatalogStatus::TooManyEntries => Err(CatalogError::TooManyEntries),
            CatalogStatus::Invalid => {
                Err(CatalogError::InvalidValue("invalid ros-type v1 document"))
            }
        }
    }

    pub fn to_json_bytes(&self) -> Result<Vec<u8>, CatalogError> {
        let bytes = write_bounded_json(self, MAX_SCHEMA_BYTES)?;
        Self::check(&bytes)?;
        Ok(bytes)
    }

    pub fn validate(&self) -> Result<(), CatalogError> {
        self.to_json_bytes().map(drop)
    }
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogType {
    pub type_name: String,
    pub type_hash: String,
    pub definition: CatalogDefinition,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogTopic {
    pub name: String,
    pub type_name: String,
    pub type_hash: String,
    pub qos_profile: String,
    /// Whether the robot accepts fenced writes on `.ros/pub`. Zenoh has no reader ACK.
    /// Read-only topic entries remain the default when this field is absent.
    #[serde(default, skip_serializing_if = "is_false")]
    pub publishable: bool,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogService {
    pub name: String,
    pub request_type: String,
    pub response_type: String,
    pub request_hash: String,
    pub response_hash: String,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogAction {
    pub name: String,
    pub goal_type: String,
    pub result_type: String,
    pub feedback_type: String,
    pub goal_hash: String,
    pub result_hash: String,
    pub feedback_hash: String,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogCamera {
    pub name: String,
    pub track: String,
    /// `topic` for a ROS image source or `device` for a direct camera.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_kind: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogAudio {
    pub name: String,
    pub track: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_kind: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogDefinition {
    pub type_description: CatalogDescription,
    pub referenced_type_descriptions: Vec<CatalogDescription>,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogDescription {
    pub type_name: String,
    pub fields: Vec<CatalogField>,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogField {
    pub name: String,
    #[serde(rename = "type")]
    pub field_type: CatalogFieldType,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
pub struct CatalogFieldType {
    pub type_id: u16,
    pub capacity: u64,
    pub string_capacity: u64,
    pub nested_type_name: String,
}

#[derive(Debug)]
pub enum CatalogError {
    TooLarge,
    InvalidJson(serde_json::Error),
    TooManyEntries,
    InvalidValue(&'static str),
}

impl fmt::Display for CatalogError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooLarge => f.write_str("ROS wire document exceeds its byte bound"),
            Self::InvalidJson(error) => write!(f, "invalid ROS wire JSON: {error}"),
            Self::TooManyEntries => f.write_str("ros/catalog collection limit exceeded"),
            Self::InvalidValue(message) => f.write_str(message),
        }
    }
}

impl std::error::Error for CatalogError {}

fn write_bounded_json<T: Serialize>(value: &T, limit: usize) -> Result<Vec<u8>, CatalogError> {
    // Stop serde before it can allocate an oversized local projection.
    struct Projection {
        buf: Vec<u8>,
        limit: usize,
    }
    impl std::io::Write for Projection {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            if bytes.len() > self.limit.saturating_sub(self.buf.len()) {
                return Err(std::io::ErrorKind::FileTooLarge.into());
            }
            self.buf
                .try_reserve(bytes.len())
                .map_err(|_| std::io::ErrorKind::OutOfMemory)?;
            self.buf.extend_from_slice(bytes);
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let mut out = Projection {
        buf: Vec::new(),
        limit,
    };
    serde_json::to_writer(&mut out, value).map_err(|error| {
        if error.io_error_kind() == Some(std::io::ErrorKind::FileTooLarge) {
            CatalogError::TooLarge
        } else {
            CatalogError::InvalidJson(error)
        }
    })?;
    Ok(out.buf)
}

impl CatalogDocument {
    pub fn from_json_bytes(bytes: &[u8]) -> Result<Self, CatalogError> {
        Self::check(bytes)?;
        serde_json::from_slice(bytes).map_err(CatalogError::InvalidJson)
    }

    fn check(bytes: &[u8]) -> Result<(), CatalogError> {
        use ros_catalog::CatalogStatus;
        match ros_catalog::catalog_status(bytes) {
            CatalogStatus::Valid => Ok(()),
            CatalogStatus::TooLarge => Err(CatalogError::TooLarge),
            CatalogStatus::TooManyEntries => Err(CatalogError::TooManyEntries),
            CatalogStatus::Invalid => Err(CatalogError::InvalidValue(
                "invalid ros/catalog v1 document",
            )),
        }
    }

    pub fn to_json_bytes(&self) -> Result<Vec<u8>, CatalogError> {
        let bytes = write_bounded_json(self, MAX_CATALOG_BYTES)?;
        Self::check(&bytes)?;
        Ok(bytes)
    }

    pub fn validate(&self) -> Result<(), CatalogError> {
        self.to_json_bytes().map(drop)
    }
}

fn is_false(value: &bool) -> bool {
    !*value
}

#[cfg(test)]
mod tests {
    use super::*;
    const MAX_SAFE_INTEGER: u64 = (1 << 53) - 1;

    #[test]
    fn validates_golden_catalog_and_type() {
        let bytes = include_bytes!("../../../tests/fixtures/ros_catalog/valid.json");
        let doc = CatalogDocument::from_json_bytes(bytes).unwrap();
        assert_eq!(
            doc.to_json_bytes().unwrap(),
            include_bytes!("../../../tests/fixtures/ros_catalog/encoded.bin")
        );
        assert_eq!(ros_catalog::catalog_bytes(), MAX_CATALOG_BYTES);
        assert_eq!(ros_catalog::schema_bytes(), MAX_SCHEMA_BYTES);
        assert_eq!(ros_catalog::catalog_entries(), MAX_CATALOG_ENTRIES);

        let type_bytes = include_bytes!("../../../tests/fixtures/ros_type/valid.json");
        let type_doc = TypeDocument::from_json_bytes(type_bytes).unwrap();
        assert_eq!(
            type_doc.to_json_bytes().unwrap(),
            include_bytes!("../../../tests/fixtures/ros_type/encoded.bin")
        );
    }

    #[test]
    fn media_entries_are_routing_descriptors() {
        let bytes = include_bytes!("../../../tests/fixtures/ros_catalog/valid.json");
        let document: serde_json::Value = serde_json::from_slice(bytes).unwrap();
        for entry in document["cameras"]
            .as_array()
            .unwrap()
            .iter()
            .chain(document["audio"].as_array().unwrap())
        {
            assert!(entry.get("name").is_some());
            assert!(entry.get("track").is_some());
            for field in [
                "codec",
                "width",
                "height",
                "frame_id",
                "renditions",
                "sample_rate",
                "channels",
                "priority",
            ] {
                assert!(entry.get(field).is_none(), "unexpected {field} in {entry}");
            }
        }
    }

    #[test]
    fn clock_origin_is_optional_and_bounded() {
        let bytes = include_bytes!("../../../tests/fixtures/ros_catalog/valid.json");
        let document = CatalogDocument::from_json_bytes(bytes).unwrap();
        let clock = document.clock.expect("golden clock");
        assert_eq!(clock.unix_micros(10_000_000), Some(1_767_225_610_000_000));
        assert_eq!(clock.unix_micros(u64::MAX), None);

        let parse = |clock: Option<serde_json::Value>| {
            let mut document: serde_json::Value = serde_json::from_slice(bytes).unwrap();
            let fields = document.as_object_mut().unwrap();
            fields.remove("clock");
            fields.extend(clock.map(|clock| ("clock".to_owned(), clock)));
            CatalogDocument::from_json_bytes(&serde_json::to_vec(&document).unwrap())
        };
        assert_eq!(parse(None).unwrap().clock, None);
        let origin = |value: serde_json::Value| serde_json::json!({ "unix_origin_us": value });
        assert!(parse(Some(origin(MAX_SAFE_INTEGER.into()))).is_ok());
        assert!(parse(Some(origin((MAX_SAFE_INTEGER + 1).into()))).is_err());
        assert!(parse(Some(origin((-1).into()))).is_err());
        assert!(parse(Some(serde_json::json!({}))).is_err());
    }

    #[test]
    fn rejects_malformed_catalog_and_type_before_use() {
        for bytes in [
            include_bytes!("../../../tests/fixtures/ros_catalog/malformed.json").as_slice(),
            include_bytes!("../../../tests/fixtures/ros_catalog/unknown-clock-field.json"),
            include_bytes!("../../../tests/fixtures/ros_catalog/unknown-root-field.json"),
            br#"{"version":1,"types":[],"topics":[],"services":[],"actions":[],"cameras":[],"qos_profiles":[]}"#,
        ] {
            assert!(CatalogDocument::from_json_bytes(bytes).is_err());
        }
        assert!(matches!(
            CatalogDocument::from_json_bytes(&vec![b' '; MAX_CATALOG_BYTES + 1]),
            Err(CatalogError::TooLarge)
        ));

        for bytes in [
            include_bytes!("../../../tests/fixtures/ros_type/malformed.json").as_slice(),
            include_bytes!("../../../tests/fixtures/ros_type/uppercase-hash.json"),
            include_bytes!("../../../tests/fixtures/ros_type/unknown-root-field.json"),
            include_bytes!("../../../tests/fixtures/ros_type/missing-version.json"),
        ] {
            assert!(TypeDocument::from_json_bytes(bytes).is_err());
        }
        assert!(matches!(
            TypeDocument::from_json_bytes(&vec![b' '; MAX_SCHEMA_BYTES + 1]),
            Err(CatalogError::TooLarge)
        ));
    }

    #[test]
    fn capacity_bounds_match_safe_integer_maximum() {
        let bytes = include_bytes!("../../../tests/fixtures/ros_type/valid.json");
        for field in ["capacity", "string_capacity"] {
            let mut document: serde_json::Value = serde_json::from_slice(bytes).unwrap();
            document["definition"]["type_description"]["fields"][0]["type"][field] =
                MAX_SAFE_INTEGER.into();
            assert!(
                TypeDocument::from_json_bytes(&serde_json::to_vec(&document).unwrap()).is_ok(),
                "{field} at MAX_SAFE_INTEGER"
            );
            document["definition"]["type_description"]["fields"][0]["type"][field] =
                (MAX_SAFE_INTEGER + 1).into();
            assert!(
                TypeDocument::from_json_bytes(&serde_json::to_vec(&document).unwrap()).is_err(),
                "{field} above MAX_SAFE_INTEGER"
            );
        }
    }
}
