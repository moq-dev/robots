//! The bounded `ros/catalog` wire document.
//!
//! The relay treats this document as untrusted input.  Keep the byte check
//! ahead of JSON deserialization and mirror the public JSON schema with
//! deny-unknown-fields Rust types so a partially understood catalog is never
//! admitted.

use serde::{Deserialize, Serialize};
use std::fmt;

pub const MAX_CATALOG_BYTES: usize = 1024 * 1024;
pub const MAX_CATALOG_ENTRIES: usize = 4096;
const MAX_CATALOG_TEXT: usize = 4096;
const MAX_DEFINITION_FIELDS: usize = 512;
/// The largest integer JSON preserves exactly (2^53 - 1).
const MAX_SAFE_INTEGER: u64 = (1 << 53) - 1;

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogDocument {
    pub version: u8,
    /// Omitted while the robot's wall clock is unset, when its timestamps only
    /// order and space events.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clock: Option<CatalogClock>,
    pub types: Vec<CatalogType>,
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
#[serde(deny_unknown_fields)]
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

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogType {
    pub type_name: String,
    pub type_hash: String,
    pub definition: CatalogDefinition,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogTopic {
    pub name: String,
    pub type_name: String,
    pub type_hash: String,
    pub qos_profile: String,
    /// Whether the robot accepts acknowledged fenced writes on `.ros/pub`.
    /// Read-only topic entries remain the default when this field is absent.
    #[serde(default, skip_serializing_if = "is_false")]
    pub publishable: bool,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogService {
    pub name: String,
    pub request_type: String,
    pub response_type: String,
    pub request_hash: String,
    pub response_hash: String,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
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
#[serde(deny_unknown_fields)]
pub struct CatalogCamera {
    pub name: String,
    pub track: String,
    pub codec: String,
    /// Negotiated dimensions, omitted until a source has been probed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub height: Option<u32>,
    /// `topic` for a ROS image source or `device` for a direct camera.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_kind: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Transform frame of a topic source, omitted until its first sample.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frame_id: Option<String>,
    /// Names of additional simulcast renditions, in ascending resolution order.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub renditions: Vec<String>,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogAudio {
    pub name: String,
    pub track: String,
    pub codec: String,
    pub sample_rate: u32,
    pub channels: u8,
    pub priority: u8,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_kind: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogDefinition {
    pub type_description: CatalogDescription,
    pub referenced_type_descriptions: Vec<CatalogDescription>,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogDescription {
    pub type_name: String,
    pub fields: Vec<CatalogField>,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogField {
    pub name: String,
    #[serde(rename = "type")]
    pub field_type: CatalogFieldType,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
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
    InvalidVersion,
    TooManyEntries,
    InvalidHash,
    TextTooLong,
    TooManyFields,
    InvalidValue(&'static str),
}

impl fmt::Display for CatalogError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::TooLarge => f.write_str("ros/catalog exceeds the 1 MiB bound"),
            Self::InvalidJson(error) => write!(f, "invalid ros/catalog JSON: {error}"),
            Self::InvalidVersion => f.write_str("unsupported ros/catalog version"),
            Self::TooManyEntries => f.write_str("ros/catalog collection limit exceeded"),
            Self::InvalidHash => f.write_str("ros/catalog contains an invalid RIHS01 hash"),
            Self::TextTooLong => f.write_str("ros/catalog string exceeds the 4096-byte bound"),
            Self::TooManyFields => f.write_str("ros/catalog definition collection limit exceeded"),
            Self::InvalidValue(message) => f.write_str(message),
        }
    }
}

impl std::error::Error for CatalogError {}

impl CatalogDocument {
    /// Parse only after enforcing the peer-controlled byte bound.
    pub fn from_json_bytes(bytes: &[u8]) -> Result<Self, CatalogError> {
        if bytes.len() > MAX_CATALOG_BYTES {
            return Err(CatalogError::TooLarge);
        }
        let document: Self = serde_json::from_slice(bytes).map_err(CatalogError::InvalidJson)?;
        document.validate()?;
        Ok(document)
    }

    pub fn to_json_bytes(&self) -> Result<Vec<u8>, CatalogError> {
        self.validate()?;
        let bytes = serde_json::to_vec(self).map_err(CatalogError::InvalidJson)?;
        if bytes.len() > MAX_CATALOG_BYTES {
            return Err(CatalogError::TooLarge);
        }
        Ok(bytes)
    }

    pub fn validate(&self) -> Result<(), CatalogError> {
        if self.version != 1 {
            return Err(CatalogError::InvalidVersion);
        }
        if self
            .clock
            .is_some_and(|clock| clock.unix_origin_us > MAX_SAFE_INTEGER)
        {
            return Err(CatalogError::InvalidValue("clock origin is out of range"));
        }
        if self.types.len() > MAX_CATALOG_ENTRIES
            || self.topics.len() > MAX_CATALOG_ENTRIES
            || self.services.len() > MAX_CATALOG_ENTRIES
            || self.actions.len() > MAX_CATALOG_ENTRIES
            || self.cameras.len() > MAX_CATALOG_ENTRIES
            || self.audio.len() > MAX_CATALOG_ENTRIES
            || self.qos_profiles.len() > MAX_CATALOG_ENTRIES
        {
            return Err(CatalogError::TooManyEntries);
        }
        for value in &self.types {
            validate_name(&value.type_name)?;
            validate_hash(&value.type_hash)?;
            validate_definition(&value.definition)?;
        }
        for value in &self.topics {
            validate_name(&value.name)?;
            validate_name(&value.type_name)?;
            validate_hash(&value.type_hash)?;
            validate_name(&value.qos_profile)?;
        }
        for value in &self.services {
            validate_name(&value.name)?;
            validate_name(&value.request_type)?;
            validate_name(&value.response_type)?;
            validate_hash(&value.request_hash)?;
            validate_hash(&value.response_hash)?;
        }
        for value in &self.actions {
            validate_name(&value.name)?;
            validate_name(&value.goal_type)?;
            validate_name(&value.result_type)?;
            validate_name(&value.feedback_type)?;
            validate_hash(&value.goal_hash)?;
            validate_hash(&value.result_hash)?;
            validate_hash(&value.feedback_hash)?;
        }
        for value in &self.cameras {
            validate_name(&value.name)?;
            validate_name(&value.track)?;
            validate_name(&value.codec)?;
            if value.width.is_some_and(|width| width == 0)
                || value.height.is_some_and(|height| height == 0)
                || value.width.is_some() != value.height.is_some()
            {
                return Err(CatalogError::InvalidValue("camera dimensions are invalid"));
            }
            if value.renditions.len() > MAX_CATALOG_ENTRIES {
                return Err(CatalogError::TooManyEntries);
            }
            for rendition in &value.renditions {
                validate_name(rendition)?;
            }
            if let Some(source_kind) = &value.source_kind {
                validate_name(source_kind)?;
            }
            if let Some(frame_id) = &value.frame_id {
                validate_text(frame_id)?;
            }
            if let Some(source) = &value.source {
                validate_text(source)?;
            }
        }
        for value in &self.audio {
            validate_name(&value.name)?;
            validate_name(&value.track)?;
            validate_name(&value.codec)?;
            if value.sample_rate == 0 || !matches!(value.channels, 1 | 2) {
                return Err(CatalogError::InvalidValue(
                    "audio sample rate and channels are invalid",
                ));
            }
            if let Some(source_kind) = &value.source_kind {
                validate_name(source_kind)?;
            }
            if let Some(source) = &value.source {
                validate_text(source)?;
            }
        }
        for value in &self.qos_profiles {
            validate_text(value)?;
        }
        Ok(())
    }
}

fn validate_definition(value: &CatalogDefinition) -> Result<(), CatalogError> {
    if value.referenced_type_descriptions.len() > MAX_DEFINITION_FIELDS {
        return Err(CatalogError::TooManyFields);
    }
    validate_description(&value.type_description)?;
    for description in &value.referenced_type_descriptions {
        validate_description(description)?;
    }
    Ok(())
}

fn validate_description(value: &CatalogDescription) -> Result<(), CatalogError> {
    validate_name(&value.type_name)?;
    if value.fields.len() > MAX_DEFINITION_FIELDS {
        return Err(CatalogError::TooManyFields);
    }
    for field in &value.fields {
        validate_name(&field.name)?;
        validate_text(&field.field_type.nested_type_name)?;
    }
    Ok(())
}

fn validate_text(value: &str) -> Result<(), CatalogError> {
    if value.len() > MAX_CATALOG_TEXT {
        Err(CatalogError::TextTooLong)
    } else {
        Ok(())
    }
}

fn is_false(value: &bool) -> bool {
    !*value
}

fn validate_name(value: &str) -> Result<(), CatalogError> {
    if value.is_empty() {
        return Err(CatalogError::InvalidValue(
            "catalog names must not be empty",
        ));
    }
    validate_text(value)
}

fn validate_hash(value: &str) -> Result<(), CatalogError> {
    if value.len() != 71
        || !value.starts_with("RIHS01_")
        || !value[7..].bytes().all(|byte| byte.is_ascii_hexdigit())
    {
        return Err(CatalogError::InvalidHash);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validates_golden_catalog() {
        let bytes = include_bytes!("../../../tests/fixtures/ros_catalog/valid.json");
        assert!(CatalogDocument::from_json_bytes(bytes).is_ok());
    }

    #[test]
    fn camera_dimensions_come_in_pairs() {
        let bytes = include_bytes!("../../../tests/fixtures/ros_catalog/valid.json");
        let mut document: serde_json::Value = serde_json::from_slice(bytes).unwrap();
        document["cameras"][0]
            .as_object_mut()
            .unwrap()
            .remove("height");
        let bytes = serde_json::to_vec(&document).unwrap();
        assert!(CatalogDocument::from_json_bytes(&bytes).is_err());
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
    fn rejects_malformed_catalog_before_use() {
        let bytes = include_bytes!("../../../tests/fixtures/ros_catalog/malformed.json");
        assert!(CatalogDocument::from_json_bytes(bytes).is_err());
        assert!(matches!(
            CatalogDocument::from_json_bytes(&vec![b' '; MAX_CATALOG_BYTES + 1]),
            Err(CatalogError::TooLarge)
        ));
    }
}
