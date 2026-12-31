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

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogDocument {
    pub version: u8,
    pub types: Vec<CatalogType>,
    pub topics: Vec<CatalogTopic>,
    pub services: Vec<CatalogService>,
    pub actions: Vec<CatalogAction>,
    pub cameras: Vec<CatalogCamera>,
    pub qos_profiles: Vec<String>,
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
    #[serde(default)]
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
    #[serde(default)]
    pub track: String,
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
    #[serde(default)]
    pub track: String,
}

#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CatalogCamera {
    pub name: String,
    pub track: String,
    pub codec: String,
    pub width: u32,
    pub height: u32,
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
        if self.types.len() > MAX_CATALOG_ENTRIES
            || self.topics.len() > MAX_CATALOG_ENTRIES
            || self.services.len() > MAX_CATALOG_ENTRIES
            || self.actions.len() > MAX_CATALOG_ENTRIES
            || self.cameras.len() > MAX_CATALOG_ENTRIES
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
            if value.width == 0 || value.height == 0 {
                return Err(CatalogError::InvalidValue(
                    "camera dimensions must be non-zero",
                ));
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
    fn rejects_malformed_catalog_before_use() {
        let bytes = include_bytes!("../../../tests/fixtures/ros_catalog/malformed.json");
        assert!(CatalogDocument::from_json_bytes(bytes).is_err());
        assert!(matches!(
            CatalogDocument::from_json_bytes(&vec![b' '; MAX_CATALOG_BYTES + 1]),
            Err(CatalogError::TooLarge)
        ));
    }
}
