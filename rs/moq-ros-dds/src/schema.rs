//! Bounded schema discovery at the `$AMENT_PREFIX_PATH` boundary.

use crate::ros_schema;
use std::collections::BTreeMap;
use std::env;
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

const MAX_FILES: usize = 16_384;
const MAX_BYTES_PER_FILE: usize = 4 * 1024 * 1024;
const MAX_DEPTH: usize = 12;
const MAX_TYPE_NAME: usize = 512;

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SchemaEntry {
    pub type_name: String,
    pub source: PathBuf,
    pub definition: String,
    pub type_hash: String,
}

#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct SchemaCatalog {
    entries: BTreeMap<String, SchemaEntry>,
}

#[derive(Debug)]
pub enum SchemaError {
    InvalidTypeName,
    Io {
        path: PathBuf,
        source: std::io::Error,
    },
    TooManyFiles,
    TooLarge {
        path: PathBuf,
    },
    InvalidDefinition {
        path: PathBuf,
    },
    MissingTypeHash {
        path: PathBuf,
    },
}

impl fmt::Display for SchemaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidTypeName => f.write_str("invalid ROS type name"),
            Self::Io { path, source } => write!(f, "{}: {source}", path.display()),
            Self::TooManyFiles => f.write_str("AMENT schema file limit exceeded"),
            Self::TooLarge { path } => {
                write!(f, "{} exceeds the schema size limit", path.display())
            }
            Self::InvalidDefinition { path } => {
                write!(f, "invalid ROS definition in {}", path.display())
            }
            Self::MissingTypeHash { path } => {
                write!(f, "ROS definition in {} has no RIHS01 hash", path.display())
            }
        }
    }
}
impl std::error::Error for SchemaError {}

impl SchemaCatalog {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn from_env() -> Result<Self, SchemaError> {
        let value = env::var_os("AMENT_PREFIX_PATH").ok_or_else(|| SchemaError::Io {
            path: PathBuf::from("$AMENT_PREFIX_PATH"),
            source: std::io::Error::new(
                std::io::ErrorKind::NotFound,
                "environment variable is not set",
            ),
        })?;
        let mut catalog = Self::new();
        for prefix in value
            .to_str()
            .ok_or(SchemaError::InvalidTypeName)?
            .split(':')
            .filter(|part| !part.is_empty())
        {
            catalog.scan_prefix(Path::new(prefix))?;
        }
        Ok(catalog)
    }

    pub fn from_prefixes<I, P>(prefixes: I) -> Result<Self, SchemaError>
    where
        I: IntoIterator<Item = P>,
        P: AsRef<Path>,
    {
        let mut catalog = Self::new();
        for prefix in prefixes {
            catalog.scan_prefix(prefix.as_ref())?;
        }
        Ok(catalog)
    }

    pub fn scan_prefix(&mut self, prefix: &Path) -> Result<(), SchemaError> {
        let mut files = 0usize;
        self.scan_dir(prefix, 0, &mut files)
    }

    fn scan_dir(
        &mut self,
        path: &Path,
        depth: usize,
        files: &mut usize,
    ) -> Result<(), SchemaError> {
        if depth > MAX_DEPTH {
            return Ok(());
        }
        let entries = fs::read_dir(path).map_err(|source| SchemaError::Io {
            path: path.to_owned(),
            source,
        })?;
        for entry in entries {
            let entry = entry.map_err(|source| SchemaError::Io {
                path: path.to_owned(),
                source,
            })?;
            let entry_path = entry.path();
            let file_type = entry.file_type().map_err(|source| SchemaError::Io {
                path: entry_path.clone(),
                source,
            })?;
            if file_type.is_dir() {
                self.scan_dir(&entry_path, depth + 1, files)?;
                continue;
            }
            if !file_type.is_file() {
                continue;
            }
            let extension = entry_path.extension().and_then(|value| value.to_str());
            if !matches!(extension, Some("msg" | "idl")) {
                continue;
            }
            *files = files.saturating_add(1);
            if *files > MAX_FILES {
                return Err(SchemaError::TooManyFiles);
            }
            self.add_file(&entry_path)?;
        }
        Ok(())
    }

    fn add_file(&mut self, path: &Path) -> Result<(), SchemaError> {
        let metadata = fs::metadata(path).map_err(|source| SchemaError::Io {
            path: path.to_owned(),
            source,
        })?;
        if metadata.len() > MAX_BYTES_PER_FILE as u64 {
            return Err(SchemaError::TooLarge {
                path: path.to_owned(),
            });
        }
        let definition = fs::read_to_string(path).map_err(|source| SchemaError::Io {
            path: path.to_owned(),
            source,
        })?;
        let type_name = type_name_for_path(path).ok_or(SchemaError::InvalidDefinition {
            path: path.to_owned(),
        })?;
        let hash = if path.extension().and_then(|value| value.to_str()) == Some("idl") {
            ros_schema::hash_idl_text(&type_name, &definition, "")
        } else {
            ros_schema::hash_msg_text(&type_name, &definition)
        };
        if !valid_type_hash(&hash) {
            return Err(SchemaError::MissingTypeHash {
                path: path.to_owned(),
            });
        }
        self.entries.insert(
            type_name.clone(),
            SchemaEntry {
                type_name,
                source: path.to_owned(),
                definition,
                type_hash: hash,
            },
        );
        Ok(())
    }

    pub fn insert_msg(
        &mut self,
        type_name: &str,
        definition: &str,
    ) -> Result<&SchemaEntry, SchemaError> {
        validate_type_name(type_name)?;
        let hash = ros_schema::hash_msg_text(type_name, definition);

        if !valid_type_hash(&hash) {
            return Err(SchemaError::MissingTypeHash {
                path: PathBuf::from(type_name),
            });
        }
        let entry = SchemaEntry {
            type_name: type_name.to_owned(),
            source: PathBuf::new(),
            definition: definition.to_owned(),
            type_hash: hash,
        };
        self.entries.insert(type_name.to_owned(), entry);
        Ok(self.entries.get(type_name).expect("inserted entry"))
    }

    pub fn get(&self, type_name: &str) -> Option<&SchemaEntry> {
        self.entries.get(type_name)
    }
    pub fn iter(&self) -> impl Iterator<Item = &SchemaEntry> {
        self.entries.values()
    }
    pub fn len(&self) -> usize {
        self.entries.len()
    }
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

fn valid_type_hash(value: &str) -> bool {
    value.len() == 71
        && value.starts_with("RIHS01_")
        && value[7..].bytes().all(|byte| byte.is_ascii_hexdigit())
}

fn validate_type_name(type_name: &str) -> Result<(), SchemaError> {
    if type_name.is_empty()
        || type_name.len() > MAX_TYPE_NAME
        || type_name.split('/').count() != 3
        || type_name.split('/').any(|part| {
            part.is_empty()
                || part
                    .bytes()
                    .any(|byte| !(byte.is_ascii_alphanumeric() || byte == b'_'))
        })
    {
        return Err(SchemaError::InvalidTypeName);
    }
    Ok(())
}

fn type_name_for_path(path: &Path) -> Option<String> {
    let file = path.file_stem()?.to_str()?;
    let parent = path.parent()?;
    let kind = parent.file_name()?.to_str()?;
    if !matches!(kind, "msg" | "idl") {
        return None;
    }
    let package = parent.parent()?.file_name()?.to_str()?;
    let type_name = format!("{package}/{kind}/{file}");
    validate_type_name(&type_name).ok()?;
    Some(type_name)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inserts_and_hashes_msg_definition() {
        let mut catalog = SchemaCatalog::new();
        let entry = catalog
            .insert_msg("std_msgs/msg/String", "string data")
            .unwrap();
        assert_eq!(entry.type_hash.len(), 71);
        assert_eq!(catalog.len(), 1);
    }

    #[test]
    fn rejects_unbounded_type_names() {
        let mut catalog = SchemaCatalog::new();
        assert!(matches!(
            catalog.insert_msg("/bad", "string value"),
            Err(SchemaError::InvalidTypeName)
        ));
    }
}
