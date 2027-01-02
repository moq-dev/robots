//! Bounded schema discovery at the `$AMENT_PREFIX_PATH` boundary.

use crate::catalog::{CatalogAction, CatalogDefinition, CatalogService, CatalogType, TypeDocument};
use crate::{ros_catalog as core, ros_schema};
use std::collections::BTreeMap;
use std::env;
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

const MAX_FILES: usize = 16_384;
const MAX_BYTES_PER_FILE: usize = 4 * 1024 * 1024;
const MAX_DEPTH: usize = 12;

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SchemaEntry {
    pub type_name: String,
    pub source: PathBuf,
    pub definition: String,
    pub type_hash: String,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SchemaCatalog {
    index: core::SchemaIndex,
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
    TooManyCatalogTypes,
    TooLarge {
        path: PathBuf,
    },
    InvalidDefinition {
        path: PathBuf,
    },
    MissingTypeHash {
        path: PathBuf,
    },
    UnknownType(String),
    Compile {
        type_name: String,
        source: moq_ros_rattle::CdrError,
    },
}

impl fmt::Display for SchemaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidTypeName => f.write_str("invalid ROS type name"),
            Self::Io { path, source } => write!(f, "{}: {source}", path.display()),
            Self::TooManyFiles => f.write_str("AMENT schema file limit exceeded"),
            Self::TooManyCatalogTypes => f.write_str("ROS catalog type limit exceeded"),
            Self::TooLarge { path } => {
                write!(f, "{} exceeds the schema size limit", path.display())
            }
            Self::InvalidDefinition { path } => {
                write!(f, "invalid ROS definition in {}", path.display())
            }
            Self::MissingTypeHash { path } => {
                write!(f, "ROS definition in {} has no RIHS01 hash", path.display())
            }
            Self::UnknownType(type_name) => write!(f, "{type_name} is not installed"),
            Self::Compile { type_name, source } => {
                write!(f, "cannot compile {type_name}: {source}")
            }
        }
    }
}
impl std::error::Error for SchemaError {}

impl Default for SchemaCatalog {
    fn default() -> Self {
        Self {
            entries: BTreeMap::new(),
            index: core::schema_index(),
        }
    }
}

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
        Self::from_prefixes(
            value
                .to_str()
                .ok_or(SchemaError::InvalidTypeName)?
                .split(':')
                .filter(|part| !part.is_empty())
                .map(Path::new),
        )
    }

    pub fn from_prefixes<I, P>(prefixes: I) -> Result<Self, SchemaError>
    where
        I: IntoIterator<Item = P>,
        P: AsRef<Path>,
    {
        let mut files = BTreeMap::<String, (PathBuf, String)>::new();
        let mut count = 0usize;
        for prefix in prefixes {
            collect_files(prefix.as_ref(), 0, &mut count, &mut files)?;
        }
        Self::from_definitions(files)
    }

    /// Hash every definition against the complete set, so a type may reference
    /// a package that came from a different root.
    fn from_definitions(files: BTreeMap<String, (PathBuf, String)>) -> Result<Self, SchemaError> {
        let mut catalog = Self::new();
        let mut selected = Vec::new();
        for (type_name, (source, definition)) in files {
            let path = source.to_str().ok_or(SchemaError::InvalidTypeName)?;
            match core::index_source(&mut catalog.index, path, &type_name, &definition) {
                Ok(()) => selected.push((type_name, source, definition)),
                Err(core::SourceError::NoMatchingStruct) => {
                    eprintln!(
                        "warning: skipping {} with no struct for {type_name}",
                        source.display()
                    );
                }
                Err(_) => return Err(SchemaError::InvalidDefinition { path: source }),
            }
        }
        for (type_name, source, definition) in selected {
            let references = core::file_references(
                &catalog.index,
                source.to_str().ok_or(SchemaError::InvalidTypeName)?,
                &type_name,
            )
            .ok_or_else(|| SchemaError::InvalidDefinition {
                path: source.clone(),
            })?;
            let hash = match source.extension().and_then(|value| value.to_str()) {
                Some("srv") => ros_schema::hash_srv_text(&type_name, &definition, &references),
                Some("action") => {
                    ros_schema::hash_action_text(&type_name, &definition, &references)
                }
                Some("idl") => {
                    match ros_schema::hash_idl_text(&type_name, &definition, &references) {
                        Ok(hash) => hash,
                        Err(_) => return Err(SchemaError::InvalidDefinition { path: source }),
                    }
                }
                _ => {
                    ros_schema::hash_msg_with_references_text(&type_name, &definition, &references)
                }
            };
            let interface_without_whole_hash =
                matches!(
                    source.extension().and_then(|value| value.to_str()),
                    Some("srv" | "action")
                ) && match source.extension().and_then(|value| value.to_str()) {
                    Some("srv") => ros_schema::parse_srv_text(&type_name, &definition),
                    Some("action") => ros_schema::parse_action_text(&type_name, &definition),
                    _ => false,
                };
            if !valid_type_hash(&hash) && !interface_without_whole_hash {
                return Err(SchemaError::InvalidDefinition { path: source });
            }
            catalog.entries.insert(
                type_name.clone(),
                SchemaEntry {
                    type_name,
                    source,
                    definition,
                    type_hash: hash,
                },
            );
        }
        Ok(catalog)
    }

    /// Layer explicit schema roots over the current entries, later roots
    /// winning. Hashes are computed once, over the merged set: roots may depend
    /// on each other in any order, and overriding a nested type re-hashes its
    /// parents. The catalog is unchanged on error.
    pub fn scan_prefixes<I, P>(&mut self, prefixes: I) -> Result<(), SchemaError>
    where
        I: IntoIterator<Item = P>,
        P: AsRef<Path>,
    {
        let mut definitions = self
            .entries
            .iter()
            .map(|(name, entry)| {
                (
                    name.clone(),
                    (entry.source.clone(), entry.definition.clone()),
                )
            })
            .collect::<BTreeMap<_, _>>();
        let mut count = 0usize;
        for prefix in prefixes {
            let mut files = BTreeMap::new();
            collect_files(prefix.as_ref(), 0, &mut count, &mut files)?;
            definitions.extend(files);
        }
        *self = Self::from_definitions(definitions)?;
        Ok(())
    }

    pub fn insert_msg(
        &mut self,
        type_name: &str,
        definition: &str,
    ) -> Result<&SchemaEntry, SchemaError> {
        if !core::valid_type_name(type_name) {
            return Err(SchemaError::InvalidTypeName);
        }
        let mut definitions = self
            .entries
            .iter()
            .map(|(name, entry)| {
                (
                    name.clone(),
                    (entry.source.clone(), entry.definition.clone()),
                )
            })
            .collect::<BTreeMap<_, _>>();
        definitions.insert(
            type_name.to_owned(),
            (PathBuf::new(), definition.to_owned()),
        );
        *self = Self::from_definitions(definitions)?;
        self.entries
            .get(type_name)
            .ok_or_else(|| SchemaError::InvalidDefinition {
                path: PathBuf::from(type_name),
            })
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

    /// Compile one discovered message schema (`.msg` or `.idl`) for repeated
    /// media boundary conversion. The descriptor is bounded by the same parser
    /// used for catalog generation. Service and action wrappers are unknown types.
    pub fn compiled(&self, type_name: &str) -> Result<moq_ros_rattle::CompiledSchema, SchemaError> {
        let entry = self
            .entries
            .get(type_name)
            .ok_or_else(|| SchemaError::UnknownType(type_name.to_owned()))?;
        let definition = core::definition(&self.index, type_name).ok_or_else(|| {
            SchemaError::InvalidDefinition {
                path: entry.source.clone(),
            }
        })?;
        let references = self.references(type_name, &definition)?;
        moq_ros_rattle::CompiledSchema::new(type_name, &definition, &references).map_err(|source| {
            SchemaError::Compile {
                type_name: type_name.to_owned(),
                source,
            }
        })
    }
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// The ROS action protocol uses three independently hashed wrapper types.
    /// Feed the generated interface declarations to the same Rattle entrypoints
    /// as regular AMENT definitions. No peer-supplied hash enters the index.
    pub fn endpoint_hashes(&self) -> BTreeMap<String, String> {
        let mut hashes = self
            .iter()
            .filter(|e| valid_type_hash(&e.type_hash))
            .map(|e| (e.type_name.clone(), e.type_hash.clone()))
            .collect::<BTreeMap<_, _>>();
        for entry in self
            .iter()
            .filter(|e| e.type_name.contains("/action/") && !is_idl(&e.source))
        {
            let base = &entry.type_name;
            for (suffix, part) in [
                ("SendGoal", ros_schema::ActionPart::SendGoal),
                ("GetResult", ros_schema::ActionPart::GetResult),
                ("FeedbackMessage", ros_schema::ActionPart::FeedbackMessage),
            ] {
                let Ok(deps) =
                    ros_schema::action_part_dependencies_text(base, &entry.definition, part)
                else {
                    continue;
                };
                let name = format!("{base}_{suffix}");
                let Some(refs) = core::references_for_deps(&self.index, &name, &deps) else {
                    continue;
                };
                let hash = ros_schema::action_part_hash_text(base, &entry.definition, &refs, part);
                if valid_type_hash(&hash) {
                    hashes.insert(name, hash);
                }
            }
        }
        hashes
    }

    /// Return service definitions and the RIHS01 hashes of their request and
    /// response messages.  Service discovery uses these values to advertise
    /// the wire contract without a YAML allowlist.
    pub fn services(&self) -> Vec<CatalogService> {
        self.entries
            .values()
            .filter(|entry| entry.type_name.contains("/srv/") && !is_idl(&entry.source))
            .filter_map(|entry| {
                let base = entry.type_name.as_str();
                let req_deps = ros_schema::srv_part_dependencies_text(
                    base,
                    &entry.definition,
                    ros_schema::SrvPart::Request,
                )
                .ok()?;
                let resp_deps = ros_schema::srv_part_dependencies_text(
                    base,
                    &entry.definition,
                    ros_schema::SrvPart::Response,
                )
                .ok()?;
                let service_name = base.replace("/srv/", "/");
                let package = base.split('/').next()?;
                let name = base.rsplit('/').next()?;
                let request_name = format!("{package}/srv/{name}_Request");
                let response_name = format!("{package}/srv/{name}_Response");
                let request_refs =
                    core::references_for_deps(&self.index, &request_name, &req_deps)?;
                let response_refs =
                    core::references_for_deps(&self.index, &response_name, &resp_deps)?;
                let request_hash = ros_schema::srv_part_hash_text(
                    base,
                    &entry.definition,
                    &request_refs,
                    ros_schema::SrvPart::Request,
                );
                let response_hash = ros_schema::srv_part_hash_text(
                    base,
                    &entry.definition,
                    &response_refs,
                    ros_schema::SrvPart::Response,
                );
                if request_hash.is_empty() || response_hash.is_empty() {
                    return None;
                }
                Some(CatalogService {
                    name: service_name,
                    request_type: request_name,
                    response_type: response_name,
                    request_hash,
                    response_hash,
                })
            })
            .collect()
    }

    /// Return action goal, result, and feedback message contracts.
    pub fn actions(&self) -> Vec<CatalogAction> {
        self.entries
            .values()
            .filter(|entry| entry.type_name.contains("/action/") && !is_idl(&entry.source))
            .filter_map(|entry| {
                let goal_deps = ros_schema::action_part_dependencies_text(
                    &entry.type_name,
                    &entry.definition,
                    ros_schema::ActionPart::Goal,
                )
                .ok()?;
                let result_deps = ros_schema::action_part_dependencies_text(
                    &entry.type_name,
                    &entry.definition,
                    ros_schema::ActionPart::Result,
                )
                .ok()?;
                let feedback_deps = ros_schema::action_part_dependencies_text(
                    &entry.type_name,
                    &entry.definition,
                    ros_schema::ActionPart::Feedback,
                )
                .ok()?;
                let base = entry
                    .type_name
                    .strip_suffix("_Goal")
                    .or_else(|| entry.type_name.strip_suffix("_Result"))
                    .or_else(|| entry.type_name.strip_suffix("_Feedback"))
                    .unwrap_or(&entry.type_name);
                let base = base.strip_suffix("_Action").unwrap_or(base);
                let package = base.split('/').next()?;
                let name = base.rsplit('/').next()?;
                let action_name = base.replace("/action/", "/");
                let goal_name = format!("{package}/action/{name}_Goal");
                let result_name = format!("{package}/action/{name}_Result");
                let feedback_name = format!("{package}/action/{name}_Feedback");
                let goal_refs = core::references_for_deps(&self.index, &goal_name, &goal_deps)?;
                let result_refs =
                    core::references_for_deps(&self.index, &result_name, &result_deps)?;
                let feedback_refs =
                    core::references_for_deps(&self.index, &feedback_name, &feedback_deps)?;
                let goal_hash = ros_schema::action_part_hash_text(
                    &entry.type_name,
                    &entry.definition,
                    &goal_refs,
                    ros_schema::ActionPart::Goal,
                );
                let result_hash = ros_schema::action_part_hash_text(
                    &entry.type_name,
                    &entry.definition,
                    &result_refs,
                    ros_schema::ActionPart::Result,
                );
                let feedback_hash = ros_schema::action_part_hash_text(
                    &entry.type_name,
                    &entry.definition,
                    &feedback_refs,
                    ros_schema::ActionPart::Feedback,
                );
                if goal_hash.is_empty() || result_hash.is_empty() || feedback_hash.is_empty() {
                    return None;
                }
                Some(CatalogAction {
                    name: action_name,
                    goal_type: goal_name,
                    result_type: result_name,
                    feedback_type: feedback_name,
                    goal_hash,
                    result_hash,
                    feedback_hash,
                })
            })
            .collect()
    }

    /// Materialize one standalone `TypeDocument` for a `/msg/`, `/srv/*_{Request,Response}`,
    /// or `/action/*_{Goal,Result,Feedback}` type name.
    pub fn type_document(&self, type_name: &str) -> Result<Option<TypeDocument>, SchemaError> {
        if let Some(entry) = self.entries.get(type_name)
            && entry.type_name.contains("/msg/")
        {
            let source = core::definition(&self.index, &entry.type_name).ok_or_else(|| {
                SchemaError::InvalidDefinition {
                    path: entry.source.clone(),
                }
            })?;
            let references = self.references(&entry.type_name, &source)?;
            let text = ros_schema::canonical_json_with_references_text(
                &entry.type_name,
                &source,
                &references,
            );
            if text.is_empty() {
                return Err(SchemaError::InvalidDefinition {
                    path: entry.source.clone(),
                });
            }
            let definition: CatalogDefinition =
                serde_json::from_str(&text).map_err(|_| SchemaError::InvalidDefinition {
                    path: entry.source.clone(),
                })?;
            return Ok(Some(TypeDocument {
                version: 1,
                type_name: entry.type_name.clone(),
                type_hash: entry.type_hash.clone(),
                definition,
            }));
        }
        if let Some((base, part)) = type_name
            .strip_suffix("_Request")
            .map(|b| (b, ros_schema::SrvPart::Request))
            .or_else(|| {
                type_name
                    .strip_suffix("_Response")
                    .map(|b| (b, ros_schema::SrvPart::Response))
            })
            && base.contains("/srv/")
            && let Some(entry) = self.entries.get(base)
            && !is_idl(&entry.source)
        {
            let Ok(deps) =
                ros_schema::srv_part_dependencies_text(&entry.type_name, &entry.definition, part)
            else {
                return Ok(None);
            };
            let refs = self.references_for_deps(type_name, &deps)?;
            let text = ros_schema::srv_part_canonical_json_text(
                &entry.type_name,
                &entry.definition,
                &refs,
                part,
            );
            if text.is_empty() {
                return Ok(None);
            }
            let definition =
                serde_json::from_str(&text).map_err(|_| SchemaError::InvalidDefinition {
                    path: entry.source.clone(),
                })?;
            let type_hash =
                ros_schema::srv_part_hash_text(&entry.type_name, &entry.definition, &refs, part);
            return Ok(Some(TypeDocument {
                version: 1,
                type_name: type_name.to_owned(),
                type_hash,
                definition,
            }));
        }
        if let Some((base, part)) = type_name
            .strip_suffix("_Goal")
            .map(|b| (b, ros_schema::ActionPart::Goal))
            .or_else(|| {
                type_name
                    .strip_suffix("_Result")
                    .map(|b| (b, ros_schema::ActionPart::Result))
            })
            .or_else(|| {
                type_name
                    .strip_suffix("_Feedback")
                    .map(|b| (b, ros_schema::ActionPart::Feedback))
            })
            && base.contains("/action/")
            && let Some(entry) = self.entries.get(base)
            && !is_idl(&entry.source)
        {
            let Ok(deps) = ros_schema::action_part_dependencies_text(
                &entry.type_name,
                &entry.definition,
                part,
            ) else {
                return Ok(None);
            };
            let refs = self.references_for_deps(type_name, &deps)?;
            let text = ros_schema::action_part_canonical_json_text(
                &entry.type_name,
                &entry.definition,
                &refs,
                part,
            );
            if text.is_empty() {
                return Ok(None);
            }
            let definition =
                serde_json::from_str(&text).map_err(|_| SchemaError::InvalidDefinition {
                    path: entry.source.clone(),
                })?;
            let type_hash =
                ros_schema::action_part_hash_text(&entry.type_name, &entry.definition, &refs, part);
            return Ok(Some(TypeDocument {
                version: 1,
                type_name: type_name.to_owned(),
                type_hash,
                definition,
            }));
        }
        Ok(None)
    }

    /// Materialize request/response and action wrapper message definitions for
    /// catalog clients that do not have a ROS installation available.
    pub fn catalog_rpc_types_for(&self, roots: &[String]) -> Result<Vec<CatalogType>, SchemaError> {
        let mut result = Vec::new();
        for entry in self.entries.values() {
            if is_idl(&entry.source) {
                continue;
            }
            if !roots.iter().any(|root| {
                root.strip_suffix("_Request")
                    .or_else(|| root.strip_suffix("_Response"))
                    .or_else(|| root.strip_suffix("_Goal"))
                    .or_else(|| root.strip_suffix("_Result"))
                    .or_else(|| root.strip_suffix("_Feedback"))
                    == Some(entry.type_name.as_str())
            }) {
                continue;
            }
            let Some(name) = entry.type_name.rsplit('/').next() else {
                continue;
            };
            let head = entry
                .type_name
                .rsplit_once('/')
                .map(|(head, _)| head)
                .unwrap_or_default();
            if entry.type_name.contains("/srv/") {
                for (suffix, part) in [
                    ("_Request", ros_schema::SrvPart::Request),
                    ("_Response", ros_schema::SrvPart::Response),
                ] {
                    let Ok(deps) = ros_schema::srv_part_dependencies_text(
                        &entry.type_name,
                        &entry.definition,
                        part,
                    ) else {
                        continue;
                    };
                    let type_name = format!("{head}/{name}{suffix}");
                    let refs = self.references_for_deps(&type_name, &deps)?;
                    let text = ros_schema::srv_part_canonical_json_text(
                        &entry.type_name,
                        &entry.definition,
                        &refs,
                        part,
                    );
                    if text.is_empty() {
                        continue;
                    }
                    let definition = serde_json::from_str(&text).map_err(|_| {
                        SchemaError::InvalidDefinition {
                            path: entry.source.clone(),
                        }
                    })?;
                    let type_hash = ros_schema::srv_part_hash_text(
                        &entry.type_name,
                        &entry.definition,
                        &refs,
                        part,
                    );
                    result.push(CatalogType {
                        type_name,
                        type_hash,
                        definition,
                    });
                }
            } else if entry.type_name.contains("/action/") {
                for (suffix, part) in [
                    ("_Goal", ros_schema::ActionPart::Goal),
                    ("_Result", ros_schema::ActionPart::Result),
                    ("_Feedback", ros_schema::ActionPart::Feedback),
                ] {
                    let Ok(deps) = ros_schema::action_part_dependencies_text(
                        &entry.type_name,
                        &entry.definition,
                        part,
                    ) else {
                        continue;
                    };
                    let type_name = format!("{head}/{name}{suffix}");
                    let refs = self.references_for_deps(&type_name, &deps)?;
                    let text = ros_schema::action_part_canonical_json_text(
                        &entry.type_name,
                        &entry.definition,
                        &refs,
                        part,
                    );
                    if text.is_empty() {
                        continue;
                    }
                    let definition = serde_json::from_str(&text).map_err(|_| {
                        SchemaError::InvalidDefinition {
                            path: entry.source.clone(),
                        }
                    })?;
                    let type_hash = ros_schema::action_part_hash_text(
                        &entry.type_name,
                        &entry.definition,
                        &refs,
                        part,
                    );
                    result.push(CatalogType {
                        type_name,
                        type_hash,
                        definition,
                    });
                }
            }
        }
        Ok(result)
    }

    /// Materialize the proven RIHS01 TypeDescription documents needed by the
    /// supplied message roots (`.msg` or `.idl`). Service and action wrapper
    /// definitions remain represented by their topic hashes and can be added
    /// when their wire tracks are enabled.
    pub fn catalog_types_for<I, S>(&self, roots: I) -> Result<Vec<CatalogType>, SchemaError>
    where
        I: IntoIterator<Item = S>,
        S: AsRef<str>,
    {
        let mut wanted = std::collections::BTreeSet::new();
        for root in roots {
            let name = root.as_ref();
            let Some(entry) = self.entries.get(name) else {
                continue;
            };
            wanted.insert(name.to_owned());
            // The core already returned the complete transitive closure.
            let refs = core::file_references(
                &self.index,
                entry.source.to_str().ok_or(SchemaError::InvalidTypeName)?,
                name,
            )
            .ok_or_else(|| SchemaError::InvalidDefinition {
                path: entry.source.clone(),
            })?;
            for record in refs.split("\n===\n") {
                if let Some((ty, _)) = record.split_once('\n') {
                    wanted.insert(ty.to_owned());
                }
            }
        }
        let mut types = Vec::new();
        for entry in self.entries.values() {
            if !wanted.contains(&entry.type_name) || !entry.type_name.contains("/msg/") {
                continue;
            }
            if types.len() >= crate::catalog::MAX_CATALOG_ENTRIES {
                return Err(SchemaError::TooManyCatalogTypes);
            }
            let source = core::definition(&self.index, &entry.type_name).ok_or_else(|| {
                SchemaError::InvalidDefinition {
                    path: entry.source.clone(),
                }
            })?;
            let references = self.references(&entry.type_name, &source)?;
            let text = ros_schema::canonical_json_with_references_text(
                &entry.type_name,
                &source,
                &references,
            );
            if text.is_empty() {
                return Err(SchemaError::InvalidDefinition {
                    path: entry.source.clone(),
                });
            }
            let definition: CatalogDefinition =
                serde_json::from_str(&text).map_err(|_| SchemaError::InvalidDefinition {
                    path: entry.source.clone(),
                })?;
            types.push(CatalogType {
                type_name: entry.type_name.clone(),
                type_hash: entry.type_hash.clone(),
                definition,
            });
        }
        Ok(types)
    }

    fn references(&self, name: &str, source: &str) -> Result<String, SchemaError> {
        core::references_for(&self.index, name, source).ok_or_else(|| {
            SchemaError::InvalidDefinition {
                path: PathBuf::from(name),
            }
        })
    }

    fn references_for_deps(&self, name: &str, deps: &str) -> Result<String, SchemaError> {
        core::references_for_deps(&self.index, name, deps).ok_or_else(|| {
            SchemaError::InvalidDefinition {
                path: PathBuf::from(name),
            }
        })
    }
}

fn is_idl(path: &Path) -> bool {
    path.extension().and_then(|value| value.to_str()) == Some("idl")
}

fn collect_files(
    path: &Path,
    depth: usize,
    count: &mut usize,
    files: &mut BTreeMap<String, (PathBuf, String)>,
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
        let metadata = match fs::metadata(&entry_path) {
            Ok(metadata) => metadata,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
                if matches!(
                    entry_path.extension().and_then(|value| value.to_str()),
                    Some("msg" | "srv" | "action" | "idl")
                ) {
                    eprintln!(
                        "moq-ros-dds: skipping dangling schema link {}",
                        entry_path.display()
                    );
                }
                continue;
            }
            Err(source) => {
                return Err(SchemaError::Io {
                    path: entry_path.clone(),
                    source,
                });
            }
        };
        if metadata.is_dir() {
            collect_files(&entry_path, depth + 1, count, files)?;
            continue;
        }
        if !metadata.is_file() {
            continue;
        }
        if !matches!(
            entry_path.extension().and_then(|value| value.to_str()),
            Some("msg" | "srv" | "action" | "idl")
        ) {
            continue;
        }
        *count = count.saturating_add(1);
        if *count > MAX_FILES {
            return Err(SchemaError::TooManyFiles);
        }
        let Some(type_name) = type_name_for_path(&entry_path) else {
            continue;
        };
        if metadata.len() > MAX_BYTES_PER_FILE as u64 {
            return Err(SchemaError::TooLarge { path: entry_path });
        }
        let definition = fs::read_to_string(&entry_path).map_err(|source| SchemaError::Io {
            path: entry_path.clone(),
            source,
        })?;
        match files.entry(type_name) {
            std::collections::btree_map::Entry::Vacant(slot) => {
                slot.insert((entry_path, definition));
            }
            std::collections::btree_map::Entry::Occupied(mut slot)
                if core::prefer_source(
                    slot.get().0.to_str().ok_or(SchemaError::InvalidTypeName)?,
                    entry_path.to_str().ok_or(SchemaError::InvalidTypeName)?,
                ) =>
            {
                slot.insert((entry_path, definition));
            }
            std::collections::btree_map::Entry::Occupied(_) => {}
        }
    }
    Ok(())
}

fn valid_type_hash(value: &str) -> bool {
    crate::ros_bridge::valid_hash(value.as_bytes())
}

fn type_name_for_path(path: &Path) -> Option<String> {
    core::type_name_for_path(path.to_str()?)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn skips_unmatched_service_idl_but_loads_other_definitions() {
        let service = PathBuf::from("pkg/srv/Foo.idl");
        let idl = "module pkg { module srv { struct Foo_Request { long a; }; struct Foo_Response { boolean ok; }; }; };";
        let wrapper = type_name_for_path(&service).unwrap();
        assert_eq!(wrapper, "pkg/srv/Foo");
        for (name, msg) in [
            ("pkg/srv/Foo_Request", "int32 a"),
            ("pkg/srv/Foo_Response", "bool ok"),
        ] {
            assert_eq!(
                ros_schema::hash_idl_text(name, idl, "").unwrap(),
                ros_schema::hash_msg_with_references_text(name, msg, "")
            );
        }
        let catalog = SchemaCatalog::from_definitions(BTreeMap::from([
            (wrapper.clone(), (service, idl.into())),
            (
                "pkg/msg/Before".into(),
                ("pkg/msg/Before.msg".into(), "bool ok".into()),
            ),
            (
                "pkg/srv/Other".into(),
                (
                    "pkg/srv/Other.idl".into(),
                    "struct Other { long a; };".into(),
                ),
            ),
        ]))
        .unwrap();
        assert!(catalog.get(&wrapper).is_none());
        for (name, msg) in [("pkg/msg/Before", "bool ok"), ("pkg/srv/Other", "int32 a")] {
            assert_eq!(
                catalog.get(name).unwrap().type_hash,
                ros_schema::hash_msg_with_references_text(name, msg, "")
            );
        }
    }

    #[test]
    fn idl_dependencies_come_from_the_selected_struct() {
        let point = "float64 x";
        let other = "struct Other {\ngeometry_msgs::msg::Point point;\n};\n";
        for (foo, msg, references) in [
            ("struct Foo { long value; };", "int32 value", ""),
            (
                "struct Foo { sequence<geometry_msgs::msg::Point> points; };",
                "geometry_msgs/Point[] points",
                "geometry_msgs/msg/Point\nfloat64 x",
            ),
        ] {
            for idl in [format!("{other}{foo}"), format!("{foo}\n{other}")] {
                let catalog = SchemaCatalog::from_definitions(BTreeMap::from([
                    ("pkg/msg/Foo".into(), ("pkg/msg/Foo.idl".into(), idl)),
                    (
                        "geometry_msgs/msg/Point".into(),
                        ("geometry_msgs/msg/Point.msg".into(), point.into()),
                    ),
                ]))
                .unwrap();
                let expected =
                    ros_schema::hash_msg_with_references_text("pkg/msg/Foo", msg, references);
                assert!(valid_type_hash(&expected));
                assert_eq!(catalog.get("pkg/msg/Foo").unwrap().type_hash, expected);
            }
        }
    }

    #[test]
    fn idl_char_survives_workspace_hashing_and_catalog_construction() {
        let catalog = SchemaCatalog::from_definitions(BTreeMap::from([
            (
                "pkg/msg/Foo".into(),
                (
                    "pkg/msg/Foo.idl".into(),
                    include_str!("../../../tests/fixtures/ros_catalog/characters/pkg/msg/Foo.idl")
                        .into(),
                ),
            ),
            (
                "pkg/msg/Parent".into(),
                (
                    "pkg/msg/Parent.msg".into(),
                    include_str!(
                        "../../../tests/fixtures/ros_catalog/characters/pkg/msg/Parent.msg"
                    )
                    .into(),
                ),
            ),
        ]))
        .unwrap();
        let types = catalog.catalog_types_for(["pkg/msg/Parent"]).unwrap();
        // Independent REP-2011 documents and SHA-256 of Python json.dumps.
        let expected: Vec<CatalogType> = serde_json::from_str(include_str!(
            "../../../tests/fixtures/ros_catalog/characters/types.json"
        ))
        .unwrap();
        assert_eq!(types, expected);
        let schema = catalog.compiled("pkg/msg/Parent").unwrap();
        let value = r#"{"child":{"value":255,"fixed":[0,128],"data":[42]},"legacy":3}"#;
        assert_eq!(
            schema.decode(&schema.encode(value).unwrap()).unwrap(),
            value
        );
    }

    #[test]
    fn matching_idl_errors_still_abort_discovery() {
        for idl in [
            "struct Foo {}; struct Foo {};",
            "struct Foo { long; };",
            "struct Foo { long a;",
        ] {
            let source = PathBuf::from("pkg/msg/Foo.idl");
            let files = BTreeMap::from([("pkg/msg/Foo".into(), (source.clone(), idl.into()))]);
            assert!(
                matches!(SchemaCatalog::from_definitions(files), Err(SchemaError::InvalidDefinition { path }) if path == source)
            );
        }
    }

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

    #[test]
    fn resolves_unqualified_nested_types_in_their_own_package() {
        let mut definitions = BTreeMap::new();
        definitions.insert(
            "tf2_msgs/msg/TFMessage".into(),
            (
                PathBuf::new(),
                "geometry_msgs/TransformStamped[] transforms".into(),
            ),
        );
        definitions.insert(
            "geometry_msgs/msg/TransformStamped".into(),
            (PathBuf::new(), "Transform transform".into()),
        );
        definitions.insert(
            "geometry_msgs/msg/Transform".into(),
            (PathBuf::new(), "Vector3 translation".into()),
        );
        definitions.insert(
            "geometry_msgs/msg/Vector3".into(),
            (PathBuf::new(), "float64 x".into()),
        );

        let catalog = SchemaCatalog::from_definitions(definitions).unwrap();
        let references = catalog
            .references(
                "tf2_msgs/msg/TFMessage",
                "geometry_msgs/TransformStamped[] transforms",
            )
            .unwrap();
        assert_eq!(
            references,
            "geometry_msgs/msg/Vector3\nfloat64 x\n===\ngeometry_msgs/msg/Transform\nVector3 translation\n===\ngeometry_msgs/msg/TransformStamped\nTransform transform"
        );
    }

    #[test]
    fn parses_service_definition() {
        assert!(ros_schema::parse_srv_text(
            "std_srvs/srv/SetBool",
            "bool data # e.g. for hardware enabling / disabling\n---\nbool success\nstring message\n",
        ));
    }

    #[test]
    fn resolve_references_excludes_service_and_action_entries() {
        let mut definitions = BTreeMap::new();
        definitions.insert(
            "example/msg/Root".into(),
            (PathBuf::new(), "example/Child child".into()),
        );
        definitions.insert(
            "example/msg/Child".into(),
            (PathBuf::new(), "string value".into()),
        );
        definitions.insert(
            "example/srv/Child".into(),
            (
                PathBuf::from("example/srv/Child.srv"),
                "string value\n---\nstring result".into(),
            ),
        );
        let catalog = SchemaCatalog::from_definitions(definitions).unwrap();
        let refs = catalog
            .references("example/msg/Root", "example/Child child")
            .unwrap();
        assert_eq!(refs, "example/msg/Child\nstring value");
    }

    #[test]
    fn schema_roots_resolve_each_other_in_any_order() {
        let base = env::temp_dir().join(format!("moq-ros-schema-roots-{}", std::process::id()));
        let status = base.join("a/my_msgs/msg");
        let header = base.join("b/std_msgs/msg");
        let overlay = base.join("c/std_msgs/msg");
        for (dir, file, text) in [
            (&status, "Status.msg", "std_msgs/Header header\n"),
            (&header, "Header.msg", "string frame_id\n"),
            (&overlay, "Header.msg", "string frame_id\nuint32 seq\n"),
        ] {
            fs::create_dir_all(dir).unwrap();
            fs::write(dir.join(file), text).unwrap();
        }
        let scan = |roots: &[&str]| {
            let mut catalog = SchemaCatalog::new();
            let result = catalog.scan_prefixes(roots.iter().map(|root| base.join(root)));
            (catalog, result)
        };
        let hash = |catalog: &SchemaCatalog| {
            let entry = catalog.get("my_msgs/msg/Status").unwrap();
            entry.type_hash.clone()
        };

        let (forward, result) = scan(&["a", "b"]);
        result.unwrap();
        let (backward, result) = scan(&["b", "a"]);
        result.unwrap();
        assert_eq!(hash(&forward), hash(&backward));

        // Overriding only the nested type must re-hash its parent.
        let mut overlaid = forward.clone();
        overlaid.scan_prefixes([base.join("c")]).unwrap();
        assert_ne!(hash(&forward), hash(&overlaid));

        // A dependency missing from every root still fails, changing nothing.
        let (missing, result) = scan(&["a"]);
        assert!(matches!(result, Err(SchemaError::InvalidDefinition { .. })));
        assert!(missing.is_empty());
        fs::remove_dir_all(&base).unwrap();
    }

    #[test]
    fn keeps_srv_and_action_interfaces_when_whole_hash_is_unavailable() {
        let root = std::env::temp_dir().join(format!("moq-ros-schema-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(root.join("demo/srv")).unwrap();
        fs::create_dir_all(root.join("demo/action")).unwrap();
        fs::write(root.join("demo/srv/Reset.srv"), "---\n").unwrap();
        fs::write(
            root.join("demo/action/Spin.action"),
            "float32 turns\n---\n---\n",
        )
        .unwrap();
        let catalog = SchemaCatalog::from_prefixes([&root]).unwrap();
        assert!(
            catalog
                .services()
                .iter()
                .any(|service| service.name == "demo/Reset")
        );
        assert!(
            catalog
                .actions()
                .iter()
                .any(|action| action.name == "demo/Spin")
        );
        let _ = fs::remove_dir_all(root);
    }

    #[test]
    fn idl_only_messages_with_char_and_nested_idl_work_end_to_end() {
        let root = std::env::temp_dir().join(format!("moq-ros-idl-only-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(root.join("demo/msg")).unwrap();
        fs::write(
            root.join("demo/msg/Leaf.idl"),
            "module demo { module msg { typedef\tstring<8>\nTag[2]; struct Leaf { char letter; Tag tags; }; }; };",
        )
        .unwrap();
        fs::write(
            root.join("demo/msg/Envelope.idl"),
            "module demo { module msg { struct Envelope { demo::msg::Leaf leaf; sequence<char, 4> flags; }; }; };",
        )
        .unwrap();

        let catalog = SchemaCatalog::from_prefixes([&root]).unwrap();
        let entry = catalog.get("demo/msg/Envelope").unwrap();
        let compiled = catalog.compiled("demo/msg/Envelope").unwrap();
        let json = r#"{"leaf":{"letter":65,"tags":["ab","cd"]},"flags":[1,2]}"#;
        let frame = compiled.encode(json).unwrap();
        assert_eq!(compiled.decode(&frame).unwrap(), json);

        let types = catalog.catalog_types_for(["demo/msg/Envelope"]).unwrap();
        let envelope = types
            .iter()
            .find(|t| t.type_name == "demo/msg/Envelope")
            .unwrap();
        assert_eq!(envelope.type_hash, entry.type_hash);
        let td_json = serde_json::to_string(&envelope.definition).unwrap();
        assert_eq!(
            moq_ros_rattle::ros_cdr::hash_type_description(&td_json).unwrap(),
            entry.type_hash
        );
        // Verify IDL char (type_id = 13 / 109) is preserved in the catalog TypeDescription.
        assert_eq!(
            envelope.definition.type_description.fields[1]
                .field_type
                .type_id,
            109
        );
        assert_eq!(
            envelope.definition.referenced_type_descriptions[0].fields[0]
                .field_type
                .type_id,
            13
        );
        let _ = fs::remove_dir_all(root);
    }

    #[test]
    fn loads_humble_generated_srv_msg_files_and_direct_srv_action_inserts() {
        let root = std::env::temp_dir().join(format!("moq-ros-humble-srv-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(root.join("pkg/msg")).unwrap();
        fs::create_dir_all(root.join("pkg/srv")).unwrap();
        fs::write(root.join("pkg/msg/Item.msg"), "uint32 id\n").unwrap();
        fs::write(
            root.join("pkg/srv/Foo.srv"),
            "pkg/Item item\n---\nbool ok\n",
        )
        .unwrap();
        fs::write(root.join("pkg/srv/Foo_Request.msg"), "pkg/Item item\n").unwrap();
        fs::write(root.join("pkg/srv/Foo_Response.msg"), "bool ok\n").unwrap();

        let mut catalog = SchemaCatalog::from_prefixes([&root]).unwrap();
        assert!(catalog.get("pkg/srv/Foo").is_some());
        assert_eq!(
            catalog.get("pkg/srv/Foo_Request").unwrap().type_hash,
            ros_schema::hash_msg_with_references_text(
                "pkg/srv/Foo_Request",
                "pkg/Item item\n",
                "pkg/msg/Item\nuint32 id\n"
            )
        );
        assert_eq!(
            catalog.get("pkg/srv/Foo_Response").unwrap().type_hash,
            ros_schema::hash_msg_with_references_text("pkg/srv/Foo_Response", "bool ok\n", "")
        );
        let direct_req = catalog
            .insert_msg("std_srvs/srv/SetBool_Request", "bool data\n")
            .unwrap();
        assert_eq!(
            direct_req.type_hash,
            ros_schema::hash_msg_with_references_text(
                "std_srvs/srv/SetBool_Request",
                "bool data\n",
                ""
            )
        );
        let direct_goal = catalog
            .insert_msg("example/action/Go_Goal", "float32 x\n")
            .unwrap();
        assert_eq!(
            direct_goal.type_hash,
            ros_schema::hash_msg_with_references_text("example/action/Go_Goal", "float32 x\n", "")
        );
        let _ = fs::remove_dir_all(root);
    }
}
