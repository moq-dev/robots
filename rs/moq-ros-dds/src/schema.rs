//! Bounded schema discovery at the `$AMENT_PREFIX_PATH` boundary.

use crate::catalog::{CatalogAction, CatalogDefinition, CatalogService, CatalogType};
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
        let definitions = files.clone();
        for (type_name, (source, definition)) in files {
            // rosidl adds these dependencies to generated service events and
            // action wrappers even though the source does not mention them.
            let reference_source = match source.extension().and_then(|s| s.to_str()) {
                Some("srv") => format!("{definition}\nservice_msgs/msg/ServiceEventInfo info"),
                Some("action") => format!(
                    "{definition}\nservice_msgs/msg/ServiceEventInfo info\nunique_identifier_msgs/msg/UUID goal_id"
                ),
                Some("idl") => match ros_schema::idl_dependencies_text(&type_name, &definition) {
                    Ok(dependencies) => dependencies,
                    Err(ros_schema::IdlError::NoMatchingStruct) => {
                        // Generated service IDL can define only Foo_Request and Foo_Response.
                        eprintln!(
                            "warning: skipping {} with no struct for {type_name}",
                            source.display()
                        );
                        continue;
                    }
                    Err(ros_schema::IdlError::InvalidDefinition) => {
                        return Err(SchemaError::InvalidDefinition { path: source });
                    }
                },
                _ => definition.clone(),
            };
            let references = references_for(&type_name, &reference_source, &definitions);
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
        validate_type_name(type_name)?;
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
        let references = references_for(type_name, definition, &definitions);
        let hash = ros_schema::hash_msg_with_references_text(type_name, definition, &references);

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

    /// Compile one discovered message schema for repeated media boundary
    /// conversion. The descriptor is bounded by the same parser used for
    /// catalog generation. Service and action wrappers are unknown types.
    pub fn compiled(&self, type_name: &str) -> Result<moq_ros_rattle::CompiledSchema, SchemaError> {
        let entry = self
            .entries
            .get(type_name)
            .ok_or_else(|| SchemaError::UnknownType(type_name.to_owned()))?;
        let definitions = self
            .entries
            .iter()
            .map(|(name, value)| {
                (
                    name.clone(),
                    (value.source.clone(), value.definition.clone()),
                )
            })
            .collect::<BTreeMap<_, _>>();
        let references = references_for(type_name, &entry.definition, &definitions);
        moq_ros_rattle::CompiledSchema::new(type_name, &entry.definition, &references).map_err(
            |source| SchemaError::Compile {
                type_name: type_name.to_owned(),
                source,
            },
        )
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
        let definitions = self
            .iter()
            .map(|e| {
                (
                    e.type_name.clone(),
                    (e.source.clone(), e.definition.clone()),
                )
            })
            .collect();
        for entry in self.iter().filter(|e| e.type_name.contains("/action/")) {
            let sections = split_interface_sections(&entry.definition, 3);
            let [goal, result, feedback] = sections.as_slice() else {
                continue;
            };
            let base = &entry.type_name;
            for (suffix, part, body, wrapper) in [
                (
                    "SendGoal",
                    "Goal",
                    goal,
                    format!(
                        "unique_identifier_msgs/UUID goal_id\n{base}_Goal goal\n---\nbool accepted\nbuiltin_interfaces/Time stamp\n"
                    ),
                ),
                (
                    "GetResult",
                    "Result",
                    result,
                    format!(
                        "unique_identifier_msgs/UUID goal_id\n---\nint8 status\n{base}_Result result\n"
                    ),
                ),
                (
                    "FeedbackMessage",
                    "Feedback",
                    feedback,
                    format!("unique_identifier_msgs/UUID goal_id\n{base}_Feedback feedback\n"),
                ),
            ] {
                let name = format!("{base}_{suffix}");
                let event = if part == "Feedback" {
                    ""
                } else {
                    "service_msgs/ServiceEventInfo info"
                };
                let refs = references_for(
                    base,
                    &format!("{body}\nunique_identifier_msgs/UUID goal_id\n{event}"),
                    &definitions,
                );
                let section = format!("{base}_{part}\n{body}");
                let mut records: Vec<_> = refs.split("\n===\n").collect();
                records.push(&section);
                records.sort_unstable();
                let refs = records.join("\n===\n");
                let hash = if part == "Feedback" {
                    ros_schema::hash_msg_with_references_text(&name, &wrapper, &refs)
                } else {
                    ros_schema::hash_srv_text(&name, &wrapper, &refs)
                };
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
        let definitions = self
            .entries
            .iter()
            .map(|(name, entry)| {
                (
                    name.clone(),
                    (entry.source.clone(), entry.definition.clone()),
                )
            })
            .collect::<BTreeMap<_, _>>();
        self.entries
            .values()
            .filter(|entry| entry.type_name.contains("/srv/"))
            .filter_map(|entry| {
                let sections = split_interface_sections(&entry.definition, 2);
                let [request, response] = sections.as_slice() else {
                    return None;
                };
                let base = entry.type_name.as_str();
                let service_name = base.replace("/srv/", "/");
                let package = base.split('/').next()?;
                let name = base.rsplit('/').next()?;
                let request_name = format!("{package}/srv/{name}_Request");
                let response_name = format!("{package}/srv/{name}_Response");
                let request_refs = references_for(&request_name, request, &definitions);
                let response_refs = references_for(&response_name, response, &definitions);
                let request_hash = ros_schema::hash_msg_with_references_text(
                    &request_name,
                    request,
                    &request_refs,
                );
                let response_hash = ros_schema::hash_msg_with_references_text(
                    &response_name,
                    response,
                    &response_refs,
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
        let definitions = self
            .entries
            .iter()
            .map(|(name, entry)| {
                (
                    name.clone(),
                    (entry.source.clone(), entry.definition.clone()),
                )
            })
            .collect::<BTreeMap<_, _>>();
        self.entries
            .values()
            .filter(|entry| entry.type_name.contains("/action/"))
            .filter_map(|entry| {
                let sections = split_interface_sections(&entry.definition, 3);
                let [goal, result, feedback] = sections.as_slice() else {
                    return None;
                };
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
                let goal_refs = references_for(&goal_name, goal, &definitions);
                let result_refs = references_for(&result_name, result, &definitions);
                let feedback_refs = references_for(&feedback_name, feedback, &definitions);
                let goal_hash =
                    ros_schema::hash_msg_with_references_text(&goal_name, goal, &goal_refs);
                let result_hash =
                    ros_schema::hash_msg_with_references_text(&result_name, result, &result_refs);
                let feedback_hash = ros_schema::hash_msg_with_references_text(
                    &feedback_name,
                    feedback,
                    &feedback_refs,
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

    /// Materialize request/response and action wrapper message definitions for
    /// catalog clients that do not have a ROS installation available.
    pub fn catalog_rpc_types_for(&self, roots: &[String]) -> Result<Vec<CatalogType>, SchemaError> {
        let definitions = self
            .entries
            .iter()
            .map(|(name, entry)| {
                (
                    name.clone(),
                    (entry.source.clone(), entry.definition.clone()),
                )
            })
            .collect::<BTreeMap<_, _>>();
        let mut result = Vec::new();
        for entry in self.entries.values() {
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
            let (suffixes, sections): (&[&str], Vec<String>) = if entry.type_name.contains("/srv/")
            {
                (
                    &["_Request", "_Response"],
                    split_interface_sections(&entry.definition, 2),
                )
            } else if entry.type_name.contains("/action/") {
                (
                    &["_Goal", "_Result", "_Feedback"],
                    split_interface_sections(&entry.definition, 3),
                )
            } else {
                continue;
            };
            let Some(name) = entry.type_name.rsplit('/').next() else {
                continue;
            };
            for (suffix, section) in suffixes.iter().zip(sections) {
                let type_name = format!(
                    "{}/{}{}",
                    entry
                        .type_name
                        .rsplit_once('/')
                        .map(|(head, _)| head)
                        .unwrap_or_default(),
                    name,
                    suffix
                );
                let refs = references_for(&type_name, &section, &definitions);
                let text =
                    ros_schema::canonical_json_with_references_text(&type_name, &section, &refs);
                if text.is_empty() {
                    continue;
                }
                let definition =
                    serde_json::from_str(&text).map_err(|_| SchemaError::InvalidDefinition {
                        path: entry.source.clone(),
                    })?;
                let type_hash =
                    ros_schema::hash_msg_with_references_text(&type_name, &section, &refs);
                result.push(CatalogType {
                    type_name,
                    type_hash,
                    definition,
                });
            }
        }
        Ok(result)
    }

    /// Materialize the proven RIHS01 TypeDescription documents needed by the
    /// supplied message roots. Service and action wrapper definitions remain
    /// represented by their topic hashes and can be added when their wire
    /// tracks are enabled.
    pub fn catalog_types_for<I, S>(&self, roots: I) -> Result<Vec<CatalogType>, SchemaError>
    where
        I: IntoIterator<Item = S>,
        S: AsRef<str>,
    {
        let definitions = self
            .entries
            .iter()
            .map(|(name, entry)| {
                (
                    name.clone(),
                    (entry.source.clone(), entry.definition.clone()),
                )
            })
            .collect::<BTreeMap<_, _>>();
        let mut wanted = roots
            .into_iter()
            .map(|root| root.as_ref().to_owned())
            .collect::<std::collections::BTreeSet<_>>();
        let mut pending = wanted.iter().cloned().collect::<Vec<_>>();
        while let Some(root) = pending.pop() {
            let Some((_, definition)) = definitions.get(&root) else {
                continue;
            };
            for reference in references_for(&root, definition, &definitions).split("\n===\n") {
                let Some((name, _)) = reference.split_once('\n') else {
                    continue;
                };
                if wanted.insert(name.to_owned()) {
                    pending.push(name.to_owned());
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
            let references = references_for(&entry.type_name, &entry.definition, &definitions);
            let text = ros_schema::canonical_json_with_references_text(
                &entry.type_name,
                &entry.definition,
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
}

fn split_interface_sections(definition: &str, expected: usize) -> Vec<String> {
    let mut sections = Vec::with_capacity(expected);
    let mut current = String::new();
    for line in definition.lines() {
        if line.trim() == "---" {
            sections.push(std::mem::take(&mut current));
        } else {
            current.push_str(line);
            current.push('\n');
        }
    }
    sections.push(current);
    if sections.len() == expected {
        sections
    } else {
        Vec::new()
    }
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
                if slot.get().0.extension().and_then(|value| value.to_str()) == Some("idl")
                    && matches!(
                        entry_path.extension().and_then(|value| value.to_str()),
                        Some("msg" | "srv" | "action")
                    ) =>
            {
                slot.insert((entry_path, definition));
            }
            std::collections::btree_map::Entry::Occupied(_) => {}
        }
    }
    Ok(())
}

/// Return only the transitive message definitions needed by a message root.
///
/// Schema discovery also sees service, action, and IDL files. Those are useful
/// to the bridge catalog, but they must never become references for a `.msg`
/// compiler simply because they happen to share a package name.
pub fn references_for(
    root: &str,
    definition: &str,
    all: &BTreeMap<String, (PathBuf, String)>,
) -> String {
    let mut wanted = std::collections::BTreeSet::new();
    let mut pending = vec![(root.to_owned(), definition.to_owned())];
    while let Some((current, text)) = pending.pop() {
        let package = current.split('/').next().unwrap_or_default();
        for line in text.lines() {
            let token = line
                .split_whitespace()
                .next()
                .unwrap_or_default()
                .split('[')
                .next()
                .unwrap_or_default();
            let token = token.replace("::", "/");
            if token.is_empty()
                || matches!(
                    token.as_str(),
                    "bool"
                        | "byte"
                        | "char"
                        | "float32"
                        | "float64"
                        | "int8"
                        | "uint8"
                        | "int16"
                        | "uint16"
                        | "int32"
                        | "uint32"
                        | "int64"
                        | "uint64"
                        | "string"
                        | "wstring"
                )
            {
                continue;
            }
            let candidate = if token.matches('/').count() >= 2 {
                token.clone()
            } else if let Some((pkg, name)) = token.split_once('/') {
                format!("{pkg}/msg/{name}")
            } else {
                format!("{package}/msg/{token}")
            };
            if candidate == root || wanted.contains(&candidate) {
                continue;
            }
            if !candidate.contains("/msg/") {
                continue;
            }
            if let Some((_, nested)) = all.get(&candidate) {
                wanted.insert(candidate.clone());
                pending.push((candidate, nested.clone()));
            }
        }
    }
    wanted
        .into_iter()
        .filter_map(|name| all.get(&name).map(|(_, text)| format!("{name}\n{text}")))
        .collect::<Vec<_>>()
        .join("\n===\n")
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
    let parent_kind = parent.file_name()?.to_str()?;
    let extension = path.extension()?.to_str()?;
    let kind = match parent_kind {
        "msg" | "srv" | "action" => parent_kind,
        "idl" if extension == "idl" => "msg",
        _ => return None,
    };
    if !matches!(extension, "msg" | "srv" | "action" | "idl") {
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

        let references = references_for(
            "tf2_msgs/msg/TFMessage",
            "geometry_msgs/TransformStamped[] transforms",
            &definitions,
        );
        assert!(references.contains("geometry_msgs/msg/TransformStamped"));
        assert!(references.contains("geometry_msgs/msg/Transform\n"));
        assert!(references.contains("geometry_msgs/msg/Vector3"));
        assert!(!references.contains("tf2_msgs/msg/Transform"));
    }

    #[test]
    fn parses_service_definition() {
        assert!(ros_schema::parse_srv_text(
            "std_srvs/srv/SetBool",
            "bool data # e.g. for hardware enabling / disabling\n---\nbool success\nstring message\n",
        ));
    }

    #[test]
    fn references_for_excludes_service_and_action_entries() {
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
            (PathBuf::new(), "string value\n---\nstring result".into()),
        );
        let refs = references_for("example/msg/Root", "example/Child child", &definitions);
        assert!(refs.contains("example/msg/Child"));
        assert!(!refs.contains("example/srv/Child"));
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
}
