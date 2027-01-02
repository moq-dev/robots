//! Compile RIHS01-verified action result descriptions directly through Rattle.
use crate::{CliError, cli, session_error};
use moq_ros_dds::{
    CatalogDefinition, CatalogDescription, CatalogField, CatalogFieldType, CatalogType,
};
use moq_ros_rattle::CompiledSchema;
use std::collections::BTreeSet;

pub(super) struct ActionResultCodec {
    pub(super) full: CompiledSchema,
    pub(super) result: CompiledSchema,
}

impl ActionResultCodec {
    pub(super) fn compile(
        types: &[CatalogType],
        definition: &moq_ros_dds::CatalogAction,
    ) -> Result<Self, CliError> {
        let result_type = types
            .iter()
            .find(|entry| {
                entry.type_name == definition.result_type
                    && entry.type_hash == definition.result_hash
            })
            .ok_or_else(|| {
                if types
                    .iter()
                    .any(|entry| entry.type_name == definition.result_type)
                {
                    CliError::Session(format!(
                        "action result RIHS01 hash mismatch for {}: expected {}",
                        definition.result_type, definition.result_hash
                    ))
                } else {
                    CliError::Session("action result type is absent from the catalog".into())
                }
            })?;
        let result = cli::catalog_schema(result_type)?;
        let mut referenced =
            Vec::with_capacity(result_type.definition.referenced_type_descriptions.len() + 1);
        referenced.push(result_type.definition.type_description.clone());
        referenced.extend(
            result_type
                .definition
                .referenced_type_descriptions
                .iter()
                .cloned(),
        );
        let full_definition = CatalogDefinition {
            type_description: CatalogDescription {
                type_name: format!("{}__GetResult_Response", definition.result_type),
                fields: vec![
                    CatalogField {
                        name: "status".into(),
                        field_type: CatalogFieldType {
                            type_id: 2,
                            capacity: 0,
                            string_capacity: 0,
                            nested_type_name: String::new(),
                        },
                    },
                    CatalogField {
                        name: "result".into(),
                        field_type: CatalogFieldType {
                            type_id: 1,
                            capacity: 0,
                            string_capacity: 0,
                            nested_type_name: definition.result_type.clone(),
                        },
                    },
                ],
            },
            referenced_type_descriptions: referenced,
        };
        let full_json = serde_json::to_string(&full_definition).map_err(|error| {
            CliError::Session(format!(
                "could not serialize action result response schema: {error}"
            ))
        })?;
        let full = CompiledSchema::from_type_description(&full_json).map_err(|error| {
            CliError::Session(format!(
                "could not compile action result response schema: {error}"
            ))
        })?;
        Ok(Self { full, result })
    }
}

pub(super) struct ActionResultSpec<R> {
    pub(super) codec: ActionResultCodec,
    pub(super) default_payload: Vec<u8>,
    /// Start one finished goal's retention, which ends when the future resolves.
    pub(super) retain: R,
}

/// The field that ROS puts in a message that has none. It has no JSON.
const PLACEHOLDER: &str = "structure_needs_at_least_one_member";

// Charge every expanded field (including its key) against the catalog
// budget before cloning fixed arrays. Empty sequences need no element.
fn default_catalog_value(
    definition: &CatalogDefinition,
    type_name: &str,
    stack: &mut BTreeSet<String>,
    budget: &mut usize,
) -> Option<serde_json::Value> {
    if stack.len() >= 64 || !stack.insert(type_name.to_owned()) {
        return None;
    }
    let description = std::iter::once(&definition.type_description)
        .chain(&definition.referenced_type_descriptions)
        .find(|d| d.type_name == type_name)?;
    let mut object = serde_json::Map::new();
    let fields = match description.fields.as_slice() {
        [field] if field.name == PLACEHOLDER && matches!(field.field_type.type_id, 3 | 16) => &[],
        fields => fields,
    };
    for field in fields {
        let ty = &field.field_type;
        *budget =
            budget.checked_sub(field.name.len() + std::mem::size_of::<serde_json::Value>())?;
        let shape = ty.type_id / 48;
        if matches!(shape, 2 | 3) {
            object.insert(field.name.clone(), serde_json::Value::Array(Vec::new()));
            continue;
        }
        if shape > 1 {
            return None;
        }
        let before = *budget;
        *budget = budget.checked_sub(std::mem::size_of::<serde_json::Value>())?;
        let value = match ty.type_id % 48 {
            1 => default_catalog_value(definition, &ty.nested_type_name, stack, budget)?,
            2..=11 | 13 | 14 | 16 => serde_json::json!(0),
            15 => serde_json::Value::Bool(false),
            17 | 18 | 21 | 22 => serde_json::Value::String(String::new()),
            _ => return None,
        };
        let value = if shape == 1 {
            let count = usize::try_from(ty.capacity).ok()?;
            *budget = before.checked_sub((before - *budget).checked_mul(count)?)?;
            serde_json::Value::Array(vec![value; count])
        } else {
            value
        };
        object.insert(field.name.clone(), value);
    }
    stack.remove(type_name);
    Some(serde_json::Value::Object(object))
}

pub(super) fn action_result_default_payload(
    types: &[CatalogType],
    definition: &moq_ros_dds::CatalogAction,
    codec: &ActionResultCodec,
) -> Result<Vec<u8>, CliError> {
    let result_type = types
        .iter()
        .find(|entry| {
            entry.type_name == definition.result_type && entry.type_hash == definition.result_hash
        })
        .ok_or_else(|| session_error("action result type is absent from the catalog"))?;
    let mut budget = moq_ros_dds::MAX_CATALOG_BYTES;
    let value = default_catalog_value(
        &result_type.definition,
        &definition.result_type,
        &mut BTreeSet::new(),
        &mut budget,
    )
    .ok_or_else(|| session_error("unsupported or oversized action result default"))?;
    let json = serde_json::to_string(&value).map_err(session_error)?;
    codec.result.encode(&json).map_err(|error| {
        CliError::Session(format!("could not encode default action result: {error}"))
    })
}
