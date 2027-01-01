//! Compile received type descriptions with the same Rattle CDR codec as local schemas.
use crate::{CatalogDocument, CliError, session_error};
use moq_ros_dds::CatalogType;
use moq_ros_rattle::CompiledSchema;
use std::collections::BTreeSet;

pub(super) struct ActionResultCodec {
    pub(super) full: CompiledSchema,
    pub(super) result: CompiledSchema,
}

pub(super) struct ActionResultSpec<R> {
    pub(super) codec: ActionResultCodec,
    pub(super) default_payload: Vec<u8>,
    /// Start one finished goal's retention, which ends when the future resolves.
    pub(super) retain: R,
}

pub(super) fn action_result_codec(
    types: &[CatalogType],
    definition: &moq_ros_dds::CatalogAction,
) -> Result<ActionResultCodec, CliError> {
    let result_type = types
        .iter()
        .find(|entry| entry.type_name == definition.result_type)
        .ok_or_else(|| CliError::Session("action result type is absent from the catalog".into()))?;
    let result_definition = catalog_description_text(&result_type.definition.type_description)
        .ok_or_else(|| CliError::Session("action result definition is invalid".into()))?;
    let references = result_type
        .definition
        .referenced_type_descriptions
        .iter()
        .map(|description| {
            Some(format!(
                "{}\n{}",
                description.type_name,
                catalog_description_text(description)?
            ))
        })
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| CliError::Session("action result references are invalid".into()))?
        .join("\n===\n");
    let result = CompiledSchema::new(&definition.result_type, &result_definition, &references)
        .map_err(|error| {
            CliError::Session(format!("could not compile action result schema: {error}"))
        })?;
    let full_definition = format!("int8 status\n{} result\n", definition.result_type);
    let full = CompiledSchema::new(
        &format!("{}__GetResult_Response", definition.result_type),
        &full_definition,
        &format!(
            "{}\n{}{}",
            definition.result_type,
            result_definition,
            if references.is_empty() {
                String::new()
            } else {
                format!("\n===\n{references}")
            }
        ),
    )
    .map_err(|error| {
        CliError::Session(format!(
            "could not compile action result response schema: {error}"
        ))
    })?;
    Ok(ActionResultCodec { full, result })
}

fn catalog_field_type(field: &moq_ros_dds::CatalogFieldType) -> Option<String> {
    let shape = field.type_id / 48;
    let base = field.type_id % 48;
    let primitive = match base {
        2 => "int8",
        3 => "uint8",
        4 => "int16",
        5 => "uint16",
        6 => "int32",
        7 => "uint32",
        8 => "int64",
        9 => "uint64",
        10 => "float32",
        11 => "float64",
        14 => "wchar",
        15 => "bool",
        16 => "byte",
        17 | 21 => "string",
        18 | 22 => "wstring",
        1 => field.nested_type_name.as_str(),
        _ => return None,
    };
    let mut value = primitive.to_owned();
    if matches!(base, 21 | 22) && field.string_capacity > 0 {
        value.push_str(&format!("<={}", field.string_capacity));
    }
    match shape {
        0 => {}
        1 => value.push_str(&format!("[{}]", field.capacity)),
        2 => value.push_str(&format!("[<={}]", field.capacity)),
        3 => value.push_str("[]"),
        _ => return None,
    }
    Some(value)
}

/// The field that ROS puts in a message that has none. It has no JSON.
const PLACEHOLDER: &str = "structure_needs_at_least_one_member";

// Charge every expanded field (including its key) against the catalog
// budget before cloning fixed arrays. Empty sequences need no element.
fn default_catalog_value(
    types: &[CatalogType],
    type_name: &str,
    stack: &mut BTreeSet<String>,
    budget: &mut usize,
) -> Option<serde_json::Value> {
    if stack.len() >= 64 || !stack.insert(type_name.to_owned()) {
        return None;
    }
    let description = types.iter().find_map(|entry| {
        std::iter::once(&entry.definition.type_description)
            .chain(&entry.definition.referenced_type_descriptions)
            .find(|d| d.type_name == type_name)
    })?;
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
            1 => default_catalog_value(types, &ty.nested_type_name, stack, budget)?,
            2..=11 | 14 | 16 => serde_json::json!(0),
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
    let mut budget = moq_ros_dds::MAX_CATALOG_BYTES;
    let value = default_catalog_value(
        types,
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

fn catalog_description_text(description: &moq_ros_dds::CatalogDescription) -> Option<String> {
    let mut text = String::new();
    for field in &description.fields {
        text.push_str(&catalog_field_type(&field.field_type)?);
        text.push(' ');
        text.push_str(&field.name);
        text.push('\n');
    }
    Some(text)
}

pub(super) fn catalog_compiled_schema(
    catalog: &CatalogDocument,
    type_name: &str,
) -> Result<CompiledSchema, CliError> {
    let root = catalog
        .types
        .iter()
        .find(|entry| entry.type_name == type_name)
        .ok_or_else(|| CliError::Session(format!("remote catalog has no type {type_name}")))?;
    let definition = catalog_description_text(&root.definition.type_description)
        .ok_or_else(|| CliError::Session(format!("remote catalog type {type_name} is invalid")))?;
    let references = root
        .definition
        .referenced_type_descriptions
        .iter()
        .map(|description| {
            Some(format!(
                "{}\n{}",
                description.type_name,
                catalog_description_text(description)?
            ))
        })
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| CliError::Session("remote catalog has an invalid referenced type".into()))?
        .join("\n===\n");
    CompiledSchema::new(type_name, &definition, &references).map_err(|error| {
        CliError::Session(format!(
            "could not compile remote schema {type_name}: {error}"
        ))
    })
}
