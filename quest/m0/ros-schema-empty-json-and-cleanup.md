# [XS] Omit empty-message placeholder from JSON Schema and remove dead json_escape

## Goal

Omit the synthetic `structure_needs_at_least_one_member` placeholder from empty-message JSON Schemas (while preserving it for REP-2011 RIHS01 hashing), hoist a shared `ast::is_empty` helper for `ros_schema` and `ros_cdr`, and delete the dead uncapped `rihs01::json_escape` helper and its `capped` plumbing.

Non-goals: removing placeholder synthesis from `ast::parse_fields` (required by REP-2011 RIHS01 hashing and 1-byte CDR empty-struct encoding), adding new `rattle/ros_schema/snek.toml` exports, or changing `ros_cdr`'s wire format for empty messages.

## Plan

Decided 2026-12-31 with the maintainer (`/quest-import`):

- **Plan as an `[XS]` quest gated behind `/quest/m0/ros-schema-typed-errors.md` (`## Required`) while hoisting a shared `ast::is_empty` predicate across `ros_schema` and `ros_cdr`.** ✅ Avoids conflicting with in-flight PR #37 on `rihs01.rt`, `ast.rt`, `Allows.antt`, and `ros_schema`/`ros_cdr` MIR regeneration while eliminating duplicate placeholder checks across both crates (rejected: folding into claimed `quest/m0/ros-schema-typed-errors.md`; fixing inline now on `main` and forcing PR #37 to re-prove).

Implementation guidance:

1. **Hoist shared `EMPTY_PLACEHOLDER` and `is_empty` into `rattle/ros_schema/src/ast.rt`:**
   - Keep empty-message synthesis intact in `parse_fields` (`rattle/ros_schema/src/ast.rt:241-248`) so empty `.msg`, `.idl` structs, `.srv` sections, `.action` sections, and nested empty messages still synthesize `uint8 structure_needs_at_least_one_member` for `rattle/ros_schema/src/rihs01.rt:215-222` (`tests/ros_schema.rs:909-912` pins `std_msgs/msg/Empty` -> `RIHS01_20b625256f32d5dbc0d04fee44f43c41e51c70d3502f84b4a08e7a9c26a96312`).
   - Add `pub const EMPTY_PLACEHOLDER: &str = "structure_needs_at_least_one_member";` (reused in `parse_fields`) and `pub fn is_empty(message: &Message) -> bool` in `rattle/ros_schema/src/ast.rt`, checking `message.fields.len() == 1` and `field.name.as_str() == EMPTY_PLACEHOLDER && field.ty.shape == Shape::Scalar && (field.ty.type_id == 3 || field.ty.type_id == 16)` via `message.fields.first()`. Accepting both scalar `uint8` (`type_id == 3`, synthesized by `.msg` and catalog reconstruction) and scalar `byte`/`octet` (`type_id == 16`, emitted by ROS `.idl` placeholders) matches ROS 2 empty structs without misclassifying a non-placeholder field such as `string structure_needs_at_least_one_member`, and stays pure/zero-alloc (no `Allows.antt` entry needed).
   - Reuse `ros_schema::ast::is_empty` in `rattle/ros_cdr/src/schema.rt:54-58` and delete `ros_cdr`'s duplicate `const PLACEHOLDER` (`schema.rt:10`) and local `is_empty` (`schema.rt:55-58`), re-exporting or importing `ros_schema::ast::is_empty` for `rattle/ros_cdr/src/decode.rt:7` and `rattle/ros_cdr/src/encode.rt:9`.
   - Apply the same scalar `uint8`/`byte` guard (`matches!(field.field_type.type_id, 3 | 16)`) at `rs/moq-ros/src/rpc/codec.rs:124-126` (`default_catalog_value`) so Rust-side default action-result construction agrees with `ros_schema::ast::is_empty`.
2. **Omit the placeholder from empty-message JSON Schemas (`rattle/ros_schema/src/json_schema.rt`):**
   - In `append_schema_object_inner` (`rattle/ros_schema/src/json_schema.rt:47-63`), skip the `message.fields` loop when `crate::ast::is_empty(message)` is true.
   - Because `append_schema_object_inner` renders both the root object (`json_schema_with_references` at `:80`) and every `$defs` entry (`append_schema_object` at `:65-67`), this emits `{"$schema":"https://json-schema.org/draft/2020-12/schema","title":"std_msgs/msg/Empty","type":"object","properties":{},"additionalProperties":false}` for root empty messages and `{"type":"object","properties":{},"additionalProperties":false}` for nested empty messages in `$defs`. This matches `ros_cdr`'s `{}` encode/decode and `UnknownField` rejection of `structure_needs_at_least_one_member` (`tests/ros_cdr.rs:367-370`) and fixes `moq-ros topic info` (`rs/moq-ros/src/cli/mod.rs:450-466,702-727`), which reconstructs `"uint8 structure_needs_at_least_one_member\n"` from catalog JSON.
3. **Delete dead uncapped `rihs01::json_escape` and collapse `capped` plumbing:**
   - In `rattle/ros_schema/src/rihs01.rt:21-49`: remove `pub fn json_escape` (`:33`), remove `capped: bool` from `fits` (`:23-25`), collapse `append_within` (`:27-29`) into `append_capped` (`:21`), and collapse `json_escape_within` (`:38-49`) into `json_escape_capped` (`:36`). Keep private `append` (`:9-11`), which is used by the fixed 71-byte `RIHS01_` formatters (`:257`, `:274`, `:336`).
   - In `rattle/ros_schema/specs/Allows.antt:63-66`, remove `"rihs01::append_within"` (`:63`), `"rihs01::json_escape"` (`:64`), and `"rihs01::json_escape_within"` (`:66`) while keeping `"rihs01::append"` (`:61`), `"rihs01::append_capped"` (`:62`), and `"rihs01::json_escape_capped"` (`:65`).
   - In `rattle/ros_schema/README.md:17,20`, delete the stale sentence `` `json_escape` is uncapped for `ros_cdr`, which owns a larger cap. `` from line 20 and update line 17's JSON Schema row to note empty-message placeholder omission.
4. **Proofs, MIR publication, and verification:**
   - Add Rust and WASM parity tests (`tests/ros_schema.rs`, `tests/ros_schema.mjs`) covering:
     - Empty `.msg` definitions (`""`, comment-only, constant-only, catalog-reconstructed `"uint8 structure_needs_at_least_one_member\n"`, and IDL-reconstructed `"byte structure_needs_at_least_one_member\n"`) asserting exact `"properties":{}` and `"additionalProperties":false`.
     - Empty `.srv`/`.action` section definitions (e.g., `std_srvs/srv/Empty_Request` with `""` and reconstructed placeholder) and nested empty messages in `$defs` asserting `"properties":{}` and `"additionalProperties":false` on both root and `$defs` entries.
     - Non-placeholder single-field check (e.g., `string structure_needs_at_least_one_member`) asserting it is not omitted as an empty message.
     - Hash regressions verifying `hash_msg_text("std_msgs/msg/Empty", "")` stays `RIHS01_20b625256f32d5dbc0d04fee44f43c41e51c70d3502f84b4a08e7a9c26a96312` and that empty `.idl` structs (`struct Empty {};`), empty `.srv` (`---`), and empty `.action` (`---\n---`) preserve their REP-2011 RIHS01 hashes unchanged.
   - Regenerate and publish MIR for both `ros_schema` and `ros_cdr` on Linux (`nix develop --command snek prove --write --affected ros_schema ros_cdr`, `nix develop --command just upload`, and `nix develop --command just ci`).

## Required

- [Separate exhausted memory from invalid schemas in ros_schema and ros_cdr](/quest/m0/ros-schema-typed-errors.md) - edits `rihs01.rt`, `ast.rt`, `Allows.antt`, and regenerates `ros_schema`/`ros_cdr` MIR in flight (PR #37); sequencing avoids double MIR regeneration and merge conflicts

## Hosts

- linux - required for `snek prove --write --affected ros_schema ros_cdr` and `just upload`

## Closes

- [#35](https://github.com/moq-dev/robots/issues/35)

## Related

- [Local MCP server bridge for ROS 2 robots (moq-ros mcp)](/quest/m3/mcp-bridge.md) - publishes ROS JSON Schemas to MCP clients that validate and encode empty messages as `{}`
