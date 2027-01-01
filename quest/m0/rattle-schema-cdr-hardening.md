# [M] Fix ros_schema and ros_cdr JSON Schema required fields, IDL struct matching, ref parsing, and dead exports

## Goal

Fix verified correctness and contract bugs in `rattle/ros_schema` and `rattle/ros_cdr`—missing `"required"` arrays in generated JSON Schema, fragile `split_idl_struct` matching (including multi-struct `.idl` files), 5× duplicated reference parsing, and `ByteInput::Base64` pre-check order—while pruning the 11 zero-caller/redundant `ros_schema` exports (including the unused `descriptor::encode_text` unsorted path).

Non-goals: changing RIHS01 hash outputs for valid messages, adding full OMG IDL preprocessor/module support, adding per-frame sorting overhead to `descriptor::decode`, or touching `rattle/sha256` (tracked in `/quest/m3/external-sha256-crate.md`).

## Plan

Decided 2027-01-01 with the maintainer (`/quest-plan` audit):

- **Fix the verified `ros_schema`/`ros_cdr` contract bugs and prune dead `ros_schema` exports.** ✅ Closes JSON Schema vs CDR validation mismatches and IDL parsing bugs while removing unused proof/ABI surface including `descriptor::encode_text` (rejected: leaving unused exports or adding per-frame sorting checks to `descriptor::decode` when `ros_cdr::compile_schema_text` already sorts references).

Implementation guidance:

1. **Deduplicate reference parsing and fix IDL / JSON Schema bugs (`rattle/ros_schema/src/`):**
   - Consolidate the 5× copy-pasted `\n===\n` reference-parsing loops (`ast.rt:429-439`, `ast.rt:778-790`, `rihs01.rt:276-290,296-310`, `json_schema.rt:96-110`) into one shared helper with consistent sorted-reference handling, and delete stray `fn main() {}` at `ast.rt:793`.
   - Fix `split_idl_struct` (`ast.rt:573`) to require a keyword boundary before `struct` and accept any ASCII whitespace (`' '`, `'\t'`, `'\n'`, `'\r'`) after `struct` (rejecting identifiers like `construct Foo {` and accepting `struct\nFoo {`). For multi-struct `.idl` files (such as `srv/Foo.idl` containing `struct Foo_Request` and `struct Foo_Response`), select the struct whose name matches the requested type name and return an error if none matches (or if the requested struct name is defined more than once). Update `SchemaCatalog::from_definitions` (`rs/moq-ros-dds/src/schema.rs`) to skip `.idl` files that have no matching struct (logging a warning, rather than returning `InvalidDefinition` and aborting `moq-ros up`), because `type_name_for_path` (`schema.rs:803-818`) names `srv/Foo.idl` as `<pkg>/srv/Foo`. Add a two-struct `srv/Foo.idl` regression test verifying that the parser matches named structs and that `SchemaCatalog::from_definitions` skips the unmatched wrapper IDL with a warning while loading all other types in the workspace.
   - Emit `"required": [...]` listing all message fields in `rattle/ros_schema/src/json_schema.rt:49-65` (with empty messages having no required fields) so generated Draft 2020-12 JSON Schemas agree with `ros_cdr`'s `MissingField` rejection (`rattle/ros_cdr/src/encode.rt:67`). Update downstream JSON Schema fixtures and `js/cockpit` / `mcp` tests accordingly.
   - Document on internal `descriptor::encode` (`rattle/ros_schema/src/descriptor.rt`) that callers (`ros_cdr::compile_schema_text`) pass references sorted by `type_name` (no per-frame check in `descriptor::decode`).
2. **Prune dead/duplicate `ros_schema` exports (`rattle/ros_schema/snek.toml`):**
   - Remove the 11 exports with zero production callers in `rs/` and `js/` (`hash_msg_text`, `canonical_json_msg`, `hash_canonical_text`, `json_schema_text`, `descriptor::{encode_text,decodes,validate_bytes}`, `ast::{parse_msg_text,parse_idl_text,parse_srv_wrappers_text,parse_action_wrappers_text}`), updating `tests/ros_schema.{rs,mjs}` and `rs/moq-ros-rattle/tests/exports.rs` to test the surviving `*_with_references_text` / active exports.
3. **Tighten `ros_cdr` pre-checks and docs (`rattle/ros_cdr/`):**
   - In `rattle/ros_cdr/src/encode.rt:149-162`, check `ByteInput::Base64` decoded-length bounds against `Array`/`BoundedSequence` capacity *before* decoding up to 16 MiB into `out.frame`, matching `ByteInput::Blobs`.
   - Clarify `rattle/ros_cdr/README.md:9-12` and `rs/moq-ros-rattle/src/lib.rs:95` that `Metadata`/`Base64`/`Blobs` apply to both byte sequences (`uint8[]`/`int8[]`) and fixed byte arrays (`uint8[N]`/`int8[N]`).
4. **Re-prove, publish MIR, and verify:**
   - Run `nix develop --command snek prove --write --affected ros_schema ros_cdr` on Linux, publish with `just upload`, and verify `nix develop --command just ci --all`.

## Hosts

- linux - required to re-prove and publish updated `ros_schema` and `ros_cdr` MIR packages

## Related

- [Replace vendored rattle/sha256 with external.sha256](/quest/m3/external-sha256-crate.md) - touches `ros_schema` and `ros_cdr` MIR manifests
