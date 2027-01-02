# [M] Compile REP-2011 TypeDescription and IDL directly in Rattle, retiring Rust/TS .msg reconstructors

## Goal

Add proven `#![never_panics]` `#![total]` entrypoints in `rattle/ros_schema` and `rattle/ros_cdr` that validate, RIHS01-hash, compile REP-2011 `TypeDescription` JSON (from `ros/catalog`) directly into `RSC\x01` CDR descriptors, and render verified `ros2msg` schema text for Foxglove and MCAP export, plus full `.idl` canonical JSON / descriptor compilation and `msg_dependencies_text` in `ros_schema`, then delete all three hand-maintained `CatalogDescription -> .msg` text reconstructors in `rs/moq-ros/src/rpc/codec.rs`, `rs/moq-ros/src/cli/mod.rs`, and `js/ros/src/message.ts`.

Non-goals: moving full `ros/catalog` JSON document validation into Rattle (handled in `/quest/m4/ros-catalog-and-command-core.md`), or adding DDS XTypes dynamic type discovery over RTPS.

## Plan

Decided 2027-01-02 with the maintainer (`/quest-plan` post-audit):

- **Compile, RIHS01-hash, and render `ros2msg` text from REP-2011 `TypeDescription` directly inside `rattle/` (plus `msg_dependencies_text` and `.idl` compilation in `ros_schema`), deleting all three Rust (`rpc/codec.rs`, `cli/mod.rs`) and TS (`js/ros/src/message.ts`) `.msg` reconstructors.** ✅ Fixes broken IDL `char` (`type_id = 13`, which currently errors in `rpc/codec.rs` and `cli/mod.rs`'s `verified_schema_text`—breaking Foxglove and MCAP export—and hashes as `.msg` `type_id = 3` in `js/ros/src/message.ts`), closes `rpc/codec.rs`'s missing RIHS01 verification hole, makes `.idl`-only message types work end-to-end in `SchemaCatalog::compiled` and `catalog_types_for`, and eliminates duplicate Rust/TS schema parsers (rejected: patching Rust/TS reconstructors in place; deferring `.idl` / `type_id = 13` past `v0.1.0`).

Implementation guidance:

1. **Proven REP-2011 `TypeDescription` -> RIHS01 + `RSC\x01` + `ros2msg` in `rattle/ros_schema` and `rattle/ros_cdr`:**
   - Add a proven parser/validator in `rattle/ros_schema` (and shared descriptor builder in `rattle/ros_cdr`) accepting canonical REP-2011 `type_description` JSON (`type_description_msg` + `referenced_type_descriptions`, bounded by existing field/depth/byte caps), validating all field `type_id`s (including both `.msg` `char` = `3` and `.idl` `char` = `13`, `string<=N` / `wstring<=N` capacity checks, sequence/array bounds, and acyclic nested references), computing the exact RIHS01 hash, emitting the `RSC\x01` compiled descriptor directly, and rendering verified `ros2msg` text (root + referenced definitions) for Foxglove (`rs/moq-ros/src/foxglove/catalog.rs:57`) and MCAP export (`rs/moq-ros/src/bag/export.rs:544`)—never round-tripping through `.msg` text to compute hashes or CDR layouts.
   - Verify exact `type_id` preservation so an IDL-originated `char` (`type_id = 13`) produces the exact `RIHS01_` hash computed from the `.idl` source while still rendering valid `ros2msg` schema text for Foxglove and MCAP.
2. **Finish `.idl` & `.msg` dependency support in `rattle/ros_schema` (`rattle/ros_schema/src/ast.rt`):**
   - Fix `idl_alias_from_prefix` (`ast.rt:395-396`) to match arbitrary ASCII whitespace (tabs/newlines, not only `' '`) and handle bounded `typedef string<N> Alias[M];` cleanly.
   - Fix `parse_idl` (`ast.rt:556`) to validate `type_name` via `normalize_nested` *before* `rsplit_once('/')`, so invalid type names return `IdlError::InvalidDefinition` instead of `IdlError::NoMatchingStruct`.
   - Export `idl_canonical_json_text` (or unified `.msg`/`.idl` canonical JSON + descriptor compilation) and `msg_dependencies_text` (mirroring `idl_dependencies_text`) so `rs/moq-ros-dds/src/schema.rs` no longer hand-parses `.msg` lines (`references_for`, `split_interface_sections`) and `.idl`-only schemas work seamlessly in `SchemaCatalog::compiled` (`schema.rs:240`) and `SchemaCatalog::catalog_types_for` (`schema.rs:413`).
   - Also check `schemas/ros-catalog.v1.schema.json:223-230` (`capacity` / `string_capacity` bounds) so Rust and JS enforce the same integer maximum (`2^53 - 1` or bounded schema cap).
3. **Delete all three parallel `.msg` reconstructors in Rust and TypeScript:**
   - Wire the new proven `compile_type_description` / `hash_type_description` / `ros2msg_from_type_description` exports through `rs/moq-ros-rattle` and `js/ros/src/core.ts`.
   - Delete `catalog_field_type`, `catalog_description_text`, `catalog_compiled_schema`, and `action_result_codec` from `rs/moq-ros/src/rpc/codec.rs` (keeping `action_result_default_payload`, which now handles `type_id = 13` as well) and delete `primitive_name`, `field_type_text`, `catalog_schema_text`, and `verified_schema_text`'s `.msg` reconstruction in `rs/moq-ros/src/cli/mod.rs:702-834`, routing every Rust consumer (`cli`, `rpc`, `foxglove/catalog.rs`, `bag/export.rs`, `mcp`) through the RIHS01-verified Rattle entrypoints.
   - Delete `fieldText` / `.msg` reconstruction in `js/ros/src/message.ts:20-53, 166-170` and call the proven WASM `TypeDescription` verifier/compiler directly.
   - Delete the hand-rolled `references_for` line scanner and `split_interface_sections` helper in `rs/moq-ros-dds/src/schema.rs:437-455, 527-582` in favor of `ros_schema` exports.
4. **Verification:**
   - Add golden fixtures and Rust↔WASM parity tests (`tests/ros_schema.{rs,mjs}`, `tests/ros_cdr.{rs,mjs}`, `js/ros/test/parity.test.ts`, and `rs/moq-ros-dds` / `rs/moq-ros` tests) covering `.idl`-only message types, IDL `char` (`type_id = 13`) end-to-end encode/decode + RIHS01 verification + Foxglove `ros2msg` catalog output + MCAP `bag/export` output, tampered `type_hash` rejection in Rust and JS, `typedef string<N> Alias[M];`, and malformed `type_name` rejection.
   - Regenerate `rattle/ros_schema/mir/` and `rattle/ros_cdr/mir/` (`snek prove --write --affected ros_schema ros_cdr`), publish via `just upload`, verify `snek upload --check`, and run `nix develop --command just ci --all`.

## Hosts

- linux - required for `snek prove --write` and `just upload`

## Related

- [Port ros/catalog, command/lease envelopes, DDS naming, and workspace schema resolution to native Rattle](/quest/m4/ros-catalog-and-command-core.md) - builds `rattle/ros_catalog` on top of `ros_schema` and `ros_cdr`
- [Delete dead moq-ros-dds mocks and fix concrete CLI and camera catalog bugs](/quest/m1/split-moq-ros-and-delete-mocks.md) - also cleans up `rs/moq-ros-dds/src/schema.rs`
