# [S] Separate exhausted memory from invalid schemas in ros_schema and ros_cdr

## Goal

Separate allocator exhaustion (`OutOfMemory`) from invalid schemas (`Invalid`) and over-budget inputs (`TooLarge`) across `ros_schema`'s parser, reference-graph verifier, and descriptor ABI, and propagate those typed errors through `ros_cdr` so every allocation failure reports `OutOfMemory` cleanly in both Rust (`mir2rs`) and browser WASM (`snek js`).

Non-goals: replacing the non-descriptor `ros_schema` text-hashing or JSON-Schema exports (used across `moq-ros-dds` and `moq-ros` call sites) with a crate-wide `SchemaError` enum, or altering the binary `RSC\x01` descriptor wire layout.

## Plan

Decided 2026-12-31 with the maintainer (`/quest-import`):

- **Scope typed errors to `ros_schema::descriptor::DescriptorError { Invalid, TooLarge, OutOfMemory }` plus zero-alloc stack-array graph checks and `ast` internal OOM fixes, rather than a crate-wide `SchemaError` across all 19 `ros_schema` exports.** ✅ Fixes [#22](https://github.com/moq-dev/robots/issues/22) and the `ast::normalize_nested` OOM conflation while keeping `NoCycle` proofs intact and avoiding churn across 22+ `moq-ros-dds`/`moq-ros` call sites (rejected: crate-wide `SchemaError` across all 19 exports; minimal `DescriptorError { Invalid, OutOfMemory }` keeping heap `Vec` in `no_cycle_relation`; folding into PR #20).

Implementation guidance:

1. **Fix internal OOM conflation in `rattle/ros_schema/src/ast.rt`:**
   - Change `normalize_nested` (`ast.rt:75-94`) to validate every path segment and check the final normalized length (`<= MAX_TEXT_BYTES`, including an implicit `/msg/` segment) *before* allocating, returning `Result<String, ParseError>` (`TextTooLong` on over-cap length, `InvalidType` on syntax error, `OutOfMemory` on allocation failure). Update its four callers (`parse_type_with_char` at `:133`, `parse_fields` at `:175`, `parse_srv_wrappers` at `:458`, `parse_action_wrappers` at `:533`) to propagate `ParseError` directly instead of `.ok_or(ParseError::InvalidType)?`. Otherwise allocation #0 of `parse_msg` / `compile_schema_text` still reports `InvalidType` / `InvalidSchema` and triggers relative-type fallback on OOM.
   - Convert the private `parse_idl` helpers that currently return `Option` and conflate OOM with syntax/no-match results (`normalize_idl_name` at `:263`, `strip_idl_annotations` at `:296`, `idl_alias_type` at `:349`, `split_idl_statements` at `:358`, `idl_alias_from_prefix` at `:409`, `split_idl_struct` at `:618`) so `pub fn parse_idl` propagates `ParseError::OutOfMemory` cleanly instead of misreporting syntax errors or falling through on OOM (`idl_alias_type`, `idl_alias_from_prefix`, and `split_idl_struct` return `Result<Option<...>, ParseError>` so an allocator failure cannot fall through to treating an alias as a nested type or skipping a struct).
   - In `parse_idl` (`ast.rt:723`), separate bound validation (`ParseError::InvalidBound`) from `try_push_str` / `try_push` calls (`ParseError::OutOfMemory`).
2. **Eliminate heap allocation from `rattle/ros_schema/src/rihs01.rt` cycle verification:**
   - Because `MAX_REFERENCES = 512` (`rihs01.rt:7`), `node_count <= 513`. Replace the heap `ranks: Vec<usize>` in `compute_topo_ranks` (`rihs01.rt:130-150`) and `check_topo_ranks` (`rihs01.rt:154-171`) with a fixed stack array `[0u16; 513]` (or `[0usize; 513]` if avoiding cast lemmas in MIR proofs).
   - Keep `no_cycle_relation -> bool` (`rihs01.rt:177-184`), preserving `proofs/Lib.antt:117-122` (`rihs01-no_cycle_relation-returns`) and `proofs/Invariants.antt:15-28` (`rihs01-check_topo_ranks`, adjusting slice/array access lemmas only as needed).
   - Remove `rihs01::compute_topo_ranks`, `rihs01::no_cycle_relation`, `rihs01::references_are_acyclic`, `rihs01::references_are_resolved`, and `descriptor::validate` from `fallible_allocations` in `rattle/ros_schema/specs/Allows.antt:23,73-76` so `snek prove` mechanically enforces zero heap allocation on graph validation (`no_more`).
   - Only if `snek prove` hits array-size friction on 513-element stack arrays, fall back to a fallible `Result<bool, DescriptorError>` / `Result<(), DescriptorError>` signature on `no_cycle_relation` and document why in `## Decisions`.
3. **Add `DescriptorError` and pre-allocation budget checks in `rattle/ros_schema/src/descriptor.rt`:**
   - Define `#[derive(Clone, Copy, PartialEq, Eq)] pub enum DescriptorError { Invalid, TooLarge, OutOfMemory }`.
   - In `append_bytes`, `push_u16`, `push_u32`, `push_u64`, and `push_string` (`descriptor.rt:14-37`), check `MAX_DESCRIPTOR_BYTES` (`4 MiB`) and `MAX_TEXT_BYTES` *before* allocating (matching `rihs01::append_capped`), returning `Err(DescriptorError::TooLarge)` when over budget and `Err(DescriptorError::OutOfMemory)` only when `try_extend_from_copies` fails.
   - Change `encode` (`:180-201`) to return `Result<Vec<u8>, DescriptorError>`, checking `references.len() >= MAX_DESCRIPTOR_MESSAGES` (`TooLarge`) before `validate` (`Invalid`).
   - Change `decode` (`:277-292`) and its `read_*` helpers (`:229-272`) to return `Result<_, DescriptorError>`: return `TooLarge` when `bytes.len() > MAX_DESCRIPTOR_BYTES`, `count > MAX_DESCRIPTOR_MESSAGES`, `field_count > MAX_FIELDS`, or string length `> MAX_TEXT_BYTES`; return `OutOfMemory` on `try_extend_from_copies` / `try_push` failure; return `Invalid` on bad magic, truncation, trailing bytes, non-UTF-8, or local invariant failure.
   - Update all three `rattle/ros_schema/snek.toml:4-6` descriptor exports (which have zero non-test callers in `rs/` or `js/`):
     - `encode_text(...) -> Result<Vec<u8>, DescriptorError>` (mapping `ParseError::OutOfMemory => OutOfMemory`, `InputTooLarge | TooManyFields | TextTooLong => TooLarge`, others `=> Invalid`)
     - `decodes(bytes: &[u8]) -> Result<(), DescriptorError>`
     - `validate_bytes(bytes: &[u8]) -> Result<(), DescriptorError>` (decoding first, then returning `Err(DescriptorError::Invalid)` if `!validate(&root, &references)`).
4. **Propagate `DescriptorError` and `ParseError` size limits through `rattle/ros_cdr` and update docs (building on `/quest/m0/ros-cdr-rewrite.md`):**
   - In `rattle/ros_cdr/src/schema.rt`, map `DescriptorError` to `CdrError` (`OutOfMemory => CdrError::OutOfMemory`, `TooLarge => CdrError::PayloadTooLarge`, `Invalid => CdrError::InvalidSchema`) in both `compile_schema_text` and `load`.
   - Also update `ros_cdr::schema::parse` (used by `compile_schema_text` and `parse_references`) to map `ParseError::InputTooLarge | ParseError::TooManyFields | ParseError::TextTooLong => CdrError::PayloadTooLarge` (matching `descriptor::encode_text`'s `TooLarge` mapping rather than collapsing parser size limits into `CdrError::InvalidSchema`).
   - Drop the redundant pre-`encode` `ros_schema::rihs01::no_cycle_relation` call in `compile_schema_text` (`descriptor::encode` runs `validate`, which runs `no_cycle_relation` zero-alloc), while keeping `check_fields` ahead of `encode` so `wstring` continues to report `CdrError::UnsupportedEncoding`.
   - Remove the stale OOM caveat in `rattle/ros_cdr/README.md` stating that exhausted memory inside `ros_schema` descriptors becomes `InvalidSchema`, and update the `<!-- proven -->` table in `rattle/ros_schema/README.md` to replace the stale reference-graph allocation-failure claim with the zero-alloc `no_more` proof and document `DescriptorError` on descriptor APIs.
5. **Proofs, MIR publication, and verification:**
   - Tighten `tests/ros_cdr.rs` `sweep` (`exhausted_memory_is_an_error_at_every_allocation`) to assert `result == Err(CdrError::OutOfMemory)` at every allocation attempt with zero leaks (`LIVE.get() == live`), and test that oversized definitions (`> MAX_INPUT_BYTES`), `> MAX_FIELDS`, and oversized text/descriptors return `Err(CdrError::PayloadTooLarge)`.
   - Upgrade `tests/ros_schema.rs` `descriptor_fails_closed_on_every_allocation_failure` to assert `Err(DescriptorError::OutOfMemory)` at every allocation attempt (including allocation #0 in `normalize_nested`) for `encode_text`, `decodes`, and `validate_bytes` with zero leaks, and add allocation sweeps for `parse_idl_text` / `hash_idl_text` (stacked annotations, typedef aliases, bounded sequences) asserting fail-closed rejection (`false` / `""`) with zero leaks so OOM cannot fall through to a wrong branch.
   - Add unit tests for malformed (`Invalid`), cyclic (`Invalid`), and over-budget (`TooLarge`: `> MAX_DESCRIPTOR_BYTES`, `> MAX_DESCRIPTOR_MESSAGES`, `> MAX_FIELDS`, `> MAX_TEXT_BYTES`) descriptors across `encode_text`, `decodes`, and `validate_bytes`.
   - Update `tests/ros_schema.mjs` and `tests/ros_cdr.mjs` for the typed `Result` WASM ABI and verify Rust/WASM parity.
   - Regenerate and publish MIR on Linux (`snek prove --write --affected ros_schema ros_cdr`, `just upload`, `just prove`) and run `nix develop --command just ci`.

## Hosts

- linux - required for `snek prove --write --affected ros_schema ros_cdr` and `just upload`

## Closes

- [#22](https://github.com/moq-dev/robots/issues/22)

## Related

- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - consumes the `ros_schema` and `ros_cdr` WASM ABIs
