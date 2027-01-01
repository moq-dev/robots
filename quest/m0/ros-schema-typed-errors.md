# [S] Return typed errors from ros_schema descriptors and graph checks

## Goal

`ros_schema`'s descriptor and reference-graph functions say whether memory ran out or the schema is invalid, and `ros_cdr` passes that on, so a caller that retries on `OutOfMemory` never drops a valid schema.

Non-goals: the descriptor wire format, which schemas are accepted, or the text exports for hashing, canonical JSON and JSON Schema that still return an empty string.

## Plan

Decided 2026-12-31 while importing the issue:

- **Fix it in `ros_schema`.** A descriptor format of `ros_cdr`'s own would duplicate this one and drift (rejected).
- **One `DescriptorError { Invalid, OutOfMemory }`.** `ast::ParseError` names parser mistakes that a descriptor can't have (rejected: reusing it). A descriptor over its size cap stays `Invalid`, as `ros_cdr` reports it today.

Implementation guidance:

1. **`rattle/ros_schema/src/descriptor.rt`:** return `Result<_, DescriptorError>` from `encode`, `decode`, `validate` and the text and byte exports around them, including the private `push_*` and `read_*` helpers that allocate. Where a parser fails inside of an export, map `ParseError::OutOfMemory` to `OutOfMemory` and the rest to `Invalid`.
2. **`rattle/ros_schema/src/rihs01.rt`:** `no_cycle_relation` and `references_are_resolved` return `Result<(), DescriptorError>`, where a cycle is `Invalid` and a rank table that can't be allocated is `OutOfMemory`. Restate their `ensures` as `Ok` implying `specs.NoCycle`, and keep the proof that `rattle/ros_schema/proofs/Lib.antt` exports.
3. **`rattle/ros_cdr/src/schema.rt`:** map both variants in `compile_schema_text` and `load`.
4. **Verification:** in `tests/ros_cdr.rs`, `sweep` accepts only `Err(OutOfMemory)`. Sweep the `ros_schema` exports the same way, with no leak, and check that malformed, truncated and cyclic descriptors are `Invalid` in both Rust and WASM. Regenerate and publish the MIR of both crates.

## Hosts

- linux - Rattle MIR proof regeneration requires Linux x86-64 or ARM64

## Required

- [Rewrite ros_cdr float formatting, strict JSON reader, and XCDR2 decoding](/quest/m0/ros-cdr-rewrite.md) - adds `CdrError` and the allocation sweep that this tightens
- [Harden ros_schema parser, IDL subset, JSON Schema, and descriptor decode](/quest/m0/ros-schema-parser-hardening.md) - rewrites the same descriptor functions and adds `validate`

## Closes

- [#22](https://github.com/moq-dev/robots/issues/22)

## Related

- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - binds to these exports
