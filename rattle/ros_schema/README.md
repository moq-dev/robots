# ROS schema and RIHS01

Bounded parsing of ROS 2 `.msg`, `.srv`, `.action`, and `.idl` definitions, canonical REP-2011 type-description JSON, and pure SHA-256 RIHS01 hashing live here. The same Rattle sources feed generated Rust and browser WASM bindings.

The parser refuses oversized input, malformed identifiers and types, duplicate service separators, and field counts above the static cap. Comments and default assignments do not enter the hashable representation.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Every pure `ros_schema` function is total and panic-free. | **Proven** by the Rattle MIR; generated Rust and WASM are exercised by the differential tests below. |
| Allocation and loop effects in this crate are bounded and fail closed. | **Proven** by the Rattle MIR and explicit `try_*` paths; parser and serializer failures return errors or empty bindings. |
| Reference graph checks use a certifying topological-rank relation and fail closed on allocation failure. | **Proven** by the bounded rank verifier and `Path` induction in `proofs/Lib.antt`; allocation failure returns rejection and is covered by Rust tests. |
| Inputs are bounded before allocation. | **Tested** by `MAX_INPUT_BYTES`, `MAX_FIELDS`, `MAX_REFERENCES`, and fallible parser errors. |
| Comments and defaults do not affect the canonical message hash. | **Tested** by parser normalization, default-value fixtures, and canonical JSON construction. |
| RIHS01 uses the REP-2011 canonical JSON field order and SHA-256. | **Tested** by the pure-Rattle implementation, Rust/WASM parity, and committed official Jazzy/Humble generator fixtures. |
| Nested references are resolved and emitted in canonical type-name order, with cycle rejection. | **Tested** by the Pose reference corpus, long-chain and allocation-failure cycle tests. |
| Draft 2020-12 object schemas are generated from the AST. | **Tested** by the generated schema binding and bounded field mapping. |
| Bounds are canonical, positive decimal values and message fields are unique and text-bounded. | **Tested** by zero, leading-zero, duplicate-field, and oversized-text cases in Rust and WASM. |
| IDL lowering preserves ROS distinctions: `char` (id 13, against 3 in `.msg`), wide strings, empty structs, sequence bounds, and stacked annotations. | **Tested** by comparing IDL hashes with their `.msg` equivalents in Rust and WASM. |
| Canonical JSON and JSON Schema output never grows past `MAX_HASH_BYTES`. | **Tested** by over-budget messages in Rust and WASM; every append checks the cap first. `json_escape` is uncapped for `ros_cdr`, which owns a larger cap. |
| `descriptor::decode` checks every local field invariant in O(bytes), without the reference graph. | **Tested** by per-field tampering and by truncating and mutating every byte in Rust, and by tampering in WASM. |
| `descriptor::validate` and `encode` accept references in any order, including unused ones, and reject unresolved, duplicate, or cyclic ones. | Acyclicity is **proven** by the bounded rank verifier. Resolution, uniqueness, and ordering are **tested** in Rust and WASM. |
| Rust and browser bindings share one implementation. | **Tested** through `snek.toml` exports for both generated targets. |
<!-- /proven -->
