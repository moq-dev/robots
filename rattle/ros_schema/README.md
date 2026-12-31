# ROS schema and RIHS01

Bounded parsing of ROS 2 `.msg` and `.srv` definitions, canonical REP-2011 type-description JSON, and pure SHA-256 RIHS01 hashing live here. The same Rattle sources feed generated Rust and browser WASM bindings.

The parser refuses oversized input, malformed identifiers and types, duplicate service separators, and field counts above the static cap. Comments and default assignments do not enter the hashable representation.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Every pure `ros_schema` function is total and panic-free. | **Proven** by the Rattle MIR; generated Rust and WASM are exercised by the differential tests below. |
| Allocation and loop effects in this crate are bounded and fail closed. | **Proven** by the Rattle MIR and explicit `try_*` paths; parser and serializer failures return errors or empty bindings. |
| Reference traversal terminates without underflow and rejects cycles fail-closed. | **Proven** by the bounded work-list invariant and loop-measure lemmas in `proofs/Lib.antt`; allocation failure returns rejection and is covered by Rust/WASM tests. |
| Inputs are bounded before allocation. | **Tested** by `MAX_INPUT_BYTES`, `MAX_FIELDS`, `MAX_REFERENCES`, and fallible parser errors. |
| Comments and defaults do not affect the canonical message hash. | **Tested** by parser normalization, default-value fixtures, and canonical JSON construction. |
| RIHS01 uses the REP-2011 canonical JSON field order and SHA-256. | **Tested** by the pure-Rattle implementation, Rust/WASM parity, and committed official Jazzy/Humble generator fixtures. |
| Nested references are resolved, acyclic, and emitted in canonical type-name order. | **Proven** by the cycle-freedom MIR relation and **tested** by the Pose reference corpus, long-chain and allocation-failure cycle tests. |
| Draft 2020-12 object schemas are generated from the AST. | **Tested** by the generated schema binding and bounded field mapping. |
| Rust and browser bindings share one implementation. | **Tested** through `snek.toml` exports for both generated targets. |
<!-- /proven -->
