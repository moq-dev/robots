# ROS schema and RIHS01

Bounded parsing of ROS 2 `.msg` and `.srv` definitions, canonical REP-2011 type-description JSON, and pure SHA-256 RIHS01 hashing live here. The same Rattle sources feed generated Rust and browser WASM bindings.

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
| Bounds are canonical, positive decimal values and message fields are unique and text-bounded. | **Tested** by zero, leading-zero, duplicate-field, and oversized-text cases in the Rust/WASM parity suite. |
| IDL primitive and annotation lowering preserves ROS distinctions, including `char`, wide strings, empty structs, and sequence bounds. | **Tested** by the IDL subset corpus in the Rust/WASM parity suite. |
| Descriptor encoding validates local invariants and the complete resolved reference graph before setup. | **Proven** by the bounded validator and **tested** through tamper, duplicate, dependency-order, and cycle fixtures. |
| Rust and browser bindings share one implementation. | **Tested** through `snek.toml` exports for both generated targets. |
<!-- /proven -->
