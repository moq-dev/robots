# ROS schema and RIHS01

Bounded parsing of ROS 2 `.msg` and `.srv` definitions, canonical REP-2011 type-description JSON, and pure SHA-256 RIHS01 hashing live here. The same Rattle sources feed generated Rust and browser WASM bindings.

The parser refuses oversized input, malformed identifiers and types, duplicate service separators, and field counts above the static cap. Comments and default assignments do not enter the hashable representation.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Inputs are bounded before allocation. | **Tested** by `MAX_INPUT_BYTES`, `MAX_FIELDS`, and fallible parser errors. |
| Comments and defaults do not affect the canonical message hash. | **Tested** by parser normalization, default-value fixtures, and canonical JSON construction. |
| RIHS01 uses the REP-2011 canonical JSON field order and SHA-256. | **Tested** by the pure-Rattle implementation, Rust/WASM parity, and committed official Jazzy/Humble generator fixtures. |
| Nested references are resolved and emitted in canonical type-name order. | **Tested** by the Pose reference corpus and the bounded reference-set API. |
| Catalog payloads round-trip without dropping type entries. | **Tested** by single- and multi-type catalog round trips. |
| Draft 2020-12 object schemas are generated from the AST. | **Tested** by the generated schema binding and bounded field mapping. |
| Rust and browser bindings share one implementation. | **Tested** through `snek.toml` exports for both generated targets. |
<!-- /proven -->
