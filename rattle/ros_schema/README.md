# ROS schema and RIHS01

Bounded parsing of ROS 2 `.msg` and `.srv` definitions, canonical REP-2011 type-description JSON, and pure SHA-256 RIHS01 hashing live here. The same Rattle sources feed generated Rust and browser WASM bindings.

The parser refuses oversized input, malformed identifiers and types, duplicate service separators, and field counts above the static cap. Comments and default assignments do not enter the hashable representation.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Inputs are bounded before allocation. | **Tested** by `MAX_INPUT_BYTES`, `MAX_FIELDS`, and fallible parser errors. |
| Comments and defaults do not affect the canonical message hash. | **Tested** by parser normalization and canonical JSON construction. |
| RIHS01 uses the REP-2011 canonical JSON field order and SHA-256. | **Tested** by the pure-Rattle implementation and Rust/WASM parity suite. Official Jazzy/Kilted golden fixtures remain required before release. |
| Rust and browser bindings share one implementation. | **Tested** through `snek.toml` exports for both generated targets. |
<!-- /proven -->
