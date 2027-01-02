# ROS schema and RIHS01

Bounded parsing of ROS 2 `.msg`, `.srv`, `.action`, and `.idl` definitions, canonical REP-2011 type-description JSON, and pure SHA-256 RIHS01 hashing live here. The same Rattle sources feed generated Rust and browser WASM bindings.

The parser refuses oversized input, malformed identifiers and types, duplicate service separators, and field counts above the static cap. Comments and default assignments do not enter the hashable representation.

Use the `*_with_references_text` bindings with an empty reference string for standalone messages. Reference records are sorted by normalized type name, and records prefixed with `idl:` are parsed with the IDL parser. The IDL bindings (`hash_idl_text`, `idl_canonical_json_text`, `idl_dependencies_text`) return `IdlError` so catalog discovery can skip files with no matching struct while rejecting duplicate or malformed definitions (including invalid type names). `msg_dependencies_text` and the `srv_part_*` / `action_part_*` bindings extract normalized dependencies and per-section hashes/canonical JSON without line scanning in callers.

The internal `RSC\x02` descriptor is bounded to 4 MiB including the root and up to 512 references. Use `ros_cdr::compile_schema_text`, `ros_cdr::compile_idl_text`, or `ros_cdr::compile_type_description` followed by `ros_cdr::open_schema` to build an immutable handle for repeated frame conversions, and `ros_cdr`'s `*_type_description` bindings (which reuse `ros_cdr::json`) to hash, render `ros2msg`, or emit JSON Schema directly from REP-2011 `TypeDescription` JSON.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Every pure `ros_schema` function is total and panic-free. | **Proven** by the Rattle MIR; generated Rust and WASM are exercised by the differential tests below. |
| Graph validation uses no heap and accepts only acyclic graphs. | **Proven** by the `no_more` default in `specs/Allows.antt` for `descriptor::validate` and the graph helpers, and by the rank verifier and `Path` induction in `proofs/Lib.antt`. Kahn’s algorithm uses fixed stack arrays for incoming counts, the queue and ranks. The verifier checks each node and each nested name against the same rank function. Each lookup takes at most ten probes for 512 sorted references. |
| CDR schema compilation distinguishes invalid data, size limits and exhaustion. IDL parsing and hashing reject allocation failures. | **Tested** with invalid and over-budget inputs in Rust and WASM and by failing each allocation in Rust and checking the result and live bytes. |
| Inputs are bounded before allocation. | **Tested** by `MAX_INPUT_BYTES`, `MAX_FIELDS`, `MAX_REFERENCES`, and fallible parser errors. |
| Comments and defaults do not affect the canonical message hash. | **Tested** by parser normalization, default-value fixtures, and canonical JSON construction. |
| RIHS01 uses the REP-2011 canonical JSON field order and SHA-256. | **Tested** by the pure-Rattle implementation, Rust/WASM parity, and committed official Jazzy/Humble generator fixtures. |
| Nested references are resolved and emitted in canonical type-name order, with cycle rejection. | **Tested** by the Pose reference corpus, long chains, cyclic inputs and comparison against transitive closure for every directed graph on three names. |
| Draft 2020-12 object schemas are generated from the AST, with every field required except the omitted placeholder of empty messages. | **Tested** by the generated schema binding, bounded field mapping, and exact root and `$defs` schemas of empty messages in Rust and WASM. |
| Bounds are canonical, positive decimal values and message fields are unique and text-bounded. | **Tested** by zero, leading-zero, duplicate-field, and oversized-text cases in Rust and WASM. |
| IDL lowering preserves ROS distinctions: `char` (id 13, against 3 in `.msg`), wide strings, empty structs, sequence bounds, and stacked annotations. | **Tested** by comparing IDL hashes with their `.msg` equivalents in Rust and WASM. |
| Canonical JSON and JSON Schema output never grows past `MAX_HASH_BYTES`. | **Tested** by over-budget messages in Rust and WASM; every append checks the cap first. |
| `ros_cdr::open_schema` checks the field ranges, ranks, key spans and permutation before exposing the table. | **Tested** by per-field tampering and by truncating and mutating every byte in Rust. |
| `ros_cdr::compile_schema_text`, `compile_idl_text`, and `compile_type_description` sort references and reject unresolved, duplicate, or cyclic ones. | Acyclicity is **proven** by the bounded rank verifier. Resolution, reachability, uniqueness, and ordering are **tested** in Rust and WASM. |
| Rust and browser bindings share one implementation. | **Tested** through `snek.toml` exports for both generated targets. |
<!-- /proven -->
