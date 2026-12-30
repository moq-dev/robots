# [M] Proven Rattle ROS schema parser and RIHS01 hasher (ros_schema)

## Goal

Ship `rattle/ros_schema`: a proven `#![never_panics]` `#![total]` Rattle crate that parses ROS 2 `.msg`, `.srv`, `.action`, and standard ROS 2 `.idl` type definitions into a bounded canonical AST, computes standard **RIHS01** type hashes (`TypeDescription` canonical JSON + SHA-256) independent of comments or whitespace so Humble/Jazzy/Kilted/Lyrical interoperate, and emits JSON Schema plus canonical `ros/catalog` metadata for both Rust (`mir2rs`) and browser WASM (`snek js`).

Non-goals: filesystem scanning of `$AMENT_PREFIX_PATH` or DDS XTypes wire queries (owned by `/quest/m1/dds-rtps-bridge.md`), CDR payload encoding/decoding (owned by `/quest/m0/ros-cdr-codec.md`), or arbitrary non-ROS CORBA IDL extensions.

## Plan

- **Canonical type AST (`rattle/ros_schema/src/ast.rt`):**
  - Support all ROS 2 primitive types (`bool`, `byte`, `char`, `float32`, `float64`, `int8`..`int64`, `uint8`..`uint64`, `string`, `wstring`, bounded strings), fixed arrays (`T[N]`), bounded sequences (`T[<=N]`), unbounded sequences (`T[]`), nested message references (including `builtin_interfaces/Time`, `Duration`, relative/package-qualified names), constants, and default values.
  - Normalize `.srv` (`Request` + `Response` separated by `---`) and `.action` (`Goal` + `Result` + `Feedback` separated by two `---` dividers, plus synthetic `_SendGoal`, `_GetResult`, `_FeedbackMessage` service/topic wrappers per ROS 2 REP-2011).
  - Enforce hard static caps (max fields per type, max nesting depth, max referenced types, max identifier/default lengths, max input bytes) with fallible allocations (`specs/Allows.antt` fail-closed `("", no_more)` default) so hostile `.msg`/`.idl` inputs never panic, recurse infinitely, or OOM.
- **RIHS01 type hashing (`rattle/ros_schema/src/rihs01.rt`):**
  - Implement REP-2011 / `rosidl_generator_type_description` canonical `TypeDescription` serialization (`type_description` + lexicographically sorted `referenced_type_descriptions`, canonical type IDs, normalized field order, no comments or whitespace) and pure-Rattle SHA-256 producing `RIHS01_<64-hex>`.
  - This eliminates LiveKit `ros-portal`'s comment-sensitive raw `.msg` hash mismatch across ROS 2 distros.
- **JSON Schema & `ros/catalog` codec (`rattle/ros_schema/src/catalog.rt`):**
  - Generate standard JSON Schema (Draft 2020-12) from the canonical AST for browser UI forms and non-ROS consumers.
  - Define and serialize/deserialize the versioned `ros/catalog` JSON payload describing a robot's topics, services, actions, cameras, QoS profiles, type names, RIHS01 hashes, and deduplicated canonical type definitions.
- **Proofs & differential verification:**
  - Prove `#![never_panics]`, `#![total]`, cycle-free type resolution, and canonical catalog encode/decode round-trip in Rattle.
  - Differential-test `rihs01` hashes against a committed golden fixture corpus generated with official ROS 2 Jazzy (or Kilted) `rosidl_generator_type_description` (RIHS01 first shipped in Iron, not Humble) covering `std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `tf2_msgs`, `std_srvs`, `rcl_interfaces`, and `action_msgs`. Run Humble's `.msg` files through the same canonical generator to assert 100% hash equality for structurally unchanged types (including under injected comment/whitespace mutations) and hash inequality as a negative control for types whose fields genuinely changed between Humble and Jazzy (such as `sensor_msgs/Range`).
  - Run Rust (`mir2rs`) and browser WASM (`snek js`) parity, byte-mutation fuzzing, and OOM-injection suites.

## Required

- [Bootstrap snek/Rattle toolchain, Nix dev shell, workspaces, and CI](/quest/m0/toolchain-and-ci.md) - needs the `snek` workspace and proof runner

## Related

- [Proven Rattle bidirectional CDR/XCDR codec (ros_cdr)](/quest/m0/ros-cdr-codec.md) - consumes `ros_schema`'s canonical AST to transcode wire CDR and JSON
- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - feeds local `.msg`/`.idl` text into `ros_schema` to build `ros/catalog`

## Hosts

- linux - Rattle proving requires x86-64 or ARM64 Linux
