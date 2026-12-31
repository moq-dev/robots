# [M] Harden ros_schema, prune fixtures, and prove cycle-freedom

## Goal

Harden `rattle/ros_schema` into a lean, fail-closed ROS 2 schema parser, RIHS01 type hasher, and Draft 2020-12 JSON Schema generator: move and prune test fixtures out of `rattle/ros_schema/` so MIR proof hashes track only crate sources, fix the fail-open OOM cycle-detection bug and `.msg` parser edge cases, delete the brittle `split_once` `catalog.rt` JSON codec and test-only exports, complete the formal cycle-freedom MIR proof, and fix `rattle/sha256` documentation and `quest.toml` triggers.

Non-goals: building a general-purpose JSON parser in Rattle (handled by `serde_json` in `rs/` and native JSON in `js/`), implementing CDR transcoding (owned by `/quest/m0/ros-cdr-codec.md`), or replacing `rattle/sha256` with an external dependency before `kixel-ai/snek#816` lands.

## Plan

Decided 2026-12-30 with the maintainer (`/quest-plan` after 24h audit):

- **Right-size `rattle/ros_schema` to parsing, RIHS01 hashing, and JSON Schema generation; remove `catalog.rt`'s `split_once` JSON codec and test-only exports.** ✅ Keeps `rattle/ros_schema` focused on proven wire-critical schema/hashing logic and moves the `ros/catalog` wire contract to one canonical, versioned JSON Schema (`schemas/ros-catalog.v1.schema.json`) + golden parity fixtures validated by both `rs/` (`serde_json`) and `js/` rather than maintaining a fragile string-splitting JSON parser and hardcoded test exports inside a proven crate (rejected: rewriting `catalog.rt` with a full bounded JSON tokenizer inside Rattle; moving `ros_bridge` out of Rattle).

Implementation guidance:

- **Fixture pruning & MIR source isolation:**
  - Move only the ~44 actively tested Jazzy and Humble `.msg`/`.srv`/`.action`/`.idl` and canonical JSON fixtures out of `rattle/ros_schema/fixtures/` into `tests/fixtures/ros_schema/`, and delete the ~636 unused fixture files (including the unused `generated/**` dumps).
  - Update `tests/ros_schema.rs` paths accordingly so `rattle/ros_schema/mir/sources.sha256` hashes only crate sources (`snek.toml`, `src/`, `specs/`, `proofs/`, and `rattle/sha256`), not test fixtures (upstream tracking: https://github.com/kixel-ai/snek/issues/815).
- **Fail-closed OOM & parser correctness:**
  - Change `rihs01::reachable` to return `Option<bool>` (or `Result`) so OOM in `work.try_push`/`seen.try_push` fails closed instead of returning `false` and passing `!reachable(...)` in `references_are_acyclic` and `references_are_resolved`.
  - Remove dead unbounded `Message.constants` allocation in `ast::parse_msg` (validate and discard constant lines without allocating an unbounded `Vec<Field>`, or cap them under `MAX_FIELDS` if retained).
  - Fix `#` comment stripping in `ast::parse_msg` so `#` inside quoted default/constant string literals (e.g. `string COLOR="#ff0000"`) is not truncated.
- **Prune `catalog.rt` JSON codec & establish canonical `schemas/ros-catalog.v1.schema.json`:**
  - Commit the single canonical, versioned Draft 2020-12 JSON Schema at `schemas/ros-catalog.v1.schema.json` defining `version`, `types`, `topics`, `services`, `actions`, `cameras`, and `qos_profiles`, carrying over the peer-memory bounds from `catalog.rt` (`MAX_CATALOG_BYTES = 1 MiB` enforced before JSON parse, `MAX_CATALOG_ENTRIES = 4096` as `maxItems` on every collection, and strict `additionalProperties: false` / `RIHS01_<64-hex>` hash patterns). Add canonical valid and malformed golden fixtures under `tests/fixtures/ros_catalog/` so both Rust (`rs/moq-ros-dds`) and TypeScript (`@moq/ros`) enforce the exact same contract without divergence.
  - Remove `Catalog`, `CatalogType`, `CatalogTopic`, `CatalogService`, `CatalogAction`, `CatalogCamera`, `encode`, `decode`, `valid_definition`, and all `catalog_*` / `catalog_round_trip_*` exports (including hardcoded `"/demo"` and `"front \"left\""` test helpers) from `rattle/ros_schema` and `rattle/ros_schema/snek.toml`.
  - Keep Draft 2020-12 JSON Schema generation (`json_schema`, `json_schema_with_references`, and their clean Rust/WASM exports) alongside `.msg`/`.srv`/`.action`/`.idl` parsing and RIHS01 hashing, with fail-closed `specs/Allows.antt` (`("", no_more)` default).
- **Formal cycle-freedom MIR proof (closing issue #7):**
  - Define the bounded graph reachability relation over the root and resolved reference set and formally prove in Rattle MIR that an accepted resolution has no cycle from any node back to itself, independent of allocation success. (The catalog round-trip proof originally tracked alongside cycle-freedom in issue #7 is superseded by removing the catalog JSON codec from `ros_schema`.)
  - Update `rattle/ros_schema/README.md`'s `<!-- proven -->` table to reflect the exact proven vs. tested guarantees.
- **`rattle/sha256` & `quest.toml` hygiene:**
  - Clean up `rattle/sha256/README.md` by removing broken `snek` links (`../snek_runner/README.md`, `../test_runner.sh`) and unrelated `snek` compiler-hashing benchmarks, noting https://github.com/kixel-ai/snek/issues/816 as the upstream follow-up for shared proven Rattle crate dependencies.
  - Add `"rattle/sha256/**"` to `[tests.ros_schema].paths` in `quest.toml` (and drop redundant `quest.toml`/`justfile` entries already covered by `invalidate_all`).
- **Verification:**
  - Regenerate `rattle/ros_schema/mir/` on Linux (`snek prove --write --affected ros_schema`), assert `sources.sha256` contains zero fixture paths, and publish updated MIR (`snek upload`).
  - Run Rust (`mir2rs`) and WASM (`snek js`) parity tests, including an OOM-injection test that specifically fails allocations during cycle detection on a cyclic graph (verifying fail-closed rejection) and parser tests for `#` inside quoted string defaults/constants.

## Closes

- [#7](https://github.com/moq-dev/robots/issues/7) - completes the cycle-freedom MIR proof (catalog round-trip codec is pruned from `ros_schema`)

## Related

- [Proven Rattle bidirectional CDR/XCDR codec (ros_cdr)](/quest/m0/ros-cdr-codec.md) - consumes `ros_schema`'s AST directly inside Rattle
- [Shared build-time Rust bindings for Rattle crates (moq-ros-rattle)](/quest/m0/rust-rattle-bindings.md) - compiles and exposes `ros_schema` to the Rust workspace
- [Pure-Rust RTPS/DDS bridge and zero-config CLI (moq-ros up and join)](/quest/m1/dds-rtps-bridge.md) - produces and validates `ros/catalog` JSON against `schemas/ros-catalog.v1.schema.json` using `ros_schema` RIHS01 hashes and definitions
- [TypeScript and WASM SDK (@moq/ros)](/quest/m2/js-ros-sdk.md) - consumes and validates `ros/catalog` JSON against `schemas/ros-catalog.v1.schema.json` and `tests/fixtures/ros_catalog/`

## Hosts

- linux - Rattle proving requires x86-64 or ARM64 Linux
