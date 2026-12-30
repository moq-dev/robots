`moq-dev/robots` is a ROS 2 and robotics stack over [Media over QUIC](https://moq.dev), combining a proven Rattle core (`rattle/` via [`snek`](https://github.com/kixel-ai/snek)), a single-binary Rust IO shell (`rs/`), and TypeScript/WASM browser packages (`js/`). See [README.md](README.md), [VISION.md](VISION.md), and [quest/README.md](quest/README.md).

# Architecture & Quality

- **Public repository discipline:** Keep this repository generic and standalone. Never mention customers, partners, prospects, or private deployment details in code, commits, quests, or issues.
- **Rattle-first, zero divergence:** Put `.msg`/`.idl` schema parsing, RIHS01 type hashing, bidirectional CDR/XCDR ↔ JSON codecs, and ROS-over-MoQ demand/QoS/lease state machines in proven `.rt` crates under `rattle/`. Emit Rust (`mir2rs`) and browser WASM (`snek js`) from the same proven core—never hand-maintain parallel Rust and TypeScript parsers or codecs.
- **Prove maximally; never weaken guarantees:**
  - Pure/sans-IO `rattle/` crates must use `#![never_panics]`, `#![total]`, fail-closed `("", no_more)` defaults in `specs/Allows.antt` (naming only allocating/dropping paths under `fallible_allocations`, never `unrestricted`), and a `<!-- proven -->` table in each crate's `README.md` stating what MIR proves vs. what tests cover.
  - Bound peer-controlled memory, nesting depth, sequence lengths, and CPU; never panic or abort on OOM on hostile wire CDR, malformed `.msg`/`.idl`, or rogue DDS/MoQ peers.
  - Back unproven boundaries (`mir2rs`, `snek js`, RTPS/DDS IO, hardware video encode/decode, MCAP export, browser WebCodecs) with differential oracles (including official ROS 2 `rosidl` RIHS01/CDR fixtures), byte-mutation/truncation fuzzing, OOM-injection tests, and real-relay integration tests.
- **Published `moq-dev/moq` packages & zero lock-in:** Depend on published `moq-dev/moq` crates and `@moq/*` npm packages (or explicitly documented `kixel-00` prerelease pins where tracked in a quest) rather than a `moq/` git submodule. Keep `moq-ros` working against both a local `kixel` daemon and any standalone `moq-relay`.
- **No C++/distro coupling:** Keep the default ROS 2 bridge pure Rust (RTPS/DDS + `$AMENT_PREFIX_PATH` schema loading + optional `rmw_zenoh`). Never add `rclcpp`, `libwebrtc`, or GStreamer build dependencies to the core `moq-ros` binary.
- **Prune and rewrite boldly:** Pre-1.0, prefer clean rewrites and deleting superseded shims over bolting on compatibility layers.
- **Report upstream gaps:** File issues on `moq-dev/moq`, `kixel-ai/kixel`, `kixel-ai/rattle`, or `kixel-ai/snek` with concrete reproducers and workarounds rather than hoarding permanent shims here.

# Development

PRs target `main` (PR branches run no CI; `m0/toolchain-and-ci.md` wires `flake.nix`, `just ci`, and the merge queue).

- Once `m0/toolchain-and-ci.md` lands: run `nix develop .#check --command just check` for docs/quest/workflow edits and `nix develop --command just ci` for code/Rattle edits.
- Regenerate Rattle MIR hashes on x86-64 or ARM64 Linux (`snek prove --write --affected <crate>`), commit updated `rattle/*/mir/` directories, and publish missing packages to `https://mir.moq.dev` with `snek upload`.

Quests: before any work, run `quest context` and follow it, or read https://github.com/kixel-ai/quest/blob/main/docs/context.md where `quest` is not installed, unless this session already holds its rules.
