`moq-dev/robots` is a ROS 2 and robotics stack over [Media over QUIC](https://moq.dev): proven Rattle core (`rattle/`), pure-Rust IO shell (`rs/`), and TypeScript/WASM browser packages (`js/`). See [README.md](README.md), [VISION.md](VISION.md), and [quest/README.md](quest/README.md).

- **Core boundary:** Put wire parsing, RIHS01 hashing, CDR codecs, and QoS/lease kernels once in `rattle/` (`mir2rs` via `rs/moq-ros-rattle` and `snek js` WASM—never parallel Rust/TS codecs). Validate `ros/catalog`, `ros-command.v1` and `ros/lease` in proven `rattle/ros_catalog` against `schemas/*.schema.json` with Rust/WASM golden parity fixtures.
- **Relay-agnostic, bounded:** Keep `moq-ros` working against both a local `kixel` daemon and any standalone `moq-relay`. Bound peer-controlled memory, nesting depth, sequence lengths, and CPU; fail closed (never panic or OOM-abort) on hostile input.
- **Checks:** Run `nix develop .#check --command just check` (docs/quests/workflows/policy) or `nix develop --command just ci` (code/Rattle).

Quests: before any work, run `quest context` and follow it, or read https://github.com/kixel-ai/quest/blob/main/docs/context.md where `quest` is not installed, unless this session already holds its rules.
