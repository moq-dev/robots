# m4: native Rattle rewrite and crates.io publishing via snek/mir2rs

## Goal

Move the entire production codebase of `moq-dev/robots` off the hand-written Rust workspace (`rs/moq-ros`, `rs/moq-ros-dds`, `rs/moq-ros-zenoh`, `rs/moq-ros-rattle`) onto proven native Rattle (`rattle/`) and a standalone native `moq-ros` executable compiled via [`snek`](https://github.com/kixel-ai/snek) (verified x86-64 / hosted `mir2llvm` across Linux `x86_64`/`aarch64` and macOS `aarch64-darwin`), while publishing reusable per-domain Rust crates to `crates.io` via `snek rs materialize` + `snek release` (retaining `tests/*.rs` parity harnesses and minimal `rustc` for `just test-crate` and `snek rs verify-package`).
