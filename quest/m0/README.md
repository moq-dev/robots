# m0: toolchain, CI, and proven Rattle ROS core

## Goal

Stand up the `moq-dev/robots` development, proof, and CI environment and ship the three proven `#![never_panics]` `#![total]` Rattle crates (`ros_schema`, `ros_cdr`, `ros_bridge`) that compile once via [`snek`](https://github.com/kixel-ai/snek) to both Rust (`mir2rs`) and browser WebAssembly (`snek js`), establishing the shared zero-divergence foundation for the Rust CLI/bridge and TypeScript browser SDK.
