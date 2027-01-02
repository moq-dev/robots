# Flight recorder captures

The release build at 2dd629e produced both files in the same run of
`rs/moq-ros/tests/record.rs` on Linux aarch64 with a standalone relay.
The only test change retained its temporary directory. The DDS publisher
sends two UInt32 ticks, a latched TFMessage and x264 Annex B video. The
lease goes from idle through claim to estop.

- `dump.mcap` came from the live 30 second ring.
- `export.mcap` came from the recovered archive via `export mcap --zstd`.

Both use mcap-rust 0.26.0. The uncompressed inner records are identical.
