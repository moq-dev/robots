# Streaming ROS MCAP v0

This is the binary codec for the ROS recorder's subset of [MCAP v0](https://mcap.dev/spec).
It handles ROS 2 message definitions, CDR (including CompressedVideo)
and schemaless JSON. It rejects extensions outside this profile, including
attachments, channel metadata and compression other than Zstandard.

Start a reader with the eight magic bytes. Give `record_size` nine bytes
before fetching a record, then `decode` that complete record. All spans
refer to the framed record. For a chunk, pass the stored slice or the
bounded decompressor's output to `advance`. Every other record takes an
empty slice. Commit a recording only after `end` accepts the exact tail at
EOF. MCAP defines zero as an omitted CRC. The callback must respect
`Chunk.raw` even when the compressed frame advertises a larger output.
Indexes are decoded as bounded spans. Sequential verification never seeks
to an untrusted index position.

The 64 MiB message and 1 MiB string limits come from the recorder's bulk
frame and catalog limits. The old writer checked its 1 MiB target before
adding the next message. A raw chunk can therefore include that target
plus a full bulk frame and its 31 bytes of framing. The record allowance
adds 1 MiB for the chunk header and Zstandard expansion. Channel maps
have at most 65,536 ten-byte entries, one per possible channel ID.

Writers append the payload after `message` and stored bytes after `chunk`.
Use `location` for each message index entry and `channel_value` for each
offset or count. The driver spools chunk indexes to disk for the summary.
The driver owns two 16 MiB arenas and anonymous scratch files. Sort each
run with `ordered`, check each emit with `pop` and write to `file_slot`.
For a merge pass use `batch` to select up to 32 inputs and the destination.
Load one header per run into a vector of `RunHead`s. Call `next` until it
returns `None`, reading the payload from the selected slot and replacing
its key and size only when `refill` is set. The core updates the counts.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Calls terminate without panics. Only the encoder can request fallible allocations. | **Proven** on MIR by `total`, `never_panics` and the allocation allowlist. Allocation failure is **tested**. |
| Accepted record sizes, field spans and decompressed chunks are bounded. The outer cursor advances by exactly one frame. | **Proven** by `record_size`, `span`, `check_chunk` and `advance`. |
| Each successful writer encodes the opcode and exact bounded body size, including external Message and Chunk payloads. Chunk sizes agree with the raw and stored lengths. | **Proven** by `Framed` on every record encoder (including zero-allocation `message_header`) and by `chunk`. |
| CRC32 implements the specified table fold. A checked chunk with a nonzero CRC matches that fold. | **Proven** by `sixteen`, `update`, the loop invariant and `check_chunk`. All sixteen tables (4,096 entries) and `combine` (which is **proven** total, panic-free, and allocation-free) are **tested** against bitwise IEEE CRC32. |
| Each admitted run entry fits both arenas. Batches have at most 32 runs and each accepted emit preserves lexicographic time, channel and sequence order. | **Proven** by `run`, `batch`, `ordered`, `pop` and `next`. Winner selection, refill, run transport, compression and index construction are **tested**. |
| Old compressed and plain captures decode correctly. New files work with mcap-rust sequential and indexed reads. | **Tested** against the flight recorder captures and a live relay. |
