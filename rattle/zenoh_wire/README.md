# Zenoh TCP client core

This crate handles the local Jazzy router profile of Zenoh v9. It has no
socket, timer or task. Supply the clock in milliseconds and a whole TCP batch
with its two-byte little-endian prefix. The client uses a U32 resolution (28-bit sequence numbers and
32-bit request IDs), QoS lanes, patch 1 fragmentation and opaque byte
encoding. Other transports, scouting, authentication and extensions outside
this profile are unsupported.

## Driver contract

1. Encode InitSyn, pass InitAck to `ingest`, echo its cookie in OpenSyn
   and pass OpenAck to `ingest`. Schedule KeepAlive and enforce `expired`
   even when the peer is silent. Enforce a local deadline on establishment.
2. Give `ingest` the batch and the 16 empty lanes returned by
   `buffers()`. On error or Close discard the session, buffers, declarations,
   calls and history. Dispatch the first returned transport message and use
   `transport_at` at each returned end until the batch is consumed. Frames
   and KeepAlives may interleave. Close and Fragment are terminal. Iterate
   `decode_message` from each Frame body start to its end. Skip messages marked
   `skipped` and any references to skipped mappings. The `discarded` flag on
   the **ingest result** refers to the batch's sole possible Fragment, even
   when it follows a Frame. For a complete, non-discarded Fragment call
   `take_completed` with that Fragment and decode the assembled message at
   zero. A forward gap,
   new First, Drop or reassembly overflow discards the old partial on that lane.
3. Resolve scoped keys with `resolve` before delivery. Select the sender or
   receiver key table according to the mapping bit. Create one table per
   declaration kind and one for pending queries per side. Store resolved keys,
   bind each declaration or pending query once and unbind on withdrawal,
   ResponseFinal, timeout or cancellation. Reject unresolved or duplicate
   bindings. A suffix can start inside a segment.
4. For output, use `fields`, `encode_message` and `packet` with successive
   offsets, returned `next_sn` and the negotiated batch size. Maintain one transmit sequence
   per priority and reliability. The Zenoh 1.10 pipeline reserves another
   number after the last fragment, as seen in the captured Delete.
5. Subscribe before sending `history_query`. Advertise the publisher's
   `history_key`, parse `history_depth`, iterate `history_sample` oldest
   first, send `history_reply` on the original key and finish with
   ResponseFinal. Each ring holds immutable driver handles. Charge the
   actual raw CDR length, retain the attachment, timestamp and SourceInfo
   from the original Put for deduplication, and drop displaced
   samples. Share one budget across writers and release their reservations
   when dropped. Apply the same live-writer checks to retained replies.

The u16 prefix bounds each batch. Reassembly across all 16 lanes shares
the bridge's `Graph::open` envelope of 64 MiB of CDR plus 65,535 bytes
of overhead. A key, parameters or attachment is at most 65,535 bytes.
Each side has five namespaces (key, subscriber, queryable, token and
query). Each has the ROS catalog limit of 4,096 entries and 1 MiB of key
text. Charging keys separately leaves room for all 4,096 scoped tokens. The history budget allows 4,096
samples and two full-size CDR payloads, matching the outgoing bridge
budget. These are logical byte limits. Drivers account for their own
allocation capacity, handles, pending payloads and send queues separately.
Allocation and drop paths are listed in `specs/Allows.antt`. Growth uses
fallible operations. An allocation failure returns an error.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| Both entry points terminate without panic on MIR. | **Proven** by `total`, `never_panics` and the fail-closed allowance list. |
| Accepted batch sizes are between 3 and 65,537 bytes. Scalar reads respect their supplied maximum and successful span reads fit the input. | **Proven** by `decode_batch`, `z` and `take` postconditions. |
| Each accepted network message advances the cursor. All seven spans end within the message. Key and payload lengths are at most 65,535 bytes and 64 MiB respectively. | **Proven** by `decode_message` postconditions. |
| Transport decoding advances within the input and returns ordered, in-bounds ZID, cookie and body spans. | **Proven** by `transport_at` postconditions. |
| A successful reservation replaces exactly the old count and bytes within both limits. Rejection preserves the previous budget. | **Proven** by `charge` postconditions. |
| Contiguous receive steps bound the accumulated length and reset it on completion. | **Proven** by `receive` postconditions. |
| Handshake, message contents, fragmentation, half-range sequence and forward-gap handling, declaration lifetimes, ring eviction, lease expiry and allocation failures match the driver contract. | **Tested** with [TCP captures](../../tests/fixtures/zenoh/README.md), independent Rust codec comparisons, Rust and WASM replay, fault injection and seeded simulation. |
<!-- /proven -->
