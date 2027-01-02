# ROS on Zenoh

This is the ROS layer above [zenoh_wire](../zenoh_wire/README.md). It has
no network or clock. The driver supplies the signed sequence number and
nanosecond timestamp for each attachment and a stable catalog index per
exact ROS data key. Check against the local wrapper RIHS01, including for
service and action types. Never reuse an index while an endpoint or call
still refers to it.

* Parse the resolved live token and call `observe` with the catalog key
  and configured bridge node name. Use the same name throughout the snapshot.
  Repeated puts must agree with the key and stored endpoint, including the
  channel and bridge classification.
  Names use `%` in the token and `/` on the data path. The GID is seedless
  XXH3-128 in little-endian order over the original token bytes. The
  implementation accepts 17 through 65,535 bytes, covering all tokens.
  ZIDs and GIDs are protocol identities and provide no authentication.
* `observe` uses `parse_token`, which requires a complete profile just
  like `parse_qos`. The Rust bridge uses `parse_endpoint` on key expressions
  already validated by Zenoh. This entry point shares the
  parser and accepts the earlier bridge's short QoS profiles, omitted
  duration fields, opaque ASCII node metadata and numeric spellings.
  Compare the decoded type and RIHS01 with the local catalog. Always take
  the GID from the original key. `format_token` can normalize these
  spellings or reject legacy values such as liveliness kind 2.
* Discovery charges each live endpoint once against the same 4,096 entry
  and 1 MiB token budgets as the bridge's ROS catalog. On overflow or
  allocation failure discard the snapshot and rebuild it from liveliness
  history. `reader` exposes native subscription presence and the separate
  transport match. Both must hold before writing. Gate incoming live and
  historical data with `writer`. Use `history_depth` to bound advertised
  history against the shared catalog limit.
* `route` takes the client GID from the attachment and the local ZID rank.
  It assumes unique bridge ZIDs and the same complete live graph at each
  candidate. For each matching remote service it accumulates two facts by
  Boolean OR. A native service or smaller bridge blocks election, and a
  different ZID indicates peers. Thus the order of endpoints cannot affect
  the result. At most the first bridge in Zenoh's byte order can start
  work. Bridge-originated calls are rejected. For get_result and cancel_goal,
  a previous owner may still act on its own goals. The elected bridge must
  check peers before taking such work. The driver owns the goal table.
* Match replies against the pending request ID, exact key, GID and sequence.
  The attachment is the 33-byte Zenoh serialization of two little-endian
  signed 64-bit integers, byte 16 and a 16-byte GID. Service payloads use
  the bridge's 4 MiB RPC limit. Topic CDR is bounded at 64 MiB.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| All paths terminate without panic on MIR. | **Proven** by `total`, `never_panics` and the fail-closed allowance list. String and vector growth is fallible. |
| Accepted endpoint tokens fit the 65,535-byte key bound. KeepLast maps zero to 42 and preserves positive depths before the catalog cap. | **Proven** by `parse_endpoint` and `keep_last` postconditions. |
| Successful attachment decoding requires exactly 33 bytes. | **Proven** by `decode_attachment`. The length byte and contents are **tested** against zenoh-ext and the [captured publisher](../../tests/fixtures/zenoh/README.md). |
| Successful discovery updates leave at most 4,096 endpoints and 1 MiB of charged token bytes. | **Proven** by `observe` postconditions. |
| Writer and RPC admission bound payload sizes, history depth is within 1 through 4,096, and write permission requires both matches and an intact graph. | **Proven** by `writer`, `matches_reply`, `history_depth` and `reader` postconditions. |
| The rank comparison is lexicographic. Both election flags equal the OR of the corresponding votes over the complete endpoint list. Only same-channel services on another ZID vote. A native service or smaller bridge vetoes new work. | **Proven** by `precedes`, `elect`, `vote`, `election`, `route` and the `fold` loop invariant. |
| A bridge client cannot forward. A blocked candidate can only reject or check ownership of an existing goal. Overflow rejects all calls. | **Proven** by `route_from`, `decision` and `route`. Client lookup and end-to-end routing are **tested** for all permutations of the small graphs. |
| For canonical tokens, QoS, data keys, GIDs, discovery accounting and reply correlation agree with the bridge. | **Tested** with Rust and WASM fixtures, forced allocation failure, [hiroz-protocol goldens](../../tests/fixtures/zenoh/README.md) and independent Zenoh and xxhash-rust comparisons. |
<!-- /proven -->
