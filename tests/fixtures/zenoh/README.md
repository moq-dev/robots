# Zenoh TCP captures

These are the concatenated bytes forwarded in each direction of four TCP
connections. Each file starts with the first two-byte little-endian batch
length. `tx` goes from the client to the router and `rx` goes back. Stream
reads and TCP packet boundaries are immaterial. No bytes were synthesized,
redacted or rewritten. Expect new ZIDs, cookies, timestamps, sequence numbers
and batching on a fresh run.

## Capture procedure

Use a disposable Jazzy ros-base container with `ros-jazzy-rmw-zenoh-cpp`
(0.2.13-1noble.20261212.202420 here), `ros-jazzy-example-interfaces` and
`ros-jazzy-tf2-msgs`. Run it in a private network namespace (Podman
`--network none`) with `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and
`ROS_DOMAIN_ID=78`. Start `rmw_zenohd` on loopback port 7447. Forward
loopback port 7448 to 7447, writing each received buffer to the corresponding
file before forwarding it unchanged. Record only the named clients on 7448.
Disable scouting and listening on those clients. Other nodes connect directly
to 7447.

- `rust` uses Zenoh and zenoh-ext 1.10.2 in client mode. Start the robot
  from [zenoh_interop.py](../../zenoh_interop.py). Declare a bridge node
  token, request liveliness history on `@ros2_lv/78/**`, subscribe to
  `/robot/chat` and `/tf_static`, then query `<tf key>/@adv/**?_max=1`
  with target All, no consolidation and replies on any key. Both retained
  transforms arrived. Republish the chat sample on `/echo` via an advanced
  publisher with depth one, detection and miss detection enabled. Query
  `/robot/add` with AllComplete and 17 + 25, checking the reply is 42.
  The live chat attachment passed a deserialize/serialize identity check.
- `ros` uses the same robot and the interop operator with the `/proxy/`
  prefix replaced by `/` to talk directly. Run the operator in client mode
  via `ZENOH_CONFIG_OVERRIDE`. It received chat, both retained transforms,
  AddTwoInts and Fibonacci feedback and result.
- `edges` uses a fresh router and two Rust sessions. The direct peer
  publishes 65,536 copies of byte 42 with blocking congestion control, then
  deletes `test/bulk`. It answers `test/error` with an error. The recorded
  client subscribes, receives both samples, issues the query, declares and
  removes a liveliness token and a queryable, removes the subscriber, and
  waits for a KeepAlive before closing.

- `mixed` sends 64 numbered messages on one priority, alternating reliable
  and best-effort publishers. It then sends a text/plain Put and a Unicode
  liveliness token. The recorded client asks for liveliness history and
  makes two requests of a queryable that holds both queries. The router
  sends two keyless Timeout replies and both finals. Each direction was
  recorded as one unmodified stream.

Before committing, inspect printable strings and check for the capture host
and user, home directory paths, transport locators and IP addresses. The
sessions use ephemeral identities and no credentials. The chat publisher
token is at byte range `1508..1702` of `rust-rx.bin` and its 33-byte
attachment at `4708..4741`. The Rust oracle in
[wire.rs](../../../rs/moq-ros-zenoh/tests/wire.rs) checks the boundaries
against Zenoh's codec, attachments against zenoh-ext and GIDs against
xxhash-rust. It compares ROS tokens, type names, QoS and topic keys with
[hiroz.tsv](hiroz.tsv). Regenerate those rows when replacing captures,
since new ZIDs change the tokens.

## Liveliness and QoS reference values

[hiroz.tsv](hiroz.tsv) records the output of hiroz-protocol 0.2.1 before
its removal. To reproduce it, use the locked dependencies at `2ff6f7b`.
In `token_parity` in [wire.rs](../../../rs/moq-ros-zenoh/tests/wire.rs),
print the following tab-separated fields from `Rmw::parse_liveliness` for
each captured domain 78 token.

1. `Rmw::node_liveliness_key_expr` for a node (the only field), or
   `Rmw::liveliness_key_expr` for an endpoint. Each matched the input bytes.
2. The endpoint's `topic`.
3. `rmw_zenoh::ros_type_name` of the endpoint's type name.
4. `qos.encode()`.
5. `Rmw::topic_key_expr`.

Also pass a node in domain 7 with ZID `a123`, ID 1, namespace
`/robot/front`, name `camera` and empty enclave through the same formatter,
then its publisher with ID 2, topic `/robot/front/chat`, the captured
`std_msgs/msg/String` hash and default QoS. Sort the rows with
`LC_ALL=C sort -u`.

For the four QoS digests in [test.rs](../../../rs/moq-ros-zenoh/src/test.rs),
call the old bridge's `qos(q).encode()` for each reliability and durability
pair at every KeepLast depth from 1 through 4096 in order. Append a newline
after each string, then compute `xxhash_rust::xxh3::xxh3_128` over each
pair's concatenated bytes. The separate service and client value came from
`QosProfile::default().encode()`.
