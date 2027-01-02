# moq-ros

Both `moq-ros up <url>` and `moq-ros join <url>` accept `--rmw auto|dds|zenoh`. The default `auto` selects Zenoh when a router answers on TCP port 7447 on localhost at startup. Otherwise it selects DDS. Use `--rmw zenoh` to require a connection to the local router or peer. Source the ROS workspace on the bridge host so its installed message, service and action definitions are available through `AMENT_PREFIX_PATH`.

## Relay URLs, session lifecycle, and token rotation

Relay commands accept every transport scheme supported by `moq-tokio`: `http`, `https`, `moql`, `moqt`, `ws`, `wss`, `tcp`, `tls`, and `unix` (for local `kixel` daemons). Every relay client tags its `SETUP` `implementation` parameter as `moq-ros/<version>` and explicitly closes its MoQ session and transport on exit so peers do not wait for an idle timeout.

Pass `--token <jwt>`, or `--token-file <path>` (mutually exclusive with `--token`) to load one or more newline-separated tokens from disk; `topic`, `graph`, `mcp`, `foxglove`, `record`, `dump`, and `replay` also fall back to `MOQ_TOKEN` when neither flag is set, while `up`, `join`, `service`, and `action` take credentials explicitly. Reads are bounded (64 KiB) and fail closed on missing, empty, invalid, or oversized files without printing any token. Long-lived commands (`up`, `join`, `record`, `replay`, `foxglove`, `mcp`) watch `--token-file` and reload it on `SIGHUP` (Unix) or periodically, pushing updated tokens over the in-band MoQ auth stream without reconnecting or latching E-stop.

## Publishing a robot to `join`

On `moq-lite-07`, a live publisher must give the `ros` route and every `ros/lease` snapshot's `broadcast_identity` the same named identity. Use it for the robot's camera and audio routes too. Keep it through relay reconnects and choose a fresh one when the robot restarts.

`join` compares the announcement with the first lease of each broadcast. Matching identities start live forwarding immediately. A different named identity means a recording, as produced by `moq-ros replay`, which preserves the original lease. In that case `join` reports the mismatch and waits for both `ros/lease` and `ros/catalog` to finish before forwarding topics and cameras from the shared playhead. A live publisher with mismatched identities will keep it waiting.

Recordings omit separate audio broadcasts. During playback `join` ignores those entries in the recorded catalog so it cannot pick up a live microphone at the same path.

When an older transport assigns an identity per path, `join` starts live and attempts playback after both tracks finish. Timed replay requires a transport that preserves media timestamps, such as `moq-lite-07`.

## Remote topics

The `topic` and `graph` commands inspect and drive a robot running `moq-ros up` and need no ROS installation. Schemas come from the robot's catalog.

```sh
export MOQ_URL=https://relay.example.com/fleet/bot-42
moq-ros topic list --types
moq-ros topic echo /odom --once
moq-ros topic pub /indicator std_msgs/msg/Bool '{"data":true}' --once
moq-ros topic pub /cmd_vel geometry_msgs/msg/Twist '{"linear":{"x":0.2,"y":0,"z":0},"angular":{"x":0,"y":0,"z":0}}' --rate 10 --lease --command-path .ros/cmd/alice
```

Ordinary `topic pub` writes use the robot's `.ros/pub` RPC on the same connection as discovery. The topic must appear in the catalog and the robot's [publish_topics allowlist](#authorization-and-safety). A local `--msg-path` cannot override that policy. The CLI sends raw CDR with the robot identity and lease epoch, waits for a result per sample and exits on rejection. With `--rate`, a change of epoch stops the stream. Use `MOQ_OPERATOR_ID` or select the operator with `--command-path`.

Publishing to `/cmd_vel` needs no allowlist entry. It requires `--lease --command-path <path>` and uses leased Twist datagrams. The flag claims motion control, renews it while publishing and releases it on exit, and it may preempt a lower-ranked operator. Without it the command exits with status 2 before connecting. On other topics, `--lease --command-path <path>` optionally claims control too. The allowlist still applies.

If an operator holds the lease when `moq-ros up` stops, by a signal or an error, the bridge revokes the lease, cancels running actions and writes one zero Twist. It then waits up to 500 ms for reliable `/cmd_vel` readers to acknowledge that Twist. It cannot do this after `SIGKILL`, a crash or a power loss, so a robot base still needs its own `/cmd_vel` watchdog.

## Foxglove Studio and Lichtblick

Run `moq-ros foxglove "$MOQ_URL"` on the computer running Studio or Lichtblick. Open a Foxglove WebSocket connection to `ws://127.0.0.1:8765`. No ROS install or extension is needed. Both `foxglove.sdk.v1` and `foxglove.websocket.v1` use the robot's ROS 2 schemas and encapsulated CDR. The bridge follows graph changes and pulls data only while a panel subscribes. On a slow link, a panel skips samples more than one second behind live, except on transient-local topics. A topic or service whose type the bridge cannot describe is skipped with a warning. For an image topic such as `/front`, select `/front/compressed_video` for native H.264, H.265 or AV1. Direct cameras appear under `/cam/`. Pointed at a `moq-ros replay` URL, the bridge plays the recording instead: each connection has its own playhead, which starts with its first panel, so reconnect to watch again. If a camera name conflicts with a native topic, the video uses a numbered suffix such as `/moq_video_1`.

The listener is read-only and loopback-only by default. For self-hosted clients, repeat `--allow-origin https://studio.example.org` for each trusted browser origin. Desktop builds that report a shared origin such as `file://` need an explicit opt-in. Allowing that origin trusts every local page using it. Origin matching protects browsers only. A native client can set its own headers. For a trusted LAN, non-loopback `--listen` with either write flag also requires `--allow-remote-write`. Connect to the listening IP and port (or `localhost:<port>` on loopback) so the WebSocket Host matches. Each client can open 32 of the 64 panels and send 64 binary requests per second with a burst of 64. Anyone who can connect with an accepted origin gets the bridge's relay permissions for the enabled operations.

- `--allow-write` enables service calls and Foxglove `clientPublish` to allowlisted non-motion topics via `.ros/pub`. Both operations carry the robot's current identity and lease epoch. The bridge sends each client's writes to a topic in order, with at most 64 outstanding writes and calls per client. Errors appear as Foxglove status or service failures. Grant the operator the corresponding RPC callbacks on the relay. Only teleop needs a command broadcast. Recordings remain read-only.
- `--max-delay <duration>` sets how long an ordinary topic write can wait from the moment the bridge receives its WebSocket frame. The default is 5 seconds. For example, use `moq-ros foxglove "$MOQ_URL" --allow-write --max-delay 250ms`. As with `topic echo`, use whole seconds or append `ms`, `s` or `m`. Foxglove requires a positive duration and either write flag. Each expired write returns a separate error status to that client, even if an earlier write is still waiting for a reader. This limit leaves in-flight RPCs, service calls and leased motion alone.
- `--allow-teleop --command-path .ros/cmd/alice` enables writes and lets one client claim control by advertising `/cmd_vel` as `geometry_msgs/msg/Twist`. This can preempt a lower-ranked operator. The bridge heartbeats the lease and tags motion datagrams with the granted epoch. Closing the channel or socket, or exceeding the write rate on a Twist, releases the lease and the robot emits a zero Twist. A lost command link leaves the robot's dead-man E-stop in charge.
  - Reliable Foxglove commands include `expected_broadcast_identity` so a restarted robot can reject retained commands. Upgrade `moq-ros up` alongside the bridge before enabling writes. Older robots ignore that field. Commands use `--command-path .ros/cmd/alice`, or the path for `MOQ_OPERATOR_ID` (random when unset). Grant this operator the command path and service callbacks on the relay. E-stop blocks writes.
  - A relay disconnect during an active lease stops motion and latches E-stop at the owner's rank. Check the robot and use MCP or the cockpit with sufficient rank to clear E-stop. Both send the current lease epoch in `expected_lease_epoch`, which the robot requires for `clear_estop`. Reconnect the panel and claim a new lease. Recordings remain read-only.

Run the [live WebSocket contract](tests/foxglove.rs) with `moq-relay` 0.22.6 on PATH or set `MOQ_RELAY_BIN` to its executable. It claims a free DDS domain on localhost.

```sh
nix develop --command cargo test -p moq-ros --test foxglove
```

## Cameras and audio

`moq-ros up <url> --camera front:/dev/video0` publishes a V4L2 camera, and image, compressed video and audio topics are bridged automatically. Each source is a `cam/<name>.hang` broadcast listed in `ros/catalog`. Nothing is captured or encoded until someone watches.

`moq-ros join` republishes cameras as `foxglove_msgs/msg/CompressedVideo`, or as `sensor_msgs/msg/Image` with `--decode-image`. Subscribe to those images with best-effort QoS: DDS retains every frame that a reliable subscriber may ask for again, so those get fewer large frames, to bound the memory to 1.5 GiB per camera. Direct cameras arrive at full resolution. Pass `--rendition sd` or `--rendition hd` for a smaller one, which keeps flowing on a link too slow for the full size. Cameras bridged from a topic have a single size. Audio arrives as Opus in `foxglove_msgs/msg/CompressedAudio`. `RawAudio` must be published live, because samples are stamped on arrival and a burst that runs ahead of real time is dropped.

Run `just test-video-hw` on a host with NVENC, VAAPI or Jetson hardware to check its encoder.

## Timestamps

Every `ros/*` frame timestamp, `lease.changed_at` and the camera and audio broadcasts read one monotonic clock that starts near ten seconds in each `up` process. `clock.unix_origin_us` in `ros/catalog` is the Unix time in microseconds at which it reads zero.

- Frame timestamp to Unix microseconds: `unix_origin_us + timestamp_us`
- `lease.changed_at` to Unix microseconds: `unix_origin_us + changed_at * 1000`

The mapping is fixed for the life of the process. A robot that starts before its wall clock is set omits `clock`, and its timestamps only order and space events.

## Services and Actions

Run `moq-ros up <url>` with the robot's ROS environment sourced or pass a schema directory with `--msg-path`. Discovery pairs DDS request readers with reply writers. An Action also needs its feedback and status publishers. No Service or Action allowlist is required.

The RPC adapter uses RTPS related sample identities for Fast DDS and preserves the in-band request header for Cyclone DDS. Use one server per service name in a domain. If RPCs would push the catalog above 1 MiB, the bridge logs the condition, omits built-in parameter services first, and withholds the remaining RPCs if necessary to keep topic bridging and commands available.

The calling machine only needs the binary. For example, with Turtlesim running on the robot, use these commands.

```sh
url=https://relay.example.com/fleet/bot-42
moq-ros service list "$url"
moq-ros service call "$url" /reset
moq-ros service call "$url" /spawn '{"x":2,"y":3,"theta":0,"name":"second"}'
moq-ros action list "$url"
moq-ros action send_goal "$url" /turtle1/rotate_absolute '{"theta":1.0}'
```

Lists are JSON arrays. A call prints the response as JSON. A goal prints one JSON line per feedback message followed by the result. Ctrl-C requests ROS cancellation. A second Ctrl-C exits even if the robot is still executing the goal. Cancelled and aborted goals still print their ROS result. Errors go to stderr. Both commands read the current robot identity and lease epoch automatically. Use `--lease-epoch N` to require a particular epoch.

To call the same endpoints from a ROS graph in another domain, run `moq-ros join "$url" --prefix /remote`. The proxy advertises the discovered servers locally and opens a remote call on demand. For example, run `ros2 service call /remote/reset std_srvs/srv/Empty '{}'` or `ros2 action send_goal /remote/turtle1/rotate_absolute turtlesim/action/RotateAbsolute '{theta: 1.0}' --feedback`.

### Authorization and safety

Restrict the robot's `ros` and `.server/robot` publish grants to the robot. For each authorized endpoint grant the caller subscribe access to the robot and publish access to that endpoint's `.client/<operator-id>` callback. Set `MOQ_OPERATOR_ID` to the same identity used by its command broadcast. Without that variable the CLI generates a fresh identity. Hidden paths alone provide no access control. An anonymous relay allows anyone to claim an operator identity.

Every request includes a causal fence. Immediately before the local write the robot checks the broadcast identity, epoch, E-stop and lease owner against the verified callback. Rejections include the current lease. An E-stop, takeover, reset or explicit cancellation triggers a UUID-specific ROS CancelGoal request. The caller receives a cancellation acknowledgement followed by the actual terminal outcome. A ROS server may refuse cancellation.

Topic writes are disabled by default on both DDS and `rmw_zenoh`. To enable them, set an exact list of non-motion names in the TOML file passed to `moq-ros up --config`.

```toml
publish_topics = ["/indicator"]
```

Only permitted catalog entries advertise `publishable: true`. Every `cmd_vel` topic, including `/robot/cmd_vel`, and every `geometry_msgs/msg/Twist` or `TwistStamped` topic stays excluded even when listed. Keep other actuator topics out of this list.

- DDS requires a matching reader outside the bridge participant. OK confirms the write and acknowledgements from reliable readers.
- Zenoh requires a matching ROS subscription in liveliness discovery and a matching transport subscriber at dispatch. Topic RPCs retain the reliable ROS profile but allow Zenoh to drop a sample on a congested link. OK reports that the write was submitted and delivery is unacknowledged. MCP's `ack: true` confirms the robot accepted the write and the accompanying message explains the delivery limit.

Neither result guarantees application processing. Upgrade the robot first. Older clients that send `{"kind":"publish"}` on the lease track get no acknowledgement. The new robot drops the frame, even if the old client reports local success. Grant updated clients the `.ros/pub/<escaped-topic>/.client/<operator-id>` callback for each allowed topic.

### Transport

Each escaped ROS name has a [moq-socket](https://github.com/moq-dev/moq/blob/main/drafts/draft-lcurley-moq-socket.md) service prefix under `.ros/srv`, `.ros/act` or `.ros/pub`. The server announces `.server/robot/<incarnation>`. Each direction uses the same unlisted `ros-rpc/<dialer>/robot/<incarnation>/<timestamp>-<nonce>` track. The nonce pins the callback broadcast identity in MoQ Lite 07, so multiple processes can use one operator grant. A session is admitted once and only after a callback can the request reach DDS. Clocks must be within 60 seconds.

The [RPC codec](src/rpc/mod.rs) carries an MRPC v1 frame per MoQ frame in one ordered group per direction. An empty MoQ frame and FIN end each half. Payloads are little-endian encapsulated CDR. The catalog provides a separate RIHS01 hash for each message type. Each request or response frame is limited to 4 MiB including its header. The robot allows 64 active calls and 64 handshakes with a pinned callback, with at most 16 pending per dialer. A separate queue retains the 64 newest dials awaiting a callback announcement. Action feedback is streamed with a single-frame application queue. DDS calls have a five-second response budget and Actions may execute for ten minutes.

Replay protection reserves 1,024 dial identities for Services and Actions and 7,808 for topic writes. The latter covers an aggregate 64 writes per second for the entire 121-second clock-skew window plus a burst of 64. Each sample uses a dial. A full budget returns `Busy` until old identities expire. Actual throughput also depends on subscriber discovery, round-trip latency and acknowledgements.

Run [the live interop test](../../tests/ros_rpc_interop.sh) with a native debug build, Podman and `moq-relay` 0.22.6. It uses a headless Jazzy Turtlesim server and two ROS domains. Set `MOQ_RELAY_BIN` or `MOQ_ROS_BIN` to select other binaries.
