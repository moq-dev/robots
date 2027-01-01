# moq-ros

## Remote topics

The `topic` and `graph` commands inspect and drive a robot running `moq-ros up` and need no ROS installation. Schemas come from the robot's catalog.

```sh
export MOQ_URL=https://relay.example.com/fleet/bot-42
moq-ros topic list --types
moq-ros topic echo /odom --once
moq-ros topic pub /cmd_vel geometry_msgs/msg/Twist '{"linear":{"x":0.2,"y":0,"z":0},"angular":{"x":0,"y":0,"z":0}}' --rate 10 --lease --command-path .ros/cmd/alice
```

Publishing to `/cmd_vel` requires `--lease`. The flag claims motion control, renews it while publishing and releases it on exit, and it may preempt a lower-ranked operator. Without it the command exits with status 2 before connecting. Other topics publish without a lease unless `--lease` is passed.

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

Every request includes a causal fence. Immediately before the DDS write the robot checks the broadcast identity, epoch, E-stop and lease owner against the verified callback. Rejections include the current lease. An E-stop, takeover, reset or explicit cancellation triggers a UUID-specific ROS CancelGoal request. The caller receives a cancellation acknowledgement followed by the actual terminal outcome. A ROS server may refuse cancellation.

Acknowledged topic writes are disabled by default. Set an exact list of non-motion topics in the file passed to `up --config`.

```toml
publish_topics = ["/indicator"]
```

Only permitted entries advertise `publishable: true`. The bridge excludes `cmd_vel`, Twist and TwistStamped even if listed. Keep all other actuator topics out of this list. Acknowledged writes offer reliable delivery and require a matching reader outside the bridge participant. An OK confirms the DDS write and any reliable acknowledgements. It cannot guarantee application processing by a subscriber.

### Transport

Each escaped ROS name has a [moq-socket](https://github.com/moq-dev/moq/blob/main/drafts/draft-lcurley-moq-socket.md) service prefix under `.ros/srv`, `.ros/act` or `.ros/pub`. The server announces `.server/robot/<incarnation>`. Each direction uses the same unlisted `ros-rpc/<dialer>/robot/<incarnation>/<timestamp>-<nonce>` track. The nonce pins the callback broadcast identity in MoQ Lite 07, so multiple processes can use one operator grant. A session is admitted once and only after a callback can the request reach DDS. Clocks must be within 60 seconds.

The [RPC codec](src/rpc/mod.rs) carries an MRPC v1 frame per MoQ frame in one ordered group per direction. An empty MoQ frame and FIN end each half. Payloads are little-endian encapsulated CDR. The catalog provides a separate RIHS01 hash for each message type. Each request or response frame is limited to 4 MiB including its header. The robot allows 64 active calls and 64 handshakes with a pinned callback, with at most 16 pending per dialer and 1,024 retained dial identities. A separate queue retains the 64 newest dials awaiting a callback announcement. Action feedback is streamed with a single-frame application queue. DDS calls have a five-second response budget and Actions may execute for ten minutes.

Run [the live interop test](../../tests/ros_rpc_interop.sh) with a native debug build, Podman and `moq-relay` 0.22.6. It uses a headless Jazzy Turtlesim server and two ROS domains. Set `MOQ_RELAY_BIN` or `MOQ_ROS_BIN` to select other binaries.
