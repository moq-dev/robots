# @moq/ros-cockpit

Open a robot served by `moq-ros up` from a secure browser context with WebCodecs.

Import the registration subpath in your app entry.

```ts
import "@moq/ros-cockpit/element";
```

```html
<moq-ros url="https://relay.example.org/bot" archive="https://replay.example.org/bot" compact></moq-ros>
```

Set `element.connection` to lend a configured `@moq/net` connection. It takes precedence over `url`. For owned connections, set `element.tokens` (property-only, never an HTML attribute) to a `readonly string[]` or a `Signal<readonly string[]>` to rotate bearer tokens in band without reconnecting; tokens are sent only to the live endpoint's origin, never to a separate archive origin. Set `prefix` if the robot is below the connection root. The cockpit leaves credentials and connection lifetime to the caller when `connection` is lent. Set `paused` to idle it. Hidden, offscreen and detached elements also drop subscriptions. Override the Midnight Tide defaults with inherited `--color-bg`, `--color-surface`, `--color-ink` and `--color-accent-ink`.

- Click a topic to inspect decoded JSON, click it again to unsubscribe. Large messages show a bounded preview. The first twelve numeric fields have rolling sparklines.
- Open **Services & actions** and choose a call to load its request or goal form. Enter arrays as JSON and 64-bit integers as decimal strings. Cancel an action to send cancellation to the server.
- **Take control** requests the exclusive lease. Hold WASD, arrows or a standard gamepad's right trigger and left stick. Full deflection commands 0.2 m/s and 1 rad/s. The default command path uses a random operator under `.ros/cmd`. For a restricted token set `command-path` to the granted path including the prefix. The SDK reserves that path on the connection and uses its identity for services and actions even before a claim. If the host already owns the same command path, omit the attribute for viewing or grant the cockpit its own path.
- **Release** gives control back. Focusing a text field also releases control. Space or **E-stop** requests a latched stop on the live robot, including during replay and during live↔replay switches. Wait for the robot's acknowledgement. Clearing the latch requires sufficient rank and leaves motion unclaimed. Losing window focus or pausing requests a stop. A dropped connection relies on the robot's lease expiry.
- Scrub in seconds since the robot clock started. The slider uses the catalog's Unix clock mapping. Replay plays history with `@moq/watch` `mode="dvr"` and `seek()` while keeping the live connection, `Robot`, active teleop session, and E-stop open. When `archive` matches the live endpoint, it shares the live connection; when it differs, the cockpit opens a separate archive connection beside the live one and closes it on return to live (never closing a borrowed connection). An active teleop session holds zero motion throughout replay, even with a key or gamepad held across switches, and requires fresh input after returning to live. Playback follows visible camera clocks. Click **Live** to rejoin. Live frame age includes clock skew between robot and viewer.

## Headless

```ts
import { Cockpit } from "@moq/ros-cockpit/embed";

const cockpit = new Cockpit({ connection, prefix: "bot" });
const view = await cockpit.play(); // or play(5_000_000n) at robot time 5 s
if (view) {
	const topic = view.robot.subscribe("/odom", { fromTime: view.fromTime });
	const detach = topic.latest.watch((sample) => console.log(sample?.value));
	view.signal.addEventListener(
		"abort",
		() => {
			detach();
			topic.close();
		},
		{ once: true },
	);
}
await cockpit.pause();
await cockpit.close();
```

Scope external resources—including topic subscriptions—to the view's signal, since the live `view.robot` stays open across live↔replay switches until `pause()` or `close()`. Use `view.control()` for managed teleop and `view.estop()` for a stop that also works during release or replay. A new play, pause or close aborts the previous view. The host supplies visibility and input handling.

## Build

In the workspace development shell run `bun install --frozen-lockfile`, `bun run --cwd js/ros build`, then `bun run --cwd js/cockpit build:page`. Serve `page/` over HTTPS or localhost and enter a robot URL, or supply `?url=…&archive=…` with URL-encoded endpoints. Keep tokens out of the page URL. For a Vite development server exclude `@moq/ros` from dependency optimization so the WASM assets resolve.

On Linux, `quest test --only js_cockpit` exercises the standalone bundle in headless Chromium with a real relay, bridge, DDS node and synthetic VP8 camera.
