# @moq/ros-cockpit

Open a robot served by `moq-ros up` from a secure browser context with WebCodecs. Exact 64-bit lease values require `JSON.parse` reviver `context.source`. Use Chrome or Edge 114+, Firefox 135+, or Safari 18.4+ on macOS or iOS. Headless use on Node requires Node 21+. The SDK checks for this feature before connecting.

Import the registration subpath in your app entry.

```ts
import "@moq/ros-cockpit/element";
```

```html
<moq-ros url="https://relay.example.org/bot" archive="https://replay.example.org/bot" compact></moq-ros>
```

Set `element.connection` to lend a configured `@moq/net` connection. It takes precedence over `url`. Set `prefix` if the robot is below the connection root. The cockpit leaves credentials and connection lifetime to the caller. Set `paused` to idle it. Hidden, offscreen and detached elements also drop subscriptions. Override the Midnight Tide defaults with inherited `--color-bg`, `--color-surface`, `--color-ink` and `--color-accent-ink`.

- Click a topic to inspect decoded JSON, click it again to unsubscribe. Large messages show a bounded preview. The first twelve numeric fields have rolling sparklines.
- Open **Services & actions** and choose a call to load its request or goal form. Enter arrays as JSON and 64-bit integers as decimal strings. Cancel an action to send cancellation to the server.
- **Take control** requests the exclusive lease. Hold WASD, arrows or a standard gamepad's right trigger and left stick. Full deflection commands 0.2 m/s and 1 rad/s. The default command path uses a random operator under `.ros/cmd`. For a restricted token set `command-path` to the granted path including the prefix. The SDK reserves that path on the connection and uses its identity for services and actions even before a claim. If the host already owns the same command path, omit the attribute for viewing or grant the cockpit its own path.
- **Release** gives control back. Focusing a text field also releases control. Space while driving or claiming or **E-stop** requests a latched stop. Wait for the robot's acknowledgement. Clearing the latch requires sufficient rank and leaves motion unclaimed. Losing focus or leaving live control requests a stop. A dropped connection relies on the robot's lease expiry.
- Scrub in seconds since the robot clock started. The slider uses the catalog's Unix clock mapping. Replay requires retained timed tracks on the robot or a replay server at the optional `archive` URL with the same path and clock. Playback follows visible camera clocks. Click **Live** to rejoin. Live frame age includes clock skew between robot and viewer.

## Headless

```ts
import { Cockpit } from "@moq/ros-cockpit/embed";

const cockpit = new Cockpit({ connection, prefix: "bot" });
const view = await cockpit.play(); // or play(5_000_000n) at robot time 5 s
if (view) {
	const topic = view.robot.subscribe("/odom", { fromTime: view.fromTime });
	const detach = topic.latest.watch((sample) => console.log(sample?.value));
	view.signal.addEventListener("abort", detach, { once: true });
}
await cockpit.pause();
await cockpit.close();
```

Scope external resources to the view's signal. Use `view.control()` for managed teleop and `view.estop()` for a stop that also works during release. A new play, pause or close aborts the previous view. The host supplies visibility and input handling.

## Build

In the workspace development shell run `bun install --frozen-lockfile`, `bun run --cwd js/ros build`, then `bun run --cwd js/cockpit build:page`. Serve `page/` over HTTPS or localhost and enter a robot URL, or supply `?url=…&archive=…` with URL-encoded endpoints. Keep tokens out of the page URL. For a Vite development server exclude `@moq/ros` from dependency optimization so the WASM assets resolve.

On Linux, `quest test --only js_cockpit` exercises the standalone bundle in headless Chromium with a real relay, bridge, DDS node and synthetic VP8 camera.
