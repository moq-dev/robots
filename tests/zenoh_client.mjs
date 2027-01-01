import { Robot } from "../js/ros/dist/index.js";

function equal(value, expected) {
	if (JSON.stringify(value) !== JSON.stringify(expected)) throw new Error(`expected ${expected}, received ${value}`);
}

export async function checkRobot(url) {
	const robot = await Robot.connect({ url });
	try {
		for (;;) {
			const catalog = robot.catalog.peek();
			console.log(
				"discovered",
				catalog?.topics.map((t) => t.name),
				catalog?.services.map((s) => s.name),
				catalog?.actions.map((a) => a.name),
			);
			if (
				catalog?.actions.some((a) => a.name === "/robot/fib") &&
				catalog.services.some((s) => s.name === "/robot/add") &&
				["/robot/chat", "/tf_static"].every((n) => catalog.topics.some((t) => t.name === n)) &&
				catalog.topics.find((t) => t.name === "/tf_static").qos_profile.endsWith("|2")
			)
				break;
			await robot.catalog.changed();
		}
		const profiles = new Map(robot.catalog.peek().topics.map((topic) => [topic.name, topic.qos_profile]));
		equal(profiles.get("/tf_static"), "reliable|transient_local|2");
		equal(profiles.get("/robot/chat"), "reliable|volatile|10");
		async function first(name) {
			for await (const sample of robot.subscribe(name, { rawBytes: true })) {
				equal([...sample.raw.subarray(0, 4)], [0, 1, 0, 0]);
				return sample.value;
			}
			throw new Error(`missing sample on ${name}`);
		}
		equal((await first("/robot/chat")).data, "hello");
		console.log("SDK received live topic");
		const frames = [];
		for await (const sample of robot.subscribe("/tf_static")) {
			frames.push(sample.value.transforms[0].child_frame_id);
			if (frames.length === 2) break;
		}
		equal(frames.sort(), ["base", "camera"]);
		console.log("SDK received latched transform");
		const response = await robot.callService("/robot/add", { a: 19, b: 23 });
		equal(Number(response.sum), 42);
		console.log("SDK received service reply");
		const feedback = [];
		const result = await robot.sendAction("/robot/fib", { order: 5 }, { onFeedback: (f) => feedback.push(f.sequence) });
		equal([...result.sequence], [0, 1, 1, 2, 3, 5, 8]);
		equal(feedback.length > 0, true);
		console.log("SDK received action feedback and result");
	} finally {
		await robot.close();
	}
}
