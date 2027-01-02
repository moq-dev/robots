import { expect, test } from "bun:test";
import { Ajv2020 } from "ajv/dist/2020.js";
import { Core, lend, loadedCatalog } from "../src/core.js";
import { wideIntegerReviver } from "./exact.js";

await Core.load();

const schema = await Bun.file(new URL("../../../schemas/ros-command.v1.schema.json", import.meta.url)).text();
const validate = new Ajv2020({ strictRequired: false }).compile(JSON.parse(schema));

// JSON.parse rounds u64::MAX and u64::MAX + 1 to the same Number. Check the
// exact token too, against the maximum read losslessly from the schema.
const exact = wideIntegerReviver("maximum", "grant_id", "expected_lease_epoch");
const maximum = JSON.parse(schema, exact).properties.grant_id.maximum;

test("the reliable command schema accepts the robot identity fence", () => {
	for (const kind of ["claim", "heartbeat", "release", "clear_estop"]) {
		expect(validate({ kind, expected_broadcast_identity: "robot-1", expected_lease_epoch: 1, grant_id: 42 })).toBe(
			true,
		);
	}
});

for (const kind of ["valid", "invalid"]) {
	test(`command v1 matches the ${kind} fixtures`, async () => {
		const file = new URL(`../../../tests/fixtures/ros_command/${kind}.jsonl`, import.meta.url);
		for (const line of (await Bun.file(file).text()).trim().split("\n")) {
			const command = JSON.parse(line, exact);
			const api = loadedCatalog();
			expect(
				api.arena(() => api.ros_catalog.valid_command(lend(api, line))),
				line,
			).toBe(kind === "valid");
			const valid =
				validate(JSON.parse(line)) &&
				[command.grant_id, command.expected_lease_epoch].every(
					(value) => value == null || (typeof value === "bigint" && value <= maximum),
				);
			expect(valid, line).toBe(kind === "valid");
		}
	});
}
