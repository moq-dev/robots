import { expect, test } from "bun:test";
import { Ajv2020 } from "ajv/dist/2020.js";

const schema = await Bun.file(new URL("../../../schemas/ros-command.v1.schema.json", import.meta.url)).text();
const validate = new Ajv2020({ strictRequired: false }).compile(JSON.parse(schema));

// JSON.parse rounds u64::MAX and u64::MAX + 1 to the same Number. Check the
// exact token too, against the maximum read losslessly from the schema.
function exact(key: string, value: unknown, context?: { source: string }) {
	if ((key === "maximum" || key === "grant_id") && typeof value === "number" && Number.isInteger(value)) {
		return BigInt(context?.source ?? value);
	}
	return value;
}
const maximum = JSON.parse(schema, exact).properties.grant_id.maximum;

for (const kind of ["valid", "invalid"]) {
	test(`command v1 matches the ${kind} fixtures`, async () => {
		const file = new URL(`../../../tests/fixtures/ros_command/${kind}.jsonl`, import.meta.url);
		for (const line of (await Bun.file(file).text()).trim().split("\n")) {
			const grant = JSON.parse(line, exact).grant_id;
			const valid = validate(JSON.parse(line)) && (grant == null || grant <= maximum);
			expect(valid, line).toBe(kind === "valid");
		}
	});
}
