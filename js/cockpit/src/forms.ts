import type { Robot } from "@moq/ros";
import type { Effect } from "@moq/signals";
import { button, message, node } from "./dom.js";
import { DEPTH_LIMIT, FIELD_LIMIT, preview } from "./inspect.js";

// Presentation of the JSON Schema produced by Robot.jsonSchema(). Validation and
// encoding remain with the SDK, including the exact ROS integer widths.
interface Field {
	type?: string;
	$ref?: string;
	$defs?: Record<string, Field>;
	properties?: Record<string, Field>;
	items?: Field;
	minItems?: number;
	maxItems?: number;
	maxLength?: number;
}

function typeName(ref: string) {
	return ref.slice("#/$defs/".length).replaceAll("~1", "/").replaceAll("~0", "~");
}

export function fields(form: HTMLElement, schema: unknown) {
	const root = schema as Field;
	let remaining = FIELD_LIMIT;
	let defaults = FIELD_LIMIT;
	function field(parent: HTMLElement, name: string, spec: Field, depth: number): () => unknown {
		if (depth > DEPTH_LIMIT || remaining-- <= 0) throw new Error("Request exceeds the form field limit");
		if (spec.$ref) {
			const key = typeName(spec.$ref);
			const target = root.$defs?.[key];
			if (!target) throw new Error("Unknown request type");
			spec = target;
		}
		if (spec.type === "object") {
			const group = node("fieldset");
			if (name) group.append(node("legend", name));
			parent.append(group);
			const entries = Object.entries(spec.properties ?? {}).map(
				([key, child]) => [key, field(group, key, child, depth + 1)] as const,
			);
			return () => Object.fromEntries(entries.map(([key, read]) => [key, read()]));
		}
		const label = node("label", name);
		parent.append(label);
		if (spec.type === "array") {
			const area = node("textarea");
			const size = spec.minItems ?? 0;
			const item = spec.items?.$ref ? typeName(spec.items.$ref) : spec.items?.type;
			// Never allocate from an untrusted array bound. Large or nested fields get a size hint.
			const zero = item === "boolean" ? false : item === "number" || item === "integer" ? 0 : undefined;
			if (!size) area.value = "[]";
			else if (zero !== undefined && size <= defaults) {
				area.value = JSON.stringify(Array(size).fill(zero));
				defaults -= size;
			}
			area.placeholder = size ? `JSON array of ${size} items` : "JSON array";
			label.append(` · ${item}[${size || ""}]`, area);
			return () => {
				const value: unknown = JSON.parse(area.value);
				if (
					!Array.isArray(value) ||
					value.length < (spec.minItems ?? 0) ||
					(spec.maxItems !== undefined && value.length > spec.maxItems)
				) {
					throw new Error(`Invalid array length for ${name}`);
				}
				return value;
			};
		}
		const input = node("input");
		label.append(input);
		switch (spec.type) {
			case "boolean":
				input.type = "checkbox";
				return () => input.checked;
			case "number":
			case "integer":
				input.type = "number";
				input.step = spec.type === "integer" ? "1" : "any";
				input.required = true;
				return () => input.valueAsNumber;
			case "string":
				if (spec.maxLength !== undefined) input.maxLength = spec.maxLength;
				return () => input.value;
			default:
				throw new Error(`Unsupported field ${name}`);
		}
	}
	return field(form, "", root, 0);
}

export function drawer(scope: Effect, parent: HTMLElement, robot: Robot) {
	const select = node("select");
	select.setAttribute("aria-label", "Service or action");
	const body = node("div");
	parent.replaceChildren(select, body);
	// The form belongs to a particular endpoint. Unrelated discovery must not
	// cancel a goal, discard the response, or replace the operator's edits.
	let end: (() => void) | undefined;
	let selected = "";
	function clear() {
		end?.();
		end = undefined;
		selected = "";
		body.replaceChildren();
	}
	scope.run((effect) => {
		const catalog = effect.get(robot.catalog);
		const calls = [
			...(catalog?.services ?? []).map((s) => ({
				name: s.name,
				type: s.request_type,
				action: false,
				key: JSON.stringify(["service", s.name, s.request_type, s.request_hash, s.response_hash]),
			})),
			...(catalog?.actions ?? []).map((a) => ({
				name: a.name,
				type: a.goal_type,
				action: true,
				key: JSON.stringify(["action", a.name, a.goal_type, a.goal_hash, a.feedback_hash, a.result_hash]),
			})),
		];
		select.replaceChildren(
			node("option", "Choose a service or action"),
			...calls.map((c) => node("option", (c.action ? "Action · " : "Service · ") + c.name)),
		);
		const index = calls.findIndex((c) => c.key === selected);
		if (index < 0) clear();
		select.selectedIndex = index + 1;
		effect.event(select, "change", () => {
			clear();
			const call = calls[select.selectedIndex - 1];
			if (!call) return;
			selected = call.key;
			end = scope.run((life) => {
				const form = node("form");
				const output = node("pre");
				output.setAttribute("aria-live", "polite");
				output.textContent = "Loading schema…";
				body.append(form, output);
				life.spawn(async () => {
					try {
						const schema = await robot.jsonSchema(call.type, { signal: life.abort });
						if (life.abort.aborted) return;
						output.textContent = "";
						const read = fields(form, schema);
						const submit = node("button", call.action ? "Send goal" : "Call service", "primary");
						let pending: AbortController | undefined;
						const cancel = button("Cancel", () => pending?.abort());
						cancel.disabled = true;
						life.cleanup(() => pending?.abort());
						life.event(form, "submit", async (event) => {
							event.preventDefault();
							if (pending) return;
							const lease = robot.lease.peek();
							if (!lease || lease.estop) {
								output.textContent = "Waiting for a live, cleared lease";
								return;
							}
							pending = new AbortController();
							const { signal } = pending;
							submit.disabled = true;
							cancel.disabled = false;
							output.textContent = "Waiting for robot…";
							try {
								const options = {
									signal,
									expectedLeaseEpoch: lease.lease_epoch,
									expectedBroadcastIdentity: lease.broadcast_identity,
								};
								const result = call.action
									? await robot.sendAction(call.name, read(), {
											...options,
											onFeedback(value) {
												output.textContent = `Feedback\n${preview(value).json}`;
											},
										})
									: await robot.callService(call.name, read(), options);
								output.textContent = preview(result).json;
							} catch (error) {
								output.textContent = call.action && error === signal.reason ? "Cancelled" : message(error);
							} finally {
								pending = undefined;
								submit.disabled = false;
								cancel.disabled = true;
							}
						});
						form.append(submit);
						if (call.action) form.append(cancel);
					} catch (error) {
						if (life.abort.aborted) return;
						body.textContent = message(error);
					}
				});
			});
		});
	});
}
