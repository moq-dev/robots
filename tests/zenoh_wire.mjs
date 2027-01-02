import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { load } from "../.tmp/crates/zenoh_wire/wasm32/index.mjs";

const api = await load();
const w = api.zenoh_wire;
const ok = (type, result) => {
	const { tag, fields } = api.types[`Result_${type}_zenoh_wire_wire_Error`].split(result);
	assert.equal(tag, "Ok");
	return fields._0;
};
const encoded = (value) => api.copyBytes(ok("Vec_u8", value));
for (const name of ["rust-tx", "rust-rx", "ros-tx", "ros-rx", "edges-tx", "edges-rx", "mixed-tx", "mixed-rx"]) {
	const stream = readFileSync(new URL(`fixtures/zenoh/${name}.bin`, import.meta.url));
	let cursor = 0;
	while (cursor < stream.length) {
		const end = cursor + 2 + stream.readUInt16LE(cursor);
		const b = new Uint8Array(stream.subarray(cursor, end));
		api.arena(() => {
			const input = api.copy(b);
			let offset = 2n;
			const decode = () =>
				w.Batch.split(
					ok("zenoh_wire_transport_Batch", offset === 2n ? w.decode_batch(input) : w.transport_at(input, offset)),
				).fields;
			const slice = (s) => {
				const { start, end } = w.Span.split(s).fields;
				return api.copy(b.subarray(Number(start), Number(end)));
			};
			while (offset < BigInt(b.length)) {
				const batch = decode();
				assert.deepEqual(
					encoded(w.encode_batch(batch.header, slice(batch.zid), slice(batch.cookie), slice(batch.body))).slice(2),
					b.slice(Number(offset), Number(batch.end)),
				);
				const second = decode();
				const header = w.Header.split(second.header).fields;
				if (w.Kind.split(header.kind).tag === "Frame") {
					let pos = w.Span.split(second.body).fields.start;
					while (pos < second.end) {
						const m = w.Message.split(ok("zenoh_wire_network_Message", w.decode_message(input, pos))).fields;
						assert.ok(m.end > pos);
						if (!m.skipped)
							assert.deepEqual(
								encoded(
									w.encode_message(
										m.fields,
										...[m.key, m.parameters, m.payload, m.attachment, m.timestamp, m.source, m.responder].map(slice),
									),
								),
								b.slice(Number(pos), Number(m.end)),
							);
						pos = m.end;
					}
					assert.equal(pos, second.end);
				}
				assert.ok(batch.end > offset);
				offset = batch.end;
			}
			assert.equal(
				api.types.Result_zenoh_wire_transport_Batch_zenoh_wire_wire_Error.split(
					w.decode_batch(api.copy(b.slice(0, -1))),
				).tag,
				"Err",
			);
		});
		cursor = end;
	}
	assert.equal(cursor, stream.length);
}
api.arena(() => {
	const lane = (next, buffered) => w.Lane.make({ next, buffered });
	const attempt = (l, sn, first, size) =>
		api.types.Result_zenoh_wire_session_Lane_zenoh_wire_wire_Error.split(w.receive(l, sn, true, first, true, size));
	assert.equal(attempt(lane(1, 0n), 2, true, 10n).tag, "Err");
	assert.equal(attempt(lane(1, 67174399n), 1, false, 1n).tag, "Err");
	assert.equal(attempt(lane(0x10000000, 0n), 0x10000000, true, 9n).tag, "Err");
	const next = w.Lane.split(attempt(lane(0x0fffffff, 0n), 0x0fffffff, true, 9n).fields._0).fields;
	assert.equal(next.next, 0);
	assert.equal(next.buffered, 9n);
});
api.arena(() => {
	const input = (s) => api.copy(new TextEncoder().encode(s));
	const op = (name) => w.Op.make(name, {});
	const table = w.table(op("Key"));
	ok("unit", w.bind(table, 42, input("78/chat")));
	const resolved = encoded(w.resolve(table, op("Query"), 42, input("/@adv/**")));
	assert.equal(new TextDecoder().decode(resolved), "78/chat/@adv/**");
	assert.equal(
		api.types.Result_Vec_u8_zenoh_wire_wire_Error.split(w.resolve(table, op("Put"), 42, input("/**"))).tag,
		"Err",
	);
	const ring = ok("zenoh_wire_history_Ring", w.ring(1n));
	const budget = w.Budget.make({ count: 0n, bytes: 0n });
	const retain = (handle) =>
		api.types.Option_zenoh_wire_history_Sample.split(
			ok("Option_zenoh_wire_history_Sample", w.retain(ring, budget, w.Sample.make({ handle, size: 4n }))),
		);
	assert.equal(retain(1n).tag, "None");
	assert.equal(w.Sample.split(retain(2n).fields._0).fields.handle, 1n);
	const last = api.types.Option_zenoh_wire_history_Sample.split(w.history_sample(ring, 1n, 0n));
	assert.equal(w.Sample.split(last.fields._0).fields.handle, 2n);
	assert.equal(w.Budget.split(budget).fields.bytes, 4n);
});
// Exercise the mutable lane buffers and session state across calls.
for (const name of ["rust-rx", "ros-rx", "edges-rx", "mixed-rx"])
	api.arena(() => {
		const stream = readFileSync(new URL(`fixtures/zenoh/${name}.bin`, import.meta.url));
		const state = w.client(65480);
		const parts = w.buffers();
		let count = 0;
		for (let pos = 0; pos < stream.length; ) {
			const end = pos + 2 + stream.readUInt16LE(pos);
			const input = api.copy(new Uint8Array(stream.subarray(pos, end)));
			const frame = ok("zenoh_wire_transport_Batch", w.ingest(state, input, 100n, parts));
			const parsed = w.Batch.split(ok("zenoh_wire_transport_Batch", w.decode_batch(input))).fields;
			const header = w.Header.split(parsed.header).fields;
			if (w.Kind.split(header.kind).tag === "Fragment" && !header.more) {
				const wire = encoded(w.take_completed(parts, frame));
				const message = w.Message.split(ok("zenoh_wire_network_Message", w.decode_message(api.copy(wire), 0n))).fields;
				const payload = w.Span.split(message.payload).fields;
				assert.deepEqual(wire.slice(Number(payload.start), Number(payload.end)), new Uint8Array(65536).fill(42));
				count++;
			}
			pos = end;
		}
		assert.equal(count, name === "edges-rx" ? 1 : 0);
		assert.equal(w.Client.split(state).fields.held, 0n);
	});

// Rebatch captured messages across control, frame and fragment boundaries.
api.arena(() => {
	const messages = (name) => {
		const stream = readFileSync(new URL(`fixtures/zenoh/edges-${name}.bin`, import.meta.url));
		const out = [];
		for (let pos = 0; pos < stream.length; ) {
			const end = pos + 2 + stream.readUInt16LE(pos);
			out.push(stream.subarray(pos + 2, end));
			pos = end;
		}
		return out;
	};
	const rx = messages("rx");
	const tx = messages("tx");
	const state = w.client(65480);
	const parts = w.buffers();
	const ingest = (...messages) => {
		const batch = Buffer.concat([Buffer.alloc(2), ...messages]);
		batch.writeUInt16LE(batch.length - 2);
		const input = api.copy(batch);
		let current = ok("zenoh_wire_transport_Batch", w.ingest(state, input, 1n, parts));
		let start = 2n;
		const kinds = [];
		for (;;) {
			const parsed = w.Batch.split(current).fields;
			kinds.push(w.Kind.split(w.Header.split(parsed.header).fields.kind).tag);
			if (parsed.end === BigInt(batch.length)) break;
			start = parsed.end;
			current = ok("zenoh_wire_transport_Batch", w.transport_at(input, start));
		}
		return { kinds, input, start };
	};
	ingest(rx[0]);
	ingest(rx[1]);
	ingest(rx[2]);
	const final = ingest(tx[11], rx[3]);
	assert.deepEqual(final.kinds, ["KeepAlive", "Fragment"]);
	const put = encoded(
		w.take_completed(parts, ok("zenoh_wire_transport_Batch", w.transport_at(final.input, final.start))),
	);
	const m = w.Message.split(ok("zenoh_wire_network_Message", w.decode_message(api.copy(put), 0n))).fields;
	const payload = w.Span.split(m.payload).fields;
	assert.deepEqual(put.slice(Number(payload.start), Number(payload.end)), new Uint8Array(65536).fill(42));
	assert.deepEqual(ingest(rx[4], tx[11], rx[5], tx[12]).kinds, ["Frame", "KeepAlive", "Frame", "Close"]);
	assert.equal(w.Phase.split(w.Client.split(state).fields.phase).tag, "Closed");
});
