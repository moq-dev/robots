import assert from "node:assert/strict";
import { readdirSync, readFileSync } from "node:fs";
import { load } from "../.tmp/crates/rtps/wasm32/index.mjs";

const api = await load();
const r = api.rtps;
function ok(name, value) {
	const result = api.types[`Result_${name}_rtps_scalar_Error`].split(value);
	if (result.tag === "Err") assert.fail(r.Error.split(result.fields._0).tag);
	return result.fields._0;
}
for (const peer of ["jazzy", "humble", "cyclone", "rustdds"]) {
	const dir = new URL(`fixtures/rtps/${peer}/`, import.meta.url);
	for (const file of readdirSync(dir))
		api.arena(() => {
			const bytes = new Uint8Array(readFileSync(new URL(file, dir)));
			const raw = api.copy(bytes);
			const header = ok("rtps_wire_Header", r.header(raw));
			const parts = api.types.Vec_rtps_wire_Part.split(ok("Vec_rtps_wire_Part", r.decode(raw)));
			const slice = api.types.Slice_rtps_wire_Part.make(parts);
			assert.deepEqual(api.copyBytes(ok("Vec_u8", r.encode(header, slice, raw))), bytes);
		});
}

const text = new TextEncoder();
function sample(raw, kind) {
	const parts = api.types.Vec_rtps_wire_Part.split(ok("Vec_rtps_wire_Part", r.decode(api.copy(raw))));
	return parts.map((p) => r.Part.split(p).fields).find((p) => p.kind === kind);
}
function view(raw, span) {
	const { start, end } = r.Span.split(span).fields;
	return raw.subarray(Number(start), Number(end));
}
function fail(name, value, error) {
	const result = api.types[`Result_${name}_rtps_scalar_Error`].split(value);
	assert.equal(result.tag, "Err");
	assert.equal(r.Error.split(result.fields._0).tag, error);
}
for (const peer of ["jazzy", "humble", "cyclone"])
	api.arena(() => {
		const read = (name) => new Uint8Array(readFileSync(new URL(`fixtures/rtps/${peer}/${name}.bin`, import.meta.url)));
		const header = (name) => ok("rtps_wire_Header", r.header(api.copy(read(name))));
		const qos = () =>
			r.Qos.make({
				...r.Qos.split(r.Announcement.split(r.defaults()).fields.qos).fields,
				reliable: true,
				transient: false,
				depth: 4,
				max_samples: 4,
				max_instances: 1,
				max_per_instance: 4,
			});
		function match(spdp, sedp, change) {
			const state = r.empty_peer();
			const slots = api.types.Vec_rtps_discovery_Endpoint.make([r.empty_endpoint()]);
			function observe(name) {
				const raw = read(name);
				const p = sample(raw, 21);
				const data = api.copy(view(raw, p.payload));
				return r.observe(
					state,
					slots,
					1n,
					header(name),
					p.writer,
					data,
					api.copy(text.encode("rt/wire_sample")),
					api.copy(text.encode("std_msgs::msg::dds_::String_")),
					qos(),
					api.types.Slice_rtps_discovery_Subnet.make([]),
				);
			}
			fail("rtps_discovery_DiscoveryEvent", observe(sedp), "Unmatched");
			ok("rtps_discovery_DiscoveryEvent", observe(spdp));
			const event = r.DiscoveryEvent.split(ok("rtps_discovery_DiscoveryEvent", observe(sedp))).fields;
			assert.equal(r.Change.split(event.change).tag, change);
			return event.endpoint;
		}
		const rx = match("spdp", "subscription", "ReaderMatched");
		const tx = match("writer-spdp", "publication", "WriterMatched");
		const txFields = r.Endpoint.split(tx).fields;
		const endpoint = txFields.guid;
		const sub = read("subscription");
		const pl = view(sub, sample(sub, 21).payload);
		const ann = r.Announcement.split(ok("rtps_pl_cdr_Announcement", r.discover(api.copy(pl)))).fields;
		assert.equal(
			new TextDecoder().decode(view(pl, ann.typehash)),
			peer === "jazzy" ? "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18" : "",
		);
		const entity = new DataView(endpoint.buffer, endpoint.byteOffset).getUint32(12);
		const w = ok("rtps_reliable_Writer", r.writer(header("writer-spdp"), entity, qos(), 8192n, 1400, 1n));
		const empty = () => r.Identity.make({ guid: new Uint8Array(16), sequence: 0n });
		const publish = (bytes) =>
			r.Publication.split(ok("rtps_reliable_Publication", r.publish(w, api.copy(bytes), empty()))).fields;
		const lost = publish(read("data"));
		assert.equal(lost.matched, 0n);
		assert.equal(lost.retained, false);
		assert.equal(ok("u64", r.attach(w, rx)), 2n);
		const readerEntity = new DataView(ann.endpoint.buffer, ann.endpoint.byteOffset).getUint32(12);
		const reader = ok("rtps_reliable_Reader", r.reader(header("spdp"), readerEntity, qos(), r.Endpoint.make(txFields)));
		const bytes = (udp) => api.copyBytes(r.SendUdp.split(udp).fields.bytes);
		const packet = (raw) => api.types.Vec_rtps_wire_Part.split(ok("Vec_rtps_wire_Part", r.decode(api.copy(raw))))[1];
		function feedback(sequence, partial = []) {
			const tuple = "Tuple_rtps_reliable_SendUdp_rtps_reliable_ScheduleTimer";
			const hb = api.types[tuple].split(ok(tuple, r.heartbeat(w, ann.endpoint, sequence, 1n, 5n))).fields;
			assert.equal(r.ScheduleTimer.split(hb._1).fields.deadline, 6n);
			const table = api.types.Slice_rtps_frag_Assembly.make(partial);
			const reply = ok(
				"Option_rtps_reliable_SendUdp",
				r.respond(reader, header("writer-spdp"), packet(bytes(hb._0)), table, arena),
			);
			const ack = bytes(api.types.Option_rtps_reliable_SendUdp.split(reply).fields._0);
			const replies = api.types.Vec_rtps_wire_Part.split(ok("Vec_rtps_wire_Part", r.decode(api.copy(ack))));
			for (const reply of replies.slice(1)) {
				assert.equal(ok("bool", r.acknowledge(w, ann.endpoint, reply)), true);
			}
			return ack;
		}
		const body = new Uint8Array(6300);
		let seed = 0x405;
		function random() {
			seed = (Math.imul(1664525, seed) + 1013904223) >>> 0;
			return seed >>> 8;
		}
		for (let n = 4; n < body.length; n++) body[n] = random() & 255;
		assert.equal(publish(body).matched, 1n);
		const packets = [];
		for (let i = 1; i <= 5; i++) {
			const udp = r.SendUdp.split(ok("rtps_reliable_SendUdp", r.send(w, ann.endpoint, 2n, i))).fields;
			packets.push(api.copyBytes(udp.bytes));
		}
		const slots = api.types.Vec_rtps_frag_Assembly.make([r.vacant()]);
		const arena = api.reserve(body.length + 1);
		const initial = sample(feedback(0n), 6);
		assert.equal(r.Bitmap.split(initial.set).fields.base, 2n);
		function push(raw, buf = arena) {
			return r.reassemble(buf, slots, 0n, 10n, reader, header("writer-spdp"), packet(raw), api.copy(raw));
		}
		fail("rtps_frag_Assembly", push(packets[0], api.reserve(body.length)), "Limit");
		const drop = random() % packets.length;
		const order = [0, 1, 2, 3, 4].filter((i) => i !== drop).reverse();
		order.splice(1, 0, order[0]);
		let last;
		const seen = new Set();
		for (const i of order) {
			seen.add(i);
			const a = r.Assembly.split(ok("rtps_frag_Assembly", push(packets[i]))).fields;
			assert.equal(a.missing, BigInt(5 - seen.size));
			last = r.Assembly.make(a);
		}
		const nack = feedback(0n, [last]);
		assert.equal(r.selected(sample(nack, 6).set, 2n), false);
		assert.equal(r.Bitmap.split(sample(nack, 18).set).fields.base, BigInt(drop + 1));
		const request = api.types.Vec_rtps_wire_Part.split(ok("Vec_rtps_wire_Part", r.decode(api.copy(nack))))[2];
		const repaired = bytes(ok("rtps_reliable_SendUdp", r.repair(w, ann.endpoint, request, 0, 1)));
		assert.deepEqual(repaired, packets[drop]);
		const received = ok(
			"Option_rtps_reliable_DeliverSample",
			r.receive(reader, header("writer-spdp"), packet(repaired), api.copy(repaired), arena, slots, 0n, 10n),
		);
		const delivery = r.DeliverSample.split(
			api.types.Option_rtps_reliable_DeliverSample.split(received).fields._0,
		).fields;
		assert.deepEqual(view(arena.readBytes(), delivery.payload), body);
		fail("rtps_frag_Assembly", push(packets[0]), "Unmatched");
		assert.equal(r.wait_for_acknowledgments(w, 2n), false);
		feedback(0n);
		assert.equal(r.wait_for_acknowledgments(w, 2n), true);
		assert.equal(r.retained(w), 0n);
		const bad = read("reply");
		bad[0] = 0;
		fail("Vec_rtps_wire_Part", r.decode(api.copy(bad)), "Malformed");
		fail("Vec_rtps_wire_Part", r.decode(api.copy(read("reply").subarray(0, 25))), "Malformed");
	});
