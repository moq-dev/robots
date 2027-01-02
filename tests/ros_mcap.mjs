import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { zstdDecompressSync } from "node:zlib";
import { load } from "../.tmp/crates/ros_mcap/wasm32/index.mjs";

const api = await load();
const m = api.ros_mcap;
const utf8 = (s) => api.copy(new TextEncoder().encode(s));
function ok(type, value) {
	const result = api.types[`Result_${type}_ros_mcap_Error`].split(value);
	assert.equal(result.tag, "Ok");
	return result.fields._0;
}
function frame(bytes) {
	return m.Record.split(ok("ros_mcap_read_Record", m.decode(api.copy(bytes))));
}
function slice(bytes, span) {
	const { start, end } = m.Span.split(span).fields;
	return bytes.subarray(Number(start), Number(end));
}
function read(name) {
	return api.arena(() => {
		const bytes = readFileSync(new URL(`fixtures/ros_mcap/${name}.mcap`, import.meta.url));
		const reader = (value) => ok("ros_mcap_read_Reader", value);
		let state = reader(m.start(api.copy(bytes.subarray(0, 8))));
		let pos = 8;
		const messages = [];
		while (pos < bytes.length - 8) {
			const size = Number(ok("usize", m.record_size(api.copy(bytes.subarray(pos, pos + 9)))));
			const record = bytes.subarray(pos, pos + size);
			const { tag, fields } = frame(record);
			let raw = new Uint8Array();
			if (tag === "Chunk") {
				const info = m.Chunk.split(fields.info).fields;
				const payload = slice(record, fields.data);
				raw = info.zstd ? zstdDecompressSync(payload, { maxOutputLength: Number(info.raw) }) : payload;
				assert.equal(m.crc32(0, api.copy(raw)), fields.crc);
				for (let n = 0; n < raw.length; ) {
					const len = Number(ok("usize", m.record_size(api.copy(raw.subarray(n, n + 9)))));
					const inner = raw.subarray(n, n + len);
					const event = frame(inner);
					if (event.tag === "Message") {
						const key = m.Key.split(event.fields.key).fields;
						assert.equal(event.fields.published, key.log_time);
						messages.push([key.channel_id, key.sequence, m.crc32(0, api.copy(slice(inner, event.fields.data)))]);
					}
					n += len;
				}
			}
			if (tag === "Channel" && fields.schema === 0) {
				const lease = api.copyBytes(ok("Vec_u8", m.channel(1, 0, utf8("/moq/lease"))));
				assert.deepEqual(lease, new Uint8Array(record));
				assert.equal(slice(record, fields.topic).toString(), "/moq/lease");
				assert.equal(slice(record, fields.encoding).toString(), "json");
			}
			state = reader(m.advance(state, api.copy(record), api.copy(raw)));
			pos += size;
		}
		assert.equal(m.end(state, api.copy(bytes.subarray(pos))), true);
		return messages;
	});
}
const expected = [
	[1, 1, 0x089ea71a],
	[5, 1, 0x0cda9b87],
	[4, 1, 0xc355d4dd],
	[6, 1, 0xb81ffa8a],
	[2, 1, 0x224f58ad],
	[5, 2, 0xb466fce2],
	[1, 2, 0xd979e49f],
	[1, 3, 0x2dce6a1a],
];
assert.deepEqual(read("dump"), expected);
assert.deepEqual(read("export"), expected);
api.arena(() => {
	assert.equal(m.crc32(0, utf8("123456789")), 0xcbf43926);
	assert.equal(m.combine(m.crc32(0, utf8("1234")), m.crc32(0, utf8("56789")), 5n), 0xcbf43926);
	const makeKey = () => m.Key.make({ log_time: 123456789n, channel_id: 7, sequence: 42 });
	const hdrVec = api.copyBytes(ok("Vec_u8", m.message(makeKey(), 384n)));
	const hdrArr = new Uint8Array(ok("Array_u8_31", m.message_header(makeKey(), 384n)));
	assert.deepEqual(hdrArr, hdrVec);
	const locVec = api.copyBytes(ok("Vec_u8", m.location(123n, 456n)));
	const locArr = new Uint8Array(m.location_bytes(123n, 456n));
	assert.deepEqual(locArr, locVec);
	const fixture = readFileSync(new URL("fixtures/ros_mcap/dump.mcap", import.meta.url));
	const bad = m.check_chunk(2588n, 0x7760f115, api.copy(fixture.subarray(90, 2678)));
	const rejected = api.types.Result_unit_ros_mcap_Error.split(bad);
	assert.equal(rejected.tag, "Err");
	assert.equal(m.Error.split(rejected.fields._0).tag, "BadCrc");
	const partial = api.types.Result_ros_mcap_read_Record_ros_mcap_Error.split(
		m.decode(api.copy(fixture.subarray(8, 40))),
	);
	assert.equal(partial.tag, "Err");
	assert.equal(m.Error.split(partial.fields._0).tag, "Truncated");
	const key = (sequence) => m.Key.make({ log_time: 0xffffffffffffffffn, channel_id: 65535, sequence });
	assert.equal(m.ordered(key(2), key(1)), false);
	assert.equal(m.Run.split(m.run(0n, 0n, 65n, 64n, 4n)).tag, "Direct");
	assert.equal(m.Run.split(m.run(0n, 4n, 1n, 64n, 4n)).tag, "Spill");
	const batch = (n) => m.Batch.split(ok("ros_mcap_merge_Batch", m.batch(33n, n))).fields;
	assert.deepEqual({ ...batch(33n) }, { width: 32n, remaining: 1n, emit: false });
	assert.deepEqual({ ...batch(1n) }, { width: 1n, remaining: 0n, emit: false });
	const heads = api.types.Vec_ros_mcap_merge_RunHead.make(
		[2, 1].map((n) => m.RunHead.make({ key: key(n), size: n, remaining: 1n })),
	);
	const next = (n) =>
		api.types.Option_ros_mcap_merge_Emit.split(ok("Option_ros_mcap_merge_Emit", m.next(key(n), heads)));
	assert.equal(m.Emit.split(next(0).fields._0).fields.slot, 1n);
	assert.equal(m.Emit.split(next(1).fields._0).fields.slot, 0n);
	assert.equal(next(2).tag, "None");
});
