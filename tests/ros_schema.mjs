import assert from "node:assert/strict";
import { load } from "../.tmp/crates/ros_schema/wasm32/index.mjs";

const api = await load();
api.arena(() => {
	const { ros_schema: ros } = api;
	const encode = (text) => {
		const bytes = new TextEncoder().encode(text);
		const region = api.reserve(bytes.byteLength);
		region.write(bytes);
		return region;
	};
	const text = (region) => api.copyText(region);
	const name = "std_msgs/msg/String";
	const source = "string data\n";
	const expected = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
	assert.equal(text(ros.hash_msg_text(encode(name), encode(source))), expected);
	assert.equal(text(ros.hash_msg_text(encode(name), encode("# comment\n string   data # trailing\n"))), expected);
	assert.equal(ros.catalog_round_trip_text(encode(name), encode(source), 1), true);
	assert.equal(
		ros.parse_srv_text(encode("std_srvs/srv/SetBool"), encode("bool data\n---\nbool success\nstring message\n")),
		true,
	);
	assert.equal(
		ros.parse_action_text(
			encode("example/action/DoThing"),
			encode("int32 goal\n---\nbool result\n---\nstring feedback\n"),
		),
		true,
	);
	assert.equal(
		ros.parse_idl_text(
			encode("example/msg/Idl"),
			encode("module example { struct Idl { sequence<unsigned long> values; }; };"),
		),
		true,
	);
	const idlReferences = "geometry_msgs/msg/Point\nfloat64 x\nfloat64 y\nfloat64 z\n";
	assert.equal(
		text(
			ros.hash_idl_text(
				encode("example/msg/Root"),
				encode("module example { struct Root { geometry_msgs::msg::Point point; }; };"),
				encode(idlReferences),
			),
		),
		"RIHS01_84ae195686f09abe8bd1c40370d6c2cd7ee72477ef84ea188b1b5305affb4fed",
	);
	const poseReferences =
		"geometry_msgs/msg/Point\nfloat64 x\nfloat64 y\nfloat64 z\n===\ngeometry_msgs/msg/Quaternion\nfloat64 x 0\nfloat64 y 0\nfloat64 z 0\nfloat64 w 1\n";
	const poseCatalog = ros.catalog_encode_with_references_text(
		encode("geometry_msgs/msg/Pose"),
		encode("Point position\nQuaternion orientation\n"),
		encode(poseReferences),
		7,
	);
	const poseCatalogText = text(poseCatalog);
	assert.ok(poseCatalogText.includes("geometry_msgs/msg/Point"));
	assert.equal(ros.catalog_decode_text(encode(poseCatalogText)), true);
	const fullCatalog =
		'{"version":3,"types":[],"topics":[{"name":"/cam","type_name":"sensor_msgs/msg/Image","type_hash":"RIHS01_x","qos_profile":"reliable"}],"services":[{"name":"/svc","request_type":"std_srvs/srv/SetBool_Request","response_type":"std_srvs/srv/SetBool_Response","request_hash":"RIHS01_r","response_hash":"RIHS01_s"}],"actions":[{"name":"/act","goal_type":"example/action/DoThing_Goal","result_type":"example/action/DoThing_Result","feedback_type":"example/action/DoThing_Feedback","goal_hash":"RIHS01_g","result_hash":"RIHS01_r","feedback_hash":"RIHS01_f"}],"cameras":[{"name":"cam","track":"/cam.hang","codec":"h264","width":640,"height":480}],"qos_profiles":["reliable"]}';
	assert.equal(text(ros.catalog_encode_full_text(encode(fullCatalog))), fullCatalog);
	assert.equal(text(ros.catalog_decode_full_text(encode(fullCatalog))), fullCatalog);
});
console.log("ros_schema wasm32 parity passed");
