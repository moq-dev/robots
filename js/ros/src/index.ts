/**
 * ROS 2 robots over Media over QUIC: discover them, read their topics, drive them, and call their services and actions.
 *
 * @module
 */
export type { Camera } from "./camera.js";
export {
	type Catalog,
	type CatalogAction,
	type CatalogAudio,
	type CatalogCamera,
	type CatalogDescription,
	CatalogError,
	type CatalogService,
	type CatalogTopic,
	type CatalogType,
	MAX_CATALOG_BYTES,
	MAX_CATALOG_ENTRIES,
	MAX_SCHEMA_BYTES,
	parseCatalog,
	parseTypeDocument,
	type TypeDocument,
} from "./catalog.js";
export { CdrError, type CdrErrorCode } from "./core.js";
export { discoverFleet, Fleet, type FleetRobot, MAX_FLEET } from "./fleet.js";
export { type Lease, LeaseError, operatorKey, parseLease } from "./lease.js";
export { MessageTypeError } from "./message.js";
export type { RpcStatusCode } from "./mrpc.js";
export { type ConnectOptions, Robot, type RobotConnection } from "./robot.js";
export { type CallOptions, type FenceOptions, type GoalOptions, RpcError, type RpcErrorCode } from "./rpc.js";
export {
	type ClaimOptions,
	Teleop,
	TeleopError,
	type TeleopErrorCode,
	type TeleopOptions,
	type TeleopStatus,
	type Twist,
} from "./teleop.js";
export { type Sample, type SubscribeOptions, TopicSubscription } from "./topic.js";
