#![doc = "ROS 2 RTPS/DDS bridge primitives shared by the moq-ros binary."]
#![allow(unexpected_cfgs, dead_code, unused_imports)]

pub use moq_ros_rattle::{ros_bridge, ros_catalog, ros_schema};

pub mod bridge;
pub mod dds;
pub mod discovery;
pub mod relay;
pub mod rpc;
pub mod schema;
pub mod wire;

pub use bridge::{
    BridgeConfig, BridgeError, CommandBridge, CommandResult, JoinBridge, LiveCommandBridge,
    LocalMirror, UpBridge, zero_twist_payload,
};
pub use catalog::{
    CatalogAction, CatalogAudio, CatalogCamera, CatalogClock, CatalogDefinition,
    CatalogDescription, CatalogDocument, CatalogError, CatalogField, CatalogFieldType,
    CatalogService, CatalogTopic, CatalogType, MAX_CATALOG_BYTES, MAX_CATALOG_ENTRIES,
    MAX_SCHEMA_BYTES, TypeDocument,
};
pub use dds::{
    DdsConfig, DdsError, DdsParticipant, DdsQos, DdsReader, DdsSample, DdsTopic, DdsWriter,
    Durability, RawCdrAdapter, RawCdrDecoder, RawCdrError, Reliability, dds_topic_name,
    dds_type_name, open_rtps_participant, ros_action_type_name, ros_service_type_name,
    ros_topic_name, ros_type_name,
};
pub use discovery::{
    ActionEndpoint, ActionEndpointKind, DiscoveryMonitor, DiscoveryObservation, EndpointLocator,
    FASTDDS_UDP_HINT, FastDdsDiagnostic, LocatorKind, ServiceEndpoint, ServiceEndpointKind,
    action_endpoint, detect_fastdds, service_endpoint,
};
pub use relay::{
    CMD_VEL_FRAME_HEADER_BYTES, CatalogEntry, CmdVelFrame, CommandKind, CommandMessage,
    CommandTrack, LeaseSnapshot, MAX_CMD_VEL_CDR_BYTES, MockRelay, RelayError, RelayStats,
    RelaySubscription, TopicFrame, command_track_path,
};
pub use schema::{SchemaCatalog, SchemaEntry, SchemaError};

pub mod catalog;

pub use bridge::operator_key;
