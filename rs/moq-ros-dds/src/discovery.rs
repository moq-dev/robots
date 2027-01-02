//! DDS discovery helpers and the FastDDS shared-memory diagnostic.

use std::fmt;

use crate::ros_catalog as core;
pub use core::{ActionKind as ActionEndpointKind, LocatorKind, ServiceKind as ServiceEndpointKind};

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ServiceEndpoint {
    pub name: String,
    pub kind: ServiceEndpointKind,
    pub type_name: String,
    pub type_hash: String,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ActionEndpoint {
    pub name: String,
    pub kind: ActionEndpointKind,
    pub type_name: String,
    pub type_hash: String,
}

pub fn service_endpoint(topic: &str, type_name: &str, type_hash: &str) -> Option<ServiceEndpoint> {
    let (name, kind) = core::service_endpoint(topic)?;
    Some(ServiceEndpoint {
        name,
        kind,
        type_name: type_name.to_owned(),
        type_hash: type_hash.to_owned(),
    })
}

pub fn action_endpoint(topic: &str, type_name: &str, type_hash: &str) -> Option<ActionEndpoint> {
    let (name, kind) = core::action_endpoint(topic)?;
    Some(ActionEndpoint {
        name,
        kind,
        type_name: type_name.to_owned(),
        type_hash: type_hash.to_owned(),
    })
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct EndpointLocator {
    pub kind: LocatorKind,
    pub local: bool,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DiscoveryObservation {
    pub participant_name: String,
    pub locators: Vec<EndpointLocator>,
    pub udp_samples: u64,
    pub local_fastdds: bool,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FastDdsDiagnostic {
    pub warning: String,
    pub needs_udp_override: bool,
}

/// Startup diagnostic state. A bridge may observe several SPDP/SEDP updates
/// for one participant, so the operator warning is emitted once per monitor.
#[derive(Clone, Debug, Default)]
pub struct DiscoveryMonitor {
    warned: bool,
}

impl DiscoveryMonitor {
    /// Whether the warning was already emitted, so there is nothing left to observe.
    pub fn warned(&self) -> bool {
        self.warned
    }

    pub fn observe(&mut self, observation: &DiscoveryObservation) -> Option<FastDdsDiagnostic> {
        let diagnostic = diagnose(self.warned, observation)?;
        self.warned = true;
        Some(diagnostic)
    }
}

impl fmt::Display for FastDdsDiagnostic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.warning)
    }
}

pub const FASTDDS_UDP_HINT: &str = "FastDDS shared-memory transport was discovered without UDPv4 samples. Set FASTDDS_BUILTIN_TRANSPORTS=UDPv4 or switch to rmw_cyclonedds_cpp / rmw_zenoh_cpp.";

pub fn detect_fastdds(observation: &DiscoveryObservation) -> Option<FastDdsDiagnostic> {
    diagnose(false, observation)
}

fn diagnose(warned: bool, observation: &DiscoveryObservation) -> Option<FastDdsDiagnostic> {
    let mask = observation
        .locators
        .iter()
        .fold(0, |mask, loc| core::locator(mask, loc.kind, loc.local));
    if core::warn(
        warned,
        observation.local_fastdds,
        mask,
        observation.udp_samples,
    ) {
        Some(FastDdsDiagnostic {
            warning: FASTDDS_UDP_HINT.to_owned(),
            needs_udp_override: true,
        })
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn warns_once_for_shm_only_fastdds() {
        let observation = DiscoveryObservation {
            participant_name: "fastdds".into(),
            locators: vec![EndpointLocator {
                kind: LocatorKind::SharedMemory,
                local: true,
            }],
            udp_samples: 0,
            local_fastdds: true,
        };
        let diagnostic = detect_fastdds(&observation).unwrap();
        assert!(
            diagnostic
                .warning
                .contains("FASTDDS_BUILTIN_TRANSPORTS=UDPv4")
        );
        assert!(
            detect_fastdds(&DiscoveryObservation {
                udp_samples: 1,
                ..observation.clone()
            })
            .is_none()
        );
        let mut monitor = DiscoveryMonitor::default();
        assert!(!monitor.warned());
        assert!(monitor.observe(&observation).is_some());
        assert!(monitor.warned());
        assert!(monitor.observe(&observation).is_none());
    }

    #[test]
    fn recognizes_service_and_action_endpoints_without_identity_assumptions() {
        let service =
            service_endpoint("rt/rq/demoResetRequest", "demo/srv/Reset_Request", "hash").unwrap();
        assert_eq!(service.name, "/demoReset");
        assert_eq!(service.kind, ServiceEndpointKind::Request);
        let action = action_endpoint(
            "rt/rq/turtle1/rotate_absolute/_action/send_goalRequest",
            "demo/action/Rotate_Feedback",
            "hash",
        )
        .unwrap();
        assert_eq!(action.name, "/turtle1/rotate_absolute");
        assert_eq!(action.kind, ActionEndpointKind::SendGoal);
        assert!(action_endpoint("rt/foo/_action/unknown", "demo/action/Foo", "hash").is_none());
    }
}
