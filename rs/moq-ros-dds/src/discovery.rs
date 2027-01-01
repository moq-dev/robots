//! DDS discovery helpers and the FastDDS shared-memory diagnostic.

use std::fmt;

/// ROS 2 service endpoint names as they appear in the RTPS graph.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum ServiceEndpointKind {
    Request,
    Reply,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ServiceEndpoint {
    pub name: String,
    pub kind: ServiceEndpointKind,
    pub type_name: String,
    pub type_hash: String,
}

/// ROS 2 action endpoint names as they appear in the RTPS graph.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum ActionEndpointKind {
    SendGoal,
    GetResult,
    CancelGoal,
    Feedback,
    Status,
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ActionEndpoint {
    pub name: String,
    pub kind: ActionEndpointKind,
    pub type_name: String,
    pub type_hash: String,
}

pub fn service_endpoint(topic: &str, type_name: &str, type_hash: &str) -> Option<ServiceEndpoint> {
    let topic = topic.strip_prefix("rt/").unwrap_or(topic);
    let (prefix, suffix) = topic.split_once('/')?;
    let (kind, name) = match prefix {
        "rq" if suffix.ends_with("Request") => (
            ServiceEndpointKind::Request,
            suffix.strip_suffix("Request")?,
        ),
        "rr" if suffix.ends_with("Reply") => {
            (ServiceEndpointKind::Reply, suffix.strip_suffix("Reply")?)
        }
        _ => return None,
    };
    if name.is_empty() || name.contains("..") {
        return None;
    }
    Some(ServiceEndpoint {
        name: format!("/{name}"),
        kind,
        type_name: type_name.to_owned(),
        type_hash: type_hash.to_owned(),
    })
}

pub fn action_endpoint(topic: &str, type_name: &str, type_hash: &str) -> Option<ActionEndpoint> {
    let topic = topic.strip_prefix("rt/").unwrap_or(topic);
    let topic = topic
        .strip_prefix("rq/")
        .or_else(|| topic.strip_prefix("rr/"))
        .unwrap_or(topic);
    let (name, operation) = topic.split_once("/_action/")?;
    let operation = if matches!(operation, "feedback" | "status") {
        operation
    } else {
        operation
            .strip_suffix("Request")
            .or_else(|| operation.strip_suffix("Reply"))?
    };
    if name.is_empty() || name.contains("..") {
        return None;
    }
    let kind = match operation {
        "send_goal" => ActionEndpointKind::SendGoal,
        "get_result" => ActionEndpointKind::GetResult,
        "cancel_goal" => ActionEndpointKind::CancelGoal,
        "feedback" => ActionEndpointKind::Feedback,
        "status" => ActionEndpointKind::Status,
        _ => return None,
    };
    Some(ActionEndpoint {
        name: format!("/{name}"),
        kind,
        type_name: type_name.to_owned(),
        type_hash: type_hash.to_owned(),
    })
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LocatorKind {
    Udpv4,
    Udpv6,
    SharedMemory,
    Unknown,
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
        if self.warned {
            return None;
        }
        let diagnostic = detect_fastdds(observation)?;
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
    if !observation.local_fastdds {
        return None;
    }
    let has_udpv4 = observation
        .locators
        .iter()
        .any(|locator| locator.local && locator.kind == LocatorKind::Udpv4);
    let has_shm = observation
        .locators
        .iter()
        .any(|locator| locator.local && locator.kind == LocatorKind::SharedMemory);
    if has_shm && !has_udpv4 && observation.udp_samples == 0 {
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
