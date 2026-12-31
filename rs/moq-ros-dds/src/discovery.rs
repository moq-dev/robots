//! DDS discovery helpers and the FastDDS shared-memory diagnostic.

use std::fmt;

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
    if has_shm && observation.udp_samples == 0 && (!has_udpv4 || observation.local_fastdds) {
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
        assert!(monitor.observe(&observation).is_some());
        assert!(monitor.observe(&observation).is_none());
    }
}
