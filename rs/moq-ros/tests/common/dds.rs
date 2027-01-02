//! Shared UDP-port-reserved DDS domain allocator for Rust tests.
//!
//! Shares the `10..100` domain pool and participant-119 loopback UDP
//! reservation socket with `js/ros/test/rig.ts` so concurrent Rust unit tests,
//! Rust integration tests, and JS rigs never discover each other and stay
//! strictly below Linux's ephemeral port range (`32768..60999`).

use std::{
    io,
    net::{Ipv4Addr, SocketAddrV4, UdpSocket},
};

pub const FIRST_DOMAIN: u32 = 10;
pub const DOMAIN_COUNT: u32 = 90;

/// Exclusive DDS domain reservation. Hold this guard until every DDS
/// participant and child process using `id()` has stopped.
#[derive(Debug)]
pub struct ClaimedDomain {
    id: u32,
    _reservation: UdpSocket,
}

impl ClaimedDomain {
    pub fn id(&self) -> u32 {
        self.id
    }

    #[allow(dead_code)]
    pub fn dds_config(&self) -> moq_ros_dds::DdsConfig {
        moq_ros_dds::DdsConfig {
            domain_id: self.id,
            localhost_only: true,
            ..Default::default()
        }
    }
}

/// Participant 119's unicast discovery port for `domain`, matching
/// `js/ros/test/rig.ts`. DDS never binds participant 119 in tests, and two
/// reservations cannot bind the same loopback UDP port at once.
pub const fn reservation_port(domain: u32) -> u16 {
    (7400 + 250 * domain + 10 + 2 * 119) as u16
}

#[allow(dead_code)]
pub fn try_claim_from_ports(candidates: &[(u32, u16)], start: usize) -> io::Result<ClaimedDomain> {
    if candidates.is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::AddrInUse,
            "no DDS domains configured",
        ));
    }
    let start = start % candidates.len();
    for step in 0..candidates.len() {
        let (domain, port) = candidates[(start + step) % candidates.len()];
        match UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, port)) {
            Ok(socket) => {
                return Ok(ClaimedDomain {
                    id: domain,
                    _reservation: socket,
                });
            }
            Err(error) if error.kind() == io::ErrorKind::AddrInUse => continue,
            Err(error) => {
                return Err(io::Error::new(
                    error.kind(),
                    format!("bind DDS domain {domain} reservation 127.0.0.1:{port}: {error}"),
                ));
            }
        }
    }
    Err(io::Error::new(
        io::ErrorKind::AddrInUse,
        format!(
            "no free DDS domain in pool of {} (all reservation sockets on 127.0.0.1 are in use)",
            candidates.len()
        ),
    ))
}

#[allow(dead_code)]
pub fn try_claim_dds_domain_from(domains: &[u32], start: usize) -> io::Result<ClaimedDomain> {
    let candidates: Vec<(u32, u16)> = domains
        .iter()
        .map(|&domain| (domain, reservation_port(domain)))
        .collect();
    try_claim_from_ports(&candidates, start)
}

#[allow(dead_code)]
pub fn try_claim_dds_domain() -> io::Result<ClaimedDomain> {
    let start = getrandom::u32().map_err(|error| {
        io::Error::other(format!("random start offset for DDS domain pool: {error}"))
    })? as usize;
    let domains: [u32; DOMAIN_COUNT as usize] =
        std::array::from_fn(|offset| FIRST_DOMAIN + offset as u32);
    try_claim_dds_domain_from(&domains, start)
}

/// Claim an exclusive DDS domain in `10..100` from the pool shared with
/// `js/ros/test/rig.ts`. Panics with a clear error if no domain is free.
pub fn claim_dds_domain() -> ClaimedDomain {
    try_claim_dds_domain().unwrap_or_else(|error| {
        panic!(
            "failed to claim DDS domain in {FIRST_DOMAIN}..{}: {error}",
            FIRST_DOMAIN + DOMAIN_COUNT
        )
    })
}
