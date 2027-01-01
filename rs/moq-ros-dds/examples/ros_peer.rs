//! A ROS 2 node over real RTPS for the live SDK and MCP tests, so that test needs no ROS installation.
//!
//! It publishes `/chatter`, `/cloud`, and the latched `/state`, serves `/arm` and `/count`, and reads `/cmd_vel`.
//! The maximum i32 goal sends malformed feedback, refuses its first cancellation, then
//! waits for disarm before completing cancellation so tests can exercise a pending result.
//! Everything a robot would act on is printed as one JSON line, which is what the test asserts on.
//!
//! `ros_peer <schema dir>...` joins `ROS_DOMAIN_ID` on loopback and runs until stdin closes.

#[path = "ros_peer/node.rs"]
mod node;
use std::io::Read;

fn main() {
    let (closed, stdin) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let _ = std::io::stdin().read_to_end(&mut Vec::new());
        let _ = closed.send(());
    });

    let domain = std::env::var("ROS_DOMAIN_ID")
        .expect("ROS_DOMAIN_ID")
        .parse()
        .expect("domain");
    let schemas =
        moq_ros_dds::SchemaCatalog::from_prefixes(std::env::args_os().skip(1)).expect("schemas");
    node::run(domain, schemas, stdin, |event| println!("{event}"));
}
