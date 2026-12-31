# [M] MIR proofs for ROS schema graph and catalog round trips

## Goal

Complete the two semantic proofs deferred from `rattle/ros_schema` while preserving its existing panic-free, total, bounded implementation. The crate already rejects cyclic references and verifies catalog round trips behaviorally. This quest makes both properties explicit in Rattle's proof model.

## Plan

- Define a bounded graph relation over the root and resolved reference catalog, then prove that an accepted resolution has no path from any type back to itself. Keep the proof independent of allocation success and preserve fail-closed behavior at every bound.
- Define the canonical catalog representation and prove that decoding an encoded valid catalog reconstructs every section and that re-encoding produces the identical byte sequence.
- Regenerate and publish the affected MIR packages, then run Rust and WASM parity, mutation, and allocator-failure tests against the proven implementation.

## Related

- `rattle/ros_schema` — bounded ROS schema parser, RIHS01 hashing, and catalog implementation.
- `rattle/ros_schema/README.md` — current proven-versus-tested evidence table.

## Hosts

- linux - Rattle proving requires x86-64 or ARM64 Linux
