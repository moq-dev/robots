use ros_smoke::round_trip;

#[test]
fn round_trip_preserves_boundary_values() {
    for value in [0, 1, u64::MAX / 2, 1 << 63, u64::MAX] {
        assert_eq!(round_trip(value), value);
    }
}
