use super::sample_identity;
use speedy::{Endianness, Writable};

#[test]
fn inline_identity_matches_rustdds() {
    for sequence in [i64::MIN, -1, 0, 1, 0x0102030405060708, i64::MAX] {
        let id = rustdds::SampleIdentity {
            writer_guid: rustdds::GUID::from_bytes(std::array::from_fn(|i| i as u8)),
            sequence_number: sequence.into(),
        };
        assert_eq!(
            sample_identity(id).unwrap().as_slice(),
            id.write_to_vec_with_ctx(Endianness::LittleEndian).unwrap()
        );
    }
}
