//! RustDDS 0.15.1 keeps its message parser private. Compare its public RTPS elements
//! at the captured offsets, independent of the Rattle parser's spans.
use bytes::Bytes;
use moq_ros_rattle::rtps;
use rustdds::{SampleIdentity, SequenceNumber, SerializedPayload, Timestamp};
use speedy::{Endianness::LittleEndian, Readable, Writable};

#[test]
fn same_ros2_bytes() {
    let path = std::path::Path::new("../../tests/fixtures/rtps");
    for peer in ["jazzy", "humble", "cyclone"] {
        let cyclone = peer == "cyclone";
        for file in std::fs::read_dir(path.join(peer)).unwrap() {
            let file = file.unwrap().path();
            let name = file.file_stem().unwrap().to_str().unwrap();
            let data = Bytes::from(std::fs::read(file.as_path()).unwrap());
            let parts = rtps::decode(&data).unwrap();
            let h = rtps::header(&data).unwrap();
            assert_eq!(rtps::encode(h, &parts, &data).unwrap(), data);
            let pos = if matches!(name, "spdp" | "writer-spdp")
                || (cyclone && !matches!(name, "heartbeat" | "acknack"))
            {
                20
            } else {
                36
            };
            for p in parts {
                match p.kind {
                    9 => {
                        let stamp = Timestamp::read_from_buffer_with_ctx(
                            LittleEndian,
                            &data[pos + 4..pos + 12],
                        )
                        .unwrap();
                        assert_eq!(stamp.to_ticks(), (p.first << 32) | p.last);
                    }
                    21 if name != "dispose" => {
                        let start = pos + 12 + 4;
                        let seq = SequenceNumber::read_from_buffer_with_ctx(
                            LittleEndian,
                            &data[start + 12..start + 20],
                        )
                        .unwrap();
                        assert_eq!(i64::from(seq) as u64, p.first);
                        let mut cdr = start + 20;
                        if matches!(name, "request" | "reply") && !cyclone {
                            for _ in 0..if peer == "jazzy" { 2 } else { 1 } {
                                let value = &data[cdr + 4..cdr + 28];
                                let identity =
                                    SampleIdentity::read_from_buffer_with_ctx(LittleEndian, value)
                                        .unwrap();
                                assert_eq!(identity.writer_guid.to_bytes(), p.related.guid);
                                assert_eq!(
                                    i64::from(identity.sequence_number) as u64,
                                    p.related.sequence
                                );
                                assert_eq!(
                                    identity.write_to_vec_with_ctx(LittleEndian).unwrap(),
                                    value
                                );
                                cdr += 28;
                            }
                            cdr += 4;
                        }
                        let end = data.len()
                            - if peer == "jazzy" {
                                60
                            } else if cyclone && matches!(name, "request" | "reply" | "data") {
                                32
                            } else {
                                0
                            };
                        let bytes = data.slice(cdr..end);
                        let payload = SerializedPayload::from_bytes(&bytes).unwrap();
                        assert_eq!(
                            payload.bytes_slice(0, payload.len_serialized()),
                            data.slice(p.payload.start..p.payload.end)
                        );
                    }
                    6 | 7 if matches!(name, "heartbeat" | "acknack") => {
                        let base = SequenceNumber::read_from_buffer_with_ctx(
                            LittleEndian,
                            &data[pos + 12..pos + 20],
                        )
                        .unwrap();
                        assert_eq!(
                            i64::from(base) as u64,
                            if p.kind == 6 { p.set.base } else { p.first }
                        );
                    }
                    _ => {}
                }
            }
        }
    }
}
