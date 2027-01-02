//! Native Zenoh and captured hiroz-protocol 0.2.1 oracles. No sessions or sockets.
use moq_ros_rattle::{ros_zenoh_core as ros, zenoh_wire as wire};
use std::collections::BTreeSet;
use zenoh::session::ZenohId;
use zenoh_codec::{RCodec, WCodec, Zenoh080};
use zenoh_protocol::transport::{TransportBody, TransportMessage};

#[test]
fn native_wire_parity() {
    let mut captured = BTreeSet::new();
    for mut bytes in [
        &include_bytes!("../../../tests/fixtures/zenoh/rust-tx.bin")[..],
        &include_bytes!("../../../tests/fixtures/zenoh/rust-rx.bin")[..],
        &include_bytes!("../../../tests/fixtures/zenoh/ros-tx.bin")[..],
        &include_bytes!("../../../tests/fixtures/zenoh/ros-rx.bin")[..],
        &include_bytes!("../../../tests/fixtures/zenoh/edges-tx.bin")[..],
        &include_bytes!("../../../tests/fixtures/zenoh/edges-rx.bin")[..],
        &include_bytes!("../../../tests/fixtures/zenoh/mixed-tx.bin")[..],
        &include_bytes!("../../../tests/fixtures/zenoh/mixed-rx.bin")[..],
    ] {
        while !bytes.is_empty() {
            let size = u16::from_le_bytes(bytes[..2].try_into().unwrap()) as usize;
            let (batch, tail) = bytes.split_at(2 + size);
            bytes = tail;
            let mut reader = &batch[2..];
            let mut decoded = wire::decode_batch(batch).unwrap();
            loop {
                let start = batch.len() - reader.len();
                let native: TransportMessage = Zenoh080.read(&mut reader).unwrap();
                assert_eq!(batch.len() - reader.len(), decoded.end);
                let mut encoded = Vec::new();
                Zenoh080.write(&mut encoded, &native).unwrap();
                assert_eq!(encoded, &batch[start..decoded.end]);
                if let TransportBody::Frame(frame) = native.body {
                    assert_eq!(decoded.header.sn, frame.sn);
                    let mut at = decoded.body.start;
                    for message in frame.payload {
                        let mut native_bytes = Vec::new();
                        Zenoh080.write(&mut native_bytes, &message).unwrap();
                        let m = wire::decode_message(batch, at).unwrap();
                        assert_eq!(&batch[at..m.end], native_bytes);
                        at = m.end;
                        let key = &batch[m.key.start..m.key.end];
                        if !m.skipped && key.starts_with(b"@ros2_lv/78/") {
                            captured.insert(std::str::from_utf8(key).unwrap());
                        }
                        let attachment = &batch[m.attachment.start..m.attachment.end];
                        if !attachment.is_empty() {
                            let (seq, stamp, id) =
                                zenoh_ext::z_deserialize::<(i64, i64, [u8; 16])>(
                                    &attachment.to_vec().into(),
                                )
                                .unwrap();
                            let a = ros::decode_attachment(attachment).unwrap();
                            assert_eq!((a.sequence, a.timestamp_ns, a.gid), (seq, stamp, id));
                            assert_eq!(
                                ros::encode_attachment(a).as_slice(),
                                zenoh_ext::z_serialize(&(seq, stamp, id))
                                    .to_bytes()
                                    .as_ref()
                            );
                        }
                    }
                    assert_eq!(at, decoded.end);
                }
                if reader.is_empty() {
                    break;
                }
                decoded = wire::transport_at(batch, decoded.end).unwrap();
            }
        }
    }
    // Domain 78 comes from the TCP captures. Domain 7 adds a namespaced
    // node and publisher generated with the old formatter.
    for row in include_str!("../../../tests/fixtures/zenoh/hiroz.tsv").lines() {
        let mut fields = row.split('\t');
        let s = fields.next().unwrap();
        let t = ros::parse_token(s).unwrap();
        if t.domain == 78 {
            assert!(captured.remove(s), "missing captured token {s}");
        } else {
            assert_eq!((t.domain, t.namespace.as_str()), (7, "/robot/front"));
        }
        assert_eq!(ros::format_token(&t).unwrap(), s);
        if t.kind == ros::Kind::Node {
            assert!(ros::parse_endpoint(s).is_err());
        } else {
            assert_eq!(ros::parse_endpoint(s).unwrap(), t);
            assert_eq!(t.name, fields.next().unwrap());
            assert_eq!(t.ty, fields.next().unwrap());
            assert_eq!(
                ros::format_qos(t.qos.unwrap()).unwrap(),
                fields.next().unwrap()
            );
            assert_eq!(
                ros::topic_key(t.domain, &t.name, &t.ty, &t.hash).unwrap(),
                fields.next().unwrap()
            );
        }
        assert_eq!(fields.next(), None);
        assert_eq!(
            ros::gid(s.as_bytes()).unwrap(),
            xxhash_rust::xxh3::xxh3_128(s.as_bytes()).to_le_bytes()
        );
    }
    assert!(captured.is_empty(), "missing golden rows for {captured:?}");
}

#[test]
fn native_zid_order_and_xxh3_boundaries() {
    let ids = [
        "1",
        "2",
        "ff",
        "100",
        "101",
        "10000",
        "8b20917502ee955ac4476e0266340d5c",
        "ffffffffffffffffffffffffffffffff",
    ];
    for a in ids {
        for b in ids {
            assert_eq!(
                ros::precedes(ros::rank(a).unwrap(), ros::rank(b).unwrap()),
                a.parse::<ZenohId>().unwrap() < b.parse::<ZenohId>().unwrap()
            );
        }
    }
    let input = (0..65535)
        .map(|n| (n * 71 + n / 11) as u8)
        .collect::<Vec<_>>();
    for n in (17..=300).chain([511, 512, 513, 1023, 1024, 1025, 2048, 4097, 65535]) {
        assert_eq!(
            ros::gid(&input[..n]).unwrap(),
            xxhash_rust::xxh3::xxh3_128(&input[..n]).to_le_bytes(),
            "length {n}"
        );
    }
}

// Change decoded messages using the native library, so the unsupported
// fields, lengths and extension chains come from Zenoh's own serializer.
#[test]
fn well_framed_non_ros_messages_do_not_end_the_session() {
    use zenoh_protocol::{
        core::EntityGlobalIdProto,
        network::NetworkBody,
        zenoh::{PushBody, RequestBody, ResponseBody, ext},
    };
    let stream = &include_bytes!("../../../tests/fixtures/zenoh/rust-rx.bin")[..];
    let batch_at = |mut bytes: &'static [u8], index: usize| {
        for i in 0..=index {
            let size = u16::from_le_bytes(bytes[..2].try_into().unwrap()) as usize;
            let (batch, tail) = bytes.split_at(size + 2);
            if i == index {
                return batch;
            }
            bytes = tail;
        }
        unreachable!()
    };
    let first = |bytes, index| {
        let batch = batch_at(bytes, index);
        let native: TransportMessage = Zenoh080.read(&mut &batch[2..]).unwrap();
        let TransportBody::Frame(frame) = native.body else {
            panic!()
        };
        frame.payload.into_iter().next().unwrap()
    };
    let mut push = first(stream, 4);
    let NetworkBody::Push(p) = &mut push.body else {
        panic!()
    };
    let PushBody::Put(put) = &mut p.payload else {
        panic!()
    };
    put.ext_attachment = Some(ext::AttachmentType {
        buffer: vec![0u8; 70000].into(),
    });
    let mut err = first(
        include_bytes!("../../../tests/fixtures/zenoh/edges-rx.bin"),
        5,
    );
    let NetworkBody::Response(r) = &mut err.body else {
        panic!()
    };
    let ResponseBody::Err(e) = &mut r.payload else {
        panic!()
    };
    e.encoding.id = 4;
    let mut query = first(
        include_bytes!("../../../tests/fixtures/zenoh/rust-tx.bin"),
        12,
    );
    let NetworkBody::Request(q) = &mut query.body else {
        panic!()
    };
    let RequestBody::Query(q) = &mut q.payload;
    q.ext_sinfo = Some(ext::SourceInfoType {
        id: EntityGlobalIdProto {
            zid: "42".parse().unwrap(),
            eid: 1,
        },
        sn: 7,
    });
    let mut state = wire::client(65480);
    let mut buffers = wire::buffers();
    for i in 0..2 {
        wire::ingest(&mut state, batch_at(stream, i), 0, &mut buffers).unwrap();
    }
    let mut header = wire::decode_batch(batch_at(stream, 4)).unwrap().header;
    header.batch_size = state.batch_size;
    for (message, skip) in [
        (push, true),
        (err, true),
        (query, true),
        (first(stream, 4), false),
    ] {
        let mut bytes = Vec::new();
        Zenoh080.write(&mut bytes, &message).unwrap();
        let decoded = wire::decode_message(&bytes, 0).unwrap();
        assert_eq!((decoded.skipped, decoded.end), (skip, bytes.len()));
        let mut offset = 0;
        while offset < bytes.len() {
            let packet = wire::packet(header, &bytes, offset).unwrap();
            let batch = wire::ingest(&mut state, &packet.wire, 1, &mut buffers).unwrap();
            assert_eq!(state.phase, wire::Phase::Active);
            if batch.header.kind == wire::Kind::Fragment && !batch.header.more {
                assert_eq!(wire::take_completed(&mut buffers, batch).unwrap(), bytes);
            }
            offset = packet.end;
            header.sn = packet.next_sn;
        }
        assert_eq!(state.held, 0);
    }
}

#[test]
fn mixed_transport_boundaries_match_zenoh_codec() {
    use zenoh_protocol::transport::{Close, KeepAlive};
    let mut stream = &include_bytes!("../../../tests/fixtures/zenoh/edges-rx.bin")[..];
    let mut next = || {
        let size = u16::from_le_bytes(stream[..2].try_into().unwrap()) as usize;
        let (batch, rest) = stream.split_at(size + 2);
        stream = rest;
        let mut reader = &batch[2..];
        let message: TransportMessage = Zenoh080.read(&mut reader).unwrap();
        assert!(reader.is_empty());
        message
    };
    let (_init, _open, _first, last, frame) = (next(), next(), next(), next(), next());
    let keep = TransportMessage::from(KeepAlive);
    let close = TransportMessage::from(Close {
        session: true,
        reason: 0,
    });
    for (tail, expected) in [
        (&last, wire::Kind::Fragment),
        (&close, wire::Kind::Close),
        (&keep, wire::Kind::KeepAlive),
        (&frame, wire::Kind::Frame),
    ] {
        let mut batch = vec![0; 2];
        for message in [&keep, &frame, tail] {
            Zenoh080.write(&mut batch, message).unwrap();
        }
        let len = u16::try_from(batch.len() - 2).unwrap();
        batch[..2].copy_from_slice(&len.to_le_bytes());
        let mut reader = &batch[2..];
        let mut at = 2;
        for kind in [wire::Kind::KeepAlive, wire::Kind::Frame, expected] {
            let _: TransportMessage = Zenoh080.read(&mut reader).unwrap();
            let parsed = wire::transport_at(&batch, at).unwrap();
            assert_eq!(
                (parsed.header.kind, parsed.end),
                (kind, batch.len() - reader.len())
            );
            at = parsed.end;
        }
        assert_eq!(at, batch.len());
    }
}
