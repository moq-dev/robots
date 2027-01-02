use rtps::*;
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

struct FailAlloc;
thread_local! { static LEFT: Cell<usize> = const { Cell::new(usize::MAX) }; }
unsafe impl GlobalAlloc for FailAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let left = LEFT.get();
        if left == 0 {
            return std::ptr::null_mut();
        }
        if left != usize::MAX {
            LEFT.set(left - 1);
        }
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, p: *mut u8, layout: Layout) {
        unsafe { System.dealloc(p, layout) }
    }
}
#[global_allocator]
static ALLOC: FailAlloc = FailAlloc;

fn fail_each<T: std::fmt::Debug + Eq>(mut call: impl FnMut() -> Result<T, Error>) {
    let expected = call().unwrap();
    for n in 0.. {
        LEFT.set(n);
        let result = call();
        LEFT.set(usize::MAX);
        if result.is_ok() {
            assert_eq!(result.unwrap(), expected);
            break;
        }
        assert_eq!(result, Err(Error::OutOfMemory));
    }
}

const PEERS: [&str; 3] = ["jazzy", "humble", "cyclone"];
const HASH: &[u8] = b"RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
const NO_ID: Identity = Identity {
    guid: [0; 16],
    sequence: 0,
};

fn capture(peer: &str, kind: &str) -> Vec<u8> {
    std::fs::read(format!("tests/fixtures/rtps/{peer}/{kind}.bin")).unwrap()
}
fn span(bytes: &[u8], s: Span) -> &[u8] {
    &bytes[s.start..s.end]
}
fn message(bytes: &[u8], kind: u8) -> Part {
    decode(bytes)
        .unwrap()
        .into_iter()
        .find(|p| p.kind == kind)
        .unwrap()
}

#[test]
fn captures() {
    for peer in PEERS {
        for file in std::fs::read_dir(format!("tests/fixtures/rtps/{peer}")).unwrap() {
            let path = file.unwrap().path();
            let bytes = std::fs::read(&path).unwrap();
            let h = header(&bytes).unwrap();
            assert_eq!(
                (h.version, h.vendor),
                if peer == "cyclone" {
                    (0x201, 0x110)
                } else {
                    (0x203, 0x10f)
                }
            );
            let parts = decode(&bytes).unwrap_or_else(|e| panic!("{path:?} {e:?}"));
            assert_eq!(encode(h, &parts, &bytes).unwrap(), bytes);
            fail_each(|| decode(&bytes));
            fail_each(|| encode(h, &parts, &bytes));
            for p in parts {
                if p.kind == 21 && p.flags & 4 != 0 && matches!(p.writer, 0x100c2 | 0x3c2 | 0x4c2) {
                    let payload = span(&bytes, p.payload);
                    let a = discover(payload).unwrap();
                    let new = announce(&a, payload).unwrap();
                    let b = discover(&new).unwrap();
                    assert_eq!(b.qos, a.qos);
                    assert_eq!(b.locators, a.locators);
                    assert_eq!(b.endpoint, a.endpoint);
                    assert_eq!(b.participant, a.participant);
                    if p.writer == 0x100c2 {
                        assert_eq!(a.participant[..12], h.prefix);
                        assert_eq!(a.lease_seconds, if peer == "cyclone" { 10 } else { 20 });
                        assert_eq!(
                            a.endpoints,
                            if peer == "cyclone" { 0xfc3f } else { 0xf0c3f }
                        );
                        assert_eq!(a.locators.len(), if peer == "cyclone" { 4 } else { 2 });
                    } else {
                        assert_eq!(&a.endpoint[..12], &h.prefix);
                        assert_eq!(span(payload, a.topic), b"rt/wire_sample");
                        assert_eq!(span(payload, a.type_name), b"std_msgs::msg::dds_::String_");
                        assert_eq!(
                            span(payload, a.typehash),
                            if peer == "jazzy" { HASH } else { &[] }
                        );
                        assert_eq!(span(payload, a.typehash), span(&new, b.typehash));
                        assert_eq!((a.qos.reliable, a.qos.transient), (true, false));
                    }
                    fail_each(|| announce(&a, payload));
                }
            }
        }
    }
}

#[test]
fn identities_and_payloads() {
    for peer in PEERS {
        let data = capture(peer, "data");
        assert_eq!(
            span(&data, message(&data, 21).payload),
            b"\0\x01\0\0\x0c\0\0\0payload-one\0"
        );
        let request = capture(peer, "request");
        let reply = capture(peer, "reply");
        let a = message(&request, 21);
        let b = message(&reply, 21);
        let mut body = span(&reply, b.payload);
        if peer == "cyclone" {
            let id = cyclone_identity(span(&request, a.payload)).unwrap();
            assert_eq!(id, cyclone_identity(body).unwrap());
            assert_eq!(id.sequence, 1);
            assert_eq!(id.client, [0x2c, 0x6a, 0xfb, 0x7c, 0x41, 0x18, 0x38, 0xfa]);
            body = &body[20..];
        } else {
            assert_eq!(a.related.sequence, 0xffff_ffff_0000_0000);
            assert_eq!(&a.related.guid[..12], &header(&request).unwrap().prefix);
            assert_eq!(b.related.guid, a.related.guid);
            assert_eq!(b.related.sequence, a.first);
            let pair = reply_qos(b.related, true).unwrap();
            assert_eq!(pair.len(), 60);
            assert_eq!(
                span(&reply, b.inline_qos),
                if peer == "jazzy" {
                    &pair[..]
                } else {
                    &pair[28..]
                }
            );
            body = &body[4..];
        }
        assert_eq!(body, b"\x01\0\0\0\x0c\0\0\0version-one\0");
    }
}

#[test]
fn fragment_groups() {
    for peer in PEERS {
        let mut arena = vec![0; 70100];
        let mut slots = vec![vacant(); 2];
        let n = if peer == "cyclone" { 6 } else { 2 };
        let (wh, tx, rh, rx, qos) = endpoints(peer);
        let mut r = reader(rh, entity(rx), qos, tx).unwrap();
        for i in (1..=n).rev() {
            let bytes = capture(peer, &format!("frag{i}"));
            let p = message(&bytes, 22);
            let mut push = || reassemble(&mut arena, &mut slots, 1, 10, &r, wh, p, &bytes).unwrap();
            let a = push();
            if i > 1 {
                assert_eq!(push(), a);
            }
            assert_eq!(a.missing, (p.fragments.first - 1) as usize);
            if i == 1 {
                assert_eq!(a.region.start, 0);
                assert_eq!(a.region.bits, if peer == "cyclone" { 70012 } else { 70009 });
                assert_eq!(&arena[..8], b"\0\x01\0\0\x71\x11\x01\0");
                assert_eq!(&arena[8..70008], vec![b'x'; 70000]);
                assert_eq!(arena[70008], 0);
                assert_eq!(accounted(&slots, arena.len()), Ok(a.region.end));
                assert_eq!(
                    direct(&mut r, wh, &capture(peer, "data"))
                        .unwrap()
                        .unwrap()
                        .key,
                    id(tx, 1)
                );
                let d = drain(&mut r, &mut slots, &arena).unwrap().unwrap();
                assert_eq!(
                    (d.key, d.payload),
                    (
                        id(tx, 2),
                        Span {
                            start: 0,
                            end: a.region.bits
                        }
                    )
                );
                assert_eq!(accounted(&slots, arena.len()), Ok(0));
            }
        }
    }
}

fn endpoints(peer: &str) -> (Header, Endpoint, Header, Endpoint, Qos) {
    let mut qos = defaults().qos;
    qos.reliable = true;
    qos.depth = 8;
    let side = |spdp, sedp, expected| {
        let mut participant = empty_peer();
        let mut slots = vec![empty_endpoint()];
        let mut ingest = |name| {
            let bytes = capture(peer, name);
            let p = message(&bytes, 21);
            observe(
                &mut participant,
                &mut slots,
                7,
                header(&bytes).unwrap(),
                p.writer,
                span(&bytes, p.payload),
                b"rt/wire_sample",
                b"std_msgs::msg::dds_::String_",
                qos,
                &[],
            )
        };
        assert_eq!(ingest(sedp), Err(Error::Unmatched));
        let participant = ingest(spdp).unwrap();
        assert_eq!(participant.change, Change::ParticipantSeen);
        let matched = ingest(sedp).unwrap();
        assert_eq!(matched.change, expected);
        assert_eq!(slots, [matched.endpoint]);
        assert_eq!(matched.participant, participant.participant);
        let mut state = matched.participant;
        let deadline = state.deadline;
        assert_eq!(expire_peer(&mut state, &mut slots, deadline - 1), None);
        assert_eq!(
            expire_peer(&mut state, &mut slots, deadline)
                .unwrap()
                .change,
            Change::Expired
        );
        assert_eq!(slots, [empty_endpoint()]);
        (header(&capture(peer, spdp)).unwrap(), matched.endpoint)
    };
    let (w, pub_ep) = side("writer-spdp", "publication", Change::WriterMatched);
    let (r, sub_ep) = side("spdp", "subscription", Change::ReaderMatched);
    (w, pub_ep, r, sub_ep, qos)
}

fn entity(ep: Endpoint) -> u32 {
    u32::from_be_bytes(ep.guid[12..].try_into().unwrap())
}
fn id(ep: Endpoint, sequence: u64) -> Identity {
    Identity {
        guid: ep.guid,
        sequence,
    }
}

#[test]
fn independently_matched_and_retained() {
    for peer in PEERS {
        let (wh, mut tx, rh, mut rx, mut qos) = endpoints(peer);
        let data = capture(peer, "data");
        let cdr = span(&data, message(&data, 21).payload);
        let mut w = writer(wh, entity(tx), qos, cdr.len() * 2, 1400, 2).unwrap();
        let lost = publish(&mut w, cdr, NO_ID).unwrap();
        assert_eq!((lost.matched, lost.retained, lost.bytes), (0, false, 0));
        assert_eq!(attach(&mut w, rx), Ok(2));
        let gap = send(&mut w, rx.guid, 1, 1).unwrap();
        let mut r = reader(rh, entity(rx), qos, tx).unwrap();
        let g = message(&gap.bytes, 8);
        assert_eq!((g.first, g.set.base), (1, 2));
        assert_eq!(respond(&mut r, wh, g, &[], &[]).unwrap(), None);
        assert_eq!(r.next, 2);
        let mut other = rx;
        other.guid[14] += 1;
        assert_eq!(attach(&mut w, other), Ok(2));
        let live = publish(&mut w, cdr, id(rx, 17)).unwrap();
        assert_eq!((live.sequence, live.matched, live.bytes), (2, 2, cdr.len()));
        let sent = send(&mut w, rx.guid, 2, 1).unwrap();
        let delivered = direct(&mut r, wh, &sent.bytes).unwrap().unwrap();
        assert_eq!(delivered.related, id(rx, 17));
        assert_eq!(span(&sent.bytes, delivered.payload), cdr);
        assert_eq!(direct(&mut r, wh, &sent.bytes), Ok(None));
        let (hb, timer) = heartbeat(&mut w, rx.guid, 0, 60, 20).unwrap();
        assert_eq!(timer.deadline, 80);
        let ack = respond(&mut r, wh, message(&hb.bytes, 7), &[], &[])
            .unwrap()
            .unwrap();
        let ack = message(&ack.bytes, 6);
        assert_eq!(ack.set.base, 3);
        assert_eq!(acknowledge(&mut w, rx.guid, ack), Ok(true));
        assert_eq!(acknowledge(&mut w, rx.guid, ack), Ok(false));
        assert!(!wait_for_acknowledgments(&w, 2));
        assert_eq!(retained(&w), cdr.len());
        assert!(detach(&mut w, other.guid));
        assert!(wait_for_acknowledgments(&w, 2));
        assert_eq!(retained(&w), 0);

        qos.transient = true;
        qos.depth = 2;
        assert!(!compatible(tx.qos, qos));
        rx.qos = qos;
        tx.qos = qos;
        let mut w = writer(wh, entity(tx), qos, 3 * cdr.len(), 1400, 1).unwrap();
        for n in 1..=3 {
            assert_eq!(publish(&mut w, cdr, NO_ID).unwrap().sequence, n);
        }
        assert_eq!(retained(&w), 2 * cdr.len());
        assert_eq!(attach(&mut w, rx), Ok(2));
        assert_eq!(
            message(&send(&mut w, rx.guid, 1, 1).unwrap().bytes, 8)
                .set
                .base,
            2
        );
        assert_eq!(
            message(&send(&mut w, rx.guid, 2, 1).unwrap().bytes, 21).first,
            2
        );
        let mut ack = ack;
        ack.set.base = 4;
        acknowledge(&mut w, rx.guid, ack).unwrap();
        assert!(wait_for_acknowledgments(&w, 3));
        assert_eq!(retained(&w), 2 * cdr.len());

        qos.reliable = false;
        qos.transient = false;
        tx.qos = qos;
        rx.qos = qos;
        let mut r = reader(rh, entity(rx), qos, tx).unwrap();
        let mut w = writer(wh, entity(tx), qos, cdr.len(), 1400, 1).unwrap();
        attach(&mut w, rx).unwrap();
        for _ in 0..3 {
            publish(&mut w, cdr, NO_ID).unwrap();
        }
        assert_eq!(retained(&w), cdr.len());
        assert!(wait_for_acknowledgments(&w, 3));
        let sent = send(&mut w, rx.guid, 3, 1).unwrap();
        assert_eq!(
            direct(&mut r, wh, &sent.bytes).unwrap().unwrap().key,
            id(tx, 3)
        );
        assert_eq!(direct(&mut r, wh, &sent.bytes), Ok(None));
    }
}

fn random(seed: &mut u32) -> usize {
    *seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
    (*seed >> 8) as usize
}

fn direct(r: &mut Reader, h: Header, bytes: &[u8]) -> Result<Option<DeliverSample>, Error> {
    receive(r, h, message(bytes, 21), bytes, &mut [], &mut vec![], 0, 1)
}

#[test]
fn seeded_loss_reorder_duplicate_repair() {
    for seed in 0..64 {
        let (wh, tx, rh, rx, qos) = endpoints(PEERS[seed % 3]);
        let mut rand = seed as u32;
        let mut w = writer(wh, entity(tx), qos, 32768, 1400, 2).unwrap();
        let mut other = rx;
        other.guid[14] ^= 1;
        let peers = [rx, other];
        let mut readers = peers.map(|peer| {
            attach(&mut w, peer).unwrap();
            reader(rh, entity(peer), qos, tx).unwrap()
        });
        let one = b"\x00\x01\x00\x00only";
        let mut two = vec![0u8; 1401 + random(&mut rand) % 12000];
        for byte in &mut two[4..] {
            *byte = random(&mut rand) as u8;
        }
        let related = id(rx, 9);
        publish(&mut w, one, NO_ID).unwrap();
        publish(&mut w, &two, related).unwrap();
        let n = two.len().div_ceil(1400);
        let bill = two.len() + n.div_ceil(8);
        let mut slots = vec![vacant(); 2];
        let mut arena = vec![0; bill * 2];
        let mut packets = vec![];
        // Lose sequence 1. Both readers get disjoint subsets of sequence 2,
        // with at least one known fragment and one hole each.
        for i in 1..=n {
            let local = if i <= 2 { i - 1 } else { random(&mut rand) % 2 };
            let bytes = send(&mut w, peers[local].guid, 2, i as u32).unwrap().bytes;
            packets.push((local, bytes.clone()));
            packets.push((local, bytes));
        }
        for i in 1..packets.len() {
            packets.swap(i, random(&mut rand) % (i + 1));
        }
        let mut seen = [
            std::collections::BTreeSet::new(),
            std::collections::BTreeSet::new(),
        ];
        for (i, bytes) in packets {
            let p = message(&bytes, 22);
            assert_eq!(p.related, related);
            assert_eq!(
                receive(
                    &mut readers[i],
                    wh,
                    p,
                    &bytes,
                    &mut arena,
                    &mut slots,
                    0,
                    100
                ),
                Ok(None)
            );
            seen[i].insert(p.fragments.first);
        }
        assert_eq!(accounted(&slots, arena.len()), Ok(2 * bill));
        for i in 0..2 {
            let r = &mut readers[i];
            let guid = peers[i].guid;
            // An ordinary heartbeat needs both a sample and a fragment request.
            let hb = heartbeat(&mut w, guid, 0, 0, 5).unwrap().0;
            let reply = respond(r, wh, message(&hb.bytes, 7), &slots, &arena)
                .unwrap()
                .unwrap();
            let ack = message(&reply.bytes, 6);
            assert_eq!(
                (ack.set.base, ack.set.bits, ack.set.words[0]),
                (1, 2, 0x80000000)
            );
            assert!(acknowledge(&mut w, guid, ack).unwrap());
            let first = repair(&w, guid, ack, 0, 1).unwrap().bytes;
            let mut nack = message(&reply.bytes, 18);
            // Vary which sequence finishes first.
            let early = random(&mut rand) % 2 == 0;
            if !early {
                let d = direct(r, wh, &first).unwrap().unwrap();
                assert_eq!(span(&first, d.payload), one);
            }
            for round in 1..=n {
                assert_eq!(nack.first, 2);
                let hole = (1..=n as u32).find(|num| !seen[i].contains(num)).unwrap();
                assert_eq!(nack.set.base, u64::from(hole));
                for num in 1..=n as u32 {
                    assert_eq!(selected(nack.set, num as u64), !seen[i].contains(&num));
                }
                assert!(acknowledge(&mut w, guid, nack).unwrap());
                let bytes = repair(&w, guid, nack, 0, 1).unwrap().bytes;
                let p = message(&bytes, 22);
                seen[i].insert(hole);
                let d =
                    receive(r, wh, p, &bytes, &mut arena, &mut slots, round as u64, 100).unwrap();
                if seen[i].len() == n {
                    let d = if early {
                        assert_eq!(d, None);
                        assert_eq!(drain(r, &mut slots, &arena), Ok(None));
                        let d = direct(r, wh, &first).unwrap().unwrap();
                        assert_eq!(span(&first, d.payload), one);
                        drain(r, &mut slots, &arena).unwrap().unwrap()
                    } else {
                        d.unwrap()
                    };
                    assert_eq!((d.key, d.related), (id(tx, 2), related));
                    assert_eq!(span(&arena, d.payload), two);
                    assert_eq!(
                        receive(r, wh, p, &bytes, &mut arena, &mut slots, 20, 100),
                        Ok(None)
                    );
                    break;
                }
                assert_eq!(d, None);
                let fragment = random(&mut rand) % 2 == 0;
                let hb = heartbeat(&mut w, guid, if fragment { 2 } else { 0 }, 1, 5)
                    .unwrap()
                    .0;
                let reply = respond(
                    r,
                    wh,
                    message(&hb.bytes, if fragment { 19 } else { 7 }),
                    &slots,
                    &arena,
                )
                .unwrap()
                .unwrap();
                nack = message(&reply.bytes, 18);
            }
            assert_eq!(r.next, 3);
            assert_eq!(accounted(&slots, arena.len()), Ok((1 - i) * bill));
            let hb = heartbeat(&mut w, guid, 0, 80, 5).unwrap().0;
            let reply = respond(r, wh, message(&hb.bytes, 7), &slots, &arena)
                .unwrap()
                .unwrap();
            acknowledge(&mut w, guid, message(&reply.bytes, 6)).unwrap();
            assert_eq!(wait_for_acknowledgments(&w, 2), i == 1);
        }
        assert_eq!(retained(&w), 0);
    }
}

// Vary admission pressure independently of encoding and datagram boundaries.
fn inject(
    arena: &mut [u8],
    slots: &mut Vec<Assembly>,
    now: u64,
    ttl: u64,
    reliable: bool,
    key: Identity,
    f: Fragments,
    bytes: &[u8],
) -> Result<Assembly, Error> {
    let h = Header {
        prefix: key.guid[..12].try_into().unwrap(),
        version: 0x203,
        vendor: 0x10f,
    };
    let mut remote = empty_endpoint();
    remote.matched = true;
    remote.writer = true;
    remote.guid = key.guid;
    remote.qos.reliable = reliable;
    let r = reader(h, 4, remote.qos, remote).unwrap();
    let mut p = part(22, 1);
    p.first = key.sequence;
    p.writer = entity(remote);
    p.fragments = f;
    p.payload = Span {
        start: 0,
        end: bytes.len(),
    };
    reassemble(arena, slots, now, ttl, &r, h, p, bytes)
}

#[test]
fn limits_conflicts_and_expiry() {
    let mut arena = [0u8; 34];
    let mut slots = vec![vacant(); 3];
    let key = |sequence| Identity {
        guid: [1; 16],
        sequence,
    };
    let f = Fragments {
        sample: 16,
        size: 4,
        first: 1,
        count: 1,
    };
    let mut put =
        |seq, f, bytes: &[u8]| inject(&mut arena, &mut slots, 1, 10, true, key(seq), f, bytes);
    assert_eq!(put(1, f, b"aaaa").unwrap().region.end, 17);
    assert_eq!(put(2, f, b"bbbb").unwrap().region.end, 34);
    assert_eq!(put(3, f, b"cccc"), Err(Error::Limit));
    assert_eq!(
        put(2, Fragments { sample: 15, ..f }, b"bbbb"),
        Err(Error::Conflict)
    );
    assert_eq!(
        put(2, Fragments { size: 8, ..f }, b"bbbbbbbb"),
        Err(Error::Conflict)
    );
    assert_eq!(put(1, f, b"aaaa").unwrap().missing, 3);
    assert_eq!(put(1, f, b"nope"), Err(Error::Conflict));
    assert_eq!(put(3, f, b"cccc").unwrap().region.start, 0);
    assert_eq!(accounted(&slots, 34), Ok(34));
    assert_eq!(accounted(&slots, 33), Err(Error::Conflict));
    assert_eq!(expire(&mut slots, 10), 2);
    assert_eq!(expire(&mut slots, 11), 0);
    assert_eq!(accounted(&slots, 34), Ok(0));
    assert_eq!(reserve(usize::MAX - 1, usize::MAX, 1, 1), Err(Error::Limit));
    let max = 64 * 1024 * 1024;
    assert_eq!(
        fragment(max, 61440, 1).unwrap(),
        Span {
            start: 0,
            end: 61440
        }
    );
    assert_eq!(fragment(max + 1, 1400, 1), Err(Error::Limit));
    assert_eq!(fragment(max, 61441, 1), Err(Error::Limit));
    assert_eq!(fragment(max, 1400, 0), Err(Error::Malformed));
    for seed in 0..128 {
        let mut rand = seed;
        let cap = random(&mut rand) % 1024;
        let mut arena = vec![0; cap];
        let mut slots = vec![vacant(); 12];
        let mut model = vec![];
        for sn in 1..=15 {
            let size = 5 + random(&mut rand) % 120;
            let bill = size + size.div_ceil(4).div_ceil(8);
            let used: usize = model.iter().sum();
            let result = inject(
                &mut arena,
                &mut slots,
                1,
                1,
                true,
                key(sn),
                Fragments {
                    sample: size as u32,
                    ..f
                },
                b"test",
            );
            if model.len() < slots.len() && used + bill <= cap {
                assert_eq!(result.unwrap().region.end, used + bill);
                model.push(bill);
            } else {
                assert_eq!(result, Err(Error::Limit));
            }
            assert_eq!(accounted(&slots, cap).unwrap(), model.iter().sum::<usize>());
        }
    }
}

#[test]
fn invalid_datagrams_and_extensions() {
    let h = header(&capture("jazzy", "data")).unwrap();
    for peer in PEERS {
        let data = capture(peer, "data");
        for n in 0..data.len() {
            if let Ok(parts) = decode(&data[..n]) {
                // A prefix ending exactly between submessages can be a whole datagram.
                assert!(matches!(n, 32 | 36 | 48 | 76 | 92));
                assert_eq!(
                    encode(header(&data).unwrap(), &parts, &data[..n]).unwrap(),
                    &data[..n]
                );
            }
        }
        for i in 0..8 {
            let mut frame = data.clone();
            frame[i] ^= 0xff;
            if i < 5 {
                assert!(decode(&frame).is_err());
            }
        }
        let publication = capture(peer, "publication");
        let p = message(&publication, 21);
        let pl = span(&publication, p.payload);
        for n in 0..pl.len() {
            assert!(discover(&pl[..n]).is_err());
        }
        let mut pl = pl.to_vec();
        let loc = discover(&pl).unwrap().topic.start;
        pl[loc - 4..loc].copy_from_slice(&u32::MAX.to_le_bytes());
        assert_eq!(discover(&pl), Err(Error::Limit));
        let dispose = capture(peer, "dispose");
        let d = message(&dispose, 21);
        assert_eq!(
            d.disposed,
            discover(span(&publication, p.payload)).unwrap().endpoint
        );
        if peer != "cyclone" {
            assert_eq!(
                dispose_qos(d.disposed).unwrap(),
                span(&dispose, d.inline_qos)
            );
        }
    }
    let mut reply = capture("jazzy", "reply");
    let qos = message(&reply, 21).inline_qos;
    reply[qos.start + 32] ^= 1;
    assert_eq!(decode(&reply), Err(Error::Conflict));
    let mut ack = capture("humble", "acknack");
    ack[56..60].copy_from_slice(&257u32.to_le_bytes());
    assert_eq!(decode(&ack), Err(Error::Malformed));
    let mut parts = vec![part(1, 1); 256];
    let mut bytes = encode(h, &parts, &[]).unwrap();
    bytes.extend_from_slice(&[1, 1, 0, 0]);
    assert_eq!(decode(&bytes), Err(Error::Limit));
    parts.push(part(1, 1));
    assert_eq!(encode(h, &parts, &[]), Err(Error::Limit));
    for le in [0, 1] {
        let mut p = part(6, le);
        p.writer = 0x123403;
        p.reader = 0x234504;
        p.count = 0xabcdef;
        p.set.base = 0x1234567887654321;
        p.set.bits = 256;
        p.set.words[7] = 1;
        let msg = encode(h, &[part(9, le | 2), p], &[]).unwrap();
        let parsed = message(&msg, 6);
        assert_eq!(parsed, p);
        assert!(selected(parsed.set, p.set.base + 255));
        assert!(!selected(parsed.set, p.set.base + 254));
    }
}

#[test]
fn bridge_and_shm_events() {
    let bytes = capture("jazzy", "spdp");
    let h = header(&bytes).unwrap();
    let payload = span(&bytes, message(&bytes, 21).payload);
    let mut a = discover(payload).unwrap();
    let mut state = empty_peer();
    let mut slots = vec![empty_endpoint()];
    let q = defaults().qos;
    for loc in &mut a.locators {
        loc.kind = 16;
    }
    let shm = announce(&a, payload).unwrap();
    assert_eq!(
        observe(
            &mut state,
            &mut slots,
            0,
            h,
            0x100c2,
            &shm,
            b"",
            b"",
            q,
            &[]
        )
        .unwrap()
        .change,
        Change::ShmOnly
    );
    assert_eq!(
        observe(
            &mut state,
            &mut slots,
            1,
            h,
            0x100c2,
            payload,
            b"",
            b"",
            q,
            &[]
        )
        .unwrap()
        .change,
        Change::ParticipantSeen
    );
    let name = b"rt/__moq_ros_bridge_origin";
    let marker = [name.as_slice(), b"moq::ros::BridgeOrigin"].concat();
    let mut a = defaults();
    a.version = h.version;
    a.vendor = h.vendor;
    a.endpoint[..12].copy_from_slice(&h.prefix);
    a.endpoint[15] = 3;
    a.topic = Span {
        start: 0,
        end: name.len(),
    };
    a.type_name = Span {
        start: name.len(),
        end: marker.len(),
    };
    let marker = announce(&a, &marker).unwrap();
    assert_eq!(
        observe(
            &mut state,
            &mut slots,
            2,
            h,
            0x3c2,
            &marker,
            b"",
            b"",
            q,
            &[]
        )
        .unwrap()
        .change,
        Change::Bridge
    );
    assert!(state.bridge);
    let subscription = capture("jazzy", "subscription");
    let payload = span(&subscription, message(&subscription, 21).payload);
    assert_eq!(
        observe(
            &mut state,
            &mut slots,
            3,
            h,
            0x4c2,
            payload,
            b"rt/wire_sample",
            b"std_msgs::msg::dds_::String_",
            q,
            &[]
        ),
        Err(Error::Unmatched)
    );
}

#[test]
fn preemptive_ack_and_burst_repair() {
    let (wh, tx, rh, rx, mut qos) = endpoints("jazzy");
    qos.depth = 300;
    let mut w = writer(wh, entity(tx), qos, 1200, 1400, 1).unwrap();
    let mut r = reader(rh, entity(rx), qos, tx).unwrap();
    attach(&mut w, rx).unwrap();
    for n in 1..=300u32 {
        publish(&mut w, &n.to_le_bytes(), NO_ID).unwrap();
    }
    let (ping, timer) = probe(&mut r, 17, 5).unwrap();
    assert_eq!(timer.deadline, 22);
    let mut ack = message(&ping.bytes, 6);
    assert_eq!((ack.flags, ack.set.base, ack.set.bits), (1, 1, 0));
    // Also accept the Fast DDS preemptive base-zero form, including count wrap.
    ack.set.base = 0;
    ack.count = u32::MAX;
    let ping = encode(rh, &[ack], &[]).unwrap();
    assert_eq!(acknowledge(&mut w, rx.guid, message(&ping, 6)), Ok(true));
    assert_eq!(retained(&w), 1200);
    ack.set.bits = 1;
    assert_eq!(encode(rh, &[ack], &[]), Err(Error::Malformed));
    for (base, count) in [(1, 256), (257, 44), (301, 0)] {
        let hb = heartbeat(&mut w, rx.guid, 0, 10, 5).unwrap().0;
        let reply = respond(&mut r, wh, message(&hb.bytes, 7), &[], &[])
            .unwrap()
            .unwrap();
        let request = message(&reply.bytes, 6);
        assert_eq!((request.set.base, request.set.bits), (base, count));
        assert_eq!(acknowledge(&mut w, rx.guid, request), Ok(true));
        for bit in 0..count {
            let udp = repair(&w, rx.guid, request, bit, 1).unwrap();
            let delivered = direct(&mut r, wh, &udp.bytes).unwrap().unwrap();
            assert_eq!(delivered.key, id(tx, base + u64::from(bit)));
            assert_eq!(
                span(&udp.bytes, delivered.payload),
                (base as u32 + bit).to_le_bytes()
            );
        }
    }
    assert_eq!(r.next, 301);
    assert_eq!(retained(&w), 0);
}

#[test]
fn reliable_discovery_handles_unknown_policies_and_repairs_disposal() {
    let (wh, mut tx, rh, mut rx, mut qos) = endpoints("cyclone");
    let removed = tx.guid;
    tx.guid[12..].copy_from_slice(&0x3c2u32.to_be_bytes());
    rx.guid[12..].copy_from_slice(&0x3c7u32.to_be_bytes());
    qos.transient = true;
    tx.qos = qos;
    rx.qos = qos;
    let mut w = writer(wh, entity(tx), qos, 8192, 1400, 1).unwrap();
    let mut r = reader(rh, entity(rx), qos, tx).unwrap();
    attach(&mut w, rx).unwrap();
    let packet = capture("cyclone", "publication");
    let pl = span(&packet, message(&packet, 21).payload);
    let mut a = discover(pl).unwrap();
    a.qos.keep_all = true;
    let keep_all = announce(&a, pl).unwrap();
    assert!(discover(&keep_all).unwrap().qos.keep_all);
    let mut unsupported = keep_all.clone();
    let end = unsupported.len() - 4;
    unsupported.splice(end..end, [0x77, 0x40, 0, 0]);
    assert_eq!(discover(&unsupported), Err(Error::Unsupported));
    for data in [&unsupported, &keep_all] {
        let p = publish(&mut w, data, NO_ID).unwrap();
        let sent = send(&mut w, rx.guid, p.sequence, 1).unwrap();
        let sample = direct(&mut r, wh, &sent.bytes).unwrap().unwrap();
        assert_eq!(span(&sent.bytes, sample.payload), data);
    }
    assert_eq!(r.next, 3);
    assert_eq!(retained(&w), keep_all.len());
    let disposed = dispose(&mut w, removed).unwrap();
    assert_eq!((disposed.sequence, disposed.bytes), (3, 32));
    let lost = send(&mut w, rx.guid, 3, 1).unwrap();
    let hb = heartbeat(&mut w, rx.guid, 0, 1, 4).unwrap().0;
    let reply = respond(&mut r, wh, message(&hb.bytes, 7), &[], &[])
        .unwrap()
        .unwrap();
    let request = message(&reply.bytes, 6);
    assert!(acknowledge(&mut w, rx.guid, request).unwrap());
    let repaired = repair(&w, rx.guid, request, 0, 1).unwrap();
    assert_eq!(lost.bytes, repaired.bytes);
    let p = message(&repaired.bytes, 21);
    assert_eq!(p.flags, 3);
    let delivered = direct(&mut r, wh, &repaired.bytes).unwrap().unwrap();
    assert_eq!(delivered.disposed, removed);
    assert_eq!(span(&repaired.bytes, delivered.payload), b"");
    assert_eq!(publish(&mut w, pl, NO_ID).unwrap().sequence, 4);
}

#[test]
fn pressure_prefers_progress_and_isolates_writers() {
    let mut arena = [0; 51];
    let mut slots = vec![vacant(); 3];
    let f = Fragments {
        sample: 16,
        size: 4,
        first: 1,
        count: 1,
    };
    for reliable in [false, true] {
        slots.fill(vacant());
        let push = |slots: &mut Vec<Assembly>, arena: &mut [u8], time, guid, sequence, frags| {
            inject(
                arena,
                slots,
                time,
                10,
                reliable,
                Identity {
                    guid: [guid; 16],
                    sequence,
                },
                frags,
                b"abcd",
            )
        };
        for (guid, sn) in [(1, 4), (2, 3), (1, 6)] {
            push(&mut slots, &mut arena, 0, guid, sn, f).unwrap();
        }
        let sn = if reliable { 2 } else { 8 };
        let a = push(&mut slots, &mut arena, 4, 1, sn, f).unwrap();
        assert_eq!(a.region.start, if reliable { 34 } else { 0 });
        assert_eq!(slots[1].key.guid, [2; 16]);
        assert_eq!(accounted(&slots, arena.len()), Ok(51));
        assert_eq!(
            push(&mut slots, &mut arena, 5, 1, sn, f).unwrap().deadline,
            14
        );
        assert_eq!(
            push(
                &mut slots,
                &mut arena,
                9,
                1,
                sn,
                Fragments { first: 2, ..f }
            )
            .unwrap()
            .deadline,
            19
        );
        assert_eq!(expire(&mut slots, 14), 1);
        assert_eq!(slots[0].key.sequence, sn);
        assert_eq!(expire(&mut slots, 19), 0);
        for n in 3..=5 {
            push(&mut slots, &mut arena, 20, 1, n, f).unwrap();
        }
        let large = Fragments { sample: 32, ..f };
        push(&mut slots, &mut arena, 21, 1, sn, large).unwrap();
        assert_eq!(accounted(&slots, arena.len()), Ok(50));
        let old = slots.clone();
        assert_eq!(
            push(
                &mut slots,
                &mut arena,
                22,
                1,
                if reliable { 1 } else { 9 },
                Fragments { sample: 51, ..f }
            ),
            Err(Error::Limit)
        );
        assert_eq!(old, slots);
    }
}

#[test]
fn rustdds_version_and_ros_qos() {
    let packet = capture("rustdds", "spdp");
    let h = header(&packet).unwrap();
    assert_eq!((h.version, h.vendor), (0x204, 0x112));
    let parts = decode(&packet).unwrap();
    assert_eq!(encode(h, &parts, &packet).unwrap(), packet);
    let pl = span(&packet, parts[0].payload);
    assert_eq!(discover(pl).unwrap().version, 0x203);
    let q = defaults().qos;
    let mut peer = empty_peer();
    let mut slots = vec![empty_endpoint()];
    let e = observe(&mut peer, &mut slots, 10, h, 0x100c2, pl, b"", b"", q, &[]).unwrap();
    assert_eq!(e.change, Change::ParticipantSeen);
    assert_eq!(
        (peer.meta.port, peer.user.port, peer.deadline),
        (17910, 17911, 50010)
    );

    let raw = capture("jazzy", "publication");
    let data = span(&raw, message(&raw, 21).payload);
    let mut a = discover(data).unwrap();
    assert_eq!(
        (a.qos.deadline, a.qos.liveliness, a.qos.lease),
        (i64::MAX as u64, 0, i64::MAX as u64)
    );
    for qos in [
        Qos {
            deadline: 1 << 32,
            ..q
        },
        Qos { liveliness: 1, ..q },
        Qos {
            lease: 1 << 31,
            ..q
        },
    ] {
        a.qos = qos;
        let other = discover(&announce(&a, data).unwrap()).unwrap().qos;
        assert_eq!(other, qos);
        assert!(compatible(other, q));
        assert!(!compatible(q, other));
    }
    let mut ad = announce(&a, data).unwrap();
    let pid = |data: &[u8], pattern: &[u8]| {
        data.windows(pattern.len())
            .position(|x| x == pattern)
            .unwrap()
    };
    let at = pid(&ad, &[0x1a, 0, 12, 0]);
    ad.drain(at..at + 16);
    assert!(discover(&ad).unwrap().qos.reliable);
    let at = pid(&ad, &[0x1d, 0, 4, 0]);
    ad[at + 4] = 3;
    let persistent = discover(&ad).unwrap();
    assert!(!compatible(persistent.qos, q));
}

#[test]
fn route_selection_and_endpoint_overrides() {
    let raw = capture("jazzy", "writer-spdp");
    let h = header(&raw).unwrap();
    let pl = span(&raw, message(&raw, 21).payload);
    let mut a = discover(pl).unwrap();
    let user = *a.locators.iter().find(|l| l.id == 0x31).unwrap();
    let routes = [Subnet {
        kind: 1,
        address: user.address,
        prefix: 24,
    }];
    let mut other = user;
    other.address[12] = 172;
    a.locators.insert(0, other);
    a.locators.extend([other; 18]);
    let adv = announce(&a, pl).unwrap();
    assert_eq!(discover(&adv).unwrap().locators.len(), 21);
    let mut state = empty_peer();
    let mut slots = vec![empty_endpoint()];
    let q = defaults().qos;
    let ingest = |state: &mut Participant, slots: &mut Vec<Endpoint>, writer, pl: &[u8]| {
        observe(
            state,
            slots,
            0,
            h,
            writer,
            pl,
            b"rt/wire_sample",
            b"std_msgs::msg::dds_::String_",
            q,
            &routes,
        )
        .unwrap()
    };
    let e = ingest(&mut state, &mut slots, 0x100c2, &adv);
    assert_eq!(e.participant.user, user);
    let raw = capture("jazzy", "publication");
    let bytes = span(&raw, message(&raw, 21).payload);
    let mut ad = discover(bytes).unwrap();
    for kind in [16, 19] {
        ad.locators = vec![Locator {
            id: 0x2f,
            kind,
            ..user
        }];
        let shm = announce(&ad, bytes).unwrap();
        let e = ingest(&mut state, &mut slots, 0x3c2, &shm);
        assert_eq!(e.change, Change::ShmOnly);
        assert!(!e.endpoint.matched);
        a.locators = vec![Locator { kind, ..user }];
        let spdp = announce(&a, pl).unwrap();
        assert_eq!(
            ingest(&mut state, &mut slots, 0x100c2, &spdp).change,
            Change::ShmOnly
        );
        let endpoint = Locator { id: 0x2f, ..user };
        ad.locators = vec![
            Locator { id: 0x2f, ..other },
            endpoint,
            Locator {
                id: 0x2f,
                kind: 2,
                ..other
            },
        ];
        let udp = announce(&ad, bytes).unwrap();
        let e = ingest(&mut state, &mut slots, 0x3c2, &udp);
        assert_eq!(e.change, Change::WriterMatched);
        assert_eq!(e.endpoint.to, endpoint);
        ingest(&mut state, &mut slots, 0x100c2, &adv);
    }
}

#[test]
fn delayed_duplicate_cannot_evict_the_next_sequence() {
    let (wh, tx, rh, rx, qos) = endpoints("jazzy");
    let mut w = writer(wh, entity(tx), qos, 8, 4, 1).unwrap();
    let mut r = reader(rh, entity(rx), qos, tx).unwrap();
    attach(&mut w, rx).unwrap();
    let mut arena = [0u8; 9];
    let mut slots = vec![vacant()];
    let mut delayed = Vec::new();
    for (sn, body) in [(1, b"abcdefgh"), (2, b"ijklmnop")] {
        publish(&mut w, body, NO_ID).unwrap();
        for number in 1..=2 {
            let raw = send(&mut w, rx.guid, sn, number).unwrap().bytes;
            let part = message(&raw, 22);
            let delivery = receive(&mut r, wh, part, &raw, &mut arena, &mut slots, sn, 10).unwrap();
            if number == 1 {
                assert_eq!(delivery, None);
                let a = slots[0];
                if sn == 1 {
                    delayed = raw;
                } else {
                    let old = arena;
                    assert_eq!(
                        reassemble(
                            &mut arena,
                            &mut slots,
                            sn,
                            10,
                            &r,
                            wh,
                            message(&delayed, 22),
                            &delayed
                        ),
                        Err(Error::Unmatched)
                    );
                    assert_eq!(slots, [a]);
                    assert_eq!(arena, old);
                }
            } else {
                let delivery = delivery.unwrap();
                assert_eq!(span(&arena, delivery.payload), body);
                assert_eq!(r.next, sn + 1);
            }
        }
    }

    // A GAP can advance past an unfinished sample while its reservation is live.
    publish(&mut w, b"12345678", NO_ID).unwrap();
    let bytes = send(&mut w, rx.guid, 3, 1).unwrap().bytes;
    reassemble(
        &mut arena,
        &mut slots,
        3,
        10,
        &r,
        wh,
        message(&bytes, 22),
        &bytes,
    )
    .unwrap();
    publish(&mut w, b"ABCDEFGH", NO_ID).unwrap();
    let gap = send(&mut w, rx.guid, 3, 1).unwrap();
    respond(&mut r, wh, message(&gap.bytes, 8), &slots, &arena).unwrap();
    assert_eq!(r.next, 4);
    let bytes = send(&mut w, rx.guid, 4, 1).unwrap().bytes;
    let current = reassemble(
        &mut arena,
        &mut slots,
        4,
        10,
        &r,
        wh,
        message(&bytes, 22),
        &bytes,
    )
    .unwrap();
    assert_eq!(current.key, id(tx, 4));
    assert_eq!(&arena[..4], b"ABCD");
}

#[test]
fn reordered_data_survives_writer_eviction_and_gap() {
    for via_gap in [false, true] {
        let (wh, tx, rh, rx, mut qos) = endpoints("jazzy");
        qos.depth = 2;
        let mut w = writer(wh, entity(tx), qos, 8, 1400, 1).unwrap();
        attach(&mut w, rx).unwrap();
        let mut r = reader(rh, entity(rx), qos, tx).unwrap();
        let mut arena = [0; 5];
        let mut slots = vec![vacant()];
        publish(&mut w, b"aaaa", NO_ID).unwrap();
        publish(&mut w, b"bbbb", id(rx, 17)).unwrap();
        let first = send(&mut w, rx.guid, 1, 1).unwrap().bytes;
        let second = send(&mut w, rx.guid, 2, 1).unwrap().bytes;
        let p = message(&second, 21);
        assert_eq!(
            receive(&mut r, wh, p, &second, &mut arena[..4], &mut slots, 1, 10),
            Err(Error::Limit)
        );
        for now in 1..=2 {
            assert_eq!(
                receive(&mut r, wh, p, &second, &mut arena, &mut slots, now, 10),
                Ok(None)
            );
            assert_eq!(accounted(&slots, 5), Ok(5));
            assert_eq!(slots[0].deadline, 11);
        }
        let hb = heartbeat(&mut w, rx.guid, 0, 0, 1).unwrap().0;
        let reply = respond(&mut r, wh, message(&hb.bytes, 7), &slots, &arena)
            .unwrap()
            .unwrap();
        assert_eq!(message(&reply.bytes, 6).set.words[0], 0x80000000);
        for value in [b"cccc", b"dddd"] {
            publish(&mut w, value, NO_ID).unwrap();
        }
        if via_gap {
            let gap = send(&mut w, rx.guid, 1, 1).unwrap();
            assert_eq!(
                respond(&mut r, wh, message(&gap.bytes, 8), &slots, &arena),
                Ok(None)
            );
        } else {
            assert_eq!(direct(&mut r, wh, &first).unwrap().unwrap().key, id(tx, 1));
        }
        let d = drain(&mut r, &mut slots, &arena).unwrap().unwrap();
        assert_eq!((d.key, d.related), (id(tx, 2), id(rx, 17)));
        assert_eq!(span(&arena, d.payload), b"bbbb");
        assert_eq!(drain(&mut r, &mut slots, &arena), Ok(None));
        assert_eq!(direct(&mut r, wh, &second), Ok(None));
    }
}

#[test]
fn fastdds_heartbeat_repairs_only_missing_fragments() {
    for peer in ["jazzy", "humble"] {
        let (wh, tx, rh, rx, qos) = endpoints(peer);
        let mut w = writer(wh, entity(tx), qos, 8, 4, 1).unwrap();
        attach(&mut w, rx).unwrap();
        let mut r = reader(rh, entity(rx), qos, tx).unwrap();
        direct(&mut r, wh, &capture(peer, "data")).unwrap().unwrap();
        let mut slots = vec![vacant()];
        let mut arena = vec![0; 70010];
        let bytes = capture(peer, "frag2");
        let part = message(&bytes, 22);
        reassemble(&mut arena, &mut slots, 1, 10, &r, wh, part, &bytes).unwrap();
        publish(&mut w, b"abcd", NO_ID).unwrap();
        publish(&mut w, b"efgh", NO_ID).unwrap();
        let hb = heartbeat(&mut w, rx.guid, 0, 0, 1).unwrap().0;
        let reply = respond(&mut r, wh, message(&hb.bytes, 7), &slots, &arena)
            .unwrap()
            .unwrap();
        let ack = message(&reply.bytes, 6);
        assert_eq!((ack.set.base, selected(ack.set, 2)), (2, false));
        let nack = message(&reply.bytes, 18);
        assert_eq!(
            (nack.first, nack.set.base, nack.set.bits, nack.set.words[0]),
            (2, 1, 2, 0x80000000)
        );
    }
}

#[test]
fn local_reader_guid_isolates_assembly_eviction_and_cursor_cleanup() {
    let (wh, tx, rh, rx, qos) = endpoints("jazzy");
    let mut w = writer(wh, entity(tx), qos, 24, 4, 1).unwrap();
    attach(&mut w, rx).unwrap();
    publish(&mut w, b"abcdefgh", NO_ID).unwrap();
    publish(&mut w, b"ijklmnop", NO_ID).unwrap();
    publish(&mut w, b"qrstuvwx", NO_ID).unwrap();
    let a = reader(rh, entity(rx), qos, tx).unwrap();
    let mut b = a;
    b.header.prefix[0] ^= 1;
    let mut slots = vec![vacant()];
    let mut arena = [0; 9];
    let mut push = |r: &Reader, sn, num| {
        let raw = send(&mut w, rx.guid, sn, num).unwrap().bytes;
        let mut p = message(&raw, 22);
        p.destination = [0; 12];
        reassemble(&mut arena, &mut slots, 1, 10, r, wh, p, &raw)
    };
    let original = push(&a, 2, 1).unwrap();
    assert_eq!(push(&b, 2, 2), Err(Error::Limit));
    assert_eq!(push(&b, 1, 1), Err(Error::Limit));
    b.next = 3;
    assert_eq!(push(&b, 3, 1), Err(Error::Limit));
    assert_eq!(push(&a, 2, 1), Ok(original));
    assert_eq!(slots, [original]);
}

#[test]
fn best_effort_retains_an_image_through_every_initial_send() {
    let (wh, tx, _, mut rx, qos) = endpoints("humble");
    let reliable = rx;
    rx.guid[14] ^= 1;
    rx.qos.reliable = false;
    let mut w = writer(wh, entity(tx), qos, 12, 4, 2).unwrap();
    attach(&mut w, rx).unwrap();
    attach(&mut w, reliable).unwrap();
    publish(&mut w, b"abcdefgh", NO_ID).unwrap();
    let first = send(&mut w, rx.guid, 1, 1).unwrap();
    assert_eq!(
        span(&first.bytes, message(&first.bytes, 22).payload),
        b"abcd"
    );
    let mut ack = part(6, 3);
    ack.reader = entity(reliable);
    ack.writer = entity(tx);
    ack.set.base = 2;
    assert!(acknowledge(&mut w, reliable.guid, ack).unwrap());
    assert!(wait_for_acknowledgments(&w, 1));
    assert_eq!(retained(&w), 8);
    assert!(detach(&mut w, reliable.guid));
    assert_eq!(publish(&mut w, b"ijkl", NO_ID).unwrap().bytes, 12);
    assert_eq!(publish(&mut w, b"mnop", NO_ID), Err(Error::Limit));
    let last = send(&mut w, rx.guid, 1, 2).unwrap();
    assert_eq!(span(&last.bytes, message(&last.bytes, 22).payload), b"efgh");
    assert_eq!(retained(&w), 4);
    assert_eq!(publish(&mut w, b"mnop", NO_ID).unwrap().sequence, 3);
    send(&mut w, rx.guid, 2, 1).unwrap();
    send(&mut w, rx.guid, 3, 1).unwrap();
    assert_eq!(retained(&w), 0);
}

fn advertisement(kind: &str) -> Vec<u8> {
    let packet = capture("jazzy", kind);
    span(&packet, message(&packet, 21).payload).to_vec()
}

fn observe_jazzy(
    peer: &mut Participant,
    slots: &mut Vec<Endpoint>,
    now: u64,
    writer: u32,
    bytes: &[u8],
) -> Result<DiscoveryEvent, Error> {
    let h = header(&capture("jazzy", "writer-spdp")).unwrap();
    observe(
        peer,
        slots,
        now,
        h,
        writer,
        bytes,
        b"rt/wire_sample",
        b"std_msgs::msg::dds_::String_",
        defaults().qos,
        &[],
    )
}

#[test]
fn participant_routes_refresh_only_inherited_endpoints() {
    let spdp = advertisement("writer-spdp");
    let sedp = advertisement("publication");
    let mut peer = empty_peer();
    let mut slots = vec![empty_endpoint(); 2];
    observe_jazzy(&mut peer, &mut slots, 1, 0x100c2, &spdp).unwrap();
    let user = peer.user;
    let mut a = discover(&sedp).unwrap();
    a.locators.clear();
    let inherited = announce(&a, &sedp).unwrap();
    assert_eq!(
        observe_jazzy(&mut peer, &mut slots, 2, 0x3c2, &inherited)
            .unwrap()
            .change,
        Change::WriterMatched
    );
    a.endpoint[14] ^= 1;
    a.locators.push(Locator { id: 0x2f, ..user });
    let fixed = observe_jazzy(
        &mut peer,
        &mut slots,
        2,
        0x3c2,
        &announce(&a, &sedp).unwrap(),
    )
    .unwrap()
    .endpoint;
    let mut p = discover(&spdp).unwrap();
    for kind in [16, 1] {
        p.locators = vec![Locator {
            kind,
            port: user.port + 1,
            ..user
        }];
        observe_jazzy(
            &mut peer,
            &mut slots,
            3,
            0x100c2,
            &announce(&p, &spdp).unwrap(),
        )
        .unwrap();
        let inherited = slots.iter().find(|s| s.guid != fixed.guid).unwrap();
        assert_eq!(inherited.to, peer.user);
        assert_eq!(inherited.matched, kind == 1);
        assert_eq!(slots.iter().find(|s| s.guid == fixed.guid), Some(&fixed));
    }
}

#[test]
fn expiration_is_observable_before_renewal_or_endpoint_update() {
    for (writer, kind) in [(0x100c2, "writer-spdp"), (0x3c2, "publication")] {
        let mut peer = empty_peer();
        let mut slots = vec![empty_endpoint()];
        observe_jazzy(
            &mut peer,
            &mut slots,
            1,
            0x100c2,
            &advertisement("writer-spdp"),
        )
        .unwrap();
        observe_jazzy(
            &mut peer,
            &mut slots,
            2,
            0x3c2,
            &advertisement("publication"),
        )
        .unwrap();
        assert!(slots[0].matched);
        let old = peer;
        let bytes = advertisement(kind);
        let e = observe_jazzy(&mut peer, &mut slots, old.deadline, writer, &bytes).unwrap();
        assert_eq!((e.change, e.participant), (Change::Expired, old));
        assert_eq!((peer, slots[0]), (empty_peer(), empty_endpoint()));
        let replay = observe_jazzy(&mut peer, &mut slots, old.deadline, writer, &bytes);
        if writer == 0x100c2 {
            assert_eq!(replay.unwrap().change, Change::ParticipantSeen);
        } else {
            assert_eq!(replay, Err(Error::Unmatched));
        }
    }
}

#[test]
fn partition_and_ownership_match_the_default_ros_domain() {
    let sedp = advertisement("publication");
    let sedp = announce(&discover(&sedp).unwrap(), &sedp).unwrap();
    let add = |pid: u16, v: &[u8]| {
        let mut bytes = sedp.clone();
        // Insert before durability so a later compatible policy cannot undo a mismatch.
        let field = [&pid.to_le_bytes()[..], &(v.len() as u16).to_le_bytes(), v].concat();
        bytes.splice(4..4, field);
        bytes
    };
    let mut peer = empty_peer();
    let mut slots = vec![empty_endpoint()];
    observe_jazzy(
        &mut peer,
        &mut slots,
        1,
        0x100c2,
        &advertisement("writer-spdp"),
    )
    .unwrap();
    let mut check = |bytes: Vec<u8>, matched| {
        let q = discover(&bytes).unwrap().qos;
        assert_eq!(compatible(q, defaults().qos), matched);
        assert_eq!(
            compatible(
                Qos {
                    reliable: true,
                    ..defaults().qos
                },
                q
            ),
            matched
        );
        let e = observe_jazzy(&mut peer, &mut slots, 2, 0x3c2, &bytes).unwrap();
        assert_eq!(e.endpoint.matched, matched);
        assert_eq!(slots[0].matched, matched);
    };
    check(add(0x1f, &0u32.to_le_bytes()), true);
    check(add(0x1f, &1u32.to_le_bytes()), false);
    let partition = |names: &[&str]| {
        let mut v = (names.len() as u32).to_le_bytes().to_vec();
        for name in names {
            v.extend_from_slice(&(name.len() as u32 + 1).to_le_bytes());
            v.extend_from_slice(name.as_bytes());
            v.push(0);
            v.resize(v.len().next_multiple_of(4), 0);
        }
        v
    };
    for (names, matched) in [
        (vec![], true),
        (vec!["robot"], false),
        (vec!["robot", ""], true),
        (vec!["*"], true),
        (vec!["?", "*a*"], false),
        (vec!["a", "**"], true),
        (vec!["\\*"], false),
    ] {
        check(add(0x29, &partition(&names)), matched);
    }
    let mut bad = partition(&["*", "a"]);
    bad[17] = b'x';
    assert_eq!(discover(&add(0x29, &bad)), Err(Error::Malformed));
    assert_eq!(
        discover(&add(0x29, &u32::MAX.to_le_bytes())),
        Err(Error::Malformed)
    );
    assert_eq!(discover(&add(0x1f, &[])), Err(Error::Malformed));
}

fn sedp_writer(cap: usize, instances: u32) -> (Writer, Endpoint, Vec<u8>) {
    let (wh, _, _, mut rx, mut q) = endpoints("jazzy");
    q.transient = true;
    q.depth = 1;
    q.max_per_instance = 1;
    q.max_instances = instances;
    rx.guid[12..].copy_from_slice(&0x3c7u32.to_be_bytes());
    rx.qos = q;
    let w = writer(wh, 0x3c2, q, cap, 1400, 2).unwrap();
    let pl = advertisement("publication");
    (w, rx, announce(&discover(&pl).unwrap(), &pl).unwrap())
}

fn marker(data: &[u8]) -> Vec<u8> {
    let mut a = discover(data).unwrap();
    a.endpoint[14] ^= 0x80;
    let topic = b"rt/__moq_ros_bridge_origin";
    let backing = [topic.as_slice(), b"moq::ros::BridgeOrigin"].concat();
    a.topic = Span {
        start: 0,
        end: topic.len(),
    };
    a.type_name = Span {
        start: topic.len(),
        end: backing.len(),
    };
    a.user_data = Span { start: 0, end: 0 };
    announce(&a, &backing).unwrap()
}

#[test]
fn seeded_sedp_churn_preserves_live_instances_for_late_join_and_repair() {
    use std::collections::BTreeMap;
    for mut seed in 1..=32 {
        let (mut w, rx, pl) = sedp_writer(8192, 6);
        let marker = marker(&pl);
        publish(&mut w, &marker, NO_ID).unwrap();
        let mut live = BTreeMap::from([(discover(&marker).unwrap().endpoint, (1, marker.clone()))]);
        let mut a = discover(&pl).unwrap();
        for sn in 2..=40 {
            a.endpoint[14] = (random(&mut seed) % 5) as u8;
            if live.contains_key(&a.endpoint) && random(&mut seed) % 3 == 0 {
                let removed = dispose(&mut w, a.endpoint).unwrap();
                assert_eq!((removed.sequence, removed.retained), (sn, false));
                live.remove(&a.endpoint);
            } else {
                a.qos.depth = sn as u32;
                let data = announce(&a, &pl).unwrap();
                assert_eq!(publish(&mut w, &data, NO_ID).unwrap().sequence, sn);
                live.insert(a.endpoint, (sn, data));
            }
            assert_eq!(
                retained(&w),
                live.values().map(|(_, v)| v.len()).sum::<usize>()
            );
        }
        assert_eq!(attach(&mut w, rx), Ok(1));
        let hb = heartbeat(&mut w, rx.guid, 0, 1, 1).unwrap().0;
        let hb = message(&hb.bytes, 7);
        assert_eq!((hb.first, hb.last), (1, 40));
        let mut ack = part(6, 1);
        ack.writer = 0x3c2;
        ack.reader = entity(rx);
        ack.set.base = 1;
        ack.set.bits = 40;
        ack.set.words[..2].copy_from_slice(&[u32::MAX, 0xff000000]);
        assert!(acknowledge(&mut w, rx.guid, ack).unwrap());
        let mut state = empty_peer();
        let mut slots = vec![empty_endpoint()];
        observe_jazzy(
            &mut state,
            &mut slots,
            0,
            0x100c2,
            &advertisement("writer-spdp"),
        )
        .unwrap();
        let mut sn = 1;
        while sn <= 40 {
            let bytes = repair(&w, rx.guid, ack, (sn - 1) as u32, 1).unwrap().bytes;
            if let Some((_, data)) = live.values().find(|(seq, _)| *seq == sn) {
                let p = message(&bytes, 21);
                assert_eq!(p.first, sn);
                assert_eq!(span(&bytes, p.payload), data);
                if sn == 1 {
                    assert_eq!(
                        observe_jazzy(&mut state, &mut slots, 1, 0x3c2, data)
                            .unwrap()
                            .change,
                        Change::Bridge
                    );
                }
                sn += 1;
            } else {
                let gap = message(&bytes, 8);
                let next = live
                    .values()
                    .map(|(seq, _)| *seq)
                    .filter(|seq| *seq > sn)
                    .min()
                    .unwrap_or(41);
                assert_eq!((gap.first, gap.set.base), (sn, next));
                sn = next;
            }
        }
        assert!(state.bridge);
    }
}

#[test]
fn sedp_capacity_rejects_new_keys_and_preserves_unacked_disposals() {
    let (_, _, pl) = sedp_writer(8192, 2);
    for (cap, instances) in [(8192, 2), (pl.len() + marker(&pl).len(), 3)] {
        let (mut w, rx, pl) = sedp_writer(cap, instances);
        let marker = marker(&pl);
        let mut a = discover(&pl).unwrap();
        let removed = a.endpoint;
        a.endpoint[14] ^= 1;
        let third = announce(&a, &pl).unwrap();
        attach(&mut w, rx).unwrap();
        publish(&mut w, &marker, NO_ID).unwrap();
        publish(&mut w, &pl, NO_ID).unwrap();
        assert_eq!(publish(&mut w, &third, NO_ID), Err(Error::Limit));
        assert_eq!(dispose(&mut w, removed).unwrap().sequence, 3);
        assert_eq!(publish(&mut w, &third, NO_ID), Err(Error::Limit));
        let tombstone = send(&mut w, rx.guid, 3, 1).unwrap().bytes;
        assert_eq!(message(&tombstone, 21).disposed, removed);
        let mut ack = part(6, 3);
        ack.writer = 0x3c2;
        ack.reader = entity(rx);
        ack.set.base = 4;
        assert!(acknowledge(&mut w, rx.guid, ack).unwrap());
        assert_eq!(retained(&w), marker.len());
        assert_eq!(publish(&mut w, &third, NO_ID).unwrap().sequence, 4);
        let old = send(&mut w, rx.guid, 1, 1).unwrap().bytes;
        assert_eq!(span(&old, message(&old, 21).payload), marker);
        assert_eq!(
            message(&send(&mut w, rx.guid, 2, 1).unwrap().bytes, 8)
                .set
                .base,
            4
        );
    }
}

fn fail_stateful<T>(n: usize, operation: impl FnOnce() -> Result<T, Error>) -> Option<T> {
    LEFT.set(n);
    let result = operation();
    LEFT.set(usize::MAX);
    match result {
        Ok(value) => Some(value),
        Err(e) => {
            assert_eq!(e, Error::OutOfMemory);
            None
        }
    }
}

#[test]
fn writer_allocation_failures_preserve_history_and_progress() {
    let (wh, tx, _, mut rx, q) = endpoints("humble");
    rx.qos.reliable = false;
    let mut w = writer(wh, entity(tx), q, 8, 4, 1).unwrap();
    for n in 0.. {
        if let Some(first) = fail_stateful(n, || attach(&mut w, rx)) {
            assert_eq!(first, 1);
            break;
        }
        assert!(!detach(&mut w, rx.guid));
    }
    for n in 0.. {
        if let Some(p) = fail_stateful(n, || publish(&mut w, b"abcdefgh", id(rx, 1))) {
            assert_eq!(p.sequence, 1);
            break;
        }
        assert_eq!(retained(&w), 0);
        assert!(!wait_for_acknowledgments(&w, 1));
    }
    for number in 1..=2 {
        for n in 0.. {
            if let Some(udp) = fail_stateful(n, || send(&mut w, rx.guid, 1, number)) {
                let p = message(&udp.bytes, 22);
                assert_eq!((p.fragments.first, p.related), (number, id(rx, 1)));
                break;
            }
            assert_eq!(retained(&w), 8);
        }
    }
    assert_eq!(retained(&w), 0);

    let (mut w, rx, pl) = sedp_writer(8192, 2);
    let removed = discover(&pl).unwrap().endpoint;
    attach(&mut w, rx).unwrap();
    publish(&mut w, &pl, NO_ID).unwrap();
    let previous = send(&mut w, rx.guid, 1, 1).unwrap();
    for n in 0.. {
        if let Some((udp, _)) = fail_stateful(n, || heartbeat(&mut w, rx.guid, 0, 0, 5)) {
            assert_eq!(message(&udp.bytes, 7).count, 1);
            break;
        }
        assert_eq!(retained(&w), pl.len());
    }
    for n in 0.. {
        if let Some(p) = fail_stateful(n, || dispose(&mut w, removed)) {
            assert_eq!((p.sequence, p.bytes), (2, 32));
            break;
        }
        assert_eq!(retained(&w), pl.len());
        assert_eq!(send(&mut w, rx.guid, 1, 1).unwrap(), previous);
        assert_eq!(send(&mut w, rx.guid, 2, 1), Err(Error::Malformed));
    }
}

#[test]
fn drain_crosses_only_confirmed_holes_between_buffered_changes() {
    for gap in [false, true] {
        let (wh, tx, rh, rx, qos) = endpoints("cyclone");
        let mut w = writer(wh, entity(tx), qos, 4, 1400, 1).unwrap();
        attach(&mut w, rx).unwrap();
        let mut r = reader(rh, entity(rx), qos, tx).unwrap();
        let mut arena = [0; 10];
        let mut slots = vec![vacant(); 2];
        for sn in 1..=6 {
            publish(&mut w, &[sn; 4], NO_ID).unwrap();
            if sn == 2 || sn == 4 {
                let raw = send(&mut w, rx.guid, sn.into(), 1).unwrap().bytes;
                assert_eq!(
                    receive(
                        &mut r,
                        wh,
                        message(&raw, 21),
                        &raw,
                        &mut arena,
                        &mut slots,
                        0,
                        10
                    ),
                    Ok(None)
                );
            }
        }
        let control = if gap {
            message(&send(&mut w, rx.guid, 1, 1).unwrap().bytes, 8)
        } else {
            message(&heartbeat(&mut w, rx.guid, 0, 0, 1).unwrap().0.bytes, 7)
        };
        respond(&mut r, wh, control, &slots, &arena).unwrap();
        for sn in [2, 4] {
            assert_eq!(r.next, sn);
            let d = drain(&mut r, &mut slots, &arena).unwrap().unwrap();
            assert_eq!(d.key, id(tx, sn));
            assert_eq!(span(&arena, d.payload), [sn as u8; 4]);
        }
        assert_eq!(drain(&mut r, &mut slots, &arena), Ok(None));
        assert_eq!(r.next, 6);
        assert_eq!(accounted(&slots, 10), Ok(0));
    }
}
