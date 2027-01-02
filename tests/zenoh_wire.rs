mod fail_alloc;
use zenoh_wire::*;

const STREAMS: [&[u8]; 6] = [
    include_bytes!("fixtures/zenoh/rust-tx.bin"),
    include_bytes!("fixtures/zenoh/rust-rx.bin"),
    include_bytes!("fixtures/zenoh/ros-tx.bin"),
    include_bytes!("fixtures/zenoh/ros-rx.bin"),
    include_bytes!("fixtures/zenoh/edges-tx.bin"),
    include_bytes!("fixtures/zenoh/edges-rx.bin"),
];

fn batches(mut stream: &[u8]) -> impl Iterator<Item = &[u8]> {
    std::iter::from_fn(move || {
        if stream.is_empty() {
            return None;
        }
        let n = u16::from_le_bytes(stream[..2].try_into().unwrap()) as usize;
        let (b, tail) = stream.split_at(n + 2);
        stream = tail;
        Some(b)
    })
}

#[test]
fn captured_batches_are_byte_exact() {
    for (stream, bytes) in STREAMS.iter().enumerate() {
        let mut counts = std::collections::HashMap::new();
        let mut lanes = [Lane {
            next: 0,
            buffered: 0,
        }; 16];
        for (i, b) in batches(bytes).enumerate() {
            let batch =
                decode_batch(b).unwrap_or_else(|e| panic!("stream {stream}, batch {i}: {e:?}"));
            let h = batch.header;
            let view = |s: Span| &b[s.start..s.end];
            let body = view(batch.body);
            assert_eq!(
                encode_batch(h, view(batch.zid), view(batch.cookie), body).unwrap(),
                b
            );
            for end in 0..b.len() {
                assert!(decode_batch(&b[..end]).is_err());
            }
            if i == 0 {
                assert_eq!(
                    h.kind,
                    if stream % 2 == 0 {
                        Kind::InitSyn
                    } else {
                        Kind::InitAck
                    }
                );
            }
            if i == 1 {
                assert_eq!(
                    h.kind,
                    if stream % 2 == 0 {
                        Kind::OpenSyn
                    } else {
                        Kind::OpenAck
                    }
                );
                for lane in &mut lanes {
                    lane.next = h.sn;
                }
            }
            if h.kind != Kind::Frame && h.kind != Kind::Fragment {
                continue;
            }
            let lane = &mut lanes[usize::from(h.priority) * 2 + usize::from(h.reliable)];
            *lane = receive(
                *lane,
                h.sn,
                h.kind == Kind::Fragment,
                h.first,
                h.more,
                body.len(),
            )
            .unwrap();
            if h.kind == Kind::Fragment {
                continue;
            }
            let mut at = batch.body.start;
            while at < b.len() {
                let m = decode_message(b, at).unwrap_or_else(|e| {
                    panic!(
                        "stream {stream}, batch {i} at {at}: {e:?} {:02x?}",
                        &b[at..b.len().min(at + 30)]
                    )
                });
                let wire = &b[at..m.end];
                let rebuilt = encode_message(
                    m.fields,
                    view(m.key),
                    view(m.parameters),
                    view(m.payload),
                    view(m.attachment),
                    view(m.timestamp),
                    view(m.source),
                    view(m.responder),
                )
                .unwrap();
                assert_eq!(rebuilt, wire);
                *counts.entry(m.fields.op).or_insert(0usize) += 1;
                for end in 0..wire.len() {
                    assert!(decode_message(&wire[..end], 0).is_err());
                }
                if stream == 1 && i == 4 {
                    assert_eq!(m.fields.op, Op::Put);
                    assert_eq!(m.fields.scope, 23);
                    assert_eq!(view(m.payload), b"\0\x01\0\0\x06\0\0\0hello\0");
                    assert_eq!(view(m.attachment).len(), 33);
                    assert_eq!(view(m.attachment)[16], 16);
                }
                if stream == 0 && i == 7 {
                    assert_eq!(
                        (
                            m.fields.op,
                            m.fields.id,
                            m.fields.scope,
                            m.fields.target,
                            m.fields.consolidation
                        ),
                        (Op::Query, 1, 24, 1, 1)
                    );
                    assert_eq!(view(m.key), b"/@adv/**");
                    assert_eq!(view(m.parameters), b"_max=1;_anyke");
                }
                if stream == 1 && i == 7 {
                    assert_eq!(m.fields.op, Op::Reply);
                    assert_eq!(view(m.payload), b"\0\x01\0\0*\0\0\0\0\0\0\0");
                }
                at = m.end;
            }
        }
        let count = |op| counts.get(&op).copied().unwrap_or_default();
        assert_eq!(
            [
                count(Op::Query),
                count(Op::Reply),
                count(Op::Put),
                count(Op::Token),
                count(Op::Delete),
                count(Op::ReplyErr)
            ],
            [
                [2, 0, 0, 2, 0, 0],
                [0, 3, 1, 21, 0, 0],
                [11, 0, 0, 23, 0, 0],
                [0, 12, 12, 64, 0, 0],
                [1, 0, 0, 1, 0, 0],
                [0, 0, 0, 0, 1, 1]
            ][stream]
        );
    }
}

#[test]
fn out_of_memory_is_a_value() {
    let b = batches(STREAMS[0]).next().unwrap();
    let batch = fail_alloc::without_heap(|| decode_batch(b)).unwrap();
    assert_eq!(
        fail_alloc::without_heap(|| encode_batch(
            batch.header,
            &b[batch.zid.start..batch.zid.end],
            &[],
            &[]
        )),
        Err(Error::OutOfMemory)
    );
}

#[test]
fn router_session_fragmentation_and_lease() {
    for stream in [1, 3, 5] {
        let mut c = client(65480);
        let mut partial = buffers();
        for b in batches(STREAMS[stream]) {
            let batch = ingest(&mut c, b, 100, &mut partial).unwrap();
            let h = batch.header;
            if h.kind == Kind::Fragment && !h.more {
                let complete = take_completed(&mut partial, batch).unwrap();
                let message = decode_message(&complete, 0).unwrap();
                assert_eq!(message.fields.op, Op::Put);
                assert_eq!(
                    &complete[message.payload.start..message.payload.end],
                    vec![42; 65536]
                );
            }
        }
        assert_eq!(c.phase, Phase::Active);
        assert_eq!(c.held, 0);
        assert!(!expired(&c, 60099));
        assert!(expired(&c, 60100));
    }
    let frames = batches(STREAMS[5]).collect::<Vec<_>>();
    let mut c = client(65480);
    let mut buf = buffers();
    for b in &frames[..2] {
        ingest(&mut c, b, 0, &mut buf).unwrap();
    }
    let mut oom = c;
    assert_eq!(
        fail_alloc::without_heap(|| ingest(&mut oom, frames[2], 0, &mut buf)),
        Err(Error::OutOfMemory)
    );
    assert_eq!(oom.phase, Phase::Closed);
    assert_eq!(oom.held, 0);
    let mut full = c;
    ingest(&mut full, frames[2], 0, &mut buf).unwrap();
    let first_bytes = full.held;
    full.held = 67174399;
    assert!(ingest(&mut full, frames[3], 0, &mut buf).unwrap().discarded);
    assert_eq!(full.phase, Phase::Active);
    assert_eq!(full.held, 67174399 - first_bytes);
    assert_eq!(buf.data.reliable.capacity(), 0);
    assert_eq!(
        ingest(&mut full, frames[4], 0, &mut buf)
            .unwrap()
            .header
            .kind,
        Kind::Frame
    );
    assert!(ingest(&mut c, frames[3], 0, &mut buf).unwrap().discarded);
    assert_eq!(c.phase, Phase::Active);
    assert_eq!(ingest(&mut c, frames[2], 0, &mut buf), Err(Error::Sequence));
}

#[test]
fn seeded_packet_and_accounting_simulation() {
    let mut seed = 0x5a34_abcd_u64;
    let mut random = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        seed >> 32
    };
    let mut h = decode_batch(batches(STREAMS[1]).nth(4).unwrap())
        .unwrap()
        .header;
    for _ in 0..128 {
        let data = vec![random() as u8; 128 + random() as usize % 8192];
        let wire = encode_message(
            fields(Op::Put, 0),
            b"test/bulk",
            &[],
            &data,
            &[],
            &[],
            &[],
            &[],
        )
        .unwrap();
        h.batch_size = 64 + random() as u16 % 256;
        h.sn = random() as u32 & 0x0fff_ffff;
        let mut c = client(h.batch_size);
        c.phase = Phase::Active;
        c.lease_ms = 100;
        c.next = [h.sn; 16];
        let mut partial = buffers();
        let mut at = 0;
        while at < wire.len() {
            let p = packet(h, &wire, at).unwrap();
            assert!(p.end > at && p.wire.len() <= usize::from(h.batch_size));
            let cut = random() as usize % p.wire.len();
            assert!(decode_batch(&p.wire[..cut]).is_err());
            if p.end < wire.len() {
                let later = packet(Header { sn: p.next_sn, ..h }, &wire, p.end).unwrap();
                let mut reordered = c;
                let skipped = ingest(&mut reordered, &later.wire, 1, &mut partial.clone()).unwrap();
                assert!(skipped.discarded);
                assert_eq!(reordered.held, 0);
                assert_eq!(reordered.phase, Phase::Active);
            }
            let mut damaged = p.wire.clone();
            damaged[2] ^= 1 << (random() % 5);
            let mut bad = c;
            assert!(ingest(&mut bad, &damaged, 1, &mut partial.clone()).is_err());
            let b = ingest(&mut c, &p.wire, 1, &mut partial).unwrap();
            if b.header.kind == Kind::Frame {
                assert_eq!(&p.wire[b.body.start..], wire);
            } else {
                assert_eq!(partial.data.reliable, wire[..p.end]);
            }
            let mut stale = c;
            assert!(ingest(&mut stale, &p.wire, 1, &mut partial.clone()).is_err());
            at = p.end;
            h.sn = p.next_sn;
            assert_eq!(c.next[lane_index(b.header)], h.sn);
        }
        assert_eq!(c.held, 0);
    }
    let mut pick = || match random() % 4 {
        0 => usize::MAX,
        1 => 0,
        _ => random() as usize,
    };
    for _ in 0..4096 {
        let mut budget = || Budget {
            count: pick(),
            bytes: pick(),
        };
        let (used, old, new, limit) = (budget(), budget(), budget(), budget());
        let result = charge(used, old, new, limit);
        let calc = |a: usize, b: usize, c: usize, d: usize| {
            a.checked_sub(b)?.checked_add(c).filter(|&x| x <= d)
        };
        let expected = calc(used.bytes, old.bytes, new.bytes, limit.bytes).zip(calc(
            used.count,
            old.count,
            new.count,
            limit.count,
        ));
        assert_eq!(result.accepted, expected.is_some());
        assert_eq!(
            result.used,
            expected
                .map(|(bytes, count)| Budget { bytes, count })
                .unwrap_or(used)
        );
    }
}

#[test]
fn declarations_pending_requests_and_history_are_bounded() {
    let mut t = table(Op::Key);
    assert_eq!(
        fail_alloc::without_heap(|| bind(&mut t, 1, b"78/chat")),
        Err(Error::OutOfMemory)
    );
    assert_eq!((t.text.len(), t.entries.len()), (0, 0));
    for key in [
        "", "/chat", "chat/", "a//b", "topic?x", "a#b", "a/$", "a/*/b", "a/**", "a/b*",
    ] {
        assert!(
            encode_message(
                fields(Op::Put, 0),
                key.as_bytes(),
                &[],
                &[],
                &[],
                &[],
                &[],
                &[]
            )
            .is_err()
        );
    }
    bind(&mut t, 1, b"78/chat").unwrap();
    assert!(resolve(&t, Op::Put, 1, b"/**").is_err());
    bind(&mut t, 2, b"78/robot").unwrap();
    assert_eq!(
        resolve(&t, Op::Query, 1, b"/@adv/**").unwrap(),
        b"78/chat/@adv/**"
    );
    assert!(bind(&mut t, 1, b"other").is_err());
    unbind(&mut t, 1).unwrap();
    assert_eq!(
        resolve(&t, Op::Query, 2, b"/chat").unwrap(),
        b"78/robot/chat"
    );
    assert!(resolve(&t, Op::Query, 1, b"/chat").is_err());
    let mut queries = table(Op::Query);
    let mut tokens = table(Op::Token);
    for id in 1..=4096 {
        bind(&mut tokens, id, b"78/chat").unwrap();
        if id != 2 {
            bind(&mut t, id, b"78/chat").unwrap();
        }
        bind(&mut queries, id, b"78/chat").unwrap();
    }
    assert_eq!(bind(&mut queries, 4097, b"78/chat"), Err(Error::Limit));
    unbind(&mut queries, 32).unwrap();
    assert_eq!(lookup(&queries, 32), None);
    assert!(resolve(&t, Op::Query, 0, &vec![b'x'; 65536]).is_err());
    let mut r = ring(2).unwrap();
    let mut used = Budget { count: 0, bytes: 0 };
    for handle in 1..=5 {
        let old = retain(&mut r, &mut used, Sample { handle, size: 4 }).unwrap();
        assert_eq!(
            old.map(|s| s.handle),
            handle.checked_sub(2).filter(|x| *x > 0)
        );
    }
    assert_eq!(used, Budget { count: 2, bytes: 8 });
    let sample = history_sample(&r, 1, 0).unwrap();
    assert_eq!(sample.handle, 5);
    assert_eq!(history_sample(&r, 2, 0).unwrap().handle, 4);
    assert_eq!(history_sample(&r, 2, 2), None);
    assert_eq!(
        history_key(b"78/chat", b"ff", 7).unwrap(),
        b"78/chat/@adv/pub/ff/7/_"
    );
    let q = history_query(b"78/chat", 7, 1, 10000).unwrap();
    let m = decode_message(&q, 0).unwrap();
    assert_eq!(&q[m.key.start..m.key.end], b"78/chat/@adv/**");
    assert_eq!(
        history_depth(std::str::from_utf8(&q[m.parameters.start..m.parameters.end]).unwrap()),
        Some(1)
    );
    let captured = batches(STREAMS[1]).nth(5).unwrap();
    let template = decode_message(captured, decode_batch(captured).unwrap().body.start).unwrap();
    let ts = &captured[template.timestamp.start..template.timestamp.end];
    let source = &captured[template.source.start..template.source.end];
    let reply = history_reply(7, b"78/chat", sample, &[0, 1, 0, 0], &[0; 33], ts, source).unwrap();
    let m = decode_message(&reply, 0).unwrap();
    assert_eq!((m.fields.op, m.fields.id), (Op::Reply, 7));
    assert_eq!(&reply[m.key.start..m.key.end], b"78/chat");
    assert_eq!(&reply[m.timestamp.start..m.timestamp.end], ts);
    assert_eq!(&reply[m.source.start..m.source.end], source);
    used.bytes = 2 * 67108864;
    assert_eq!(
        retain(&mut r, &mut used, Sample { handle: 6, size: 5 }),
        Err(Error::Limit)
    );
    assert_eq!(history_sample(&r, 1, 0), Some(sample));
}

#[test]
fn mixed_reliability_timeouts_and_non_ros_content() {
    let mut c = client(65480);
    let mut parts = buffers();
    let (mut skipped, mut timeouts, mut pushes, mut finals) = (0, 0, 0, 0);
    let mut mixed = false;
    for b in batches(include_bytes!("fixtures/zenoh/mixed-rx.bin")) {
        let mut frame = ingest(&mut c, b, 1, &mut parts).unwrap();
        let mut rebuilt = vec![b[0], b[1]];
        loop {
            let view = |s: Span| &b[s.start..s.end];
            let encoded = encode_batch(
                frame.header,
                view(frame.zid),
                view(frame.cookie),
                view(frame.body),
            )
            .unwrap();
            rebuilt.extend_from_slice(&encoded[2..]);
            let mut at = frame.body.start;
            while at < frame.body.end {
                let m = decode_message(b, at).unwrap();
                if m.skipped {
                    skipped += 1;
                    match m.fields.op {
                        Op::Key => assert_eq!(view(m.key), "@ros2_lv/78/é".as_bytes()),
                        Op::Put => assert_eq!(view(m.payload), b"different encoding"),
                        op => panic!("{op:?}"),
                    }
                } else {
                    if m.fields.op == Op::Put {
                        assert_eq!(view(m.payload), [pushes]);
                        pushes += 1;
                    }
                    if m.fields.op == Op::ResponseFinal {
                        finals += 1;
                    }
                    if m.fields.op == Op::ReplyErr {
                        timeouts += 1;
                        assert_eq!(view(m.payload), b"Timeout");
                        assert_eq!(m.fields.scope, 0);
                        assert_eq!(view(m.key), b"");
                        assert_eq!(m.fields.id, timeouts);
                    }
                    let actual = encode_message(
                        m.fields,
                        view(m.key),
                        view(m.parameters),
                        view(m.payload),
                        view(m.attachment),
                        view(m.timestamp),
                        view(m.source),
                        view(m.responder),
                    )
                    .unwrap();
                    assert_eq!(actual, &b[at..m.end]);
                }
                at = m.end;
            }
            if frame.end == b.len() {
                break;
            }
            let next = transport_at(b, frame.end).unwrap();
            mixed |= next.header.reliable != frame.header.reliable;
            frame = next;
        }
        assert_eq!(rebuilt, b);
    }
    assert_eq!(c.phase, Phase::Active);
    assert!(mixed);
    assert_eq!((skipped, timeouts, pushes, finals), (2, 2, 64, 2));
}

#[test]
fn abandoned_fragments_and_rollover() {
    let frames = batches(STREAMS[5]).collect::<Vec<_>>();
    let mut c = client(65480);
    let mut parts = buffers();
    for b in &frames[..3] {
        ingest(&mut c, b, 0, &mut parts).unwrap();
    }
    let mut h = decode_batch(frames[2]).unwrap().header;
    let i = lane_index(h);
    assert!(c.held > 0);
    h.sn += 1;
    let mut fresh = c;
    let body = decode_batch(frames[2]).unwrap().body;
    let restart = encode_batch(h, &[], &[], &frames[2][body.start..]).unwrap();
    ingest(&mut fresh, &restart, 0, &mut parts.clone()).unwrap();
    assert_eq!(fresh.held, c.held);
    h.first = false;
    h.drop = true;
    let stop = encode_batch(h, &[], &[], &[]).unwrap();
    assert!(ingest(&mut c, &stop, 0, &mut parts).unwrap().discarded);
    assert_eq!(
        (c.held, c.buffered[i], parts.data.reliable.capacity()),
        (0, 0, 0)
    );
    assert_eq!(
        ingest(&mut c, frames[4], 0, &mut parts)
            .unwrap()
            .header
            .kind,
        Kind::Frame
    );
    h.drop = false;
    h.sn = 0x0fff_ffff;
    let data = encode_message(fields(Op::Put, 0), b"a", &[], b"test", &[], &[], &[], &[]).unwrap();
    let p = packet(h, &data, 0).unwrap();
    assert_eq!(p.next_sn, 0);
    c.next[i] = h.sn;
    ingest(&mut c, &p.wire, 0, &mut parts).unwrap();
    assert_eq!(c.next[i], 0);
    h.sn += 1;
    assert!(packet(h, &data, 0).is_err());
}

#[test]
fn oversized_fragment_run_releases_its_lane() {
    let frames = batches(STREAMS[5]).collect::<Vec<_>>();
    let mut c = client(65480);
    let mut parts = buffers();
    for b in &frames[..2] {
        ingest(&mut c, b, 0, &mut parts).unwrap();
    }
    let mut h = decode_batch(frames[2]).unwrap().header;
    h.batch_size = c.batch_size;
    let size = usize::from(c.batch_size) - 11;
    let chunk = vec![42; size];
    for n in 0..=67174399 / size {
        let bytes = encode_batch(h, &[], &[], &chunk).unwrap();
        let outcome = ingest(&mut c, &bytes, 0, &mut parts).unwrap();
        let over = (n + 1) * size > 67174399;
        assert_eq!(outcome.discarded, over);
        assert_eq!(c.held, if over { 0 } else { (n + 1) * size });
        h.first = false;
        h.sn = (h.sn + 1) & 0x0fff_ffff;
    }
    assert_eq!(parts.data.reliable.capacity(), 0);
    h.more = false;
    let last = encode_batch(h, &[], &[], b"tail").unwrap();
    assert!(ingest(&mut c, &last, 0, &mut parts).unwrap().discarded);
    assert_eq!(c.phase, Phase::Active);
    assert_eq!(c.held, 0);
}

#[test]
fn mixed_transport_dispatch_and_terminal_fragment_disposition() {
    let tx = batches(STREAMS[4]).collect::<Vec<_>>();
    let rx = batches(STREAMS[5]).collect::<Vec<_>>();
    let (keep, close) = (tx[11], tx[12]);
    let join = |messages: &[&[u8]]| {
        let mut bytes = vec![0; 2];
        for m in messages {
            bytes.extend_from_slice(&m[2..]);
        }
        let len = u16::try_from(bytes.len() - 2).unwrap();
        bytes[..2].copy_from_slice(&len.to_le_bytes());
        bytes
    };
    let mut c = client(65480);
    let mut parts = buffers();
    for b in &rx[..2] {
        ingest(&mut c, b, 0, &mut parts).unwrap();
    }
    // Put the captured Delete on the other reliability lane, so the
    // continuation can still complete the original reliable Put.
    let delete = decode_batch(rx[4]).unwrap();
    let mut h = delete.header;
    h.reliable = false;
    let frame = encode_batch(h, &[], &[], &rx[4][delete.body.start..delete.end]).unwrap();
    let mixed = join(&[keep, &frame, rx[3]]);
    let mut lost = c;
    let first = ingest(&mut lost, &mixed, 1, &mut parts).unwrap();
    assert!(first.discarded);
    assert_eq!(lost.held, 0);
    assert_eq!(lost.next[lane_index(h)], h.sn + 1);
    ingest(&mut c, rx[2], 1, &mut parts).unwrap();
    let first = ingest(&mut c, &mixed, 2, &mut parts).unwrap();
    assert!(!first.discarded);
    assert_eq!(first.header.kind, Kind::KeepAlive);
    let second = transport_at(&mixed, first.end).unwrap();
    assert_eq!(second.header.kind, Kind::Frame);
    let last = transport_at(&mixed, second.end).unwrap();
    assert_eq!((last.header.kind, last.end), (Kind::Fragment, mixed.len()));
    let put = take_completed(&mut parts, last).unwrap();
    let payload = decode_message(&put, 0).unwrap().payload;
    assert_eq!(&put[payload.start..payload.end], vec![42; 65536]);
    assert_eq!((c.held, c.last_rx), (0, 2));
    let mut malformed = c;
    assert_eq!(
        ingest(&mut malformed, &join(&[keep, &close[..3]]), 3, &mut parts),
        Err(Error::Truncated)
    );
    assert_eq!(malformed.phase, Phase::Closed);
    let end = join(&[rx[4], keep, rx[5], close]);
    ingest(&mut c, &end, 3, &mut parts).unwrap();
    assert_eq!(c.next[lane_index(delete.header)], delete.header.sn + 2);
    assert_eq!(c.phase, Phase::Closed);
}
