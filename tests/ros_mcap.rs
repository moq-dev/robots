use ros_mcap::*;
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

const CAPTURE: &[u8] = include_bytes!("fixtures/ros_mcap/dump.mcap");

fn frames(mut bytes: &[u8]) -> impl Iterator<Item = &[u8]> {
    std::iter::from_fn(move || {
        if bytes.is_empty() {
            return None;
        }
        let (frame, rest) = bytes.split_at(record_size(bytes).unwrap());
        bytes = rest;
        Some(frame)
    })
}

fn validate(bytes: &[u8]) -> Result<(), Error> {
    let mut state = start(bytes.get(..8).ok_or(Error::Truncated)?)?;
    let mut rest = &bytes[8..];
    while !state.done {
        let n = record_size(rest)?;
        let frame = rest.get(..n).ok_or(Error::Truncated)?;
        let raw = match decode(frame)? {
            Record::Chunk { data, .. } => &frame[data.start..data.end],
            _ => &[][..],
        };
        state = advance(state, frame, raw)?;
        rest = &rest[n..];
    }
    if !end(state, rest) {
        return Err(Error::Invalid);
    }
    Ok(())
}

#[test]
fn capture_matches_the_old_writer() {
    validate(CAPTURE).unwrap();
    let mut keys = Vec::new();
    let mut state = start(&CAPTURE[..8]).unwrap();
    for frame in frames(&CAPTURE[8..CAPTURE.len() - 8]) {
        let slice = |span: Span| &frame[span.start..span.end];
        let text = |span| std::str::from_utf8(slice(span)).unwrap();
        let mut raw = &[][..];
        let same = match decode(frame).unwrap() {
            Record::Header { profile, library } => {
                assert_eq!((text(profile), text(library)), ("", "mcap-rust/0.26.0"));
                state = advance(state, frame, raw).unwrap();
                continue;
            }
            Record::Chunk { info, crc, data } => {
                raw = slice(data);
                for record in frames(raw) {
                    if let Record::Message {
                        key,
                        published,
                        data,
                    } = decode(record).unwrap()
                    {
                        assert_eq!(published, key.log_time);
                        let body = &record[data.start..data.end];
                        keys.push((key.channel_id, key.sequence, crc32(0, body)));
                        assert_eq!(
                            message(key, body.len() as u64).unwrap(),
                            record[..data.start]
                        );
                    }
                }
                assert_eq!(chunk(info, crc).unwrap(), frame[..data.start]);
                state = advance(state, frame, raw).unwrap();
                continue;
            }
            Record::MessageIndex { channel, entries } => message_index(channel, slice(entries)),
            Record::DataEnd { crc } => data_end(crc),
            Record::Channel {
                id,
                schema,
                topic,
                encoding,
            } => {
                if id == 1 {
                    assert_eq!(
                        (schema, text(topic), text(encoding)),
                        (0, "/moq/lease", "json")
                    );
                }
                channel(id, schema, text(topic))
            }
            Record::Schema {
                id,
                name,
                encoding,
                data,
            } => {
                assert_eq!(text(encoding), "ros2msg");
                schema(id, text(name), text(data))
            }
            Record::Statistics {
                messages,
                schemas,
                channels,
                chunks,
                first,
                last,
                counts,
            } => {
                assert_eq!((messages, schemas, channels, chunks), (8, 3, 6, 1));
                statistics(
                    messages,
                    schemas,
                    channels,
                    chunks,
                    first,
                    last,
                    slice(counts),
                )
            }
            Record::ChunkIndex {
                info,
                start,
                size,
                offsets,
                indexes,
            } => chunk_index(info, start, size, slice(offsets), indexes),
            Record::SummaryOffset { op, start, size } => summary_offset(op, start, size),
            Record::Footer {
                summary, offsets, ..
            } => {
                assert_eq!(
                    footer(summary, offsets, state.crc).unwrap(),
                    CAPTURE[state.offset as usize..]
                );
                break;
            }
            Record::Message { .. } => panic!("expected chunked recording"),
        };
        assert_eq!(same.unwrap(), frame);
        state = advance(state, frame, raw).unwrap();
    }
    assert_eq!(
        keys,
        [
            (1, 1, 0x089ea71a),
            (5, 1, 0x0cda9b87),
            (4, 1, 0xc355d4dd),
            (6, 1, 0xb81ffa8a),
            (2, 1, 0x224f58ad),
            (5, 2, 0xb466fce2),
            (1, 2, 0xd979e49f),
            (1, 3, 0x2dce6a1a)
        ]
    );
}

#[test]
fn reject_truncation_corruption_and_excessive_lengths() {
    for record in frames(&CAPTURE[8..CAPTURE.len() - 8]) {
        for split in 0..record.len() {
            assert!(decode(&record[..split]).is_err());
        }
    }
    for n in [0, 7, 8, 41, 2678, 2881, 2894, 4869, CAPTURE.len() - 1] {
        assert!(validate(&CAPTURE[..n]).is_err());
    }
    // First/last magic, header, chunk CRC, CDR, message index, data CRC,
    // summary, summary offsets and footer checksum.
    for i in [0, 30, 74, 1946, 2699, 2891, 3011, 4777, 4895, 4904] {
        let mut bytes = CAPTURE.to_vec();
        bytes[i] ^= 1;
        assert!(validate(&bytes).is_err(), "{i}");
    }
    for (at, n) in [(42, 8), (66, 8), (17, 4)] {
        let mut bytes = CAPTURE.to_vec();
        bytes[at..at + n].fill(255);
        assert_eq!(validate(&bytes), Err(Error::TooLarge));
    }
    assert_eq!(check_chunk(u64::MAX, 0, &[]), Err(Error::TooLarge));
    assert_eq!(check_chunk(1, 0, &[]), Err(Error::Invalid));
    assert_eq!(check_chunk(9, 0, &CAPTURE[41..50]), Err(Error::Truncated));
    assert_eq!(
        check_chunk(2637, 0, &CAPTURE[41..2678]),
        Err(Error::Invalid)
    );
}

#[test]
fn crc_agrees_with_bitwise_ieee_including_all_table_entries() {
    let bitwise = |seed: u32, data: &[u8]| -> u32 {
        let mut bits = !seed;
        for &next in data {
            bits ^= u32::from(next);
            for _ in 0..8 {
                bits = (bits >> 1) ^ if bits & 1 != 0 { 0xedb88320 } else { 0 };
            }
        }
        !bits
    };
    for lane in 0..16 {
        for b in 0..=255u8 {
            // Set the index in exactly one lane across all 16 slice tables.
            let mut message = [0xff; 16];
            message[lane] ^= b;
            let expected = bitwise(0, &message);
            assert_eq!(crc32(0, &message), expected, "lane={lane} b={b}");
        }
    }
    assert_eq!(crc32(0, &[]), 0);
    assert_eq!(crc32(0x1234_5678, &[]), 0x1234_5678);
    assert_eq!(crc32(0, b"123456789"), 0xcbf43926);
    // Exercise every length 0..=64 and every unaligned start offset 0..16.
    let mut sample = [0u8; 80];
    for (i, slot) in sample.iter_mut().enumerate() {
        *slot = (i as u8).wrapping_mul(37).wrapping_add(13);
    }
    for offset in 0..16 {
        for len in 0..=64 {
            let slice = &sample[offset..offset + len];
            assert_eq!(
                crc32(0, slice),
                bitwise(0, slice),
                "offset={offset} len={len}"
            );
            assert_eq!(
                crc32(0xdead_beef, slice),
                bitwise(0xdead_beef, slice),
                "seeded offset={offset} len={len}"
            );
        }
    }
    for split in (0..CAPTURE.len()).step_by(151) {
        let prefix_crc = crc32(0, &CAPTURE[..split]);
        let suffix = &CAPTURE[split..];
        let full = crc32(0, CAPTURE);
        assert_eq!(crc32(prefix_crc, suffix), full);
        assert_eq!(
            combine(prefix_crc, crc32(0, suffix), suffix.len() as u64),
            full,
            "combine split={split}"
        );
    }
    assert_eq!(combine(0x1234_5678, 0, 0), 0x1234_5678);
    assert_eq!(
        combine(0, crc32(0, CAPTURE), CAPTURE.len() as u64),
        crc32(0, CAPTURE)
    );
    // Verify stack-allocated message_header and location_bytes match Vec encoders.
    let key = Key {
        log_time: 0x0102_0304_0506_0708,
        channel_id: 7,
        sequence: 42,
    };
    assert_eq!(
        message_header(key, 384).unwrap().as_slice(),
        message(key, 384).unwrap().as_slice()
    );
    assert_eq!(
        message_header(key, 64 * 1024 * 1024 + 1),
        Err(Error::TooLarge)
    );
    assert_eq!(
        location_bytes(0x1122_3344_5566_7788, 0x99aa_bbcc_ddee_ff00).as_slice(),
        location(0x1122_3344_5566_7788, 0x99aa_bbcc_ddee_ff00)
            .unwrap()
            .as_slice()
    );
}

#[test]
fn seeded_run_merge_matches_tuple_sort() {
    let mut seed = 0xfe315u64;
    let mut draw = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    let mut runs = vec![];
    let mut current = vec![];
    let mut all = vec![];
    let mut bytes = 0;
    for sequence in 0..2000 {
        let key = Key {
            log_time: draw() % 30,
            channel_id: (draw() % 6) as u16,
            sequence,
        };
        let size = draw() % 110;
        all.push(key);
        match run(bytes, current.len() as u64, size, 100, 4) {
            Run::Direct => {
                assert!(size > 100);
                runs.push(vec![key]);
                continue;
            }
            Run::Spill => {
                runs.push(std::mem::take(&mut current));
                bytes = 0;
            }
            Run::Append => {}
        }
        current.push(key);
        bytes += size;
        assert!(current.len() <= 4 && bytes <= 100);
    }
    runs.push(current);
    let tuple = |k: &Key| (k.log_time, k.channel_id, k.sequence);
    all.sort_by_key(tuple);
    for run in &mut runs {
        run.sort_by_key(|k| std::cmp::Reverse(tuple(k)));
    }
    let start = Key {
        log_time: 0,
        channel_id: 0,
        sequence: 0,
    };
    assert_eq!(fan_in(), 32);
    assert!(runs.len() > fan_in() * fan_in());
    let mut result = vec![];
    while !runs.is_empty() {
        let total = runs.len();
        let mut output = vec![];
        while !runs.is_empty() {
            let pass = batch(total, runs.len()).unwrap();
            assert_eq!(pass.emit, total <= fan_in());
            assert_eq!(pass.width, runs.len().min(fan_in()));
            let mut inputs: Vec<_> = runs.drain(..pass.width).collect();
            assert_eq!(pass.remaining, runs.len());
            let mut heads = inputs
                .iter()
                .map(|run| RunHead {
                    key: *run.last().unwrap(),
                    size: 42,
                    remaining: run.len() as u64,
                })
                .collect();
            let mut previous = start;
            let mut merged = vec![];
            while let Some(step) = next(previous, &mut heads).unwrap() {
                let run = &mut inputs[step.slot];
                assert_eq!(run.pop(), Some(step.key));
                assert_eq!(step.size, 42);
                assert_eq!(heads[step.slot].remaining, run.len() as u64);
                assert_eq!(step.refill, !run.is_empty());
                if step.refill {
                    heads[step.slot].key = *run.last().unwrap();
                }
                previous = step.key;
                merged.push(step.key);
            }
            assert!(inputs.iter().all(Vec::is_empty));
            if pass.emit {
                result = merged;
            } else {
                merged.reverse();
                output.push(merged);
            }
        }
        runs = output;
    }
    assert_eq!(result, all);
    let head = RunHead {
        key: start,
        size: 0,
        remaining: 1,
    };
    assert_eq!(next(start, &mut vec![head; 33]), Err(Error::TooLarge));
    assert_eq!(
        next(*all.last().unwrap(), &mut vec![head]),
        Err(Error::Invalid)
    );
    assert_eq!(batch(1, 0), Err(Error::Invalid));
}

struct Fail;
thread_local! { static BUDGET: Cell<Option<usize>> = const { Cell::new(None) }; }
unsafe impl GlobalAlloc for Fail {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if let Some(left) = BUDGET.get() {
            if left == 0 {
                return std::ptr::null_mut();
            }
            BUDGET.set(Some(left - 1));
        }
        unsafe { System.alloc(layout) }
    }
    unsafe fn dealloc(&self, p: *mut u8, layout: Layout) {
        unsafe { System.dealloc(p, layout) }
    }
}
#[global_allocator]
static ALLOC: Fail = Fail;

#[test]
fn no_heap_reader_and_fallible_output() {
    BUDGET.set(Some(0));
    let result = validate(CAPTURE);
    let combined = combine(
        crc32(0, &CAPTURE[..100]),
        crc32(0, &CAPTURE[100..]),
        (CAPTURE.len() - 100) as u64,
    );
    let hdr = message_header(
        Key {
            log_time: 1,
            channel_id: 2,
            sequence: 3,
        },
        10,
    );
    let loc = location_bytes(1, 2);
    BUDGET.set(None);
    assert_eq!(result, Ok(()));
    assert_eq!(combined, crc32(0, CAPTURE));
    assert!(hdr.is_ok());
    assert_eq!(loc.len(), 16);
    let name = "std_msgs/msg/UInt32";
    let mut budget = 0;
    loop {
        BUDGET.set(Some(budget));
        let result = schema(2, name, "uint32 data\n");
        BUDGET.set(None);
        match result {
            Ok(record) => {
                assert!(budget > 0);
                assert_eq!(record, CAPTURE[3174..3235]);
                break;
            }
            Err(e) => assert_eq!(e, Error::OutOfMemory),
        }
        budget += 1;
    }
}
