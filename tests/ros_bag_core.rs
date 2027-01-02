//! Seeded traces compare the generated reducers with independent models.
use ros_bag_core::*;

fn draw(seed: &mut u64) -> u64 {
    *seed ^= *seed << 13;
    *seed ^= *seed >> 7;
    *seed ^= *seed << 17;
    *seed
}

#[test]
fn ring_replacements_and_protected_edges() {
    let mut seed = 0x721d;
    let mut live = [0; 8];
    let mut history = 0;
    let mut charged = 0u64;
    let target = 4096;
    for _ in 0..20000 {
        let slot = draw(&mut seed) as usize % live.len();
        let size = draw(&mut seed) % 1100;
        assert!(fits(target, size));
        history += std::mem::replace(&mut live[slot], size);
        let pinned = live.iter().sum::<u64>();
        let used = pinned + history;
        let wake = wake_at(charged, used, target);
        assert_eq!(wake - charged, 1 + target.saturating_sub(used));
        charged += size;
        let keep = history_target(target, pinned);
        assert_eq!(keep == 0, pinned > target);
        history = history.min(keep.saturating_sub(pinned));
        assert!(pinned + history <= target || (keep == 0 && history == 0));
    }
    assert_eq!(wake_at(u64::MAX, 0, u64::MAX), u64::MAX);
    assert!(!fits(0, u64::MAX));
    assert_eq!(history_target(100, 50), 100);
    assert_eq!(history_target(100, 100), 100);
    assert_eq!(history_target(100, 101), 0);
}

#[test]
fn cache_eviction_and_inflight_coalescing() {
    let mut seed = 0x49215;
    let mut entries = Vec::<(usize, u64)>::new();
    let mut pending = [None; 33];
    let mut state = cache(256);
    let mut slots = vec![vacant(); 33];
    let mut serial = 0;
    for _ in 0..20_000 {
        let key = 1 + (draw(&mut seed) % 32) as usize;
        let hit = entries.iter().position(|e| e.0 == key);
        match (draw(&mut seed) % 4, pending[key]) {
            (0, Some((ticket, _))) => {
                // Last reader goes away before or after completion.
                pending[key] = None;
                assert_eq!(release(&mut slots, key, ticket), hit.is_none());
            }
            (1, Some((ticket, false))) => {
                pending[key] = Some((ticket, true));
                let weight = 1 + draw(&mut seed) % 300;
                let mut finish = || complete(&mut state, &mut slots, key, ticket, weight);
                if weight > 256 {
                    assert_eq!(finish(), Admission::Share);
                } else {
                    while entries.iter().map(|e| e.1).sum::<u64>() + weight > 256 {
                        let (victim, _) = entries.remove(0);
                        assert_eq!(
                            finish(),
                            Admission::Evict {
                                key: victim,
                                recycle: pending[victim].is_none()
                            }
                        );
                    }
                    assert_eq!(finish(), Admission::Store);
                    entries.push((key, weight));
                }
            }
            (_, inflight) => {
                let expected = if let Some(i) = hit {
                    let recent = entries.remove(i);
                    entries.push(recent);
                    Read::Hit
                } else if let Some((ticket, _)) = inflight {
                    Read::Join(ticket)
                } else {
                    serial += 1;
                    pending[key] = Some((serial, false));
                    Read::Fetch(serial)
                };
                assert_eq!(read(&mut state, &mut slots, key), expected);
            }
        }
        assert_eq!(state.used, entries.iter().map(|e| e.1).sum());
        assert!(state.used <= 256);
        let mut k = state.oldest;
        let mut previous = 0;
        for &(id, weight) in &entries {
            assert_eq!((k, slots[k].weight, slots[k].older), (id, weight, previous));
            previous = k;
            k = slots[k].newer;
        }
        assert_eq!((k, state.newest), (0, previous));
        for (i, item) in pending.iter().enumerate() {
            assert_eq!(slots[i].ticket, item.map_or(0, |(t, _)| t));
        }
    }
}

#[test]
fn reused_slot_ignores_the_old_download() {
    let mut state = cache(u64::MAX);
    let mut slots = vec![vacant(); 3];
    assert_eq!(read(&mut state, &mut slots, 1), Read::Fetch(1));
    assert!(release(&mut slots, 1, 1));
    assert_eq!(read(&mut state, &mut slots, 1), Read::Fetch(2));
    assert!(!release(&mut slots, 1, 1));
    assert_eq!(
        complete(&mut state, &mut slots, 1, 1, 1),
        Admission::Invalid
    );
    assert_eq!(read(&mut state, &mut slots, 1), Read::Join(2));
    assert_eq!(complete(&mut state, &mut slots, 1, 2, 1), Admission::Store);
    assert_eq!(read(&mut state, &mut slots, 2), Read::Fetch(3));
    assert_eq!(
        complete(&mut state, &mut slots, 2, 3, u64::MAX),
        Admission::Evict {
            key: 1,
            recycle: false
        }
    );
    assert_eq!(
        complete(&mut state, &mut slots, 2, 3, u64::MAX),
        Admission::Store
    );
    assert_eq!(read(&mut state, &mut slots, 1), Read::Join(2));
    assert_eq!(read(&mut state, &mut slots, usize::MAX), Read::Invalid);
    assert!(release(&mut slots, 1, 2));
}

#[test]
fn opening_group_and_skipped_ranges() {
    use Reader::{Camera, Latched, Volatile};
    const GAP: u64 = 61_000_000_000;
    let (first, step) = observe(begin(7), GAP, GAP, false);
    assert_eq!(step, Step::Promote);
    let (next, step) = observe(first, 2 * GAP, 2 * GAP, false);
    assert_eq!(step, Step::Promote);
    assert_eq!(next.before, Some((7, GAP)));
    let epoch = next.epoch;
    for (reader, opening) in [(Camera, true), (Volatile, true), (Latched, false)] {
        assert_eq!(full_history(epoch, epoch, None, reader), opening);
        assert!(!full_history(epoch, epoch + 1, None, reader));
        assert!(!full_history(epoch, epoch - 1, None, reader));
        assert!(!full_history(epoch, epoch, next.before, reader));
        assert_eq!(include_before(epoch, epoch - 1, next.before, reader), None);
        assert_eq!(
            include_before(epoch, epoch, next.before, reader),
            if reader == Volatile {
                next.before
            } else {
                None
            }
        );
    }
}

#[test]
fn sparse_tracks_and_late_join() {
    const SECOND: u64 = 1_000_000_000;
    let mut seed = 0x1327;
    for _ in 0..4000 {
        let start = draw(&mut seed) % SECOND;
        let span = draw(&mut seed) % (8 * SECOND);
        let gap = draw(&mut seed) % (120 * SECOND);
        let sample = start + span + gap;
        let mut activity = begin(start);
        for head in [start, start + span, sample] {
            let (next, step) = observe(activity, head, start, false);
            activity = next;
            if step != Step::Advance {
                break;
            }
        }
        let promoted = span <= 4 * SECOND && gap > 60 * SECOND;
        assert_eq!(activity.epoch, if promoted { sample } else { start });
        assert_eq!(activity.before, promoted.then_some((start, start + span)));
        let elapsed = draw(&mut seed) % (10 * SECOND);
        let now = position(activity.epoch, elapsed).unwrap();
        assert_eq!(now, activity.epoch + elapsed);
        assert_eq!(
            include_before(activity.epoch, now, activity.before, Reader::Volatile),
            (promoted && elapsed <= 4 * SECOND).then_some((start, start + span))
        );
        assert_eq!(
            include_before(activity.epoch, now, activity.before, Reader::Latched),
            None
        );
        assert_eq!(show_previous(now, sample), sample > now);
        assert_eq!(delay(activity.epoch, sample), sample - activity.epoch);
    }
    assert_eq!(position(u64::MAX, 1), None);
}
