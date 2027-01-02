use super::*;
use object_store::{ObjectStoreExt, memory::InMemory};

fn path(n: usize) -> Path {
    Path::from(format!("ros/topic/{n}"))
}

fn entry(path: &Path, len: usize) -> Entry {
    Entry {
        bytes: vec![0; len].into(),
        meta: ObjectMeta {
            location: path.clone(),
            last_modified: std::time::UNIX_EPOCH.into(),
            size: len as u64,
            e_tag: None,
            version: None,
        },
        attributes: Default::default(),
    }
}

/// Every step agrees with a plain recency list, including the bytes charged.
#[test]
fn matches_a_recency_list_within_the_budget() {
    const CAPACITY: u64 = 64 * 1024;
    let mut lru = Lru::new(CAPACITY);
    let mut model: Vec<(Path, u64)> = vec![];
    let mut seed = 1u64;
    let mut next = |bound: u64| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        ((seed >> 33) % bound) as usize
    };
    for _ in 0..20_000 {
        let path = path(next(24));
        let known = model.iter().position(|(known, _)| *known == path);
        let (key, action) = lru.read(&path);
        if let Some(index) = known {
            assert_eq!(action, policy::Read::Hit);
            let recent = model.remove(index);
            model.push(recent);
        } else {
            let policy::Read::Fetch(ticket) = action else {
                panic!("unexpected {action:?}")
            };
            if next(2) == 0 {
                // One in eight is larger than the whole cache.
                let entry = entry(&path, next(CAPACITY * 8 / 7));
                let weight = entry.weight(&path);
                if weight <= CAPACITY {
                    while model.iter().map(|(_, weight)| weight).sum::<u64>() + weight > CAPACITY {
                        model.remove(0);
                    }
                    model.push((path.clone(), weight));
                }
                lru.complete(key, ticket, &path, &entry).unwrap();
            }
            lru.release(key, ticket, &path);
        }
        assert_eq!(lru.state.used, model.iter().map(|(_, w)| w).sum::<u64>());
        assert!(lru.state.used <= CAPACITY);
        let mut slot = lru.state.oldest;
        for (path, _) in &model {
            assert_eq!(&lru.entries[&slot].0, path);
            slot = lru.slots[slot].newer;
        }
        assert_eq!(slot, 0);
        assert_eq!(lru.keys.len(), model.len());
        assert_eq!(lru.slots.len(), 1 + model.len() + lru.free.len());
        assert_eq!(lru.entries.len(), model.len());
    }
}

#[tokio::test]
async fn only_whole_objects_are_cached_and_writes_are_refused() {
    let inner = Arc::new(InMemory::new());
    let path = path(0);
    inner
        .put(&path, b"recorded".as_slice().into())
        .await
        .unwrap();
    let cached = Cached::new(inner.clone(), 1024 * 1024);
    assert_eq!(
        cached.get_range(&path, 0..3).await.unwrap(),
        b"rec".as_slice()
    );
    assert_eq!(cached.head(&path).await.unwrap().size, 8);
    assert!(cached.lru().entries.is_empty());
    for _ in 0..2 {
        let result = cached.get(&path).await.unwrap();
        assert_eq!((result.range.clone(), result.meta.size), (0..8, 8));
        assert_eq!(result.bytes().await.unwrap(), b"recorded".as_slice());
        inner.delete(&path).await.unwrap();
    }
    assert!(cached.put(&path, PutPayload::new()).await.is_err());
    assert!(cached.delete(&path).await.is_err());
}
