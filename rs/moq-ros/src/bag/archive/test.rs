use super::*;
use futures_util::stream::BoxStream;
use moq_net::{Timescale, Timestamp, frame::Frame, track};
use object_store::{
    CopyOptions, GetOptions, GetResult, ListResult, MultipartUpload, ObjectMeta,
    PutMultipartOptions, PutOptions, PutPayload, PutResult, memory::InMemory,
};

/// Counts the full downloads of each object.
#[derive(Debug, Default)]
struct Counting {
    inner: InMemory,
    gate: Option<tokio::sync::Notify>,
    /// Holds the first object of these tracks until each has been asked for.
    together: Option<(&'static str, tokio::sync::Barrier)>,
    gets: std::sync::Mutex<BTreeMap<String, usize>>,
}

impl std::fmt::Display for Counting {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Counting({})", self.inner)
    }
}

type Stored<T> = object_store::Result<T>;

#[async_trait::async_trait]
impl ObjectStore for Counting {
    async fn get_opts(&self, path: &Path, options: GetOptions) -> Stored<GetResult> {
        if !options.head {
            *self
                .gets
                .lock()
                .unwrap()
                .entry(path.to_string())
                .or_default() += 1;
        }
        if let Some(gate) = &self.gate {
            gate.notified().await;
        }
        if let Some((tracks, barrier)) = &self.together
            && path.as_ref().contains(tracks)
            && path.as_ref().ends_with(FIRST_OBJECT)
        {
            barrier.wait().await;
        }
        self.inner.get_opts(path, options).await
    }

    async fn put_opts(
        &self,
        path: &Path,
        payload: PutPayload,
        options: PutOptions,
    ) -> Stored<PutResult> {
        self.inner.put_opts(path, payload, options).await
    }

    async fn put_multipart_opts(
        &self,
        path: &Path,
        options: PutMultipartOptions,
    ) -> Stored<Box<dyn MultipartUpload>> {
        self.inner.put_multipart_opts(path, options).await
    }

    fn delete_stream(
        &self,
        paths: BoxStream<'static, Stored<Path>>,
    ) -> BoxStream<'static, Stored<Path>> {
        self.inner.delete_stream(paths)
    }

    fn list(&self, prefix: Option<&Path>) -> BoxStream<'static, Stored<ObjectMeta>> {
        self.inner.list(prefix)
    }

    async fn list_with_delimiter(&self, prefix: Option<&Path>) -> Stored<ListResult> {
        self.inner.list_with_delimiter(prefix).await
    }

    async fn copy_opts(&self, from: &Path, to: &Path, options: CopyOptions) -> Stored<()> {
        self.inner.copy_opts(from, to, options).await
    }
}

#[tokio::test]
async fn groups_of_one_large_object_share_a_download() {
    const GROUPS: u64 = 8;
    const CLOUD: usize = 2 * 1024 * 1024;
    let catalog = serde_json::json!({
        "version": 1, "types": [], "topics": [], "services": [], "actions": [],
        "cameras": [], "qos_profiles": [],
    });
    let broadcast = broadcast::Info::new().produce();
    let info = track::Info::default()
        .with_timescale(Timescale::MICRO)
        .with_max_age(None);
    let mut doc = broadcast.create_track("catalog", info.clone()).unwrap();
    let mut clouds = broadcast.create_track("t/points", info).unwrap();
    let frame = |us, payload: Vec<u8>| Frame::new(Timestamp::from_micros(us).unwrap(), payload);
    doc.write_frame(frame(0, serde_json::to_vec(&catalog).unwrap()))
        .unwrap();
    // 10 Hz point clouds, all inside the recorder's two second objects.
    for n in 0..GROUPS {
        clouds
            .write_frame(frame(n * 100_000, vec![n as u8; CLOUD]))
            .unwrap();
    }
    let _tracks = (doc.finish().unwrap(), clouds.finish().unwrap());

    let counting = Arc::new(Counting::default());
    let session = Session {
        store: counting.clone(),
        root: Path::from("run"),
    };
    assert!(session.empty("ros").await.unwrap());
    let writer = Producer::new(
        session.broadcast("ros"),
        broadcast.consume(),
        Default::default(),
    );
    let finisher = writer.finisher();
    let stored = async {
        // A finish asked before the recorder lists the tracks records nothing.
        while objects(&counting.inner, "points").await.is_empty()
            || objects(&counting.inner, "catalog").await.is_empty()
        {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
        finisher.finish();
    };
    tokio::join!(writer.run(), stored).0.unwrap();
    assert!(!session.empty("ros").await.unwrap(), "refused by record");
    counting.gets.lock().unwrap().clear();

    let replay = replay(session, ENCODED_BYTES).await.unwrap();
    let ros = replay.origin.consume().request("ros", None).await.unwrap();
    replay
        .serve(async {
            let all = track::Subscription::default()
                .with_ranges([track::Range::ALL.with_order(track::Order::Ascending)]);
            let mut reader = ros.track("t/points")?.subscribe(all).await?.ordered();
            for n in 0..GROUPS {
                let mut group = reader.next_group().await?.unwrap();
                let frame = group.read_frame().await?.unwrap();
                assert_eq!(frame.payload, vec![n as u8; CLOUD]);
            }
            assert!(reader.next_group().await?.is_none());
            Ok(())
        })
        .await
        .unwrap();

    let clouds = objects(&counting.inner, "points").await;
    assert_eq!(clouds.len(), 1, "one object should hold every cloud");
    let gets = counting.gets.lock().unwrap();
    assert_eq!(gets.get(&clouds[0]), Some(&1), "{gets:?}");
}

const TOPICS: [&str; 2] = ["/cloud/left", "/cloud/right"];
const SAMPLES: u64 = 8;
const SAMPLE: usize = 256 * 1024;
const FIRST_OBJECT: &str = "/0000000000000000000-0000000000000000000";

/// Record two topics with a sample every `period` microseconds.
async fn record_clouds(session: &Session, store: &InMemory, period: u64) -> Result<()> {
    let mut schemas = moq_ros_dds::SchemaCatalog::new();
    schemas.insert_msg("std_msgs/msg/UInt32", "uint32 data\n")?;
    let mut doc = crate::initial_catalog(None, Vec::new());
    doc.types = schemas.catalog_types_for(["std_msgs/msg/UInt32"])?;
    doc.clock = Some(moq_ros_dds::CatalogClock { unix_origin_us: 0 });
    for name in TOPICS {
        doc.topics.push(moq_ros_dds::CatalogTopic {
            name: name.into(),
            type_name: doc.types[0].type_name.clone(),
            type_hash: doc.types[0].type_hash.clone(),
            qos_profile: "volatile".into(),
            publishable: false,
        });
    }
    let broadcast = broadcast::Info::new().produce();
    let info = track::Info::default()
        .with_timescale(Timescale::MICRO)
        .with_max_age(None);
    let frame = |us, payload: Vec<u8>| Frame::new(Timestamp::from_micros(us).unwrap(), payload);
    let mut finished = Vec::new();
    for (name, payload) in [
        ("catalog", serde_json::to_vec(&doc)?),
        (
            "lease",
            serde_json::to_vec(&serde_json::json!({
                "broadcast_identity": "robot", "lease_epoch": 0, "owner": 0, "rank": 0,
                "estop": false, "estop_rank": 0, "changed_at": 0, "ttl_ms": 1000
            }))?,
        ),
    ] {
        let mut track = broadcast.create_track(name, info.clone()).unwrap();
        track.write_frame(frame(0, payload))?;
        finished.push(track.finish()?);
    }
    for name in TOPICS {
        let mut track = broadcast
            .create_track(topic_track_name(name), info.clone())
            .unwrap();
        for n in 0..SAMPLES {
            let mut payload = vec![n as u8; SAMPLE];
            payload[..4].copy_from_slice(&[0, 1, 0, 0]);
            track.write_frame(frame(n * period, payload))?;
        }
        finished.push(track.finish()?);
    }
    let writer = Producer::new(
        session.broadcast("ros"),
        broadcast.consume(),
        Default::default(),
    );
    let finisher = writer.finisher();
    let stored = async {
        for track in ["catalog", "lease", "left", "right"] {
            while objects(store, track).await.is_empty() {
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        }
        finisher.finish();
    };
    tokio::join!(writer.run(), stored).0?;
    Ok(())
}

async fn recording(period: u64, together: bool) -> Result<Arc<Counting>> {
    let store = Arc::new(Counting {
        together: together.then(|| ("cloud", tokio::sync::Barrier::new(TOPICS.len()))),
        ..Default::default()
    });
    let session = Session {
        store: store.clone(),
        root: Path::from("run"),
    };
    record_clouds(&session, &store.inner, period).await?;
    Ok(store)
}

/// Export both topics through a cache of this size. Returns how often each of
/// their objects was downloaded once the recording was open, which alone reads
/// the newest object of every track.
async fn export_clouds(store: Arc<Counting>, cache: usize) -> Result<Vec<usize>> {
    let session = Session {
        store: store.clone(),
        root: Path::from("run"),
    };
    let clouds = objects(&store.inner, "cloud").await;
    let replay = replay(session, cache as u32).await?;
    store.gets.lock().unwrap().clear();
    let dir = tempfile::tempdir()?;
    let out = dir.path().join("clouds.mcap");
    let origin = replay.origin.consume();
    let shelf = Some(replay.shelf.clone());
    replay
        .serve(export::write(origin, None, shelf, out.clone(), None, false))
        .await?;
    let bytes = std::fs::read(&out)?;
    let messages = ::mcap::MessageStream::new(&bytes)?.count();
    assert_eq!(messages, 1 + TOPICS.len() * SAMPLES as usize);
    let gets = store.gets.lock().unwrap();
    Ok(clouds
        .iter()
        .map(|path| gets.get(path).copied().unwrap_or_default())
        .collect())
}

// Either topic's first download waits for the other's, so reading one topic at
// a time hangs.
#[tokio::test]
async fn stored_topics_that_fit_the_cache_are_read_together() -> Result<()> {
    let store = recording(1_000_000, true).await?;
    let export = export_clouds(store, 8 * SAMPLES as usize * SAMPLE);
    let gets = tokio::time::timeout(Duration::from_secs(10), export)
        .await
        .context("stored topics were read one at a time")??;
    assert!(gets.len() > TOPICS.len(), "one object each: {gets:?}");
    assert!(gets.iter().all(|&n| n <= 1), "{gets:?}");
    Ok(())
}

// The cache holds one of the two objects, so topics read together would evict
// each other's for every sample.
#[tokio::test]
async fn stored_topics_too_large_to_share_the_cache_take_turns() -> Result<()> {
    let store = recording(100_000, false).await?;
    let object = SAMPLES as usize * SAMPLE;
    let gets = export_clouds(store, object + object / 2).await?;
    assert_eq!(gets.len(), TOPICS.len(), "one object each");
    assert!(gets.iter().all(|&n| n <= 1), "{gets:?}");
    Ok(())
}

#[tokio::test]
async fn a_track_with_no_listing_reads_alone() -> Result<()> {
    let session = Session {
        store: Arc::new(InMemory::new()),
        root: Path::from("run"),
    };
    let shelf = Shelf::new(session, 1024);
    let alone = shelf.reserve("ros", "t/unlisted").await?;
    assert_eq!(shelf.room.available_permits(), 0);
    drop(alone);
    assert_eq!(shelf.room.available_permits(), 1024);
    Ok(())
}

/// The media objects stored for a track, without its `.info` and end markers.
async fn objects(store: &InMemory, track: &str) -> Vec<String> {
    let listed: Vec<ObjectMeta> = store.list(None).try_collect().await.unwrap();
    listed
        .into_iter()
        .filter(|meta| !meta.location.filename().unwrap().contains(".info"))
        .filter(|meta| !meta.location.filename().unwrap().contains("end"))
        .map(|meta| meta.location.to_string())
        .filter(|path| path.contains(track))
        .collect()
}

#[test]
fn only_provider_environment_reaches_store_builders() {
    for key in [
        "AWS_REGION",
        "GOOGLE_SERVICE_ACCOUNT",
        "AZURE_STORAGE_ACCOUNT",
        "OBJECT_STORE_USE_EMULATOR",
    ] {
        assert!(provider_key(key));
    }
    for key in [
        "BUCKET",
        "ENDPOINT",
        "ALLOW_HTTP",
        "MOQ_TOKEN",
        "AWSOME",
        "NOT_AWS_REGION",
    ] {
        assert!(!provider_key(key));
    }
}

#[tokio::test]
async fn concurrent_full_gets_share_even_uncacheable_objects() {
    let store = Arc::new(Counting {
        gate: Some(tokio::sync::Notify::new()),
        ..Default::default()
    });
    let path = Path::from("ros/points/0");
    let gate = store.gate.as_ref().unwrap();
    let cache = cache::Cached::new(store.clone(), 0);
    for exists in [false, true] {
        if exists {
            store.put(&path, b"object".as_slice().into()).await.unwrap();
        }
        let mut reads: Vec<_> = (0..16).map(|_| Box::pin(cache.get(&path))).collect();
        for read in &mut reads {
            assert!(futures_util::poll!(read).is_pending());
        }
        // Losing the first caller must not cancel everyone else's download.
        drop(reads.remove(0));
        assert_eq!(store.gets.lock().unwrap()[path.as_ref()], 1);
        gate.notify_waiters();
        for read in reads {
            let result = read.await;
            if exists {
                assert_eq!(result.unwrap().bytes().await.unwrap(), b"object".as_slice());
            } else {
                assert!(matches!(result, Err(object_store::Error::NotFound { .. })));
            }
        }
        assert_eq!(store.gets.lock().unwrap().remove(path.as_ref()), Some(1));
    }
    // Cancelling the only waiter must release the old request.
    let mut cancelled = Box::pin(cache.get(&path));
    assert!(futures_util::poll!(&mut cancelled).is_pending());
    drop(cancelled);
    gate.notify_one();
    cache.get(&path).await.unwrap();
    assert_eq!(store.gets.lock().unwrap()[path.as_ref()], 2);
}
