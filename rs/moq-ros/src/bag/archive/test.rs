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

    let replay = replay(session).await.unwrap();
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
