//! A byte-bounded cache of whole archive objects, shared by one replay.
//!
//! moq-archive fetches the whole object for each group it serves. Its own cache
//! divides its bytes into shards and admits no object above a shard's share, so
//! every group of a point cloud object would download that object again.
use futures_util::{
    FutureExt, StreamExt,
    future::{BoxFuture, Shared},
    stream,
    stream::BoxStream,
};
use object_store::{
    CopyOptions, GetOptions, GetResult, GetResultPayload, ListResult, MultipartUpload, ObjectMeta,
    ObjectStore, PutMultipartOptions, PutOptions, PutPayload, PutResult, Result, path::Path,
};
use std::{
    collections::{BTreeMap, HashMap},
    fmt,
    sync::{Arc, Mutex, PoisonError, Weak},
};

#[derive(Clone, Debug)]
struct Entry {
    bytes: bytes::Bytes,
    meta: ObjectMeta,
    attributes: object_store::Attributes,
}

impl Entry {
    /// The payload and its bookkeeping, so many tiny objects stay bounded too.
    fn weight(&self, path: &Path) -> u64 {
        let keys = 3 * path.as_ref().len() + 2 * size_of::<(Path, u64)>();
        (self.bytes.len() + keys + size_of::<Self>()) as u64
    }

    fn result(self) -> GetResult {
        GetResult {
            range: 0..self.bytes.len() as u64,
            payload: GetResultPayload::Stream(
                stream::once(std::future::ready(Ok(self.bytes))).boxed(),
            ),
            meta: self.meta,
            attributes: self.attributes,
            extensions: Default::default(),
        }
    }
}

/// Least recently used order. Playback moves forward, so an object its readers
/// have passed is the one to drop.
#[derive(Debug, Default)]
struct Lru {
    capacity: u64,
    used: u64,
    clock: u64,
    entries: HashMap<Path, (u64, Entry)>,
    order: BTreeMap<u64, Path>,
    downloads: HashMap<Path, Weak<Download>>,
}

impl Lru {
    fn get(&mut self, path: &Path) -> Option<Entry> {
        let (age, entry) = self.entries.get_mut(path)?;
        self.order.remove(age);
        self.clock += 1;
        *age = self.clock;
        self.order.insert(self.clock, path.clone());
        Some(entry.clone())
    }

    fn remove(&mut self, path: &Path) {
        if let Some((age, entry)) = self.entries.remove(path) {
            self.order.remove(&age);
            self.used -= entry.weight(path);
        }
    }

    fn insert(&mut self, path: &Path, entry: Entry) {
        self.remove(path);
        let weight = entry.weight(path);
        // Dropping everything else would not make room for it.
        if weight > self.capacity {
            return;
        }
        while self.used > self.capacity - weight {
            let Some((_, oldest)) = self.order.first_key_value() else {
                break;
            };
            self.remove(&oldest.clone());
        }
        self.clock += 1;
        self.used += weight;
        self.order.insert(self.clock, path.clone());
        self.entries.insert(path.clone(), (self.clock, entry));
    }
}

// Only callers own the shared future. Cancelling one reader keeps the
// download alive for the others, cancelling the last releases even its key.
#[derive(Debug)]
struct Download {
    path: Path,
    lru: Arc<Mutex<Lru>>,
    fetch: Shared<BoxFuture<'static, Result<Entry, Arc<object_store::Error>>>>,
}

impl Drop for Download {
    fn drop(&mut self) {
        let mut lru = self.lru.lock().unwrap_or_else(PoisonError::into_inner);
        // Another request may already have replaced this dead weak reference.
        if lru
            .downloads
            .get(&self.path)
            .is_some_and(|weak| std::ptr::eq(weak.as_ptr(), self))
        {
            lru.downloads.remove(&self.path);
        }
    }
}

impl Download {
    async fn fetch(
        store: Arc<dyn ObjectStore>,
        lru: Arc<Mutex<Lru>>,
        path: Path,
        options: GetOptions,
    ) -> Result<Entry> {
        let result = store.get_opts(&path, options).await?;
        let entry = Entry {
            meta: result.meta.clone(),
            attributes: result.attributes.clone(),
            bytes: result.bytes().await?,
        };
        lru.lock()
            .unwrap_or_else(PoisonError::into_inner)
            .insert(&path, entry.clone());
        Ok(entry)
    }
}

/// Serves repeated full GETs of immutable objects from memory.
#[derive(Debug)]
pub(super) struct Cached {
    inner: Arc<dyn ObjectStore>,
    lru: Arc<Mutex<Lru>>,
}

impl Cached {
    pub(super) fn new(inner: Arc<dyn ObjectStore>, capacity: u64) -> Self {
        Self {
            inner,
            lru: Arc::new(Mutex::new(Lru {
                capacity,
                ..Default::default()
            })),
        }
    }

    fn lru(&self) -> std::sync::MutexGuard<'_, Lru> {
        self.lru.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

impl fmt::Display for Cached {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Cached({})", self.inner)
    }
}

#[async_trait::async_trait]
impl ObjectStore for Cached {
    async fn get_opts(&self, path: &Path, options: GetOptions) -> Result<GetResult> {
        let full = !options.head
            && options.range.is_none()
            && options.version.is_none()
            && options.if_match.is_none()
            && options.if_none_match.is_none()
            && options.if_modified_since.is_none()
            && options.if_unmodified_since.is_none();
        if !full {
            return self.inner.get_opts(path, options).await;
        }
        let download = {
            let mut lru = self.lru();
            if let Some(entry) = lru.get(path) {
                return Ok(entry.result());
            }
            let slot = lru.downloads.entry(path.clone()).or_default();
            slot.upgrade().unwrap_or_else(|| {
                let download = Arc::new(Download {
                    path: path.clone(),
                    lru: self.lru.clone(),
                    fetch: Download::fetch(
                        self.inner.clone(),
                        self.lru.clone(),
                        path.clone(),
                        options,
                    )
                    .map(|result| result.map_err(Arc::new))
                    .boxed()
                    .shared(),
                });
                *slot = Arc::downgrade(&download);
                download
            })
        };
        let result = download.fetch.clone().await;
        drop(download);
        match result {
            Ok(entry) => Ok(entry.result()),
            // Preserve NotFound for archive recovery even when the failure is shared.
            Err(error) => Err(
                Arc::try_unwrap(error).unwrap_or_else(|source| match &*source {
                    object_store::Error::NotFound { path, .. } => object_store::Error::NotFound {
                        path: path.clone(),
                        source: Box::new(source),
                    },
                    _ => object_store::Error::Generic {
                        store: "replay",
                        source: Box::new(source),
                    },
                }),
            ),
        }
    }

    // Replay only reads. Anything that could change an object is refused, so a
    // cached copy cannot go stale through this store.
    async fn put_opts(&self, _: &Path, _: PutPayload, _: PutOptions) -> Result<PutResult> {
        Err(read_only("put_opts"))
    }

    async fn put_multipart_opts(
        &self,
        _: &Path,
        _: PutMultipartOptions,
    ) -> Result<Box<dyn MultipartUpload>> {
        Err(read_only("put_multipart_opts"))
    }

    fn delete_stream(
        &self,
        _: BoxStream<'static, Result<Path>>,
    ) -> BoxStream<'static, Result<Path>> {
        stream::once(std::future::ready(Err(read_only("delete_stream")))).boxed()
    }

    async fn copy_opts(&self, _: &Path, _: &Path, _: CopyOptions) -> Result<()> {
        Err(read_only("copy_opts"))
    }

    fn list(&self, prefix: Option<&Path>) -> BoxStream<'static, Result<ObjectMeta>> {
        self.inner.list(prefix)
    }

    fn list_with_offset(
        &self,
        prefix: Option<&Path>,
        offset: &Path,
    ) -> BoxStream<'static, Result<ObjectMeta>> {
        self.inner.list_with_offset(prefix, offset)
    }

    async fn list_with_delimiter(&self, prefix: Option<&Path>) -> Result<ListResult> {
        self.inner.list_with_delimiter(prefix).await
    }
}

fn read_only(operation: &str) -> object_store::Error {
    object_store::Error::NotImplemented {
        operation: operation.into(),
        implementer: "the replay cache".into(),
    }
}

#[cfg(test)]
mod test;
