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
use moq_ros_rattle::ros_bag_core as policy;
use object_store::{
    CopyOptions, GetOptions, GetResult, GetResultPayload, ListResult, MultipartUpload, ObjectMeta,
    ObjectStore, PutMultipartOptions, PutOptions, PutPayload, PutResult, Result, path::Path,
};
use std::{
    collections::HashMap,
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
        let keys =
            3 * path.as_ref().len() + 2 * size_of::<(Path, usize)>() + size_of::<policy::Slot>();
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

/// Intern exact paths for the core. Only the driver owns bytes and futures.
/// Reuse the slot after the last reader and any resident copy have gone.
#[derive(Debug)]
struct Lru {
    state: policy::Cache,
    keys: HashMap<Path, usize>,
    slots: Vec<policy::Slot>,
    free: Vec<usize>,
    entries: HashMap<usize, (Path, Entry)>,
    downloads: HashMap<u64, Weak<Download>>,
}

fn inconsistent() -> object_store::Error {
    object_store::Error::Generic {
        store: "replay",
        source: "inconsistent cache state".into(),
    }
}

impl Lru {
    fn new(capacity: u64) -> Self {
        Self {
            state: policy::cache(capacity),
            keys: HashMap::new(),
            slots: vec![policy::vacant()], // zero is the list sentinel
            free: Vec::new(),
            entries: HashMap::new(),
            downloads: HashMap::new(),
        }
    }

    fn read(&mut self, path: &Path) -> (usize, policy::Read) {
        let key = if let Some(&key) = self.keys.get(path) {
            key
        } else {
            let key = self.free.pop().unwrap_or_else(|| {
                self.slots.push(policy::vacant());
                self.slots.len() - 1
            });
            self.keys.insert(path.clone(), key);
            key
        };
        (key, policy::read(&mut self.state, &mut self.slots, key))
    }

    fn recycle(&mut self, key: usize, path: &Path) {
        self.keys.remove(path);
        self.free.push(key);
    }

    fn release(&mut self, key: usize, ticket: u64, path: &Path) {
        self.downloads.remove(&ticket);
        if policy::release(&mut self.slots, key, ticket) {
            self.recycle(key, path);
        }
    }

    fn complete(&mut self, key: usize, ticket: u64, path: &Path, entry: &Entry) -> Result<()> {
        let weight = entry.weight(path);
        loop {
            match policy::complete(&mut self.state, &mut self.slots, key, ticket, weight) {
                policy::Admission::Store => {
                    self.entries.insert(key, (path.clone(), entry.clone()));
                    return Ok(());
                }
                policy::Admission::Share => return Ok(()),
                policy::Admission::Evict { key, recycle } => {
                    let (path, _) = self.entries.remove(&key).ok_or_else(inconsistent)?;
                    if recycle {
                        self.recycle(key, &path);
                    }
                }
                policy::Admission::Invalid => return Err(inconsistent()),
            }
        }
    }
}

// Only callers own the shared future. Cancelling one reader keeps the
// download alive for the others, cancelling the last releases even its key.
#[derive(Debug)]
struct Download {
    key: usize,
    ticket: u64,
    path: Path,
    lru: Arc<Mutex<Lru>>,
    fetch: Shared<BoxFuture<'static, Result<Entry, Arc<object_store::Error>>>>,
}

impl Drop for Download {
    fn drop(&mut self) {
        let mut lru = self.lru.lock().unwrap_or_else(PoisonError::into_inner);
        lru.release(self.key, self.ticket, &self.path);
    }
}

impl Download {
    async fn fetch(
        store: Arc<dyn ObjectStore>,
        lru: Arc<Mutex<Lru>>,
        path: Path,
        key: usize,
        ticket: u64,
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
            .complete(key, ticket, &path, &entry)?;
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
            lru: Arc::new(Mutex::new(Lru::new(capacity))),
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
            loop {
                let (key, action) = lru.read(path);
                match action {
                    policy::Read::Hit => {
                        let (_, entry) = lru.entries.get(&key).ok_or_else(inconsistent)?;
                        return Ok(entry.clone().result());
                    }
                    policy::Read::Join(ticket) => {
                        // Never drop the last strong reference under this lock.
                        if let Some(download) = lru.downloads.get(&ticket).and_then(Weak::upgrade) {
                            break download;
                        }
                        // Its destructor is waiting for the lock. Retire this
                        // exact ticket now so a new GET can take its place.
                        lru.release(key, ticket, path);
                    }
                    policy::Read::Fetch(ticket) => {
                        let download = Arc::new(Download {
                            key,
                            ticket,
                            path: path.clone(),
                            lru: self.lru.clone(),
                            fetch: Download::fetch(
                                self.inner.clone(),
                                self.lru.clone(),
                                path.clone(),
                                key,
                                ticket,
                                options,
                            )
                            .map(|result| result.map_err(Arc::new))
                            .boxed()
                            .shared(),
                        });
                        lru.downloads.insert(ticket, Arc::downgrade(&download));
                        break download;
                    }
                    policy::Read::Invalid => return Err(inconsistent()),
                }
            }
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
