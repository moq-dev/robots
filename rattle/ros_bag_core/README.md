# Recording and playback decisions

The caller supplies clocks, the current pool counters and the state of the
exact archive key under its lock. No IO, allocation or clock access occurs
in this crate. The MoQ pool charges every track, including live edges,
cameras and lease history. Resizing reclaims evictable groups synchronously.
An open camera group can keep usage above target until the next keyframe
replaces it. The monitor checks again on the next charge. Disabling history
leaves protected live traffic alone.

The cache driver interns paths to nonzero slot numbers and owns the
payloads and weak references. Start with `cache` and a vector of `vacant`
slots including a sentinel at zero. Under the cache lock, `read` updates
recency on a hit, joins a ticket or starts a new GET. Apply `complete`
on success, repeating after each requested eviction. Oversize results
remain shareable until the last caller drops its reference. Call `release`
for that ticket on last drop, cancellation or failed weak upgrade. Reuse
a slot only when `release` returns true or an eviction sets `recycle`.
A late drop of an expired ticket cannot cancel a newer GET.

For playback, start with the earliest volatile or video header, falling
back to the lease only for a recording with no such headers. Feed the
earliest remaining header to `observe` with its track's first time in this
activity and whether it already contributed a leftover. Promotion resets
these markers and reconsiders that same header. Sample the topic request
time before waiting for track info and reuse the camera position that
selected the capture. When `full_history` is true, subscribe to all retained
groups in ascending order. Otherwise seek to the group spanning the shared
playhead and add the earlier range returned by `include_before`, if any.

<!-- proven -->
| Claim | Evidence |
| --- | --- |
| All calls terminate without panicking or allocating. | **Proven** on MIR with `total`, `never_panics` and `no_more`. |
| After resize, history keeps its positive target if pinned bytes fit and drops to zero exactly when they exceed it. | **Proven** by `history_target` for the supplied pinned count. Pool reclamation at the next keyframe and live delivery after disabling history are **tested**. |
| Accepted insertions charge exactly the new weight and fit the cache. Oversize misses preserve usage. | **Proven** by `complete`. Victim choice, sharing and cancellation are **tested** against a seeded recency list and through the object store. |
| Playback never promotes across a gap of 60 seconds or less. Successful positions equal epoch plus elapsed time. Only volatile readers within four seconds can request skipped samples. | **Proven** by `observe`, `position` and `include_before`. Sparse-track selection and late joins are **tested**. |
| Full history is selected exactly for cameras and volatile topics at the epoch with no skipped silence. | **Proven** by `full_history`. Delivery of one-tick opening groups despite delayed track info is **tested**. |
