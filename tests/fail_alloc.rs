use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ptr;

struct FailAlloc;

thread_local! {
    static DENY: Cell<bool> = const { Cell::new(false) };
    static FAIL_AT: Cell<usize> = const { Cell::new(usize::MAX) };
    static ATTEMPTS: Cell<usize> = const { Cell::new(0) };
    pub static LIVE: Cell<isize> = const { Cell::new(0) };
    pub static PEAK: Cell<isize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for FailAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let attempt = ATTEMPTS.get();
        ATTEMPTS.set(attempt.saturating_add(1));
        if DENY.get() || attempt == FAIL_AT.get() {
            return ptr::null_mut();
        }
        let pointer = unsafe { System.alloc(layout) };
        if !pointer.is_null() {
            LIVE.set(LIVE.get() + layout.size() as isize);
            PEAK.set(PEAK.get().max(LIVE.get()));
        }
        pointer
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        LIVE.set(LIVE.get() - layout.size() as isize);
        unsafe { System.dealloc(pointer, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: FailAlloc = FailAlloc;

pub fn without_heap<T>(f: impl FnOnce() -> T) -> T {
    let previous = DENY.replace(true);
    let result = f();
    DENY.set(previous);
    result
}

/// Fail each allocation in turn and verify that the call leaves no live bytes.
pub fn sweep<T: PartialEq + std::fmt::Debug>(name: &str, call: impl Fn() -> T, rejected: T) -> T {
    ATTEMPTS.set(0);
    let success = call();
    let attempts = ATTEMPTS.get();
    assert!(attempts > 0, "{name}");
    let live = LIVE.get();
    for failure in 0..attempts {
        ATTEMPTS.set(0);
        FAIL_AT.set(failure);
        let result = call();
        FAIL_AT.set(usize::MAX);
        assert_eq!(result, rejected, "{name} allocation {failure}");
        assert_eq!(LIVE.get(), live, "{name} leaked at allocation {failure}");
    }
    success
}

#[test]
fn allocation_sweep_and_heap_denial_are_distinct() {
    let reserve = || Vec::<u8>::new().try_reserve_exact(1).is_ok();
    assert_eq!(
        sweep("reserve", || u8::from(reserve()) + u8::from(reserve()), 1),
        2
    );
    assert_eq!(without_heap(|| (reserve(), reserve())), (false, false));
}
