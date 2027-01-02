use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ptr;

struct FailAlloc;
thread_local! { static FAIL_ALLOCATIONS: Cell<bool> = const { Cell::new(false) }; }
unsafe impl GlobalAlloc for FailAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if FAIL_ALLOCATIONS.with(Cell::get) {
            ptr::null_mut()
        } else {
            unsafe { System.alloc(layout) }
        }
    }
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) }
    }
}
#[global_allocator]
static ALLOCATOR: FailAlloc = FailAlloc;

pub fn without_heap<T>(f: impl FnOnce() -> T) -> T {
    FAIL_ALLOCATIONS.set(true);
    let result = f();
    FAIL_ALLOCATIONS.set(false);
    result
}
