use super::*;

#[test]
fn a_panicking_thread_aborts_the_pipeline_instead_of_hanging_it() {
    let slots = Arc::new((
        Mutex::new(Slots {
            in_flight: 1,
            limit: 1,
            aborted: false,
        }),
        Condvar::new(),
    ));
    let guard = AbortOnPanic(Arc::clone(&slots));
    let worker = thread::spawn(move || {
        let _guard = guard;
        panic!("worker failed");
    });
    let state = slots.0.lock().unwrap();
    let state = slots.1.wait_while(state, |s| !s.aborted).unwrap();
    assert!(state.aborted);
    drop(state);
    assert!(worker.join().is_err());
}
