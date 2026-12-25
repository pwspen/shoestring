//! Bounded, nonblocking handoff. A writer never overwrites pending data.
use core::{
    cell::UnsafeCell,
    mem::MaybeUninit,
    sync::atomic::{
        AtomicU8,
        Ordering::{Acquire, Relaxed, Release},
    },
};

const EMPTY: u8 = 0;
const FULL: u8 = 1;
const LOCKED: u8 = 2;
pub struct Slot<T: Copy> {
    state: AtomicU8,
    value: UnsafeCell<MaybeUninit<T>>,
}
// SAFETY: both accessors acquire exclusive ownership by CAS before
// touching the cell. No references escape, including on preemption.
unsafe impl<T: Copy + Send> Sync for Slot<T> {}
impl<T: Copy> Slot<T> {
    pub const fn new() -> Self {
        Self {
            state: AtomicU8::new(EMPTY),
            value: UnsafeCell::new(MaybeUninit::uninit()),
        }
    }
    pub fn empty(&self) -> bool {
        self.state.load(Acquire) == EMPTY
    }
    pub fn send(&self, value: T) -> bool {
        self.send_with(|| value)
    }
    // Construct large snapshots directly in the reserved slot.
    #[inline(always)]
    pub fn send_with(&self, make: impl FnOnce() -> T) -> bool {
        if self
            .state
            .compare_exchange(EMPTY, LOCKED, Acquire, Relaxed)
            .is_err()
        {
            return false;
        }
        // SAFETY: this writer holds LOCKED until it publishes FULL.
        unsafe {
            (*self.value.get()).write(make());
        }
        self.state.store(FULL, Release);
        true
    }
    pub fn take(&self) -> Option<T> {
        self.take_with(|item| item.copied())
    }

    /// Borrow the pending value for this call. A small KEEP or SET then
    /// costs only the fields read, even though RUN carries a full model.
    #[inline(always)]
    pub fn take_with<R>(&self, read: impl FnOnce(Option<&T>) -> R) -> R {
        if self.state.load(Relaxed) != FULL
            || self
                .state
                .compare_exchange(FULL, LOCKED, Acquire, Relaxed)
                .is_err()
        {
            return read(None);
        }
        // SAFETY: FULL implies initialized. LOCKED excludes writers until
        // read returns and its borrow cannot escape through R.
        let result = read(Some(unsafe { (*self.value.get()).assume_init_ref() }));
        self.state.store(EMPTY, Release);
        result
    }
}
