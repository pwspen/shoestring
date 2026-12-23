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
        if self.state.load(Relaxed) != FULL
            || self
                .state
                .compare_exchange(FULL, LOCKED, Acquire, Relaxed)
                .is_err()
        {
            return None;
        }
        // SAFETY: FULL implies initialized and the reader now owns LOCKED.
        let value = unsafe { (*self.value.get()).assume_init_read() };
        self.state.store(EMPTY, Release);
        Some(value)
    }
}
