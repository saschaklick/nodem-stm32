//! A cell for state that is only ever touched from the main loop (never from
//! an interrupt handler) - the single thread of this firmware's application
//! code - without paying for a critical section on every access.

use core::cell::UnsafeCell;

pub struct MainCell<T>(UnsafeCell<T>);

// SAFETY: only used from thread (main loop) context on this single-core MCU;
// nothing in an interrupt handler may touch a `MainCell`.
unsafe impl<T> Sync for MainCell<T> {}

impl<T> MainCell<T> {
    pub const fn new(value: T) -> Self {
        Self(UnsafeCell::new(value))
    }

    /// # Safety
    /// Main-loop context only, and the returned reference must not be held
    /// across another call to `get` on the same cell.
    #[allow(clippy::mut_from_ref)]
    pub unsafe fn get(&self) -> &mut T {
        unsafe { &mut *self.0.get() }
    }
}
