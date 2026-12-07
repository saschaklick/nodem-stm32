//! Millisecond uptime from SysTick, and a busy-wait delay.

use core::sync::atomic::{AtomicU32, Ordering::Relaxed};

use cortex_m::peripheral::{syst::SystClkSource, SYST};
use cortex_m_rt::exception;

static MILLIS: AtomicU32 = AtomicU32::new(0);

/// Starts the 1 kHz tick. `core_hz` is the SysTick (= HCLK) frequency.
pub fn init(mut syst: SYST, core_hz: u32) {
    syst.set_clock_source(SystClkSource::Core);
    syst.set_reload(core_hz / 1000 - 1);
    syst.clear_current();
    syst.enable_counter();
    syst.enable_interrupt();
}

#[exception]
fn SysTick() {
    MILLIS.fetch_add(1, Relaxed);
}

/// Milliseconds since boot, wrapping after ~49 days.
pub fn millis() -> u32 {
    MILLIS.load(Relaxed)
}

/// Whether `deadline` (a `millis()` value) has been reached - wrap-safe.
pub fn reached(deadline: u32) -> bool {
    millis().wrapping_sub(deadline) as i32 >= 0
}

pub fn delay_ms(ms: u32) {
    let start = millis();
    while millis().wrapping_sub(start) < ms {
        cortex_m::asm::nop();
    }
}
