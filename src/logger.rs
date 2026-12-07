//! `log` backend: lines go into a small ring buffer (oldest dropped when
//! full) which `pump` forwards to the serial port while a terminal is open.
//!
//! Like nodem-esp32, logging is switched off for good as soon as the first
//! byte arrives from the host (`disable`): from then on the port speaks the
//! "#..." command protocol only and log lines would corrupt it. A release
//! build doesn't log at all unless `LOG_LEVEL` (off/error/warn/info/debug/
//! trace) is set at build time, e.g. `LOG_LEVEL=info cargo run --release`;
//! a debug build logs at `info` by default. Anything sent to the port while
//! the host's tty is still in its default "cooked, echo" mode is echoed
//! straight back by the host - which is why a quiet release build is the
//! one to use with tools talking the protocol.

use core::cell::RefCell;
use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, Ordering::Relaxed};

use critical_section::Mutex;
use heapless::Deque;

use crate::{clock, usb};

const LOG_LEN: usize = 2048;

static RING: Mutex<RefCell<Deque<u8, LOG_LEN>>> = Mutex::new(RefCell::new(Deque::new()));
static DISABLED: AtomicBool = AtomicBool::new(false);

struct Logger;
static LOGGER: Logger = Logger;

pub fn init() {
    let level = match option_env!("LOG_LEVEL") {
        Some(spec) => spec.trim().parse().unwrap_or(log::LevelFilter::Info),
        None if cfg!(debug_assertions) => log::LevelFilter::Info,
        None => log::LevelFilter::Off,
    };
    if level == log::LevelFilter::Off {
        DISABLED.store(true, Relaxed);
        return;
    }
    let _ = log::set_logger(&LOGGER);
    log::set_max_level(level);
}

pub fn disable() {
    DISABLED.store(true, Relaxed);
    critical_section::with(|cs| RING.borrow_ref_mut(cs).clear());
}

struct Line(heapless::String<160>);
impl core::fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for c in s.chars() {
            let _ = self.0.push(c);
        }
        Ok(())
    }
}

impl log::Log for Logger {
    fn enabled(&self, _: &log::Metadata) -> bool {
        !DISABLED.load(Relaxed)
    }

    fn log(&self, record: &log::Record) {
        if DISABLED.load(Relaxed) {
            return;
        }
        let mut line = Line(heapless::String::new());
        let _ = write!(line, "[{:>8}] {:<5} {}\r\n", clock::millis(), record.level(), record.args());
        critical_section::with(|cs| {
            let mut ring = RING.borrow_ref_mut(cs);
            for b in line.0.bytes() {
                if ring.is_full() {
                    ring.pop_front();
                }
                let _ = ring.push_back(b);
            }
        });
    }

    fn flush(&self) {}
}

/// Forwards buffered log lines to the port, if a terminal is listening.
pub fn pump() {
    if DISABLED.load(Relaxed) || !usb::connected() {
        return;
    }
    let mut chunk = [0u8; 64];
    loop {
        let n = critical_section::with(|cs| {
            let mut ring = RING.borrow_ref_mut(cs);
            let mut n = 0;
            while n < chunk.len() {
                match ring.pop_front() {
                    Some(b) => {
                        chunk[n] = b;
                        n += 1;
                    }
                    None => break,
                }
            }
            n
        });
        if n == 0 {
            break;
        }
        usb::write(&chunk[..n]);
    }
}
