//! Panic handler: records where it happened in RAM that survives a reset,
//! then resets the chip. The next boot finds the message (`take`), logs it
//! and shows it once in "#stat" as a "panic,..." line - there's no other way
//! to see a panic on a board without a debug probe attached.

use core::fmt::Write as _;
use core::mem::MaybeUninit;
use core::panic::PanicInfo;

const MAGIC: u32 = 0x5041_4E43; // "PANC"

#[repr(C)]
struct Saved {
    magic: u32,
    len: u8,
    text: [u8; 160],
}

// `.uninit` isn't touched by the startup code, so it keeps its value across a
// software/watchdog reset.
#[link_section = ".uninit.PANIC"]
static mut SAVED: MaybeUninit<Saved> = MaybeUninit::uninit();

struct Buf {
    text: [u8; 160],
    len: usize,
}

impl core::fmt::Write for Buf {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let n = s.len().min(self.text.len() - self.len);
        self.text[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    let mut buf = Buf { text: [0; 160], len: 0 };
    if let Some(loc) = info.location() {
        let _ = write!(buf, "{}:{}: ", loc.file().rsplit('/').next().unwrap_or(""), loc.line());
    }
    let _ = write!(buf, "{}", info.message());
    unsafe {
        let saved = &mut *core::ptr::addr_of_mut!(SAVED);
        saved.write(Saved { magic: MAGIC, len: buf.len as u8, text: buf.text });
    }
    cortex_m::peripheral::SCB::sys_reset()
}

/// Faults (a bad pointer, a stack overflow, an unaligned access...) are
/// recorded the same way, with the program counter that caused them - look it
/// up with `addr2line -e target/thumbv7em-none-eabihf/release/nodem-stm32`.
#[cortex_m_rt::exception]
unsafe fn HardFault(ef: &cortex_m_rt::ExceptionFrame) -> ! {
    let scb = unsafe { &*cortex_m::peripheral::SCB::PTR };
    let mut buf = Buf { text: [0; 160], len: 0 };
    let _ = write!(
        buf,
        "hardfault pc={:#010x} lr={:#010x} cfsr={:#010x} bfar={:#010x} sp-frame={:p}",
        ef.pc(),
        ef.lr(),
        scb.cfsr.read(),
        scb.bfar.read(),
        ef
    );
    unsafe {
        let saved = &mut *core::ptr::addr_of_mut!(SAVED);
        saved.write(Saved { magic: MAGIC, len: buf.len as u8, text: buf.text });
    }
    cortex_m::peripheral::SCB::sys_reset()
}

/// The message of the panic that caused the last reset, once.
pub fn take() -> Option<alloc::string::String> {
    unsafe {
        let saved = &mut *core::ptr::addr_of_mut!(SAVED);
        let s = saved.assume_init_mut();
        if s.magic != MAGIC {
            return None;
        }
        s.magic = 0;
        let text = core::str::from_utf8(&s.text[..(s.len as usize).min(160)]).unwrap_or("?");
        Some(alloc::string::String::from(text))
    }
}
