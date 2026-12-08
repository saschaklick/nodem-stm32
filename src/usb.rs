//! USB CDC-ACM serial port - the firmware's only link to the outside.
//!
//! The USB device is serviced entirely from the OTG_FS interrupt, so slow
//! things in the main loop (I2C transfers to the OLED, flash erases) never
//! make the port miss a deadline. The main loop talks to it through two ring
//! buffers: `read` takes bytes the host sent, `write` queues bytes for it.

use core::cell::RefCell;
use core::fmt;
use core::sync::atomic::{AtomicBool, Ordering::Relaxed};

use cortex_m::peripheral::NVIC;
use critical_section::Mutex;
use heapless::Deque;
use stm32f4xx_hal::otg_fs::{UsbBus, USB};
use stm32f4xx_hal::pac::{self, interrupt};
use usb_device::class_prelude::UsbBusAllocator;
use usb_device::prelude::*;
use usbd_serial::SerialPort;

use crate::clock;

const RX_LEN: usize = 1024;
const TX_LEN: usize = 2048;
/// How long a `write` waits for the host to drain the queue before it gives
/// up and drops the data (nobody has the port open).
const WRITE_TIMEOUT_MS: u32 = 100;
/// After a write timed out, further writes are dropped at once for this long.
const STALL_HOLDOFF_MS: u32 = 2000;

static mut EP_MEMORY: [u32; 1024] = [0; 1024];
static mut BUS: Option<UsbBusAllocator<UsbBus<USB>>> = None;

struct Port {
    dev: UsbDevice<'static, UsbBus<USB>>,
    serial: SerialPort<'static, UsbBus<USB>>,
}

static PORT: Mutex<RefCell<Option<Port>>> = Mutex::new(RefCell::new(None));
static RX: Mutex<RefCell<Deque<u8, RX_LEN>>> = Mutex::new(RefCell::new(Deque::new()));
static TX: Mutex<RefCell<Deque<u8, TX_LEN>>> = Mutex::new(RefCell::new(Deque::new()));
static CONFIGURED: AtomicBool = AtomicBool::new(false);
static DTR: AtomicBool = AtomicBool::new(false);
static mut STALLED_UNTIL: Option<u32> = None;

/// Serial number from the 96-bit factory unique ID (hex, 24 chars).
fn serial_number() -> &'static str {
    static mut BUF: [u8; 24] = [0; 24];
    // SAFETY: called once from init; the UID registers are always readable.
    unsafe {
        let buf = &mut *core::ptr::addr_of_mut!(BUF);
        let uid = 0x1FFF_7A10 as *const u32;
        for w in 0..3 {
            let v = core::ptr::read_volatile(uid.add(w));
            for n in 0..8 {
                let d = ((v >> (28 - 4 * n)) & 0xf) as u8;
                buf[w * 8 + n] = if d < 10 { b'0' + d } else { b'A' + d - 10 };
            }
        }
        core::str::from_utf8_unchecked(buf)
    }
}

pub fn init(usb: USB) {
    // SAFETY: called once, before the interrupt is enabled.
    let bus = unsafe {
        let bus = &mut *core::ptr::addr_of_mut!(BUS);
        bus.insert(UsbBus::new(usb, &mut *core::ptr::addr_of_mut!(EP_MEMORY)))
    };

    let serial = SerialPort::new(bus);
    let dev = UsbDeviceBuilder::new(bus, UsbVidPid(0x16c0, 0x27dd))
        .device_class(usbd_serial::USB_CLASS_CDC)
        .strings(&[StringDescriptors::default()
            .manufacturer("nodem")
            .product("nodem STM32F411")
            .serial_number(serial_number())])
        .unwrap()
        .build();

    critical_section::with(|cs| *PORT.borrow_ref_mut(cs) = Some(Port { dev, serial }));
    unsafe { NVIC::unmask(pac::Interrupt::OTG_FS) };
}

/// Drops the D+ pull-up (OTG_FS DCTL.SDIS), so the host sees the device
/// disconnect, and stops servicing the port. Called before a reset: without
/// it the host may not notice the device went away for the few ms the reset
/// takes, and never enumerates it again.
pub fn disconnect() {
    const OTG_FS_DCTL: usize = 0x5000_0804;
    NVIC::mask(pac::Interrupt::OTG_FS);
    crate::regs::modify(OTG_FS_DCTL, 0, 1 << 1); // SDIS
}

#[interrupt]
fn OTG_FS() {
    service();
}

/// One round of USB housekeeping: poll the device, move received bytes into
/// `RX`, and queued bytes from `TX` into the endpoint.
fn service() {
    critical_section::with(|cs| {
        let mut port = PORT.borrow_ref_mut(cs);
        let Some(Port { dev, serial }) = port.as_mut() else { return };

        dev.poll(&mut [serial]);
        CONFIGURED.store(dev.state() == UsbDeviceState::Configured, Relaxed);
        DTR.store(serial.dtr(), Relaxed);

        let mut rx = RX.borrow_ref_mut(cs);
        let mut buf = [0u8; 64];
        // Leave data in the endpoint (the host gets NAKs) while RX is full.
        while rx.capacity() - rx.len() >= buf.len() {
            match serial.read(&mut buf) {
                Ok(n) if n > 0 => buf[..n].iter().for_each(|&b| {
                    let _ = rx.push_back(b);
                }),
                _ => break,
            }
        }
        // ...but then the "packet received" interrupt would stay asserted and
        // fire again the moment this handler returns, starving the main loop
        // that has to make room. Mask the interrupt until `read` has.
        if rx.capacity() - rx.len() < buf.len() {
            NVIC::mask(pac::Interrupt::OTG_FS);
        }

        let mut tx = TX.borrow_ref_mut(cs);
        while let Some(&b) = tx.front() {
            // usbd-serial buffers internally; write one byte at a time into
            // it only as far as it accepts them.
            match serial.write(&[b]) {
                Ok(1) => {
                    tx.pop_front();
                }
                _ => break,
            }
        }
        let _ = serial.flush();
    });
}

fn kick() {
    NVIC::pend(pac::Interrupt::OTG_FS);
}

/// Whether a host has the port open.
pub fn connected() -> bool {
    CONFIGURED.load(Relaxed) && DTR.load(Relaxed)
}

/// Moves received bytes into `buf`, returns how many.
pub fn read(buf: &mut [u8]) -> usize {
    let n = critical_section::with(|cs| {
        let mut rx = RX.borrow_ref_mut(cs);
        let mut n = 0;
        while n < buf.len() {
            match rx.pop_front() {
                Some(b) => {
                    buf[n] = b;
                    n += 1;
                }
                None => break,
            }
        }
        n
    });
    if n > 0 {
        // Room in RX again: let the interrupt take what NAKed in the meantime.
        unsafe { NVIC::unmask(pac::Interrupt::OTG_FS) };
        kick();
    }
    n
}

/// Queues `data` for the host. Waits while the queue is full, but gives up
/// (dropping the rest) if the host stops reading - i.e. nobody has the port
/// open - so the firmware never hangs on a missing terminal.
pub fn write(data: &[u8]) {
    if !CONFIGURED.load(Relaxed) {
        return;
    }
    // SAFETY: main-loop context only.
    let stalled = unsafe { &mut *core::ptr::addr_of_mut!(STALLED_UNTIL) };
    if let Some(until) = *stalled {
        if !clock::reached(until) {
            return;
        }
        *stalled = None;
    }

    let mut data = data;
    let mut waited_since = clock::millis();
    while !data.is_empty() {
        let pushed = critical_section::with(|cs| {
            let mut tx = TX.borrow_ref_mut(cs);
            let n = (tx.capacity() - tx.len()).min(data.len());
            data[..n].iter().for_each(|&b| {
                let _ = tx.push_back(b);
            });
            n
        });
        kick();
        if pushed > 0 {
            data = &data[pushed..];
            waited_since = clock::millis();
        } else if clock::millis().wrapping_sub(waited_since) > WRITE_TIMEOUT_MS {
            *stalled = Some(clock::millis().wrapping_add(STALL_HOLDOFF_MS));
            return;
        }
    }
}

/// Bytes still waiting to go out.
pub fn tx_pending() -> usize {
    critical_section::with(|cs| TX.borrow_ref(cs).len())
}

/// `fmt::Write` over `write`, for `Runtime::process_command`'s responses.
pub struct Writer;

impl fmt::Write for Writer {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        write(s.as_bytes());
        Ok(())
    }
}
