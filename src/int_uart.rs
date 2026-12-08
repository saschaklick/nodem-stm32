//! VM uart on port 1: USART2 (PA2 = TX, PA3 = RX). Port 0 would be the one
//! the serial protocol runs on, which here is the USB port - not
//! reachable from the VM.
//!
//! Both directions go through 256-byte ring buffers served by the USART2
//! interrupt, so neither a slow main loop nor a slow baud rate loses bytes.

use core::cell::RefCell;

use alloc::vec;
use alloc::vec::Vec;
use critical_section::Mutex;
use heapless::Deque;
use crate::errors::msg;
use nodem_rs::virtmach::{RuntimeError, VMAtom, VirtMach, interrupts::periph::NAME};
use stm32f4xx_hal::pac::{self, interrupt};

use crate::int_periph::{mem_range, string_bytes};
use crate::regs::{self, rd, wr};

const PORT: i16 = 1;
const BUFFER: usize = 256;

const USART2: usize = 0x4000_4400;
const SR: usize = USART2;
const DR: usize = USART2 + 0x04;
const BRR: usize = USART2 + 0x08;
const CR1: usize = USART2 + 0x0C;
const CR2: usize = USART2 + 0x10;
const APB1_HZ: u32 = 48_000_000;

static RX: Mutex<RefCell<Deque<u8, BUFFER>>> = Mutex::new(RefCell::new(Deque::new()));
static TX: Mutex<RefCell<Deque<u8, BUFFER>>> = Mutex::new(RefCell::new(Deque::new()));
static READY: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

#[interrupt]
fn USART2() {
    let sr = rd(SR);
    // RXNE (also reading DR clears an overrun)
    if sr & ((1 << 5) | (1 << 3)) != 0 {
        let byte = rd(DR) as u8;
        if sr & (1 << 5) != 0 {
            critical_section::with(|cs| {
                let _ = RX.borrow_ref_mut(cs).push_back(byte);
            });
        }
    }
    // TXE
    if sr & (1 << 7) != 0 && rd(CR1) & (1 << 7) != 0 {
        let next = critical_section::with(|cs| TX.borrow_ref_mut(cs).pop_front());
        match next {
            Some(b) => wr(DR, b as u32),
            None => regs::modify(CR1, 1 << 7, 0), // nothing left: TXEIE off
        }
    }
}

#[derive(Default)]
pub struct Uart;

impl Uart {
    fn ready(port: VMAtom) -> bool {
        port == PORT && READY.load(core::sync::atomic::Ordering::Relaxed)
    }

    fn available() -> usize {
        critical_section::with(|cs| RX.borrow_ref(cs).len())
    }

    fn free() -> usize {
        critical_section::with(|cs| BUFFER - TX.borrow_ref(cs).len())
    }

    fn read(buf: &mut [u8]) -> usize {
        critical_section::with(|cs| {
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
        })
    }

    fn write(bytes: &[u8]) -> usize {
        let n = critical_section::with(|cs| {
            let mut tx = TX.borrow_ref_mut(cs);
            let n = bytes.len().min(BUFFER - tx.len());
            bytes[..n].iter().for_each(|&b| {
                let _ = tx.push_back(b);
            });
            n
        });
        if n > 0 {
            regs::modify(CR1, 0, 1 << 7); // TXEIE: the interrupt starts sending
        }
        n
    }

    /// `baud` is the baud rate divided by 10 (so it fits 16-bit atoms);
    /// `config`: bits 0-1 data bits (8 - n), bits 2-3 parity (0 none, 1 even,
    /// 2 odd), bit 4 two stop bits.
    fn setup(baud: VMAtom, config: VMAtom) -> bool {
        let data_bits = 8 - (config & 3);
        let parity = (config >> 2) & 3;
        if baud <= 0 || parity == 3 {
            return false;
        }
        // The USART's word is 8 or 9 bits *including* parity.
        let (m, pce) = match (data_bits, parity) {
            (8, 0) => (0, 0),
            (8, _) => (1, 1),
            (7, 1 | 2) => (0, 1),
            _ => return false,
        };
        let baud = baud as u32 * 10;

        regs::modify(regs::RCC_APB1ENR, 0, 1 << 17); // USART2
        regs::gpio_alternate(0, 2, 7, false);
        regs::gpio_alternate(0, 3, 7, false);

        wr(CR1, 0);
        wr(BRR, (APB1_HZ + baud / 2) / baud);
        wr(CR2, if config & 16 != 0 { 2 << 12 } else { 0 });
        // UE | RXNEIE | TE | RE, M, PCE, PS (1 = odd)
        let ps = (parity == 2) as u32;
        wr(CR1, (1 << 13) | (1 << 5) | (1 << 3) | (1 << 2) | (m << 12) | (pce << 10) | (ps << 9));

        critical_section::with(|cs| {
            RX.borrow_ref_mut(cs).clear();
            TX.borrow_ref_mut(cs).clear();
        });
        unsafe { cortex_m::peripheral::NVIC::unmask(pac::Interrupt::USART2) };
        READY.store(true, core::sync::atomic::Ordering::Relaxed);
        true
    }

    pub fn call(&mut self, vm: &mut VirtMach, op: VMAtom) {
        let port = vm.stack_pop();
        // (arguments, return values)
        let (args, returns) = match op {
            0 => (2, 0),  // setup(port, baud, config)
            1 => (0, 1),  // available(port)
            2 => (0, 1),  // read_byte(port) -> byte, -1 if none
            3 => (1, 0),  // write_byte(port, byte)
            4 => (0, 1),  // write_available(port)
            10 => (2, 1), // read_str(port, string, max)
            11 => (2, 1), // read_mem(port, address, max)
            12 => (3, 1), // write_str(port, string, start, length)
            13 => (2, 1), // write_mem(port, address, length)
            _ => {
                vm.error = RuntimeError::UnimplementedInterruptFunc(NAME, op);
                return;
            }
        };
        let mut a = [0i32; 3];
        for slot in a.iter_mut().take(args) {
            *slot = vm.stack_pop() as i32;
        }
        // Pushes the (zero) return values; the error is set by the caller
        // or, for `mem_range`/`string_bytes`, by them.
        let abort = |vm: &mut VirtMach| {
            for _ in 0..returns {
                vm.stack_push(0);
            }
        };
        let fail = |vm: &mut VirtMach, message: &'static str| {
            abort(vm);
            vm.error = RuntimeError::InterruptError(NAME, op, message);
        };
        if op == 0 && port != PORT {
            return fail(vm, msg::UART_PORT);
        }
        if op != 0 && !Self::ready(port) {
            return fail(vm, if port == PORT { msg::NOT_SETUP_CALLED } else { msg::UART_PORT });
        }

        match op {
            0 => {
                if !Self::setup(a[0] as VMAtom, a[1] as VMAtom) {
                    vm.error = RuntimeError::InterruptError(NAME, op, msg::BAUD_CONFIG);
                }
            }
            1 => vm.stack_push(Self::available().min(VMAtom::MAX as usize) as VMAtom),
            2 => {
                let mut byte = [0u8; 1];
                vm.stack_push(if Self::read(&mut byte) == 1 { byte[0] as VMAtom } else { -1 });
            }
            3 => {
                Self::write(&[a[0] as u8]);
            }
            4 => vm.stack_push(Self::free().min(VMAtom::MAX as usize) as VMAtom),
            10 | 11 => {
                if a[1] < 0 {
                    return fail(vm, msg::NEG_LENGTH);
                }
                if op == 10 && !(0..=255).contains(&a[0]) {
                    return fail(vm, msg::INDEX_RANGE);
                }
                let max = (a[1] as usize).min(Self::available());
                let mut buf = vec![0u8; max];
                if op == 11 {
                    let Some(range) = mem_range(vm, op, a[0], max as i32) else { return abort(vm) };
                    let n = Self::read(&mut buf);
                    for (cell, byte) in vm.memory[range].iter_mut().zip(&buf[..n]) {
                        *cell = *byte as VMAtom;
                    }
                    vm.stack_push(n as VMAtom);
                } else {
                    let n = Self::read(&mut buf);
                    vm.set_bin(a[0] as _, &buf[..n]);
                    vm.stack_push(n as VMAtom);
                }
            }
            12 => {
                let Some(bytes) = string_bytes(vm, op, a[0], a[1], a[2]) else { return abort(vm) };
                vm.stack_push(Self::write(&bytes) as VMAtom);
            }
            _ => {
                let Some(range) = mem_range(vm, op, a[0], a[1]) else { return abort(vm) };
                let bytes: Vec<u8> = vm.memory[range].iter().map(|cell| *cell as u8).collect();
                vm.stack_push(Self::write(&bytes) as VMAtom);
            }
        }
    }
}
