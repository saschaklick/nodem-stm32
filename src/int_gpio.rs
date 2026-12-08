//! VM gpio on the Black Pill's pins. Pin number = 16 * port + bit (PA0 = 0,
//! PB0 = 16, PC13 = 45), so a "port" of the masked functions (VMAtom::BITS =
//! 16 pins) is exactly one STM32 GPIO port: 0 = A, 1 = B, 2 = C.
//!
//! Pins the board itself uses are not available: USB (PA11/PA12), SWD
//! (PA13/PA14), the iLED data line (PA7), the OLED/I2C bus (PB6/PB7), the
//! UART (PA2/PA3) and the TFT (PB12-PB15, PA8 and PA9). On port C only PC13 - the on-board LED - is usable; PC14
//! and PC15 carry the RTC crystal.

use crate::errors::msg;
use nodem_rs::virtmach::{RuntimeError, VMAtom, VirtMach, interrupts::periph::NAME};

use crate::regs::{self, rd, wr, GPIO_BASE};

pub const ALLOWED: [u16; 3] = [
    !((1 << 2) | (1 << 3) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 11) | (1 << 12) | (1 << 13) | (1 << 14)),
    !((1 << 6) | (1 << 7) | (1 << 12) | (1 << 13) | (1 << 14) | (1 << 15)),
    1 << 13,
];

#[derive(Default)]
pub struct Gpio;

impl Gpio {
    pub fn allowed(pin: VMAtom) -> bool {
        let Ok(pin) = u32::try_from(pin) else { return false };
        let (port, bit) = ((pin / 16) as usize, pin % 16);
        port < ALLOWED.len() && ALLOWED[port] & (1 << bit) != 0
    }

    fn split(pin: u32) -> (usize, u32) {
        (GPIO_BASE[(pin / 16) as usize], pin % 16)
    }

    /// Mode: 0 input, 1 push-pull output, 2 open-drain output.
    fn setup(pin: u32, mode: VMAtom) {
        let (base, bit) = Self::split(pin);
        regs::modify(regs::RCC_AHB1ENR, 0, 1 << (pin / 16));
        regs::modify(base + regs::GPIO_OTYPER, 1 << bit, ((mode == 2) as u32) << bit);
        regs::modify(base + regs::GPIO_OSPEEDR, 3 << (bit * 2), 2 << (bit * 2));
        let moder = if mode == 0 { 0 } else { 1 };
        regs::modify(base + regs::GPIO_MODER, 3 << (bit * 2), moder << (bit * 2));
    }

    /// Pull: 0 none, 1 pull-up, 2 pull-down.
    fn pull(pin: u32, pull: VMAtom) {
        let (base, bit) = Self::split(pin);
        regs::modify(regs::RCC_AHB1ENR, 0, 1 << (pin / 16));
        regs::modify(base + regs::GPIO_PUPDR, 3 << (bit * 2), (pull as u32) << (bit * 2));
    }

    fn write(pin: u32, high: bool) {
        let (base, bit) = Self::split(pin);
        wr(base + regs::GPIO_BSRR, 1 << (if high { bit } else { bit + 16 }));
    }

    fn read(pin: u32) -> bool {
        let (base, bit) = Self::split(pin);
        rd(base + regs::GPIO_IDR) & (1 << bit) != 0
    }

    fn output_level(pin: u32) -> bool {
        let (base, bit) = Self::split(pin);
        rd(base + regs::GPIO_ODR) & (1 << bit) != 0
    }

    pub fn call(&mut self, vm: &mut VirtMach, op: VMAtom) {
        match op {
            // 0 setup(pin, mode), 1 pull(pin, pull), 2 write(pin, level),
            // 3 high(pin), 4 low(pin), 5 toggle(pin), 6 read(pin) -> level
            0..=6 => {
                let pin = vm.stack_pop();
                let value = if op <= 2 { vm.stack_pop() } else { 0 };
                let message = if !Self::allowed(pin) {
                    Some(msg::PIN_RANGE)
                } else if op <= 1 && !(0..=2).contains(&value) {
                    Some(msg::MODE_PULL)
                } else {
                    None
                };
                if let Some(message) = message {
                    if op == 6 {
                        vm.stack_push(0);
                    }
                    vm.error = RuntimeError::InterruptError(NAME, op, message);
                    return;
                }
                let pin = pin as u32;
                match op {
                    0 => Self::setup(pin, value),
                    1 => Self::pull(pin, value),
                    2 => Self::write(pin, value != 0),
                    3 => Self::write(pin, true),
                    4 => Self::write(pin, false),
                    5 => Self::write(pin, !Self::output_level(pin)),
                    _ => vm.stack_push(Self::read(pin) as VMAtom),
                }
            }
            // 10 write_port(port, mask, values), 11 read_port(port, mask) -> values
            10 | 11 => {
                let (port, mask) = (vm.stack_pop(), vm.stack_pop());
                let values = if op == 10 { vm.stack_pop() } else { 0 };
                let Some(&allowed) = usize::try_from(port).ok().and_then(|p| ALLOWED.get(p)) else {
                    if op == 11 {
                        vm.stack_push(0);
                    }
                    vm.error = RuntimeError::InterruptError(NAME, op, msg::PORT_RANGE);
                    return;
                };
                let bits = mask as u16 & allowed;
                let first = port as u32 * 16;
                let mut read: u16 = 0;
                for bit in (0..16u32).filter(|bit| bits & (1 << bit) != 0) {
                    if op == 10 {
                        Self::write(first + bit, values as u16 & (1 << bit) != 0);
                    } else if Self::read(first + bit) {
                        read |= 1 << bit;
                    }
                }
                if op == 11 {
                    vm.stack_push(read as VMAtom);
                }
            }
            _ => vm.error = RuntimeError::UnimplementedInterruptFunc(NAME, op),
        }
    }
}
