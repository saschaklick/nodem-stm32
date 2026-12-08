//! Raw register access for the few peripherals the firmware drives itself
//! (the iLED SPI+DMA, VM gpio/pwm/uart) - addresses from RM0383.

use core::ptr::{read_volatile, write_volatile};

#[inline(always)]
pub fn rd(addr: usize) -> u32 {
    unsafe { read_volatile(addr as *const u32) }
}

#[inline(always)]
pub fn wr(addr: usize, value: u32) {
    unsafe { write_volatile(addr as *mut u32, value) }
}

/// `*addr = (*addr & !clear) | set`
#[inline(always)]
pub fn modify(addr: usize, clear: u32, set: u32) {
    wr(addr, (rd(addr) & !clear) | set);
}

pub const RCC: usize = 0x4002_3800;
pub const RCC_AHB1ENR: usize = RCC + 0x30;
pub const RCC_APB1ENR: usize = RCC + 0x40;
pub const RCC_APB2ENR: usize = RCC + 0x44;

pub const GPIO_BASE: [usize; 3] = [0x4002_0000, 0x4002_0400, 0x4002_0800];
pub const GPIO_MODER: usize = 0x00;
pub const GPIO_OTYPER: usize = 0x04;
pub const GPIO_OSPEEDR: usize = 0x08;
pub const GPIO_PUPDR: usize = 0x0C;
pub const GPIO_IDR: usize = 0x10;
pub const GPIO_ODR: usize = 0x14;
pub const GPIO_BSRR: usize = 0x18;
pub const GPIO_AFRL: usize = 0x20;
pub const GPIO_AFRH: usize = 0x24;

/// Switches `pin` of GPIO port `port` to a push-pull, high speed output.
pub fn gpio_output(port: usize, pin: u32) {
    let base = GPIO_BASE[port];
    modify(RCC_AHB1ENR, 0, 1 << port);
    modify(base + GPIO_OTYPER, 1 << pin, 0);
    modify(base + GPIO_OSPEEDR, 3 << (pin * 2), 3 << (pin * 2));
    modify(base + GPIO_MODER, 3 << (pin * 2), 1 << (pin * 2));
}

pub fn gpio_write(port: usize, pin: u32, high: bool) {
    wr(GPIO_BASE[port] + GPIO_BSRR, 1 << (if high { pin } else { pin + 16 }));
}

/// Switches `pin` (0..=15) of GPIO port `port` (0 = A, 1 = B, 2 = C) to
/// alternate function `af`, push-pull, high speed.
pub fn gpio_alternate(port: usize, pin: u32, af: u32, open_drain: bool) {
    let base = GPIO_BASE[port];
    modify(RCC_AHB1ENR, 0, 1 << port);
    let afr = base + if pin < 8 { GPIO_AFRL } else { GPIO_AFRH };
    let shift = (pin % 8) * 4;
    modify(afr, 0xF << shift, af << shift);
    modify(base + GPIO_OSPEEDR, 3 << (pin * 2), 3 << (pin * 2));
    modify(base + GPIO_OTYPER, 1 << pin, (open_drain as u32) << pin);
    modify(base + GPIO_MODER, 3 << (pin * 2), 2 << (pin * 2));
}
