//! The VM's "periph" interrupt: gpio, pwm, uart and i2c of the board, each
//! in its own module with the function numbers from virtmach's periph
//! template.

use alloc::vec;
use alloc::vec::Vec;

use nodem_rs::virtmach::{interrupts::{periph, SoftInterrupt}, RuntimeError, VirtMach};

use crate::int_gpio::Gpio;
use crate::int_i2c::I2c;
use crate::int_pwm::Pwm;
use crate::int_uart::Uart;

#[derive(Default)]
pub struct Periph {
    gpio: Gpio,
    pwm: Pwm,
    uart: Uart,
    i2c: I2c,
}

impl SoftInterrupt for Periph {
    fn name(&self) -> &str {
        periph::NAME
    }

    fn call(&mut self, vm: &mut VirtMach) {
        let op = vm.stack_pop();
        match op {
            periph::GPIO..periph::PWM => self.gpio.call(vm, op - periph::GPIO),
            periph::PWM..periph::UART => self.pwm.call(vm, op - periph::PWM),
            periph::UART..periph::I2C => self.uart.call(vm, op - periph::UART),
            periph::I2C.. => self.i2c.call(vm, op - periph::I2C),
            _ => vm.error = RuntimeError::UnimplementedInterruptFunc,
        }
    }
}

/// `length` bytes of string `index` starting at `start` (0-based), sets
/// `InterruptError` and returns `None` if that doesn't fit.
pub fn string_bytes(vm: &mut VirtMach, index: i32, start: i32, length: i32) -> Option<Vec<u8>> {
    if !(0..=255).contains(&index) || start < 0 || length < 0 {
        vm.error = RuntimeError::InterruptError;
        return None;
    }
    let total = vm.copy_bin(index as _, &mut []);
    if vm.error != RuntimeError::NoError {
        return None;
    }
    if start as usize + length as usize > total {
        vm.error = RuntimeError::InterruptError;
        return None;
    }
    let mut buf = vec![0u8; total];
    vm.copy_bin(index as _, &mut buf);
    Some(buf[start as usize..(start + length) as usize].to_vec())
}

/// `length` cells of vm memory from `address`, or `InterruptError`.
pub fn mem_range(vm: &mut VirtMach, address: i32, length: i32) -> Option<core::ops::Range<usize>> {
    if address < 0 || length < 0 || address as usize + length as usize > vm.memory.len() {
        vm.error = RuntimeError::InterruptError;
        return None;
    }
    Some(address as usize..(address + length) as usize)
}
