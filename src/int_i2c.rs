//! VM i2c controller on port 0: I2C1, the bus the OLED sits on.

use alloc::vec;
use alloc::vec::Vec;

use nodem_rs::virtmach::{RuntimeError, VMAtom, VirtMach};

use crate::bus;
use crate::int_periph::{mem_range, string_bytes};

const PORT: i16 = 0;

#[derive(Default)]
pub struct I2c;

fn result(r: Result<(), stm32f4xx_hal::i2c::Error>, count: usize) -> VMAtom {
    match r {
        Ok(()) => count.min(VMAtom::MAX as usize) as VMAtom,
        Err(e) => bus::status_code(&e),
    }
}

fn write(device: i32, bytes: &[u8]) -> VMAtom {
    result(bus::with(|i2c| i2c.write(device as u8, bytes)), bytes.len())
}

fn read(device: i32, buf: &mut [u8]) -> VMAtom {
    result(bus::with(|i2c| i2c.read(device as u8, buf)), buf.len())
}

fn write_read(device: i32, out: &[u8], buf: &mut [u8]) -> VMAtom {
    result(bus::with(|i2c| i2c.write_read(device as u8, out, buf)), buf.len())
}

impl I2c {
    pub fn call(&mut self, vm: &mut VirtMach, op: VMAtom) {
        // (arguments after the port, return values)
        let args = match op {
            0 => 1,  // setup(port, speed_khz)
            1 => 1,  // probe(port, device)
            2 => 2,  // write_byte(port, device, byte)
            3 => 1,  // read_byte(port, device)
            4 => 3,  // write_reg(port, device, reg, value)
            5 => 2,  // read_reg(port, device, reg)
            10 => 3, // write_mem(port, device, address, length)
            11 => 3, // read_mem(port, device, address, length)
            12 => 4, // write_str(port, device, string, start, length)
            13 => 3, // read_str(port, device, string, length)
            14 => 5, // write_read_mem(port, device, w_address, w_length, r_address, r_length)
            _ => {
                vm.error = RuntimeError::UnimplementedInterruptFunc;
                return;
            }
        };
        let port = vm.stack_pop();
        let mut a = [0i32; 5];
        for slot in a.iter_mut().take(args) {
            *slot = vm.stack_pop() as i32;
        }
        let returns = (op != 0) as usize;
        let fail = |vm: &mut VirtMach| {
            for _ in 0..returns {
                vm.stack_push(0);
            }
            vm.error = RuntimeError::InterruptError;
        };
        let bad_device = op != 0 && !(0..=0x7f).contains(&a[0]);
        if port != PORT || bad_device || op == 0 && a[0] <= 0 {
            return fail(vm);
        }
        let device = a[0];

        match op {
            0 => bus::set_speed_khz(a[0] as u32),
            1 => vm.stack_push(write(device, &[])),
            2 => vm.stack_push(write(device, &[a[1] as u8])),
            3 => {
                let mut byte = [0u8; 1];
                let r = read(device, &mut byte);
                vm.stack_push(if r > 0 { byte[0] as VMAtom } else { r });
            }
            4 => {
                let r = write(device, &[a[1] as u8, a[2] as u8]);
                vm.stack_push(if r > 0 { r - 1 } else { r });
            }
            5 => {
                let mut byte = [0u8; 1];
                let r = write_read(device, &[a[1] as u8], &mut byte);
                vm.stack_push(if r > 0 { byte[0] as VMAtom } else { r });
            }
            10 => {
                let Some(range) = mem_range(vm, a[1], a[2]) else { return fail(vm) };
                let bytes: Vec<u8> = vm.memory[range].iter().map(|cell| *cell as u8).collect();
                vm.stack_push(write(device, &bytes));
            }
            11 => {
                let Some(range) = mem_range(vm, a[1], a[2]) else { return fail(vm) };
                let mut buf = vec![0u8; range.len()];
                let r = read(device, &mut buf);
                if r >= 0 {
                    for (cell, byte) in vm.memory[range].iter_mut().zip(&buf) {
                        *cell = *byte as VMAtom;
                    }
                }
                vm.stack_push(r);
            }
            12 => {
                let Some(bytes) = string_bytes(vm, a[1], a[2], a[3]) else { return fail(vm) };
                vm.stack_push(write(device, &bytes));
            }
            13 => {
                if !(0..=255).contains(&a[1]) || a[2] < 0 {
                    return fail(vm);
                }
                let mut buf = vec![0u8; a[2] as usize];
                let r = read(device, &mut buf);
                if r >= 0 {
                    vm.set_bin(a[1] as _, &buf);
                }
                vm.stack_push(r);
            }
            _ => {
                let (Some(src), Some(dest)) = (mem_range(vm, a[1], a[2]), mem_range(vm, a[3], a[4])) else { return fail(vm) };
                let bytes: Vec<u8> = vm.memory[src].iter().map(|cell| *cell as u8).collect();
                let mut buf = vec![0u8; dest.len()];
                let r = write_read(device, &bytes, &mut buf);
                if r >= 0 {
                    for (cell, byte) in vm.memory[dest].iter_mut().zip(&buf) {
                        *cell = *byte as VMAtom;
                    }
                }
                vm.stack_push(r);
            }
        }
    }
}
