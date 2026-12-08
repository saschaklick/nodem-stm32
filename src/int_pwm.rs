//! VM pwm on TIM3 (one timer, so one shared frequency): four outputs on
//! PB4 (CH1), PB5 (CH2), PB0 (CH3) and PB1 (CH4) - pins 20, 21, 16 and 17 in
//! the gpio numbering of `int_gpio`.

use crate::errors::msg;
use nodem_rs::virtmach::{RuntimeError, VMAtom, VirtMach, interrupts::periph::NAME};

use crate::int_gpio::Gpio;
use crate::regs::{self, rd, wr};

const TIM3: usize = 0x4000_0400;
const CR1: usize = TIM3;
const EGR: usize = TIM3 + 0x14;
const CCMR1: usize = TIM3 + 0x18;
const CCMR2: usize = TIM3 + 0x1C;
const CCER: usize = TIM3 + 0x20;
const PSC: usize = TIM3 + 0x28;
const ARR: usize = TIM3 + 0x2C;
const CCR: [usize; 4] = [TIM3 + 0x34, TIM3 + 0x38, TIM3 + 0x3C, TIM3 + 0x40];

/// TIM3 input clock: APB1 (48 MHz) is divided, so the timers get twice that.
const TIMER_CLOCK: u64 = 96_000_000;
/// Duty cycles are kept as fractions of this.
const FULL: u64 = 1 << 16;

/// Pin numbers of channels 1..=4 and the port-B pin they sit on.
const PINS: [u32; 4] = [20, 21, 16, 17];

pub struct Pwm {
    active: [bool; 4],
    duty: [u64; 4],
    frequency: u32,
    arr: u32,
}

impl Default for Pwm {
    fn default() -> Self {
        Self { active: [false; 4], duty: [0; 4], frequency: 0, arr: 0 }
    }
}

impl Pwm {
    fn channel(pin: u32) -> Option<usize> {
        PINS.iter().position(|&p| p == pin)
    }

    fn apply(&self, channel: usize) {
        wr(CCR[channel], (self.duty[channel] * (self.arr as u64 + 1) / FULL) as u32);
    }

    /// Programs the timer for `frequency` Hz; returns the frequency reached.
    fn set_frequency(&mut self, frequency: u32) -> u32 {
        regs::modify(regs::RCC_APB1ENR, 0, 1 << 1); // TIM3
        let total = (TIMER_CLOCK / frequency as u64).max(2);
        let psc = (total - 1) / 65536; // arr must fit 16 bits
        let arr = total / (psc + 1) - 1;
        if psc > 0xFFFF || arr == 0 {
            return 0;
        }
        wr(PSC, psc as u32);
        wr(ARR, arr as u32);
        self.arr = arr as u32;
        self.frequency = (TIMER_CLOCK / ((psc + 1) * (arr + 1))) as u32;
        // ARPE, counter enabled; UG loads the new prescaler right away.
        wr(CR1, (1 << 7) | 1);
        wr(EGR, 1);
        for ch in (0..4).filter(|&c| self.active[c]) {
            self.apply(ch);
        }
        self.frequency
    }

    fn enable_channel(&mut self, channel: usize) {
        let pin = PINS[channel] % 16;
        regs::gpio_alternate(1, pin, 2, false);
        // PWM mode 1 (OCxM = 110) with preload (OCxPE).
        let (reg, shift) = if channel < 2 { (CCMR1, channel as u32 * 8) } else { (CCMR2, (channel as u32 - 2) * 8) };
        regs::modify(reg, 0xFF << shift, (0x68) << shift);
        regs::modify(CCER, 0, 1 << (channel * 4));
        self.active[channel] = true;
    }

    fn disable_channel(&mut self, channel: usize) {
        regs::modify(CCER, 1 << (channel * 4), 0);
        self.active[channel] = false;
        // Back to a plain output driven low.
        let pin = PINS[channel];
        let (base, bit) = (regs::GPIO_BASE[1], pin % 16);
        wr(base + regs::GPIO_BSRR, 1 << (bit + 16));
        regs::modify(base + regs::GPIO_MODER, 3 << (bit * 2), 1 << (bit * 2));
    }

    pub fn call(&mut self, vm: &mut VirtMach, op: VMAtom) {
        // 0 setup(pin, frequency_hz) -> frequency reached (0: failed)
        // 1 duty(pin, value, max)    2 pulse(pin, microseconds)    3 stop(pin)
        let pin = vm.stack_pop();
        let returns = (op == 0) as usize;
        let channel = u32::try_from(pin).ok().and_then(Self::channel);
        let valid = Gpio::allowed(pin) && channel.is_some() && matches!(op, 0..=3);
        let Some(channel) = channel.filter(|_| valid) else {
            if matches!(op, 0..=3) {
                for _ in 0..[1, 2, 1, 0][op as usize] {
                    vm.stack_pop();
                }
            }
            for _ in 0..returns {
                vm.stack_push(0);
            }
            vm.error = if matches!(op, 0..=3) { RuntimeError::InterruptError(NAME, op, msg::PWM_PIN) } else { RuntimeError::UnimplementedInterruptFunc(NAME, op) };
            return;
        };

        match op {
            0 => {
                let frequency = vm.stack_pop();
                if frequency <= 0 {
                    vm.stack_push(0);
                    vm.error = RuntimeError::InterruptError(NAME, op, msg::FREQUENCY);
                    return;
                }
                let reached = self.set_frequency(frequency as u32);
                if reached == 0 {
                    vm.stack_push(0);
                    return;
                }
                if !self.active[channel] {
                    self.duty[channel] = 0;
                    self.apply(channel);
                    self.enable_channel(channel);
                }
                vm.stack_push(reached.min(VMAtom::MAX as u32) as VMAtom);
            }
            1 | 2 => {
                let value = vm.stack_pop();
                let max = if op == 1 { vm.stack_pop() } else { 0 };
                if !self.active[channel] || value < 0 || (op == 1 && max <= 0) {
                    vm.error = RuntimeError::InterruptError(NAME, op, msg::PWM_PIN);
                    return;
                }
                self.duty[channel] = if op == 1 {
                    (value.min(max) as u64 * FULL) / max as u64
                } else {
                    (value as u64 * self.frequency as u64 * FULL / 1_000_000).min(FULL)
                };
                self.apply(channel);
            }
            _ => {
                if self.active[channel] {
                    self.disable_channel(channel);
                } else {
                    vm.error = RuntimeError::InterruptError(NAME, op, msg::PWM_PIN);
                }
            }
        }
        let _ = rd(CR1);
    }
}
