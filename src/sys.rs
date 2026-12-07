//! Chip-level odds and ends: internal temperature sensor, reset.

use crate::regs::{self, rd, wr};

const ADC1: usize = 0x4001_2000;
const ADC_SR: usize = ADC1;
const ADC_CR2: usize = ADC1 + 0x08;
const ADC_SMPR1: usize = ADC1 + 0x0C;
const ADC_SQR1: usize = ADC1 + 0x2C;
const ADC_SQR3: usize = ADC1 + 0x34;
const ADC_DR: usize = ADC1 + 0x4C;
const ADC_CCR: usize = 0x4001_2304;

/// Core temperature in °C from the internal sensor (ADC1 channel 18), using
/// the typical values of the datasheet (0.76 V at 25 °C, 2.5 mV/°C) - good
/// to a few degrees, which is what that sensor is. `None` if the conversion
/// doesn't complete.
pub fn core_temp() -> Option<f32> {
    regs::modify(regs::RCC_APB2ENR, 0, 1 << 8); // ADC1
    regs::modify(ADC_CCR, 0, 1 << 23); // TSVREFE
    wr(ADC_CR2, 1); // ADON
    wr(ADC_SMPR1, 7 << 24); // channel 18: 480 cycles
    wr(ADC_SQR1, 0); // one conversion
    wr(ADC_SQR3, 18);
    // The sensor needs a few microseconds to start up after ADON.
    for _ in 0..2000 {
        cortex_m::asm::nop();
    }
    regs::modify(ADC_CR2, 0, 1 << 30); // SWSTART
    let mut spins = 0u32;
    while rd(ADC_SR) & (1 << 1) == 0 {
        spins += 1;
        if spins > 100_000 {
            return None;
        }
    }
    let raw = rd(ADC_DR) & 0xFFF;
    let volts = raw as f32 * 3.3 / 4095.0;
    Some((volts - 0.76) / 0.0025 + 25.0)
}

pub fn reset() -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}
