//! The I2C bus (I2C1: PB6 = SCL, PB7 = SDA) the OLED sits on, which the VM's
//! i2c interrupt (port 0) shares. Main-loop context only.

use stm32f4xx_hal::i2c::{Error, I2c, NoAcknowledgeSource};
use stm32f4xx_hal::pac::I2C1;

use crate::regs::{self, rd, wr};
use crate::sync::MainCell;

pub type Bus = I2c<I2C1>;

static BUS: MainCell<Option<Bus>> = MainCell::new(None);

const I2C1_BASE: usize = 0x4000_5400;
const CR1: usize = I2C1_BASE;
const CCR: usize = I2C1_BASE + 0x1C;
const TRISE: usize = I2C1_BASE + 0x20;
const APB1_HZ: u32 = 48_000_000;

pub fn init(bus: Bus) {
    unsafe { *BUS.get() = Some(bus) };
}

/// Runs `f` on the bus. After a failed transfer the bus is released with a
/// STOP condition so the next transfer starts clean.
pub fn with<R>(f: impl FnOnce(&mut Bus) -> Result<R, Error>) -> Result<R, Error> {
    let bus = unsafe { BUS.get().as_mut().expect("bus::init not called") };
    let result = f(bus);
    if result.is_err() {
        regs::modify(CR1, 0, 1 << 9); // STOP
    }
    result
}

/// Changes the bus clock to `khz` (1..=400).
pub fn set_speed_khz(khz: u32) {
    let hz = khz.clamp(1, 400) * 1000;
    let pe = rd(CR1) & 1;
    regs::modify(CR1, 1, 0); // PE off: CCR/TRISE can only change while disabled
    if hz <= 100_000 {
        wr(CCR, (APB1_HZ / (hz * 2)).max(4));
        wr(TRISE, APB1_HZ / 1_000_000 + 1);
    } else {
        // Fast mode, duty 2:1
        wr(CCR, (1 << 15) | (APB1_HZ / (hz * 3)).max(1));
        wr(TRISE, APB1_HZ / 1_000_000 * 300 / 1000 + 1);
    }
    regs::modify(CR1, 0, pe);
}

/// The VM's i2c status codes for a failed transfer: -1 address not
/// acknowledged, -2 data not acknowledged, -3 bus error / arbitration lost,
/// -4 timeout.
pub fn status_code(e: &Error) -> i16 {
    match e {
        Error::NoAcknowledge(NoAcknowledgeSource::Data) => -2,
        Error::NoAcknowledge(_) => -1,
        Error::Timeout => -4,
        _ => -3,
    }
}
