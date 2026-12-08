//! nodem for the STM32F411 "Black Pill".
//!
//! Everything talks over the USB serial port: the nodem-rs command protocol
//! (page/xml/pkg uploads, "#..." admin commands). The nodem DOM is rendered
//! into a framebuffer that the "oled" (SSD1306/SH1106 on I2C), "tft" (colour
//! ST77xx/ILI9xxx on SPI) and "iled" (WS2812 chain on SPI+DMA) drivers show. No wifi, no cloud.
//!
//! Pins:
//! * PA11/PA12  USB D-/D+
//! * PB6/PB7    I2C1 SCL/SDA - the OLED (VM i2c port 0 shares the bus)
//! * PA7        SPI1 MOSI - iLED data
//! * PB12-PB15, PA8  SPI2 + CS/DC/RST - the colour TFT (see `tft`)
//! * PA2/PA3    USART2 TX/RX - VM uart port 1
//! * PB4/PB5/PB0/PB1  TIM3 CH1-4 - VM pwm
//! * most others  VM gpio (see `int_gpio`)
#![no_std]
#![no_main]

extern crate alloc;

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use core::mem::MaybeUninit;

use cortex_m_rt::entry;
use embedded_alloc::LlffHeap as Heap;
use nodem_rs::runtime::{Env, Runtime};
use nodem_rs::virtmach::interrupts::periph;
use stm32f4xx_hal::i2c::{DutyCycle, Mode};
use stm32f4xx_hal::otg_fs::USB;
use stm32f4xx_hal::watchdog::IndependentWatchdog;
use stm32f4xx_hal::{pac, prelude::*};

mod bus;
mod clock;
mod control;
mod driver;
mod errors;
mod global;
mod iled;
mod int_gpio;
mod int_i2c;
mod int_periph;
mod int_pwm;
mod int_uart;
mod logger;
mod nodem;
mod oled;
mod panic;
mod pkg;
mod regs;
mod store;
mod sync;
mod sys;
mod tft;
mod time;
mod usb;

use control::CommandListener;
use global::Global;

#[global_allocator]
pub static HEAP: Heap = Heap::empty();

/// RAM given to the allocator: the DOM runtime and VM, the framebuffer
/// (width x height x 2 bytes in the rgb555 pixel format), the iLED frame
/// buffer. The rest of the 128K is statics and the stack.
const HEAP_SIZE: usize = 72 * 1024;

/// How long the boot status overlay stays up.
const STATUS_OVERLAY_MS: u32 = 5000;

#[entry]
fn main() -> ! {
    {
        static mut HEAP_MEM: [MaybeUninit<u8>; HEAP_SIZE] = [MaybeUninit::uninit(); HEAP_SIZE];
        unsafe { HEAP.init(core::ptr::addr_of_mut!(HEAP_MEM) as usize, HEAP_SIZE) };
    }

    let dp = pac::Peripherals::take().unwrap();
    let cp = cortex_m::Peripherals::take().unwrap();

    // 25 MHz crystal -> 96 MHz core; the PLL's second output makes the exact
    // 48 MHz USB needs.
    let rcc = dp.RCC.constrain();
    let clocks = rcc
        .cfgr
        .use_hse(25.MHz())
        .sysclk(96.MHz())
        .hclk(96.MHz())
        .pclk1(48.MHz())
        .pclk2(96.MHz())
        .require_pll48clk()
        .freeze();

    clock::init(cp.SYST, clocks.hclk().raw());
    logger::init();
    let last_panic = panic::take();
    if let Some(p) = &last_panic {
        log::error!("previous run panicked: {p}");
    }

    let gpioa = dp.GPIOA.split();
    let gpiob = dp.GPIOB.split();
    let _gpioc = dp.GPIOC.split(); // just enables the port's clock (PC13 = LED)

    store::init(dp.FLASH);

    let i2c = dp.I2C1.i2c(
        (
            gpiob.pb6.into_alternate_open_drain().internal_pull_up(true),
            gpiob.pb7.into_alternate_open_drain().internal_pull_up(true),
        ),
        Mode::Fast { frequency: 400.kHz(), duty_cycle: DutyCycle::Ratio2to1 },
        &clocks,
    );
    bus::init(i2c);

    usb::init(USB::new(
        (dp.OTG_FS_GLOBAL, dp.OTG_FS_DEVICE, dp.OTG_FS_PWRCLK),
        (gpioa.pa11, gpioa.pa12),
        &clocks,
    ));

    // A hung peripheral (a stuck I2C bus) resets the chip instead of hanging
    // it. Flash erases (up to ~2 s) stay well within this.
    let mut watchdog = IndependentWatchdog::new(dp.IWDG);
    watchdog.start(6000.millis());

    // The drivers' fixed buffers are allocated before the nodem framebuffer,
    // which then takes what is left (see `Global::new`). After a panic the
    // framebuffer starts at its smallest and no pkg is loaded: whatever went
    // wrong is not repeated, and the port stays reachable to fix it.
    let safe = last_panic.is_some();
    let iled_config = iled::read_iled_config();
    let mut iled = iled::Iled::new(iled_config);
    let tft_config = tft::read_tft_config();
    let drivers_reserve = if tft_config.is_some() { tft::BUFFER_BYTES } else { 0 };
    let mut g = Global::new(nodem::read_nodem_config(), drivers_reserve, safe);
    g.oled_config = oled::read_oled_config();
    g.iled_config = Some(iled_config);
    g.tft_config = tft_config;
    g.runtime.set_vm_interrupt(time::INDEX, Box::new(time::Time));
    g.runtime.set_vm_interrupt(periph::INDEX as usize, Box::new(int_periph::Periph::default()));
    g.runtime.vm_gate = Some(time::gate);

    let mut listener = CommandListener::new();
    listener.last_panic = last_panic;
    let mut oled = oled::Oled::default();
    let mut tft = tft::Tft::default();

    // The first frame loads nodem-rs's built-in system package; only then
    // can the stored one be loaded on top, and the last page restored.
    g.runtime.run();
    if safe {
        log::warn!("safe mode after a panic: no pkg loaded");
    } else if pkg::load(&mut g) {
        restore_last_page(&mut g);
    }

    let boot = clock::millis();
    let mut next_frame = clock::millis();

    loop {
        watchdog.feed();
        logger::pump();

        serial_step(&mut g, &mut listener);

        if clock::reached(next_frame) {
            frame(&mut g, boot);
            next_frame = clock::millis().wrapping_add(time::period_ms());
        }

        oled.step(&mut g);
        iled.step(&mut g);
        tft.step(&mut g);
    }
}

/// Re-runs the last "page=<n>" line, as if it had come in over the port.
fn restore_last_page(g: &mut Global) {
    let Some(page) = store::get_string(nodem::NVS_KEY_LAST_PAGE) else { return };
    let mut listener = CommandListener::new();
    let mut response = String::new();
    let command = format!("page={page}\n");
    let _ = g.runtime.process_command(command.as_bytes(), &mut response, &mut listener);
    log::info!("restored {}: {}", command.trim(), response.trim());
}

/// Reads what the host sent and runs the complete command lines in it.
fn serial_step(g: &mut Global, listener: &mut CommandListener) {
    // Bounded, so a flood of input can't starve the other tasks.
    for _ in 0..16 {
        if g.command_buf_pos >= g.command_buf.len() {
            usb::write(b"uart.2\r\n");
            g.command_buf_pos = 0;
        }

        let pos = g.command_buf_pos;
        let end = (pos + 64).min(g.command_buf.len());
        let n = usb::read(&mut g.command_buf[pos..end]);
        if n == 0 {
            return;
        }
        // From now on the port speaks the command protocol only.
        logger::disable();
        g.command_buf_pos += n;

        listener.update_status(g);
        let pos = g.command_buf_pos;
        let (consumed, result) = g.runtime.process_command(&g.command_buf[..pos], &mut usb::Writer, listener);

        if let Some(nodem_config) = listener.take_nodem_config() {
            g.resize_display(nodem_config);
        }
        if let Some(oled_config) = listener.take_oled_config() {
            g.oled_config = oled_config;
        }
        if let Some(tft_config) = listener.take_tft_config() {
            g.tft_config = tft_config;
        }
        if let Some(iled_config) = listener.take_iled_config() {
            g.iled_config = iled_config;
        }
        if listener.take_pkg_updated() {
            g.pkg_reload = true;
        }
        listener.take_stat_reported();

        match result {
            Ok(()) => {
                g.command_buf.copy_within(consumed..pos, 0);
                g.command_buf_pos = pos - consumed;
            }
            Err(_) => {
                usb::write(b"uart.1\r\n");
            }
        }

        if listener.take_restart() {
            // Let the reply reach the host first.
            let start = clock::millis();
            while usb::tx_pending() > 0 && clock::millis().wrapping_sub(start) < 200 {}
            usb::disconnect();
            clock::delay_ms(300);
            sys::reset();
        }
    }
}

/// One frame of the nodem runtime: the status overlay, a (re)load of a freshly
/// uploaded pkg, and `Env::run` itself, which renders into the framebuffer.
fn frame(g: &mut Global, boot: u32) {
    if core::mem::take(&mut g.pkg_reload) {
        pkg::load(g);
    }

    let show_status = clock::millis().wrapping_sub(boot) < STATUS_OVERLAY_MS;
    let message = show_status.then(|| format!("{}{{br}}{}", global::SysStatus, g.oled_status));
    set_status_message(&mut g.runtime, message);

    g.runtime.run();
    g.mark_display_dirty_if_changed();
}

/// Points `runtime.status_message` at `message`, but only swaps in a new
/// string when the text actually changed. `Env::status_message` borrows a
/// `&'static str`, so each new message is leaked into one and the previous
/// one freed here once `runtime` no longer points at it.
fn set_status_message(runtime: &mut Env<'static>, message: Option<String>) {
    if runtime.status_message == message.as_deref() {
        return;
    }

    let old = core::mem::replace(&mut runtime.status_message, message.map(|m| &*Box::leak(m.into_boxed_str())));

    if let Some(old) = old {
        // SAFETY: every `status_message` is set only here, from a
        // `Box::leak`ed `Box<str>`, and `runtime` - its sole holder - has just
        // been pointed elsewhere, so nothing else still references it.
        drop(unsafe { Box::from_raw(old as *const str as *mut str) });
    }
}
