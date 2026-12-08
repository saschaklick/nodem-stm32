//! Colour TFT over SPI (ST7735, ST7789, ILI9341, ST7796S), as nodem output
//! driver "tft".
//!
//! These controllers share one protocol: 4-wire SPI with a data/command
//! line, a window set with CASET/RASET (0x2A/0x2B) and RGB565 pixels
//! streamed after RAMWR (0x2C). They differ in their init sequence, the
//! panel's offset into display RAM and the default MADCTL/inversion, which
//! is what `TftChip` holds.
//!
//! Pins (SPI2, transmit only; PB14 is the SPI's unused MISO pin, used as DC):
//! * PB13  SCK
//! * PB15  MOSI (SDA/DIN on the panel)
//! * PB14  DC (data/command)
//! * PB12  CS (tie low on the panel if it has none; still driven here)
//! * PA8   RST
//! * PA9   backlight (BL/BLK), PWM from TIM1 CH2 - `TftConfig::brightness`
//!
//! A full frame can't be held as RGB565 (240x240 alone is 115 KB), so a
//! refresh renders the framebuffer through `DriverView` in bands of a few
//! rows into two small buffers: one is sent by DMA (DMA1 stream 4) while the
//! other is rendered. A refresh runs start to finish within one `step`, so
//! the whole frame always comes from one state of the framebuffer; the USB
//! port is serviced from an interrupt and is not held up by it.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

use crate::clock;
use crate::driver::{DriverKind, DriverView};
use crate::global::{try_zeroed, Global, Rgb, DISPLAY_BUFFER_TFT};
use crate::regs::{self, rd, wr};
use crate::store;

pub(crate) const NVS_KEY_CONFIG: &str = "drivers/tft";
pub(crate) const NVS_VALUE_MAX_LEN: usize = 48;

// --- chips ------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TftChip {
    St7735,
    St7789,
    Ili9341,
    St7796,
}

/// MADCTL bits.
const MADCTL_MY: u8 = 0x80;
const MADCTL_MX: u8 = 0x40;
const MADCTL_BGR: u8 = 0x08;

/// One step of an init sequence: command, its data bytes, delay after it.
type Step = (u8, &'static [u8], u16);

const SWRESET: u8 = 0x01;
const SLPOUT: u8 = 0x11;
const NORON: u8 = 0x13;
const INVOFF: u8 = 0x20;
const INVON: u8 = 0x21;
const DISPOFF: u8 = 0x28;
const DISPON: u8 = 0x29;
const CASET: u8 = 0x2A;
const RASET: u8 = 0x2B;
const RAMWR: u8 = 0x2C;
const MADCTL: u8 = 0x36;
const COLMOD: u8 = 0x3A;

// The sequences below leave out MADCTL and the inversion command; `Display::init`
// sends those, as configured, right after the chip's own steps.

const ST7735_INIT: &[Step] = &[
    (SWRESET, &[], 150),
    (SLPOUT, &[], 120),
    (0xB1, &[0x01, 0x2C, 0x2D], 0),
    (0xB2, &[0x01, 0x2C, 0x2D], 0),
    (0xB3, &[0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D], 0),
    (0xB4, &[0x07], 0),
    (0xC0, &[0xA2, 0x02, 0x84], 0),
    (0xC1, &[0xC5], 0),
    (0xC2, &[0x0A, 0x00], 0),
    (0xC3, &[0x8A, 0x2A], 0),
    (0xC4, &[0x8A, 0xEE], 0),
    (0xC5, &[0x0E], 0),
    (COLMOD, &[0x05], 0),
    (0xE0, &[0x02, 0x1C, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2D, 0x29, 0x25, 0x2B, 0x39, 0x00, 0x01, 0x03, 0x10], 0),
    (0xE1, &[0x03, 0x1D, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D, 0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00, 0x02, 0x10], 0),
    (NORON, &[], 10),
];

const ST7789_INIT: &[Step] = &[
    (SWRESET, &[], 150),
    (SLPOUT, &[], 120),
    (COLMOD, &[0x55], 0),
    (0xB2, &[0x0C, 0x0C, 0x00, 0x33, 0x33], 0),
    (0xB7, &[0x35], 0),
    (0xBB, &[0x19], 0),
    (0xC0, &[0x2C], 0),
    (0xC2, &[0x01], 0),
    (0xC3, &[0x12], 0),
    (0xC4, &[0x20], 0),
    (0xC6, &[0x0F], 0),
    (0xD0, &[0xA4, 0xA1], 0),
    (0xE0, &[0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F, 0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23], 0),
    (0xE1, &[0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F, 0x44, 0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23], 0),
    (NORON, &[], 10),
];

const ILI9341_INIT: &[Step] = &[
    (SWRESET, &[], 150),
    (0xCF, &[0x00, 0xC1, 0x30], 0),
    (0xED, &[0x64, 0x03, 0x12, 0x81], 0),
    (0xE8, &[0x85, 0x00, 0x78], 0),
    (0xCB, &[0x39, 0x2C, 0x00, 0x34, 0x02], 0),
    (0xF7, &[0x20], 0),
    (0xEA, &[0x00, 0x00], 0),
    (0xC0, &[0x23], 0),
    (0xC1, &[0x10], 0),
    (0xC5, &[0x3E, 0x28], 0),
    (0xC7, &[0x86], 0),
    (COLMOD, &[0x55], 0),
    (0xB1, &[0x00, 0x18], 0),
    (0xB6, &[0x08, 0x82, 0x27], 0),
    (0xF2, &[0x00], 0),
    (0x26, &[0x01], 0),
    (0xE0, &[0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1, 0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00], 0),
    (0xE1, &[0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1, 0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F], 0),
    (SLPOUT, &[], 120),
];

const ST7796_INIT: &[Step] = &[
    (SWRESET, &[], 150),
    (SLPOUT, &[], 120),
    (0xF0, &[0xC3], 0), // command set enable
    (0xF0, &[0x96], 0),
    (COLMOD, &[0x55], 0),
    (0xB4, &[0x01], 0), // 1-dot inversion
    (0xB6, &[0x80, 0x02, 0x3B], 0),
    (0xE8, &[0x40, 0x8A, 0x00, 0x00, 0x29, 0x19, 0xA5, 0x33], 0),
    (0xC1, &[0x06], 0),
    (0xC2, &[0xA7], 0),
    (0xC5, &[0x18], 0),
    (0xE0, &[0xF0, 0x09, 0x0B, 0x06, 0x04, 0x15, 0x2F, 0x54, 0x42, 0x3C, 0x17, 0x14, 0x18, 0x1B], 0),
    (0xE1, &[0xE0, 0x09, 0x0B, 0x06, 0x04, 0x03, 0x2B, 0x43, 0x42, 0x3B, 0x16, 0x14, 0x17, 0x1B], 0),
    (0xF0, &[0x3C], 0),
    (0xF0, &[0x69], 0),
];

impl TftChip {
    pub(crate) fn from_name(s: &str) -> Option<Self> {
        match s {
            "st7735" => Some(Self::St7735),
            "st7789" => Some(Self::St7789),
            "ili9341" => Some(Self::Ili9341),
            "st7796" => Some(Self::St7796),
            _ => None,
        }
    }

    pub(crate) fn name(self) -> &'static str {
        match self {
            Self::St7735 => "st7735",
            Self::St7789 => "st7789",
            Self::Ili9341 => "ili9341",
            Self::St7796 => "st7796",
        }
    }

    /// The panel sizes (native, portrait) the chip is accepted with.
    fn sizes(self) -> &'static [(u16, u16)] {
        match self {
            Self::St7735 => &[(128, 160), (128, 128), (80, 160)],
            Self::St7789 => &[(240, 240), (240, 320), (135, 240), (170, 320)],
            Self::Ili9341 => &[(240, 320)],
            Self::St7796 => &[(320, 480)],
        }
    }

    /// The controller's display RAM, in columns x rows.
    fn ram_size(self) -> (u16, u16) {
        match self {
            Self::St7735 => (132, 162),
            Self::St7789 => (240, 320),
            Self::Ili9341 => (240, 320),
            Self::St7796 => (320, 480),
        }
    }

    /// Where a panel of this size starts in display RAM.
    fn ram_offset(self, width: u16, height: u16) -> (u16, u16) {
        match (self, width, height) {
            (Self::St7735, 128, 128) => (2, 3),
            // The usual red/black tab 128x160 starts at 0,0; the green tab at
            // 2,1 - set that with the config's x/y.
            (Self::St7735, 80, 160) => (26, 1),
            (Self::St7789, 135, 240) => (52, 40),
            (Self::St7789, 170, 320) => (35, 0),
            _ => (0, 0),
        }
    }

    /// MADCTL of the chip's usual panels; `TftFlags` toggle bits of it.
    fn madctl(self) -> u8 {
        match self {
            // Adafruit's black/red tab: MX | MY | BGR.
            Self::St7735 => MADCTL_MX | MADCTL_MY | MADCTL_BGR,
            Self::St7789 => 0,
            Self::Ili9341 | Self::St7796 => MADCTL_MX | MADCTL_BGR,
        }
    }

    /// Whether the usual panels need the inversion on.
    fn inverted(self, width: u16, height: u16) -> bool {
        self == Self::St7789 || (self == Self::St7735 && (width, height) == (80, 160))
    }

    /// The SPI clock the chip takes, in Hz (the nearest rate at or below
    /// `SPI_CLOCK_HZ / 2^n` is used).
    fn max_hz(self) -> u32 {
        match self {
            Self::St7735 => 12_000_000,
            _ => 24_000_000,
        }
    }

    /// Whether the chip is clocked in SPI mode 3 (clock idles high) - the
    /// ST7789 wants that, notably on modules with no CS pin (CS tied low).
    fn spi_mode3(self) -> bool {
        self == Self::St7789
    }

    fn init_steps(self) -> &'static [Step] {
        match self {
            Self::St7735 => ST7735_INIT,
            Self::St7789 => ST7789_INIT,
            Self::Ili9341 => ILI9341_INIT,
            Self::St7796 => ST7796_INIT,
        }
    }
}

// --- config -----------------------------------------------------------------

/// Toggles of the chip's defaults: `i` inversion, `b` red/blue order, `x` / `y`
/// mirroring along a panel axis. Wrong colours are nearly always `i` and/or
/// `b`; a mirrored picture `x` / `y`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct TftFlags {
    pub invert: bool,
    pub bgr: bool,
    pub mirror_x: bool,
    pub mirror_y: bool,
    /// `t`: show a test pattern (colour bars, a white border, a red square
    /// in the top left corner) instead of nodem's output.
    pub test: bool,
    /// `f`: smooth (bilinear) scaling of the framebuffer instead of
    /// repeating pixels, where the mapping scales it up.
    pub smooth: bool,
}

impl TftFlags {
    fn parse(s: &str) -> Result<Self, ()> {
        let mut f = Self::default();
        for c in s.chars() {
            let flag = match c {
                'i' => &mut f.invert,
                'b' => &mut f.bgr,
                'x' => &mut f.mirror_x,
                'y' => &mut f.mirror_y,
                't' => &mut f.test,
                'f' => &mut f.smooth,
                _ => return Err(()),
            };
            if core::mem::replace(flag, true) {
                return Err(());
            }
        }
        Ok(f)
    }

    fn to_str(self) -> String {
        let mut s = String::new();
        for (on, c) in [(self.invert, 'i'), (self.bgr, 'b'), (self.mirror_x, 'x'), (self.mirror_y, 'y'), (self.test, 't'), (self.smooth, 'f')] {
            if on {
                s.push(c);
            }
        }
        s
    }
}

/// "<chip>:<width>:<height>:<x>:<y>[:<rotation>[:<flags>[:<brightness>]]]", e.g.
/// "st7789:240:240:0:0" or "st7735:128:160:0:0:90:ib:60". `width`/`height` is
/// the panel's own (portrait) size, one of the chip's `TftChip::sizes`;
/// `x`/`y` shift where it starts in the controller's RAM, on top of the
/// chip's usual offset for that size; `rotation` (0/90/180/270, clockwise,
/// default 0) turns the output on the panel; `flags` is any of `TftFlags`'s
/// letters (empty for none); `brightness` is the backlight in percent
/// (default 100). An empty value or an unknown chip disables the display.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct TftConfig {
    pub chip: TftChip,
    pub width: u16,
    pub height: u16,
    pub x: u16,
    pub y: u16,
    pub rotation: u16,
    pub flags: TftFlags,
    /// Backlight, 0..=100 percent.
    pub brightness: u8,
}

impl TftConfig {
    /// `Ok(None)` for a disabled display (empty, or not a `TftChip` name);
    /// `Err(())` for a known chip's value with missing/extra fields, a size
    /// not in its `TftChip::sizes`, a window that would end past the
    /// controller's RAM, a bad rotation or unknown flag.
    pub(crate) fn parse(s: &str) -> Result<Option<Self>, ()> {
        let mut fields = s.trim().split(':').map(str::trim);
        let Some(chip) = fields.next().and_then(TftChip::from_name) else {
            return Ok(None);
        };

        let mut number = || -> Result<u16, ()> { fields.next().ok_or(())?.parse().map_err(|_| ()) };
        let (width, height, x, y) = (number()?, number()?, number()?, number()?);
        let rotation: u16 = match fields.next() {
            Some(r) => r.parse().map_err(|_| ())?,
            None => 0,
        };
        let flags = match fields.next() {
            Some(f) => TftFlags::parse(f)?,
            None => TftFlags::default(),
        };
        let brightness: u8 = match fields.next() {
            Some(b) => b.parse().map_err(|_| ())?,
            None => 100,
        };
        if fields.next().is_some() {
            return Err(());
        }

        let (ram_cols, ram_rows) = chip.ram_size();
        let (off_x, off_y) = chip.ram_offset(width, height);
        if !chip.sizes().contains(&(width, height))
            || off_x + x + width > ram_cols
            || off_y + y + height > ram_rows
            || ![0, 90, 180, 270].contains(&rotation)
            || brightness > 100
        {
            return Err(());
        }

        Ok(Some(Self { chip, width, height, x, y, rotation, flags, brightness }))
    }

    pub(crate) fn to_nvs_string(&self) -> String {
        let mut s = format!("{}:{}:{}:{}:{}", self.chip.name(), self.width, self.height, self.x, self.y);
        let flags = self.flags.to_str();
        if self.rotation != 0 || !flags.is_empty() || self.brightness != 100 {
            s.push_str(&format!(":{}", self.rotation));
        }
        if !flags.is_empty() || self.brightness != 100 {
            s.push(':');
            s.push_str(&flags);
        }
        if self.brightness != 100 {
            s.push_str(&format!(":{}", self.brightness));
        }
        s
    }

    /// The panel's size as seen after `rotation`.
    fn rotated_size(&self) -> (usize, usize) {
        let (w, h) = (self.width as usize, self.height as usize);
        if self.rotation % 180 == 90 { (h, w) } else { (w, h) }
    }

    fn view<'a>(&self, g: &'a Global) -> DriverView<'a> {
        let (w, h) = self.rotated_size();
        DriverView::new(g, DriverKind::Tft, w, h)
    }

    /// Panel pixel `(px, py)` as RGB565.
    #[inline]
    fn pixel(&self, view: &DriverView, px: usize, py: usize) -> u16 {
        let (w, h) = (self.width as usize, self.height as usize);
        let (rx, ry) = match self.rotation {
            90 => (py, w - 1 - px),
            180 => (w - 1 - px, h - 1 - py),
            270 => (h - 1 - py, px),
            _ => (px, py),
        };
        if self.flags.test {
            let (rw, rh) = self.rotated_size();
            return test_pattern(rx, ry, rw, rh);
        }
        view.rgb(rx, ry).map_or(0, rgb565)
    }

    /// The panel rectangle showing the view rectangle `r` (see
    /// `DriverView::content_rect`), after `rotation`.
    fn panel_rect(&self, r: (usize, usize, usize, usize)) -> Rect {
        let (w, h) = (self.width as usize, self.height as usize);
        let (x0, y0, x1, y1) = r;
        match self.rotation {
            90 => Rect { x0: w - y1, y0: x0, x1: w - y0, y1: x1 },
            180 => Rect { x0: w - x1, y0: h - y1, x1: w - x0, y1: h - y0 },
            270 => Rect { x0: y0, y0: h - x1, x1: y1, y1: h - x0 },
            _ => Rect { x0, y0, x1, y1 },
        }
    }

    /// Renders `rows` rows from panel row `y`, columns `rect.x0..rect.x1`,
    /// into `band` as big endian RGB565, from the framebuffer through the
    /// tables of `Display::refresh` - no per pixel mapping, just lookups.
    #[allow(clippy::too_many_arguments)]
    fn render_fast(&self, g: &Global, xmap: &[i16], ymap: &[i16], rect: Rect, y: usize, rows: usize, band: &mut [u8]) {
        let (w, h) = (self.width as usize, self.height as usize);
        let mut i = 0;
        macro_rules! pixels {
            ($row:ident, $col:ident, $fx:expr, $fy:expr) => {
                for $row in y..y + rows {
                    for $col in rect.x0..rect.x1 {
                        let (fx, fy) = ($fx, $fy);
                        let v = if fx < 0 || fy < 0 { 0 } else { g.display_rgb565(fx as i32, fy as i32) };
                        band[i] = (v >> 8) as u8;
                        band[i + 1] = v as u8;
                        i += 2;
                    }
                }
            };
        }
        match self.rotation {
            90 => pixels!(py, px, xmap[py], ymap[w - 1 - px]),
            180 => pixels!(py, px, xmap[w - 1 - px], ymap[h - 1 - py]),
            270 => pixels!(py, px, xmap[h - 1 - py], ymap[px]),
            _ => pixels!(py, px, xmap[px], ymap[py]),
        }
    }

    /// Like `render_fast`, but smoothing: for each panel row the framebuffer
    /// is first blended along the axis that stays fixed on it into `line`
    /// (one entry per framebuffer pixel along the other), and the output
    /// pixels are then blended out of `line`.
    #[allow(clippy::too_many_arguments)]
    fn render_smooth(&self, g: &Global, maps: &mut Maps, rect: Rect, y: usize, rows: usize, band: &mut [u8]) {
        let (w, h) = (self.width as usize, self.height as usize);
        let (fw, fh) = (g.nodem_config.width as usize, g.nodem_config.height as usize);
        let transposed = self.rotation % 180 == 90;
        let Maps { xtap, ytap, line, .. } = maps;
        let n = if transposed { fh } else { fw };
        line.resize(n, 0);

        let mut i = 0;
        for py in y..y + rows {
            // The tap of the fixed axis, and of the axis along the row.
            let (fixed, along): (Tap, &dyn Fn(usize) -> Tap) = match self.rotation {
                90 => (xtap[py], &|px| ytap[w - 1 - px]),
                180 => (ytap[h - 1 - py], &|px| xtap[w - 1 - px]),
                270 => (xtap[h - 1 - py], &|px| ytap[px]),
                _ => (ytap[py], &|px| xtap[px]),
            };
            if fixed.i0 < 0 {
                band[i..i + (rect.x1 - rect.x0) * 2].fill(0);
                i += (rect.x1 - rect.x0) * 2;
                continue;
            }
            let (a0, a1, wa) = (fixed.i0 as i32, fixed.i1 as i32, fixed.w as u32);
            for (k, v) in line.iter_mut().enumerate() {
                let k = k as i32;
                let (p0, p1) = if transposed {
                    (g.display_rgb565(a0, k), g.display_rgb565(a1, k))
                } else {
                    (g.display_rgb565(k, a0), g.display_rgb565(k, a1))
                };
                *v = if wa == 0 { p0 } else { blend565(p0, p1, wa) };
            }
            for px in rect.x0..rect.x1 {
                let t = along(px);
                let v = if t.i0 < 0 {
                    0
                } else if t.w == 0 {
                    line[t.i0 as usize]
                } else {
                    blend565(line[t.i0 as usize], line[t.i1 as usize], t.w as u32)
                };
                band[i] = (v >> 8) as u8;
                band[i + 1] = v as u8;
                i += 2;
            }
        }
    }

    fn madctl(&self) -> u8 {
        let mut m = self.chip.madctl();
        for (on, bit) in [(self.flags.bgr, MADCTL_BGR), (self.flags.mirror_x, MADCTL_MX), (self.flags.mirror_y, MADCTL_MY)] {
            if on {
                m ^= bit;
            }
        }
        m
    }
}

/// Two framebuffer pixels (or rows/columns) and the weight, 0..=32, of the
/// second, that a column or row of the view is made of when smoothing; `i0`
/// is -1 where the view shows nothing.
#[derive(Clone, Copy)]
struct Tap {
    i0: i16,
    i1: i16,
    w: u8,
}

/// Per column and row of the view how it is made of the framebuffer; what
/// `Display::refresh` builds before it draws.
#[derive(Default)]
struct Maps {
    /// Framebuffer column / row (or -1) each column / row of the view shows.
    xmap: Vec<i16>,
    ymap: Vec<i16>,
    /// The same with smoothing.
    xtap: Vec<Tap>,
    ytap: Vec<Tap>,
    /// Scratch row of smoothing, one entry per framebuffer pixel along it.
    line: Vec<u16>,
    smooth: bool,
}

/// `a * (32 - w) / 32 + b * w / 32` per channel, on RGB565 - all three
/// channels with one multiply by spreading them apart in a 32 bit word.
#[inline(always)]
fn blend565(a: u16, b: u16, w: u32) -> u16 {
    const MASK: u32 = 0x07E0_F81F;
    let (a, b) = (a as u32, b as u32);
    let (ea, eb) = ((a | a << 16) & MASK, (b | b << 16) & MASK);
    let r = ((ea * (32 - w) + eb * w) >> 5) & MASK;
    (r | r >> 16) as u16
}

/// The taps along one axis of the view: `size` columns or rows, framebuffer
/// `fb` long, mapped with `(margin, scale, shift)` as `Axis` does, where a
/// view pixel is the weighted mix of the two framebuffer pixels whose centres
/// are closest to its own centre.
fn taps(out: &mut Vec<Tap>, size: usize, fb: i32, (margin, scale, shift): (i32, i32, i32)) {
    out.clear();
    out.extend((0..size as i32).map(|d| {
        let near = shift + (d - margin).div_euclid(scale);
        if !(0..fb).contains(&near) {
            return Tap { i0: -1, i1: -1, w: 0 };
        }
        let num = 2 * (d - margin) + 1 - scale;
        let den = 2 * scale;
        let i0 = shift + num.div_euclid(den);
        let w = ((num.rem_euclid(den) * 32 + scale) / den).min(32);
        Tap { i0: i0.clamp(0, fb - 1) as i16, i1: (i0 + 1).clamp(0, fb - 1) as i16, w: w as u8 }
    }));
}

/// A rectangle of the panel, end exclusive.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Rect {
    x0: usize,
    y0: usize,
    x1: usize,
    y1: usize,
}

#[inline(always)]
fn rgb565((r, g, b): Rgb) -> u16 {
    ((r as u16 & 0xF8) << 8) | ((g as u16 & 0xFC) << 3) | (b as u16 >> 3)
}

/// The bring-up test pattern, RGB565: eight colour bars over the top 3/4, a
/// grey ramp below, a white one pixel border and a red square at the top
/// left - which shows orientation, mirroring, offsets and the colour order.
fn test_pattern(x: usize, y: usize, w: usize, h: usize) -> u16 {
    const BARS: [u16; 8] = [0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000];
    if x == 0 || y == 0 || x == w - 1 || y == h - 1 {
        return 0xFFFF;
    }
    if x < 12 && y < 12 {
        return 0xF800;
    }
    if y < h * 3 / 4 {
        BARS[x * 8 / w]
    } else {
        let level = (x * 32 / w) as u16;
        (level << 11) | ((level * 2) << 5) | level
    }
}

/// Reads the stored config; nothing stored (or malformed) leaves the display
/// disabled, as it takes pins nothing else should be driving.
pub(crate) fn read_tft_config() -> Option<TftConfig> {
    let raw = store::get_string(NVS_KEY_CONFIG)?;
    match TftConfig::parse(&raw) {
        Ok(config) => config,
        Err(()) => {
            log::warn!("malformed '{NVS_KEY_CONFIG}' ('{raw}'), tft disabled");
            None
        }
    }
}

// --- hardware: SPI2 + DMA1 stream 4 (channel 0 = SPI2_TX) ---------------------

const SPI2: usize = 0x4000_3800;
const SPI_CR1: usize = SPI2;
const SPI_CR2: usize = SPI2 + 0x04;
const SPI_SR: usize = SPI2 + 0x08;
const SPI_DR: usize = SPI2 + 0x0C;
const SPI_TXE: u32 = 1 << 1;
const SPI_BSY: u32 = 1 << 7;

const DMA1: usize = 0x4002_6000;
const DMA_HISR: usize = DMA1 + 0x04;
const DMA_HIFCR: usize = DMA1 + 0x0C;
const S4: usize = DMA1 + 0x10 + 0x18 * 4;
const S4_CR: usize = S4;
const S4_NDTR: usize = S4 + 0x04;
const S4_PAR: usize = S4 + 0x08;
const S4_M0AR: usize = S4 + 0x0C;
const S4_FCR: usize = S4 + 0x14;
/// All stream 4 flags in HISR/HIFCR (FE, DME, TE, HT, TC).
const S4_FLAGS: u32 = 0b11_1101;
const S4_TCIF: u32 = 1 << 5;

/// APB1 clock feeding SPI2.
const SPI_CLOCK_HZ: u32 = 48_000_000;

// (GPIO port: 0 = A, 1 = B; pin)
const PIN_CS: (usize, u32) = (1, 12);
const PIN_SCK: (usize, u32) = (1, 13);
const PIN_DC: (usize, u32) = (1, 14);
const PIN_MOSI: (usize, u32) = (1, 15);
const PIN_RST: (usize, u32) = (0, 8);

/// Sets up the pins and SPI2 (transmit only, mode 0 or 3, 8-bit, MSB first)
/// at the highest rate `<= max_hz`.
fn hw_init(max_hz: u32, mode3: bool) {
    regs::modify(regs::RCC_APB1ENR, 0, 1 << 14); // SPI2
    regs::modify(regs::RCC_AHB1ENR, 0, 1 << 21); // DMA1
    regs::gpio_alternate(PIN_SCK.0, PIN_SCK.1, 5, false);
    regs::gpio_alternate(PIN_MOSI.0, PIN_MOSI.1, 5, false);
    for (port, pin) in [PIN_CS, PIN_DC, PIN_RST] {
        regs::gpio_output(port, pin);
    }
    regs::gpio_write(PIN_CS.0, PIN_CS.1, true);
    regs::gpio_write(PIN_RST.0, PIN_RST.1, true);

    // BR field n divides by 2 << n (2, 4, ... 256).
    let br = (0..8u32).find(|&br| SPI_CLOCK_HZ / (2 << br) <= max_hz).unwrap_or(7);

    wr(SPI_CR1, 0);
    // BIDIMODE | BIDIOE: one-wire, transmit only. SSM | SSI: no NSS pin.
    wr(SPI_CR1, (1 << 15) | (1 << 14) | (1 << 9) | (1 << 8) | (br << 3) | (1 << 2) | mode3 as u32 * 0b11);
    wr(SPI_CR2, 1 << 1); // TXDMAE
    regs::modify(SPI_CR1, 0, 1 << 6); // SPE
}

/// A short pause (~200 ns at 96 MHz) between edges of CS, DC and the SPI
/// clock, which the panel's setup and hold times want.
#[inline(always)]
fn settle() {
    cortex_m::asm::delay(20);
}

fn spi_idle() {
    while rd(SPI_SR) & SPI_BSY != 0 {}
}

/// Sends `bytes` with the CPU (commands and their few data bytes).
fn spi_write(bytes: &[u8]) {
    for &b in bytes {
        while rd(SPI_SR) & SPI_TXE == 0 {}
        // SAFETY: SPI_DR is a valid peripheral register; a byte write sends one frame.
        unsafe { core::ptr::write_volatile(SPI_DR as *mut u8, b) };
    }
    spi_idle();
}

/// One command with its data bytes, CS held low for it.
fn command(cmd: u8, data: &[u8]) {
    regs::gpio_write(PIN_CS.0, PIN_CS.1, false);
    regs::gpio_write(PIN_DC.0, PIN_DC.1, false);
    settle();
    spi_write(&[cmd]);
    if !data.is_empty() {
        settle();
        regs::gpio_write(PIN_DC.0, PIN_DC.1, true);
        settle();
        spi_write(data);
    }
    settle();
    regs::gpio_write(PIN_CS.0, PIN_CS.1, true);
    settle();
}

/// Starts sending `data` by DMA; it must stay untouched until `dma_wait`.
fn dma_start(data: &[u8]) {
    regs::modify(S4_CR, 1, 0);
    while rd(S4_CR) & 1 != 0 {}
    wr(DMA_HIFCR, S4_FLAGS);
    wr(S4_PAR, SPI_DR as u32);
    wr(S4_M0AR, data.as_ptr() as u32);
    wr(S4_NDTR, data.len() as u32);
    wr(S4_FCR, 0);
    // CHSEL = 0, medium priority, memory increment, memory -> peripheral.
    wr(S4_CR, (1 << 16) | (1 << 10) | (1 << 6));
    regs::modify(S4_CR, 0, 1); // EN
}

/// Waits for the transfer `dma_start` began, and for the SPI to shift out
/// its last bit.
fn dma_wait() {
    if rd(S4_CR) & 1 != 0 {
        let start = clock::millis();
        while rd(DMA_HISR) & S4_TCIF == 0 {
            // 500 ms is far beyond the slowest frame; don't hang on a fault.
            if clock::millis().wrapping_sub(start) > 500 {
                break;
            }
        }
        regs::modify(S4_CR, 1, 0);
        wr(DMA_HIFCR, S4_FLAGS);
    }
    spi_idle();
}

// --- backlight: TIM1 CH2 on PA9 -----------------------------------------------

const TIM1: usize = 0x4001_0000;
const TIM_CR1: usize = TIM1;
const TIM_EGR: usize = TIM1 + 0x14;
const TIM_CCMR1: usize = TIM1 + 0x18;
const TIM_CCER: usize = TIM1 + 0x20;
const TIM_PSC: usize = TIM1 + 0x28;
const TIM_ARR: usize = TIM1 + 0x2C;
const TIM_CCR2: usize = TIM1 + 0x38;
const TIM_BDTR: usize = TIM1 + 0x44;
const PIN_BACKLIGHT: (usize, u32) = (0, 9);
/// Counts per backlight period: 1 MHz / 1000 = 1 kHz.
const BACKLIGHT_PERIOD: u32 = 1000;

/// Sets PA9 up as TIM1 CH2, PWM at 1 kHz, `percent` duty.
fn backlight_set(percent: u8) {
    regs::modify(regs::RCC_APB2ENR, 0, 1 << 0); // TIM1
    regs::gpio_alternate(PIN_BACKLIGHT.0, PIN_BACKLIGHT.1, 1, false);
    wr(TIM_CR1, 0);
    wr(TIM_PSC, 96 - 1); // APB2 timer clock is 96 MHz
    wr(TIM_ARR, BACKLIGHT_PERIOD - 1);
    wr(TIM_CCR2, BACKLIGHT_PERIOD * percent as u32 / 100);
    wr(TIM_CCMR1, (6 << 12) | (1 << 11)); // OC2M = PWM mode 1, OC2PE
    wr(TIM_CCER, 1 << 4); // CC2E
    wr(TIM_BDTR, 1 << 15); // MOE: TIM1 is an advanced timer
    wr(TIM_EGR, 1); // UG: load the registers
    wr(TIM_CR1, (1 << 7) | 1); // ARPE | CEN
}

// --- the output task --------------------------------------------------------

/// Minimum time between two refreshes of the panel.
const MIN_FRAME_INTERVAL_MS: u32 = 0;
/// Sizes of each of the two render bands, in bytes, from what is tried first;
/// the smallest still holds a row of the widest supported panel.
const BAND_SIZES: [usize; 3] = [4096, 2048, 1024];
/// The most heap the driver holds: two bands of the first size.
pub(crate) const BUFFER_BYTES: usize = 2 * BAND_SIZES[0];

struct Display {
    config: TftConfig,
    force: bool,
    next_pass_at: u32,
    /// When the last refresh started.
    last_start: Option<u32>,
    /// The part of the panel the last refresh covered. Anything outside it
    /// is black and stays so until the part changes (then everything is
    /// redrawn).
    last_rect: Option<Rect>,
    /// The mapping `last_rect` and `row_hashes` were drawn with.
    last_key: Option<[i32; 10]>,
    /// Hash of each framebuffer row as last drawn, to draw only the rows
    /// that changed.
    row_hashes: Vec<u64>,
    maps: Maps,
    /// Two bands of `band_len` bytes: one sent while the other is rendered.
    bands: Box<[u8]>,
    band_len: usize,
}

impl Display {
    /// `None` if the heap has not even the smallest bands to give.
    fn new(config: TftConfig) -> Option<Self> {
        let (band_len, bands) = BAND_SIZES.iter().find_map(|&n| Some((n, try_zeroed(2 * n)?)))?;
        hw_init(config.chip.max_hz(), config.chip.spi_mode3());
        let mut d = Self {
            config,
            force: true,
            next_pass_at: 0,
            last_start: None,
            last_rect: None,
            last_key: None,
            row_hashes: Vec::new(),
            maps: Maps::default(),
            bands,
            band_len,
        };
        d.init();
        backlight_set(config.brightness);
        Some(d)
    }

    /// Hardware reset, then the chip's init sequence.
    fn init(&mut self) {
        let (rst_port, rst_pin) = PIN_RST;
        regs::gpio_write(rst_port, rst_pin, true);
        clock::delay_ms(5);
        regs::gpio_write(rst_port, rst_pin, false);
        clock::delay_ms(20);
        regs::gpio_write(rst_port, rst_pin, true);
        clock::delay_ms(120);

        let chip = self.config.chip;
        for &(cmd, data, delay_ms) in chip.init_steps() {
            command(cmd, data);
            if delay_ms > 0 {
                clock::delay_ms(delay_ms as u32);
            }
        }
        command(MADCTL, &[self.config.madctl()]);
        command(if chip.inverted(self.config.width, self.config.height) != self.config.flags.invert { INVON } else { INVOFF }, &[]);
        command(DISPON, &[]);
        clock::delay_ms(20);
        self.force = true;
    }

    fn off(&mut self) {
        backlight_set(0);
        command(DISPOFF, &[]);
    }

    /// Draws what changed since the last refresh; returns whether it drew
    /// anything. Only the part of the panel that can show the framebuffer is
    /// ever drawn (the rest is black, redrawn in full only when that part
    /// changes), and once that is on the panel only the rows of the
    /// framebuffer that changed are sent again.
    fn refresh(&mut self, g: &Global) -> bool {
        let c = self.config;
        let (w, h) = (c.width as usize, c.height as usize);
        let view = c.view(g);

        let full = Rect { x0: 0, y0: 0, x1: w, y1: h };
        let vrect = if c.flags.test { None } else { view.content_rect() };
        let content = vrect.map_or(full, |r| c.panel_rect(r));
        let key = view.map_key();
        let fast = view.is_mapped() && !c.flags.test;

        // Per column and row of the view: which framebuffer one it shows, or
        // which ones it is mixed of when smoothing (only where the mapping
        // scales up).
        let mut maps = core::mem::take(&mut self.maps);
        let axes = view.axes();
        maps.smooth = fast && c.flags.smooth && (axes[0].1 > 1 || axes[1].1 > 1);
        if maps.smooth {
            let (vw, vh) = c.rotated_size();
            let (fw, fh) = (g.nodem_config.width as i32, g.nodem_config.height as i32);
            taps(&mut maps.xtap, vw, fw, axes[0]);
            taps(&mut maps.ytap, vh, fh, axes[1]);
        } else if fast {
            let (vw, vh) = c.rotated_size();
            let (fw, fh) = (g.nodem_config.width as i32, g.nodem_config.height as i32);
            let (xmap, ymap) = (&mut maps.xmap, &mut maps.ymap);
            let table = |map: &mut Vec<i16>, n: usize, size: i32, f: &dyn Fn(usize) -> i32| {
                map.clear();
                map.extend((0..n).map(|d| {
                    let v = f(d);
                    if (0..size).contains(&v) { v as i16 } else { -1 }
                }));
            };
            table(xmap, vw, fw, &|d| view.map_x(d));
            table(ymap, vh, fh, &|d| view.map_y(d));
        }

        // The framebuffer rows that differ from what is on the panel.
        let fh = g.nodem_config.height as usize;
        let hashes: Vec<u64> = if fast { (0..fh).map(|y| g.display_row_hash(y)).collect() } else { Vec::new() };
        let redraw_all = !fast
            || self.last_rect != Some(content)
            || self.last_key != Some(key)
            || self.row_hashes.len() != hashes.len();

        let mut drawn = false;
        if redraw_all {
            self.send_rect(g, &view, fast, &mut maps, if fast { full } else { content });
            drawn = true;
        } else if let Some((cx0, cy0, cx1, cy1)) = vrect {
            // Runs of consecutive changed framebuffer rows -> panel rectangles.
            let mut fy = 0;
            while fy < fh {
                if hashes[fy] == self.row_hashes[fy] {
                    fy += 1;
                    continue;
                }
                let start = fy;
                while fy < fh && hashes[fy] != self.row_hashes[fy] {
                    fy += 1;
                }
                // Smoothing mixes in the neighbouring rows, so they change too.
                let (first, last) = if maps.smooth { (start.saturating_sub(1), (fy + 1).min(fh)) } else { (start, fy) };
                let lo = view.y_span(first as i32).0.max(cy0 as i32);
                let hi = view.y_span(last as i32 - 1).1.min(cy1 as i32);
                if lo < hi {
                    let r = c.panel_rect((cx0, lo as usize, cx1, hi as usize));
                    self.send_rect(g, &view, fast, &mut maps, r);
                    drawn = true;
                }
            }
        }

        self.last_rect = Some(content);
        self.last_key = Some(key);
        self.row_hashes = hashes;
        self.maps = maps;
        drawn
    }

    /// Renders panel rectangle `rect` and sends it, band by band, one band's
    /// DMA overlapping the next one's rendering. On a refresh that has to
    /// redraw everything `rect` is the whole panel, or just the content area
    /// when drawn the slow way (an unmapped or test pattern frame).
    fn send_rect(&mut self, g: &Global, view: &DriverView, fast: bool, maps: &mut Maps, rect: Rect) {
        let c = self.config;
        let (off_x, off_y) = c.chip.ram_offset(c.width, c.height);
        let (col, row) = (off_x + c.x + rect.x0 as u16, off_y + c.y + rect.y0 as u16);
        let (col_end, row_end) = (off_x + c.x + rect.x1 as u16 - 1, off_y + c.y + rect.y1 as u16 - 1);
        command(CASET, &[(col >> 8) as u8, col as u8, (col_end >> 8) as u8, col_end as u8]);
        command(RASET, &[(row >> 8) as u8, row as u8, (row_end >> 8) as u8, row_end as u8]);

        // RAMWR, then pixel data with DC high until CS goes up again.
        regs::gpio_write(PIN_CS.0, PIN_CS.1, false);
        regs::gpio_write(PIN_DC.0, PIN_DC.1, false);
        settle();
        spi_write(&[RAMWR]);
        settle();
        regs::gpio_write(PIN_DC.0, PIN_DC.1, true);
        settle();

        let rw = rect.x1 - rect.x0;
        let rows_per_band = (self.band_len / (rw * 2)).max(1);
        let (first, second) = self.bands.split_at_mut(self.band_len);
        let bands = [first, second];

        let mut y = rect.y0;
        let mut cur = 0;
        while y < rect.y1 {
            let rows = rows_per_band.min(rect.y1 - y);
            let band = &mut bands[cur][..rows * rw * 2];
            if fast && maps.smooth {
                c.render_smooth(g, maps, rect, y, rows, band);
            } else if fast {
                c.render_fast(g, &maps.xmap, &maps.ymap, rect, y, rows, band);
            } else {
                let mut i = 0;
                for py in y..y + rows {
                    for px in rect.x0..rect.x1 {
                        let [hi, lo] = c.pixel(view, px, py).to_be_bytes();
                        band[i] = hi;
                        band[i + 1] = lo;
                        i += 2;
                    }
                }
            }
            dma_wait(); // the previous band, sent while this one was rendered
            dma_start(band);
            cur ^= 1;
            y += rows;
        }
        dma_wait();
        regs::gpio_write(PIN_CS.0, PIN_CS.1, true);
    }
}

/// The TFT output task - call `step` from the main loop as often as it goes
/// round; a refresh (about 10-100 ms depending on the panel) happens within
/// one call.
#[derive(Default)]
pub struct Tft {
    display: Option<Display>,
    /// A config that could not get its buffers even after the framebuffer
    /// gave up all it could: not tried again until the config changes.
    failed_for: Option<TftConfig>,
}

impl Tft {
    pub fn step(&mut self, g: &mut Global) {
        let wanted = g.tft_config;

        // (Re)configure when the wanted config changed.
        if self.display.as_ref().map(|d| d.config) != wanted {
            if let Some(mut old) = self.display.take() {
                old.off();
            }
            g.tft_heap = 0;
            self.failed_for = None;
        }

        if self.display.is_none() && wanted.is_some() && self.failed_for != wanted {
            let config = wanted.unwrap();
            // Buffers first: if the heap has none to spare, the nodem
            // framebuffer gives up half its resolution (the drivers are
            // scaled up to match) and the driver tries again.
            loop {
                if let Some(d) = Display::new(config) {
                    g.tft_heap = 2 * d.band_len;
                    self.display = Some(d);
                    break;
                }
                if !g.shrink_display() {
                    log::error!("tft: no heap for its buffers, disabled");
                    self.failed_for = wanted;
                    break;
                }
            }
        }

        let Some(d) = self.display.as_mut() else { return };

        let dirty = g.display_buffer_dirty[DISPLAY_BUFFER_TFT];
        if (dirty || d.force) && clock::reached(d.next_pass_at) {
            g.display_buffer_dirty[DISPLAY_BUFFER_TFT] = false;
            d.force = false;
            let start = clock::millis();
            if d.refresh(g) {
                let end = clock::millis();
                g.tft_status.frame_ms = end.wrapping_sub(start);
                if let Some(last) = d.last_start {
                    g.tft_status.period_ms = start.wrapping_sub(last);
                }
                d.last_start = Some(start);
                d.next_pass_at = end.wrapping_add(MIN_FRAME_INTERVAL_MS);
            }
        }
    }
}
