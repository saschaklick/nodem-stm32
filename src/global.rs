//! State shared between the main loop's tasks: the nodem runtime and its
//! framebuffer, the output drivers' configs and statuses.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::vec;
use core::fmt;

use nodem_rs::runtime::Env;

use crate::clock;
use crate::iled::IledConfig;
use crate::nodem::NodemConfig;
use crate::oled::OledConfig;
use crate::tft::TftConfig;

/// Size of the buffer an incoming command line is assembled in.
pub const COMMAND_BUF_LEN: usize = 1024;

/// Every output driver (`oled`, `iled`, `tft`) that mirrors the framebuffer keeps
/// its own "needs redrawing" flag in `Global::display_buffer_dirty`, so one
/// driver clearing its flag never starves another.
pub const DISPLAY_BUFFER_CONSUMERS: usize = 3;
pub const DISPLAY_BUFFER_OLED: usize = 0;
pub const DISPLAY_BUFFER_ILED: usize = 1;
pub const DISPLAY_BUFFER_TFT: usize = 2;

/// What the OLED driver reports, for "#stat".
#[derive(Clone, PartialEq)]
pub enum OledConnectionStatus {
    Disabled,
    Initializing,
    Connected,
    Failed(String),
}

#[derive(Clone)]
pub struct OledStatus {
    pub status: OledConnectionStatus,
    /// Failed refresh attempts so far.
    pub errors: u32,
    /// Times the panel had to be reinitialized.
    pub reinits: u32,
}

impl OledStatus {
    pub fn new() -> Self {
        Self { status: OledConnectionStatus::Initializing, errors: 0, reinits: 0 }
    }
}

impl fmt::Display for OledStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.status {
            OledConnectionStatus::Disabled => write!(f, "OLED: disabled"),
            OledConnectionStatus::Initializing => write!(f, "OLED: initializing..."),
            OledConnectionStatus::Connected => write!(f, "OLED: connected"),
            OledConnectionStatus::Failed(e) => write!(f, "OLED: failed ({e})"),
        }
    }
}

/// Firmware identity, shown in the status overlay.
pub struct SysStatus;

impl fmt::Display for SysStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Sys: {} (STM32F411)", env!("CARGO_PKG_VERSION"))
    }
}

/// What the TFT driver reports, for "#stat".
#[derive(Clone, Copy, Default)]
pub struct TftStatus {
    /// Duration of the last refresh (rendering + sending), in ms.
    pub frame_ms: u32,
    /// Time from the start of the last refresh to the start of the one
    /// before it, in ms.
    pub period_ms: u32,
}

pub struct Global {
    pub oled_status: OledStatus,
    pub tft_status: TftStatus,
    /// The nodem DOM framebuffer, in the pixel format `nodem_mode` selects.
    /// `runtime`'s `Surface` draws into it.
    pub display_buffer: Box<[u8]>,
    /// Its geometry, and which driver shows which part of it.
    pub nodem_config: NodemConfig,
    /// Per `DISPLAY_BUFFER_*` consumer: the buffer changed since it last
    /// looked.
    pub display_buffer_dirty: [bool; DISPLAY_BUFFER_CONSUMERS],
    display_hash: u64,
    pub runtime: Env<'static>,
    /// A command line being assembled from the serial port.
    pub command_buf: Box<[u8]>,
    pub command_buf_pos: usize,
    /// `None`: iLED disabled ("#iled" without arguments).
    pub iled_config: Option<IledConfig>,
    /// `None`: OLED disabled.
    pub oled_config: Option<OledConfig>,
    /// `None`: TFT disabled.
    pub tft_config: Option<TftConfig>,
    /// A "pkg" upload finished: load it on the next frame.
    pub pkg_reload: bool,
    /// Size of the loaded pkg in bytes, 0 if none.
    pub pkg_size: usize,
}

impl Global {
    pub fn new(nodem_config: NodemConfig) -> Box<Self> {
        let mut display_buffer = vec![0u8; nodem_config.buffer_len()].into_boxed_slice();
        // `Surface` keeps a pointer to the buffer; the heap block doesn't
        // move when the `Box` moves into `Global`.
        let runtime = Env::new(&mut display_buffer[..], nodem_config.width, nodem_config.height);

        Box::new(Self {
            oled_status: OledStatus::new(),
            tft_status: TftStatus::default(),
            display_buffer,
            nodem_config,
            display_buffer_dirty: [false; DISPLAY_BUFFER_CONSUMERS],
            display_hash: 0,
            runtime,
            command_buf: vec![0u8; COMMAND_BUF_LEN].into_boxed_slice(),
            command_buf_pos: 0,
            iled_config: None,
            oled_config: None,
            tft_config: None,
            pkg_reload: false,
            pkg_size: 0,
        })
    }

    /// Applies a changed `NodemConfig` ("#nodem"): a different size gets a
    /// new framebuffer, a changed device mapping only needs a redraw.
    pub fn resize_display(&mut self, nodem_config: NodemConfig) {
        if nodem_config.same_geometry(&self.nodem_config) {
            self.nodem_config = nodem_config;
            self.display_buffer_dirty = [true; DISPLAY_BUFFER_CONSUMERS];
            return;
        }

        let mut display_buffer = vec![0u8; nodem_config.buffer_len()].into_boxed_slice();
        self.runtime.surface.resize(&mut display_buffer[..], nodem_config.width, nodem_config.height);
        self.display_buffer = display_buffer;
        self.nodem_config = nodem_config;
        self.display_buffer_dirty = [true; DISPLAY_BUFFER_CONSUMERS];
        log::info!("framebuffer resized to {}", nodem_config.to_nvs_string());
    }

    /// Flags every output driver for a redraw if the framebuffer (or the
    /// phase of the fallback frame's blinking dots) changed since last time.
    pub fn mark_display_dirty_if_changed(&mut self) {
        let phase = (clock::millis() / 1000 % 2) as u64;
        let h = self
            .display_buffer
            .iter()
            .fold(0xcbf2_9ce4_8422_2325 ^ phase, |h, &b| (h ^ b as u64).wrapping_mul(0x0100_0000_01b3));
        if h != self.display_hash {
            self.display_hash = h;
            self.display_buffer_dirty = [true; DISPLAY_BUFFER_CONSUMERS];
        }
    }

    /// The colour at framebuffer pixel `(x, y)`; `BLACK` outside it.
    pub fn display_rgb(&self, x: i32, y: i32) -> Rgb {
        if x < 0 || y < 0 || x >= self.nodem_config.width as i32 || y >= self.nodem_config.height as i32 {
            return BLACK;
        }
        let i = y as usize * self.nodem_config.width as usize + x as usize;
        pixel_rgb(&self.display_buffer, i)
    }

    /// A hash of the bytes framebuffer row `y` lives in (a row may share its
    /// first/last byte with its neighbours at less than 8 bits per pixel).
    pub fn display_row_hash(&self, y: usize) -> u64 {
        let bits = self.nodem_config.width as usize * self.nodem_config.bits_per_pixel as usize;
        let (start, end) = (y * bits / 8, ((y + 1) * bits).div_ceil(8));
        let row = self.display_buffer.get(start..end.min(self.display_buffer.len())).unwrap_or(&[]);
        let mut chunks = row.chunks_exact(4);
        let mut h = 0xcbf2_9ce4_8422_2325u64;
        for c in &mut chunks {
            h = (h ^ u32::from_le_bytes([c[0], c[1], c[2], c[3]]) as u64).wrapping_mul(0x0100_0000_01b3);
        }
        for &b in chunks.remainder() {
            h = (h ^ b as u64).wrapping_mul(0x0100_0000_01b3);
        }
        h
    }

    /// Like `display_rgb`, but as RGB565 (`BLACK`, 0, outside the
    /// framebuffer), converted straight from the framebuffer's format.
    #[inline]
    pub fn display_rgb565(&self, x: i32, y: i32) -> u16 {
        if x < 0 || y < 0 || x >= self.nodem_config.width as i32 || y >= self.nodem_config.height as i32 {
            return 0;
        }
        let i = y as usize * self.nodem_config.width as usize + x as usize;
        pixel_rgb565(&self.display_buffer, i)
    }
}

/// `pixel_rgb` as RGB565, with no detour through 8-bit channels where the
/// framebuffer format allows it.
#[cfg(nodem_mode = "rgb555")]
#[inline]
fn pixel_rgb565(buf: &[u8], i: usize) -> u16 {
    let Some(&[lo, hi]) = buf.get(i * 2..).and_then(|b| b.first_chunk::<2>()) else { return 0 };
    let c = lo as u16 | (hi as u16) << 8;
    // 0rrrrrgggggbbbbb -> rrrrrggggggbbbbb, the green's top bit repeated
    ((c & 0x7C00) << 1) | ((c & 0x03E0) << 1) | ((c >> 4) & 0x20) | (c & 0x1F)
}

#[cfg(nodem_mode = "rgb565")]
#[inline]
fn pixel_rgb565(buf: &[u8], i: usize) -> u16 {
    let Some(&[lo, hi]) = buf.get(i * 2..).and_then(|b| b.first_chunk::<2>()) else { return 0 };
    lo as u16 | (hi as u16) << 8
}

#[cfg(not(any(nodem_mode = "rgb555", nodem_mode = "rgb565")))]
#[inline]
fn pixel_rgb565(buf: &[u8], i: usize) -> u16 {
    let (r, g, b) = pixel_rgb(buf, i);
    ((r as u16 & 0xF8) << 8) | ((g as u16 & 0xFC) << 3) | (b as u16 >> 3)
}

/// 8-bit red, green, blue.
pub type Rgb = (u8, u8, u8);
pub const BLACK: Rgb = (0, 0, 0);
pub const WHITE: Rgb = (255, 255, 255);

/// Scales a `max`-valued channel up to 0..=255 - nonzero stays nonzero.
const fn scale(v: u32, max: u32) -> u8 {
    (v * 255 / max) as u8
}

/// The colour of framebuffer pixel number `i` (row-major), `BLACK` if `i` is
/// out of range. The layouts mirror `nodem_rs::Surface::draw_pixel_unsafe`
/// and `nodem_rs::Color::from_rgb` for the `nodem_mode` cfg set in
/// `.cargo/config.toml`. A raw value other than 0 never decodes to `BLACK`
/// (so "lit" on a monochrome panel is simply "not `BLACK`"); with no
/// `nodem_mode` the 1-bit pixels are `WHITE` or `BLACK`.
#[cfg(not(any(nodem_mode = "rgb332", nodem_mode = "rgb444", nodem_mode = "rgb555", nodem_mode = "rgb565", nodem_mode = "rgb666", nodem_mode = "rgb24")))]
fn pixel_rgb(buf: &[u8], i: usize) -> Rgb {
    // 1 bit/pixel, MSB first
    if buf.get(i / 8).is_some_and(|b| (b >> (7 - i % 8)) & 1 != 0) { WHITE } else { BLACK }
}

/// 1 byte/pixel: rrrgggbb.
#[cfg(nodem_mode = "rgb332")]
fn pixel_rgb(buf: &[u8], i: usize) -> Rgb {
    const TABLE: [Rgb; 256] = {
        let mut t = [BLACK; 256];
        let mut c = 0;
        while c < 256 {
            t[c] = (scale(c as u32 >> 5 & 7, 7), scale(c as u32 >> 2 & 7, 7), scale(c as u32 & 3, 3));
            c += 1;
        }
        t
    };
    buf.get(i).map_or(BLACK, |&c| TABLE[c as usize])
}

/// 12 bits/pixel, packed with no padding (two pixels in three bytes): three
/// nibbles per pixel, red then green then blue (rrrrggggbbbb), the nibbles
/// of the whole framebuffer following each other high nibble of a byte
/// first - see `nodem_rs::Surface::draw_pixel_unsafe`.
#[cfg(nodem_mode = "rgb444")]
fn pixel_rgb(buf: &[u8], i: usize) -> Rgb {
    let nibble = |n: usize| buf.get(n / 2).map(|&b| (b >> (4 * (1 - n % 2)) & 15) as u32);
    let (Some(r), Some(g), Some(b)) = (nibble(i * 3), nibble(i * 3 + 1), nibble(i * 3 + 2)) else { return BLACK };
    (scale(r, 15), scale(g, 15), scale(b, 15))
}

/// 2 bytes/pixel, little endian: 0rrrrrgggggbbbbb (top bit unused).
#[cfg(nodem_mode = "rgb555")]
fn pixel_rgb(buf: &[u8], i: usize) -> Rgb {
    let Some(&[lo, hi]) = buf.get(i * 2..).and_then(|b| b.first_chunk::<2>()) else { return BLACK };
    let c = lo as u32 | (hi as u32) << 8;
    (scale(c >> 10 & 31, 31), scale(c >> 5 & 31, 31), scale(c & 31, 31))
}

/// 2 bytes/pixel, little endian: rrrrrggggggbbbbb.
#[cfg(nodem_mode = "rgb565")]
fn pixel_rgb(buf: &[u8], i: usize) -> Rgb {
    let Some(&[lo, hi]) = buf.get(i * 2..).and_then(|b| b.first_chunk::<2>()) else { return BLACK };
    let c = lo as u32 | (hi as u32) << 8;
    (scale(c >> 11, 31), scale(c >> 5 & 63, 63), scale(c & 31, 31))
}

/// 3 bytes/pixel: red, green, blue; 6 bits per channel for "rgb666", 8 for
/// "rgb24".
#[cfg(any(nodem_mode = "rgb666", nodem_mode = "rgb24"))]
fn pixel_rgb(buf: &[u8], i: usize) -> Rgb {
    let Some(&[r, g, b]) = buf.get(i * 3..).and_then(|b| b.first_chunk::<3>()) else { return BLACK };
    #[cfg(nodem_mode = "rgb666")]
    return (scale(r as u32 & 63, 63), scale(g as u32 & 63, 63), scale(b as u32 & 63, 63));
    #[cfg(nodem_mode = "rgb24")]
    return (r, g, b);
}
