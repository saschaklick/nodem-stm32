//! SSD1306 / SH1106 OLED over I2C, as nodem output driver "oled".
//!
//! The panel is refreshed one 8-pixel page per `step` call (a page is ~3 ms
//! of I2C at 400 kHz), and only the pages whose content changed are sent.

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

use crate::bus;
use crate::clock;
use crate::driver::{DriverKind, DriverView};
use crate::global::{Global, OledConnectionStatus, DISPLAY_BUFFER_OLED};
use crate::store;

pub(crate) const NVS_KEY_CONFIG: &str = "drivers/oled";
pub(crate) const NVS_VALUE_MAX_LEN: usize = 48;

const I2C_ADDRESS: u8 = 0x3C;

/// Widest display RAM any supported controller has (SH1106: 132 columns).
const MAX_COLS: usize = 132;
const MAX_SEGMENTS: usize = 64 / 8;


/// I2C control bytes, as the SSD1306-family controllers take them in front
/// of every byte (Co=1) or run of bytes (Co=0): D/C#=0 for commands, 1 for
/// display RAM data.
const CONTROL_COMMANDS: u8 = 0x00;
const CONTROL_COMMAND_SINGLE: u8 = 0x80;
const CONTROL_DATA: u8 = 0x40;

/// The controller chips an `OledConfig` can drive - its "<protocol>" field.
/// Each one knows its display RAM layout, the panel sizes it supports, and
/// the bytes that init it, switch it off, and address one segment (8-pixel
/// page) of a frame - every one of those a single I2C write, so a chip only
/// builds buffers and never touches the bus itself. A new chip gets a
/// variant here, an entry in `ALL`, and its arm in every `match` below.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum OledChip {
    Ssd1306,
    Sh1106,
}

impl OledChip {
    const ALL: [OledChip; 2] = [OledChip::Ssd1306, OledChip::Sh1106];

    /// The "<protocol>" name in `NVS_KEY_CONFIG`.
    fn name(self) -> &'static str {
        match self {
            Self::Ssd1306 => "ssd1306",
            Self::Sh1106 => "sh1106",
        }
    }

    fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|chip| chip.name() == name)
    }

    /// The panel sizes (width, height) this chip is known to drive -
    /// anything else is rejected by `OledConfig::parse`.
    fn sizes(self) -> &'static [(u8, u8)] {
        match self {
            Self::Ssd1306 => &ssd1306::SIZES,
            Self::Sh1106 => &sh1106::SIZES,
        }
    }

    /// The controller's display RAM, in pixels (columns, rows) - at most
    /// `MAX_COLS` x `MAX_SEGMENTS * 8`.
    fn ram_size(self) -> (u8, u8) {
        match self {
            Self::Ssd1306 => ssd1306::RAM_SIZE,
            Self::Sh1106 => sh1106::RAM_SIZE,
        }
    }

    /// Where a `width`x`height` panel's glass usually starts in display RAM
    /// (columns, rows) - `OledConfig::x`/`y` come on top of this.
    fn ram_offset(self, width: u8, height: u8) -> (u8, u8) {
        match self {
            Self::Ssd1306 => ssd1306::ram_offset(width, height),
            Self::Sh1106 => sh1106::ram_offset(width, height),
        }
    }

    /// Appends the init sequence, as one I2C write, to `buf`.
    fn init_commands(self, width: u8, height: u8, buf: &mut Vec<u8>) {
        match self {
            Self::Ssd1306 => ssd1306::init_commands(width, height, buf),
            Self::Sh1106 => sh1106::init_commands(width, height, buf),
        }
    }

    /// Appends the switch-off command, as one I2C write, to `buf`.
    fn off_commands(self, buf: &mut Vec<u8>) {
        match self {
            Self::Ssd1306 => ssd1306::off_commands(buf),
            Self::Sh1106 => sh1106::off_commands(buf),
        }
    }

    /// Appends what points display RAM at page `page` of `area` and
    /// switches to data, to `buf` - the page's `area.cols` bytes (one per
    /// column, LSB at the top) follow it in the same I2C write. At most
    /// `MAX_HEADER_LEN` bytes.
    fn segment_header(self, area: &DrawArea, page: u8, buf: &mut Vec<u8>) {
        match self {
            Self::Ssd1306 => ssd1306::segment_header(area, page, buf),
            Self::Sh1106 => sh1106::segment_header(area, page, buf),
        }
    }
}

/// A rectangle of display RAM, in columns and whole 8-pixel pages.
#[derive(Clone, Copy, Debug)]
struct DrawArea {
    col: u8,
    page: u8,
    cols: u8,
    pages: u8,
}

/// SSD1306: 128x64 display RAM. The init sequence (and per-size
/// settings/offsets) is the one the `ssd1306` crate used before, at its
/// `DisplayRotation::Rotate0` - rotation is done in software, by
/// `OledConfig::pixel`.
mod ssd1306 {
    use alloc::vec::Vec;
    use super::{DrawArea, CONTROL_COMMANDS, CONTROL_COMMAND_SINGLE, CONTROL_DATA};

    pub(super) const SIZES: [(u8, u8); 6] = [(128, 64), (128, 32), (96, 16), (72, 40), (64, 48), (64, 32)];
    pub(super) const RAM_SIZE: (u8, u8) = (128, 64);

    const DISPLAY_OFF: u8 = 0xAE;
    const DISPLAY_ON: u8 = 0xAF;
    const CLOCK_DIV: u8 = 0xD5;
    const MULTIPLEX: u8 = 0xA8;
    const DISPLAY_OFFSET: u8 = 0xD3;
    const START_LINE_0: u8 = 0x40;
    const CHARGE_PUMP: u8 = 0x8D;
    const ADDRESS_MODE: u8 = 0x20;
    const ADDRESS_MODE_HORIZONTAL: u8 = 0x00;
    const COM_PINS: u8 = 0xDA;
    const INTERNAL_IREF: u8 = 0xAD;
    const SEGMENT_REMAP_ON: u8 = 0xA1;
    const COM_SCAN_REVERSED: u8 = 0xC8;
    const PRECHARGE: u8 = 0xD9;
    const CONTRAST: u8 = 0x81;
    const VCOMH_DESELECT: u8 = 0xDB;
    const ALL_ON_OFF: u8 = 0xA4;
    const INVERT_OFF: u8 = 0xA6;
    const SCROLL_OFF: u8 = 0x2E;
    const COLUMN_ADDRESS: u8 = 0x21;
    const PAGE_ADDRESS: u8 = 0x22;

    pub(super) fn ram_offset(width: u8, height: u8) -> (u8, u8) {
        match (width, height) {
            (72, 40) => (28, 0),
            (64, 48) | (64, 32) => (32, 0),
            _ => (0, 0),
        }
    }

    pub(super) fn init_commands(width: u8, height: u8, buf: &mut Vec<u8>) {
        // Alternative COM pin layout for the 64-row-wired panels,
        // sequential for the 32/16-row ones.
        let com_pins = match (width, height) {
            (128, 32) | (96, 16) => 0x02,
            _ => 0x12,
        };

        buf.push(CONTROL_COMMANDS);
        buf.extend_from_slice(&[DISPLAY_OFF]);
        buf.extend_from_slice(&[CLOCK_DIV, 0x80]);
        buf.extend_from_slice(&[MULTIPLEX, height - 1]);
        buf.extend_from_slice(&[DISPLAY_OFFSET, 0]);
        buf.extend_from_slice(&[START_LINE_0]);
        buf.extend_from_slice(&[CHARGE_PUMP, 0x14]);
        buf.extend_from_slice(&[ADDRESS_MODE, ADDRESS_MODE_HORIZONTAL]);
        buf.extend_from_slice(&[COM_PINS, com_pins]);
        if (width, height) == (72, 40) {
            // Internal current reference on, at 240uA.
            buf.extend_from_slice(&[INTERNAL_IREF, 0x30]);
        }
        buf.extend_from_slice(&[SEGMENT_REMAP_ON, COM_SCAN_REVERSED]);
        buf.extend_from_slice(&[PRECHARGE, 0x21]);
        buf.extend_from_slice(&[CONTRAST, 0x5F]);
        buf.extend_from_slice(&[VCOMH_DESELECT, 0x40]);
        buf.extend_from_slice(&[ALL_ON_OFF, INVERT_OFF, SCROLL_OFF, DISPLAY_ON]);
    }

    pub(super) fn off_commands(buf: &mut Vec<u8>) {
        buf.extend_from_slice(&[CONTROL_COMMANDS, DISPLAY_OFF]);
    }

    /// A one-page column/page window, each command byte behind its own
    /// Co=1 control byte, then the data control byte - 13 bytes.
    pub(super) fn segment_header(area: &DrawArea, page: u8, buf: &mut Vec<u8>) {
        let page = area.page + page;
        for byte in [COLUMN_ADDRESS, area.col, area.col + area.cols - 1, PAGE_ADDRESS, page, page] {
            buf.extend_from_slice(&[CONTROL_COMMAND_SINGLE, byte]);
        }
        buf.push(CONTROL_DATA);
    }
}

/// SH1106: 132x64 display RAM, of which a 128x64 panel shows columns 2..130.
/// Page addressing only - no column/page window and no auto-advance to the
/// next page - which a segment per page, each with its own page/column
/// address, suits as it is. The init sequence is the SSD1306's minus what
/// the SH1106 lacks (addressing mode, `0x8D` charge pump, scroll), with its
/// DC-DC converter (`0xAD`) and pump voltage instead, and the datasheet's
/// reset values for precharge/VCOMH.
mod sh1106 {
    use alloc::vec::Vec;
    use super::{DrawArea, CONTROL_COMMANDS, CONTROL_COMMAND_SINGLE, CONTROL_DATA};

    pub(super) const SIZES: [(u8, u8); 1] = [(128, 64)];
    pub(super) const RAM_SIZE: (u8, u8) = (132, 64);

    const DISPLAY_OFF: u8 = 0xAE;
    const DISPLAY_ON: u8 = 0xAF;
    const CLOCK_DIV: u8 = 0xD5;
    const MULTIPLEX: u8 = 0xA8;
    const DISPLAY_OFFSET: u8 = 0xD3;
    const START_LINE_0: u8 = 0x40;
    const DC_DC: u8 = 0xAD;
    const DC_DC_ON: u8 = 0x8B;
    const PUMP_VOLTAGE_8V0: u8 = 0x32;
    const COM_PINS: u8 = 0xDA;
    const SEGMENT_REMAP_ON: u8 = 0xA1;
    const COM_SCAN_REVERSED: u8 = 0xC8;
    const PRECHARGE: u8 = 0xD9;
    const CONTRAST: u8 = 0x81;
    const VCOMH_DESELECT: u8 = 0xDB;
    const ALL_ON_OFF: u8 = 0xA4;
    const INVERT_OFF: u8 = 0xA6;
    const PAGE_ADDRESS: u8 = 0xB0;
    const COLUMN_LOW: u8 = 0x00;
    const COLUMN_HIGH: u8 = 0x10;

    pub(super) fn ram_offset(width: u8, _height: u8) -> (u8, u8) {
        ((RAM_SIZE.0 - width) / 2, 0)
    }

    pub(super) fn init_commands(_width: u8, height: u8, buf: &mut Vec<u8>) {
        buf.push(CONTROL_COMMANDS);
        buf.extend_from_slice(&[DISPLAY_OFF]);
        buf.extend_from_slice(&[CLOCK_DIV, 0x80]);
        buf.extend_from_slice(&[MULTIPLEX, height - 1]);
        buf.extend_from_slice(&[DISPLAY_OFFSET, 0]);
        buf.extend_from_slice(&[START_LINE_0]);
        buf.extend_from_slice(&[DC_DC, DC_DC_ON, PUMP_VOLTAGE_8V0]);
        buf.extend_from_slice(&[COM_PINS, 0x12]);
        buf.extend_from_slice(&[SEGMENT_REMAP_ON, COM_SCAN_REVERSED]);
        buf.extend_from_slice(&[PRECHARGE, 0x22]);
        buf.extend_from_slice(&[CONTRAST, 0x80]);
        buf.extend_from_slice(&[VCOMH_DESELECT, 0x35]);
        buf.extend_from_slice(&[ALL_ON_OFF, INVERT_OFF, DISPLAY_ON]);
    }

    pub(super) fn off_commands(buf: &mut Vec<u8>) {
        buf.extend_from_slice(&[CONTROL_COMMANDS, DISPLAY_OFF]);
    }

    /// Page address plus the start column's low/high nibble, each behind its
    /// own Co=1 control byte, then the data control byte - 7 bytes.
    pub(super) fn segment_header(area: &DrawArea, page: u8, buf: &mut Vec<u8>) {
        let page = area.page + page;
        for byte in [PAGE_ADDRESS | page, COLUMN_LOW | (area.col & 0x0F), COLUMN_HIGH | (area.col >> 4)] {
            buf.extend_from_slice(&[CONTROL_COMMAND_SINGLE, byte]);
        }
        buf.push(CONTROL_DATA);
    }
}
/// "<protocol>:<width>:<height>:<x>:<y>[:<rotation>]", e.g. the default
/// "ssd1306:128:64:0:0". `protocol` is an `OledChip` name ("ssd1306" or
/// "sh1106"); `width`/`height` is the panel's own size (one of
/// that chip's `OledChip::sizes`), `rotation` (0/90/180/270, clockwise,
/// default 0) how the output is turned on the panel, and `x`/`y` a hardware
/// offset into the controller's display RAM, on top of the chip's per-size
/// `OledChip::ram_offset` - where the draw area starts, for glass that
/// doesn't sit where that assumes. `y` is in pixels but the controller
/// addresses whole 8-pixel pages, so it must be a multiple of 8. Whatever
/// would land past the controller's RAM is cut off. Which
/// part of the nodem framebuffer the output shows is a separate, software
/// mapping: the "oled" device entry in "#nodem" - see `DriverView`. An empty value or an
/// unknown protocol disables the display: it is neither initialized nor sent
/// any data (`Global::oled_config` is `None`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct OledConfig {
    pub chip: OledChip,
    pub width: u8,
    pub height: u8,
    pub x: u16,
    pub y: u16,
    pub rotation: u16,
}

impl Default for OledConfig {
    fn default() -> Self {
        Self { chip: OledChip::Ssd1306, width: 128, height: 64, x: 0, y: 0, rotation: 0 }
    }
}

impl OledConfig {
    /// `Ok(None)` for a disabled display (empty, or not an `OledChip`
    /// name); `Err(())` for a known chip's value with missing/extra fields,
    /// a size not in its `OledChip::sizes`, an `x`/`y` outside its display
    /// RAM or a `y` that isn't a multiple of 8, or a rotation other than
    /// 0/90/180/270.
    pub(crate) fn parse(s: &str) -> Result<Option<Self>, ()> {
        let mut fields = s.trim().split(':').map(str::trim);
        let Some(chip) = fields.next().and_then(OledChip::from_name) else {
            return Ok(None);
        };

        let width: u8 = fields.next().ok_or(())?.parse().map_err(|_| ())?;
        let height: u8 = fields.next().ok_or(())?.parse().map_err(|_| ())?;
        let x: u16 = fields.next().ok_or(())?.parse().map_err(|_| ())?;
        let y: u16 = fields.next().ok_or(())?.parse().map_err(|_| ())?;
        let rotation: u16 = match fields.next() {
            Some(r) => r.parse().map_err(|_| ())?,
            None => 0,
        };
        if fields.next().is_some() {
            return Err(());
        }

        let (ram_cols, ram_rows) = chip.ram_size();
        if !chip.sizes().contains(&(width, height))
            || x >= ram_cols as u16
            || y >= ram_rows as u16
            || y % 8 != 0
            || ![0, 90, 180, 270].contains(&rotation)
        {
            return Err(());
        }

        Ok(Some(Self { chip, width, height, x, y, rotation }))
    }

    /// Rotation is only written when non-zero, so the default round-trips
    /// to exactly "ssd1306:128:64:0:0".
    pub(crate) fn to_nvs_string(&self) -> String {
        let mut s = format!("{}:{}:{}:{}:{}", self.chip.name(), self.width, self.height, self.x, self.y);
        if self.rotation != 0 {
            s.push_str(&format!(":{}", self.rotation));
        }
        s
    }

    /// The panel's size as seen after `rotation` - width and height swap
    /// for 90/270.
    fn rotated_size(&self) -> (usize, usize) {
        let (w, h) = (self.width as usize, self.height as usize);
        if self.rotation % 180 == 90 { (h, w) } else { (w, h) }
    }

    /// The draw area in display RAM: the chip's own offset for this panel
    /// size plus the configured hardware offset, cut off at the RAM's edge
    /// (`y` and every supported `height` are whole pages, so `pages` is too).
    fn draw_area(&self) -> DrawArea {
        let (ram_cols, ram_rows) = self.chip.ram_size();
        let (off_x, off_y) = self.chip.ram_offset(self.width, self.height);
        let col = off_x.saturating_add(self.x as u8);
        let row = off_y.saturating_add(self.y as u8);
        DrawArea {
            col,
            page: row / 8,
            cols: self.width.min(ram_cols.saturating_sub(col)),
            pages: self.height.min(ram_rows.saturating_sub(row)) / 8,
        }
    }

    /// This frame's output, mapped into nodem as the "oled" device.
    fn view<'a>(&self, g: &'a Global) -> DriverView<'a> {
        let (w, h) = self.rotated_size();
        DriverView::new(g, DriverKind::Oled, w, h)
    }

    /// Whether panel pixel `(px, py)` is lit: turned by `rotation` into
    /// `view`'s coordinates.
    fn pixel(&self, view: &DriverView, px: usize, py: usize) -> bool {
        let (w, h) = (self.width as usize, self.height as usize);
        let (rx, ry) = match self.rotation {
            90 => (py, w - 1 - px),
            180 => (w - 1 - px, h - 1 - py),
            270 => (h - 1 - py, px),
            _ => (px, py),
        };
        view.pixel(rx, ry)
    }
}

/// Minimum time between two refreshes of the panel.
const MIN_FRAME_INTERVAL_MS: u32 = 40;
/// A refresh that failed this many times in a row reinitializes the panel.
const MAX_ATTEMPTS: u8 = 3;

fn hash(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |h, &b| (h ^ b as u64).wrapping_mul(0x0100_0000_01b3))
}

fn write(bytes: &[u8]) -> Result<(), ()> {
    bus::with(|i2c| i2c.write(I2C_ADDRESS, bytes)).map_err(|e| {
        log::warn!("oled i2c write failed: {e:?}");
    })
}

/// A configured, running display: what `Oled::step` works on.
struct Display {
    config: OledConfig,
    area: DrawArea,
    sent: [Option<u64>; MAX_SEGMENTS],
    initialized: bool,
    /// Next page to send in the pass in progress, `None` between passes.
    page: Option<u8>,
    /// Set when the first page of a pass had to be resent after a failure.
    failures: u8,
    /// Force a full redraw on the next pass (after init).
    force: bool,
    next_pass_at: u32,
    prep: Vec<u8>,
    /// Snapshot of the whole frame (`area.cols` bytes per page, pages one
    /// after another), taken when a pass starts, so every page of a pass
    /// comes from the same frame even if the VM redraws meanwhile.
    frame: [u8; MAX_COLS * MAX_SEGMENTS],
}

impl Display {
    fn new(config: OledConfig) -> Self {
        Self {
            config,
            area: config.draw_area(),
            sent: [None; MAX_SEGMENTS],
            initialized: false,
            page: None,
            failures: 0,
            force: true,
            next_pass_at: 0,
            prep: Vec::with_capacity(16 + MAX_COLS),
            frame: [0; MAX_COLS * MAX_SEGMENTS],
        }
    }

    fn init(&mut self) -> Result<(), ()> {
        self.sent = [None; MAX_SEGMENTS];
        self.prep.clear();
        self.config.chip.init_commands(self.config.width, self.config.height, &mut self.prep);
        let result = write(&self.prep);
        self.initialized = result.is_ok();
        self.force = true;
        result
    }

    fn off(&mut self) {
        self.prep.clear();
        self.config.chip.off_commands(&mut self.prep);
        let _ = write(&self.prep);
    }

    /// Renders every page of the current frame into `frame`.
    fn snapshot(&mut self, g: &Global) {
        let view = self.config.view(g);
        let cols = self.area.cols as usize;
        for page in 0..self.area.pages as usize {
            let row = page * 8;
            for col in 0..cols {
                let mut byte = 0u8;
                for b in 0..8 {
                    byte |= (self.config.pixel(&view, col, row + b) as u8) << b;
                }
                self.frame[page * cols + col] = byte;
            }
        }
    }

    /// Builds the header + column bytes of one page into `prep`, from the
    /// snapshot.
    fn prepare(&mut self, page: u8) {
        self.prep.clear();
        self.config.chip.segment_header(&self.area, page, &mut self.prep);
        let cols = self.area.cols as usize;
        let start = page as usize * cols;
        self.prep.extend_from_slice(&self.frame[start..start + cols]);
    }

    /// Does one unit of work: sends one changed page, or skips over
    /// unchanged ones. Returns `Err` after `MAX_ATTEMPTS` failed writes.
    fn step_page(&mut self, g: &mut Global) -> Result<(), ()> {
        let Some(page) = self.page else {
            let dirty = g.display_buffer_dirty[DISPLAY_BUFFER_OLED];
            if (dirty || self.force) && clock::reached(self.next_pass_at) {
                g.display_buffer_dirty[DISPLAY_BUFFER_OLED] = false;
                self.force = false;
                self.snapshot(g);
                self.page = Some(0);
            }
            return Ok(());
        };

        if page >= self.area.pages {
            self.page = None;
            self.next_pass_at = clock::millis().wrapping_add(MIN_FRAME_INTERVAL_MS);
            return Ok(());
        }

        self.prepare(page);
        let h = hash(&self.prep);
        if self.sent[page as usize] != Some(h) {
            if write(&self.prep).is_err() {
                g.oled_status.errors += 1;
                self.failures += 1;
                // retry this page on the next step
                return if self.failures >= MAX_ATTEMPTS { Err(()) } else { Ok(()) };
            }
            self.sent[page as usize] = Some(h);
        }
        self.failures = 0;
        self.page = Some(page + 1);
        Ok(())
    }
}

/// The OLED output task - call `step` from the main loop as often as it
/// goes round; every call does at most one page worth of I2C.
#[derive(Default)]
pub struct Oled {
    display: Option<Display>,
}

impl Oled {
    pub fn step(&mut self, g: &mut Global) {
        let wanted = g.oled_config;

        // (Re)configure when the wanted config changed.
        if self.display.as_ref().map(|d| d.config) != wanted {
            if let Some(mut old) = self.display.take() {
                if old.initialized {
                    old.off();
                }
            }
            match wanted {
                None => {
                    g.oled_status.status = OledConnectionStatus::Disabled;
                    return;
                }
                Some(config) => {
                    let mut d = Display::new(config);
                    g.oled_status.status = match d.init() {
                        Ok(()) => OledConnectionStatus::Connected,
                        Err(()) => {
                            log::error!("{} init failed", config.chip.name());
                            OledConnectionStatus::Failed(String::from("init"))
                        }
                    };
                    self.display = Some(d);
                }
            }
        }

        let Some(d) = self.display.as_mut() else { return };

        if !d.initialized {
            // Panel not (yet) there: try again every second.
            if clock::reached(d.next_pass_at) {
                d.next_pass_at = clock::millis().wrapping_add(1000);
                if d.init().is_ok() {
                    g.oled_status.status = OledConnectionStatus::Connected;
                }
            }
            return;
        }

        // While the TFT is active its refreshes block the loop for tens of
        // ms, so a pass spread over several steps would be interleaved with
        // them and the panel would show the update sweeping down the screen
        // (tearing). Send the whole pass back to back instead.
        let burst = g.tft_config.is_some();
        let mut result = d.step_page(g);
        while burst && result.is_ok() && d.page.is_some() {
            result = d.step_page(g);
        }

        if result.is_err() {
            log::error!("oled: {MAX_ATTEMPTS} failed writes in a row, reinitializing");
            g.oled_status.reinits += 1;
            d.page = None;
            d.failures = 0;
            g.oled_status.status = match d.init() {
                Ok(()) => OledConnectionStatus::Connected,
                Err(()) => OledConnectionStatus::Failed(String::from("reinit")),
            };
            d.next_pass_at = clock::millis().wrapping_add(1000);
        }
    }
}

/// Reads the stored config. A missing value (first boot) or a malformed one
/// for a known chip is replaced by `OledConfig::default()`; a deliberately
/// disabled value (empty / unknown protocol) is kept as it is.
pub(crate) fn read_oled_config() -> Option<OledConfig> {
    let raw = store::get_string(NVS_KEY_CONFIG);

    if let Some(raw) = raw {
        match OledConfig::parse(&raw) {
            Ok(config) => return config,
            Err(()) => log::warn!("malformed '{NVS_KEY_CONFIG}' ('{raw}'), falling back to default"),
        }
    }

    let config = OledConfig::default();
    store::set(NVS_KEY_CONFIG, &config.to_nvs_string());
    Some(config)
}
