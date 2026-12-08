use alloc::format;
use alloc::string::String;

use crate::clock;

use crate::global::{Global, Rgb, BLACK, WHITE};

/// How many `DeviceMapping`s `NodemConfig` holds at most.
pub const MAX_DEVICES: usize = 4;

/// The output drivers a `DeviceMapping` can name.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DriverKind {
    Iled,
    Oled,
    Tft,
}

impl DriverKind {
    fn parse(s: &str) -> Option<Self> {
        match s {
            "iled" => Some(Self::Iled),
            "oled" => Some(Self::Oled),
            "tft" => Some(Self::Tft),
            _ => None,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Self::Iled => "iled",
            Self::Oled => "oled",
            Self::Tft => "tft",
        }
    }
}

/// Where a driver's output sits in the nodem framebuffer - one of
/// `NodemConfig`'s device entries, "<driver>:<x>:<y>:<scale_x>:<scale_y>",
/// e.g. "oled:0:0:2:2". A (scaled) framebuffer smaller than the driver's
/// output is centered on it - see `DriverView::pixel` - and `x`/`y` shift which
/// part of it shows there, in framebuffer pixels (negative is fine; whatever
/// ends up outside the framebuffer just reads as off). `scale_x`/`scale_y`
/// is how many driver pixels one framebuffer pixel covers (1 = pixel for
/// pixel, 2 = each framebuffer pixel two driver pixels wide).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct DeviceMapping {
    pub driver: DriverKind,
    pub x: i16,
    pub y: i16,
    pub scale_x: u8,
    pub scale_y: u8,
}

impl DeviceMapping {
    /// `None` for anything but exactly five colon-separated fields, an
    /// unknown driver, or a scale of 0.
    pub(crate) fn parse(s: &str) -> Option<Self> {
        let mut fields = s.split(':').map(str::trim);
        let driver = DriverKind::parse(fields.next()?)?;
        let x: i16 = fields.next()?.parse().ok()?;
        let y: i16 = fields.next()?.parse().ok()?;
        let scale_x: u8 = fields.next()?.parse().ok()?;
        let scale_y: u8 = fields.next()?.parse().ok()?;
        if fields.next().is_some() || scale_x == 0 || scale_y == 0 {
            return None;
        }
        Some(Self { driver, x, y, scale_x, scale_y })
    }

    pub(crate) fn to_nvs_string(&self) -> String {
        format!("{}:{}:{}:{}:{}", self.driver.name(), self.x, self.y, self.scale_x, self.scale_y)
    }
}

/// One frame's worth of what a driver shows, `width`x`height` of its own
/// pixels: built fresh (`new`) by `iled_task`/`oled_task` each time they
/// sample, then queried pixel by pixel (`pixel`). Resolves the driver's
/// `DeviceMapping` from `Global::nodem_config` once up front - so a "#nodem"
/// change shows up on the very next frame - and maps each driver pixel into
/// the nodem framebuffer through it. A driver with no mapping gets nothing
/// from nodem; it shows `fallback_pixel`'s blinking dotted frame instead.
pub struct DriverView<'a> {
    g: &'a Global,
    mapping: Option<DeviceMapping>,
    // `mapping`'s per-axis constants, worked out once in `new` instead of
    // for every one of the thousands of `pixel` calls per frame.
    ax: Axis,
    ay: Axis,
    width: usize,
    height: usize,
    // 0/1, flipping once a second - which half of the fallback frame's dots
    // is lit.
    phase: usize,
}

/// `d -> shift + (d - margin) / scale` along one axis; see `DriverView::pixel`.
#[derive(Clone, Copy, Default)]
struct Axis {
    margin: i32,
    scale: i32,
    shift: i32,
}

impl Axis {
    fn new(size: usize, fb_size: u16, scale: u8, shift: i16) -> Self {
        let scale = (scale as i32).max(1);
        Self { margin: ((size as i32 - fb_size as i32 * scale) / 2).max(0), scale, shift: shift as i32 }
    }

    #[inline]
    fn map(&self, d: usize) -> i32 {
        let d = d as i32 - self.margin;
        // scale 1 is the common case and needs no division
        self.shift + if self.scale == 1 { d } else { d.div_euclid(self.scale) }
    }
}

impl<'a> DriverView<'a> {
    pub fn new(g: &'a Global, driver: DriverKind, width: usize, height: usize) -> Self {
        let mapping = g.nodem_config.mapping(driver);
        let (ax, ay) = match mapping {
            Some(m) => (
                Axis::new(width, g.nodem_config.width, m.scale_x, m.x),
                Axis::new(height, g.nodem_config.height, m.scale_y, m.y),
            ),
            None => Default::default(),
        };
        Self {
            g,
            mapping,
            ax,
            ay,
            width,
            height,
            phase: (clock::millis() / 1000 % 2) as usize,
        }
    }

    /// Whether driver pixel `(x, y)` is lit. Anything outside
    /// `width`x`height` is off. Along each axis where the framebuffer, scaled
    /// up by the mapping, is smaller than the driver's output, it's centered
    /// on it (an equal margin either side); where it's as big or bigger, it
    /// starts at the edge. Then it's shifted by the mapping's `x`/`y` - e.g.
    /// a 96x32 framebuffer at scale 1 on a 128x64 OLED starts 16 pixels in
    /// from the left and top, but on a 64x32 one at the top-left corner.
    pub fn pixel(&self, x: usize, y: usize) -> bool {
        self.rgb(x, y).is_some()
    }

    /// The framebuffer column `x` of the view shows, as `pixel` would
    /// resolve it (outside `0..width` of the framebuffer if it shows none).
    pub fn map_x(&self, x: usize) -> i32 {
        self.ax.map(x)
    }

    /// Like `map_x`, for rows.
    pub fn map_y(&self, y: usize) -> i32 {
        self.ay.map(y)
    }

    /// The rectangle `(x0, y0, x1, y1)` (end exclusive) of the view's pixels
    /// that can show the framebuffer; everything else is off. `None` if
    /// there is no device mapping (the fallback frame spans the whole view)
    /// or the framebuffer is wholly outside it.
    pub fn content_rect(&self) -> Option<(usize, usize, usize, usize)> {
        self.mapping?;
        let span = |axis: &Axis, fb: u16, size: usize| {
            let lo = (axis.margin - axis.shift * axis.scale).max(0);
            let hi = (axis.margin + (fb as i32 - axis.shift) * axis.scale).min(size as i32);
            (lo < hi).then_some((lo as usize, hi as usize))
        };
        let (x0, x1) = span(&self.ax, self.g.nodem_config.width, self.width)?;
        let (y0, y1) = span(&self.ay, self.g.nodem_config.height, self.height)?;
        Some((x0, y0, x1, y1))
    }

    /// `(margin, scale, shift)` of the x and y axis, see `Axis`.
    pub fn axes(&self) -> [(i32, i32, i32); 2] {
        [(self.ax.margin, self.ax.scale, self.ax.shift), (self.ay.margin, self.ay.scale, self.ay.shift)]
    }

    /// The view rows (end exclusive, unclipped) that show framebuffer row `fy`.
    pub fn y_span(&self, fy: i32) -> (i32, i32) {
        let lo = self.ay.margin + (fy - self.ay.shift) * self.ay.scale;
        (lo, lo + self.ay.scale)
    }

    /// Everything the view's mapping of the framebuffer depends on; when it
    /// differs from last time, so does where each framebuffer pixel shows.
    pub fn map_key(&self) -> [i32; 10] {
        [
            self.ax.margin, self.ax.scale, self.ax.shift,
            self.ay.margin, self.ay.scale, self.ay.shift,
            self.width as i32, self.height as i32,
            self.g.nodem_config.width as i32, self.g.nodem_config.height as i32,
        ]
    }

    /// Whether this driver has a device mapping, i.e. shows nodem's
    /// framebuffer rather than `fallback_pixel`'s frame.
    pub fn is_mapped(&self) -> bool {
        self.mapping.is_some()
    }

    /// Like `pixel`, but a lit pixel carries its colour: `None` is off
    /// (black, or outside the view), `Some` anything else. The fallback
    /// frame's lit pixels are `WHITE`.
    pub fn rgb(&self, x: usize, y: usize) -> Option<Rgb> {
        if x >= self.width || y >= self.height {
            return None;
        }
        if self.mapping.is_none() {
            return self.fallback_pixel(x, y).then_some(WHITE);
        }
        let c = self.g.display_rgb(self.ax.map(x), self.ay.map(y));
        (c != BLACK).then_some(c)
    }

    /// A dotted frame around the driver's whole `width`x`height`, every
    /// other pixel along the edge lit - which ones alternates once a second.
    fn fallback_pixel(&self, x: usize, y: usize) -> bool {
        let edge = x == 0 || y == 0 || x == self.width - 1 || y == self.height - 1;
        edge && (x + y + self.phase) % 2 == 0
    }
}
