//! The nodem framebuffer's shape and which output driver shows which part of
//! it (`#nodem`), persisted in the config store.

use alloc::format;
use alloc::string::String;

use crate::driver::{DeviceMapping, DriverKind, MAX_DEVICES};
use crate::store;

pub(crate) const NVS_KEY_LAST_PAGE: &str = "nodem/last_page";
pub(crate) const NVS_KEY_CONFIG: &str = "nodem/nodem";

/// Upper bound on either `NodemConfig` dimension - keeps the framebuffer
/// (`width * height / 8` bytes at 1 bit/pixel) to a sane heap allocation and
/// every coordinate well within `nodem_rs`'s `PosX`/`PosY` (`i16`).
const MAX_DIMENSION: u16 = 1024;

/// An axis of the framebuffer is only halved (see `NodemConfig::halved`) while
/// it is at least this many pixels, so it never gets smaller than half this.
const MIN_HALVABLE: u16 = 16;

/// Longest `NodemConfig::to_nvs_string` can get: the geometry plus
/// `MAX_DEVICES` entries of at most "oled:-32768:-32768:255:255".
pub(crate) const NVS_VALUE_MAX_LEN: usize = 16 + MAX_DEVICES * 28;

/// Shape of the nodem DOM framebuffer (`Global::display_buffer`) and which
/// drivers show which part of it, persisted as `NVS_KEY_CONFIG` in the form
/// "<width>:<height>:<bits_per_pixel>[,<device>...]", e.g.
/// "128:64:1,oled:0:0:1:1". Only 1 bit/pixel is supported for now. Each
/// `<device>` is a `DeviceMapping` (up to `MAX_DEVICES`, one per driver); a
/// driver without one gets nothing from nodem and shows `DriverView`'s
/// fallback frame instead. The framebuffer and the DOM's `Surface` are sized
/// from it in `Global::new` at boot, and it's applied live by
/// `Global::resize_display` whenever "#nodem"/"#factory" writes it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct NodemConfig {
    pub width: u16,
    pub height: u16,
    pub bits_per_pixel: u8,
    pub devices: [Option<DeviceMapping>; MAX_DEVICES],
}

impl Default for NodemConfig {
    /// "128:64:1,oled:0:0:1:1" - the OLED mapped pixel for pixel, so a fresh
    /// or factory-reset device still shows its status on it.
    fn default() -> Self {
        let mut devices = [None; MAX_DEVICES];
        devices[0] = Some(DeviceMapping { driver: DriverKind::Oled, x: 0, y: 0, scale_x: 1, scale_y: 1 });
        Self { width: 128, height: 64, bits_per_pixel: BITS_PER_PIXEL, devices }
    }
}

/// Bits per framebuffer pixel of the `nodem_mode` this firmware is built for
/// (1 without the cfg, 8 for rgb332, ...) - the only `bits_per_pixel` a
/// `NodemConfig` can have, as `nodem_rs::Surface` draws in just that format.
pub(crate) const BITS_PER_PIXEL: u8 = nodem_rs::Color::BITS_PER_PIXEL as u8;

impl NodemConfig {
    /// `None` for a geometry that isn't exactly three colon-separated
    /// fields, a `width`/`height` outside `1..=MAX_DIMENSION`, a
    /// missing `bits_per_pixel` field (its value is ignored, `BITS_PER_PIXEL`
    /// is always used), more than `MAX_DEVICES` devices, a
    /// device `DeviceMapping::parse` rejects, or a driver mapped twice.
    /// Empty device fields (e.g. a trailing comma) are skipped.
    pub(crate) fn parse(s: &str) -> Option<Self> {
        let mut entries = s.split(',').map(str::trim);

        let mut fields = entries.next()?.split(':').map(str::trim);
        let width: u16 = fields.next()?.parse().ok()?;
        let height: u16 = fields.next()?.parse().ok()?;
        // The depth field is kept in the format but ignored: the framebuffer
        // is always in the pixel format this firmware is built for.
        fields.next()?;
        let bits_per_pixel = BITS_PER_PIXEL;
        if fields.next().is_some() {
            return None;
        }

        if !(1..=MAX_DIMENSION).contains(&width) || !(1..=MAX_DIMENSION).contains(&height) {
            return None;
        }

        let mut devices = [None; MAX_DEVICES];
        let mut count = 0;
        for entry in entries.filter(|e| !e.is_empty()) {
            let device = DeviceMapping::parse(entry)?;
            if count == MAX_DEVICES || devices.iter().flatten().any(|d: &DeviceMapping| d.driver == device.driver) {
                return None;
            }
            devices[count] = Some(device);
            count += 1;
        }

        Some(Self { width, height, bits_per_pixel, devices })
    }

    pub(crate) fn to_nvs_string(&self) -> String {
        let mut s = format!("{}:{}:{}", self.width, self.height, self.bits_per_pixel);
        for device in self.devices.iter().flatten() {
            s.push(',');
            s.push_str(&device.to_nvs_string());
        }
        s
    }

    /// Whether the framebuffer itself differs - `devices` aside.
    pub(crate) fn same_geometry(&self, other: &Self) -> bool {
        (self.width, self.height, self.bits_per_pixel) == (other.width, other.height, other.bits_per_pixel)
    }

    /// This config at half the framebuffer size along each axis that is
    /// still at least `MIN_HALVABLE` pixels, every device's scale doubled
    /// (and its offset halved) along it, so the drivers show the same area at
    /// the same size. `None` if no axis can be halved or a scale would
    /// overflow.
    pub(crate) fn halved(&self) -> Option<Self> {
        let (hx, hy) = (self.width >= MIN_HALVABLE, self.height >= MIN_HALVABLE);
        if !hx && !hy {
            return None;
        }
        let mut out = *self;
        if hx {
            out.width /= 2;
        }
        if hy {
            out.height /= 2;
        }
        for device in out.devices.iter_mut().flatten() {
            if (hx && device.scale_x > 127) || (hy && device.scale_y > 127) {
                return None;
            }
            if hx {
                device.scale_x *= 2;
                device.x /= 2;
            }
            if hy {
                device.scale_y *= 2;
                device.y /= 2;
            }
        }
        Some(out)
    }

    /// `halved` up to `times` times (as often as it can).
    pub(crate) fn halved_times(&self, times: u8) -> (Self, u8) {
        let mut cfg = *self;
        let mut done = 0;
        while done < times {
            let Some(next) = cfg.halved() else { break };
            cfg = next;
            done += 1;
        }
        (cfg, done)
    }

    pub(crate) fn mapping(&self, driver: DriverKind) -> Option<DeviceMapping> {
        self.devices.iter().flatten().find(|d| d.driver == driver).copied()
    }

    /// Framebuffer size in bytes - pixels are packed contiguously, row after
    /// row with no per-row padding (see `nodem_rs::Surface::draw_pixel`).
    pub(crate) fn buffer_len(&self) -> usize {
        (self.width as usize * self.height as usize * self.bits_per_pixel as usize).div_ceil(8)
    }
}

/// Reads the stored config; a missing or unparseable value (first boot) is
/// replaced in the store by `NodemConfig::default()`, so "#cfg" shows what's
/// actually in use.
pub(crate) fn read_nodem_config() -> NodemConfig {
    let raw = store::get_string(NVS_KEY_CONFIG);

    if let Some(config) = raw.as_deref().and_then(NodemConfig::parse) {
        return config;
    }
    if let Some(raw) = raw {
        log::warn!("malformed '{NVS_KEY_CONFIG}' ('{raw}'), falling back to default");
    }

    let config = NodemConfig::default();
    store::set(NVS_KEY_CONFIG, &config.to_nvs_string());
    config
}
