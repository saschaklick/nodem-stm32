//! The command handler `Runtime::process_command` invokes for each complete
//! `#...` line from the serial port - bridges nodem-rs's transport-agnostic
//! command protocol to this firmware: "#iled", "#oled", "#nodem" to
//! configure the outputs, "#cfg"/"#stat"/"#nvs" to inspect the device,
//! "#factory", "#reset", and the "pkg" upload (see `IControlLoader` below).
//!
//! Like in nodem-esp32 it deliberately holds no reference to `Global`: the
//! caller has `Global` borrowed for the whole `process_command` call. It gets
//! a snapshot of what "#stat" reports beforehand (`update_status`), and hands
//! back what a command changed afterwards (the `take_*` methods).

use alloc::format;
use alloc::string::String;

use nodem_rs::control::{Control, ControlMode, IControl, IControlLoader, LoaderRet};
use nodem_rs::media::Media;

use crate::global::{Global, OledConnectionStatus, OledStatus, TftStatus};
use crate::iled::{self, IledConfig};
use crate::nodem::{self, NodemConfig};
use crate::oled::{self, OledConfig};
use crate::store;
use crate::tft::{self, TftConfig};

const LOADER_CHUNK_LEN: usize = 512;

#[repr(u8)]
#[derive(PartialEq)]
enum Ret {
    Ok = 0,
    Error = 1,
    MalformedValue = 2,
}

pub struct CommandListener {
    restart: bool,
    /// Set by "#iled" / "#factory": `Some(None)` means "iLED disabled".
    iled_config: Option<Option<IledConfig>>,
    nodem_config: Option<NodemConfig>,
    oled_config: Option<Option<OledConfig>>,
    tft_config: Option<Option<TftConfig>>,
    /// "#stat" was answered - lets the caller reset its change tracking.
    stat_reported: bool,
    /// A "pkg" upload finished (or "#factory" erased it): reload it.
    pkg_updated: bool,

    // Snapshot for "#stat", see `update_status`.
    oled_status: OledStatus,
    live_oled_config: Option<OledConfig>,
    live_tft_config: Option<TftConfig>,
    /// (width, height, halvings) of the framebuffer in use.
    nodem_in_use: (u16, u16, u8),
    tft_status: TftStatus,
    live_iled_config: Option<IledConfig>,
    free_heap: usize,
    pkg_size: usize,
    pkg_meta: String,
    core_temp: Option<f32>,
    /// Why the last run ended in a reset, if it was a panic; shown once.
    pub last_panic: Option<String>,

    // "pkg" upload in progress.
    pkg_written: usize,
    loader_buf: [u8; LOADER_CHUNK_LEN],
    loader_buf_len: usize,
    loader_active: bool,
    loader_failed: bool,
}

impl CommandListener {
    pub fn new() -> Self {
        Self {
            restart: false,
            iled_config: None,
            nodem_config: None,
            oled_config: None,
            tft_config: None,
            stat_reported: false,
            pkg_updated: false,
            oled_status: OledStatus::new(),
            live_oled_config: None,
            live_tft_config: None,
            nodem_in_use: (0, 0, 0),
            tft_status: TftStatus::default(),
            live_iled_config: None,
            free_heap: 0,
            pkg_size: 0,
            pkg_meta: String::new(),
            core_temp: None,
            last_panic: None,
            pkg_written: 0,
            loader_buf: [0u8; LOADER_CHUNK_LEN],
            loader_buf_len: 0,
            loader_active: false,
            loader_failed: false,
        }
    }

    pub fn take_restart(&mut self) -> bool {
        core::mem::take(&mut self.restart)
    }

    pub fn take_iled_config(&mut self) -> Option<Option<IledConfig>> {
        core::mem::take(&mut self.iled_config)
    }

    pub fn take_nodem_config(&mut self) -> Option<NodemConfig> {
        core::mem::take(&mut self.nodem_config)
    }

    pub fn take_oled_config(&mut self) -> Option<Option<OledConfig>> {
        core::mem::take(&mut self.oled_config)
    }

    pub fn take_tft_config(&mut self) -> Option<Option<TftConfig>> {
        core::mem::take(&mut self.tft_config)
    }

    pub fn take_stat_reported(&mut self) -> bool {
        core::mem::take(&mut self.stat_reported)
    }

    pub fn take_pkg_updated(&mut self) -> bool {
        core::mem::take(&mut self.pkg_updated)
    }

    /// Copies what "#stat" reports out of `Global` - call before
    /// `process_command`.
    pub fn update_status(&mut self, g: &Global) {
        self.oled_status = g.oled_status.clone();
        self.live_oled_config = g.oled_config;
        self.live_tft_config = g.tft_config;
        self.nodem_in_use = (g.nodem_config.width, g.nodem_config.height, g.nodem_halvings);
        self.tft_status = g.tft_status;
        self.live_iled_config = g.iled_config;
        self.pkg_size = g.pkg_size;
        self.pkg_meta = if g.pkg_size > 0 {
            g.runtime.surface.media.get_meta().replace(['\r', '\n'], " ")
        } else {
            String::new()
        };
        self.free_heap = crate::HEAP.free();
        self.core_temp = crate::sys::core_temp();
    }

    /// Stores `value` under `key`, `*ret` becomes `MalformedValue` if its
    /// length isn't within `min_len..=max_len` and `Error` if the flash
    /// write fails.
    fn store(&self, key: &str, value: &str, min_len: usize, max_len: usize, ret: &mut Ret) {
        if !(min_len..=max_len).contains(&value.len()) {
            log::error!("store '{key}' failed: value is {} bytes, must be {min_len}..={max_len}", value.len());
            *ret = Ret::MalformedValue;
            return;
        }
        if !store::set(key, value) {
            log::error!("store '{key}' failed: flash write error");
            *ret = Ret::Error;
        }
    }

    /// "key=value" for "#cfg" (the part of the store key after the "/").
    fn write_plain(&self, res: &mut dyn core::fmt::Write, key: &str) -> core::fmt::Result {
        let value = store::get_string(key).unwrap_or_default();
        let short = key.rsplit('/').next().unwrap_or(key);
        write!(res, "{short}={value}\r\n")
    }

    /// Makes the pkg partition read as "no pkg" without erasing it: the
    /// "PKG0" magic is overwritten with zeros (flash can always clear bits).
    fn invalidate_pkg(&mut self) {
        if store::pkg_data()[0..4] != [0xFF; 4] {
            store::pkg_write(0, &[0u8; 8]);
        }
        self.pkg_updated = true;
    }
}

impl IControl for CommandListener {
    fn process_line(&mut self, line: &str, _media: &Media, res: &mut dyn core::fmt::Write) -> (bool, core::fmt::Result) {
        let prefix = "#";
        if !line.starts_with(prefix) {
            // "page=<n>" lines are the DOM's page switch; the last page shown
            // is restored after a reset.
            if let Some(("page", value)) = line.split_once('=').map(|(k, v)| (k.trim(), v.trim())).filter(|(_, v)| v.parse::<u8>().is_ok()) {
                let mut ret = Ret::Ok;
                self.store(nodem::NVS_KEY_LAST_PAGE, value, 1, 3, &mut ret);
            }
            return (false, Ok(()));
        }

        let mut split = line[prefix.len()..].splitn(2, ',');
        let mut ret = Ret::Ok;
        let command = split.next().unwrap_or("").trim();
        let args = split.next().unwrap_or("");

        match command {
            "reset" => self.restart = true,

            // Back to the state of a freshly flashed device.
            "factory" => {
                store::remove(nodem::NVS_KEY_LAST_PAGE);
                self.store(nodem::NVS_KEY_CONFIG, &NodemConfig::default().to_nvs_string(), 1, nodem::NVS_VALUE_MAX_LEN, &mut ret);
                self.store(iled::NVS_KEY_CONFIG, &IledConfig::default().to_csv(), 1, 80, &mut ret);
                self.store(oled::NVS_KEY_CONFIG, &OledConfig::default().to_nvs_string(), 1, oled::NVS_VALUE_MAX_LEN, &mut ret);
                self.nodem_config = Some(NodemConfig::default());
                self.oled_config = Some(Some(OledConfig::default()));
                store::remove(tft::NVS_KEY_CONFIG);
                self.tft_config = Some(None);
                self.iled_config = Some(Some(IledConfig::default()));
                self.invalidate_pkg();
            }

            // "#iled,<geometry>,<protocol>,<color>,<off_color>" - see
            // `IledConfig::parse`. A bare "#iled" disables the chain.
            "iled" if args.trim().is_empty() => {
                store::remove(iled::NVS_KEY_CONFIG);
                self.iled_config = Some(None);
            }
            "iled" => match IledConfig::parse(args) {
                Some(config) => {
                    self.store(iled::NVS_KEY_CONFIG, &config.to_csv(), 1, 80, &mut ret);
                    if ret == Ret::Ok {
                        self.iled_config = Some(Some(config));
                    }
                }
                None => ret = Ret::MalformedValue,
            },

            // "#nodem,<width>:<height>:<bpp>[,<device>...]"; bare = default.
            "nodem" => {
                let value = args.trim();
                let config = if value.is_empty() { Some(NodemConfig::default()) } else { NodemConfig::parse(value) };
                match config {
                    Some(config) => {
                        self.store(nodem::NVS_KEY_CONFIG, &config.to_nvs_string(), 1, nodem::NVS_VALUE_MAX_LEN, &mut ret);
                        if ret == Ret::Ok {
                            self.nodem_config = Some(config);
                        }
                    }
                    None => ret = Ret::MalformedValue,
                }
            }

            // "#oled,<chip>:<w>:<h>:<x>:<y>[:<rotation>]"; an empty value or
            // unknown chip disables the panel.
            "oled" => {
                let value = args.trim();
                match OledConfig::parse(value) {
                    Ok(config) => {
                        let stored = config.map(|c| c.to_nvs_string()).unwrap_or_else(|| String::from(value));
                        self.store(oled::NVS_KEY_CONFIG, &stored, 0, oled::NVS_VALUE_MAX_LEN, &mut ret);
                        if ret == Ret::Ok {
                            self.oled_config = Some(config);
                        }
                    }
                    Err(()) => ret = Ret::MalformedValue,
                }
            }

            // "#tft,<chip>:<w>:<h>:<x>:<y>[:<rotation>[:<flags>]]"; an empty
            // value or unknown chip disables the panel.
            "tft" => {
                let value = args.trim();
                match TftConfig::parse(value) {
                    Ok(config) => {
                        let stored = config.map(|c| c.to_nvs_string()).unwrap_or_else(|| String::from(value));
                        self.store(tft::NVS_KEY_CONFIG, &stored, 0, tft::NVS_VALUE_MAX_LEN, &mut ret);
                        if ret == Ret::Ok {
                            self.tft_config = Some(config);
                        }
                    }
                    Err(()) => ret = Ret::MalformedValue,
                }
            }

            "cfg" => {
                let _ = self.write_plain(res, iled::NVS_KEY_CONFIG);
                let _ = self.write_plain(res, oled::NVS_KEY_CONFIG);
                let _ = self.write_plain(res, tft::NVS_KEY_CONFIG);
                let _ = self.write_plain(res, nodem::NVS_KEY_CONFIG);
            }

            // Same line shapes as nodem-esp32's "#stat", minus the wifi/cloud
            // lines this board has no use for.
            "stat" => {
                let _ = write!(
                    res,
                    "dev,0,{},{}\r\n",
                    self.free_heap,
                    self.core_temp.map(|t| format!("{t:.1}")).unwrap_or_default(),
                );
                let _ = write!(res, "pkg,{},{},{}\r\n", self.pkg_size, store::PKG_CAPACITY, self.pkg_meta);
                self.stat_reported = true;
                if let Some(panic) = self.last_panic.take() {
                    let _ = write!(res, "panic,{panic}\r\n");
                }

                let _ = write!(res, "nodem,{}x{},{}\r\n", self.nodem_in_use.0, self.nodem_in_use.1, self.nodem_in_use.2);
                let _ = match self.live_oled_config {
                    Some(o) => {
                        let i2c = match &self.oled_status.status {
                            OledConnectionStatus::Connected => "ok",
                            OledConnectionStatus::Initializing => "initializing",
                            OledConnectionStatus::Disabled => "disabled",
                            OledConnectionStatus::Failed(e) => e.as_str(),
                        };
                        write!(res, "oled,1,{}x{},{i2c}\r\n", o.width, o.height)
                    }
                    None => write!(res, "oled,0,,\r\n"),
                };
                let _ = match self.live_tft_config {
                    Some(t) => write!(res, "tft,1,{}x{},{},{}\r\n", t.width, t.height, self.tft_status.frame_ms, self.tft_status.period_ms),
                    None => write!(res, "tft,0,\r\n"),
                };
                let _ = match self.live_iled_config {
                    Some(i) => write!(res, "iled,1,{}x{}\r\n", i.width, i.height),
                    None => write!(res, "iled,0,\r\n"),
                };
            }

            // Everything in the config store, "key=value" per line.
            "nvs" => {
                for (key, value) in store::entries() {
                    let _ = write!(res, "{key}={value}\r\n");
                }
            }

            // wifi / cloud registration commands of the other nodem
            // devices: no such thing on this board.
            _ => ret = Ret::Error,
        }

        Control::send_result(prefix, ret as u8, res)
    }

    fn get_loader(&mut self) -> Option<&mut dyn IControlLoader> {
        Some(self)
    }
}

/// Receives nodem-rs's "pkg" upload (a nodem package, written to the "pkg"
/// flash sector). "ota" uploads are refused: this part has no second flash
/// bank to stage a new image in, firmware is updated with a debug probe.
impl IControlLoader for CommandListener {
    fn process_loader_start(&mut self, mode: ControlMode, len: usize) -> usize {
        self.loader_buf_len = 0;
        self.loader_failed = false;
        self.loader_active = false;
        self.pkg_written = 0;

        if !matches!(mode, ControlMode::PKGMode) {
            log::error!("loader: only 'pkg' uploads are supported");
            return 0;
        }
        if len > store::PKG_CAPACITY {
            log::error!("'pkg' partition: pkg is {len} bytes, partition only {}", store::PKG_CAPACITY);
            return 0;
        }
        if !store::pkg_erase() {
            log::error!("'pkg' partition erase failed");
            return 0;
        }
        self.loader_active = true;
        store::PKG_CAPACITY
    }

    fn process_loader_data(&mut self, buf: &[u8], _pos: usize) {
        for &byte in buf {
            self.loader_buf[self.loader_buf_len] = byte;
            self.loader_buf_len += 1;
            if self.loader_buf_len == LOADER_CHUNK_LEN {
                self.loader_flush();
            }
        }
    }

    fn process_loader_end(&mut self) -> LoaderRet {
        self.loader_flush();
        let ok = core::mem::take(&mut self.loader_active) && !self.loader_failed;
        if !ok {
            return LoaderRet::NotEnoughSpace;
        }
        log::info!("pkg uploaded: {} bytes", self.pkg_written);
        self.pkg_updated = true;
        LoaderRet::Ok
    }
}

impl CommandListener {
    fn loader_flush(&mut self) {
        let len = core::mem::take(&mut self.loader_buf_len);
        if len == 0 || self.loader_failed || !self.loader_active {
            return;
        }
        if store::pkg_write(self.pkg_written, &self.loader_buf[..len]) {
            self.pkg_written += len;
        } else {
            log::error!("'pkg' partition write at {} failed", self.pkg_written);
            self.loader_failed = true;
        }
    }
}
