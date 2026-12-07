//! Persistent storage in the on-chip flash - the counterpart of nodem-esp32's
//! NVS and its "pkg" partition. Two whole sectors at the end of the flash
//! (see memory.x, which keeps the firmware out of them):
//!
//! * sector 6 (128K): a small key/value store, "namespace/key" -> string
//! * sector 7 (128K): the "pkg" partition, a nodem package (b"PKG0" + u32
//!   length + data) that is read straight from its memory-mapped address.
//!
//! While the flash controller erases or programs, the CPU can't fetch code
//! from flash (single-bank part), so an erase stalls everything for up to
//! ~2 s. The USB hardware keeps NAKing meanwhile; the main loop just resumes
//! afterwards.

use alloc::string::String;
use alloc::vec::Vec;

use stm32f4xx_hal::flash::FlashExt;
use stm32f4xx_hal::pac::FLASH;

use crate::sync::MainCell;

const FLASH_BASE: usize = 0x0800_0000;

const CONFIG_SECTOR: u8 = 6;
const CONFIG_OFFSET: usize = 0x4_0000;
const SECTOR_SIZE: usize = 0x2_0000;

const PKG_SECTOR: u8 = 7;
const PKG_OFFSET: usize = 0x6_0000;

static FLASH_CELL: MainCell<Option<FLASH>> = MainCell::new(None);

pub fn init(flash: FLASH) {
    unsafe { *FLASH_CELL.get() = Some(flash) };
}

fn flash() -> &'static mut FLASH {
    unsafe { FLASH_CELL.get().as_mut().expect("store::init not called") }
}

fn erase(sector: u8) -> bool {
    let mut f = flash().unlocked();
    f.erase(sector).is_ok()
}

fn program(offset: usize, data: &[u8]) -> bool {
    let mut f = flash().unlocked();
    f.program(offset, data.iter()).is_ok()
}

fn mapped(offset: usize, len: usize) -> &'static [u8] {
    unsafe { core::slice::from_raw_parts((FLASH_BASE + offset) as *const u8, len) }
}

// ---------------------------------------------------------------------------
// key/value store
//
// An append-only log of records, newest wins:
//   [0xA5][key_len u8][value_len u16 LE][checksum u8][key][value]
// `value_len == 0xFFFF` marks a removed key. The checksum is the XOR of every
// other byte of the record. Erased flash reads 0xFF, so the first byte that
// isn't 0xA5 is the end of the log; a record whose checksum doesn't match (a
// write cut short by a power loss) also ends it and makes the next write
// compact the log into a freshly erased sector first.
// ---------------------------------------------------------------------------

const MAGIC: u8 = 0xA5;
const HEADER_LEN: usize = 5;
const REMOVED: u16 = 0xFFFF;
pub const MAX_KEY_LEN: usize = 48;
pub const MAX_VALUE_LEN: usize = 1024;

struct Record<'a> {
    key: &'a str,
    /// `None`: removed.
    value: Option<&'a str>,
}

fn checksum(header: &[u8], payload: &[u8]) -> u8 {
    header.iter().chain(payload).fold(0u8, |a, &b| a ^ b)
}

/// Calls `f` for every valid record, oldest first. Returns where the log ends
/// and whether it ended on a corrupt record instead of clean erased flash.
fn scan(mut f: impl FnMut(Record)) -> (usize, bool) {
    let sector = mapped(CONFIG_OFFSET, SECTOR_SIZE);
    let mut pos = 0;
    while pos + HEADER_LEN <= sector.len() {
        let h = &sector[pos..pos + HEADER_LEN];
        if h[0] == 0xFF {
            return (pos, false);
        }
        if h[0] != MAGIC {
            return (pos, true);
        }
        let key_len = h[1] as usize;
        let raw_value_len = u16::from_le_bytes([h[2], h[3]]);
        let value_len = if raw_value_len == REMOVED { 0 } else { raw_value_len as usize };
        let end = pos + HEADER_LEN + key_len + value_len;
        if end > sector.len() {
            return (pos, true);
        }
        let payload = &sector[pos + HEADER_LEN..end];
        let header_for_sum = [h[0], h[1], h[2], h[3]];
        if checksum(&header_for_sum, payload) != h[4] {
            return (pos, true);
        }
        let (Ok(key), Ok(value)) = (core::str::from_utf8(&payload[..key_len]), core::str::from_utf8(&payload[key_len..])) else {
            return (pos, true);
        };
        f(Record { key, value: (raw_value_len != REMOVED).then_some(value) });
        pos = end;
    }
    (pos, false)
}

/// Current value of `key`, copied into `buf`.
pub fn get<'a>(key: &str, buf: &'a mut [u8]) -> Option<&'a str> {
    let mut found: Option<&'static str> = None;
    // `scan` hands out slices of the (static) memory-mapped flash.
    scan(|r| {
        if r.key == key {
            // SAFETY: points into memory-mapped flash, valid for 'static.
            found = r.value.map(|v| unsafe { core::mem::transmute::<&str, &'static str>(v) });
        }
    });
    let value = found?;
    let n = value.len().min(buf.len());
    buf[..n].copy_from_slice(&value.as_bytes()[..n]);
    core::str::from_utf8(&buf[..n]).ok()
}

/// `get` into a fresh `String`.
pub fn get_string(key: &str) -> Option<String> {
    let mut buf = [0u8; MAX_VALUE_LEN];
    get(key, &mut buf).map(String::from)
}

/// All live entries, in the order they were first written.
pub fn entries() -> Vec<(String, String)> {
    let mut out: Vec<(String, String)> = Vec::new();
    scan(|r| {
        let existing = out.iter().position(|(k, _)| k == r.key);
        match (existing, r.value) {
            (Some(i), Some(v)) => out[i].1 = String::from(v),
            (Some(i), None) => {
                out.remove(i);
            }
            (None, Some(v)) => out.push((String::from(r.key), String::from(v))),
            (None, None) => {}
        }
    });
    out
}

fn encode(key: &str, value: Option<&str>) -> Vec<u8> {
    let value_len = value.map_or(REMOVED, |v| v.len() as u16);
    let mut rec = Vec::with_capacity(HEADER_LEN + key.len() + value.map_or(0, str::len));
    rec.extend_from_slice(&[MAGIC, key.len() as u8]);
    rec.extend_from_slice(&value_len.to_le_bytes());
    rec.push(0);
    rec.extend_from_slice(key.as_bytes());
    if let Some(v) = value {
        rec.extend_from_slice(v.as_bytes());
    }
    rec[4] = checksum(&rec[..4], &rec[HEADER_LEN..]);
    rec
}

fn append(key: &str, value: Option<&str>) -> bool {
    if key.len() > MAX_KEY_LEN || key.is_empty() || value.is_some_and(|v| v.len() > MAX_VALUE_LEN) {
        return false;
    }
    let rec = encode(key, value);

    let (end, corrupt) = scan(|_| {});
    if !corrupt && end + rec.len() <= SECTOR_SIZE {
        return program(CONFIG_OFFSET + end, &rec);
    }

    // Full (or damaged): rewrite what's live into a clean sector.
    let mut live = entries();
    match value {
        Some(v) => match live.iter_mut().find(|(k, _)| k == key) {
            Some(e) => e.1 = String::from(v),
            None => live.push((String::from(key), String::from(v))),
        },
        None => live.retain(|(k, _)| k != key),
    }
    if !erase(CONFIG_SECTOR) {
        return false;
    }
    let mut pos = 0;
    for (k, v) in &live {
        let rec = encode(k, Some(v));
        if pos + rec.len() > SECTOR_SIZE {
            log::error!("config store full");
            return false;
        }
        if !program(CONFIG_OFFSET + pos, &rec) {
            return false;
        }
        pos += rec.len();
    }
    true
}

/// Stores `value` under `key`; a no-op if it's already what's stored.
pub fn set(key: &str, value: &str) -> bool {
    let mut buf = [0u8; MAX_VALUE_LEN];
    if get(key, &mut buf) == Some(value) {
        return true;
    }
    append(key, Some(value))
}

pub fn remove(key: &str) {
    if get_string(key).is_some() {
        append(key, None);
    }
}

// ---------------------------------------------------------------------------
// "pkg" partition
// ---------------------------------------------------------------------------

pub const PKG_CAPACITY: usize = SECTOR_SIZE;

/// The whole partition, memory-mapped.
pub fn pkg_data() -> &'static [u8] {
    mapped(PKG_OFFSET, PKG_CAPACITY)
}

/// Erases the partition ahead of an upload of `len` bytes.
pub fn pkg_erase() -> bool {
    erase(PKG_SECTOR)
}

pub fn pkg_write(offset: usize, data: &[u8]) -> bool {
    offset + data.len() <= PKG_CAPACITY && program(PKG_OFFSET + offset, data)
}
