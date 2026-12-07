//! Loading the nodem package stored in the "pkg" flash sector into the
//! runtime's `Media`. Layout: b"PKG0" magic, then a little-endian u32 giving
//! the package's total length (magic and length included) - see
//! `Media::load_pkg`, which checksums every byte up to that length.
//!
//! The package is not copied: `Media` points straight into the memory-mapped
//! flash, which stays readable for the life of the program.

use nodem_rs::media::Ret;
use nodem_rs::runtime::PKG_SYS;

use crate::global::Global;
use crate::store;

/// Media source slot for a package from flash (0 is nodem-rs's built-in
/// system package, loaded by `Env::run` on its first frame).
const SOURCE: u8 = 1;

/// Loads the stored package, replacing any loaded one; if there's none (or
/// it's invalid) whatever was loaded is unloaded and the DOM built from it
/// cleared - both point into flash that no longer holds it. Records the
/// outcome in `g.pkg_size`. Call once at boot after the first
/// `Runtime::run`, and again when `g.pkg_reload` is set.
pub fn load(g: &mut Global) -> bool {
    let size = load_inner(g);
    if size == 0 {
        g.runtime.surface.media.unload_pkg();
        #[cfg(feature = "dom")]
        g.runtime.dom.clear();
        #[cfg(feature = "vm")]
        g.runtime.vm.reset();

        // Unloading keeps source 0's libraries, but whatever the failed load
        // touched (e.g. the single `meta` slot) may no longer be its: load
        // the system package again so the device is in the state of a boot
        // without a package.
        let ret = g.runtime.surface.media.load_pkg(PKG_SYS.as_ptr(), PKG_SYS.len(), 0);
        if !matches!(ret, Ret::Ok) {
            log::error!("sys pkg failed to reload: {}", ret as u8);
        }
    }
    g.pkg_size = size;
    size > 0
}

fn load_inner(g: &mut Global) -> usize {
    let data = store::pkg_data();

    if &data[0..4] != b"PKG0" {
        log::info!("no pkg in the 'pkg' partition");
        return 0;
    }
    let length = u32::from_le_bytes([data[4], data[5], data[6], data[7]]) as usize;
    if length < 12 || length > data.len() {
        log::error!("'pkg' partition: declared length {length}b invalid (capacity {}b)", data.len());
        return 0;
    }

    match g.runtime.surface.media.load_pkg(data.as_ptr(), length, SOURCE) {
        Ret::Ok => {
            log::info!("loaded pkg from flash [{length}b]");
            length
        }
        other => {
            log::error!("pkg in flash failed to load: {}", other as u8);
            0
        }
    }
}
