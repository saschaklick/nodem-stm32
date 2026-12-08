//! The messages of the VM interrupts' `RuntimeError::InterruptError`: virtmach's
//! own (`nodem_rs::virtmach::msg`, re-exported here) wherever one fits, plus
//! the few this board needs of its own, in the same style - the full text with
//! the `detailed_errors` feature, virtmach's short kind without it.

pub mod msg {
    pub use nodem_rs::virtmach::msg::*;

    macro_rules! message {
        ($name:ident, $short:expr, $detailed:literal) => {
            #[cfg(feature = "detailed_errors")]
            pub const $name: &str = $detailed;
            #[cfg(not(feature = "detailed_errors"))]
            pub const $name: &str = $short;
        };
    }

    // The UART is USART2 as port 1 (port 0 would be the USB serial port).
    message!(UART_PORT, INV_RESC, "port must be 1 (USART2)");
    message!(FREQUENCY, INV_ARG, "frequency must be above 0");
}
