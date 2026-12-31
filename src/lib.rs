//! Support for ESP32-P4 boards on [esp-hal](https://github.com/esp-rs/esp-hal).
//!
//! esp-hal drives the chip. This crate says what each board wires where, so a
//! program written for one board's layout finds its console, its USB ports and
//! the rest on another. Each board is a [`Board`] constant in its own module,
//! taken from the board's schematic.
//!
//! The chip has two full-speed USB PHYs on fixed pins: PHY 0 on GPIO24 (D-)
//! and GPIO25 (D+), and PHY 1 on GPIO26 (D-) and GPIO27 (D+). By default PHY 0
//! carries the USB serial/JTAG unit and PHY 1 the full-speed OTG controller.
//! The high-speed OTG controller has its own PHY and pins.

#![no_std]

#[cfg(any(test, feature = "usb-host"))]
mod cache_lines;
#[cfg(feature = "csi")]
pub mod csi;
#[cfg(any(test, feature = "csi"))]
mod csi_gamma;
#[cfg(any(test, feature = "csi"))]
mod csi_speed;
#[cfg(any(test, feature = "usb-host"))]
pub mod exposure;
pub mod nano;
#[cfg(feature = "network")]
pub mod network;
#[cfg(any(test, feature = "ov5647"))]
pub mod ov5647;
#[cfg(feature = "network")]
pub mod random;
#[cfg(feature = "update-core")]
pub mod update;
#[cfg(feature = "usb-host")]
pub mod usb_host;
#[cfg(any(test, feature = "usb-host"))]
pub mod wav;
pub mod wt99p4c5_s1;

/// What a board wires where, by GPIO number.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// The board's name, as its maker prints it.
    pub name: &'static str,
    /// The console: UART0, wired to the board's USB-to-serial bridge.
    pub console: Console,
    /// Where full-speed USB PHY 0 (GPIO24 and GPIO25) leaves the board.
    pub usb_fs_phy0: UsbFsConnector,
}

/// UART0's pins, wired to the board's USB-to-serial bridge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Console {
    /// The chip's transmit pin.
    pub tx: u8,
    /// The chip's receive pin.
    pub rx: u8,
    /// The bridge's USB vendor and product ID, as the host sees it.
    pub bridge_usb_id: (u16, u16),
}

/// Where a full-speed USB PHY's D- and D+ leave the board.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbFsConnector {
    /// A USB-C socket, named by its reference designator.
    UsbC(&'static str),
    /// Pins on a header, by the header's pin numbers.
    Header {
        /// The header's reference designator.
        header: &'static str,
        /// The pin wired to D-.
        dm: u8,
        /// The pin wired to D+.
        dp: u8,
        /// A ground pin beside them.
        gnd: u8,
    },
}

/// The GPIO numbers of full-speed USB PHY 0: D- and D+.
pub const USB_FS_PHY0_GPIOS: (u8, u8) = (24, 25);

impl Board {
    /// Every GPIO this description assigns, so a test can check that no two
    /// signals share one.
    #[must_use]
    pub const fn gpios(&self) -> [u8; 4] {
        [
            self.console.tx,
            self.console.rx,
            USB_FS_PHY0_GPIOS.0,
            USB_FS_PHY0_GPIOS.1,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::{Board, nano, wt99p4c5_s1};

    const BOARDS: [Board; 2] = [nano::BOARD, wt99p4c5_s1::BOARD];

    #[test]
    fn no_gpio_is_assigned_twice() {
        for board in BOARDS {
            let gpios = board.gpios();
            for (i, a) in gpios.iter().enumerate() {
                assert!(
                    !gpios[i + 1..].contains(a),
                    "{}: GPIO{a} is assigned twice",
                    board.name
                );
            }
        }
    }

    #[test]
    fn every_gpio_exists_on_the_chip() {
        // The ESP32-P4 has GPIO0 to GPIO54.
        for board in BOARDS {
            for gpio in board.gpios() {
                assert!(gpio <= 54, "{}: GPIO{gpio} does not exist", board.name);
            }
        }
    }
}
