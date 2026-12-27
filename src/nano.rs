//! Waveshare ESP32-P4-NANO: an ESP32-P4 with 16 MB of flash, an ESP32-C6
//! radio over SDIO, Ethernet, an SD card slot and an audio codec.
//!
//! From Waveshare's schematic (`ESP32-P4-NANO-schematic.pdf`, which prints no
//! revision; the copy read in December 2026). Its USB-C socket carries only the
//! USB-to-serial bridge and the board's power; its Type-A socket is the
//! high-speed OTG port, whose 5 V comes through a current-limited switch (U2)
//! that is always on: its enable is pulled up, with no GPIO to drive. Neither
//! full-speed PHY reaches a socket: both are on
//! header P1, the one on the Ethernet jack's side.

use crate::{Board, Console, UsbFsConnector};

/// The ESP32-P4-NANO.
pub const BOARD: Board = Board {
    name: "ESP32-P4-NANO",
    console: Console {
        tx: 37,
        rx: 38,
        // A WCH CH343P.
        bridge_usb_id: (0x1A86, 0x55D3),
    },
    // PHY 1 (GPIO26 and GPIO27) is on the same header, pins 21 and 22.
    usb_fs_phy0: UsbFsConnector::Header {
        header: "P1",
        dm: 18,
        dp: 19,
        gnd: 20,
    },
};
