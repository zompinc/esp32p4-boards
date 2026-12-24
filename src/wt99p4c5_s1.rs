//! Wireless-Tag WT99P4C5-S1: an ESP32-P4 with 16 MB of flash, an ESP32-C5
//! radio module, an SD card slot and Ethernet.
//!
//! From Wireless-Tag's schematic `SCH_WT99P4C5-S1-1V1` and the board's guide
//! (v1.2). USB-C J1 carries only the USB-to-serial bridge. The Type-A J4 and
//! USB-C J3 share the high-speed OTG port, so only one can be used at a time.
//! USB-C J2 is full-speed PHY 0, through 33 ohm resistors R123 (D-) and R124
//! (D+), and works only as a device.

use crate::{Board, Console, UsbFsConnector};

/// The WT99P4C5-S1.
pub const BOARD: Board = Board {
    name: "WT99P4C5-S1",
    console: Console {
        tx: 37,
        rx: 38,
        // A Silicon Labs CP2102N.
        bridge_usb_id: (0x10C4, 0xEA60),
    },
    usb_fs_phy0: UsbFsConnector::UsbC("J2"),
};
