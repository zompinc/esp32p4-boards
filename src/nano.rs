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

#[cfg(feature = "ethernet")]
use esp_hal::{
    Blocking,
    delay::Delay,
    ethernet::{
        Error, Ethernet, EthernetDmaStorage, RmiiPinBundle, clock::ExternalRefClock,
        phy::generic::GenericPhy,
    },
    gpio::{Level, Output, OutputConfig},
    peripherals,
};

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

/// The pins of the board's Ethernet PHY, an IP101GRI on RMII, which feeds
/// the chip its 50 MHz reference clock.
#[cfg(feature = "ethernet")]
#[expect(missing_docs, reason = "each field is the signal it is named after")]
pub struct EthernetPins<'d> {
    pub ref_clk: peripherals::GPIO50<'d>,
    pub rxd0: peripherals::GPIO29<'d>,
    pub rxd1: peripherals::GPIO30<'d>,
    pub crs_dv: peripherals::GPIO28<'d>,
    pub txd0: peripherals::GPIO34<'d>,
    pub txd1: peripherals::GPIO35<'d>,
    pub tx_en: peripherals::GPIO49<'d>,
    pub mdc: peripherals::GPIO31<'d>,
    pub mdio: peripherals::GPIO52<'d>,
    pub reset: peripherals::GPIO51<'d>,
}

/// Reset the Ethernet PHY, which takes 400 ms, and start the controller.
///
/// `storage` is static because the controller writes to it even if the
/// driver is leaked. The controller's reset runs on the PHY's clock and
/// esp-hal waits for it without a limit, so a PHY that gives no clock may
/// hang this instead of returning an error.
///
/// # Errors
///
/// When the PHY does not answer.
#[cfg(feature = "ethernet")]
pub fn ethernet<'d, const RX: usize, const TX: usize>(
    eth: peripherals::ETH<'d>,
    pins: EthernetPins<'d>,
    storage: &'static mut EthernetDmaStorage<RX, TX>,
    mac_address: [u8; 6],
) -> Result<Ethernet<'d, Blocking, GenericPhy>, Error> {
    let delay = Delay::new();
    // The pin stays high once this returns: esp-hal leaves a dropped output
    // as it was.
    let mut reset = Output::new(pins.reset, Level::Low, OutputConfig::default());
    delay.delay_millis(100);
    reset.set_high();
    delay.delay_millis(300);
    Ethernet::new(
        eth,
        storage,
        mac_address,
        // It answers at address 1. Only the search checks that a PHY is
        // there at all.
        GenericPhy::new_auto(),
        RmiiPinBundle {
            clock: ExternalRefClock::new(pins.ref_clk),
            rxd0: pins.rxd0,
            rxd1: pins.rxd1,
            rx_dv: pins.crs_dv,
            txd0: pins.txd0,
            txd1: pins.txd1,
            tx_en: pins.tx_en,
            mdc: pins.mdc,
            mdio: pins.mdio,
        },
    )
}
