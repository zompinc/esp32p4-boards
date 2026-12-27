//! Reads a boot-protocol USB keyboard on the high-speed port through an
//! interrupt pipe with usb-drivers' DWC2 driver for 60 s, then logs every
//! key press and release in order, the text they typed, and any key pressed
//! twice without a release between or released without a press.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::main;
use esp32p4_boards::usb_host;
use esp32p4_boards_firmware::{banner, each_device, host, init, keyboard};

esp_bootloader_esp_idf::esp_app_desc!();

/// No isochronous endpoints: no pool.
static POOL: [usb_host::Page; 0] = [];

/// The address the program gives the keyboard.
const ADDRESS: u8 = 1;

#[main]
fn main() -> ! {
    let peripherals = init();
    esp_log::init_uart!(peripherals);
    banner("usb-keyboard-probe");
    let mut host = host(peripherals.USB_HS, &POOL);
    each_device(&mut host, "a keyboard", |host, target| {
        keyboard::run(host, target, ADDRESS);
    })
}
