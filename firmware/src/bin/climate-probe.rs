//! Reads `SHT3x` temperature and humidity sensors on the ESP32-P4-NANO's I2C
//! bus, at both of their addresses, every 2 s. The wiring is in
//! `docs/bench.md`.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{delay::Delay, main};
use esp32p4_boards_firmware::{
    banner,
    climate::{ADDRESSES, Bus},
};
use log::{error, info, warn};

esp_bootloader_esp_idf::esp_app_desc!();

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    banner("climate-probe");
    let mut bus = Bus::start(peripherals.I2C0, peripherals.GPIO7, peripherals.GPIO8);

    let delay = Delay::new();
    loop {
        let mut found = false;
        for address in ADDRESSES {
            match bus.read(address) {
                Ok(None) => continue,
                Ok(Some(reading)) => info!(
                    "{address:#x}: {:.2} C, {:.1} %RH",
                    reading.celsius, reading.humidity
                ),
                Err(error) => error!("{address:#x}: {error:?}"),
            }
            found = true;
        }
        if !found {
            warn!("no sensor answers");
        }
        delay.delay_millis(2000);
    }
}
