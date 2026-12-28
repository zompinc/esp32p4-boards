//! Reads `SHT3x` temperature and humidity sensors on the ESP32-P4-NANO's I2C
//! bus, at both of their addresses, every 2 s.
//!
//! The wiring is in `docs/bench.md`. The board's audio codec sits on the same
//! bus, so its ID, read first, shows that the bus works with no sensor wired.
//! Each reading starts afresh, so a sensor can be wired or fail at any time.

#![no_std]
#![no_main]

use embedded_sht3x::{I2C_ADDRESS_LOGIC_HIGH, I2C_ADDRESS_LOGIC_LOW, Repeatability, Sht3x};
use esp_backtrace as _;
use esp_hal::{
    Blocking,
    delay::Delay,
    i2c::master::{Config, Error, I2c, SoftwareTimeout},
    main,
    time::{Duration, Rate},
};
use esp32p4_boards_firmware::banner;
use log::{error, info, warn};

esp_bootloader_esp_idf::esp_app_desc!();

/// The ES8311 codec's address, its first ID register, and what it and the
/// next one hold.
const CODEC: u8 = 0x18;
const CODEC_ID_REGISTER: u8 = 0xFD;
const CODEC_ID: [u8; 2] = [0x83, 0x11];

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    banner("climate-probe");

    let config = Config::default()
        .with_frequency(Rate::from_khz(100))
        // The sensor holds the clock low while it measures, up to 15 ms. A
        // line stuck low would otherwise hang the program.
        .with_software_timeout(SoftwareTimeout::Transaction(Duration::from_millis(100)));
    let mut i2c = match I2c::new(peripherals.I2C0, config) {
        Ok(i2c) => i2c.with_sda(peripherals.GPIO7).with_scl(peripherals.GPIO8),
        Err(error) => panic!("I2C: {error:?}"),
    };

    match codec_id(&mut i2c) {
        Ok(CODEC_ID) => info!("bus: the audio codec answers"),
        Ok(id) => warn!("bus: the audio codec's ID is {id:02x?}, not {CODEC_ID:02x?}"),
        Err(error) => error!("bus: no audio codec: {error}"),
    }

    let delay = Delay::new();
    loop {
        let mut found = false;
        for address in [I2C_ADDRESS_LOGIC_LOW, I2C_ADDRESS_LOGIC_HIGH] {
            found |= report(&mut i2c, address);
        }
        if !found {
            warn!("no sensor answers");
        }
        delay.delay_millis(2000);
    }
}

fn codec_id(i2c: &mut I2c<'_, Blocking>) -> Result<[u8; 2], Error> {
    let mut id = [0; 2];
    // One register a read: the codec is not documented to step to the next.
    for (register, byte) in (CODEC_ID_REGISTER..).zip(&mut id) {
        i2c.write_read(CODEC, &[register], core::slice::from_mut(byte))?;
    }
    Ok(id)
}

/// Log one reading from the sensor at `address`: whether one answered.
fn report(i2c: &mut I2c<'_, Blocking>, address: u8) -> bool {
    let reading = Sht3x::new(i2c, address, Delay::new()).and_then(|mut sensor| {
        sensor.repeatability = Repeatability::High;
        sensor.single_measurement()
    });
    match reading {
        Ok(reading) => info!(
            "{address:#x}: {:.2} C, {:.1} %RH",
            reading.temperature.0,
            reading.relative_humidity.value()
        ),
        Err(embedded_sht3x::Error::I2c(Error::AcknowledgeCheckFailed(_))) => return false,
        Err(error) => error!("{address:#x}: {error:?}"),
    }
    true
}
