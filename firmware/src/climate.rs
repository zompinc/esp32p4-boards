//! `SHT3x` temperature and humidity sensors on the ESP32-P4-NANO's I2C bus,
//! wired as `docs/bench.md` says.

use embedded_sht3x::{I2C_ADDRESS_LOGIC_HIGH, I2C_ADDRESS_LOGIC_LOW, Repeatability, Sht3x};
use esp_hal::{
    Blocking,
    delay::Delay,
    i2c::master::{Config, Error, I2c, SoftwareTimeout},
    peripherals::{GPIO7, GPIO8, I2C0},
    time::{Duration, Rate},
};
use log::{error, info, warn};

/// The two addresses a sensor can have.
pub const ADDRESSES: [u8; 2] = [I2C_ADDRESS_LOGIC_LOW, I2C_ADDRESS_LOGIC_HIGH];

/// The ES8311 codec's address, its first ID register, and what it and the
/// next one hold.
const CODEC: u8 = 0x18;
const CODEC_ID_REGISTER: u8 = 0xFD;
const CODEC_ID: [u8; 2] = [0x83, 0x11];

/// One reading.
#[derive(Clone, Copy, Debug)]
pub struct Reading {
    /// Temperature, in degrees Celsius.
    pub celsius: f32,
    /// Relative humidity, in percent.
    pub humidity: f32,
}

/// The bus the sensors are on.
pub struct Bus<'d>(I2c<'d, Blocking>);

impl<'d> Bus<'d> {
    /// Start the bus. The log says whether the board's audio codec answers
    /// on it: that shows it works with no sensor wired.
    ///
    /// # Panics
    ///
    /// When the bus does not start: nothing else is worth doing then.
    #[must_use]
    pub fn start(i2c: I2C0<'d>, sda: GPIO7<'d>, scl: GPIO8<'d>) -> Self {
        let config = Config::default()
            .with_frequency(Rate::from_khz(100))
            // The sensor holds the clock low while it measures, up to 15 ms. A
            // line stuck low would otherwise hang the program.
            .with_software_timeout(SoftwareTimeout::Transaction(Duration::from_millis(100)));
        let mut bus = match I2c::new(i2c, config) {
            Ok(i2c) => Self(i2c.with_sda(sda).with_scl(scl)),
            Err(error) => panic!("I2C: {error:?}"),
        };
        match bus.codec_id() {
            Ok(CODEC_ID) => info!("bus: the audio codec answers"),
            Ok(id) => warn!("bus: the audio codec's ID is {id:02x?}, not {CODEC_ID:02x?}"),
            Err(error) => error!("bus: no audio codec: {error}"),
        }
        bus
    }

    fn codec_id(&mut self) -> Result<[u8; 2], Error> {
        let mut id = [0; 2];
        // One register a read: the codec is not documented to step to the next.
        for (register, byte) in (CODEC_ID_REGISTER..).zip(&mut id) {
            self.0
                .write_read(CODEC, &[register], core::slice::from_mut(byte))?;
        }
        Ok(id)
    }

    /// Read the sensor at `address`: `None` if none answers. It starts
    /// afresh, so a sensor can be wired or fail at any time.
    ///
    /// # Errors
    ///
    /// When a sensor answers and the reading fails.
    pub fn read(&mut self, address: u8) -> Result<Option<Reading>, embedded_sht3x::Error<Error>> {
        let reading = Sht3x::new(&mut self.0, address, Delay::new()).and_then(|mut sensor| {
            sensor.repeatability = Repeatability::High;
            sensor.single_measurement()
        });
        match reading {
            Ok(reading) => Ok(Some(Reading {
                celsius: reading.temperature.0,
                humidity: reading.relative_humidity.value(),
            })),
            Err(embedded_sht3x::Error::I2c(Error::AcknowledgeCheckFailed(_))) => Ok(None),
            Err(error) => Err(error),
        }
    }
}
