//! The OV5647 camera sensor: a ribbon camera with two MIPI-CSI lanes. This
//! sets it up over its control bus; the pictures go to a CSI receiver.
//!
//! It names no board, so that it can move to a crate of its own.
//!
//! The settings are those of Espressif's `esp_cam_sensor`
//! (`sensors/ov5647`, commit on master in December 2026, Copyright 2024-2025
//! Espressif Systems (Shanghai) CO LTD, Apache-2.0), changed in form and in
//! what the picture covers: theirs is the middle of the view, 800 by 640,
//! and this is nearly all of it, with the window and steps that Linux's
//! driver uses for its 640 by 480.

use embedded_hal::{delay::DelayNs, i2c::I2c};

/// The sensor's address on its control bus.
pub const ADDRESS: u8 = 0x36;
/// What [`Ov5647::id`] reads from this sensor.
pub const ID: u16 = 0x5647;

/// A picture's width and height, in the one mode so far: 8-bit raw Bayer,
/// nearly all of the sensor's view, at about 36 pictures a second. Of its
/// pixels it takes one in four each way, some of them binned.
pub const WIDTH: u16 = 640;
/// The height.
pub const HEIGHT: u16 = 480;
/// What each of its two lanes carries, in Mbit/s.
pub const LANE_MBPS: u16 = 400;

const STREAM: u16 = 0x0100;
const RESET: u16 = 0x0103;
const ID_HIGH: u16 = 0x300A;
const ID_LOW: u16 = 0x300B;
const ROWS: u16 = 0x3820;
const COLUMNS: u16 = 0x3821;
const LANES: u16 = 0x4800;
const TEST_PATTERN: u16 = 0x503D;

/// `LANES`: the clock lane is off, or on only while there is data, and idles
/// low-power.
const LANES_OFF: u8 = 1;
const LANES_IDLE: u8 = 1 << 5 | 1 << 2;

/// `ROWS` and `COLUMNS`: read them from the other end. The mode has the bit set
/// for the columns, which is the right way round.
const REVERSED: u8 = 1 << 1;
const ROWS_BINNED: u8 = 0x41;
const COLUMNS_BINNED: u8 = 0x01;

/// The mode, register by register.
const RAW8_640X480: [(u16, u8); 90] = [
    (0x3034, 0x18),
    (0x3035, 0x41),
    (0x3036, 0x80),
    (0x303C, 0x11),
    (0x3106, 0xF5),
    (COLUMNS, COLUMNS_BINNED | REVERSED),
    (ROWS, ROWS_BINNED),
    (0x3827, 0xEC),
    (0x370C, 0x0F),
    (0x3612, 0x59),
    (0x3618, 0x00),
    (0x5000, 0xFF),
    (0x583E, 0xF0),
    (0x583F, 0x20),
    (0x5002, 0x41),
    (0x5003, 0x08),
    (0x5A00, 0x08),
    (0x3000, 0x00),
    (0x3001, 0x00),
    (0x3002, 0x00),
    (0x3016, 0x08),
    (0x3017, 0xE0),
    (0x3018, 0x44),
    (0x301C, 0xF8),
    (0x301D, 0xF0),
    (0x3A18, 0x00),
    (0x3A19, 0xF8),
    (0x3C01, 0x80),
    (0x3C00, 0x40),
    (0x3B07, 0x0C),
    (0x380C, 0x07),
    (0x380D, 0x68),
    (0x380E, 0x03),
    (0x380F, 0xD8),
    (0x3814, 0x35),
    (0x3815, 0x35),
    (0x3708, 0x64),
    (0x3709, 0x52),
    (0x3800, 0x00),
    (0x3801, 0x10),
    (0x3802, 0x00),
    (0x3803, 0x00),
    (0x3804, 0x0A),
    (0x3805, 0x2F),
    (0x3806, 0x07),
    (0x3807, 0x9F),
    (0x3808, 0x02),
    (0x3809, 0x80),
    (0x380A, 0x01),
    (0x380B, 0xE0),
    (0x3810, 0x00),
    (0x3811, 0x04),
    (0x3812, 0x00),
    (0x3813, 0x00),
    (0x3630, 0x2E),
    (0x3632, 0xE2),
    (0x3633, 0x23),
    (0x3634, 0x44),
    (0x3636, 0x06),
    (0x3620, 0x64),
    (0x3621, 0xE0),
    (0x3600, 0x37),
    (0x3704, 0xA0),
    (0x3703, 0x5A),
    (0x3715, 0x78),
    (0x3717, 0x01),
    (0x3731, 0x02),
    (0x370B, 0x60),
    (0x3705, 0x1A),
    (0x3F05, 0x02),
    (0x3F06, 0x10),
    (0x3F01, 0x0A),
    (0x3A08, 0x01),
    (0x3A09, 0x27),
    (0x3A0A, 0x00),
    (0x3A0B, 0xF6),
    (0x3A0D, 0x04),
    (0x3A0E, 0x03),
    (0x3A0F, 0x58),
    (0x3A10, 0x50),
    (0x3A1B, 0x58),
    (0x3A1E, 0x50),
    (0x3A11, 0x60),
    (0x3A1F, 0x28),
    (0x4001, 0x02),
    (0x4004, 0x02),
    (0x4000, 0x09),
    (0x4837, 0x28),
    (0x4050, 0x6E),
    (0x4051, 0x8F),
];

/// The sensor, on a bus it may share.
pub struct Ov5647<B>(B);

impl<B: I2c> Ov5647<B> {
    /// The sensor on `bus`. Nothing is sent yet.
    pub const fn new(bus: B) -> Self {
        Self(bus)
    }

    /// Its ID: [`ID`], if it is this sensor.
    ///
    /// # Errors
    ///
    /// When nothing answers.
    pub fn id(&mut self) -> Result<u16, B::Error> {
        Ok(u16::from_be_bytes([
            self.read(ID_HIGH)?,
            self.read(ID_LOW)?,
        ]))
    }

    /// Reset it and set the mode. It sends nothing yet, with its lanes idle:
    /// start the receiver now, then [`stream`](Self::stream).
    ///
    /// # Errors
    ///
    /// When it stops answering.
    pub fn set_up(&mut self, delay: &mut impl DelayNs) -> Result<(), B::Error> {
        self.write(STREAM, 0)?;
        self.write(RESET, 1)?;
        delay.delay_ms(10);
        self.write(LANES, LANES_OFF)?;
        for (register, value) in RAW8_640X480 {
            self.write(register, value)?;
        }
        Ok(())
    }

    /// Turn the pictures by 180 degrees, for a camera that hangs upside down.
    /// Call it after [`set_up`](Self::set_up), which ends it, and before
    /// [`stream`](Self::stream). Their Bayer order is then GRBG instead of GBRG.
    ///
    /// # Errors
    ///
    /// When it does not answer.
    pub fn turn(&mut self) -> Result<(), B::Error> {
        self.write(COLUMNS, COLUMNS_BINNED)?;
        self.write(ROWS, ROWS_BINNED | REVERSED)
    }

    /// Start or stop the pictures.
    ///
    /// # Errors
    ///
    /// When it does not answer.
    pub fn stream(&mut self, on: bool) -> Result<(), B::Error> {
        self.write(
            LANES,
            if on {
                LANES_IDLE
            } else {
                LANES_IDLE | LANES_OFF
            },
        )?;
        self.write(STREAM, u8::from(on))
    }

    /// Send colour bars instead of what it sees, to check the way to the
    /// memory. [`set_up`](Self::set_up) ends it.
    ///
    /// # Errors
    ///
    /// When it does not answer.
    pub fn test_pattern(&mut self, on: bool) -> Result<(), B::Error> {
        self.write(TEST_PATTERN, u8::from(on) << 7)
    }

    fn read(&mut self, register: u16) -> Result<u8, B::Error> {
        let mut value = [0];
        self.0
            .write_read(ADDRESS, &register.to_be_bytes(), &mut value)?;
        Ok(value[0])
    }

    fn write(&mut self, register: u16, value: u8) -> Result<(), B::Error> {
        let [high, low] = register.to_be_bytes();
        self.0.write(ADDRESS, &[high, low, value])
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use core::convert::Infallible;
    use std::vec::Vec;

    use embedded_hal::i2c::{ErrorType, Operation};

    use super::*;

    /// A sensor that keeps what is written, in order.
    #[derive(Default)]
    struct Sensor(Vec<(u16, u8)>);

    impl ErrorType for Sensor {
        type Error = Infallible;
    }

    impl I2c for Sensor {
        fn transaction(
            &mut self,
            address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Infallible> {
            assert_eq!(address, ADDRESS);
            match operations {
                [Operation::Write([high, low, value])] => {
                    self.0.push((u16::from_be_bytes([*high, *low]), *value));
                }
                [Operation::Write([0x30, low]), Operation::Read(value)] => {
                    value[0] = if *low == 0x0A { 0x56 } else { 0x47 };
                }
                other => panic!("{other:?}"),
            }
            Ok(())
        }
    }

    struct NoDelay;

    impl DelayNs for NoDelay {
        fn delay_ns(&mut self, _: u32) {}
    }

    #[test]
    fn its_id_is_read_high_byte_first() {
        assert_eq!(Ov5647::new(Sensor::default()).id(), Ok(ID));
    }

    #[test]
    fn it_is_reset_first_and_streams_only_when_told() {
        let mut camera = Ov5647::new(Sensor::default());
        camera.set_up(&mut NoDelay).unwrap();
        assert_eq!(camera.0.0[..3], [(0x0100, 0), (0x0103, 1), (0x4800, 1)]);
        assert!(!camera.0.0.contains(&(0x0100, 1)));
        camera.stream(true).unwrap();
        assert_eq!(
            camera.0.0[camera.0.0.len() - 2..],
            [(0x4800, 0x24), (0x0100, 1)]
        );
    }

    #[test]
    fn turning_reverses_rows_and_columns_and_keeps_the_binning() {
        let mut camera = Ov5647::new(Sensor::default());
        camera.turn().unwrap();
        for (register, turned) in camera.0.0 {
            let (_, before) = RAW8_640X480.iter().find(|(r, _)| *r == register).unwrap();
            assert_eq!(before ^ turned, REVERSED);
        }
    }

    #[test]
    fn the_mode_is_the_size_it_says() {
        let of = |register| {
            RAW8_640X480
                .iter()
                .rfind(|(r, _)| *r == register)
                .unwrap()
                .1
        };
        assert_eq!(u16::from_be_bytes([of(0x3808), of(0x3809)]), WIDTH);
        assert_eq!(u16::from_be_bytes([of(0x380A), of(0x380B)]), HEIGHT);
        // The window it reads has room for that, one pixel in four.
        let across = |from, to| {
            u16::from_be_bytes([of(to), of(to + 1)]) + 1
                - u16::from_be_bytes([of(from), of(from + 1)])
        };
        assert_eq!((of(0x3814), of(0x3815)), (0x35, 0x35));
        let offset = u16::from_be_bytes([of(0x3810), of(0x3811)]);
        assert!(across(0x3800, 0x3804) / 4 >= WIDTH + offset);
        assert!(across(0x3802, 0x3806) / 4 >= HEIGHT);
    }
}
