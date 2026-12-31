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

/// How much of the sensor's view a picture shows. Its size stays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum View {
    /// Nearly all of it: one pixel in four each way, some of them binned.
    Whole,
    /// The middle half each way, twice as large: binned two by two.
    Middle,
}

/// The registers that say what of the sensor is read: the first and last
/// column and row, how far it steps, and where in that the picture begins.
/// The first ones are multiples of four and the beginnings even, so that all
/// have the same Bayer order.
const fn window(view: View) -> [(u16, u8); 14] {
    const fn high(value: u16) -> u8 {
        value.to_be_bytes()[0]
    }
    const fn low(value: u16) -> u8 {
        value.to_be_bytes()[1]
    }
    let (from, to, step, at) = match view {
        View::Whole => ((16, 0), (2607, 1951), 0x35, (4, 0)),
        View::Middle => ((640, 480), (1951, 1455), 0x31, (8, 4)),
    };
    [
        (0x3800, high(from.0)),
        (0x3801, low(from.0)),
        (0x3802, high(from.1)),
        (0x3803, low(from.1)),
        (0x3804, high(to.0)),
        (0x3805, low(to.0)),
        (0x3806, high(to.1)),
        (0x3807, low(to.1)),
        (0x3810, 0),
        (0x3811, at.0),
        (0x3812, 0),
        (0x3813, at.1),
        (0x3814, step),
        (0x3815, step),
    ]
}

/// The mode, register by register, but for its [`window`].
const RAW8_640X480: [(u16, u8); 74] = [
    (0x3034, 0x18),
    (0x3035, 0x41),
    (0x3036, 0x80),
    (0x303C, 0x11),
    (0x3106, 0xF5),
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
    (0x3708, 0x64),
    (0x3709, 0x52),
    (0x3808, 0x02),
    (0x3809, 0x80),
    (0x380A, 0x01),
    (0x380B, 0xE0),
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
        self.show(View::Whole, false)
    }

    /// Show `view`, turned by 180 degrees if `turned`, for a camera that hangs
    /// upside down. Their Bayer order is GRBG then, and otherwise GBRG.
    ///
    /// It may [`stream`](Self::stream) meanwhile, but the picture under way may
    /// then not be whole. Do not stop it for this: the receiver took nothing
    /// more from one that was started again. [`set_up`](Self::set_up) shows all, not turned.
    ///
    /// # Errors
    ///
    /// When it does not answer.
    pub fn show(&mut self, view: View, turned: bool) -> Result<(), B::Error> {
        for (register, value) in window(view) {
            self.write(register, value)?;
        }
        let (columns, rows) = if turned { (0, REVERSED) } else { (REVERSED, 0) };
        self.write(COLUMNS, COLUMNS_BINNED | columns)?;
        self.write(ROWS, ROWS_BINNED | rows)
    }

    /// Have it aim for a mean of `mean` of 255 in the raw picture, as far as
    /// its exposure and gain reach. [`set_up`](Self::set_up) sets about 84.
    ///
    /// # Errors
    ///
    /// When it does not answer.
    pub fn aim_for(&mut self, mean: u8) -> Result<(), B::Error> {
        // It leaves the exposure alone within 8 % of that, and goes in large
        // steps from twice as bright or half as dark.
        let mean = u16::from(mean);
        let (high, low) = (mean * 27 / 25, mean * 23 / 25);
        for (register, value) in [
            (0x3A0F, high),
            (0x3A10, low),
            (0x3A1B, high),
            (0x3A1E, low),
            (0x3A11, high * 2),
            (0x3A1F, low / 2),
        ] {
            self.write(register, u8::try_from(value).unwrap_or(u8::MAX))?;
        }
        Ok(())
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

    /// Have it amplify at most `sixteenths` / 16 times, up to 1023, once its
    /// exposure is as long as it gets: more is brighter in the dark, with more
    /// noise. [`set_up`](Self::set_up) sets 15.5 times.
    ///
    /// # Errors
    ///
    /// When it does not answer.
    pub fn limit_gain(&mut self, sixteenths: u16) -> Result<(), B::Error> {
        let [high, low] = sixteenths.min(1023).to_be_bytes();
        self.write(0x3A18, high)?;
        self.write(0x3A19, low)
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

    /// What the last write to `register` was.
    fn last(camera: &Ov5647<Sensor>, register: u16) -> u8 {
        let of = |(r, _): &&(u16, u8)| *r == register;
        camera.0.0.iter().rfind(of).unwrap().1
    }

    #[test]
    fn turning_reverses_rows_and_columns_and_keeps_the_binning() {
        let mut camera = Ov5647::new(Sensor::default());
        camera.set_up(&mut NoDelay).unwrap();
        let before = (last(&camera, ROWS), last(&camera, COLUMNS));
        assert_eq!(before, (0x41, 0x03));
        camera.show(View::Whole, true).unwrap();
        assert_eq!((last(&camera, ROWS), last(&camera, COLUMNS)), (0x43, 0x01));
        camera.show(View::Whole, false).unwrap();
        assert_eq!((last(&camera, ROWS), last(&camera, COLUMNS)), before);
    }

    #[test]
    fn a_picture_fits_in_the_middle_of_its_window() {
        for (view, step) in [(View::Whole, 4), (View::Middle, 2)] {
            let mut camera = Ov5647::new(Sensor::default());
            camera.show(view, false).unwrap();
            let of = |r| u16::from_be_bytes([last(&camera, r), last(&camera, r + 1)]);
            let odd = u16::from(last(&camera, 0x3814) >> 4);
            let even = u16::from(last(&camera, 0x3814) & 0xF);
            assert_eq!((odd + even) / 2, step);
            for (from, to, at, size, all) in [
                (0x3800, 0x3804, 0x3810, WIDTH, 2624),
                (0x3802, 0x3806, 0x3812, HEIGHT, 1956),
            ] {
                assert!(of(to) < all);
                assert!((of(to) + 1 - of(from)) / step >= of(at) + size);
                // The same Bayer order for all.
                assert!(of(from).is_multiple_of(4) && of(at).is_multiple_of(2));
            }
        }
    }

    #[test]
    fn any_brightness_fits_its_registers() {
        for mean in [0, 80, u8::MAX] {
            let mut camera = Ov5647::new(Sensor::default());
            camera.aim_for(mean).unwrap();
            assert!(last(&camera, 0x3A10) <= last(&camera, 0x3A0F));
            assert!(last(&camera, 0x3A1F) <= last(&camera, 0x3A11));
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
    }
}
