//! Takes pictures from an OV5647 ribbon camera on the ESP32-P4-NANO's camera
//! connector, 640 by 480 and then 1280 by 960, in turns of 5 s, and reports
//! each second how many came whole and how bright they are. The connector's
//! control bus is the header's I2C, on GPIO7 and GPIO8.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{
    delay::Delay,
    i2c::master::{Config, I2c},
    main,
    psram::{Psram, PsramConfig},
    time::{Duration, Instant},
};
use esp32p4_boards::{
    csi::{Bayer, Buffer, Csi, Error, Pixels},
    ov5647::{self, LANE_MBPS, Ov5647, Size, View},
};
use esp32p4_boards_firmware::banner;
use log::{error, info, warn};

esp_bootloader_esp_idf::esp_app_desc!();

/// The larger picture's: three bytes for two pixels.
const BYTES: usize = 1280 * 960 / 2 * 3;

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    banner("csi-probe");
    // Before the receiver: it sets the supply of the camera's lanes.
    let psram = Psram::new(peripherals.PSRAM, PsramConfig::default());
    let Some(memory) = memory(&psram) else {
        error!("no PSRAM");
        stop();
    };
    let bus = I2c::new(peripherals.I2C0, Config::default())
        .expect("the default settings")
        .with_sda(peripherals.GPIO7)
        .with_scl(peripherals.GPIO8);
    let mut camera = Ov5647::new(bus);
    match camera.id() {
        Ok(ov5647::ID) => {}
        answer => {
            error!("no OV5647: {answer:x?}");
            stop();
        }
    }
    let mut delay = Delay::new();
    if let Err(error) = camera.set_up(&mut delay) {
        error!("the camera stopped answering: {error:?}");
        stop();
    }
    let pixels = Pixels::Yuv420(Bayer::Gbrg);
    let mut csi = Csi::new(
        peripherals.VDMA_CH0,
        LANE_MBPS,
        Size::Small.pixels(),
        pixels,
    );
    let mut buffer = Buffer::new(memory);
    for size in [Size::Small, Size::Large].into_iter().cycle() {
        // It is stopped for the receiver's restart.
        let ready = camera
            .stream(false)
            .and_then(|()| camera.show(View::Whole, size, false));
        if let Err(error) = ready {
            error!("the camera stopped answering: {error:?}");
            break;
        }
        if !csi.restart(size.pixels()) {
            error!("the receiver is stuck");
            break;
        }
        if let Err(error) = camera.stream(true) {
            error!("the camera stopped answering: {error:?}");
            break;
        }
        info!("{size:?}");
        for _ in 0..5 {
            buffer = match second(&mut csi, buffer) {
                Ok(buffer) => buffer,
                Err(error) => {
                    error!("no more pictures: {error:?}");
                    stop();
                }
            };
        }
    }
    stop();
}

/// Take pictures for a second, and say how they were.
fn second(csi: &mut Csi, mut buffer: Buffer) -> Result<Buffer, Error> {
    let since = Instant::now();
    let (mut whole, mut broken) = (0_u32, 0_u32);
    while since.elapsed() < Duration::from_secs(1) {
        csi.begin(buffer)?;
        let came = loop {
            if let Some(came) = csi.poll(Duration::from_millis(500)) {
                break came;
            }
        };
        buffer = match came {
            Ok(buffer) => {
                whole += 1;
                buffer
            }
            Err(Error::Picture(fault, buffer)) => {
                broken += 1;
                warn!("{fault:x?}");
                buffer
            }
            Err(error) => return Err(error),
        };
    }
    // Every 64th byte is enough; with the colours in it, grey is 128.
    let some = buffer.picture().iter().step_by(64);
    let (sum, count) = some.fold((0_u32, 0_u32), |(sum, count), byte| {
        (sum + u32::from(*byte), count + 1)
    });
    let mean = sum / count.max(1);
    info!("{whole} whole, {broken} broken, bytes of {mean} on average");
    Ok(buffer)
}

/// The start of the PSRAM, for a picture.
#[expect(unsafe_code, reason = "the PSRAM comes as a pointer")]
fn memory(psram: &Psram) -> Option<&'static mut [u8]> {
    let (start, bytes) = psram.raw_parts();
    // SAFETY: it is mapped for good, holds any bytes, and nothing else here
    // uses it: there is no allocator.
    (bytes >= BYTES).then(|| unsafe { core::slice::from_raw_parts_mut(start, BYTES) })
}

fn stop() -> ! {
    info!("the end");
    loop {
        core::hint::spin_loop();
    }
}
