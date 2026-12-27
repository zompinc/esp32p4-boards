//! What the programs share: the board they are built for, their start-up,
//! and, for the USB host probes, the wait for a device on the high-speed
//! port and a headset's two streams.

#![no_std]

pub mod keyboard;
pub mod tone;
pub mod walk;

use esp_hal::{peripherals::Peripherals, time::Instant};
use esp32p4_boards::usb_host::{self, Host, Page, PortEvent};
use log::{error, info, warn};
use usb_host_driver::{dwc2::Mode, host::Target, uac::Earphones};

#[cfg(all(feature = "nano", feature = "wt99p4c5-s1"))]
compile_error!("pick one board feature, not both");
#[cfg(feature = "nano")]
pub use esp32p4_boards::nano::BOARD;
#[cfg(feature = "wt99p4c5-s1")]
pub use esp32p4_boards::wt99p4c5_s1::BOARD;
#[cfg(not(any(feature = "nano", feature = "wt99p4c5-s1")))]
compile_error!("pick a board: --features nano or --features wt99p4c5-s1");

/// esp-hal with the processor at 400 MHz: it starts at 100, and USB
/// streams need all 400. The program then puts its console on UART0 with
/// `esp_log::init_uart!` and calls [`banner`].
#[must_use]
pub fn init() -> Peripherals {
    esp_hal::init(esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()))
}

/// Log the program's name, its version and the board.
pub fn banner(program: &str) {
    info!("{program} {} on {}", env!("FIRMWARE_VERSION"), BOARD.name);
}

/// The controller's mode: buffer DMA with the `buffer-dma` feature, for
/// devices behind a hub's translator, else descriptor DMA.
const MODE: Mode = if cfg!(feature = "buffer-dma") {
    Mode::Buffer
} else {
    Mode::Descriptor
};

/// The high-speed controller as a host, with `pool` for isochronous
/// buffers.
///
/// # Panics
///
/// When the bring-up fails: nothing else is worth doing then.
pub fn host(usb: esp_hal::peripherals::USB_HS<'static>, pool: &'static [Page]) -> Host<'static> {
    host_in(usb, pool, MODE)
}

/// [`host`], with the controller in `mode` whatever the features say.
///
/// # Panics
///
/// As [`host`].
pub fn host_in(
    usb: esp_hal::peripherals::USB_HS<'static>,
    pool: &'static [Page],
    mode: Mode,
) -> Host<'static> {
    info!("controller in {mode:?} DMA mode");
    match usb_host::start_in(usb, pool, mode) {
        Ok(host) => host,
        Err(error) => panic!("bring-up failed: {error:?}"),
    }
}

/// Wait for devices on the port for ever, handing each one, reset and in
/// its default state, to `device`. Every 10 s without one the log says
/// "waiting for `what`".
pub fn each_device(
    host: &mut Host<'static>,
    what: &str,
    mut device: impl FnMut(&mut Host<'static>, Target),
) -> ! {
    let mut last = Instant::now();
    loop {
        match usb_host::poll_port(host) {
            PortEvent::Quiet => {}
            PortEvent::Device(target) => device(host, target),
            other => warn!("port: {other:?}"),
        }
        if last.elapsed().as_secs() >= 10 {
            last = Instant::now();
            info!("waiting for {what}");
        }
    }
}

/// A headset's microphone and earpiece, open, for a probe that keeps them
/// going with silence while it measures something else.
pub struct Streams {
    /// The microphone's isochronous endpoint, as the host numbers it.
    pub microphone: usize,
    /// The earpiece's.
    pub earpiece: usize,
    /// The bytes of one earpiece packet.
    out_bytes: usize,
}

impl Streams {
    /// Open both streams at `rate`: the headset back with them, or `None`
    /// once it is released, the reason logged.
    pub fn open(
        host: &mut Host<'static>,
        mut earphones: Earphones,
        rate: u32,
    ) -> Option<(Earphones, Streams)> {
        match earphones.open(host, rate) {
            Ok((microphone, earpiece)) => {
                let out_bytes = earphones.frames_each_interval(rate).1 as usize
                    * earphones.earpiece.frame_bytes();
                Some((
                    earphones,
                    Streams {
                        microphone,
                        earpiece,
                        out_bytes,
                    },
                ))
            }
            Err(error) => {
                error!("headset open: {error:?}");
                earphones.release(host);
                None
            }
        }
    }

    /// Service the controller, fill the earpiece's queue with silence and
    /// drain the microphone's: the packets each way.
    pub fn feed(&self, host: &mut Host<'static>) -> (u32, u32) {
        let mut packet = [0_u8; 1024];
        let (mut written, mut read) = (0, 0);
        if let Err(error) = host.service(|_| {}) {
            error!("service: {error:?}");
        }
        while host.iso_room(self.earpiece) > 0 {
            let Some(bytes) = packet.get_mut(..self.out_bytes) else {
                break;
            };
            bytes.fill(0);
            if !host.iso_write(self.earpiece, bytes) {
                break;
            }
            written += 1;
        }
        while host.iso_read(self.microphone, &mut packet).is_some() {
            read += 1;
        }
        (written, read)
    }
}
