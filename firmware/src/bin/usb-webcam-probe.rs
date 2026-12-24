//! Streams a UVC webcam on the high-speed port with usb-drivers' DWC2
//! driver, and reports each second what arrived: frames whole and in error,
//! frames that do not start as a JPEG does, packets the driver missed.
//!
//! It runs MJPEG at 640x480 for 30 s, with the reader stopped for 100 ms
//! after 10 s, then at 1920x1080 for 30 s. The isochronous pool is in
//! internal RAM (64 pages, enough for 640x480 only), or in PSRAM (128
//! pages) with the `psram-pool` feature.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};
use esp32p4_boards::usb_host::{self, PortEvent};
use log::{error, info, warn};
use usb_host_driver::{
    host::Host,
    uvc::{Frames, Kind, Webcam},
};

#[cfg(all(feature = "nano", feature = "wt99p4c5-s1"))]
compile_error!("pick one board feature, not both");
#[cfg(feature = "nano")]
use esp32p4_boards::nano::BOARD;
#[cfg(feature = "wt99p4c5-s1")]
use esp32p4_boards::wt99p4c5_s1::BOARD;
#[cfg(not(any(feature = "nano", feature = "wt99p4c5-s1")))]
compile_error!("pick a board: --features nano or --features wt99p4c5-s1");

esp_bootloader_esp_idf::esp_app_desc!();

/// The address the program gives the camera.
const ADDRESS: u8 = 1;
/// The frame sizes streamed, in order, and for how long.
const SIZES: [(u16, u16); 2] = [(640, 480), (1920, 1080)];
const SECONDS: u64 = SECONDS_KEPT as u64;
const SECONDS_KEPT: usize = 30;
/// When, into the first size, the reader stops, and for how long.
const STALL_AT_SECONDS: u64 = 10;
const STALL_MILLIS: u64 = 100;
/// A JPEG's first two bytes.
const JPEG_START: [u8; 2] = [0xFF, 0xD8];
/// The most bytes one interval brings: three 1024-byte transactions.
const PACKET_BYTES: usize = 3 * 1024;

#[cfg(not(feature = "psram-pool"))]
static POOL: [usb_host::Page; 64] = [const { usb_host::Page::new() }; 64];

#[main]
fn main() -> ! {
    // esp-hal starts the ESP32-P4 at 100 MHz; USB streams need all 400.
    let peripherals =
        esp_hal::init(esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()));
    esp_log::init_uart!(peripherals);
    info!(
        "usb-webcam-probe {} on {}",
        env!("FIRMWARE_VERSION"),
        BOARD.name
    );

    #[cfg(feature = "psram-pool")]
    let pool = usb_host::psram_pool(
        esp_hal::psram::Psram::new(peripherals.PSRAM, esp_hal::psram::PsramConfig::default()),
        128,
    );
    #[cfg(not(feature = "psram-pool"))]
    let pool = &POOL;
    info!(
        "pool: {} pages at {:#010x}",
        pool.len(),
        pool.as_ptr() as usize
    );

    let mut host = match usb_host::start(peripherals.USB_HS, pool) {
        Ok(host) => host,
        Err(error) => panic!("bring-up failed: {error:?}"),
    };
    let mut last = Instant::now();
    loop {
        match usb_host::poll_port(&mut host) {
            PortEvent::Quiet => {}
            PortEvent::Device(target) => match Webcam::enumerate(&mut host, target, ADDRESS) {
                Ok(webcam) => run(&mut host, webcam),
                Err(error) => error!("enumerate: {error:?}"),
            },
            other => warn!("port: {other:?}"),
        }
        if last.elapsed().as_secs() >= 10 {
            last = Instant::now();
            info!("waiting for a camera");
        }
    }
}

/// Stream each of [`SIZES`], then release the camera.
fn run<H: Host>(host: &mut H, mut webcam: Webcam) {
    let camera = &webcam.camera;
    info!(
        "camera: UVC {:x}.{:02x}, streaming interface {}, endpoint {:#04x}",
        camera.version >> 8,
        camera.version & 0xFF,
        camera.streaming,
        camera.endpoint
    );
    for alternate in camera.alternates() {
        info!(
            "  alt {}: {} x {} bytes",
            alternate.setting,
            alternate.transactions(),
            alternate.packet()
        );
    }
    for (index, (width, height)) in SIZES.into_iter().enumerate() {
        let Some(frame) = webcam.camera.frame(Kind::Mjpeg, width, height) else {
            warn!("no MJPEG {width}x{height}");
            continue;
        };
        match webcam.start(host, &frame) {
            Ok(streaming) => {
                info!(
                    "MJPEG {width}x{height}: alt {}, {} x {} bytes, payload {} asked, enough {}",
                    streaming.alternate.setting,
                    streaming.alternate.transactions(),
                    streaming.alternate.packet(),
                    streaming.probe.max_payload,
                    streaming.enough
                );
                let stall = (index == 0).then_some(STALL_AT_SECONDS);
                read(host, streaming.iso, stall);
            }
            Err(error) => error!("MJPEG {width}x{height}: {error:?}"),
        }
        webcam.stop(host);
    }
    webcam.release(host);
    info!("done; replug the camera to run again");
}

/// One payload as it came: for a frame that does not start as a JPEG does.
#[derive(Clone, Copy, Default)]
struct Seen {
    /// The packet's length, header included.
    len: usize,
    /// The payload header, up to its 12 bytes (`bHeaderLength`,
    /// `bmHeaderInfo`, PTS, SCR).
    header: [u8; 12],
    /// The first data bytes.
    data: [u8; 16],
}

impl Seen {
    fn of(packet: &[u8], data: &[u8]) -> Self {
        let mut seen = Seen {
            len: packet.len(),
            ..Seen::default()
        };
        let header = packet.len() - data.len();
        for (to, from) in seen.header.iter_mut().zip(&packet[..header]) {
            *to = *from;
        }
        for (to, from) in seen.data.iter_mut().zip(data) {
            *to = *from;
        }
        seen
    }
}

/// A frame that did not start as a JPEG does: the last two payloads of the
/// frame before it, and its own first three.
#[derive(Clone, Copy, Default)]
struct Odd {
    second: u64,
    before: [Option<Seen>; 2],
    first: [Option<Seen>; 3],
    taken: usize,
}

/// The most odd frames kept.
const ODD_KEPT: usize = 4;

/// What one second brought.
#[derive(Clone, Copy, Default)]
struct Tally {
    /// `iso_missed` at its end.
    missed: u32,
    packets: u32,
    bytes: usize,
    whole: u32,
    errors: u32,
    /// Frames that do not start as a JPEG does: what DMA into memory the
    /// controller cannot reach, or stale cache lines, would give.
    not_jpeg: u32,
}

/// Read the stream for [`SECONDS`], stopping for [`STALL_MILLIS`] at
/// `stall` seconds, then log each second. Nothing is logged while it
/// reads: a line takes the console about 13 ms with interrupts off, which
/// is most of the queue.
fn read<H: Host>(host: &mut H, iso: usize, stall: Option<u64>) {
    let mut seconds = [Tally::default(); SECONDS_KEPT];
    let mut stall_result = None;
    let mut odd = [Odd::default(); ODD_KEPT];
    let mut odd_count: usize = 0;
    // The last two payloads, newest last.
    let mut recent: [Option<Seen>; 2] = [None; 2];
    let mut packet = [0; PACKET_BYTES];
    let mut frames = Frames::new();
    // Whether the next bytes start a frame.
    let mut starting = true;
    let mut tally = Tally::default();
    let begun = Instant::now();
    let mut second = 0;
    let mut stalled = false;
    let mut missed = host.iso_missed(iso);
    while second < SECONDS {
        if !stalled && stall.is_some_and(|at| begun.elapsed().as_secs() >= at) {
            stalled = true;
            let before = host.iso_missed(iso);
            let until = Instant::now();
            while until.elapsed().as_millis() < STALL_MILLIS {}
            // Let a halted channel show before reading again.
            let mut resumed = false;
            let waited = Instant::now();
            while waited.elapsed().as_millis() < 50 {
                if host.iso_read(iso, &mut packet).is_some() {
                    resumed = true;
                    break;
                }
            }
            stall_result = Some((second, before, host.iso_missed(iso), resumed));
            frames.lost();
            missed = host.iso_missed(iso);
        }
        if let Some(len) = host.iso_read(iso, &mut packet) {
            // A packet missed spoils the frame it fell in.
            let now_missed = host.iso_missed(iso);
            if now_missed != missed {
                missed = now_missed;
                frames.lost();
            }
            tally.packets += 1;
            let payload = frames.push(packet.get(..len).unwrap_or_default());
            if let Some(ended) = payload.before {
                count(&mut tally, ended.error);
                starting = true;
            }
            if !payload.data.is_empty() {
                let raw = packet.get(..len).unwrap_or_default();
                let seen = Seen::of(raw, payload.data);
                // Payloads of an odd frame still being taken.
                if let Some(event) = odd_count
                    .checked_sub(1)
                    .and_then(|i| odd.get_mut(i))
                    .filter(|e| e.taken < 3 && !starting)
                {
                    event.first[event.taken] = Some(seen);
                    event.taken += 1;
                }
                if starting && !payload.data.starts_with(&JPEG_START) {
                    tally.not_jpeg += 1;
                    if let Some(event) = odd.get_mut(odd_count) {
                        *event = Odd {
                            second,
                            before: recent,
                            first: [Some(seen), None, None],
                            taken: 1,
                        };
                        odd_count += 1;
                    }
                }
                recent = [recent[1], Some(seen)];
                starting = false;
                tally.bytes += payload.data.len();
            }
            if let Some(ended) = payload.ended {
                count(&mut tally, ended.error);
                starting = true;
            }
        } else if let Err(error) = host.service(|_| {}) {
            // Caught up: the driver takes what finished and restarts a
            // halted stream.
            error!("service: {error:?}");
            break;
        }
        if begun.elapsed().as_secs() > second {
            tally.missed = host.iso_missed(iso);
            if let Some(slot) = seconds.get_mut(usize::try_from(second).unwrap_or(usize::MAX)) {
                *slot = tally;
            }
            second += 1;
            tally = Tally::default();
        }
    }
    let kept = usize::try_from(second).unwrap_or(SECONDS_KEPT);
    report(
        seconds.get(..kept).unwrap_or(&seconds),
        stall_result,
        odd.get(..odd_count).unwrap_or_default(),
    );
}

/// Log what [`read`] held: the odd frames' payloads, then each second.
fn report(seconds: &[Tally], stall_result: Option<(u64, u32, u32, bool)>, odd: &[Odd]) {
    for event in odd {
        info!("frame not starting FF D8, in second {}:", event.second + 1);
        let payloads = event
            .before
            .iter()
            .map(|s| ("  before", s))
            .chain(event.first.iter().map(|s| ("  its own", s)));
        for (name, seen) in payloads {
            if let Some(seen) = seen {
                info!(
                    "{name}: {} bytes, header {:02x?}, data {:02x?}",
                    seen.len,
                    &seen.header[..usize::from(seen.header[0]).min(12)],
                    seen.data
                );
            }
        }
    }
    for (index, tally) in seconds.iter().enumerate() {
        if let Some((at, before, after, resumed)) = stall_result
            && usize::try_from(at).is_ok_and(|at| at == index)
        {
            info!("stalled {STALL_MILLIS} ms: missed {before} -> {after}, resumed {resumed}");
        }
        info!(
            "{:2} s: {} frames whole, {} in error, {} not JPEG; {} packets, {} bytes; missed {}",
            index + 1,
            tally.whole,
            tally.errors,
            tally.not_jpeg,
            tally.packets,
            tally.bytes,
            tally.missed
        );
    }
}

fn count(tally: &mut Tally, error: bool) {
    if error {
        tally.errors += 1;
    } else {
        tally.whole += 1;
    }
}
