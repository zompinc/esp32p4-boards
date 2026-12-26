//! Drives a USB Audio Class 2 headset on the high-speed port with
//! usb-drivers' DWC2 driver: its microphone and its earpiece together, at
//! 48 kHz for 30 s. The earpiece plays a 1 kHz tone at -12 dBFS; each second
//! the console shows the packets each way, the microphone's loudest sample
//! and the packets the driver missed.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};
use esp32p4_boards::usb_host::{self, PortEvent};
use log::{error, info, warn};
use usb_host_driver::{
    host::Host,
    uac::{Earphones, Stream},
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

/// The address the program gives the headset.
const ADDRESS: u8 = 1;
const RATE: u32 = 48_000;
const SECONDS: u64 = SECONDS_KEPT as u64;
const SECONDS_KEPT: usize = 30;

/// What one second brought, logged once the streams stop: a console line
/// takes about 15 ms with interrupts off, longer than a queue lasts.
#[derive(Clone, Copy, Default)]
struct Second {
    written: u32,
    queued: usize,
    earpiece_missed: u32,
    read: u32,
    peak: u16,
    microphone_missed: u32,
    in_writes: u64,
    in_reads: u64,
    passes: u32,
}
/// One cycle of a 1 kHz sine at 48 kHz, a quarter of full scale.
const TONE: [i16; 48] = [
    0, 1069, 2120, 3135, 4096, 4987, 5793, 6499, 7094, 7568, 7913, 8122, 8192, 8122, 7913, 7568,
    7094, 6499, 5793, 4987, 4096, 3135, 2120, 1069, 0, -1069, -2120, -3135, -4096, -4987, -5793,
    -6499, -7094, -7568, -7913, -8122, -8192, -8122, -7913, -7568, -7094, -6499, -5793, -4987,
    -4096, -3135, -2120, -1069,
];
/// The most packets each way one pass of the loop moves.
const PER_PASS: usize = 64;
/// The most bytes one packet carries either way.
const PACKET_BYTES: usize = 1024;

/// Two small endpoints take 8 pages each.
static POOL: [usb_host::Page; 16] = [const { usb_host::Page::new() }; 16];

#[main]
fn main() -> ! {
    // esp-hal starts the ESP32-P4 at 100 MHz; USB streams need all 400.
    let peripherals =
        esp_hal::init(esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()));
    esp_log::init_uart!(peripherals);
    info!(
        "usb-headset-probe {} on {}",
        env!("FIRMWARE_VERSION"),
        BOARD.name
    );
    let mut host = match usb_host::start(peripherals.USB_HS, &POOL) {
        Ok(host) => host,
        Err(error) => panic!("bring-up failed: {error:?}"),
    };
    let mut last = Instant::now();
    loop {
        match usb_host::poll_port(&mut host) {
            PortEvent::Quiet => {}
            PortEvent::Device(target) => match Earphones::enumerate(&mut host, target, ADDRESS) {
                Ok(earphones) => run(&mut host, earphones),
                Err(error) => error!("enumerate: {error:?}"),
            },
            other => warn!("port: {other:?}"),
        }
        if last.elapsed().as_secs() >= 10 {
            last = Instant::now();
            info!("waiting for a headset");
        }
    }
}

fn describe(name: &str, stream: &Stream) {
    info!(
        "{name}: interface {} alt {}, endpoint {:#04x}, {} bytes every {} microframes, {} ch x {} bits, clock {}, feature unit {:?}",
        stream.interface,
        stream.alternate,
        stream.endpoint,
        stream.max_packet,
        1_u32 << stream.interval.saturating_sub(1).min(15),
        stream.channels,
        stream.bits,
        stream.clock,
        stream.feature_unit
    );
}

/// Stream both ways for [`SECONDS`], then release the headset.
fn run<H: Host>(host: &mut H, mut earphones: Earphones) {
    describe("microphone", &earphones.microphone);
    describe("earpiece", &earphones.earpiece);
    let (microphone, earpiece) = match earphones.open(host, RATE) {
        Ok(isos) => isos,
        Err(error) => {
            error!("open: {error:?}");
            earphones.release(host);
            return;
        }
    };
    let out = earphones.earpiece;
    let frames = earphones.frames_each_interval(RATE).1 as usize;
    let out_bytes = frames * out.frame_bytes();
    info!("earpiece: {frames} frames, {out_bytes} bytes a packet");

    let mut packet = [0_u8; PACKET_BYTES];
    let mut phase = 0;
    let (mut written, mut read, mut peak) = (0_u32, 0_u32, 0_u16);
    let begun = Instant::now();
    let mut second = 0;
    let mut passes = 0_u32;
    // Microseconds this second in writes, reads, and the rest of the loop.
    let (mut in_writes, mut in_reads) = (0_u64, 0_u64);
    let mut seconds = [Second::default(); SECONDS_KEPT];
    while second < SECONDS {
        passes += 1;
        // Takes what the controller finished, so `iso_room` sees it, and
        // restarts a halted stream.
        if let Err(error) = host.service(|_| {}) {
            error!("service: {error:?}");
            break;
        }
        let t0 = Instant::now();
        // At most a queue's worth each way a pass, so neither side starves
        // the other or the clock.
        for _ in 0..PER_PASS {
            if host.iso_room(earpiece) == 0 {
                break;
            }
            let Some(bytes) = packet.get_mut(..out_bytes) else {
                break;
            };
            phase = fill(bytes, out.channels, out.subslot, phase);
            if !host.iso_write(earpiece, bytes) {
                break;
            }
            written += 1;
        }
        let t1 = Instant::now();
        for _ in 0..PER_PASS {
            let Some(len) = host.iso_read(microphone, &mut packet) else {
                break;
            };
            read += 1;
            peak = peak.max(loudest(packet.get(..len).unwrap_or_default()));
        }
        in_writes += (t1 - t0).as_micros();
        in_reads += t1.elapsed().as_micros();
        if begun.elapsed().as_secs() > second {
            second += 1;
            if let Some(slot) = usize::try_from(second - 1)
                .ok()
                .and_then(|i| seconds.get_mut(i))
            {
                *slot = Second {
                    written,
                    queued: host.iso_queued(earpiece),
                    earpiece_missed: host.iso_missed(earpiece),
                    read,
                    peak,
                    microphone_missed: host.iso_missed(microphone),
                    in_writes,
                    in_reads,
                    passes,
                };
            }
            (written, read, peak, in_writes, in_reads) = (0, 0, 0, 0, 0);
        }
    }
    earphones.release(host);
    for (index, kept) in seconds
        .iter()
        .take(usize::try_from(second).unwrap_or(SECONDS_KEPT))
        .enumerate()
    {
        info!(
            "{:2} s: earpiece {} packets, {} queued, missed {}; microphone {} packets, peak {}, missed {}; writes {} us, reads {} us, {} passes",
            index + 1,
            kept.written,
            kept.queued,
            kept.earpiece_missed,
            kept.read,
            kept.peak,
            kept.microphone_missed,
            kept.in_writes,
            kept.in_reads,
            kept.passes
        );
    }
    info!("done; replug the headset to run again");
}

/// Fill `bytes` with the tone, from `phase` in [`TONE`], the same on every
/// channel: where the next packet starts.
fn fill(bytes: &mut [u8], channels: u8, subslot: u8, mut phase: usize) -> usize {
    let frame = usize::from(channels) * usize::from(subslot);
    for chunk in bytes.chunks_exact_mut(frame.max(1)) {
        let sample = TONE[phase].to_le_bytes();
        for slot in chunk.chunks_exact_mut(usize::from(subslot).max(1)) {
            // 16-bit samples in a wider slot sit in its top bytes.
            let (low, high) = slot.split_at_mut(slot.len().saturating_sub(2));
            low.fill(0);
            high.copy_from_slice(sample.get(..high.len()).unwrap_or_default());
        }
        phase = (phase + 1) % TONE.len();
    }
    phase
}

/// The loudest 16-bit sample in a packet, as a magnitude.
fn loudest(packet: &[u8]) -> u16 {
    packet
        .as_chunks::<2>()
        .0
        .iter()
        .map(|&s| i16::from_le_bytes(s).unsigned_abs())
        .max()
        .unwrap_or(0)
}
