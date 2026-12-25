//! Measures how often the high-speed controller's frame number register
//! (HFNUM) reads wrong. Once a device on the port is reset and enabled, it
//! reads HFNUM back to back for 30 s with nothing else going on and counts
//! reads that jump ahead of the next one: the next read is lower, though the
//! counter only moves forward. Each such jump is logged with the
//! (micro)frame numbers on either side. A USB Audio headset on the port is
//! then measured again with both its streams running, as the counter misread
//! only under that load.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};
use esp32p4_boards::usb_host::{self, PortEvent};
use log::{error, info, warn};
use usb_host_driver::{host::Host, uac::Earphones};

#[cfg(all(feature = "nano", feature = "wt99p4c5-s1"))]
compile_error!("pick one board feature, not both");
#[cfg(feature = "nano")]
use esp32p4_boards::nano::BOARD;
#[cfg(feature = "wt99p4c5-s1")]
use esp32p4_boards::wt99p4c5_s1::BOARD;
#[cfg(not(any(feature = "nano", feature = "wt99p4c5-s1")))]
compile_error!("pick a board: --features nano or --features wt99p4c5-s1");

esp_bootloader_esp_idf::esp_app_desc!();

/// A headset's two small endpoints take 8 pages each.
static POOL: [usb_host::Page; 16] = [const { usb_host::Page::new() }; 16];

/// The high-speed controller's `HFNUM`.
const HFNUM: usize = 0x5000_0408;
const SECONDS: u64 = 30;
/// The most jumps logged one by one.
const KEPT: usize = 32;

#[main]
fn main() -> ! {
    let peripherals =
        esp_hal::init(esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()));
    esp_log::init_uart!(peripherals);
    info!(
        "usb-hfnum-probe {} on {}",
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
            PortEvent::Device(target) => {
                info!(
                    "{:?}-speed device on the port; reading HFNUM for {SECONDS} s",
                    target.speed
                );
                info!("idle bus:");
                measure(|| {});
                match Earphones::enumerate(&mut host, target, 1) {
                    Ok(earphones) => streaming(&mut host, earphones),
                    Err(error) => info!("not a headset ({error:?}); done"),
                }
                info!("done; replug to run again");
            }
            other => warn!("port: {other:?}"),
        }
        if last.elapsed().as_secs() >= 10 {
            last = Instant::now();
            info!("waiting for a device");
        }
    }
}

#[expect(unsafe_code, reason = "HFNUM is not in esp-hal's register crate")]
fn hfnum() -> u32 {
    // SAFETY: a read of a read-only register of the controller, which
    // `usb_host::start` has clocked and taken out of reset.
    unsafe { core::ptr::read_volatile(HFNUM as *const u32) & 0x3fff }
}

/// Measure again with the headset's streams running: the loop services the
/// controller and keeps the earpiece fed every 256 reads.
fn streaming<H: Host>(host: &mut H, mut earphones: Earphones) {
    let (microphone, earpiece) = match earphones.open(host, 48_000) {
        Ok(isos) => isos,
        Err(error) => {
            error!("headset open: {error:?}");
            earphones.release(host);
            return;
        }
    };
    let out_bytes =
        earphones.earpiece.frames_per_interval(48_000) as usize * earphones.earpiece.frame_bytes();
    let mut packet = [0_u8; 1024];
    let mut calls = 0_u32;
    info!("both streams running:");
    measure(|| {
        calls += 1;
        if !calls.is_multiple_of(256) {
            return;
        }
        let _ = host.service(|_| {});
        while host.iso_room(earpiece) > 0 {
            let Some(bytes) = packet.get_mut(..out_bytes) else {
                break;
            };
            bytes.fill(0);
            if !host.iso_write(earpiece, bytes) {
                break;
            }
        }
        while host.iso_read(microphone, &mut packet).is_some() {}
    });
    info!(
        "earpiece missed {}, microphone missed {}",
        host.iso_missed(earpiece),
        host.iso_missed(microphone)
    );
    earphones.release(host);
}

/// Count and log the reads that jump ahead of the read after them, calling
/// `between` after each read.
fn measure(mut between: impl FnMut()) {
    let mut jumps = [(0_u32, 0_u32, 0_u32); KEPT];
    let (mut reads, mut count, mut forward) = (0_u64, 0_usize, 0_u64);
    let mut by_microframe = [0_u32; 8];
    let mut before = hfnum();
    let mut current = hfnum();
    let begun = Instant::now();
    while begun.elapsed().as_secs() < SECONDS {
        let after = hfnum();
        reads += 1;
        between();
        // Ahead of both neighbours, which agree within one step.
        let ahead = |x: u32, y: u32| (x.wrapping_sub(y) & 0x3fff) < 0x2000 && x != y;
        if ahead(current, after) && ahead(current, before) && !ahead(before, after) {
            if let Some(slot) = jumps.get_mut(count) {
                *slot = (before, current, after);
            }
            count += 1;
            by_microframe[(after & 7) as usize] += 1;
        } else if current != before {
            forward += 1;
        }
        before = current;
        current = after;
    }
    for &(before, current, after) in jumps.iter().take(count) {
        info!("jump: {before:#06x} then {current:#06x} then {after:#06x}");
    }
    info!(
        "{reads} reads in {SECONDS} s, {forward} steps forward, {count} reads ahead of the next; by microframe of the next read: {by_microframe:?}"
    );
}
