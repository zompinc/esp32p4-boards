//! Plays a 1 kHz tone for 30 s through a full-speed USB Audio sound card
//! behind a high-speed hub, with usb-drivers' DWC2 driver in buffer DMA
//! mode: its isochronous OUT packets go through the hub's translator as
//! split transactions. Only the card's playback is opened, since buffer DMA
//! mode has no isochronous IN yet. Each second the console shows the
//! packets written, the packets the driver missed, and how long the loop
//! went between services of the controller: each packet's start-splits
//! need one every microframe (125 us).

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};
use esp32p4_boards::usb_host;
use esp32p4_boards_firmware::{banner, each_device, host_in, init, tone::fill, walk::walk};
use log::{error, info};
use usb_host_driver::{
    dwc2::Mode,
    host::{self, Data},
    uac::{Earphones, set_endpoint_rate, set_interface, set_mute, set_sample_rate},
};

esp_bootloader_esp_idf::esp_app_desc!();

const RATE: u32 = 48_000;
const SECONDS: usize = 30;
/// The most bytes one packet carries.
const PACKET_BYTES: usize = 1024;
/// A gap between services longer than this is counted: two microframes.
const LATE_US: u64 = 250;

/// The card's playback endpoint takes up to 8 pages.
static POOL: [usb_host::Page; 8] = [const { usb_host::Page::new() }; 8];

/// What one second brought, logged once the tone stops: a console line
/// takes about 15 ms with interrupts off.
#[derive(Clone, Copy, Default)]
struct Second {
    written: u32,
    missed: u32,
    queued: usize,
    passes: u32,
    longest_gap_us: u64,
    late: u32,
}

#[main]
fn main() -> ! {
    let peripherals = init();
    esp_log::init_uart!(peripherals);
    banner("usb-card-probe");
    let mut host = host_in(peripherals.USB_HS, &POOL, Mode::Buffer);
    each_device(&mut host, "a hub with a sound card", |host, target| {
        let mut card = None;
        let given = walk(host, target, |host, target, address, _| {
            if card.is_some() {
                return true;
            }
            match Earphones::enumerate(host, target, address) {
                Ok(found) => {
                    info!(
                        "route {:#x}: a sound card, at address {address}",
                        target.route
                    );
                    card = Some(found);
                    true
                }
                // Its configuration was read, so it has its address.
                Err(usb_host_driver::uac::Error::NotEarphones) => true,
                Err(error) => {
                    error!("route {:#x}: {error:?}", target.route);
                    false
                }
            }
        });
        info!("walk done; {given} addresses given");
        match card {
            Some(card) => play(host, card),
            None => error!("no sound card found"),
        }
        info!("done; replug to run again");
    })
}

/// Set the card's playback up as `Earphones::open` would, without its
/// microphone, play the tone for [`SECONDS`], then release the card.
fn play(host: &mut usb_host::Host<'static>, card: Earphones) {
    let out = card.earpiece;
    let target = *card.target();
    info!(
        "playback: interface {} alt {}, endpoint {:#04x}, {} bytes, {} ch x {} bits",
        out.interface, out.alternate, out.endpoint, out.max_packet, out.channels, out.bits
    );
    let hz = RATE.to_le_bytes();
    let rate = if out.rate_on_endpoint() {
        host.control(
            &target,
            &set_endpoint_rate(out.endpoint).setup(3),
            Data::Out(&hz[..3]),
        )
    } else {
        host.control(
            &target,
            &set_sample_rate(card.control, out.clock).setup(4),
            Data::Out(&hz),
        )
    };
    match rate {
        Ok(_) | Err(host::Error::Stall) => {}
        Err(error) => error!("rate: {error:?}"),
    }
    if let Some(unit) = out.feature_unit
        && let Err(error) = host.control(
            &target,
            &set_mute(card.control, unit).setup(1),
            Data::Out(&[0]),
        )
    {
        error!("unmute: {error:?}");
    }
    let iso = match host.open_iso(&target, &out.endpoint(), false) {
        Ok(iso) => iso,
        Err(error) => {
            error!("open_iso: {error:?}");
            card.release(host);
            return;
        }
    };
    if let Err(error) = host.control(
        &target,
        &set_interface(out.interface, out.alternate).setup(0),
        Data::None,
    ) {
        error!("set_interface: {error:?}");
    }
    let frames = card.frames_each_interval(RATE).1 as usize;
    let bytes = frames * out.frame_bytes();
    info!("{frames} frames, {bytes} bytes a packet; playing {SECONDS} s");

    let seconds = stream(host, iso, bytes, out.channels, out.subslot);

    let _ = host.control(
        &target,
        &set_interface(out.interface, 0).setup(0),
        Data::None,
    );
    host.close_iso(iso);
    card.release(host);
    for (index, second) in seconds.iter().enumerate() {
        info!(
            "{:2} s: {} packets, {} queued, missed {}; {} passes, longest gap {} us, {} gaps over {LATE_US} us",
            index + 1,
            second.written,
            second.queued,
            second.missed,
            second.passes,
            second.longest_gap_us,
            second.late
        );
    }
}

/// Keep `iso`'s queue topped up with the tone for [`SECONDS`], servicing
/// the controller on every pass: what each second brought.
fn stream(
    host: &mut usb_host::Host<'static>,
    iso: usize,
    bytes: usize,
    channels: u8,
    subslot: u8,
) -> [Second; SECONDS] {
    let mut seconds = [Second::default(); SECONDS];
    let mut packet = [0_u8; PACKET_BYTES];
    let mut phase = 0;
    let mut this = Second::default();
    let mut missed_before = 0;
    let begun = Instant::now();
    let mut last = Instant::now();
    let mut second = 0;
    while second < SECONDS {
        let now = Instant::now();
        let gap = (now - last).as_micros();
        last = now;
        this.passes += 1;
        this.longest_gap_us = this.longest_gap_us.max(gap);
        if gap > LATE_US {
            this.late += 1;
        }
        if let Err(error) = host.service(|_| {}) {
            error!("service: {error:?}");
            break;
        }
        // One packet a pass, so the next service is never far off.
        if host.iso_room(iso) > 0
            && let Some(out) = packet.get_mut(..bytes)
        {
            phase = fill(out, channels, subslot, phase);
            if host.iso_write(iso, out) {
                this.written += 1;
            }
        }
        if begun.elapsed().as_secs() > second as u64 {
            let missed = host.iso_missed(iso);
            this.missed = missed.wrapping_sub(missed_before);
            missed_before = missed;
            this.queued = host.iso_queued(iso);
            if let Some(slot) = seconds.get_mut(second) {
                *slot = this;
            }
            this = Second::default();
            second += 1;
        }
    }
    seconds
}
