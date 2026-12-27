//! Plays a tone through a full-speed USB Audio sound card behind a
//! high-speed hub, 30 s at 48 kHz and then 30 s at 44.1 kHz, with
//! usb-drivers' DWC2 driver in buffer DMA mode: its isochronous OUT packets
//! go through the hub's translator as split transactions. Only the card's
//! playback is opened, since buffer DMA mode has no isochronous IN yet.
//! A boot keyboard behind the hub is read the whole time. Each second the
//! console shows the packets written, the packets the driver missed, and
//! how long the loop went between services of the controller: a packet's
//! start-splits need one every microframe (125 us).

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};
use esp32p4_boards::usb_host;
use esp32p4_boards_firmware::keyboard::{self, Keyboard, Keys};
use esp32p4_boards_firmware::{banner, each_device, host_in, init, tone::fill, walk::walk};
use log::{error, info};
use usb_host_driver::{
    dwc2::Mode,
    host::{self, Data, Host, Target},
    uac::{Earphones, set_endpoint_rate, set_interface, set_mute, set_sample_rate},
    usb::{Configuration, Setup},
};

esp_bootloader_esp_idf::esp_app_desc!();

/// The rates played, one after the other.
const RATES: [u32; 2] = [48_000, 44_100];
const SECONDS: usize = 30;
/// A full-speed endpoint's packets each second.
const PACKETS_A_SECOND: u64 = 1000;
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
        let mut keyboard = None;
        let given = walk(host, target, |host, target, address, _| {
            leaf(host, target, address, &mut card, &mut keyboard)
        });
        info!("walk done; {given} addresses given");
        let mut keys = keyboard.as_ref().map(|k: &Keyboard| Keys::new(k.pipe));
        if keys.is_some() {
            info!("type on the keyboard while the tone plays");
        }
        match card {
            Some(card) => {
                for rate in RATES {
                    play(host, &card, rate, keys.as_mut());
                }
                card.release(host);
            }
            None => error!("no sound card found"),
        }
        if let (Some(keyboard), Some(keys)) = (keyboard, keys) {
            keyboard.close(host);
            keys.report();
        }
        info!("done; replug to run again");
    })
}

/// A device that is not a hub: the first boot keyboard opened, the first
/// sound card kept, anything else given its address. Whether it answered.
fn leaf(
    host: &mut usb_host::Host<'static>,
    mut target: Target,
    address: u8,
    card: &mut Option<Earphones>,
    keyboard: &mut Option<Keyboard>,
) -> bool {
    let mut config = [0_u8; 512];
    let is_keyboard = peek(host, &target, &mut config).is_some_and(|parsed| {
        parsed
            .interfaces()
            .iter()
            .any(|i| i.class == 3 && i.subclass == 1 && i.protocol == 1)
    });
    if is_keyboard && keyboard.is_none() {
        *keyboard = keyboard::open(host, target, address);
        return true;
    }
    if !is_keyboard && card.is_none() {
        return match Earphones::enumerate(host, target, address) {
            Ok(found) => {
                info!(
                    "route {:#x}: a sound card, at address {address}",
                    target.route
                );
                *card = Some(found);
                true
            }
            // Its configuration was read, so it has its address.
            Err(usb_host_driver::uac::Error::NotEarphones) => true,
            Err(error) => {
                error!("route {:#x}: {error:?}", target.route);
                false
            }
        };
    }
    let max_packet = target.max_packet;
    host.assign(&mut target, address, max_packet).is_ok()
}

/// The configuration of the device at `target`, still at address 0, which
/// a device answers in its default state too.
fn peek(
    host: &mut usb_host::Host<'static>,
    target: &Target,
    config: &mut [u8],
) -> Option<Configuration> {
    let header = config.get_mut(..9)?;
    host.control(target, &Setup::get_descriptor(2, 0, 0, 9), Data::In(header))
        .ok()?;
    let total = usize::from(u16::from_le_bytes([config[2], config[3]])).min(config.len());
    let whole = config.get_mut(..total)?;
    let got = host
        .control(
            target,
            &Setup::get_descriptor(2, 0, 0, u16::try_from(total).ok()?),
            Data::In(whole),
        )
        .ok()?;
    Configuration::parse(config.get(..got)?)
}

/// Set the card's playback up at `rate` as `Earphones::open` would,
/// without its microphone, play the tone for [`SECONDS`], then stop it,
/// with `keys` taking what a keyboard sends meanwhile.
fn play(host: &mut usb_host::Host<'static>, card: &Earphones, rate: u32, keys: Option<&mut Keys>) {
    let out = card.earpiece;
    let target = *card.target();
    info!(
        "playback: interface {} alt {}, endpoint {:#04x}, {} bytes, {} ch x {} bits",
        out.interface, out.alternate, out.endpoint, out.max_packet, out.channels, out.bits
    );
    let hz = rate.to_le_bytes();
    let set = if out.rate_on_endpoint() {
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
    match set {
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
    info!("{rate} Hz: playing {SECONDS} s");
    let seconds = stream(host, iso, rate, &out, keys);

    let _ = host.control(
        &target,
        &set_interface(out.interface, 0).setup(0),
        Data::None,
    );
    host.close_iso(iso);
    info!("{rate} Hz:");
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

/// Keep `iso`'s queue topped up with the tone at `rate` for [`SECONDS`],
/// servicing the controller on every pass: what each second brought.
fn stream(
    host: &mut usb_host::Host<'static>,
    iso: usize,
    rate: u32,
    out: &usb_host_driver::uac::Stream,
    mut keys: Option<&mut Keys>,
) -> [Second; SECONDS] {
    let mut seconds = [Second::default(); SECONDS];
    let mut packet = [0_u8; PACKET_BYTES];
    let mut phase = 0;
    // Packets written, for each packet's share of frames: at 44.1 kHz,
    // 44 or 45.
    let mut sent = 0_u64;
    let mut this = Second::default();
    let mut missed_before = host.iso_missed(iso);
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
        let serviced = host.service(|report| {
            if let Some(keys) = keys.as_deref_mut() {
                keys.take(&report);
            }
        });
        if let Err(error) = serviced {
            error!("service: {error:?}");
            break;
        }
        if let Some(keys) = keys.as_deref_mut() {
            keys.check(host);
        }
        // One packet a pass, so the next service is never far off.
        let frames = (sent + 1) * u64::from(rate) / PACKETS_A_SECOND
            - sent * u64::from(rate) / PACKETS_A_SECOND;
        let bytes = usize::try_from(frames).unwrap_or(0) * out.frame_bytes();
        if host.iso_room(iso) > 0
            && let Some(bytes) = packet.get_mut(..bytes)
        {
            phase = fill(bytes, out.channels, out.subslot, phase);
            if host.iso_write(iso, bytes) {
                this.written += 1;
                sent += 1;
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
