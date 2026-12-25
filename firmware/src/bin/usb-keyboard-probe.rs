//! Reads a boot-protocol USB keyboard on the high-speed port through an
//! interrupt pipe with usb-drivers' DWC2 driver for 60 s, then logs every
//! key press and release in order, the text they typed, and any key pressed
//! twice without a release between or released without a press.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};
use esp32p4_boards::usb_host::{self, PortEvent};
use log::{error, info, warn};
use usb_host_driver::{
    host::{Data, Endpoint, Host, Target, read_configuration, set_configuration},
    usb::{Configuration, Setup},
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

/// No isochronous endpoints: no pool.
static POOL: [usb_host::Page; 0] = [];

/// The address the program gives the keyboard.
const ADDRESS: u8 = 1;
const SECONDS: u64 = 60;
/// The most key events kept.
const EVENTS: usize = 1024;

#[main]
fn main() -> ! {
    let peripherals =
        esp_hal::init(esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()));
    esp_log::init_uart!(peripherals);
    info!(
        "usb-keyboard-probe {} on {}",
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
            PortEvent::Device(target) => run(&mut host, target),
            other => warn!("port: {other:?}"),
        }
        if last.elapsed().as_secs() >= 10 {
            last = Instant::now();
            info!("waiting for a keyboard");
        }
    }
}

/// One key going down or up, and when.
#[derive(Clone, Copy, Default)]
struct Event {
    millis: u32,
    usage: u8,
    down: bool,
}

fn run<H: Host>(host: &mut H, mut target: Target) {
    let mut config = [0_u8; 256];
    let mut start = [0_u8; 8];
    let first = host.control(
        &target,
        &Setup::get_descriptor(1, 0, 0, 8),
        Data::In(&mut start),
    );
    info!(
        "device at {:?} speed; first 8 bytes of its descriptor: {first:?} {start:02x?}",
        target.speed
    );
    let bytes = match read_configuration(host, &mut target, ADDRESS, &mut config) {
        Ok(bytes) => bytes,
        Err(error) => {
            error!("configuration: {error:?}");
            host.release(&target);
            return;
        }
    };
    let Some(parsed) = Configuration::parse(bytes) else {
        error!("configuration: unparsable");
        return;
    };
    let Some(keyboard) = parsed
        .interfaces()
        .iter()
        .find(|i| i.class == 3 && i.subclass == 1 && i.protocol == 1)
        .copied()
    else {
        error!("no boot keyboard interface");
        return;
    };
    let Some((endpoint, max_packet)) = keyboard.interrupt_in else {
        error!("keyboard interface has no interrupt IN endpoint");
        return;
    };
    let setup = set_configuration(host, &target, bytes)
        .and_then(|()| {
            host.control(
                &target,
                &Setup::set_boot_protocol(keyboard.number),
                Data::None,
            )
        })
        .and_then(|_| {
            host.control(
                &target,
                &Setup::set_idle_forever(keyboard.number),
                Data::None,
            )
        });
    if let Err(error) = setup {
        error!("set up: {error:?}");
        return;
    }
    let pipe = match host.open_pipe(
        &target,
        &Endpoint {
            number: endpoint & 0x0f,
            max_packet,
            interval: keyboard.interval,
        },
    ) {
        Ok(pipe) => pipe,
        Err(error) => {
            error!("open_pipe: {error:?}");
            return;
        }
    };
    info!(
        "keyboard on interface {}, endpoint {endpoint:#04x}, {max_packet} bytes every {}: type now, {SECONDS} s",
        keyboard.number, keyboard.interval
    );

    record(host, pipe);
    host.close_pipe(pipe);
    host.release(&target);
}

/// Collect the key events from `pipe` for [`SECONDS`], then report them.
fn record<H: Host>(host: &mut H, pipe: usize) {
    let mut events = [Event::default(); EVENTS];
    let mut count = 0;
    let mut reports = 0_u32;
    let mut held = [0_u8; 6];
    let mut stopped = None;
    let begun = Instant::now();
    while begun.elapsed().as_secs() < SECONDS {
        let millis = u32::try_from(begun.elapsed().as_millis()).unwrap_or(u32::MAX);
        let serviced = host.service(|packet| {
            if packet.pipe != pipe {
                return;
            }
            reports += 1;
            let report = packet.bytes.get(..packet.len).unwrap_or_default();
            let now: [u8; 6] = core::array::from_fn(|i| report.get(2 + i).copied().unwrap_or(0));
            let mut note = |usage: u8, down: bool| {
                if let Some(slot) = events.get_mut(count) {
                    *slot = Event {
                        millis,
                        usage,
                        down,
                    };
                    count += 1;
                }
            };
            for &usage in held.iter().filter(|&&u| u > 3 && !now.contains(&u)) {
                note(usage, false);
            }
            for &usage in now.iter().filter(|&&u| u > 3 && !held.contains(&u)) {
                note(usage, true);
            }
            held = now;
        });
        if let Err(error) = serviced {
            error!("service: {error:?}");
            break;
        }
        if stopped.is_none() && host.pipe_stopped(pipe) {
            stopped = Some(millis);
        }
    }
    report(&events[..count], reports, stopped);
}

/// Log the events, the text and what is out of order.
fn report(events: &[Event], reports: u32, stopped: Option<u32>) {
    let mut down = [false; 256];
    let (mut presses, mut releases, mut doubled, mut orphan) = (0, 0, 0, 0);
    let mut text = [0_u8; 256];
    let mut len = 0;
    for event in events {
        let key = usize::from(event.usage);
        if event.down {
            presses += 1;
            if down[key] {
                doubled += 1;
            }
            if let (Some(slot), Some(c)) = (text.get_mut(len), letter(event.usage)) {
                *slot = c;
                len += 1;
            }
        } else {
            releases += 1;
            if !down[key] {
                orphan += 1;
            }
        }
        down[key] = event.down;
        info!(
            "{:6} ms {} {:#04x} {}",
            event.millis,
            if event.down { "down" } else { "up  " },
            event.usage,
            letter(event.usage).map_or('?', char::from)
        );
    }
    let still = down.iter().filter(|&&d| d).count();
    info!(
        "typed: {}",
        core::str::from_utf8(&text[..len]).unwrap_or("?")
    );
    info!(
        "{reports} reports; {presses} presses, {releases} releases; pressed twice {doubled}, released unpressed {orphan}, still down {still}; pipe stopped {stopped:?}"
    );
}

/// The character a boot-keyboard usage types, unshifted.
fn letter(usage: u8) -> Option<u8> {
    match usage {
        0x04..=0x1d => Some(b'a' + usage - 0x04),
        0x1e..=0x26 => Some(b'1' + usage - 0x1e),
        0x27 => Some(b'0'),
        0x28 => Some(b'|'),
        0x2c => Some(b' '),
        0x2d => Some(b'-'),
        0x36 => Some(b','),
        0x37 => Some(b'.'),
        _ => None,
    }
}
