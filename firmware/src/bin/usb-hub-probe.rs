//! Walks a tree of USB hubs on the high-speed port with usb-drivers' DWC2
//! driver: powers and resets each hub's ports, gives each device an address
//! and logs what it is. A full- or low-speed device behind a high-speed hub
//! needs split transactions, which the driver does not do: its `open` is
//! logged as refused. A USB Audio headset found on the way then streams for
//! 10 s, to show the bus still works.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};
use esp32p4_boards::usb_host::{self, PortEvent};
use log::{error, info, warn};
use usb_host_driver::{
    host::{Data, Host, Place, Target, read_configuration, set_configuration},
    hub::{
        C_PORT_CONNECTION, C_PORT_RESET, HubDescriptor, PORT_POWER, PORT_RESET, PortStatus,
        STATUS_RESET, clear_port_feature, get_hub_descriptor, get_port_status, set_port_feature,
    },
    uac::Earphones,
    usb::{DeviceDescriptor, Setup, Speed},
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

/// A headset's two small endpoints take 8 pages each.
static POOL: [usb_host::Page; 16] = [const { usb_host::Page::new() }; 16];

/// Hubs below the root port, as a route string holds them.
const MOST_TIERS: u32 = 5;
const RATE: u32 = 48_000;

#[main]
fn main() -> ! {
    // esp-hal starts the ESP32-P4 at 100 MHz; USB streams need all 400.
    let peripherals =
        esp_hal::init(esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()));
    esp_log::init_uart!(peripherals);
    info!(
        "usb-hub-probe {} on {}",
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
                let mut walk = Walk {
                    next_address: 1,
                    earphones: None,
                };
                walk.device(&mut host, target, 0);
                info!("walk done; {} addresses given", walk.next_address - 1);
                if let Some(earphones) = walk.earphones {
                    stream(&mut host, earphones);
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

/// What the walk has handed out and found.
struct Walk {
    next_address: u8,
    earphones: Option<Earphones>,
}

impl Walk {
    /// The device `open` gave at `target`, still at address 0, `tier` hubs
    /// below the root port.
    fn device<H: Host>(&mut self, host: &mut H, target: Target, tier: u32) {
        let mut bytes = [0_u8; 18];
        let read = host.control(
            &target,
            &Setup::get_descriptor(1, 0, 0, 18),
            Data::In(&mut bytes),
        );
        let Some(device) = read.ok().and_then(|_| DeviceDescriptor::parse(&bytes)) else {
            error!("{}: device descriptor: {read:?}", Path(&target));
            return;
        };
        info!(
            "{}: {:04x}:{:04x}, {:?} speed, class {:#04x}",
            Path(&target),
            device.vendor,
            device.product,
            target.speed,
            device.class
        );
        let address = self.next_address;
        self.next_address += 1;
        if device.class == 9 {
            self.hub(host, target, address, tier);
        } else if self.earphones.is_none() {
            match Earphones::enumerate(host, target, address) {
                Ok(earphones) => {
                    info!("{}: a headset, at address {address}", Path(&target));
                    self.earphones = Some(earphones);
                }
                Err(error) => info!("{}: not a headset ({error:?})", Path(&target)),
            }
        } else {
            let mut target = target;
            if let Err(error) = host.assign(&mut target, address, u16::from(device.max_packet)) {
                error!("{}: address: {error:?}", Path(&target));
            }
        }
    }

    /// Configure the hub at `target`, then reset and walk each port that has
    /// a device.
    fn hub<H: Host>(&mut self, host: &mut H, mut target: Target, address: u8, tier: u32) {
        let path = Path(&target).route();
        let mut config = [0_u8; 256];
        // Gives the hub `address` too.
        let configured = read_configuration(host, &mut target, address, &mut config)
            .and_then(|config| set_configuration(host, &target, config));
        let mut bytes = [0_u8; 16];
        let descriptor = configured
            .and_then(|()| host.control(&target, &get_hub_descriptor(16), Data::In(&mut bytes)));
        let Some(hub) = descriptor.ok().and_then(|_| HubDescriptor::parse(&bytes)) else {
            error!("hub {path:#x}: configure: {descriptor:?}");
            return;
        };
        if let Err(error) = host.set_hub(&target, hub.ports, hub.think_time) {
            error!("hub {path:#x}: set_hub: {error:?}");
            return;
        }
        info!("hub {path:#x} at address {address}: {} ports", hub.ports);
        for port in 1..=hub.ports {
            let _ = host.control(&target, &set_port_feature(port, PORT_POWER), Data::None);
        }
        wait_ms(hub.power_good_ms.max(100) + 100);
        for port in 1..=hub.ports {
            let Some(status) = port_status(host, &target, port) else {
                continue;
            };
            if !status.connected() {
                continue;
            }
            let Some(speed) = reset_port(host, &target, port) else {
                error!("hub {path:#x} port {port}: reset failed");
                continue;
            };
            if tier + 1 > MOST_TIERS {
                warn!("hub {path:#x} port {port}: too deep");
                continue;
            }
            let translator = if target.speed == Speed::High && speed != Speed::High {
                Some((target.handle(), port))
            } else {
                target.translator
            };
            let place = Place {
                root_port: target.root_port,
                route: path | (u32::from(port) << (4 * tier)),
                speed,
                translator,
            };
            match host.open(&place) {
                Ok(child) => self.device(host, child, tier + 1),
                Err(error) => info!(
                    "route {:#x}: {speed:?} speed device, open: {error:?}",
                    place.route
                ),
            }
        }
    }
}

/// A port's status, its change bits cleared.
fn port_status<H: Host>(host: &mut H, hub: &Target, port: u8) -> Option<PortStatus> {
    let mut bytes = [0_u8; 4];
    host.control(hub, &get_port_status(port), Data::In(&mut bytes))
        .ok()?;
    let status = PortStatus::parse(&bytes)?;
    for feature in status.changes() {
        let _ = host.control(hub, &clear_port_feature(port, feature), Data::None);
    }
    Some(status)
}

/// Reset `port` and give the speed of the device on it once it is enabled.
fn reset_port<H: Host>(host: &mut H, hub: &Target, port: u8) -> Option<Speed> {
    host.control(hub, &set_port_feature(port, PORT_RESET), Data::None)
        .ok()?;
    let begun = Instant::now();
    loop {
        wait_ms(10);
        let status = port_status(host, hub, port)?;
        if status.status & STATUS_RESET == 0 {
            // Reset recovery: 10 ms before the first request.
            wait_ms(10);
            let _ = host.control(hub, &clear_port_feature(port, C_PORT_RESET), Data::None);
            let _ = host.control(
                hub,
                &clear_port_feature(port, C_PORT_CONNECTION),
                Data::None,
            );
            return Some(status.speed());
        }
        if begun.elapsed().as_millis() > 500 {
            return None;
        }
    }
}

/// Stream the headset both ways for 10 s and log what moved.
fn stream<H: Host>(host: &mut H, mut earphones: Earphones) {
    let (microphone, earpiece) = match earphones.open(host, RATE) {
        Ok(isos) => isos,
        Err(error) => {
            error!("headset open: {error:?}");
            earphones.release(host);
            return;
        }
    };
    let out_bytes =
        earphones.earpiece.frames_per_interval(RATE) as usize * earphones.earpiece.frame_bytes();
    let mut packet = [0_u8; 1024];
    let (mut written, mut read) = (0_u32, 0_u32);
    let begun = Instant::now();
    while begun.elapsed().as_secs() < 10 {
        if let Err(error) = host.service(|_| {}) {
            error!("service: {error:?}");
            break;
        }
        for _ in 0..64 {
            let Some(bytes) = packet.get_mut(..out_bytes) else {
                break;
            };
            bytes.fill(0);
            if host.iso_room(earpiece) == 0 || !host.iso_write(earpiece, bytes) {
                break;
            }
            written += 1;
        }
        for _ in 0..64 {
            if host.iso_read(microphone, &mut packet).is_none() {
                break;
            }
            read += 1;
        }
    }
    info!(
        "headset behind the hub, 10 s: earpiece {written} packets, missed {}; microphone {read} packets, missed {}",
        host.iso_missed(earpiece),
        host.iso_missed(microphone)
    );
    earphones.release(host);
}

fn wait_ms(ms: u32) {
    let begun = Instant::now();
    while begun.elapsed().as_millis() < u64::from(ms) {}
}

/// A device's place, for the log: its route string.
struct Path<'a>(&'a Target);

impl Path<'_> {
    const fn route(&self) -> u32 {
        self.0.route
    }
}

impl core::fmt::Display for Path<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "route {:#x}", self.0.route)
    }
}
