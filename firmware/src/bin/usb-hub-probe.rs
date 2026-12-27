//! Walks a tree of USB hubs on the high-speed port with usb-drivers' DWC2
//! driver: powers and resets each hub's ports, gives each device an address
//! and logs what it is. A full- or low-speed device behind a high-speed hub
//! needs split transactions, which only buffer DMA mode does (the
//! `buffer-dma` feature); in descriptor DMA mode its `open` is logged as
//! refused. In descriptor DMA mode a USB Audio headset found on the way
//! then streams for 10 s, to show the bus still works. In buffer DMA mode,
//! which has no isochronous endpoints, each device's configuration is read
//! whole instead, and a boot keyboard's keys are logged for 60 s.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};
use esp32p4_boards::usb_host;
use esp32p4_boards_firmware::{Streams, banner, each_device, host, init, keyboard};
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

esp_bootloader_esp_idf::esp_app_desc!();

/// A headset's two small endpoints take 8 pages each.
static POOL: [usb_host::Page; 16] = [const { usb_host::Page::new() }; 16];

/// The hub port feature that enables a port; clearing it disables the port.
const PORT_ENABLE: u16 = 1;
/// Hubs below the root port, as a route string holds them.
const MOST_TIERS: u32 = 5;
const RATE: u32 = 48_000;

#[main]
fn main() -> ! {
    let peripherals = init();
    esp_log::init_uart!(peripherals);
    banner("usb-hub-probe");
    let mut host = host(peripherals.USB_HS, &POOL);
    each_device(&mut host, "a device", |host, target| {
        let mut walk = Walk {
            next_address: 1,
            earphones: None,
        };
        walk.device(host, target, 0);
        info!("walk done; {} addresses given", walk.next_address - 1);
        if let Some(earphones) = walk.earphones {
            stream(host, earphones);
        }
        info!("done; replug to run again");
    })
}

/// What the walk has handed out and found.
struct Walk {
    next_address: u8,
    earphones: Option<Earphones>,
}

impl Walk {
    /// The device `open` gave at `target`, still at address 0, `tier` hubs
    /// below the root port.
    /// Whether it answered: one that did not is left at address 0, and its
    /// port must be disabled before the next is reset.
    fn device<H: Host>(&mut self, host: &mut H, mut target: Target, tier: u32) -> bool {
        // The first 8 bytes give the control endpoint's packet size: asking
        // for all 18 in packets smaller than the device's would babble.
        let mut bytes = [0_u8; 18];
        let head = host.control(
            &target,
            &Setup::get_descriptor(1, 0, 0, 8),
            Data::In(&mut bytes[..8]),
        );
        match bytes[7] {
            8 | 16 | 32 | 64 if head.is_ok() => target.max_packet = u16::from(bytes[7]),
            _ => {
                error!(
                    "{}: first 8 bytes: {head:?} {:02x?}",
                    Path(&target),
                    &bytes[..8]
                );
                return false;
            }
        }
        let read = host.control(
            &target,
            &Setup::get_descriptor(1, 0, 0, 18),
            Data::In(&mut bytes),
        );
        let Some(device) = read.ok().and_then(|_| DeviceDescriptor::parse(&bytes)) else {
            error!("{}: device descriptor: {read:?}", Path(&target));
            return false;
        };
        info!(
            "{}: {:04x}:{:04x}, {:?} speed, class {:#04x}, control packets {}",
            Path(&target),
            device.vendor,
            device.product,
            target.speed,
            device.class,
            target.max_packet
        );
        let address = self.next_address;
        self.next_address += 1;
        if device.class == 9 {
            self.hub(host, target, address, tier);
        } else if cfg!(feature = "buffer-dma") {
            // No isochronous endpoints in this mode: read the device's
            // configuration, and its keys if it is a keyboard.
            keyboard::run(host, target, address);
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
        true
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
            let answered = match host.open(&place) {
                Ok(child) => self.device(host, child, tier + 1),
                Err(error) => {
                    info!(
                        "route {:#x}: {speed:?} speed device, open: {error:?}",
                        place.route
                    );
                    false
                }
            };
            if !answered {
                // Off the bus, so it can't answer at address 0 for the next.
                let _ = host.control(&target, &clear_port_feature(port, PORT_ENABLE), Data::None);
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
fn stream(host: &mut usb_host::Host<'static>, earphones: Earphones) {
    let Some((earphones, streams)) = Streams::open(host, earphones, RATE) else {
        return;
    };
    let (mut written, mut read) = (0_u32, 0_u32);
    let begun = Instant::now();
    while begun.elapsed().as_secs() < 10 {
        let (out, inn) = streams.feed(host);
        written += out;
        read += inn;
    }
    info!(
        "headset behind the hub, 10 s: earpiece {written} packets, missed {}; microphone {read} packets, missed {}",
        host.iso_missed(streams.earpiece),
        host.iso_missed(streams.microphone)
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
