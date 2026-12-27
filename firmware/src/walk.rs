//! A walk down a tree of USB hubs on the high-speed port: each hub's ports
//! powered and reset, and each device given an address and logged, with
//! the devices that are not hubs handed to the caller.

use esp_hal::time::Instant;
use log::{error, info, warn};
use usb_host_driver::{
    host::{Data, Host, Place, Target, read_configuration, set_configuration},
    hub::{
        C_PORT_CONNECTION, C_PORT_RESET, HubDescriptor, PORT_POWER, PORT_RESET, PortStatus,
        STATUS_RESET, clear_port_feature, get_hub_descriptor, get_port_status, set_port_feature,
    },
    usb::{DeviceDescriptor, Setup, Speed},
};

/// The hub port feature that enables a port; clearing it disables the port.
const PORT_ENABLE: u16 = 1;
/// Hubs below the root port, as a route string holds them.
const MOST_TIERS: u32 = 5;

/// Walk the tree from the device at `target`, at address 0, the first
/// address given being 1. Each device that is not a hub goes to `leaf`
/// with the address it is to take and its device descriptor; `leaf`
/// tells whether it answered: one that did not has its port disabled, so
/// it can't answer at address 0 for the next. The addresses given.
pub fn walk<H, F>(host: &mut H, target: Target, leaf: F) -> u8
where
    H: Host,
    F: FnMut(&mut H, Target, u8, &DeviceDescriptor) -> bool,
{
    let mut walk = Walk {
        next_address: 1,
        leaf,
    };
    walk.device(host, target, 0);
    walk.next_address - 1
}

/// What the walk has handed out, and where devices go.
struct Walk<F> {
    next_address: u8,
    leaf: F,
}

impl<F> Walk<F> {
    /// The device `open` gave at `target`, still at address 0, `tier` hubs
    /// below the root port.
    /// Whether it answered: one that did not is left at address 0, and its
    /// port must be disabled before the next is reset.
    fn device<H>(&mut self, host: &mut H, mut target: Target, tier: u32) -> bool
    where
        H: Host,
        F: FnMut(&mut H, Target, u8, &DeviceDescriptor) -> bool,
    {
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
            true
        } else {
            (self.leaf)(host, target, address, &device)
        }
    }

    /// Configure the hub at `target`, then reset and walk each port that has
    /// a device.
    fn hub<H>(&mut self, host: &mut H, mut target: Target, address: u8, tier: u32)
    where
        H: Host,
        F: FnMut(&mut H, Target, u8, &DeviceDescriptor) -> bool,
    {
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
