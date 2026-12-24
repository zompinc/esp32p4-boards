//! Brings up the high-speed OTG controller as a host with usb-drivers'
//! `usb_host::dwc2`, prints the registers its bring-up set, then waits for a
//! device on the port, resets it and reads its device and configuration
//! descriptors. Unplugging and plugging again repeats the reading.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};
use esp32p4_boards::usb_host;
use log::{error, info, warn};
use usb_host_driver::{
    dwc2::Controller,
    host::{Data, Host, Place, RootReset, read_configuration},
    usb::{DEVICE, Setup},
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

/// The registers #31's bring-up check reads, by offset.
const BRING_UP: [(&str, u32); 5] = [
    ("GINTSTS", 0x014),
    ("HCFG", 0x400),
    ("GRXFSIZ", 0x024),
    ("GNPTXFSIZ", 0x028),
    ("HPTXFSIZ", 0x100),
];

/// The isochronous pool: enough for one endpoint of 1024 bytes a
/// microframe, in internal RAM.
static POOL: [usb_host::Page; 64] = [const { usb_host::Page::new() }; 64];

/// The address the probe gives the device.
const ADDRESS: u8 = 1;

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    info!(
        "usb-host-probe {} on {}",
        env!("FIRMWARE_VERSION"),
        BOARD.name
    );

    let Some(parts) = usb_host::parts(peripherals.USB_HS, &POOL) else {
        panic!("the controller's parts were taken twice");
    };
    let mut host = match Controller::start(parts) {
        Ok(host) => host,
        Err((error, _)) => panic!("bring-up failed: {error:?}"),
    };
    for (name, offset) in BRING_UP {
        info!("{name} = {:#010x?}", usb_host::register(offset));
    }

    let mut last = Instant::now();
    loop {
        let port = host.root_port();
        if port.changed {
            host.clear_root_changes();
            info!(
                "port: connected {} enabled {}",
                port.connected, port.enabled
            );
            if port.connected {
                probe(&mut host);
            }
        }
        if last.elapsed().as_secs() >= 10 {
            last = Instant::now();
            info!("waiting; port connected {}", port.connected);
        }
    }
}

/// Reset the device on the port and read its descriptors.
fn probe<H: Host>(host: &mut H) {
    let speed = match host.reset_root_port(0) {
        RootReset::Ready(speed) => speed,
        other => {
            warn!("reset: {other:?}");
            return;
        }
    };
    info!("reset: {speed:?}");
    let place = Place {
        root_port: 0,
        route: 0,
        speed,
        translator: None,
    };
    let mut target = match host.open(&place) {
        Ok(target) => target,
        Err(error) => {
            error!("open: {error:?}");
            return;
        }
    };
    let mut config = [0; 1024];
    match read_configuration(host, &mut target, ADDRESS, &mut config) {
        Ok(bytes) => info!(
            "configuration: {} bytes, {:02x?}",
            bytes.len(),
            &bytes[..bytes.len().min(9)]
        ),
        Err(error) => {
            error!("configuration: {error:?}");
            return;
        }
    }
    let mut device = [0; 18];
    match host.control(
        &target,
        &Setup::get_descriptor(DEVICE, 0, 0, 18),
        Data::In(&mut device),
    ) {
        Ok(18) => info!(
            "device {:04x}:{:04x}, USB {:x}.{:02x}, class {:#04x}",
            u16::from_le_bytes([device[8], device[9]]),
            u16::from_le_bytes([device[10], device[11]]),
            device[3],
            device[2],
            device[4],
        ),
        Ok(got) => warn!("device descriptor: {got} bytes"),
        Err(error) => error!("device descriptor: {error:?}"),
    }
}
