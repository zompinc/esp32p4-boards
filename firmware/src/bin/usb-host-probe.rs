//! Brings up the high-speed OTG controller as a host with usb-drivers'
//! `usb_host::dwc2`, prints the registers its bring-up set, then waits for a
//! device on the port, resets it and reads its device and configuration
//! descriptors. Unplugging and plugging again repeats the reading.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};
use esp32p4_boards::usb_host;
use esp32p4_boards::usb_host::PortEvent;
use log::{error, info, warn};
use usb_host_driver::{
    host::{Data, Host, Target, read_configuration},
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
    // esp-hal starts the ESP32-P4 at 100 MHz; USB streams need all 400.
    let peripherals =
        esp_hal::init(esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()));
    esp_log::init_uart!(peripherals);
    info!(
        "usb-host-probe {} on {}",
        env!("FIRMWARE_VERSION"),
        BOARD.name
    );

    let mut host = match usb_host::start(peripherals.USB_HS, &POOL) {
        Ok(host) => host,
        Err(error) => panic!("bring-up failed: {error:?}"),
    };
    for (name, offset) in BRING_UP {
        match usb_host::register(offset) {
            Some(value) => info!("{name} = {value:#010x}"),
            None => warn!("{name}: no register at {offset:#x}"),
        }
    }

    let mut last = Instant::now();
    loop {
        match usb_host::poll_port(&mut host) {
            PortEvent::Quiet => {}
            PortEvent::Device(target) => probe(&mut host, target),
            other => warn!("port: {other:?}"),
        }
        if last.elapsed().as_secs() >= 10 {
            last = Instant::now();
            info!("waiting");
        }
    }
}

/// Address the device at `target` and read its descriptors.
fn probe<H: Host>(host: &mut H, mut target: Target) {
    info!("device at {:?} speed", target.speed);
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
