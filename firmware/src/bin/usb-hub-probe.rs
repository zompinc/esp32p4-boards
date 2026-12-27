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
use esp32p4_boards_firmware::{Streams, banner, each_device, host, init, keyboard, walk::walk};
use log::{error, info};
use usb_host_driver::{
    host::{Host, Target},
    uac::Earphones,
    usb::DeviceDescriptor,
};

esp_bootloader_esp_idf::esp_app_desc!();

/// A headset's two small endpoints take 8 pages each.
static POOL: [usb_host::Page; 16] = [const { usb_host::Page::new() }; 16];

const RATE: u32 = 48_000;

#[main]
fn main() -> ! {
    let peripherals = init();
    esp_log::init_uart!(peripherals);
    banner("usb-hub-probe");
    let mut host = host(peripherals.USB_HS, &POOL);
    each_device(&mut host, "a device", |host, target| {
        let mut earphones = None;
        let given = walk(host, target, |host, target, address, device| {
            leaf(host, target, address, device, &mut earphones)
        });
        info!("walk done; {given} addresses given");
        if let Some(earphones) = earphones {
            stream(host, earphones);
        }
        info!("done; replug to run again");
    })
}

/// A device that is not a hub: in buffer DMA mode, which has no
/// isochronous endpoints, its configuration read whole and its keys if it
/// is a keyboard; else the first headset kept for [`stream`], and any other
/// device given its address. Whether it answered.
fn leaf<H: Host>(
    host: &mut H,
    mut target: Target,
    address: u8,
    device: &DeviceDescriptor,
    earphones: &mut Option<Earphones>,
) -> bool {
    if cfg!(feature = "buffer-dma") {
        keyboard::run(host, target, address);
    } else if earphones.is_none() {
        match Earphones::enumerate(host, target, address) {
            Ok(found) => {
                info!("route {:#x}: a headset, at address {address}", target.route);
                *earphones = Some(found);
            }
            Err(error) => info!("route {:#x}: not a headset ({error:?})", target.route),
        }
    } else if let Err(error) = host.assign(&mut target, address, u16::from(device.max_packet)) {
        error!("route {:#x}: address: {error:?}", target.route);
    }
    true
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
