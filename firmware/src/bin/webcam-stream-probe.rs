//! Reads a UVC webcam on the ESP32-P4-NANO's high-speed port and sends its
//! frames over Ethernet at the same time (`webcam`), to see whether the board
//! keeps up.
//!
//! The code in the pictures' address is new each start and the console shows
//! it, so that the camera is not open to all of the network. For a network
//! you trust: `webcam` says what is not protected, and `network` how a host
//! can stop the board.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_net::StackResources;
use esp_backtrace as _;
use esp_hal::{rng::TrngSource, timer::timg::TimerGroup};
use esp32p4_boards::{ethernet_pins, network};
use esp32p4_boards_firmware::{banner, code::Code, init, webcam};
use log::info;
use static_cell::StaticCell;

esp_bootloader_esp_idf::esp_app_desc!();

/// The DHCP client's and the pictures'.
static SOCKETS: StaticCell<StackResources<2>> = StaticCell::new();

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let peripherals = init();
    esp_log::init_uart!(peripherals);
    banner("webcam-stream-probe");
    esp_rtos::start(TimerGroup::new(peripherals.TIMG0).timer0);

    if let Err(error) = webcam::start(peripherals.USB_HS, peripherals.PSRAM, peripherals.CPU_CTRL) {
        panic!("no camera: {error:?}");
    }
    let source = TrngSource::new(peripherals.RNG, peripherals.ADC1);
    let code = Code::random();
    let stack = network::start(
        spawner,
        peripherals.ETH,
        ethernet_pins!(peripherals),
        SOCKETS.init(StackResources::new()),
    );
    drop(source);
    info!(
        "once there is an address: http://<address>:{}/{code}/480, or /1080",
        webcam::PORT
    );
    webcam::serve(stack, code).await;
}
