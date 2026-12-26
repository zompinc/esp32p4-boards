//! Prints the program's version and the board's name on the console, then the
//! uptime once a second: proof that a program builds, flashes and boots on the
//! board.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};
use esp32p4_boards_firmware::banner;

// The application descriptor ESP-IDF's bootloader checks before it starts the
// program.
esp_bootloader_esp_idf::esp_app_desc!();

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    // UART0 on the chip's default TX pin, which every board here wires to its
    // USB-to-serial bridge.
    esp_log::init_uart!(peripherals);

    banner("hello");

    let start = Instant::now();
    loop {
        let tick = Instant::now();
        while tick.elapsed().as_millis() < 1000 {}
        log::info!("up {} s", start.elapsed().as_secs());
    }
}
