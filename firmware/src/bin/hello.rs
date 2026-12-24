//! Prints the program's version and the board's name on the console, then the
//! uptime once a second: proof that a program builds, flashes and boots on the
//! board.

#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal::{main, time::Instant};

#[cfg(all(feature = "nano", feature = "wt99p4c5-s1"))]
compile_error!("pick one board feature, not both");
#[cfg(feature = "nano")]
use esp32p4_boards::nano::BOARD;
#[cfg(feature = "wt99p4c5-s1")]
use esp32p4_boards::wt99p4c5_s1::BOARD;
#[cfg(not(any(feature = "nano", feature = "wt99p4c5-s1")))]
compile_error!("pick a board: --features nano or --features wt99p4c5-s1");

// The application descriptor ESP-IDF's bootloader checks before it starts the
// program.
esp_bootloader_esp_idf::esp_app_desc!();

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    // UART0 on the chip's default TX pin, which every board here wires to its
    // USB-to-serial bridge.
    esp_log::init_uart!(peripherals);

    log::info!("hello {} on {}", env!("FIRMWARE_VERSION"), BOARD.name);

    let start = Instant::now();
    loop {
        let tick = Instant::now();
        while tick.elapsed().as_millis() < 1000 {}
        log::info!("up {} s", start.elapsed().as_secs());
    }
}
