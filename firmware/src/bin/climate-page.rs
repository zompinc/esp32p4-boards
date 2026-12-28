//! Serves the temperature and humidity an `SHT3x` sensor on the
//! ESP32-P4-NANO reads, as a page for a phone or PC on the same network:
//! `http://<address>/`. The page follows the readings, and says so when they
//! stop. `/reading` has the last one as JSON. The sensor is wired as
//! `docs/bench.md` says; of two, the page shows the one at `0x44`.
//!
//! Anyone on the network can read it, and nothing can be changed through it.
//! A watchdog restarts the board when the program stops, as after a panic:
//! `network` says how a host can cause one. It warns nobody by itself.

#![no_std]
#![no_main]

use core::{cell::Cell, fmt::Write};

use embassy_executor::Spawner;
use embassy_net::{Stack, tcp::TcpSocket};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_time::{Duration, Instant, Ticker};
use esp_backtrace as _;
use esp_hal::{
    rtc_cntl::{Rtc, RwdtStage},
    timer::timg::TimerGroup,
};
use esp32p4_boards_firmware::{
    banner,
    climate::{ADDRESSES, Bus, Reading},
    ethernet_pins, http, init, network,
};
use log::{info, warn};

esp_bootloader_esp_idf::esp_app_desc!();

const PORT: u16 = 80;
const PAGE: &str = include_str!("climate-page.html");
/// How often the sensor is read.
const EVERY: Duration = Duration::from_secs(2);
/// Readings between two log lines.
const LOG_EVERY: u32 = 30;
/// How long the program may stop before the chip restarts.
const WATCHDOG: esp_hal::time::Duration = esp_hal::time::Duration::from_secs(10);

/// The last reading, and when it was taken.
static LAST: Mutex<CriticalSectionRawMutex, Cell<Option<(Instant, Reading)>>> =
    Mutex::new(Cell::new(None));

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let peripherals = init();
    esp_log::init_uart!(peripherals);
    banner("climate-page");
    let mut rtc = Rtc::new(peripherals.RTC_TIMER);
    rtc.rwdt.set_timeout(RwdtStage::Stage0, WATCHDOG);
    rtc.rwdt.enable();
    esp_rtos::start(TimerGroup::new(peripherals.TIMG0).timer0);

    let mut bus = Bus::start(peripherals.I2C0, peripherals.GPIO7, peripherals.GPIO8);
    let stack = network::start(spawner, peripherals.ETH, ethernet_pins!(peripherals));
    for _ in 0..network::SOCKETS_FREE {
        match serve(stack) {
            Ok(task) => spawner.spawn(task),
            Err(error) => panic!("a task did not start: {error:?}"),
        }
    }
    info!("once there is an address: http://<address>/");

    let mut ticker = Ticker::every(EVERY);
    let mut answered = None;
    for count in (0..LOG_EVERY).cycle() {
        rtc.rwdt.feed();
        let reading = read(&mut bus);
        if let Some(reading) = reading {
            LAST.lock(|last| last.set(Some((Instant::now(), reading))));
        }
        if count == 0 || answered != Some(reading.is_some()) {
            match reading {
                Some(reading) => info!("{:.2} C, {:.1} %RH", reading.celsius, reading.humidity),
                None => warn!("no sensor answers"),
            }
        }
        answered = Some(reading.is_some());
        ticker.next().await;
    }
}

/// The first sensor's reading.
fn read(bus: &mut Bus<'_>) -> Option<Reading> {
    ADDRESSES
        .into_iter()
        .find_map(|address| match bus.read(address) {
            Ok(reading) => reading,
            Err(error) => {
                warn!("{address:#x}: {error:?}");
                None
            }
        })
}

/// Serve one client after another. A browser opens several connections at
/// once, so several of these run.
#[embassy_executor::task(pool_size = network::SOCKETS_FREE)]
async fn serve(stack: Stack<'static>) {
    let (mut rx, mut tx) = ([0; 1024], [0; 2048]);
    loop {
        let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
        let mut line = [0; http::LINE_BYTES];
        match http::request(&mut socket, PORT, &mut line).await {
            Some("/") => {
                http::answer(
                    &mut socket,
                    "200 OK",
                    "text/html; charset=utf-8",
                    PAGE.as_bytes(),
                )
                .await;
            }
            Some("/reading") => {
                let body = json();
                http::answer(&mut socket, "200 OK", "application/json", body.as_bytes()).await;
            }
            Some(_) => http::not_found(&mut socket).await,
            None => {}
        }
        http::finish(&mut socket).await;
    }
}

/// The last reading and its age, with the program's version.
fn json() -> heapless::String<160> {
    let mut text = heapless::String::new();
    let version = env!("FIRMWARE_VERSION");
    let written = match LAST.lock(Cell::get) {
        Some((taken, reading)) => write!(
            text,
            r#"{{"celsius":{:.2},"humidity":{:.1},"age_ms":{},"version":"{version}"}}"#,
            reading.celsius,
            reading.humidity,
            taken.elapsed().as_millis()
        ),
        None => write!(text, r#"{{"celsius":null,"version":"{version}"}}"#),
    };
    // It fits, unless the version is absurd.
    if written.is_err() {
        text.clear();
    }
    text
}
