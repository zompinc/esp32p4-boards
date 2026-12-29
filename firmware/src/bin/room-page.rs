//! Watches a room with the ESP32-P4-NANO: serves the temperature and humidity
//! an `SHT3x` sensor reads, as a page for a phone or PC on the same network,
//! `http://<address>/`, and a USB webcam's pictures (`webcam`) and sound
//! (`microphone`), if there is one. The page follows the readings, and says so when they stop. `/reading`
//! has the last one as JSON. The sensor is wired as `docs/bench.md` says; of
//! two, the page shows the first to answer, until the next start.
//!
//! The pictures' and the sound's address has a code, which the console shows at the start and
//! which stays the same (`code`), so that a server can be set up with it.
//! Anyone on the network can read the page, as can a web site that someone
//! there opens and that points its own name at the board. Nothing can be
//! changed over the network but the program itself, by a signed update
//! (`update::server`).
//!
//! A watchdog restarts the board when the program or the camera's side of it
//! stops, as after a panic (`network` says how a host can cause one), or when
//! the cable is in and no address comes, or when nobody has said to keep an
//! update in its first five minutes. It warns nobody by itself.

#![no_std]
#![no_main]

use core::{cell::Cell, fmt::Write};

use embassy_executor::{SpawnError, SpawnToken, Spawner};
use embassy_net::{Stack, StackResources, tcp::TcpSocket};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_time::{Duration, Instant, Ticker};
use esp_backtrace as _;
use esp_hal::{
    flash::{Config, Flash},
    peripherals::FLASH,
    rng::TrngSource,
    rtc_cntl::{Rtc, RwdtStage},
    timer::timg::TimerGroup,
};
use esp32p4_boards::{
    ethernet_pins, network,
    update::server::{self, healthy, works},
    update_product,
};
use esp32p4_boards_firmware::{
    banner,
    climate::{ADDRESSES, Bus, Reading},
    code::Code,
    http, init, microphone, webcam,
};
use log::{error, info, warn};
use static_cell::StaticCell;

esp_bootloader_esp_idf::esp_app_desc!();
update_product!(
    PRODUCT = "room-page",
    env!("FIRMWARE_VERSION_NUMBER"),
    option_env!("UPDATE_PUBLIC_KEY")
);

const PORT: u16 = 80;
const PAGE: &str = include_str!("room-page.html");
/// How often the sensor is read.
const EVERY: Duration = Duration::from_secs(2);
/// Readings between two log lines.
const LOG_EVERY: u32 = 30;
/// How long the program may stop before the chip restarts.
const WATCHDOG: esp_hal::time::Duration = esp_hal::time::Duration::from_secs(10);

/// How long the board may have a link and no address before it restarts.
const OFFLINE: Duration = Duration::from_secs(5 * 60);

/// How long the camera's side may stand still.
const STUCK: Duration = Duration::from_secs(60);

/// How many clients the page serves at once.
const CLIENTS: usize = 4;
/// Theirs, the pictures', the sound's, the DHCP client's and the update
/// server's.
static SOCKETS: StaticCell<StackResources<{ CLIENTS + 4 }>> = StaticCell::new();

/// The last reading, and when it was taken.
static LAST: Mutex<CriticalSectionRawMutex, Cell<Option<(Instant, Reading)>>> =
    Mutex::new(Cell::new(None));

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let mut peripherals = init();
    // First: what stops before this stays stopped.
    let mut rtc = Rtc::new(peripherals.RTC_TIMER);
    rtc.rwdt.set_timeout(RwdtStage::Stage0, WATCHDOG);
    rtc.rwdt.enable();
    esp_log::init_uart!(peripherals);
    banner("room-page");
    esp_rtos::start(TimerGroup::new(peripherals.TIMG0).timer0);

    let mut bus = Bus::start(peripherals.I2C0, peripherals.GPIO7, peripherals.GPIO8);
    let source = TrngSource::new(peripherals.RNG, peripherals.ADC1);
    let code = code(peripherals.FLASH.reborrow());
    let stack = network::start(
        spawner,
        peripherals.ETH,
        ethernet_pins!(peripherals),
        SOCKETS.init(StackResources::new()),
    );
    let filming = webcam::start(peripherals.USB_HS, peripherals.PSRAM, peripherals.CPU_CTRL);
    if let Err(error) = filming {
        error!("no camera: {error:?}");
    }
    for _ in 0..CLIENTS {
        start(spawner, serve(stack));
    }
    server::start(spawner, stack, peripherals.FLASH, &PRODUCT);
    drop(source);
    start(spawner, webcam::served(stack, code));
    start(spawner, microphone::served(stack, code));
    info!("once there is an address: http://<address>/");
    info!(
        "the pictures: http://<address>:{}/{code}/480, or /1080",
        webcam::PORT
    );
    info!(
        "the sound: http://<address>:{}/{code}/sound",
        microphone::PORT
    );

    let mut ticker = Ticker::every(EVERY);
    let mut answered = None;
    let mut address = None;
    let mut online = Instant::now();
    let mut camera = (webcam::turns(), Instant::now());
    for count in (0..LOG_EVERY).cycle() {
        if stack.is_config_up() || !stack.is_link_up() {
            online = Instant::now();
        }
        if filming.is_err() || webcam::turns() != camera.0 {
            camera = (webcam::turns(), Instant::now());
        }
        if online.elapsed() < OFFLINE && camera.1.elapsed() < STUCK && healthy() {
            rtc.rwdt.feed();
        }
        let reading = read(&mut bus, &mut address);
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

fn start<S>(spawner: Spawner, task: Result<SpawnToken<S>, SpawnError>) {
    match task {
        Ok(task) => spawner.spawn(task),
        Err(error) => panic!("a task did not start: {error:?}"),
    }
}

/// The code in the pictures' and the sound's address.
fn code(flash: FLASH<'_>) -> Code {
    let mut flash = match Flash::new(flash, Config::default()) {
        Ok(flash) => flash,
        Err(error) => panic!("flash: {error:?}"),
    };
    Code::kept(&mut flash).unwrap_or_else(|error| {
        warn!("no place for the code, so it changes each start: {error:?}");
        Code::random()
    })
}

/// The reading of the sensor at `known`, or while none is, of the first that
/// answers. It is never another's, which may be in another place.
fn read(bus: &mut Bus<'_>, known: &mut Option<u8>) -> Option<Reading> {
    for address in ADDRESSES {
        if known.is_some_and(|known| known != address) {
            continue;
        }
        match bus.read(address) {
            Ok(Some(reading)) => {
                *known = Some(address);
                return Some(reading);
            }
            Ok(None) => {}
            Err(error) => warn!("{address:#x}: {error:?}"),
        }
    }
    None
}

/// Serve one client after another. A browser opens several connections at
/// once, so several of these run.
#[embassy_executor::task(pool_size = CLIENTS)]
async fn serve(stack: Stack<'static>) {
    let (mut rx, mut tx) = ([0; 1024], [0; 2048]);
    loop {
        let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
        let mut line = [0; http::LINE_BYTES];
        let served = match http::request(&mut socket, PORT, &mut line).await {
            Some("/") => {
                let kind = "text/html; charset=utf-8";
                http::answer(&mut socket, "200 OK", kind, PAGE.as_bytes()).await
            }
            Some("/reading") => {
                let body = json();
                http::answer(&mut socket, "200 OK", "application/json", body.as_bytes()).await
            }
            Some(_) => {
                http::not_found(&mut socket).await;
                false
            }
            None => {
                http::refuse(&mut socket).await;
                continue;
            }
        };
        if served {
            works();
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
