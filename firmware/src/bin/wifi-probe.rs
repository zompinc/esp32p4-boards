//! Brings up the board's radio co-processor (the ESP32-P4-NANO's ESP32-C6,
//! the WT99P4C5-S1's ESP32-C5) as a Wi-Fi station: lists the networks in
//! range, then joins the one in `WIFI_SSID` with `WIFI_PASSWORD`, both read
//! when the program is built, and joins it again whenever it is lost. Without
//! `WIFI_SSID` it only lists. The password is then in the program's image, and
//! the co-processor may keep it in its own flash too: use a network made for
//! the test.
//!
//! Once it has an address it answers pings, and measures the rate for 10 s
//! with whoever connects: to port 5001 it sends as fast as it can, and from
//! port 5002 it reads.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_executor::Spawner;
use embassy_net::{DhcpConfig, Stack, StackResources, driver::HardwareAddress, tcp::TcpSocket};
use embassy_net_esp_hosted::{Control, NetDriver, Network, iface::sdio::SdioInterface};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use esp_backtrace as _;
use esp_hal::{
    Async,
    gpio::{Level, Output, OutputConfig},
    rng::Rng,
    sdmmc::{Config, SdHostController, Slot, SlotConfig},
    timer::timg::TimerGroup,
};
use esp32p4_boards_firmware::{banner, init};
use log::{error, info, warn};
use static_cell::{ConstStaticCell, StaticCell};

esp_bootloader_esp_idf::esp_app_desc!();

const SSID: Option<&str> = option_env!("WIFI_SSID");
const PASSWORD: Option<&str> = option_env!("WIFI_PASSWORD");

/// The SDIO clock, ESP-Hosted's default for the ESP32-P4.
const SDIO_HZ: u32 = 40_000_000;
const SEND_PORT: u16 = 5001;
const READ_PORT: u16 = 5002;
/// The most sent and not yet acknowledged. At 2.4 GHz more than this overflows
/// the co-processor's queue: it drops packets, and the resending then takes
/// most of the air (8 Mbit/s with 8 KiB, 3 to 4 with 32).
const IN_FLIGHT_2_4_GHZ: usize = 8 * 1024;
const IN_FLIGHT_5_GHZ: usize = 32 * 1024;
/// The highest channel at 2.4 GHz.
const LAST_2_4_GHZ: u32 = 14;
/// How long a rate is measured.
const RUN: Duration = Duration::from_secs(10);
/// How long the co-processor may take to start, or to join a network.
const PATIENCE: Duration = Duration::from_secs(20);
const MOST_NETWORKS: usize = 32;

type Interface = SdioInterface<Slot<'static, 1, Async>>;
type Radio = embassy_net_esp_hosted::Runner<'static, Interface, Output<'static>>;

static CONTROLLER: StaticCell<SdHostController<'static>> = StaticCell::new();
static STATE: StaticCell<embassy_net_esp_hosted::State> = StaticCell::new();
/// The DHCP client's and the two ports'.
static SOCKETS: StaticCell<StackResources<3>> = StaticCell::new();
static SEND_TX: ConstStaticCell<[u8; IN_FLIGHT_5_GHZ]> = ConstStaticCell::new([0; IN_FLIGHT_5_GHZ]);
/// The network's channel, once joined.
static CHANNEL: AtomicU32 = AtomicU32::new(0);
static READ_RX: ConstStaticCell<[u8; 32 * 1024]> = ConstStaticCell::new([0; 32 * 1024]);

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let peripherals = init();
    esp_log::init_uart!(peripherals);
    banner("wifi-probe");
    esp_rtos::start(TimerGroup::new(peripherals.TIMG0).timer0);

    // Both boards wire the co-processor the same way, as ESP-Hosted does.
    let controller = match SdHostController::new(peripherals.SDHOST, Config::default()) {
        Ok(controller) => CONTROLLER.init(controller),
        Err(error) => panic!("SDIO host: {error:?}"),
    };
    let slot = match controller.slot::<1>(SlotConfig::default()) {
        Ok(slot) => slot
            .with_clk(peripherals.GPIO18)
            .with_cmd(peripherals.GPIO19)
            .with_data0(peripherals.GPIO14)
            .with_data1(peripherals.GPIO15)
            .with_data2(peripherals.GPIO16)
            .with_data3(peripherals.GPIO17)
            .into_async(),
        Err(error) => panic!("SDIO slot: {error:?}"),
    };
    let reset = Output::new(peripherals.GPIO54, Level::Low, OutputConfig::default());
    let hosted = embassy_net_esp_hosted::new(
        STATE.init(embassy_net_esp_hosted::State::new()),
        SdioInterface::new(slot, SDIO_HZ),
        reset,
    );
    let mut control = hosted.control;
    match radio(hosted.runner) {
        Ok(task) => spawner.spawn(task),
        Err(error) => panic!("radio task: {error:?}"),
    }
    match with_timeout(PATIENCE, control.init()).await {
        Ok(Ok(())) => {}
        other => panic!("the co-processor did not start: {other:?}"),
    }
    let HardwareAddress::Ethernet(mac) = control.hardware_address() else {
        panic!("no hardware address");
    };
    info!("the co-processor answers; address {mac:02x?}");
    // Old firmware never answers this one.
    let version = with_timeout(Duration::from_secs(3), control.get_fw_version()).await;
    info!("its firmware: {version:?}");
    list(&mut control).await;

    let Some(ssid) = SSID else {
        info!("no WIFI_SSID: done");
        return;
    };
    let random = Rng::new();
    let seed = u64::from(random.random()) << 32 | u64::from(random.random());
    let (stack, runner) = embassy_net::new(
        hosted.net_device,
        embassy_net::Config::dhcpv4(DhcpConfig::default()),
        SOCKETS.init(StackResources::new()),
        seed,
    );
    match (network(runner), send(stack), read(stack)) {
        (Ok(network), Ok(send), Ok(read)) => {
            spawner.spawn(network);
            spawner.spawn(send);
            spawner.spawn(read);
        }
        _ => panic!("a task did not start"),
    }
    stay(&mut control, stack, ssid).await;
}

/// Log the networks in range.
async fn list(control: &mut Control<'static>) {
    let mut found = heapless::Vec::<Network, MOST_NETWORKS>::new();
    let start = Instant::now();
    match with_timeout(PATIENCE, control.scan(&mut found)).await {
        Ok(Ok(())) => {}
        other => warn!("scan: {other:?}"),
    }
    let ms = start.elapsed().as_millis();
    info!("{} networks in {ms} ms", found.len());
    for network in &found {
        let (rssi, security) = (network.rssi, network.security);
        info!("  {rssi} dBm {security:?} {:?}", network.ssid.as_str());
    }
}

/// Join the network, and again whenever it is lost, logging how long it took
/// and how strong it is.
async fn stay(control: &mut Control<'static>, stack: Stack<'static>, ssid: &str) -> ! {
    loop {
        let start = Instant::now();
        let joined = with_timeout(PATIENCE, control.connect(ssid, PASSWORD.unwrap_or("")));
        match joined.await {
            Ok(Ok(())) => info!("joined in {} ms", start.elapsed().as_millis()),
            other => {
                warn!("did not join: {other:?}");
                Timer::after_secs(2).await;
                continue;
            }
        }
        let awake = with_timeout(PATIENCE, control.set_power_saving(false)).await;
        info!("power saving off: {awake:?}");
        if with_timeout(PATIENCE, stack.wait_config_up())
            .await
            .is_err()
        {
            warn!("no address by DHCP yet");
        } else if let Some(config) = stack.config_v4() {
            let ms = start.elapsed().as_millis();
            info!("address {} after {ms} ms", config.address);
        }
        while stack.is_link_up() {
            match with_timeout(PATIENCE, control.get_status()).await {
                Ok(Ok(status)) => {
                    CHANNEL.store(status.channel, Ordering::Relaxed);
                    info!("channel {}, {} dBm", status.channel, status.rssi);
                }
                other => warn!("status: {other:?}"),
            }
            with_timeout(Duration::from_secs(10), stack.wait_link_down())
                .await
                .ok();
        }
        warn!("lost the network");
    }
}

#[embassy_executor::task]
async fn radio(mut runner: Radio) {
    // It ends only when the co-processor stops answering.
    let end = runner.run().await;
    error!("the co-processor stopped: {end:?}; restarting");
    esp_hal::system::software_reset()
}

#[embassy_executor::task]
async fn network(mut runner: embassy_net::Runner<'static, NetDriver<'static>>) {
    runner.run().await;
}

#[embassy_executor::task]
async fn send(stack: Stack<'static>) {
    let (mut rx, tx) = ([0; 1024], SEND_TX.take());
    let block = [0x55; 1460];
    loop {
        let in_flight = if CHANNEL.load(Ordering::Relaxed) > LAST_2_4_GHZ {
            IN_FLIGHT_5_GHZ
        } else {
            IN_FLIGHT_2_4_GHZ
        };
        let mut socket = TcpSocket::new(stack, &mut rx, &mut tx[..in_flight]);
        if !accept(&mut socket, SEND_PORT).await {
            continue;
        }
        let start = Instant::now();
        let mut sent = 0;
        while start.elapsed() < RUN {
            // A client that takes nothing could hold it for longer than `RUN`.
            match with_timeout(RUN, socket.write(&block)).await {
                Ok(Ok(bytes)) if bytes > 0 => sent += bytes as u64,
                _ => break,
            }
        }
        rate("sent", sent, start);
        finish(&mut socket).await;
    }
}

#[embassy_executor::task]
async fn read(stack: Stack<'static>) {
    let (rx, mut tx) = (READ_RX.take(), [0; 1024]);
    let mut block = [0; 1460];
    loop {
        let mut socket = TcpSocket::new(stack, rx, &mut tx);
        if !accept(&mut socket, READ_PORT).await {
            continue;
        }
        let start = Instant::now();
        let mut read = 0;
        while start.elapsed() < RUN {
            match socket.read(&mut block).await {
                Ok(bytes) if bytes > 0 => read += bytes as u64,
                _ => break,
            }
        }
        rate("read", read, start);
        finish(&mut socket).await;
    }
}

/// Whether a client came to `port`.
async fn accept(socket: &mut TcpSocket<'_>, port: u16) -> bool {
    socket.set_timeout(Some(Duration::from_secs(5)));
    let accepted = socket.accept(port).await;
    if let Err(error) = accepted {
        warn!("accept on {port}: {error:?}");
    }
    accepted.is_ok()
}

/// Close the connection, whether or not the client sees it.
async fn finish(socket: &mut TcpSocket<'_>) {
    socket.close();
    with_timeout(Duration::from_secs(5), socket.flush())
        .await
        .ok();
}

fn rate(what: &str, bytes: u64, start: Instant) {
    let ms = start.elapsed().as_millis().max(1);
    info!("{what} {bytes} bytes in {ms} ms: {} kbit/s", bytes * 8 / ms);
}
