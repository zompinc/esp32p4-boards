//! Brings up the ESP32-P4-NANO's Ethernet: takes an address by DHCP, answers
//! pings, and sends to whoever connects to port 5001, for 5 s and as fast as
//! it can, to measure the rate. `curl -so /dev/null telnet://<address>:5001`
//! is enough of a client.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_net::{Runner, Stack, StackResources, tcp::TcpSocket};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use esp_backtrace as _;
use esp_hal::{
    Async,
    efuse::base_mac_address,
    ethernet::{Ethernet, EthernetDmaStorage, phy::generic::GenericPhy},
    rng::Rng,
    timer::timg::TimerGroup,
};
use esp32p4_boards::nano::{self, EthernetPins};
use esp32p4_boards_firmware::{banner, init};
use log::{info, warn};
use static_cell::{ConstStaticCell, StaticCell};

esp_bootloader_esp_idf::esp_app_desc!();

type Driver = Ethernet<'static, Async, GenericPhy>;

const PORT: u16 = 5001;
const RUN: Duration = Duration::from_secs(5);
/// The longest a connected client may hold the port. A handshake left
/// unfinished holds it for the 10 s of the socket's own timeout first.
const DEADLINE: Duration = Duration::from_secs(15);

static DMA: ConstStaticCell<EthernetDmaStorage<10, 10>> =
    ConstStaticCell::new(EthernetDmaStorage::new());
static SOCKETS: StaticCell<StackResources<2>> = StaticCell::new();
static RX: ConstStaticCell<[u8; 1024]> = ConstStaticCell::new([0; 1024]);
static TX: ConstStaticCell<[u8; 32 * 1024]> = ConstStaticCell::new([0; 32 * 1024]);

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let peripherals = init();
    esp_log::init_uart!(peripherals);
    banner("ethernet-probe");
    esp_rtos::start(TimerGroup::new(peripherals.TIMG0).timer0);

    let mut mac = [0; 6];
    mac.copy_from_slice(base_mac_address().as_bytes());
    let pins = EthernetPins {
        ref_clk: peripherals.GPIO50,
        rxd0: peripherals.GPIO29,
        rxd1: peripherals.GPIO30,
        crs_dv: peripherals.GPIO28,
        txd0: peripherals.GPIO34,
        txd1: peripherals.GPIO35,
        tx_en: peripherals.GPIO49,
        mdc: peripherals.GPIO31,
        mdio: peripherals.GPIO52,
        reset: peripherals.GPIO51,
    };
    let driver = match nano::ethernet(peripherals.ETH, pins, DMA.take(), mac) {
        Ok(ethernet) => ethernet.into_async(),
        Err(error) => panic!("Ethernet: {error:?}"),
    };
    info!("the PHY answers; address {mac:02x?}");

    let random = Rng::new();
    let seed = u64::from(random.random()) << 32 | u64::from(random.random());
    let (stack, runner) = embassy_net::new(
        driver,
        embassy_net::Config::dhcpv4(embassy_net::DhcpConfig::default()),
        SOCKETS.init(StackResources::new()),
        seed,
    );
    match (network(runner), watch(stack)) {
        (Ok(network), Ok(watch)) => {
            spawner.spawn(network);
            spawner.spawn(watch);
        }
        _ => panic!("a task did not start"),
    }

    let (rx, tx) = (RX.take(), TX.take());
    loop {
        let mut socket = TcpSocket::new(stack, rx, tx);
        socket.set_timeout(Some(Duration::from_secs(10)));
        if let Err(error) = socket.accept(PORT).await {
            warn!("accept: {error:?}");
            continue;
        }
        // The socket's own timeout restarts with every segment a client
        // sends, and does not cover the close, so only this frees the port
        // from one that stalls. The socket is dropped in any state.
        let served = with_timeout(DEADLINE, async {
            send(&mut socket).await;
            socket.close();
            if let Err(error) = socket.flush().await {
                warn!("close: {error:?}");
            }
        });
        if served.await.is_err() {
            warn!("the client stalled: dropped");
        }
    }
}

/// Send for [`RUN`] and log the rate.
async fn send(socket: &mut TcpSocket<'_>) {
    let block = [0x55; 1460];
    let start = Instant::now();
    let mut sent = 0_u64;
    while start.elapsed() < RUN {
        match socket.write(&block).await {
            Ok(bytes) => sent += bytes as u64,
            Err(error) => {
                warn!("send: {error:?}");
                break;
            }
        }
    }
    let ms = start.elapsed().as_millis().max(1);
    info!("sent {sent} bytes in {ms} ms: {} kbit/s", sent * 8 / ms);
}

#[embassy_executor::task]
async fn network(mut runner: Runner<'static, Driver>) {
    runner.run().await;
}

/// Log the link and the address as they come and go.
#[embassy_executor::task]
async fn watch(stack: Stack<'static>) {
    loop {
        if !stack.is_link_up() {
            info!("waiting for a link: is the cable in?");
            stack.wait_link_up().await;
        }
        info!("link up");
        while stack.is_link_up() && !stack.is_config_up() {
            Timer::after_millis(100).await;
        }
        if let Some(config) = stack.config_v4() {
            info!("address {}, gateway {:?}", config.address, config.gateway);
        }
        stack.wait_link_down().await;
        warn!("link down");
    }
}
