//! The ESP32-P4-NANO's Ethernet with an IP stack on it, for the programs
//! that use the network.
//!
//! For a network you trust: smoltcp 0.13.1 panics on some crafted DHCP answers
//! (smoltcp-rs/smoltcp#1225) and TCP segments (smoltcp-rs/smoltcp#1261, #1266),
//! and the board then stops until it is reset.

use embassy_executor::Spawner;
use embassy_net::{DhcpConfig, Runner, Stack, StackResources, tcp::TcpSocket};
use embassy_time::{Duration, Timer, with_timeout};
use esp_hal::{
    Async,
    efuse::base_mac_address,
    ethernet::{Ethernet, EthernetDmaStorage, phy::generic::GenericPhy},
    peripherals::ETH,
    rng::Rng,
};
use log::{info, warn};
use static_cell::ConstStaticCell;

use crate::nano::{self, EthernetPins};

type Driver = Ethernet<'static, Async, GenericPhy>;

static DMA: ConstStaticCell<EthernetDmaStorage<10, 10>> =
    ConstStaticCell::new(EthernetDmaStorage::new());
/// The longest an address is kept without asking for it again.
const LEASE: Duration = Duration::from_secs(60 * 60);
/// How long a client may take to do its part, and to go.
pub const PATIENCE: Duration = Duration::from_secs(5);

/// Take [`EthernetPins`] out of esp-hal's `Peripherals`.
#[macro_export]
macro_rules! ethernet_pins {
    ($peripherals:ident) => {
        $crate::nano::EthernetPins {
            ref_clk: $peripherals.GPIO50,
            rxd0: $peripherals.GPIO29,
            rxd1: $peripherals.GPIO30,
            crs_dv: $peripherals.GPIO28,
            txd0: $peripherals.GPIO34,
            txd1: $peripherals.GPIO35,
            tx_en: $peripherals.GPIO49,
            mdc: $peripherals.GPIO31,
            mdio: $peripherals.GPIO52,
            reset: $peripherals.GPIO51,
        }
    };
}

/// Start Ethernet and an IP stack that takes its address by DHCP. The log
/// follows the link and the address. Call it once.
///
/// `sockets` has room for one that the DHCP client keeps, one for
/// `update::server` if the program starts it, and all of the program's own;
/// with embassy-net's `dns` feature, one more. With too few, opening one
/// panics.
///
/// # Panics
///
/// When the PHY does not answer: nothing else is worth doing then.
pub fn start<const SOCKETS: usize>(
    spawner: Spawner,
    eth: ETH<'static>,
    pins: EthernetPins<'static>,
    sockets: &'static mut StackResources<SOCKETS>,
) -> Stack<'static> {
    let mut mac = [0; 6];
    mac.copy_from_slice(base_mac_address().as_bytes());
    let driver = match nano::ethernet(eth, pins, DMA.take(), mac) {
        Ok(ethernet) => ethernet.into_async(),
        Err(error) => panic!("Ethernet: {error:?}"),
    };
    info!("the PHY answers; address {mac:02x?}");

    let random = Rng::new();
    let seed = u64::from(random.random()) << 32 | u64::from(random.random());
    let mut dhcp = DhcpConfig::default();
    // However long a lease it is given: a wrong one then ends by itself.
    dhcp.max_lease_duration = Some(LEASE);
    let (stack, runner) =
        embassy_net::new(driver, embassy_net::Config::dhcpv4(dhcp), sockets, seed);
    match (network(runner), watch(stack)) {
        (Ok(network), Ok(watch)) => {
            spawner.spawn(network);
            spawner.spawn(watch);
        }
        _ => panic!("a task did not start"),
    }
    stack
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

/// Close the connection. The caller then drops the socket, whatever its
/// state.
pub async fn finish(socket: &mut TcpSocket<'_>) {
    socket.close();
    // Whether the client saw the end is its own concern.
    with_timeout(PATIENCE, socket.flush()).await.ok();
}

/// Whether the client took all of `bytes`.
pub async fn write_all(socket: &mut TcpSocket<'_>, mut bytes: &[u8]) -> bool {
    while !bytes.is_empty() {
        match socket.write(bytes).await {
            Ok(written) if written > 0 => bytes = bytes.get(written..).unwrap_or_default(),
            _ => return false,
        }
    }
    true
}
