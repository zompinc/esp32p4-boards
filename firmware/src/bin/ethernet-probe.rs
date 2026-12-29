//! Brings up the ESP32-P4-NANO's Ethernet: takes an address by DHCP, answers
//! pings, and sends to whoever connects to port 5001, for 5 s and as fast as
//! it can, to measure the rate. `curl -so /dev/null telnet://<address>:5001`
//! is enough of a client.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_net::{StackResources, tcp::TcpSocket};
use embassy_time::{Duration, Instant, with_timeout};
use esp_backtrace as _;
use esp_hal::timer::timg::TimerGroup;
use esp32p4_boards::{ethernet_pins, network};
use esp32p4_boards_firmware::{banner, init};
use log::{info, warn};
use static_cell::{ConstStaticCell, StaticCell};

esp_bootloader_esp_idf::esp_app_desc!();

const PORT: u16 = 5001;
const RUN: Duration = Duration::from_secs(5);
/// The longest a connected client may hold the port. A handshake left
/// unfinished holds it for the 10 s of the socket's own timeout first.
const DEADLINE: Duration = Duration::from_secs(15);

/// The DHCP client's and the program's.
static SOCKETS: StaticCell<StackResources<2>> = StaticCell::new();
static RX: ConstStaticCell<[u8; 1024]> = ConstStaticCell::new([0; 1024]);
static TX: ConstStaticCell<[u8; 32 * 1024]> = ConstStaticCell::new([0; 32 * 1024]);

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let peripherals = init();
    esp_log::init_uart!(peripherals);
    banner("ethernet-probe");
    esp_rtos::start(TimerGroup::new(peripherals.TIMG0).timer0);

    let stack = network::start(
        spawner,
        peripherals.ETH,
        ethernet_pins!(peripherals),
        SOCKETS.init(StackResources::new()),
    );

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
