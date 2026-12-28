//! Takes signed updates of the program over the network, on TCP port
//! [`PORT`]: `tools/update` sends them, header first, and the board answers
//! with one line of text.
//!
//! The key is built in: `UPDATE_PUBLIC_KEY`, 64 hex digits, when the program
//! is built. Without it the program takes no updates.
//!
//! An update is on trial until the program calls [`works`], and [`healthy`]
//! is false once it has not for [`TRIAL`]: the program then stops feeding its
//! watchdog, and the bootloader goes back to the program before.

use core::{
    fmt::Write as _,
    sync::atomic::{AtomicBool, Ordering},
};

use ab_boot::update::{HEADER_SIZE, PublicKey};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_net::{Stack, tcp::TcpSocket};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use esp_hal::peripherals::FLASH;
use esp32p4_boards::update::{Error, Updates};
use log::{error, info, warn};
use static_cell::ConstStaticCell;

use crate::http::{PATIENCE, finish, write_all};

/// Where updates are taken.
pub const PORT: u16 = 8266;
/// How long an update may take to show that it works.
pub const TRIAL: Duration = Duration::from_secs(5 * 60);
/// This program's version, as updates carry it.
pub const VERSION: u64 = match u64::from_str_radix(env!("FIRMWARE_VERSION_NUMBER"), 10) {
    Ok(version) => version,
    Err(_) => panic!("FIRMWARE_VERSION_NUMBER is not a number"),
};
const KEY: Option<PublicKey> = match option_env!("UPDATE_PUBLIC_KEY") {
    Some(text) => Some(key(text.as_bytes())),
    None => None,
};

static RX: ConstStaticCell<[u8; 8 * 1024]> = ConstStaticCell::new([0; 8 * 1024]);
static ON_TRIAL: AtomicBool = AtomicBool::new(false);
static WORKS: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Say which product a program is, for `tools/update` to read from it and for
/// [`start`]: at most 16 bytes.
#[macro_export]
macro_rules! update_product {
    ($name:literal) => {
        #[expect(unsafe_code, reason = "the update tool finds these by name")]
        // SAFETY: nothing else has these names.
        #[unsafe(no_mangle)]
        #[used]
        static UPDATE_PRODUCT: [u8; 16] = $crate::update::product($name);
        #[expect(unsafe_code, reason = "as above")]
        // SAFETY: as above.
        #[unsafe(no_mangle)]
        #[used]
        static UPDATE_VERSION: u64 = $crate::update::VERSION;
    };
}

/// `name`, zero padded.
#[must_use]
pub const fn product(name: &str) -> [u8; 16] {
    let (name, mut padded, mut at) = (name.as_bytes(), [0; 16], 0);
    while at < name.len() {
        padded[at] = name[at];
        at += 1;
    }
    padded
}

/// A key from its hex digits.
const fn key(text: &[u8]) -> PublicKey {
    assert!(text.len() == 64, "UPDATE_PUBLIC_KEY is not 64 hex digits");
    let (mut key, mut at) = ([0; 32], 0);
    while at < 64 {
        let digit = match text[at] {
            digit @ b'0'..=b'9' => digit - b'0',
            digit @ b'a'..=b'f' => digit - b'a' + 10,
            digit @ b'A'..=b'F' => digit - b'A' + 10,
            _ => panic!("UPDATE_PUBLIC_KEY is not 64 hex digits"),
        };
        key[at / 2] = key[at / 2] << 4 | digit;
        at += 1;
    }
    key
}

/// Take updates for `product` from now on.
///
/// # Panics
///
/// When the flash chip does not answer.
pub fn start(
    spawner: Spawner,
    stack: Stack<'static>,
    flash: FLASH<'static>,
    product: &'static str,
) {
    let mut updates = match Updates::new(flash) {
        Ok(updates) => updates,
        Err(error) => panic!("flash: {error:?}"),
    };
    match updates.on_trial() {
        Ok(true) => {
            info!("an update, on trial");
            ON_TRIAL.store(true, Ordering::Relaxed);
        }
        Ok(false) => {}
        Err(error) => {
            warn!("no updates: {error:?}");
            return;
        }
    }
    if KEY.is_none() {
        warn!("no updates: built without a key");
    }
    match serve(stack, updates, product) {
        Ok(task) => spawner.spawn(task),
        Err(error) => panic!("a task did not start: {error:?}"),
    }
}

/// The program works: keep it, if it is an update on trial.
pub fn works() {
    if ON_TRIAL.load(Ordering::Relaxed) {
        WORKS.signal(());
    }
}

/// Whether the program may go on: not once an update's trial has run out.
#[must_use]
pub fn healthy() -> bool {
    !ON_TRIAL.load(Ordering::Relaxed) || Instant::now().as_ticks() < TRIAL.as_ticks()
}

#[embassy_executor::task]
async fn serve(stack: Stack<'static>, mut updates: Updates<'static>, product: &'static str) {
    let (rx, mut tx) = (RX.take(), [0; 256]);
    loop {
        let mut socket = TcpSocket::new(stack, rx, &mut tx);
        socket.set_timeout(Some(PATIENCE));
        match select(socket.accept(PORT), WORKS.wait()).await {
            Either::First(Ok(())) => {}
            Either::First(Err(error)) => {
                warn!("accept: {error:?}");
                continue;
            }
            Either::Second(()) => {
                match updates.confirm() {
                    Ok(()) => {
                        info!("the update works: kept");
                        ON_TRIAL.store(false, Ordering::Relaxed);
                    }
                    Err(error) => error!("confirm: {error:?}"),
                }
                continue;
            }
        }
        let result = take(&mut socket, &mut updates, product).await;
        let mut line = heapless::String::<96>::new();
        let written = match &result {
            Ok(()) => writeln!(line, "installed, restarting"),
            Err(Stop::Gone) => writeln!(line, "refused: the sender stopped"),
            Err(Stop::Trial) => writeln!(line, "refused: still on trial"),
            Err(Stop::Update(error)) => writeln!(line, "refused: {error:?}"),
        };
        info!("update: {}", line.trim_end());
        if written.is_ok() {
            with_timeout(PATIENCE, write_all(&mut socket, line.as_bytes()))
                .await
                .ok();
        }
        finish(&mut socket).await;
        if result.is_ok() {
            Timer::after_millis(200).await;
            esp_hal::system::software_reset();
        }
    }
}

/// Why an update stopped.
enum Stop {
    /// The sender went, or was silent for [`PATIENCE`].
    Gone,
    /// The program is on trial itself: its spare slot holds the way back.
    Trial,
    Update(Error),
}

impl From<Error> for Stop {
    fn from(error: Error) -> Self {
        Self::Update(error)
    }
}

/// Read an update from `socket` into the spare slot.
async fn take(
    socket: &mut TcpSocket<'_>,
    updates: &mut Updates<'static>,
    product: &str,
) -> Result<(), Stop> {
    if ON_TRIAL.load(Ordering::Relaxed) {
        return Err(Stop::Trial);
    }
    let mut header = [0; HEADER_SIZE];
    let mut filled = 0;
    while filled < HEADER_SIZE {
        filled += read(socket, header.get_mut(filled..).unwrap_or_default()).await?;
    }
    let mut install = updates.begin(&header, product.as_bytes(), KEY.as_slice(), VERSION)?;
    info!("update: {} bytes", install.length());
    let mut left = usize::try_from(install.length()).unwrap_or(0);
    let mut bytes = [0; 2048];
    while left > 0 {
        let most = left.min(bytes.len());
        let len = read(socket, bytes.get_mut(..most).unwrap_or_default()).await?;
        install.write(bytes.get(..len).unwrap_or_default())?;
        left -= len;
    }
    Ok(install.finish()?)
}

/// Some bytes from the sender: never none.
async fn read(socket: &mut TcpSocket<'_>, bytes: &mut [u8]) -> Result<usize, Stop> {
    match with_timeout(PATIENCE, socket.read(bytes)).await {
        Ok(Ok(len)) if len > 0 => Ok(len),
        _ => Err(Stop::Gone),
    }
}
