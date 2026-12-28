//! Takes signed updates of the program over the network, on TCP port
//! [`PORT`]: `tools/update` sends them, and [`link`] says how the two talk.
//!
//! The key is built in: `UPDATE_PUBLIC_KEY`, 64 hex digits, when the program
//! is built. Without it the program takes no updates, and one that came as an
//! update does not stay.
//!
//! An update is on trial until the program has called [`works`] and the
//! key's owner, who can tell only through this port, then says to keep it. So
//! what stays still answers here, with the right key. [`healthy`] is false
//! once that has not happened within [`TRIAL`]: the program then stops
//! feeding its watchdog, and the bootloader goes back to the one before.
//!
//! One connection is served at a time, for up to about twice [`PATIENCE`]
//! before it has proved anything. So a host on the network that keeps
//! connecting can keep updates out, and have one on trial undone.

use core::{
    fmt::Write as _,
    sync::atomic::{AtomicBool, Ordering},
};

use ab_boot::update::{HEADER_SIZE, PublicKey};
use embassy_executor::Spawner;
use embassy_net::{Stack, tcp::TcpSocket};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use esp_hal::peripherals::FLASH;
pub use esp32p4_boards::update::link::PORT;
use esp32p4_boards::update::{
    ChipFlash, Error, Flash, Program, State, Updates,
    link::{self, Challenge, Greeting, PROOF_SIZE},
};
use log::{info, warn};
use sha2::{Digest as _, Sha256};
use static_cell::ConstStaticCell;

use crate::{
    http::{PATIENCE, finish, write_all},
    random,
};

/// How long an update may take to be kept.
pub const TRIAL: Duration = Duration::from_secs(5 * 60);
/// How long it runs before it can be kept, to see it through its start.
const SETTLED: Duration = Duration::from_secs(30);
/// How long an image may take to arrive.
const ARRIVAL: Duration = Duration::from_secs(2 * 60);
/// This program's version, as updates carry it.
pub const VERSION: u64 = match u64::from_str_radix(env!("FIRMWARE_VERSION_NUMBER"), 10) {
    Ok(version) => version,
    Err(_) => panic!("FIRMWARE_VERSION_NUMBER is not a number"),
};
const KEY: Option<PublicKey> = match option_env!("UPDATE_PUBLIC_KEY") {
    // Version 0 would take every update ever signed.
    Some(_) if VERSION == 0 => panic!("no version from git, so no updates"),
    Some(text) => Some(key(text.as_bytes())),
    None => None,
};

static RX: ConstStaticCell<[u8; 8 * 1024]> = ConstStaticCell::new([0; 8 * 1024]);
static ON_TRIAL: AtomicBool = AtomicBool::new(false);
static WORKS: AtomicBool = AtomicBool::new(false);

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

/// Take updates for `product` from now on. It needs an
/// `esp_hal::rng::TrngSource` while it starts.
///
/// # Panics
///
/// Without a source of random numbers.
pub fn start(
    spawner: Spawner,
    stack: Stack<'static>,
    flash: FLASH<'static>,
    product: &'static str,
) {
    let opened = Updates::new(flash).and_then(|mut updates| Ok((updates.state()?, updates)));
    let (state, updates) = match opened {
        Ok(opened) => opened,
        Err(error) => {
            warn!("no updates: {error:?}");
            return;
        }
    };
    match state {
        State::Kept => {}
        State::OnTrial => {
            info!("an update, on trial");
            ON_TRIAL.store(true, Ordering::Relaxed);
        }
        State::NoWayBack => warn!("no updates: the bootloader has no rollback"),
    }
    if KEY.is_none() {
        warn!("no updates: built without a key");
    }
    let receiver = Receiver {
        updates,
        product: self::product(product),
        name: product,
        secret: random::secret(),
        connections: 0,
    };
    match serve(stack, receiver) {
        Ok(task) => spawner.spawn(task),
        Err(error) => panic!("a task did not start: {error:?}"),
    }
}

/// The program does what it is for: an update on trial may stay.
pub fn works() {
    WORKS.store(true, Ordering::Relaxed);
}

/// Whether the program may go on: not once an update's trial has run out.
#[must_use]
pub fn healthy() -> bool {
    !ON_TRIAL.load(Ordering::Relaxed) || Instant::now().as_ticks() < TRIAL.as_ticks()
}

#[embassy_executor::task]
async fn serve(stack: Stack<'static>, mut receiver: Receiver) {
    let (rx, mut tx) = (RX.take(), [0; 256]);
    loop {
        let mut socket = TcpSocket::new(stack, rx, &mut tx);
        socket.set_timeout(Some(PATIENCE));
        if let Err(error) = socket.accept(PORT).await {
            warn!("accept: {error:?}");
            continue;
        }
        let result = receiver.answer(&mut socket).await;
        let mut line = heapless::String::<96>::new();
        let written = match &result {
            Ok(Done::Installed) => writeln!(line, "installed, restarting"),
            Ok(Done::Kept) => writeln!(line, "kept"),
            Err(Stop::Gone) => writeln!(line, "refused: too slow, or gone"),
            Err(Stop::Unknown) => writeln!(line, "refused: not a request"),
            Err(Stop::NotYet) => {
                writeln!(line, "not yet: it has not run and worked for long enough")
            }
            Err(Stop::Update(error)) => writeln!(line, "refused: {error:?}"),
        };
        info!("update: {}", line.trim_end());
        if written.is_ok() {
            with_timeout(PATIENCE, write_all(&mut socket, line.as_bytes()))
                .await
                .ok();
        }
        finish(&mut socket).await;
        if matches!(result, Ok(Done::Installed)) {
            Timer::after_millis(200).await;
            esp_hal::system::software_reset();
        }
    }
}

/// What a connection came to.
enum Done {
    Installed,
    Kept,
}

type FlashError = <ChipFlash<'static> as Flash>::Error;

/// Why it came to nothing.
enum Stop {
    /// The sender went, or took too long.
    Gone,
    /// What came is no request.
    Unknown,
    /// The program on trial has not called [`works`], or just started.
    NotYet,
    Update(Error<FlashError>),
}

impl From<Error<FlashError>> for Stop {
    fn from(error: Error<FlashError>) -> Self {
        Self::Update(error)
    }
}

struct Receiver {
    updates: Updates<ChipFlash<'static>>,
    product: [u8; 16],
    name: &'static str,
    /// What the challenges are made from.
    secret: [u8; 32],
    connections: u64,
}

impl Receiver {
    /// A challenge nobody has seen or can foresee.
    fn challenge(&mut self) -> Challenge {
        self.connections += 1;
        Sha256::new()
            .chain_update(self.secret)
            .chain_update(self.connections.to_le_bytes())
            // In case the random numbers are the last start's.
            .chain_update(Instant::now().as_ticks().to_le_bytes())
            .finalize()
            .into()
    }

    /// Greet the PC and do what it asks.
    async fn answer(&mut self, socket: &mut TcpSocket<'_>) -> Result<Done, Stop> {
        let greeting = Greeting {
            product: self.product,
            version: VERSION,
            on_trial: ON_TRIAL.load(Ordering::Relaxed),
            challenge: self.challenge(),
        };
        let (mut header, mut proof) = ([0; HEADER_SIZE], [0; PROOF_SIZE]);
        let asked = async {
            if !write_all(socket, &greeting.to_bytes()).await {
                return Err(Stop::Gone);
            }
            let mut request = [0];
            fill(socket, &mut request).await?;
            match request {
                [link::INSTALL] => fill(socket, &mut header).await?,
                [link::KEEP] => {}
                _ => return Err(Stop::Unknown),
            }
            fill(socket, &mut proof).await?;
            Ok(request)
        };
        let [request] = with_timeout(PATIENCE, asked)
            .await
            .unwrap_or(Err(Stop::Gone))?;
        if request == link::KEEP {
            return self.keep(&greeting, &proof);
        }

        let program = Program {
            product: self.name.as_bytes(),
            version: VERSION,
            keys: KEY.as_slice(),
        };
        let mut install = self
            .updates
            .begin(&program, &greeting.challenge, &header, &proof)?;
        info!("update: {} bytes", install.length());
        let image = async {
            let mut left = usize::try_from(install.length()).unwrap_or(0);
            let mut bytes = [0; 2048];
            while left > 0 {
                let most = left.min(bytes.len());
                let len = read(socket, bytes.get_mut(..most).unwrap_or_default()).await?;
                install.write(bytes.get(..len).unwrap_or_default())?;
                left -= len;
            }
            Ok::<_, Stop>(())
        };
        with_timeout(ARRIVAL, image)
            .await
            .unwrap_or(Err(Stop::Gone))?;
        install.finish()?;
        Ok(Done::Installed)
    }

    /// Keep the program, if the key's owner says so and it works.
    fn keep(&mut self, greeting: &Greeting, proof: &[u8; PROOF_SIZE]) -> Result<Done, Stop> {
        let message = link::keep_message(greeting);
        if !link::proven(&message, proof, KEY.as_slice()) {
            return Err(Error::NotAsked.into());
        }
        if !WORKS.load(Ordering::Relaxed) || Instant::now().as_ticks() < SETTLED.as_ticks() {
            return Err(Stop::NotYet);
        }
        self.updates.keep()?;
        ON_TRIAL.store(false, Ordering::Relaxed);
        Ok(Done::Kept)
    }
}

/// Fill `bytes` from the sender.
async fn fill(socket: &mut TcpSocket<'_>, bytes: &mut [u8]) -> Result<(), Stop> {
    let mut filled = 0;
    while filled < bytes.len() {
        filled += read(socket, bytes.get_mut(filled..).unwrap_or_default()).await?;
    }
    Ok(())
}

/// Some bytes from the sender: never none.
async fn read(socket: &mut TcpSocket<'_>, bytes: &mut [u8]) -> Result<usize, Stop> {
    match with_timeout(PATIENCE, socket.read(bytes)).await {
        Ok(Ok(len)) if len > 0 => Ok(len),
        _ => Err(Stop::Gone),
    }
}
