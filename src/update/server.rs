//! Takes signed updates of the program over the network, on TCP port
//! [`PORT`]: `tools/update` sends them, and [`link`] says how the two talk.
//!
//! The key is built into the program, with its [`Product`]. Without one the
//! program takes no updates, and one that came as an update does not stay.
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

use ab_boot::update::HEADER_SIZE;
use embassy_executor::Spawner;
use embassy_net::{Stack, tcp::TcpSocket};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use esp_hal::peripherals::FLASH;
use log::{info, warn};
use sha2::{Digest as _, Sha256};
use static_cell::ConstStaticCell;

pub use super::link::PORT;
use super::{
    ChipFlash, Error, Flash, Product, Program, State, Updates,
    link::{self, Challenge, Greeting, PROOF_SIZE},
};
use crate::{
    network::{PATIENCE, finish, write_all},
    random,
};

/// How long an update may take to be kept.
pub const TRIAL: Duration = Duration::from_secs(5 * 60);
/// How long it runs before it can be kept, to see it through its start.
const SETTLED: Duration = Duration::from_secs(30);
/// How long an image may take to arrive.
const ARRIVAL: Duration = Duration::from_secs(2 * 60);

static RX: ConstStaticCell<[u8; 8 * 1024]> = ConstStaticCell::new([0; 8 * 1024]);
static ON_TRIAL: AtomicBool = AtomicBool::new(false);
static WORKS: AtomicBool = AtomicBool::new(false);

/// Take updates for `product` from now on. It needs an
/// `esp_hal::rng::TrngSource` while it starts, and one of the stack's sockets.
/// Call it once.
///
/// The program must also start a watchdog first of all, and feed it only while
/// [`healthy`]: that is what undoes an update that does not work.
///
/// # Panics
///
/// Without a source of random numbers.
pub fn start(
    spawner: Spawner,
    stack: Stack<'static>,
    flash: FLASH<'static>,
    product: &'static Product,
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
    if product.key.is_none() {
        warn!("no updates: built without a key");
    }
    let receiver = Receiver {
        updates,
        product,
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

/// Whether the program may go on: not once an update's trial has run out. It
/// knows of a trial only once [`start`] has been called, and stops nothing
/// itself.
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
    product: &'static Product,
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
            product: self.product.padded_name(),
            version: self.product.version,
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
            product: self.product.name.as_bytes(),
            version: self.product.version,
            keys: self.product.key.as_slice(),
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
        if !link::proven(&message, proof, self.product.key.as_slice()) {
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
