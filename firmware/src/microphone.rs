//! A webcam's microphone, served over HTTP to one client at a time as a WAV
//! stream: `http://<address>:8081/<code>/sound`, with the code of the
//! pictures' address.
//!
//! Nothing is encrypted: who sees the traffic hears the room. Any host can
//! keep the one connection busy.
//!
//! `webcam` has the USB controller, so its loop calls [`Microphone::turn`].
//! What the client is too slow for is dropped, and what USB lost is silence,
//! so that the sound keeps pace with the pictures.

use core::sync::atomic::{AtomicU32, Ordering};

use embassy_net::{Stack, tcp::TcpSocket};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, pipe::Pipe, signal::Signal};
use embassy_time::{Duration, Instant, with_timeout};
use esp32p4_boards::{usb_host, wav};
use log::{info, warn};
use static_cell::ConstStaticCell;
use usb_host_driver::{
    host::{Data, Error as HostError, Target},
    uac::{self, Headset, Stream},
    usb::Setup,
};

use crate::{
    code::Code,
    http::{self, PATIENCE, write_all},
};

/// Where the sound is served.
pub const PORT: u16 = 8081;
/// The rate the microphone is asked for: speech needs no more.
const RATE: u32 = 16_000;
/// The rates a microphone is believed to run at.
const RATES: core::ops::RangeInclusive<u32> = 4_000..=96_000;
/// The most channels, and the longest `bInterval`, 4 ms at high speed, that
/// a microphone is believed to have.
const MAX_CHANNELS: u8 = 2;
const MAX_INTERVAL: u8 = 6;
/// How long the requests that set it up may take: the pictures wait.
const SET_UP: Duration = Duration::from_secs(1);
/// How often it may fail in a row before it is left alone, and for how long.
const TRIES: u32 = 2;
const REST: Duration = Duration::from_secs(60);
/// The largest packet taken.
const PACKET_BYTES: usize = 1024;
/// The most packets one turn takes: the pictures cannot wait for long.
const PER_TURN: usize = 8;
/// The most lost intervals made up for at once.
const MAX_SILENCE: u32 = 100;
/// Sent at once: 20 ms at 16 kHz in stereo, and within one segment.
const CHUNK_BYTES: usize = 1280;

static RX: ConstStaticCell<[u8; 1024]> = ConstStaticCell::new([0; 1024]);
static TX: ConstStaticCell<[u8; 8 * 1024]> = ConstStaticCell::new([0; 8 * 1024]);

// What the two cores share.

/// The number of the client that listens, another one for each. 0 while
/// there is none.
static WANTED: AtomicU32 = AtomicU32::new(0);
/// What the client of this number hears.
static FORMAT: Signal<CriticalSectionRawMutex, (u32, Format)> = Signal::new();
/// The samples: a quarter of a second at 16 kHz in stereo.
static SAMPLES: Pipe<CriticalSectionRawMutex, { 16 * 1024 }> = Pipe::new();
/// Intervals USB lost, and packets the client was too slow for, since it
/// came.
static MISSED: AtomicU32 = AtomicU32::new(0);
static DROPPED: AtomicU32 = AtomicU32::new(0);

#[derive(Clone, Copy)]
struct Format {
    rate: u32,
    channels: u8,
}

/// A camera's microphone, and its endpoint while someone listens.
pub struct Microphone {
    /// The audio control interface.
    control: u8,
    stream: Stream,
    open: Option<Open>,
    /// The client it could not be opened for.
    refused: u32,
    /// Clients in a row that it did not open for or gave no sound.
    failures: u32,
    /// When the last of them came.
    failed: Instant,
    /// Whether it ever gave a sound.
    worked: bool,
}

struct Open {
    iso: usize,
    client: u32,
    since: Instant,
    /// Whether any sound came.
    heard: bool,
    missed: u32,
    /// The bytes one interval brings.
    interval_bytes: usize,
}

impl Microphone {
    /// The microphone a configuration descriptor has: USB Audio 1.0, with
    /// 16-bit samples of one channel or two.
    #[must_use]
    pub fn find(configuration: &[u8]) -> Option<Self> {
        let audio = Headset::parse(configuration)?;
        let stream = audio.microphone.filter(|stream| {
            stream.rate_on_endpoint()
                && stream.channels <= MAX_CHANNELS
                && stream.interval <= MAX_INTERVAL
        })?;
        Some(Self {
            control: audio.control,
            stream,
            open: None,
            refused: 0,
            failures: 0,
            failed: Instant::now(),
            worked: false,
        })
    }

    /// Open or close the microphone as its client comes and goes, and pass
    /// on what it recorded: whether it just failed.
    pub fn turn(&mut self, usb: &mut usb_host::Host<'static>, target: &Target) -> bool {
        let wanted = WANTED.load(Ordering::Acquire);
        let failures = self.failures;
        if self.open.as_ref().map_or(0, |open| open.client) != wanted {
            self.close(usb, target);
            let rested = self.failures < TRIES || self.failed.elapsed() >= REST;
            if wanted != 0 && wanted != self.refused && rested {
                match self.open(usb, target, wanted) {
                    Ok(open) => self.open = Some(open),
                    Err(error) => {
                        warn!("microphone: {error:?}");
                        self.refused = wanted;
                        self.failures += 1;
                        // One that does not answer is not asked again.
                        if error != HostError::Timeout {
                            self.silence(usb, target);
                        }
                    }
                }
            }
        }
        if let Some(open) = &mut self.open {
            open.read(usb, self.stream.frame_bytes());
            if open.heard {
                self.worked = true;
                self.failures = 0;
            }
        }
        let failed = self.failures > failures;
        if failed {
            self.failed = Instant::now();
        }
        failed
    }

    /// Whether it worked and no longer does.
    #[must_use]
    pub const fn broke(&self) -> bool {
        self.worked && self.failures >= TRIES
    }

    /// Whether someone listens.
    #[must_use]
    pub const fn is_open(&self) -> bool {
        self.open.is_some()
    }

    fn open(
        &self,
        usb: &mut usb_host::Host<'static>,
        target: &Target,
        client: u32,
    ) -> Result<Open, HostError> {
        let stream = &self.stream;
        let begun = Instant::now();
        let in_time = || {
            let late = begun.elapsed() > SET_UP;
            if late {
                Err(HostError::Timeout)
            } else {
                Ok(())
            }
        };
        let select = uac::set_interface(stream.interface, stream.alternate).setup(0);
        usb.control(target, &select, Data::None)?;
        in_time()?;
        let rate = self.set_rate(usb, target, in_time)?;
        in_time()?;
        self.unmute(usb, target, in_time)?;
        let iso = usb.open_iso(target, &stream.endpoint(), true)?;
        MISSED.store(0, Ordering::Relaxed);
        DROPPED.store(0, Ordering::Relaxed);
        let channels = stream.channels;
        FORMAT.signal((client, Format { rate, channels }));
        let frames = stream.frames_each_interval(rate, target.speed);
        Ok(Open {
            iso,
            client,
            since: Instant::now(),
            heard: false,
            missed: usb.iso_missed(iso),
            interval_bytes: usize::try_from(frames).unwrap_or(0) * stream.frame_bytes(),
        })
    }

    /// Ask for [`RATE`]: the rate it then runs at.
    fn set_rate(
        &self,
        usb: &mut usb_host::Host<'static>,
        target: &Target,
        in_time: impl Fn() -> Result<(), HostError>,
    ) -> Result<u32, HostError> {
        /// `GET_CUR` of a class control, from an endpoint.
        const GET_CUR: (u8, u8) = (0xA2, 0x81);
        let set = uac::set_endpoint_rate(self.stream.endpoint).setup(3);
        let [low, middle, high, _] = RATE.to_le_bytes();
        // One that refuses has only the rate it runs at.
        answered(usb.control(target, &set, Data::Out(&[low, middle, high])))?;
        in_time()?;
        let get = Setup {
            request_type: GET_CUR.0,
            request: GET_CUR.1,
            ..set
        };
        let mut now = [0; 3];
        answered(usb.control(target, &get, Data::In(&mut now)))?;
        let [low, middle, high] = now;
        let now = u32::from_le_bytes([low, middle, high, 0]);
        Ok(if RATES.contains(&now) { now } else { RATE })
    }

    /// Unmute each channel, and all of them: a unit has either control, or
    /// none.
    fn unmute(
        &self,
        usb: &mut usb_host::Host<'static>,
        target: &Target,
        in_time: impl Fn() -> Result<(), HostError>,
    ) -> Result<(), HostError> {
        let Some(unit) = self.stream.feature_unit else {
            return Ok(());
        };
        let all = uac::set_mute(self.control, unit).setup(1);
        for channel in 0..=u16::from(self.stream.channels) {
            let one = Setup {
                value: all.value | channel,
                ..all
            };
            answered(usb.control(target, &one, Data::Out(&[0])))?;
            in_time()?;
        }
        Ok(())
    }

    /// Close it, if it is open.
    pub fn close(&mut self, usb: &mut usb_host::Host<'static>, target: &Target) {
        let Some(open) = self.open.take() else {
            return;
        };
        self.silence(usb, target);
        usb.close_iso(open.iso);
        // The client gives up after as long without a sound.
        if !open.heard && open.since.elapsed() + Duration::from_secs(1) >= PATIENCE {
            warn!("microphone: no sound");
            self.failures += 1;
        }
    }

    /// Have it stop recording.
    fn silence(&self, usb: &mut usb_host::Host<'static>, target: &Target) {
        let idle = uac::set_interface(self.stream.interface, 0).setup(0);
        // It may be gone.
        usb.control(target, &idle, Data::None).ok();
    }
}

/// A device may refuse a request it has no use for.
fn answered(result: Result<usize, HostError>) -> Result<(), HostError> {
    match result {
        Ok(_) | Err(HostError::Stall) => Ok(()),
        Err(error) => Err(error),
    }
}

impl Open {
    fn read(&mut self, usb: &mut usb_host::Host<'static>, frame_bytes: usize) {
        let mut packet = [0; PACKET_BYTES];
        for _ in 0..PER_TURN {
            let Some(len) = usb.iso_read(self.iso, &mut packet) else {
                break;
            };
            let missed = usb.iso_missed(self.iso);
            let lost = missed.wrapping_sub(self.missed);
            self.missed = missed;
            if self.heard {
                MISSED.fetch_add(lost, Ordering::Relaxed);
                for _ in 0..lost.min(MAX_SILENCE) {
                    pass_on(&[0; PACKET_BYTES][..self.interval_bytes.min(PACKET_BYTES)]);
                }
            }
            // Whole frames only, or the channels would swap.
            let whole = len - len % frame_bytes.max(1);
            if whole > 0 {
                self.heard = true;
                pass_on(packet.get(..whole).unwrap_or_default());
            }
        }
    }
}

/// Give the client `bytes`, or none of them.
fn pass_on(mut bytes: &[u8]) {
    // Nothing else writes, so the room stays.
    if SAMPLES.free_capacity() < bytes.len() {
        DROPPED.fetch_add(1, Ordering::Relaxed);
        return;
    }
    // One write stops where the pipe's memory wraps.
    while !bytes.is_empty()
        && let Ok(written) = SAMPLES.try_write(bytes)
    {
        bytes = bytes.get(written..).unwrap_or_default();
    }
}

/// Serve one client after another on [`PORT`], for ever. Start it once.
#[embassy_executor::task]
pub async fn served(stack: Stack<'static>, code: Code) {
    let (rx, tx) = (RX.take(), TX.take());
    let mut client = 0;
    loop {
        let mut socket = TcpSocket::new(stack, rx, tx);
        let find = |path: &str| {
            let (given, what) = path.strip_prefix('/')?.split_once('/')?;
            (code.is(given) && what == "sound").then_some(())
        };
        if http::client(&mut socket, PORT, find).await.is_some() {
            client += 1;
            listen(&mut socket, client).await;
            http::finish(&mut socket).await;
        }
    }
}

/// Have the microphone record for the `client`-th client, send what it
/// hears, and log how it went.
async fn listen(socket: &mut TcpSocket<'_>, client: u32) {
    SAMPLES.clear();
    WANTED.store(client, Ordering::Release);
    let begun = Instant::now();
    // It never answers while there is no microphone.
    let format = async {
        loop {
            let (who, format) = FORMAT.wait().await;
            if who == client {
                break format;
            }
        }
    };
    let format = with_timeout(PATIENCE, format).await;
    let sent = match format {
        Ok(format) => send(socket, format).await,
        Err(_) => 0,
    };
    WANTED.store(0, Ordering::Release);
    let Ok(Format { rate, channels }) = format else {
        http::answer(
            socket,
            "503 Service Unavailable",
            "text/plain",
            b"No microphone\n",
        )
        .await;
        return;
    };
    info!(
        "sound, {channels} x {rate} Hz, for {} ms: sent {sent} bytes; {} ms lost, {} packets dropped",
        begun.elapsed().as_millis(),
        MISSED.load(Ordering::Relaxed),
        DROPPED.load(Ordering::Relaxed)
    );
}

/// Send the sound until the client goes or stalls, or none comes: the bytes
/// sent.
async fn send(socket: &mut TcpSocket<'_>, format: Format) -> u64 {
    let head = b"HTTP/1.0 200 OK\r\nCache-Control: no-store\r\nContent-Type: audio/wav\r\n\r\n";
    let wav = wav::header(format.rate, format.channels);
    let start = async { write_all(socket, head).await && write_all(socket, &wav).await };
    let mut sent = 0;
    if !matches!(with_timeout(PATIENCE, start).await, Ok(true)) {
        return sent;
    }
    let mut chunk = [0; CHUNK_BYTES];
    loop {
        let round = async {
            let mut len = 0;
            while let Some(rest) = chunk.get_mut(len..).filter(|rest| !rest.is_empty()) {
                len += SAMPLES.read(rest).await;
            }
            write_all(socket, &chunk).await
        };
        if !matches!(with_timeout(PATIENCE, round).await, Ok(true)) {
            return sent;
        }
        sent += CHUNK_BYTES as u64;
    }
}
