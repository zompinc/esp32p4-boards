//! A UVC webcam on the high-speed port, its pictures served over HTTP to one
//! client at a time as a browser shows them:
//! `http://<address>:8080/<code>/<height>`, for 640x480 or 1920x1080.
//!
//! Nothing is encrypted: who sees the traffic sees the code and the
//! pictures. Any host can keep the one connection busy.
//!
//! The camera has the second core to itself, and the network the first. The
//! newest whole frame goes next: one that ends before the last was taken
//! replaces it. The log says how it went once the client leaves, since
//! a line takes the console 13 ms with interrupts off, most of the
//! isochronous queue. The queue and the frames are in PSRAM. `microphone`
//! has the camera's sound.

use core::fmt::Write;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_net::{Stack, tcp::TcpSocket};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal,
};
use embassy_time::{Duration, Instant, with_timeout};
use esp_hal::{
    peripherals::{CPU_CTRL, PSRAM, USB_HS},
    psram::{Psram, PsramConfig},
    system::Stack as CoreStack,
};
use esp32p4_boards::{
    exposure,
    usb_host::{self, PAGE_BYTES, Page, PortEvent},
};
use log::{error, info, warn};
use static_cell::ConstStaticCell;
use usb_host_driver::{
    host::{CONTROL_BYTES, Data, Error as HostError, Target},
    usb::{CONFIGURATION, Configuration, Setup},
    uvc::{self, Frames, Kind, Webcam},
};

use crate::{
    code::Code,
    http::{self, PATIENCE, write_all},
    microphone::Microphone,
};

/// How long a camera that did not work is left alone.
const RETRY: Duration = Duration::from_secs(10);
/// How often a camera that stays plugged in may not work before the USB
/// controller is started again.
const FAILURES: u32 = 2;
/// Where the pictures are served.
pub const PORT: u16 = 8080;
/// The frame sizes a client may ask for, by height.
const SIZES: [(u16, u16); 2] = [(640, 480), (1920, 1080)];
/// The address the program gives the camera.
const CAMERA_ADDRESS: u8 = 1;
/// The isochronous pool's pages: the most one stream takes, and what most
/// microphones do.
const POOL_PAGES: usize = 128 + 8;
/// A frame's: 1 MiB, over twice a 1920x1080 JPEG.
const FRAME_PAGES: usize = 256;
/// One is being read, one is ready and one is being sent.
const FRAMES: usize = 3;
/// The most bytes one interval brings: three 1024-byte transactions.
const PACKET_BYTES: usize = 3 * 1024;
/// A JPEG's first two bytes.
const JPEG_START: [u8; 2] = [0xFF, 0xD8];
static RX: ConstStaticCell<[u8; 2048]> = ConstStaticCell::new([0; 2048]);
static TX: ConstStaticCell<[u8; 32 * 1024]> = ConstStaticCell::new([0; 32 * 1024]);

/// A frame, and which one it is since the stream began.
struct Frame {
    bytes: &'static mut [u8],
    len: usize,
    number: u32,
}

/// What a stream came to.
#[derive(Clone, Copy, Default, Debug)]
struct Tally {
    /// Frames that came whole.
    whole: u32,
    /// Frames with a packet lost or marked in error, or too large.
    errors: u32,
    /// Whole frames that a newer one replaced before they were sent.
    replaced: u32,
    /// Intervals the USB driver lost.
    missed: u32,
}

// What the two cores share.

/// What the client wants: the height of the frames in the low half, and a
/// number in the high half that is another one for each client. 0 while there
/// is no client.
static WANTED: AtomicU32 = AtomicU32::new(0);
/// The newest whole frame, until it is sent.
static READY: Signal<CriticalSectionRawMutex, Frame> = Signal::new();
/// Frames whose memory nobody uses.
static FREE: Channel<CriticalSectionRawMutex, Frame, FRAMES> = Channel::new();
/// What the camera's side stopped doing, and what it came to.
static DONE: Signal<CriticalSectionRawMutex, (u32, Tally)> = Signal::new();

/// Counts the camera's side's turns, to show that it still runs.
static TURNS: AtomicU32 = AtomicU32::new(0);

static CAMERA_STACK: ConstStaticCell<CoreStack<{ 32 * 1024 }>> =
    ConstStaticCell::new(CoreStack::new());

fn give_back(frame: Frame) {
    // There is room for each.
    FREE.try_send(frame).ok();
}

/// The board has not the memory for a camera's pictures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NoMemory;

/// Start the camera's side on the second core. Call it once.
///
/// # Errors
///
/// [`NoMemory`] when the PSRAM did not come up: there is then no camera.
#[expect(unsafe_code, reason = "the PSRAM pool's promise")]
pub fn start(
    usb: USB_HS<'static>,
    psram: PSRAM<'static>,
    cpu: CPU_CTRL<'static>,
) -> Result<(), NoMemory> {
    // SAFETY: the programs use PSRAM for nothing else: no allocator.
    let pages = unsafe {
        usb_host::psram_pool(
            Psram::new(psram, PsramConfig::default()),
            POOL_PAGES + FRAMES * FRAME_PAGES,
        )
    };
    let Some((pool, frames)) = pages.split_at_checked(POOL_PAGES) else {
        return Err(NoMemory);
    };
    for pages in frames.as_chunks::<FRAME_PAGES>().0 {
        give_back(Frame {
            bytes: frame_memory(pages),
            len: 0,
            number: 0,
        });
    }
    esp_rtos::start_second_core(cpu, CAMERA_STACK.take(), move || {
        match usb_host::start(usb, pool) {
            Ok(usb) => camera(usb),
            Err(error) => error!("no camera: the USB controller: {error:?}"),
        }
        // The rest of the program goes on without one.
        loop {
            turn();
        }
    });
    Ok(())
}

/// How often the camera's side has come round: a number that no longer
/// changes means that it hangs. Finding out about a new camera can take it
/// some seconds.
#[must_use]
pub fn turns() -> u32 {
    TURNS.load(Ordering::Relaxed)
}

fn turn() {
    TURNS.fetch_add(1, Ordering::Relaxed);
}

/// `pages` as plain bytes.
#[expect(unsafe_code, reason = "a second use of the PSRAM pool's pages")]
#[expect(clippy::mut_from_ref, reason = "a `Page` is an `UnsafeCell`")]
fn frame_memory(pages: &'static [Page]) -> &'static mut [u8] {
    // SAFETY: `start` calls this once for each run of pages and hands them to
    // nothing else. A `Page` is bytes in an `UnsafeCell`, all initialized.
    unsafe {
        core::slice::from_raw_parts_mut(
            pages.as_ptr().cast::<u8>().cast_mut(),
            pages.len() * PAGE_BYTES,
        )
    }
}

/// Start the USB controller again, however often that takes.
fn restart(host: usb_host::Host<'static>) -> usb_host::Host<'static> {
    let mut parts = host.shutdown().unwrap_or_else(|parts| parts);
    loop {
        warn!("starting the USB controller again");
        parts = match usb_host::restart(parts) {
            Ok(host) => return host,
            Err((error, parts)) => {
                error!("the USB controller: {error:?}");
                parts
            }
        };
        let failed = Instant::now();
        while failed.elapsed() < RETRY {
            turn();
        }
    }
}

/// Wait for cameras, and stream each while a client wants it. It never
/// returns, and waits in a loop: the second core does nothing else.
fn camera(mut host: usb_host::Host<'static>) -> ! {
    info!("waiting for a camera");
    let mut tried = Instant::now();
    // The camera that is there is not asked about its exposure again.
    let mut spared = false;
    let mut failures = 0;
    loop {
        turn();
        if failures >= FAILURES {
            host = restart(host);
            failures = 0;
        }
        let usb = &mut host;
        let target = match usb_host::poll_port(usb) {
            // One that is there and did not work gets another chance: nobody
            // may be near to plug it in again.
            PortEvent::Quiet if usb.root_port().connected && tried.elapsed() >= RETRY => {
                usb_host::open_port(usb)
            }
            PortEvent::Quiet => continue,
            event => {
                spared = false;
                failures = 0;
                event
            }
        };
        let target = match target {
            PortEvent::Device(target) => target,
            other => {
                warn!("port: {other:?}");
                failures += 1;
                tried = Instant::now();
                continue;
            }
        };
        match Webcam::enumerate(usb, target, CAMERA_ADDRESS) {
            Ok(mut webcam) => {
                let mut bytes = [0; CONTROL_BYTES];
                let configuration = match configuration(usb, webcam.target(), &mut bytes) {
                    Ok(configuration) => configuration,
                    Err(error) => {
                        warn!("configuration: {error:?}");
                        &[]
                    }
                };
                if !spared && let Err(error) = expose(usb, &webcam, configuration) {
                    // It may still give a picture, unless the request itself
                    // was too much for it.
                    warn!("exposure: {error:?}");
                    spared = error != HostError::Stall;
                }
                let mut microphone = Microphone::find(configuration);
                info!(
                    "camera ready, {} a microphone",
                    if microphone.is_some() {
                        "with"
                    } else {
                        "without"
                    }
                );
                if serve_camera(usb, &mut webcam, &mut microphone) {
                    failures = FAILURES;
                }
                if let Some(microphone) = &mut microphone {
                    microphone.close(usb, webcam.target());
                }
                webcam.release(usb);
                warn!("the camera went, or stopped");
            }
            Err(error) => error!("enumerate: {error:?}"),
        }
        failures += 1;
        tried = Instant::now();
    }
}

/// The device's configuration descriptor, as much of it as `bytes` holds.
fn configuration<'a>(
    usb: &mut usb_host::Host<'static>,
    target: &Target,
    bytes: &'a mut [u8; CONTROL_BYTES],
) -> Result<&'a [u8], HostError> {
    // Its length first: some cameras never end an answer that is shorter
    // than what was asked for.
    let mut length = 9;
    for _ in 0..2 {
        let asked = u16::try_from(length).unwrap_or(9);
        let descriptor = Setup::get_descriptor(CONFIGURATION, 0, 0, asked);
        let part = bytes.get_mut(..length).unwrap_or_default();
        usb.control(target, &descriptor, Data::In(part))?;
        length = Configuration::total_length(bytes)
            .map_or(9, usize::from)
            .clamp(9, CONTROL_BYTES);
    }
    Ok(bytes.get(..length).unwrap_or_default())
}

/// Have the camera set its exposure time itself, if that is set by hand.
fn expose(
    usb: &mut usb_host::Host<'static>,
    webcam: &Webcam,
    configuration: &[u8],
) -> Result<(), HostError> {
    /// `GET_RES` of the mode: the ones there are.
    const GET_RES: u8 = 0x84;
    /// The mode's control selector.
    const MODE: u8 = 0x02;
    let target = webcam.target();
    let interface = webcam.camera.control;
    let Some(terminal) = exposure::terminal(configuration, interface) else {
        return Ok(());
    };
    // The driver's requests go to an interface. These are for a terminal of
    // it, in the index's high byte.
    let to_terminal = |setup: Setup| Setup {
        index: u16::from_le_bytes([interface, terminal]),
        ..setup
    };
    let get = to_terminal(uvc::get_cur(MODE, interface, 1));
    let modes = Setup {
        request: GET_RES,
        ..get
    };
    let (mut now, mut supported) = ([0], [0]);
    usb.control(target, &get, Data::In(&mut now))?;
    if !exposure::by_hand(now[0]) {
        return Ok(());
    }
    usb.control(target, &modes, Data::In(&mut supported))?;
    let Some(mode) = exposure::automatic(supported[0]) else {
        warn!("the exposure is set by hand, and the camera has no other way");
        return Ok(());
    };
    let set = to_terminal(uvc::set_cur(MODE, interface, 1));
    usb.control(target, &set, Data::Out(&[mode]))?;
    warn!("the exposure was set by hand: now automatic, mode {mode}");
    Ok(())
}

/// Whether the camera that was set up is still there.
fn attached(usb: &usb_host::Host<'static>) -> bool {
    let port = usb.root_port();
    port.connected && port.enabled && !port.changed
}

/// Stream for each client, until the camera goes or gives no pictures, or
/// its microphone's failure shows that it no longer works while nobody
/// watches: whether the USB controller is to start again at once.
fn serve_camera(
    usb: &mut usb_host::Host<'static>,
    webcam: &mut Webcam,
    microphone: &mut Option<Microphone>,
) -> bool {
    while attached(usb) {
        turn();
        let wanted = WANTED.load(Ordering::Acquire);
        if wanted == 0 {
            if let Some(microphone) = microphone {
                // One that never worked is no reason to stop, unless nothing
                // of the camera answers.
                if microphone.turn(usb, webcam.target())
                    && (microphone.broke()
                        || configuration(usb, webcam.target(), &mut [0; CONTROL_BYTES]).is_err())
                {
                    return true;
                }
                if microphone.is_open()
                    && let Err(error) = usb.service(|_| {})
                {
                    error!("service: {error:?}");
                    return false;
                }
            }
            continue;
        }
        let begun = Instant::now();
        let came = stream(usb, webcam, microphone, wanted);
        // `send` gives up after as long without a frame.
        let long = begun.elapsed() + Duration::from_secs(1) >= PATIENCE;
        let stuck = came.is_none_or(|tally| tally.whole == 0 && long);
        DONE.signal((wanted, came.unwrap_or_default()));
        // The client's side answers by wanting nothing, or something else.
        while WANTED.load(Ordering::Acquire) == wanted {
            turn();
            core::hint::spin_loop();
        }
        if stuck {
            return false;
        }
    }
    false
}

/// Read what is `wanted` until it is not any more or the camera goes. `None`
/// when the camera does not answer.
fn stream(
    usb: &mut usb_host::Host<'static>,
    webcam: &mut Webcam,
    microphone: &mut Option<Microphone>,
    wanted: u32,
) -> Option<Tally> {
    let target = *webcam.target();
    let mut tally = Some(Tally::default());
    // Gives back the buffers of a stream that was slow to stop.
    if let Err(error) = usb.service(|_| {}) {
        error!("service: {error:?}");
    }
    let height = wanted & 0xFFFF;
    let format = SIZES
        .into_iter()
        .find(|size| u32::from(size.1) == height)
        .and_then(|(width, height)| webcam.camera.frame(Kind::Mjpeg, width, height));
    if let Some(format) = format {
        match webcam.start(usb, &format) {
            Ok(streaming) => tally = Some(read(usb, streaming.iso, &target, microphone, wanted)),
            Err(error) => {
                error!("MJPEG {height} high: {error:?}");
                if matches!(error, uvc::Error::Host(_) | uvc::Error::Probe) {
                    tally = None;
                }
            }
        }
        webcam.stop(usb);
    } else {
        warn!("the camera has no MJPEG {height} high");
    }
    tally
}

fn read(
    usb: &mut usb_host::Host<'static>,
    iso: usize,
    target: &Target,
    microphone: &mut Option<Microphone>,
    wanted: u32,
) -> Tally {
    let Some(mut assembly) = Assembly::new() else {
        error!("no memory for a frame");
        return Tally::default();
    };
    let mut frames = Frames::new();
    let mut packet = [0; PACKET_BYTES];
    let first_missed = usb.iso_missed(iso);
    let mut missed = first_missed;
    while WANTED.load(Ordering::Acquire) == wanted && attached(usb) {
        turn();
        if let Some(microphone) = microphone {
            microphone.turn(usb, target);
        }
        let Some(len) = usb.iso_read(iso, &mut packet) else {
            // Caught up: the driver takes what finished.
            if let Err(error) = usb.service(|_| {}) {
                error!("service: {error:?}");
                break;
            }
            continue;
        };
        // An interval missed spoils the frame it fell in.
        let now_missed = usb.iso_missed(iso);
        if now_missed != missed {
            missed = now_missed;
            frames.lost();
        }
        let payload = frames.push(packet.get(..len).unwrap_or_default());
        if let Some(ended) = payload.before {
            assembly.end(ended.error);
        }
        assembly.add(payload.data);
        if let Some(ended) = payload.ended {
            assembly.end(ended.error);
        }
    }
    assembly.tally.missed = missed.wrapping_sub(first_missed);
    give_back(assembly.frame);
    assembly.tally
}

/// The frame being put together.
struct Assembly {
    frame: Frame,
    /// Whether it outgrew its memory.
    too_large: bool,
    number: u32,
    tally: Tally,
}

impl Assembly {
    fn new() -> Option<Self> {
        let mut frame = FREE.try_receive().ok()?;
        frame.len = 0;
        Some(Self {
            frame,
            too_large: false,
            number: 0,
            tally: Tally::default(),
        })
    }

    fn add(&mut self, data: &[u8]) {
        let end = self.frame.len + data.len();
        if let Some(to) = self.frame.bytes.get_mut(self.frame.len..end) {
            to.copy_from_slice(data);
            self.frame.len = end;
        } else {
            self.too_large = true;
        }
    }

    /// The frame ended: offer it, if it is whole, and start on the next.
    fn end(&mut self, error: bool) {
        let whole = !error
            && !self.too_large
            && self.frame.bytes[..self.frame.len].starts_with(&JPEG_START);
        self.number += 1;
        if whole {
            self.tally.whole += 1;
            // One frame is here, one is ready and one is being sent at
            // most, so if none was waiting one is free.
            let next = READY.try_take();
            if next.is_some() {
                self.tally.replaced += 1;
            }
            if let Some(next) = next.or_else(|| FREE.try_receive().ok()) {
                self.frame.number = self.number;
                READY.signal(core::mem::replace(&mut self.frame, next));
            }
        } else {
            self.tally.errors += 1;
        }
        self.frame.len = 0;
        self.too_large = false;
    }
}

/// Serve one client after another on [`PORT`], for ever. Call it once.
pub async fn serve(stack: Stack<'static>, code: Code) {
    let (rx, tx) = (RX.take(), TX.take());
    let mut client = 0;
    loop {
        let mut socket = TcpSocket::new(stack, rx, tx);
        if let Some(size) = http::client(&mut socket, PORT, |path| size(path, code)).await {
            client += 1;
            stream_to(&mut socket, size, client).await;
            http::finish(&mut socket).await;
        }
    }
}

/// [`serve`] as a task of its own.
#[embassy_executor::task]
pub async fn served(stack: Stack<'static>, code: Code) {
    serve(stack, code).await;
}

/// Have the camera stream for the `client`-th client, send its frames, and
/// log how it went.
async fn stream_to(socket: &mut TcpSocket<'_>, size: (u16, u16), client: u32) {
    // What an earlier stream left when its end came late.
    if let Some(frame) = READY.try_take() {
        give_back(frame);
    }
    let wanted = (client << 16) | u32::from(size.1);
    WANTED.store(wanted, Ordering::Release);
    let begun = Instant::now();
    let (sent, bytes) = send(socket).await;
    let ms = begun.elapsed().as_millis().max(1);
    WANTED.store(0, Ordering::Release);
    // It never answers while there is no camera.
    let done = async {
        loop {
            let (what, tally) = DONE.wait().await;
            if what == wanted {
                break tally;
            }
        }
    };
    let tally = with_timeout(PATIENCE, done).await;
    if let Some(frame) = READY.try_take() {
        give_back(frame);
    }
    info!(
        "{}x{} for {ms} ms: sent {sent} frames, {} kbit/s; {tally:?}",
        size.0,
        size.1,
        bytes * 8 / ms,
    );
}

/// The size `path` asks for, if it has the code and a size there is.
fn size(path: &str, code: Code) -> Option<(u16, u16)> {
    let (given, height) = path.strip_prefix('/')?.split_once('/')?;
    let height: u16 = height.parse().ok()?;
    code.is(given)
        .then(|| SIZES.into_iter().find(|size| size.1 == height))
        .flatten()
}

/// Send each newest frame until the client goes or stalls, or no frame
/// comes: the frames sent and their bytes.
async fn send(socket: &mut TcpSocket<'_>) -> (u32, u64) {
    let (mut sent, mut bytes) = (0, 0);
    let start = b"HTTP/1.0 200 OK\r\nCache-Control: no-store\r\n\
        Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
    if !matches!(
        with_timeout(PATIENCE, write_all(socket, start)).await,
        Ok(true)
    ) {
        return (sent, bytes);
    }
    while let Ok(frame) = with_timeout(PATIENCE, READY.wait()).await {
        let mut head = heapless::String::<128>::new();
        let written = write!(
            head,
            "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {}\r\nX-Frame: {}\r\n\r\n",
            frame.len, frame.number
        );
        let took = with_timeout(PATIENCE, async {
            written.is_ok()
                && write_all(socket, head.as_bytes()).await
                && write_all(socket, frame.bytes.get(..frame.len).unwrap_or_default()).await
                && write_all(socket, b"\r\n").await
        })
        .await;
        let len = frame.len as u64;
        give_back(frame);
        if !matches!(took, Ok(true)) {
            break;
        }
        sent += 1;
        bytes += len;
    }
    (sent, bytes)
}
