//! Reads a UVC webcam on the ESP32-P4-NANO's high-speed port and sends its
//! frames over Ethernet at the same time, to see whether the board keeps up.
//!
//! One client at a time gets them over HTTP, as a browser shows them:
//! `http://<address>:8080/<code>/<height>`, for 640x480 or 1920x1080. The
//! code is new each start and the console shows it, so that the camera is not
//! open to all of the network. For a network you trust: nothing is encrypted,
//! so who sees the traffic sees the code and the pictures, any host can keep
//! the one connection busy, and `network` says how one can stop the board.
//!
//! The camera has the second core to itself, and the network the first. The
//! newest whole frame goes next: one that ends before the last was taken
//! replaces it. The log says how it went once the client leaves, since
//! a line takes the console 13 ms with interrupts off, most of the
//! isochronous queue. The queue and the frames are in PSRAM.

#![no_std]
#![no_main]

use core::fmt::Write;
use core::sync::atomic::{AtomicU16, Ordering};

use embassy_executor::Spawner;
use embassy_net::{Stack, tcp::TcpSocket};
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal,
};
use embassy_time::{Duration, Instant, with_timeout};
use esp_backtrace as _;
use esp_hal::{
    delay::Delay,
    psram::{Psram, PsramConfig},
    rng::{Trng, TrngSource},
    system::Stack as CoreStack,
    timer::timg::TimerGroup,
};
use esp32p4_boards::usb_host::{self, PAGE_BYTES, Page, PortEvent};
use esp32p4_boards_firmware::{banner, ethernet_pins, host, init, network};
use log::{error, info, warn};
use static_cell::ConstStaticCell;
use usb_host_driver::uvc::{Frames, Kind, Webcam};

esp_bootloader_esp_idf::esp_app_desc!();

const PORT: u16 = 8080;
/// The frame sizes a client may ask for, by height.
const SIZES: [(u16, u16); 2] = [(640, 480), (1920, 1080)];
/// How long a client may take to ask, to take one frame, and to go.
const PATIENCE: Duration = Duration::from_secs(5);
/// The address the program gives the camera.
const CAMERA_ADDRESS: u8 = 1;
/// The isochronous pool's pages.
const POOL_PAGES: usize = 128;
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

/// The height of the frames the client wants; 0 while there is no client.
static WANTED: AtomicU16 = AtomicU16::new(0);
/// The newest whole frame, until it is sent.
static READY: Signal<CriticalSectionRawMutex, Frame> = Signal::new();
/// Frames whose memory nobody uses.
static FREE: Channel<CriticalSectionRawMutex, Frame, FRAMES> = Channel::new();
/// The camera's side stopped, and what its stream came to.
static DONE: Signal<CriticalSectionRawMutex, Tally> = Signal::new();

static CAMERA_STACK: ConstStaticCell<CoreStack<{ 32 * 1024 }>> =
    ConstStaticCell::new(CoreStack::new());

fn give_back(frame: Frame) {
    // There is room for each.
    FREE.try_send(frame).ok();
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let peripherals = init();
    esp_log::init_uart!(peripherals);
    banner("webcam-stream-probe");
    esp_rtos::start(TimerGroup::new(peripherals.TIMG0).timer0);

    #[expect(unsafe_code, reason = "the PSRAM pool's promise")]
    // SAFETY: this program uses PSRAM for nothing else: no allocator.
    let pages = unsafe {
        usb_host::psram_pool(
            Psram::new(peripherals.PSRAM, PsramConfig::default()),
            POOL_PAGES + FRAMES * FRAME_PAGES,
        )
    };
    let Some((pool, frames)) = pages.split_at_checked(POOL_PAGES) else {
        panic!("PSRAM: only {} pages", pages.len());
    };
    for pages in frames.as_chunks::<FRAME_PAGES>().0 {
        give_back(Frame {
            bytes: frame_memory(pages),
            len: 0,
            number: 0,
        });
    }

    let usb = peripherals.USB_HS;
    esp_rtos::start_second_core(peripherals.CPU_CTRL, CAMERA_STACK.take(), move || {
        camera(&mut host(usb, pool));
    });
    // Without this source the generator is only pseudo-random, and the IP
    // stack shows the network what it drew.
    let source = TrngSource::new(peripherals.RNG, peripherals.ADC1);
    let code = match Trng::try_new() {
        Ok(random) => gather(&random),
        Err(error) => panic!("random numbers: {error:?}"),
    };
    let stack = network::start(spawner, peripherals.ETH, ethernet_pins!(peripherals));
    drop(source);
    info!("once there is an address: http://<address>:{PORT}/{code:08x}/480, or /1080");
    serve(stack, code).await;
}

/// A random word, from many: the generator starts with little or no noise
/// from the source, and gives words faster than noise comes in.
fn gather(random: &Trng) -> u32 {
    let delay = Delay::new();
    delay.delay_millis(10);
    (0..64).fold(0, |word: u32, _| {
        delay.delay_micros(100);
        word.rotate_left(1) ^ random.random()
    })
}

/// `pages` as plain bytes.
#[expect(unsafe_code, reason = "a second use of the PSRAM pool's pages")]
#[expect(clippy::mut_from_ref, reason = "a `Page` is an `UnsafeCell`")]
fn frame_memory(pages: &'static [Page]) -> &'static mut [u8] {
    // SAFETY: `main` calls this once for each run of pages and hands them to
    // nothing else. A `Page` is bytes in an `UnsafeCell`, all initialized.
    unsafe {
        core::slice::from_raw_parts_mut(
            pages.as_ptr().cast::<u8>().cast_mut(),
            pages.len() * PAGE_BYTES,
        )
    }
}

/// Wait for cameras, and stream each while a client wants it. It never
/// returns, and waits in a loop: the second core does nothing else.
fn camera(usb: &mut usb_host::Host<'static>) {
    info!("waiting for a camera");
    loop {
        match usb_host::poll_port(usb) {
            PortEvent::Quiet => {}
            PortEvent::Device(target) => match Webcam::enumerate(usb, target, CAMERA_ADDRESS) {
                Ok(mut webcam) => {
                    info!("camera ready");
                    while usb.root_port().connected {
                        let height = WANTED.load(Ordering::Acquire);
                        if height != 0 {
                            DONE.signal(stream(usb, &mut webcam, height));
                            // The client's side answers by wanting nothing.
                            while WANTED.load(Ordering::Acquire) == height {
                                core::hint::spin_loop();
                            }
                        }
                    }
                    webcam.release(usb);
                }
                Err(error) => error!("enumerate: {error:?}"),
            },
            other => warn!("port: {other:?}"),
        }
    }
}

/// Read frames `height` high until nobody wants them or the camera goes.
fn stream(usb: &mut usb_host::Host<'static>, webcam: &mut Webcam, height: u16) -> Tally {
    let mut tally = Tally::default();
    let format = SIZES
        .into_iter()
        .find(|size| size.1 == height)
        .and_then(|(width, height)| webcam.camera.frame(Kind::Mjpeg, width, height));
    if let Some(format) = format {
        match webcam.start(usb, &format) {
            Ok(streaming) => tally = read(usb, streaming.iso, height),
            Err(error) => error!("MJPEG {height} high: {error:?}"),
        }
        webcam.stop(usb);
    } else {
        warn!("the camera has no MJPEG {height} high");
    }
    tally
}

fn read(usb: &mut usb_host::Host<'static>, iso: usize, height: u16) -> Tally {
    let Some(mut assembly) = Assembly::new() else {
        error!("no memory for a frame");
        return Tally::default();
    };
    let mut frames = Frames::new();
    let mut packet = [0; PACKET_BYTES];
    let first_missed = usb.iso_missed(iso);
    let mut missed = first_missed;
    while WANTED.load(Ordering::Acquire) == height && usb.root_port().connected {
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

/// Serve one client after another.
async fn serve(stack: Stack<'static>, code: u32) {
    let (rx, tx) = (RX.take(), TX.take());
    loop {
        let mut socket = TcpSocket::new(stack, rx, tx);
        socket.set_timeout(Some(PATIENCE));
        // A frame's end would otherwise wait for the client's next ACK.
        socket.set_nagle_enabled(false);
        if let Err(error) = socket.accept(PORT).await {
            warn!("accept: {error:?}");
            continue;
        }
        match with_timeout(PATIENCE, request(&mut socket, code)).await {
            Ok(Some(size)) => {
                DONE.reset();
                WANTED.store(size.1, Ordering::Release);
                let begun = Instant::now();
                let (sent, bytes) = send(&mut socket).await;
                let ms = begun.elapsed().as_millis().max(1);
                WANTED.store(0, Ordering::Release);
                // It never answers while there is no camera.
                let tally = with_timeout(PATIENCE, DONE.wait()).await;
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
            Ok(None) => {
                let answer = b"HTTP/1.0 404 Not Found\r\nContent-Length: 0\r\n\r\n";
                // Whether it arrives is the client's concern.
                with_timeout(PATIENCE, write_all(&mut socket, answer))
                    .await
                    .ok();
            }
            Err(_) => {}
        }
        socket.close();
        // Dropped whatever its state, so that no client holds the port.
        with_timeout(PATIENCE, socket.flush()).await.ok();
    }
}

/// The size asked for, if the request has the code and a size there is.
async fn request(socket: &mut TcpSocket<'_>, code: u32) -> Option<(u16, u16)> {
    let mut line = [0; 128];
    let mut len = 0;
    while !line.get(..len)?.contains(&b'\n') {
        match socket.read(line.get_mut(len..)?).await {
            Ok(0) | Err(_) => return None,
            Ok(read) => len += read,
        }
    }
    let path = core::str::from_utf8(line.get(..len)?)
        .ok()?
        .strip_prefix("GET /")?
        .split(' ')
        .next()?;
    let (given, height) = path.split_once('/')?;
    let height: u16 = height.parse().ok()?;
    (given.len() == 8 && u32::from_str_radix(given, 16) == Ok(code))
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

/// Whether the client took all of `bytes`.
async fn write_all(socket: &mut TcpSocket<'_>, mut bytes: &[u8]) -> bool {
    while !bytes.is_empty() {
        match socket.write(bytes).await {
            Ok(written) if written > 0 => bytes = bytes.get(written..).unwrap_or_default(),
            _ => return false,
        }
    }
    true
}
