//! A boot-protocol keyboard read through an interrupt pipe: its key
//! presses and releases in order, the text they typed, and any key pressed
//! twice without a release between or released without a press.

use esp_hal::time::Instant;
use log::{error, info};
use usb_host_driver::{
    host::{Data, Endpoint, Host, Packet, Target, read_configuration, set_configuration},
    usb::{Configuration, Setup},
};

/// How long a keyboard is read.
pub const SECONDS: u64 = 60;
/// The most key events kept.
const EVENTS: usize = 1024;

/// One key going down or up, and when.
#[derive(Clone, Copy, Default)]
struct Event {
    millis: u32,
    usage: u8,
    down: bool,
}

/// A boot keyboard, set up, its interrupt pipe open.
pub struct Keyboard {
    target: Target,
    /// Its interrupt IN pipe, as the host numbers it.
    pub pipe: usize,
}

/// Read the keyboard at `target`, in its default state, for [`SECONDS`]:
/// give it `address`, read its whole configuration, set it up and log its
/// key events. A device that is not a boot keyboard is left after its
/// configuration is read.
pub fn run<H: Host>(host: &mut H, target: Target, address: u8) {
    let Some(keyboard) = open(host, target, address) else {
        return;
    };
    info!("type now, {SECONDS} s");
    let mut keys = Keys::new(keyboard.pipe);
    while keys.millis() < SECONDS * 1000 {
        if let Err(error) = host.service(|packet| keys.take(&packet)) {
            error!("service: {error:?}");
            break;
        }
        keys.check(host);
    }
    keyboard.close(host);
    keys.report();
}

/// Give the device at `target` `address`, read its whole configuration
/// and, if it is a boot keyboard, set it up and open its interrupt pipe.
pub fn open<H: Host>(host: &mut H, mut target: Target, address: u8) -> Option<Keyboard> {
    let mut config = [0_u8; 256];
    let mut start = [0_u8; 8];
    let first = host.control(
        &target,
        &Setup::get_descriptor(1, 0, 0, 8),
        Data::In(&mut start),
    );
    info!(
        "device at {:?} speed; first 8 bytes of its descriptor: {first:?} {start:02x?}",
        target.speed
    );
    let bytes = match read_configuration(host, &mut target, address, &mut config) {
        Ok(bytes) => bytes,
        Err(error) => {
            error!("configuration: {error:?}");
            host.release(&target);
            return None;
        }
    };
    info!("configuration: {} bytes", bytes.len());
    let Some(parsed) = Configuration::parse(bytes) else {
        error!("configuration: unparsable");
        return None;
    };
    let Some(keyboard) = parsed
        .interfaces()
        .iter()
        .find(|i| i.class == 3 && i.subclass == 1 && i.protocol == 1)
        .copied()
    else {
        info!("not a boot keyboard");
        return None;
    };
    let Some((endpoint, max_packet)) = keyboard.interrupt_in else {
        error!("keyboard interface has no interrupt IN endpoint");
        return None;
    };
    let setup = set_configuration(host, &target, bytes)
        .and_then(|()| {
            host.control(
                &target,
                &Setup::set_boot_protocol(keyboard.number),
                Data::None,
            )
        })
        .and_then(|_| {
            host.control(
                &target,
                &Setup::set_idle_forever(keyboard.number),
                Data::None,
            )
        });
    if let Err(error) = setup {
        error!("set up: {error:?}");
        return None;
    }
    let pipe = match host.open_pipe(
        &target,
        &Endpoint {
            number: endpoint & 0x0f,
            max_packet,
            interval: keyboard.interval,
        },
    ) {
        Ok(pipe) => pipe,
        Err(error) => {
            error!("open_pipe: {error:?}");
            return None;
        }
    };
    info!(
        "keyboard on interface {}, endpoint {endpoint:#04x}, {max_packet} bytes every {}",
        keyboard.number, keyboard.interval
    );
    Some(Keyboard { target, pipe })
}

impl Keyboard {
    /// Close the pipe and release the keyboard.
    pub fn close<H: Host>(self, host: &mut H) {
        host.close_pipe(self.pipe);
        host.release(&self.target);
    }
}

/// The key events one pipe brought, from when it was made.
pub struct Keys {
    pipe: usize,
    events: [Event; EVENTS],
    count: usize,
    reports: u32,
    held: [u8; 6],
    stopped: Option<u32>,
    begun: Instant,
}

impl Keys {
    /// Nothing yet from `pipe`.
    #[must_use]
    pub fn new(pipe: usize) -> Self {
        Self {
            pipe,
            events: [Event::default(); EVENTS],
            count: 0,
            reports: 0,
            held: [0; 6],
            stopped: None,
            begun: Instant::now(),
        }
    }

    /// Milliseconds since it was made.
    #[must_use]
    pub fn millis(&self) -> u64 {
        self.begun.elapsed().as_millis()
    }

    /// Note the key changes a report from the service brought, if it is
    /// this pipe's.
    pub fn take(&mut self, packet: &Packet) {
        if packet.pipe != self.pipe {
            return;
        }
        self.reports += 1;
        let millis = u32::try_from(self.millis()).unwrap_or(u32::MAX);
        let report = packet.bytes.get(..packet.len).unwrap_or_default();
        let now: [u8; 6] = core::array::from_fn(|i| report.get(2 + i).copied().unwrap_or(0));
        let held = self.held;
        for &usage in held.iter().filter(|&&u| u > 3 && !now.contains(&u)) {
            self.note(millis, usage, false);
        }
        for &usage in now.iter().filter(|&&u| u > 3 && !held.contains(&u)) {
            self.note(millis, usage, true);
        }
        self.held = now;
    }

    fn note(&mut self, millis: u32, usage: u8, down: bool) {
        if let Some(slot) = self.events.get_mut(self.count) {
            *slot = Event {
                millis,
                usage,
                down,
            };
            self.count += 1;
        }
    }

    /// Note when the pipe first stopped.
    pub fn check<H: Host>(&mut self, host: &H) {
        if self.stopped.is_none() && host.pipe_stopped(self.pipe) {
            self.stopped = Some(u32::try_from(self.millis()).unwrap_or(u32::MAX));
        }
    }

    /// Log the events, the text and what is out of order.
    pub fn report(&self) {
        report(&self.events[..self.count], self.reports, self.stopped);
    }
}

/// Log the events, the text and what is out of order.
fn report(events: &[Event], reports: u32, stopped: Option<u32>) {
    let mut down = [false; 256];
    let (mut presses, mut releases, mut doubled, mut orphan) = (0, 0, 0, 0);
    let mut text = [0_u8; 256];
    let mut len = 0;
    for event in events {
        let key = usize::from(event.usage);
        if event.down {
            presses += 1;
            if down[key] {
                doubled += 1;
            }
            if let (Some(slot), Some(c)) = (text.get_mut(len), letter(event.usage)) {
                *slot = c;
                len += 1;
            }
        } else {
            releases += 1;
            if !down[key] {
                orphan += 1;
            }
        }
        down[key] = event.down;
        info!(
            "{:6} ms {} {:#04x} {}",
            event.millis,
            if event.down { "down" } else { "up  " },
            event.usage,
            letter(event.usage).map_or('?', char::from)
        );
    }
    let still = down.iter().filter(|&&d| d).count();
    info!(
        "typed: {}",
        core::str::from_utf8(&text[..len]).unwrap_or("?")
    );
    info!(
        "{reports} reports; {presses} presses, {releases} releases; pressed twice {doubled}, released unpressed {orphan}, still down {still}; pipe stopped {stopped:?}"
    );
}

/// The character a boot-keyboard usage types, unshifted.
fn letter(usage: u8) -> Option<u8> {
    match usage {
        0x04..=0x1d => Some(b'a' + usage - 0x04),
        0x1e..=0x26 => Some(b'1' + usage - 0x1e),
        0x27 => Some(b'0'),
        0x28 => Some(b'|'),
        0x2c => Some(b' '),
        0x2d => Some(b'-'),
        0x36 => Some(b','),
        0x37 => Some(b'.'),
        _ => None,
    }
}
