//! A USB headset on the board's high-speed OTG port, as a device: usb-audio's
//! function, answered through usb-function-embassy over esp-hal's DWC2
//! driver. It checks isochronous transfers both ways at high speed.
//!
//! The microphone sends a 1 kHz triangle wave. Every 10 s the console shows
//! which streams the host has open, how many packets and bytes the host sent
//! to the speaker, and how many packets went to the microphone and the
//! feedback endpoint: 10,000 each at 1 ms a packet. Printing a line stops the
//! loop for about 10 ms, so each costs about 10 packets each way.

#![no_std]
#![no_main]

use core::pin::pin;

use esp_backtrace as _;
use esp_hal::{
    main,
    time::Instant,
    usb::otg::{
        Usb,
        embassy_usb_device::{Config, Driver},
    },
};
use usb_audio::{FEEDBACK_IN, Headset, MICROPHONE_IN, SAMPLES_PER_PACKET, SPEAKER_OUT};
use usb_function::{
    EndpointInfo, Endpoints, Function, Reply, Setup, Speed, Status,
    setup::{SET_CONFIGURATION, TYPE_STANDARD},
    standard::{Descriptors, Standard},
};
use usb_function_embassy::{Port, State};

#[cfg(all(feature = "nano", feature = "wt99p4c5-s1"))]
compile_error!("pick one board feature, not both");
#[cfg(feature = "nano")]
use esp32p4_boards::nano::BOARD;
#[cfg(feature = "wt99p4c5-s1")]
use esp32p4_boards::wt99p4c5_s1::BOARD;
#[cfg(not(any(feature = "nano", feature = "wt99p4c5-s1")))]
compile_error!("pick a board: --features nano or --features wt99p4c5-s1");

esp_bootloader_esp_idf::esp_app_desc!();

/// embassy-time's clock, which the DWC2 driver times its handshakes with:
/// esp-hal's. The program polls without sleeping, so a wake-up need not be
/// scheduled.
struct Clock;

impl embassy_time_driver::Driver for Clock {
    fn now(&self) -> u64 {
        let micros = Instant::now().duration_since_epoch().as_micros();
        micros * embassy_time_driver::TICK_HZ / 1_000_000
    }

    fn schedule_wake(&self, _at: u64, _waker: &core::task::Waker) {}
}

embassy_time_driver::time_driver_impl!(static CLOCK: Clock = Clock);

/// pid.codes' vendor ID, and its product ID for tests.
const VENDOR: u16 = 0x1209;
const PRODUCT: u16 = 0x0001;
/// Not the CDC-ACM device that shares the test IDs, so Windows does not
/// reuse what it learned about that one.
const RELEASE: u16 = 0x0200;

/// A composite device: its class is in its interface association.
const DEVICE: [u8; 18] = {
    let [vendor_low, vendor_high] = VENDOR.to_le_bytes();
    let [product_low, product_high] = PRODUCT.to_le_bytes();
    let [release_low, release_high] = RELEASE.to_le_bytes();
    [
        18,
        1, // DEVICE
        0x00,
        0x02, // bcdUSB 2.00
        0xEF,
        0x02,
        0x01, // miscellaneous, common, interface association
        64,
        vendor_low,
        vendor_high,
        product_low,
        product_high,
        release_low,
        release_high,
        1, // iManufacturer
        2, // iProduct
        0, // iSerialNumber
        1, // bNumConfigurations
    ]
};

const QUALIFIER: [u8; 10] = [10, 6, 0x00, 0x02, 0xEF, 0x02, 0x01, 64, 1, 0];

const CONFIGURATION_BYTES: usize = 9 + usb_audio::DESCRIPTOR_BYTES;

/// The configuration: its header, then the headset's interfaces from 0.
#[expect(
    clippy::cast_possible_truncation,
    reason = "a const fn cannot use try_from; the length is 9 + 132 bytes"
)]
const fn configuration(high_speed: bool) -> [u8; CONFIGURATION_BYTES] {
    let mut bytes = [0; CONFIGURATION_BYTES];
    let [total_low, total_high] = (CONFIGURATION_BYTES as u16).to_le_bytes();
    let header = [
        9,
        2, // CONFIGURATION
        total_low,
        total_high,
        usb_audio::INTERFACES,
        1,    // bConfigurationValue
        0,    // iConfiguration
        0x80, // bus powered
        50,   // 100 mA
    ];
    let function = usb_audio::descriptors(0, high_speed);
    let mut at = 0;
    while at < header.len() {
        bytes[at] = header[at];
        at += 1;
    }
    while at < CONFIGURATION_BYTES {
        bytes[at] = function[at - header.len()];
        at += 1;
    }
    bytes
}

const FULL_SPEED: [u8; CONFIGURATION_BYTES] = configuration(false);
const HIGH_SPEED: [u8; CONFIGURATION_BYTES] = configuration(true);

const DESCRIPTORS: Descriptors<'static> = Descriptors {
    device: &DEVICE,
    qualifier: &QUALIFIER,
    full_speed: &FULL_SPEED,
    high_speed: &HIGH_SPEED,
    // The configuration enables no endpoint: each stream's come with its
    // alternate setting 1.
    full_speed_endpoints: &[],
    high_speed_endpoints: &[],
    strings: &["esp32p4-boards", "USB headset test"],
};

/// Chapter 9 and the headset, as one function.
struct Device {
    standard: Standard,
    headset: Headset,
    /// The endpoints the open streams enable, and how many.
    open: ([EndpointInfo; 3], usize),
}

impl Device {
    fn new() -> Self {
        Self {
            standard: Standard::new(),
            headset: Headset::new(0),
            open: ([usb_audio::endpoints(true)[0]; 3], 0),
        }
    }

    fn refresh(&mut self) {
        let high_speed = self.standard.speed() == Speed::High;
        self.open = self.headset.open_endpoints(high_speed);
    }
}

impl Function for Device {
    fn reset(&mut self) {
        self.standard.reset();
        self.headset.close();
        self.refresh();
    }

    fn set_speed(&mut self, speed: Speed) {
        self.standard.set_speed(speed);
    }

    fn setup(&mut self, setup: &Setup) -> Reply<'_> {
        let configured = self.standard.configuration() != 0;
        if let Some(reply) = self.headset.setup(setup, configured) {
            self.refresh();
            return reply;
        }
        if setup.kind() == TYPE_STANDARD && setup.request == SET_CONFIGURATION {
            self.headset.close();
            self.refresh();
        }
        self.standard.answer(setup, &DESCRIPTORS)
    }

    fn out_data(&mut self, data: &[u8]) -> Status {
        self.headset.out_data(data).unwrap_or(Status::Stall)
    }

    fn endpoints(&self) -> &[EndpointInfo] {
        if self.standard.configuration() == 0 {
            return &[];
        }
        let (endpoints, count) = &self.open;
        endpoints.get(..*count).unwrap_or_default()
    }
}

#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_possible_wrap,
    reason = "a const cannot use try_from; the values are below 48 and 8000"
)]
/// One packet of the microphone's 1 kHz triangle wave: a millisecond at
/// 48 kHz is one period.
const TONE: [u8; SAMPLES_PER_PACKET * 2] = {
    let mut bytes = [0; SAMPLES_PER_PACKET * 2];
    let mut sample = 0;
    while sample < SAMPLES_PER_PACKET {
        // Up for the first half, down for the second, +-8000.
        let half = SAMPLES_PER_PACKET as i32 / 2;
        let at = sample as i32;
        let level = if at < half { at } else { 2 * half - at };
        let value = (level * 32_000 / half - 16_000) / 2;
        let [low, high] = (value as i16).to_le_bytes();
        bytes[sample * 2] = low;
        bytes[sample * 2 + 1] = high;
        sample += 1;
    }
    bytes
};

/// What moved since the last report.
#[derive(Default)]
struct Counts {
    speaker_packets: u32,
    speaker_bytes: u32,
    microphone_packets: u32,
    feedback_packets: u32,
}

#[main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    log::info!("usb-headset {} on {}", env!("FIRMWARE_VERSION"), BOARD.name);

    // The driver's buffer for received OUT packets: the largest is 100.
    let mut out_buffer = [0; 1024];
    let driver = Driver::new(
        Usb::new_hs(peripherals.USB_HS),
        &mut out_buffer,
        Config::default(),
    );
    let state = State::<3, 2048>::new(usb_audio::endpoints(true));
    let mut pump = pin!(usb_function_embassy::run(driver, &state));
    let mut port = Port::new(&state);
    let mut device = Device::new();

    let mut counts = Counts::default();
    let mut report_start = Instant::now();
    let mut packet = [0; 128];
    loop {
        port.poll(pump.as_mut(), &mut device);
        move_audio(&mut port, &device, &mut counts, &mut packet);
        if report_start.elapsed().as_millis() >= 10_000 {
            report_start = Instant::now();
            report(&state, &device, &counts);
            counts = Counts::default();
        }
    }
}

fn move_audio<E: Endpoints>(
    port: &mut E,
    device: &Device,
    counts: &mut Counts,
    packet: &mut [u8; 128],
) {
    if device.headset.speaker_open() {
        while let Ok(Some(length)) = port.iso_read(SPEAKER_OUT, packet) {
            counts.speaker_packets += 1;
            counts.speaker_bytes += u32::try_from(length).unwrap_or(u32::MAX);
        }
        let speed = device.standard.speed();
        let (feedback, length) = usb_audio::feedback(speed, usb_audio::NOMINAL_FEEDBACK);
        let feedback = feedback.get(..length).unwrap_or_default();
        while port.iso_space(FEEDBACK_IN) > 0
            && matches!(port.iso_write(FEEDBACK_IN, feedback), Ok(true))
        {
            counts.feedback_packets += 1;
        }
    }
    if device.headset.microphone_open() {
        while port.iso_space(MICROPHONE_IN) > 0
            && matches!(port.iso_write(MICROPHONE_IN, &TONE), Ok(true))
        {
            counts.microphone_packets += 1;
        }
    }
}

fn report<const N: usize, const B: usize>(state: &State<N, B>, device: &Device, counts: &Counts) {
    log::info!(
        "{:?} config {} speaker {} mic {} | speaker {} pkt {} B | mic {} pkt | feedback {} pkt | allocated {}{}{}",
        device.standard.speed(),
        device.standard.configuration(),
        device.headset.speaker_open(),
        device.headset.microphone_open(),
        counts.speaker_packets,
        counts.speaker_bytes,
        counts.microphone_packets,
        counts.feedback_packets,
        u8::from(state.is_allocated(SPEAKER_OUT)),
        u8::from(state.is_allocated(FEEDBACK_IN)),
        u8::from(state.is_allocated(MICROPHONE_IN)),
    );
}
