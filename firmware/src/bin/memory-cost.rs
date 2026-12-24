//! Times what a DMA driver's memory accesses cost on the ESP32-P4: a cache
//! writeback and an invalidate of one line, a word read and write of
//! uncached RAM, and of cached RAM, each a thousand times; and the CPU
//! clock, from its cycle counter.

#![no_std]
#![no_main]
#![allow(unsafe_code, reason = "volatile accesses to the statics being timed")]

use core::cell::UnsafeCell;

use esp_backtrace as _;
use esp_hal::{dma::aligned::DmaAlignedRef, main, time::Instant};
use log::info;

#[cfg(feature = "nano")]
use esp32p4_boards::nano::BOARD;
#[cfg(feature = "wt99p4c5-s1")]
use esp32p4_boards::wt99p4c5_s1::BOARD;

esp_bootloader_esp_idf::esp_app_desc!();

const TIMES: u32 = 1000;

#[repr(C, align(128))]
struct Lines(UnsafeCell<[u32; 64]>);

// SAFETY: only this program's one thread touches it.
unsafe impl Sync for Lines {}

// SAFETY: zero bytes are a valid `Lines`.
unsafe impl bytemuck::Zeroable for Lines {}

#[repr(C, align(4096))]
struct Page(UnsafeCell<[u32; 1024]>);

// SAFETY: as `Lines`.
unsafe impl Sync for Page {}

static PAGE: Page = Page(UnsafeCell::new([0; 1024]));
static CACHED: Lines = Lines(UnsafeCell::new([0; 64]));
#[esp_hal::ram(unstable(uncached, zeroed))]
static UNCACHED: Lines = Lines(UnsafeCell::new([0; 64]));

/// Nanoseconds one of `TIMES` runs of `f` took.
fn time(name: &str, mut f: impl FnMut(u32)) {
    let start = Instant::now();
    for i in 0..TIMES {
        f(i);
    }
    let nanos = start.elapsed().as_micros() * 1000 / u64::from(TIMES);
    info!("{name}: {nanos} ns");
}

#[main]
fn main() -> ! {
    // esp-hal starts the ESP32-P4 at 100 MHz; USB streams need all 400.
    let peripherals =
        esp_hal::init(esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()));
    esp_log::init_uart!(peripherals);
    info!("memory-cost {} on {}", env!("FIRMWARE_VERSION"), BOARD.name);
    let cached = CACHED.0.get().cast::<u32>();
    let uncached = UNCACHED.0.get().cast::<u32>();
    // SAFETY: both statics are 256 bytes, 128-aligned, of `UnsafeCell`s.
    let line = unsafe {
        DmaAlignedRef::new_unchecked(&*core::ptr::slice_from_raw_parts(
            CACHED.0.get().cast::<UnsafeCell<u8>>(),
            128,
        ))
    };
    let cycles = || {
        let c: usize;
        // SAFETY: reads the cycle counter CSR, nothing else.
        unsafe { core::arch::asm!("csrr {0}, mcycle", out(reg) c) };
        c
    };
    let (c0, t0) = (cycles(), Instant::now());
    while t0.elapsed().as_millis() < 100 {}
    let mhz = (cycles().wrapping_sub(c0)) as u64 / t0.elapsed().as_micros();
    info!("CPU: {mhz} cycles a microsecond");
    time("nothing", |_| {});
    time("Instant::now", |_| {
        let _ = core::hint::black_box(Instant::now());
    });
    // SAFETY: in bounds, aligned words of the statics.
    time("cached read", |i| unsafe {
        core::hint::black_box(cached.add((i % 64) as usize).read_volatile());
    });
    time("cached write", |i| unsafe {
        cached.add((i % 64) as usize).write_volatile(i);
    });
    time("uncached read", |i| unsafe {
        core::hint::black_box(uncached.add((i % 64) as usize).read_volatile());
    });
    time("uncached write", |i| unsafe {
        uncached.add((i % 64) as usize).write_volatile(i);
    });
    time("writeback 128 bytes", |_| line.writeback());
    time("invalidate 128 bytes", |_| line.invalidate());
    // SAFETY: inside `PAGE`, of `UnsafeCell`s.
    let packet = unsafe {
        DmaAlignedRef::new_unchecked(&*core::ptr::slice_from_raw_parts(
            PAGE.0.get().cast::<UnsafeCell<u8>>(),
            3072,
        ))
    };
    time("writeback 3072 bytes", |_| packet.writeback());
    time("invalidate 3072 bytes", |_| packet.invalidate());
    info!("done");
    loop {
        core::hint::spin_loop();
    }
}
