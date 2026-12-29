//! The high-speed OTG controller as a USB host: what usb-drivers'
//! `usb_host::dwc2` driver needs from the chip.
//!
//! [`parts`] switches the controller's PHY to host mode and hands back its
//! [`Registers`], the memory it walks ([`Memory`]) and a [`Clock`], for
//! `usb_host::dwc2::Controller::start`.
//!
//! # The memory
//!
//! The driver wants [`dwc2::BASE_AREA_BYTES`]: first
//! [`dwc2::DESCRIPTOR_BYTES`] that the processor does not cache, then buffers
//! that it may; then, for isochronous endpoints, a pool of up to a megabyte,
//! which the program hands [`parts`] as [`Page`]s. The ESP32-P4
//! caches its internal RAM in the L1 data cache, and reaches the same RAM
//! uncached `0x4000_0000` higher (esp-hal's `#[ram(unstable(uncached))]`). The
//! controller reads and writes physical RAM. So the descriptor pages are
//! `uncached` statics, which the controller reaches at their address less
//! `0x4000_0000`, and the buffer pages are ordinary statics, written back and
//! invalidated through the cache as the driver asks, as are the pool's.
//!
//! Each page is 4 KiB and 4 KiB aligned, as the driver checks. The regions
//! need not touch: no buffer crosses a page.

#![expect(unsafe_code, reason = "registers, and memory the controller shares")]

use core::cell::UnsafeCell;
use core::ops::Range;
use core::sync::atomic::{AtomicBool, Ordering};

use esp_hal::dma::aligned::DmaAlignedRef;
use esp_hal::peripherals::{HP_SYS, LP_AON_CLKRST, LP_SYS, USB_HS};
use esp_hal::psram::Psram;
use esp_hal::time::{Duration, Instant};
use esp_hal::usb::otg::Usb;
use usb_host::dwc2;

use crate::cache_lines::{CACHE_LINE, PSRAM, lines_in, pool_line};
use usb_host::host::{Error as HostError, Host as HostTrait, Place, RootReset, Target};
use usb_host::{Clock as HostClock, Dma, Parts, Registers as HostRegisters};

/// The controller's registers, below its FIFOs at `0x1000`.
const REGISTER_BYTES: u32 = 0x1000;
/// The high-speed UTMI PHY's registers.
const USB_UTMI: usize = 0x5009_C000;
/// How far above physical RAM the processor's uncached alias of it is.
const UNCACHED_ALIAS: usize = 0x4000_0000;
/// The driver's page, which no buffer crosses.
pub const PAGE_BYTES: usize = 4096;
const BUFFER_BYTES: usize = dwc2::BASE_AREA_BYTES - dwc2::DESCRIPTOR_BYTES;

/// `N` bytes the controller and the processor share, page-aligned.
#[repr(C, align(4096))]
struct Pages<const N: usize>(UnsafeCell<[u8; N]>);

// SAFETY: the bytes are only reached through `Memory`, which `parts` hands
// out once.
unsafe impl<const N: usize> Sync for Pages<N> {}

// SAFETY: all zero bytes are a valid `Pages`, an array of bytes.
unsafe impl<const N: usize> bytemuck::Zeroable for Pages<N> {}

#[esp_hal::ram(unstable(uncached, zeroed))]
static DESCRIPTORS: Pages<{ dwc2::DESCRIPTOR_BYTES }> =
    Pages(UnsafeCell::new([0; dwc2::DESCRIPTOR_BYTES]));

static BUFFERS: Pages<BUFFER_BYTES> = Pages(UnsafeCell::new([0; BUFFER_BYTES]));

/// A page of the isochronous pool a program hands [`parts`]: in internal
/// RAM, or in PSRAM for more than fits there. Only the controller and the
/// driver reach its bytes.
#[repr(transparent)]
pub struct Page(Pages<PAGE_BYTES>);

impl Page {
    /// A page of zeros.
    #[must_use]
    pub const fn new() -> Self {
        Self(Pages(UnsafeCell::new([0; PAGE_BYTES])))
    }
}

impl Default for Page {
    fn default() -> Self {
        Self::new()
    }
}

// SAFETY: as `Pages`.
unsafe impl bytemuck::Zeroable for Page {}

/// Up to `pages` of PSRAM, as a pool for [`parts`]; fewer if PSRAM is
/// smaller, none if it did not start.
///
/// # Safety
///
/// Nothing else may use that PSRAM, ever: not esp-alloc's
/// `psram_allocator!`, which registers the same memory through a borrow of
/// `psram`, nor any other pointer from `psram.raw_parts()`. The controller
/// writes whatever a USB device sends into the pool.
#[must_use]
#[expect(
    clippy::needless_pass_by_value,
    reason = "taking `psram` keeps safe code from borrowing it again"
)]
pub unsafe fn psram_pool(psram: Psram, pages: usize) -> &'static [Page] {
    let (start, len) = psram.raw_parts();
    let first = (start as usize).next_multiple_of(PAGE_BYTES);
    let room = (start as usize + len).saturating_sub(first) / PAGE_BYTES;
    if !PSRAM.contains(&first) {
        return &[];
    }
    // SAFETY: `first` lies in mapped PSRAM, page-aligned, with `room`
    // pages after it, which the caller promises no one else uses. Any
    // bytes are a valid `Page`, whose bytes are `UnsafeCell`s.
    unsafe { core::slice::from_raw_parts(first as *const Page, pages.min(room)) }
}

/// Whether [`parts`] has handed the memory out.
static TAKEN: AtomicBool = AtomicBool::new(false);

/// The controller's registers, at `USB_HS`.
pub struct Registers<'d> {
    _usb: Usb<'d>,
}

impl Registers<'_> {
    /// The register at `offset`, if it is an aligned word among the
    /// controller's registers (not its FIFOs, which descriptor DMA leaves
    /// alone).
    fn at(offset: u32) -> Option<*mut u32> {
        (offset < REGISTER_BYTES && offset.is_multiple_of(4)).then(|| {
            USB_HS::PTR
                .cast::<u8>()
                .cast_mut()
                .wrapping_add(offset as usize)
                .cast()
        })
    }
}

impl HostRegisters for Registers<'_> {
    fn read32(&self, offset: u32) -> u32 {
        // SAFETY: an aligned register of the controller, which `_usb` holds.
        Self::at(offset).map_or(0, |at| unsafe { at.read_volatile() })
    }

    fn write32(&mut self, offset: u32, value: u32) {
        if let Some(at) = Self::at(offset) {
            // SAFETY: as `read32`.
            unsafe { at.write_volatile(value) }
        }
    }
}

/// The memory the controller walks: [`dwc2::BASE_AREA_BYTES`], its
/// descriptor pages uncached and its buffer pages cached, then the pool's
/// pages, cached.
pub struct Memory {
    pool: &'static [Page],
}

/// A run of the area that is one block of memory.
struct Region {
    /// Its first offset in the area.
    offset: usize,
    len: usize,
    base: *mut u8,
    /// Its cache line; 0 if it is not cached.
    line: usize,
}

impl Memory {
    fn regions(&self) -> [Region; 3] {
        [
            Region {
                offset: 0,
                len: dwc2::DESCRIPTOR_BYTES,
                base: DESCRIPTORS.0.get().cast(),
                line: 0,
            },
            Region {
                offset: dwc2::DESCRIPTOR_BYTES,
                len: BUFFER_BYTES,
                base: BUFFERS.0.get().cast(),
                line: CACHE_LINE,
            },
            Region {
                offset: dwc2::BASE_AREA_BYTES,
                len: self.len() - dwc2::BASE_AREA_BYTES,
                base: self.pool.as_ptr().cast_mut().cast(),
                // `parts` took only a pool `pool_line` accepts.
                line: pool_line(self.pool.as_ptr() as usize, size_of_val(self.pool))
                    .unwrap_or(CACHE_LINE),
            },
        ]
    }

    /// The processor's address of the byte at `offset`, and whether it is
    /// in a cached part.
    fn place(&self, offset: usize) -> Option<(*mut u8, bool)> {
        self.regions()
            .into_iter()
            .find(|r| (r.offset..r.offset + r.len).contains(&offset))
            .map(|r| (r.base.wrapping_add(offset - r.offset), r.line > 0))
    }

    /// The parts of the area's `offset..offset + len` in each region: the
    /// processor's address of each part, and where it falls in the range.
    fn spans(&self, offset: usize, len: usize) -> impl Iterator<Item = (*mut u8, Range<usize>)> {
        let end = offset.saturating_add(len);
        self.regions().into_iter().filter_map(move |r| {
            let start = offset.max(r.offset);
            let stop = end.min(r.offset + r.len);
            (start < stop).then(|| {
                (
                    r.base.wrapping_add(start - r.offset),
                    start - offset..stop - offset,
                )
            })
        })
    }

    /// The cache lines over `offset..offset + len` in each cached part, as
    /// esp-hal's cache operations take them. Rounding out to whole lines
    /// is safe because the driver flushes every write to a buffer at once,
    /// so no line it shares with a neighbour is dirty when invalidated.
    fn lines(
        &self,
        offset: usize,
        len: usize,
    ) -> impl Iterator<Item = DmaAlignedRef<'static, [UnsafeCell<u8>]>> {
        self.regions().into_iter().filter_map(move |r| {
            let range = lines_in(&(r.offset..r.offset + r.len), r.line, offset, len)?;
            let (start, stop) = (range.start, range.end);
            let base = r.base.cast::<UnsafeCell<u8>>();
            // SAFETY: `start..stop` lies inside the region, whose bytes are
            // `UnsafeCell`s: the controller may write them meanwhile.
            let lines = unsafe { core::slice::from_raw_parts(base.add(start), stop - start) };
            let lines = DmaAlignedRef::new(lines).ok();
            // `parts` took memory esp-hal maintains; anything else would
            // leave stale lines behind the controller's back.
            debug_assert!(lines.is_some(), "esp-hal refused a cache range");
            lines
        })
    }
}

impl Dma for Memory {
    fn len(&self) -> usize {
        (dwc2::BASE_AREA_BYTES + self.pool.len() * PAGE_BYTES).min(dwc2::AREA_BYTES)
    }

    #[expect(clippy::cast_ptr_alignment, reason = "the offset is checked aligned")]
    fn read32(&self, offset: usize) -> u32 {
        match self.place(offset) {
            // SAFETY: inside the area, at an aligned word.
            Some((at, _)) if offset.is_multiple_of(4) => unsafe {
                at.cast::<u32>().read_volatile()
            },
            _ => 0,
        }
    }

    #[expect(clippy::cast_ptr_alignment, reason = "the offset is checked aligned")]
    fn write32(&mut self, offset: usize, value: u32) {
        if let Some((at, _)) = self.place(offset).filter(|_| offset.is_multiple_of(4)) {
            // SAFETY: inside the area, at an aligned word.
            unsafe { at.cast::<u32>().write_volatile(value) }
        }
    }

    fn read8(&self, offset: usize) -> u8 {
        self.place(offset).map_or(0, |(at, _)| {
            // SAFETY: inside the area.
            unsafe { at.read_volatile() }
        })
    }

    fn write8(&mut self, offset: usize, value: u8) {
        if let Some((at, _)) = self.place(offset) {
            // SAFETY: inside the area.
            unsafe { at.write_volatile(value) }
        }
    }

    fn read_bytes(&self, offset: usize, bytes: &mut [u8]) {
        // What lies outside the area reads as zero, as `read8` gives it.
        bytes.fill(0);
        for (at, range) in self.spans(offset, bytes.len()) {
            let Some(to) = bytes.get_mut(range) else {
                continue;
            };
            // SAFETY: `at` starts `to.len()` bytes inside one region. The
            // controller writes the region only where the driver has not yet
            // invalidated it for reading, and `to` is the caller's own.
            unsafe { core::ptr::copy_nonoverlapping(at, to.as_mut_ptr(), to.len()) };
        }
    }

    fn write_bytes(&mut self, offset: usize, bytes: &[u8]) {
        for (at, range) in self.spans(offset, bytes.len()) {
            let Some(from) = bytes.get(range) else {
                continue;
            };
            // SAFETY: as `read_bytes`; the driver writes a buffer the
            // controller is not reading, and flushes it after.
            unsafe { core::ptr::copy_nonoverlapping(from.as_ptr(), at, from.len()) };
        }
    }

    fn device_address(&self, offset: usize) -> Option<u32> {
        let (at, cached) = self.place(offset)?;
        let physical = if cached {
            at as usize
        } else {
            (at as usize).checked_sub(UNCACHED_ALIAS)?
        };
        u32::try_from(physical).ok()
    }

    fn flush(&self, offset: usize, len: usize) {
        self.lines(offset, len).for_each(|lines| lines.writeback());
    }

    fn invalidate(&self, offset: usize, len: usize) {
        // The driver flushes every buffer it writes before the controller
        // may write it, so the whole lines dropped here hold nothing dirty.
        self.lines(offset, len).for_each(|lines| lines.invalidate());
    }

    fn barrier(&self) {
        // SAFETY: a fence has no operands and touches no memory.
        unsafe { core::arch::asm!("fence iorw, iorw", options(nostack, preserves_flags)) };
    }
}

/// Time, from esp-hal's system timer.
pub struct Clock;

impl HostClock for Clock {
    fn now_nanos(&self) -> u64 {
        Instant::now()
            .duration_since_epoch()
            .as_micros()
            .saturating_mul(1000)
    }

    fn sleep_nanos(&mut self, nanos: u64) {
        let until = self.now_nanos().saturating_add(nanos);
        while self.now_nanos() < until {
            core::hint::spin_loop();
        }
    }
}

/// `GRXSTSR` and `GRXSTSP`: the receive status, which a read of the
/// second pops.
const RECEIVE_STATUS: [u32; 2] = [0x01C, 0x020];

/// The controller's register at `offset`, read beside the driver `_host`:
/// for a program that checks what the driver set. `None` past the
/// registers, off a word, or for the receive status, which reading changes.
#[must_use]
pub fn register(_host: &Host<'_>, offset: u32) -> Option<u32> {
    if RECEIVE_STATUS.contains(&offset) {
        return None;
    }
    // SAFETY: an aligned register of the controller, clocked while `_host`
    // lives. Reading it changes nothing: the one register whose read pops
    // a FIFO is refused above.
    Registers::at(offset).map(|at| unsafe { at.read_volatile() })
}

/// The controller's parts, as `usb_host::dwc2::Controller::start` takes
/// them.
pub type HostParts<'d> = Parts<Registers<'d>, Memory, Clock>;

/// The high-speed port's host: usb-drivers' DWC2 driver on this chip.
pub type Host<'d> = dwc2::Controller<Registers<'d>, Memory, Clock>;

/// Why [`start`] gave no host.
#[derive(Debug)]
pub enum StartError {
    /// The controller's memory was handed out already.
    Taken,
    /// The pool is not in internal RAM or PSRAM, where the controller
    /// reaches it at the processor's address.
    Pool,
    /// The driver's bring-up failed.
    Driver(dwc2::Error),
}

/// Bring the high-speed port up as a host, with `pool` for isochronous
/// endpoints, as [`parts`] takes it.
///
/// # Errors
///
/// As [`parts`], and what the driver's bring-up found.
pub fn start<'d>(usb: USB_HS<'d>, pool: &'static [Page]) -> Result<Host<'d>, StartError> {
    let parts = parts(usb, pool)?;
    dwc2::Controller::start(parts).map_err(|(error, _)| StartError::Driver(error))
}

/// Reset the controller and its PHY and start it again on the `parts` that
/// `shutdown` gave back, for one that no longer reaches its device: a
/// channel that never halts can block the others. It does not matter whether
/// every channel halted, as the reset stops them. A device that is there
/// counts as one that came.
///
/// # Errors
///
/// What the driver's bring-up found, and the parts to try again with.
pub fn restart(parts: HostParts<'_>) -> Result<Host<'_>, (HostError, HostParts<'_>)> {
    /// The core's reset register, and its bit for an idle bus.
    const GRSTCTL: u32 = 0x10;
    const AHB_IDLE: u32 = 1 << 31;
    // So as not to cut a transfer short, if it ends at all.
    let begun = Instant::now();
    while parts.registers.read32(GRSTCTL) & AHB_IDLE == 0
        && begun.elapsed() < Duration::from_millis(10)
    {}
    host_mode_phy();
    dwc2::Controller::start(parts)
}

/// What [`poll_port`] found on the root port.
#[derive(Debug)]
pub enum PortEvent {
    /// Nothing changed.
    Quiet,
    /// The device went.
    Gone,
    /// A device came, was reset, and waits at address 0.
    Device(Target),
    /// A device came, and its reset gave this.
    ResetFailed(RootReset),
    /// A device came and reset, and the driver would not open it.
    OpenFailed(HostError),
}

/// See whether a device came or went on the one root port, and reset and
/// open one that came.
pub fn poll_port<H: HostTrait>(host: &mut H) -> PortEvent {
    let port = host.root_port(0);
    if !port.changed {
        return PortEvent::Quiet;
    }
    host.clear_root_changes(0);
    if !port.connected {
        return PortEvent::Gone;
    }
    open_port(host)
}

/// Reset the device on the one root port and open it: once more, for one
/// that did not work the first time. [`poll_port`] does it for one that
/// came.
pub fn open_port<H: HostTrait>(host: &mut H) -> PortEvent {
    let speed = match host.reset_root_port(0) {
        RootReset::Ready(speed) => speed,
        other => return PortEvent::ResetFailed(other),
    };
    let place = Place {
        root_port: 0,
        route: 0,
        speed,
        translator: None,
    };
    match host.open(&place) {
        Ok(target) => PortEvent::Device(target),
        Err(error) => PortEvent::OpenFailed(error),
    }
}

/// Switch the high-speed controller's PHY to host mode and hand back what
/// the driver is built from.
///
/// `pool` is the isochronous endpoints' buffers, past
/// [`dwc2::BASE_AREA_BYTES`]: none for control and interrupt pipes alone, 64
/// pages for one endpoint of 1024 bytes a microframe, 128 for 3x1024, and
/// past [`dwc2::AREA_BYTES`] unused. Its cache lines are written back
/// here, so none left dirty by the program's start-up lands on what the
/// controller writes later.
///
/// # Errors
///
/// [`StartError::Taken`] the second time, as there is one area, and
/// [`StartError::Pool`] for a pool anywhere but internal RAM or PSRAM.
pub fn parts<'d>(usb: USB_HS<'d>, pool: &'static [Page]) -> Result<HostParts<'d>, StartError> {
    pool_line(pool.as_ptr() as usize, size_of_val(pool)).ok_or(StartError::Pool)?;
    if TAKEN.swap(true, Ordering::AcqRel) {
        return Err(StartError::Taken);
    }
    let memory = Memory { pool };
    memory.flush(dwc2::BASE_AREA_BYTES, memory.len() - dwc2::BASE_AREA_BYTES);
    let usb = Usb::new_hs(usb);
    host_mode_phy();
    Ok(Parts {
        registers: Registers { _usb: usb },
        memory,
        clock: Clock,
    })
}

/// The PHY's clock and reset, and its D+ and D- pull-downs on, as a host
/// needs: what esp-hal's own host driver does first (`ll::hs_enable_host_mode`,
/// which esp-hal does not export).
fn host_mode_phy() {
    LP_AON_CLKRST::regs()
        .lp_aonclkrst_hp_usb_clkrst_ctrl1()
        .modify(|_, w| w.lp_aonclkrst_usb_otg20_phyref_clk_en().set_bit());
    for reset in [true, false] {
        LP_AON_CLKRST::regs()
            .lp_aonclkrst_hp_usb_clkrst_ctrl1()
            .modify(|_, w| {
                w.lp_aonclkrst_rst_en_usb_otg20().bit(reset);
                w.lp_aonclkrst_rst_en_usb_otg20_phy().bit(reset)
            });
    }
    HP_SYS::regs()
        .usbotg20_ctrl()
        .modify(|_, w| w.otg_suspendm().set_bit());

    // The UTMI PHY's register 6, bits 0 and 3, as esp-hal and ESP-IDF set
    // them; the register is undocumented.
    let fc_06 = (USB_UTMI as *mut u32).wrapping_add(6);
    // SAFETY: a register of the high-speed PHY, which the controller owns.
    unsafe { fc_06.write_volatile(fc_06.read_volatile() | (1 << 3) | 1) };

    LP_SYS::regs().hp_usb_otghs_phy_ctrl().modify(|_, w| {
        w.hp_utmiotg_dppulldown().set_bit();
        w.hp_utmiotg_dmpulldown().set_bit()
    });
}
