//! The high-speed OTG controller as a USB host: what usb-drivers'
//! `usb_host::dwc2` driver needs from the chip.
//!
//! [`parts`] switches the controller's PHY to host mode and hands back its
//! [`Registers`], the memory it walks ([`Memory`]) and a [`Clock`], for
//! `usb_host::dwc2::Controller::start`.
//!
//! # The memory
//!
//! The driver wants [`dwc2::AREA_BYTES`]: first [`dwc2::DESCRIPTOR_BYTES`]
//! that the processor does not cache, then buffers that it may. The ESP32-P4
//! caches its internal RAM in the L1 data cache, and reaches the same RAM
//! uncached `0x4000_0000` higher (esp-hal's `#[ram(unstable(uncached))]`). The
//! controller reads and writes physical RAM. So the descriptor pages are
//! `uncached` statics, which the controller reaches at their address less
//! `0x4000_0000`, and the buffer pages are ordinary statics, written back and
//! invalidated through the cache as the driver asks.
//!
//! Each page is 4 KiB and 4 KiB aligned, as the driver checks.

#![allow(unsafe_code, reason = "registers, and memory the controller shares")]

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, Ordering};

use esp_hal::dma::aligned::DmaAlignedRef;
use esp_hal::peripherals::{HP_SYS, LP_AON_CLKRST, LP_SYS, USB_HS};
use esp_hal::time::Instant;
use esp_hal::usb::otg::Usb;
use usb_host::dwc2;
use usb_host::{Clock as HostClock, Dma, Parts, Registers as HostRegisters};

/// The controller's registers, below its FIFOs at `0x1000`.
const REGISTER_BYTES: u32 = 0x1000;
/// The high-speed UTMI PHY's registers.
const USB_UTMI: usize = 0x5009_C000;
/// How far above physical RAM the processor's uncached alias of it is.
const UNCACHED_ALIAS: usize = 0x4000_0000;
/// The L1 data cache's line.
const CACHE_LINE: usize = 64;
const BUFFER_BYTES: usize = dwc2::AREA_BYTES - dwc2::DESCRIPTOR_BYTES;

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

/// The memory the controller walks: [`dwc2::AREA_BYTES`], its descriptor
/// pages uncached and its buffer pages cached.
pub struct Memory {
    _private: (),
}

impl Memory {
    /// The processor's address of the byte at `offset`, and whether it is
    /// in the cached part.
    fn place(offset: usize) -> Option<(*mut u8, bool)> {
        if offset < dwc2::DESCRIPTOR_BYTES {
            Some((DESCRIPTORS.0.get().cast::<u8>().wrapping_add(offset), false))
        } else if offset < dwc2::AREA_BYTES {
            let at = offset - dwc2::DESCRIPTOR_BYTES;
            Some((BUFFERS.0.get().cast::<u8>().wrapping_add(at), true))
        } else {
            None
        }
    }

    /// The cache lines over `offset..offset + len` in the cached part, as
    /// esp-hal's cache operations take them.
    fn lines(offset: usize, len: usize) -> Option<DmaAlignedRef<'static, [UnsafeCell<u8>]>> {
        let start = offset.max(dwc2::DESCRIPTOR_BYTES) - dwc2::DESCRIPTOR_BYTES;
        let end = offset.saturating_add(len).min(dwc2::AREA_BYTES);
        let end = end.checked_sub(dwc2::DESCRIPTOR_BYTES)?;
        if start >= end {
            return None;
        }
        let start = start / CACHE_LINE * CACHE_LINE;
        let end = end.div_ceil(CACHE_LINE) * CACHE_LINE;
        let base = BUFFERS.0.get().cast::<UnsafeCell<u8>>();
        // SAFETY: `start..end` lies inside `BUFFERS`, whose bytes are
        // `UnsafeCell`s: the controller may write them meanwhile.
        let lines = unsafe { core::slice::from_raw_parts(base.add(start), end - start) };
        DmaAlignedRef::new(lines).ok()
    }
}

impl Dma for Memory {
    fn len(&self) -> usize {
        dwc2::AREA_BYTES
    }

    #[expect(clippy::cast_ptr_alignment, reason = "the offset is checked aligned")]
    fn read32(&self, offset: usize) -> u32 {
        match Self::place(offset) {
            // SAFETY: inside the area, at an aligned word.
            Some((at, _)) if offset.is_multiple_of(4) => unsafe {
                at.cast::<u32>().read_volatile()
            },
            _ => 0,
        }
    }

    #[expect(clippy::cast_ptr_alignment, reason = "the offset is checked aligned")]
    fn write32(&mut self, offset: usize, value: u32) {
        if let Some((at, _)) = Self::place(offset).filter(|_| offset.is_multiple_of(4)) {
            // SAFETY: inside the area, at an aligned word.
            unsafe { at.cast::<u32>().write_volatile(value) }
        }
    }

    fn read8(&self, offset: usize) -> u8 {
        Self::place(offset).map_or(0, |(at, _)| {
            // SAFETY: inside the area.
            unsafe { at.read_volatile() }
        })
    }

    fn write8(&mut self, offset: usize, value: u8) {
        if let Some((at, _)) = Self::place(offset) {
            // SAFETY: inside the area.
            unsafe { at.write_volatile(value) }
        }
    }

    fn device_address(&self, offset: usize) -> Option<u32> {
        let (at, cached) = Self::place(offset)?;
        let physical = if cached {
            at as usize
        } else {
            (at as usize).checked_sub(UNCACHED_ALIAS)?
        };
        u32::try_from(physical).ok()
    }

    fn flush(&self, offset: usize, len: usize) {
        if let Some(lines) = Self::lines(offset, len) {
            lines.writeback();
        }
    }

    fn invalidate(&self, offset: usize, len: usize) {
        // The driver flushes every buffer it writes before the controller
        // may write it, so the whole lines dropped here hold nothing dirty.
        if let Some(lines) = Self::lines(offset, len) {
            lines.invalidate();
        }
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

/// The controller's register at `offset`, read beside the driver: for a
/// program that checks what the driver set. `None` past the registers or
/// off a word.
#[must_use]
pub fn register(offset: u32) -> Option<u32> {
    // SAFETY: an aligned register of the controller. Reading changes none
    // of them: none clears on read.
    Registers::at(offset).map(|at| unsafe { at.read_volatile() })
}

/// The controller's parts, as `usb_host::dwc2::Controller::start` takes
/// them.
pub type HostParts<'d> = Parts<Registers<'d>, Memory, Clock>;

/// Switch the high-speed controller's PHY to host mode and hand back what
/// the driver is built from; `None` the second time, as there is one area.
pub fn parts(usb: USB_HS<'_>) -> Option<HostParts<'_>> {
    if TAKEN.swap(true, Ordering::AcqRel) {
        return None;
    }
    let usb = Usb::new_hs(usb);
    host_mode_phy();
    Some(Parts {
        registers: Registers { _usb: usb },
        memory: Memory { _private: () },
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
