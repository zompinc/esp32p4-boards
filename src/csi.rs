//! The chip's MIPI-CSI receiver: pictures from a ribbon camera into memory,
//! as raw as the sensor sends them, or in colour.
//!
//! For as long as esp-hal has no driver: its pull request
//! esp-rs/esp-hal#6739 (commit 511e27e0, by alirana01, MIT OR Apache-2.0)
//! is where the register steps come from, checked against ESP-IDF v5.5.1's
//! `esp_cam_ctlr_csi.c`. Those of the image processor (ISP) are from the
//! latter's `isp_core.c` and `isp_ll.h`. This is the part a program needs
//! that polls: one picture at a time, from 8 raw bits a pixel.
//!
//! It shares the D-PHYs' supply and the DMA controller with esp-hal's
//! MIPI-DSI driver, which turns both off when dropped and knows nothing of
//! this one: use one or the other.
//!
//! esp-hal's `Psram::new` also sets that supply: start the PSRAM first, or no
//! picture comes.
//!
//! The DMA controller counts a picture's bytes, unlike in ESP-IDF, where the
//! receiver says when one ends. So nothing is ever written past a buffer,
//! whatever the camera sends and however late the program looks.

use crate::{
    csi_gamma::{self, CURVE},
    csi_speed::speed_range,
};
use esp_hal::{
    dma::aligned::DmaAlignedMut,
    peripherals::VDMA_CH0,
    rom,
    time::{Duration, Instant},
};
use esp32p4::{DMA, HP_SYS_CLKRST, ISP, MIPI_CSI_BRIDGE, MIPI_CSI_HOST, PMU};

/// Where the DMA controller reads the receiver's FIFO.
const FIFO: u32 = 0x5010_4000;
/// The FIFO's flow control, in 64-bit words, and a DMA burst.
const ALMOST_FULL: u16 = 960;
const BURST_WORDS: u16 = 512;
/// The kinds of packets with pixels.
const PIXELS_FROM: u8 = 0x12;
const PIXELS_TO: u8 = 0x2F;
/// The DMA channel's errors, and its end.
const DMA_ERRORS: u32 = 0x023F_7FE0;
const DMA_DONE: u32 = 1 << 1;
/// The receiver's: the lanes' and packets' that spoil a picture.
const HOST_ERRORS: u32 = 0x3F;
/// The bridge's errors: too few or too many lines, a picture cut short, and
/// two overflows. Its last event, bit 5, only says that it took the DMA's
/// settings, as it does for each picture.
const BRIDGE_ERRORS: u32 = 0x1F;
/// The image processor's: a wrong kind of data or size, a full FIFO or
/// buffer, and a brightness curve that does not add up.
const ISP_ERRORS: u32 = 0xBF;
/// The channel stops at the end of a picture's read, which can wait for the
/// next picture.
const STOP: Duration = Duration::from_millis(50);

/// The colours of a raw picture's first two lines, two pixels each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bayer {
    /// Blue and green, then green and red.
    Bggr = 0,
    /// Green and blue, then red and green.
    Gbrg = 1,
    /// Green and red, then blue and green.
    Grbg = 2,
    /// Red and green, then green and blue.
    Rggb = 3,
}

/// What a picture is in memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pixels {
    /// As the sensor sends it, a byte a pixel.
    Raw,
    /// In colour and as bright as screens expect, three bytes for two
    /// pixels: `Cb, Y, Y` in even lines and `Cr, Y, Y` in odd ones, BT.601
    /// in full range. esp-hal's JPEG encoder calls it `Yuv420Packed`. The
    /// brightness is for a sensor whose black is 4 of 256, as the OV5647's.
    Yuv420(Bayer),
}

/// What went wrong with a picture, as the chip's registers say it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Fault {
    /// The DMA channel's `INTSTATUS0`.
    pub dma: u32,
    /// The receiver's `INT_ST_MAIN`: the lanes and packets. Those that were
    /// put right, and those of a kind it does not know, do not make a picture
    /// fail.
    pub host: u32,
    /// The bridge's `INT_RAW`: lines, pictures and the FIFO.
    pub bridge: u32,
    /// The errors in the image processor's `INT_RAW`. They alone do not
    /// make a picture fail.
    pub isp: u32,
    /// The bytes that came.
    pub bytes: usize,
}

/// Memory for one picture.
#[derive(Debug)]
pub struct Buffer {
    memory: &'static mut [u8],
    /// The last picture's bytes. Nobody reads the rest.
    len: usize,
}

impl Buffer {
    /// The `memory` for pictures of up to its length. It is aligned to
    /// 128 bytes.
    #[must_use]
    pub const fn new(memory: &'static mut [u8]) -> Self {
        Self { memory, len: 0 }
    }

    /// The last picture written to it.
    #[must_use]
    pub fn picture(&self) -> &[u8] {
        self.memory.get(..self.len).unwrap_or_default()
    }
}

/// A picture that did not come whole.
#[derive(Debug)]
pub enum Error {
    /// The buffer is not for the picture's size, or not aligned for the DMA:
    /// it comes back.
    Buffer(Buffer),
    /// A fault, or too long a wait. The buffer comes back.
    Picture(Fault, Buffer),
    /// As that, but the DMA channel did not stop: it may still write, so
    /// the buffer is lost, and the receiver takes no more.
    Stuck(Fault),
}

/// The receiver.
pub struct Csi {
    _channel: VDMA_CH0<'static>,
    lane_mbps: u16,
    pixels: Pixels,
    /// If it was set.
    saturation: Option<u8>,
    bytes: usize,
    /// Those, in the DMA's 64-bit words.
    words: u32,
    /// The buffer the DMA writes, and since when.
    under_way: Option<UnderWay>,
    stuck: bool,
}

struct UnderWay {
    /// The buffer's.
    memory: &'static mut [u8],
    since: Instant,
}

/// The registers. Each is touched by nobody else while a [`Csi`] lives: the
/// module's documentation says so of MIPI-DSI, and esp-hal has no driver for
/// the others.
struct Registers {
    clocks: &'static esp32p4::hp_sys_clkrst::RegisterBlock,
    host: &'static esp32p4::mipi_csi_host::RegisterBlock,
    bridge: &'static esp32p4::mipi_csi_bridge::RegisterBlock,
    isp: &'static esp32p4::isp::RegisterBlock,
    dma: &'static esp32p4::dma::RegisterBlock,
}

#[expect(unsafe_code, reason = "registers without a driver")]
fn registers() -> Registers {
    // SAFETY: the blocks are always there, and only this module writes them,
    // but for the clocks' (see `Csi::new`).
    unsafe {
        Registers {
            clocks: &*HP_SYS_CLKRST::PTR,
            host: &*MIPI_CSI_HOST::PTR,
            bridge: &*MIPI_CSI_BRIDGE::PTR,
            isp: &*ISP::PTR,
            dma: &*DMA::PTR,
        }
    }
}

impl Drop for Csi {
    /// Leave the receiver off. A buffer that is still being written is lost.
    fn drop(&mut self) {
        if self.under_way.is_some() {
            stop(&registers());
        }
    }
}

impl Csi {
    /// Start the receiver for a camera on two lanes of `lane_mbps` Mbit/s
    /// each, 90 to 1,500, and pictures of `width` by `height` pixels, to be
    /// written as `pixels`. The lanes must idle by now, and the pictures not
    /// have started.
    ///
    /// It changes clock gates that share registers with other peripherals':
    /// call it while no other core or interrupt starts a driver.
    ///
    /// # Panics
    ///
    /// When a line is not a multiple of eight pixels, or the lines are not
    /// even: the DMA moves eight bytes at a time. When the picture's bytes are
    /// not a multiple of 128, a cache line.
    #[must_use]
    pub fn new(
        channel: VDMA_CH0<'static>,
        lane_mbps: u16,
        (width, height): (u16, u16),
        pixels: Pixels,
    ) -> Self {
        let bytes = bytes((width, height), pixels);
        power_lanes();
        start_clocks(&registers());
        start(lane_mbps, (width, height), pixels);
        Self {
            _channel: channel,
            lane_mbps,
            pixels,
            saturation: None,
            bytes: bytes as usize,
            words: bytes / 8,
            under_way: None,
            stuck: false,
        }
    }

    /// Start again for pictures of this size. As for [`new`](Self::new), the
    /// lanes must idle by now, and the pictures not have started: it takes
    /// nothing from a sensor that changes their size, or stops, without this.
    /// It also gets the image processor out of the errors that it stays in.
    /// Whether it did: not while a picture is under way.
    ///
    /// It writes to the chip's shared reset register: nothing else may start
    /// or reset a peripheral at that moment, also not from the other core.
    /// esp-hal's `Jpeg` is one that does, when it is created or dropped, and
    /// after a picture it could not encode.
    ///
    /// # Panics
    ///
    /// As [`new`](Self::new).
    #[must_use]
    pub fn restart(&mut self, (width, height): (u16, u16)) -> bool {
        let bytes = bytes((width, height), self.pixels);
        if self.under_way.is_some() || self.stuck {
            return false;
        }
        start(self.lane_mbps, (width, height), self.pixels);
        if let Some(saturation) = self.saturation {
            self.set_saturation(saturation);
        }
        (self.bytes, self.words) = (bytes as usize, bytes / 8);
        true
    }

    /// Make the colours of coloured pictures stronger or weaker from the next
    /// one: 128 leaves them, 0 is grey, 255 nearly twice as strong.
    #[expect(unsafe_code, reason = "registers without a driver")]
    pub fn set_saturation(&mut self, saturation: u8) {
        if self.pixels == Pixels::Raw {
            return;
        }
        self.saturation = Some(saturation);
        let isp = registers().isp;
        // All of it: what is there from the start has no contrast, which is
        // black.
        // SAFETY: the fields take each value; 128 and 0 leave the picture.
        isp.color_ctrl().write(|w| unsafe {
            w.bits(0)
                .color_saturation()
                .bits(saturation)
                .color_contrast()
                .bits(128)
        });
        // The stage takes that with the next picture, and only if told to.
        isp.shadow_reg_ctrl()
            .modify(|_, w| w.color_update().set_bit());
        isp.cntl().modify(|_, w| w.color_en().set_bit());
    }

    /// Take the next pictures to have their colours in this order, as a sensor
    /// that turns them needs. One under way may have wrong colours. Raw
    /// pictures stay as they are.
    #[expect(unsafe_code, reason = "registers without a driver")]
    pub fn set_bayer(&mut self, order: Bayer) {
        let Pixels::Yuv420(before) = &mut self.pixels else {
            return;
        };
        *before = order;
        // SAFETY: the field takes each order.
        registers()
            .isp
            .frame_cfg()
            .modify(|_, w| unsafe { w.bayer_mode().bits(order as u8) });
    }

    /// Have the next picture written to `buffer`; [`poll`](Self::poll) gives
    /// it back.
    ///
    /// # Errors
    ///
    /// The buffer, when it is too short, one is under way already, or the
    /// receiver is stuck.
    #[expect(unsafe_code, reason = "registers without a driver")]
    pub fn begin(&mut self, buffer: Buffer) -> Result<(), Error> {
        let aligned = buffer.memory.as_ptr().addr().is_multiple_of(128);
        let room = buffer.memory.len() >= self.bytes;
        if !room || !aligned || self.under_way.is_some() || self.stuck {
            return Err(Error::Buffer(buffer));
        }
        let Buffer { memory, len } = buffer;
        let place = u32::try_from(memory.as_ptr().addr()).unwrap_or(u32::MAX);
        let Ok(mut picture) = DmaAlignedMut::new(&mut memory[..self.bytes]) else {
            // Aligned as it is, it can only be memory the DMA cannot reach.
            return Err(Error::Buffer(Buffer { memory, len }));
        };
        // Nothing dirty may land on the picture later.
        picture.writeback();

        let on = registers();
        let channel = on.dma.ch(0);
        // SAFETY: these registers take any value: they clear what was.
        unsafe {
            channel.intclear0().write(|w| w.bits(u32::MAX));
            on.bridge.int_clr().write(|w| w.bits(0x3F));
            on.isp.int_clr().write(|w| w.bits(u32::MAX));
        }
        take_host_errors(&on);
        // An empty FIFO.
        on.bridge.csi_en().modify(|_, w| w.csi_brig_rst().set_bit());
        on.bridge
            .csi_en()
            .modify(|_, w| w.csi_brig_rst().clear_bit());

        // SAFETY: the DMA reads the FIFO, and writes a picture's bytes at
        // `place` and no more: it counts them itself. They are the buffer's,
        // which is held in `under_way` until the channel has stopped.
        unsafe {
            channel.sar0().write(|w| w.ch1_sar0().bits(FIFO));
            channel.sar1().write(|w| w.bits(0));
            channel.dar0().write(|w| w.ch1_dar0().bits(place));
            channel.dar1().write(|w| w.bits(0));
            channel
                .block_ts0()
                .write(|w| w.ch1_block_ts().bits(self.words - 1));
            channel.ctl0().write(|w| {
                // From the peripherals' side, always the one address.
                w.ch1_sms().clear_bit().ch1_sinc().set_bit();
                // To the memories' side, address after address.
                w.ch1_dms().set_bit().ch1_dinc().clear_bit();
                // 64 bits at a time, 512 of those a burst.
                w.ch1_src_tr_width().bits(3).ch1_dst_tr_width().bits(3);
                w.ch1_src_msize().bits(8).ch1_dst_msize().bits(8)
            });
            channel.ctl1().write(|w| {
                w.ch1_arlen_en().set_bit().ch1_arlen().bits(16);
                w.ch1_awlen_en().set_bit().ch1_awlen().bits(16)
            });
        }
        self.under_way = Some(UnderWay {
            memory,
            since: Instant::now(),
        });
        enable_channel(&on, true);
        on.bridge.csi_en().modify(|_, w| w.csi_brig_en().set_bit());
        Ok(())
    }

    /// The picture [`begin`](Self::begin) asked for, once it is there;
    /// `None` until then, for at most `patience`. At its end this waits for
    /// the DMA to stop, up to 50 ms, usually none. Called so late that the
    /// camera has begun the picture after, it can take a whole one for broken.
    ///
    /// # Errors
    ///
    /// When the picture is not whole.
    pub fn poll(&mut self, patience: Duration) -> Option<Result<Buffer, Error>> {
        let under_way = self.under_way.as_ref()?;
        let place = under_way.memory.as_ptr().addr();
        let on = registers();
        let channel = on.dma.ch(0);
        let mut fault = Fault {
            dma: channel.intstatus0().read().bits(),
            host: take_host_errors(&on),
            bridge: on.bridge.int_raw().read().bits(),
            isp: on.isp.int_raw().read().bits() & ISP_ERRORS,
            bytes: 0,
        };
        let written = || (channel.dar0().read().bits() as usize).saturating_sub(place);
        let failed = fault.dma & DMA_ERRORS != 0
            || fault.host & HOST_ERRORS != 0
            || fault.bridge & BRIDGE_ERRORS != 0
            || under_way.since.elapsed() > patience;
        if !failed && fault.dma & DMA_DONE == 0 {
            return None;
        }
        let stopped = stop(&on);
        fault.bytes = written();
        let UnderWay { memory, .. } = self.under_way.take()?;
        if !stopped {
            self.stuck = true;
            // The DMA may still write to the buffer, so nobody gets it back.
            return Some(Err(Error::Stuck(fault)));
        }
        // It was aligned in `begin`.
        let seen = DmaAlignedMut::new(&mut memory[..self.bytes])
            .map(|picture| picture.invalidate())
            .is_ok();
        let buffer = Buffer {
            memory,
            len: self.bytes,
        };
        Some(if failed || !seen || fault.bytes != self.bytes {
            Err(Error::Picture(fault, buffer))
        } else {
            Ok(buffer)
        })
    }
}

/// Reset it all, and set it up.
fn start(lane_mbps: u16, (width, height): (u16, u16), pixels: Pixels) {
    let on = registers();
    reset(&on);
    start_bridge(&on, width, height);
    start_host(&on, lane_mbps);
    start_isp(&on, width, height, pixels);
    start_dma(&on);
}

/// Reset the receiver, the image processor and the DMA controller.
fn reset(on: &Registers) {
    let clocks = on.clocks;
    clocks.hp_rst_en0().modify(|_, w| {
        w.rst_en_csi_host().set_bit();
        w.rst_en_csi_brg().set_bit();
        w.rst_en_gdma().set_bit();
        w.rst_en_isp().set_bit()
    });
    clocks.hp_rst_en0().modify(|_, w| {
        w.rst_en_csi_host().clear_bit();
        w.rst_en_csi_brg().clear_bit();
        w.rst_en_gdma().clear_bit();
        w.rst_en_isp().clear_bit()
    });
}

/// The bytes of such a picture.
fn bytes((width, height): (u16, u16), pixels: Pixels) -> u32 {
    assert!(
        width.is_multiple_of(8) && height.is_multiple_of(2),
        "{width} by {height} pixels"
    );
    let area = u32::from(width) * u32::from(height);
    let bytes = match pixels {
        Pixels::Raw => area,
        Pixels::Yuv420(_) => area / 2 * 3,
    };
    assert!(
        bytes.is_multiple_of(128),
        "{bytes} bytes are no whole cache lines"
    );
    bytes
}

/// The D-PHYs' own supply: the chip's third LDO, at 2.5 V.
#[expect(unsafe_code, reason = "registers without a driver")]
fn power_lanes() {
    // SAFETY: these are the values esp-hal's MIPI-DSI driver writes: the LDO
    // is on and the program's, at 2.5 V.
    unsafe {
        let power = &*PMU::PTR;
        power.ext_ldo_p0_0p2a().write(|w| w.bits(0x4020_0180));
        power
            .ext_ldo_p0_0p2a_ana()
            .write(|w| w.bits(9 << 28 | 6 << 23));
    }
    // Until it is steady.
    rom::ets_delay_us(500);
}

#[expect(unsafe_code, reason = "registers without a driver")]
fn start_clocks(on: &Registers) {
    let clocks = on.clocks;
    clocks.soc_clk_ctrl1().modify(|_, w| {
        w.csi_host_sys_clk_en().set_bit();
        w.csi_brg_sys_clk_en().set_bit();
        w.gdma_sys_clk_en().set_bit()
    });
    clocks
        .soc_clk_ctrl0()
        .modify(|_, w| w.gdma_cpu_clk_en().set_bit());
    // The D-PHY's setup runs at 20 MHz.
    clocks
        .ref_clk_ctrl2()
        .modify(|_, w| w.ref_20m_clk_en().set_bit());
    // SAFETY: source 0 is the 20 MHz.
    clocks
        .peri_clk_ctrl03()
        .modify(|_, w| unsafe { w.mipi_csi_dphy_clk_src_sel().bits(0) });
    clocks
        .peri_clk_ctrl03()
        .modify(|_, w| w.mipi_csi_dphy_cfg_clk_en().clear_bit());
    clocks
        .peri_clk_ctrl03()
        .modify(|_, w| w.mipi_csi_dphy_cfg_clk_en().set_bit());
    // The ISP runs at 240 MHz by 3.
    // SAFETY: source 1 is the 240 MHz, and the divider counts from 0.
    clocks
        .peri_clk_ctrl25()
        .modify(|_, w| unsafe { w.isp_clk_src_sel().bits(1).isp_clk_en().set_bit() });
    // SAFETY: as above.
    clocks
        .peri_clk_ctrl26()
        .modify(|_, w| unsafe { w.isp_clk_div_num().bits(2) });
}

/// The bridge from the lanes to the FIFO. Its clock is the D-PHY's setup's
/// too, so it comes first.
#[expect(unsafe_code, reason = "registers without a driver")]
fn start_bridge(on: &Registers, width: u16, height: u16) {
    let bridge = on.bridge;
    bridge
        .csi_en()
        .modify(|_, w| w.csi_brig_rst().set_bit().csi_brig_en().clear_bit());
    bridge.csi_en().modify(|_, w| w.csi_brig_rst().clear_bit());
    bridge
        .host_ctrl()
        .modify(|_, w| w.csi_enableclk().set_bit().csi_cfg_clk_en().set_bit());
    bridge.int_ena().reset();
    // SAFETY: the values fit their fields, and mean what the constants say.
    unsafe {
        bridge
            .buf_flow_ctl()
            .modify(|_, w| w.csi_buf_afull_thrd().bits(ALMOST_FULL));
        bridge.data_type_cfg().write(|w| {
            w.data_type_min()
                .bits(PIXELS_FROM)
                .data_type_max()
                .bits(PIXELS_TO)
        });
        bridge.frame_cfg().modify(|_, w| {
            w.vadr_num().bits(height).hadr_num().bits(width);
            // Too many or too few lines are an error.
            w.vadr_num_check().set_bit()
        });
        bridge.dma_req_cfg().modify(|_, w| {
            w.dma_burst_len().bits(BURST_WORDS);
            w.dma_cfg_upd_by_blk().clear_bit();
            w.dma_force_rd_status().clear_bit();
            // The DMA counts the bytes.
            w.csi_dma_flow_controller().clear_bit()
        });
    }
    // Pixels stay as they come.
    bridge
        .host_cm_ctrl()
        .modify(|_, w| w.csi_host_cm_en().set_bit().csi_host_cm_bypass().set_bit());
}

/// The lanes and their packets.
#[expect(unsafe_code, reason = "registers without a driver")]
fn start_host(on: &Registers, lane_mbps: u16) {
    let host = on.host;
    host.phy_shutdownz()
        .modify(|_, w| w.phy_shutdownz().clear_bit());
    host.dphy_rstz().modify(|_, w| w.dphy_rstz().clear_bit());
    host.csi2_resetn()
        .modify(|_, w| w.csi2_resetn().clear_bit());

    let clock = |high: bool, clear: bool| {
        host.phy_test_ctrl0()
            .write(|w| w.phy_testclk().bit(high).phy_testclr().bit(clear));
    };
    // SAFETY: any byte is data for the D-PHY's setup, here its registers and
    // their values from ESP-IDF.
    let data = |address: bool, byte: u8| unsafe {
        host.phy_test_ctrl1()
            .write(|w| w.phy_testen().bit(address).phy_testdin().bits(byte));
    };
    data(true, 0);
    clock(false, true);
    clock(false, false);
    // Register 0x44 is the lanes' speed.
    for (address, byte) in [(true, 0x44), (false, speed_range(lane_mbps) << 1)] {
        data(address, byte);
        clock(true, false);
        clock(false, false);
    }

    host.phy_shutdownz()
        .modify(|_, w| w.phy_shutdownz().set_bit());
    host.dphy_rstz().modify(|_, w| w.dphy_rstz().set_bit());
    host.csi2_resetn().modify(|_, w| w.csi2_resetn().set_bit());
    // SAFETY: two lanes: it counts from 0.
    host.n_lanes().modify(|_, w| unsafe { w.n_lanes().bits(1) });
    // Set, it is off.
    host.vc_extension().modify(|_, w| w.vcx().set_bit());
    host.scrambling()
        .modify(|_, w| w.scramble_enable().clear_bit());
    // Without this it reports no error at all.
    // SAFETY: each bit lets one error show; no interrupt is connected.
    unsafe {
        host.int_msk_phy_fatal().write(|w| w.bits(u32::MAX));
        host.int_msk_pkt_fatal().write(|w| w.bits(u32::MAX));
        host.int_msk_bndry_frame_fatal().write(|w| w.bits(u32::MAX));
        host.int_msk_seq_frame_fatal().write(|w| w.bits(u32::MAX));
        host.int_msk_crc_frame_fatal().write(|w| w.bits(u32::MAX));
        host.int_msk_pld_crc_fatal().write(|w| w.bits(u32::MAX));
        host.int_msk_data_id().write(|w| w.bits(u32::MAX));
        host.int_msk_ecc_corrected().write(|w| w.bits(u32::MAX));
        host.int_msk_phy().write(|w| w.bits(u32::MAX));
    }
}

/// The receiver's `INT_ST_MAIN`, cleared: a bit stays until its group's own
/// register is read. Only those that are set are: another may come meanwhile.
fn take_host_errors(on: &Registers) -> u32 {
    let host = on.host;
    let errors = host.int_st_main().read();
    if errors.st_status_int_phy_fatal().bit() {
        host.int_st_phy_fatal().read();
    }
    if errors.st_status_int_pkt_fatal().bit() {
        host.int_st_pkt_fatal().read();
    }
    if errors.st_status_int_bndry_frame_fatal().bit() {
        host.int_st_bndry_frame_fatal().read();
    }
    if errors.st_status_int_seq_frame_fatal().bit() {
        host.int_st_seq_frame_fatal().read();
    }
    if errors.st_status_int_crc_frame_fatal().bit() {
        host.int_st_crc_frame_fatal().read();
    }
    if errors.st_status_int_pld_crc_fatal().bit() {
        host.int_st_pld_crc_fatal().read();
    }
    if errors.st_status_int_data_id().bit() {
        host.int_st_data_id().read();
    }
    if errors.st_status_int_ecc_corrected().bit() {
        host.int_st_ecc_corrected().read();
    }
    if errors.st_status_int_phy().bit() {
        host.int_st_phy().read();
    }
    errors.bits()
}

/// The image processor, which every picture goes through, also when it
/// changes nothing.
#[expect(unsafe_code, reason = "registers without a driver")]
fn start_isp(on: &Registers, width: u16, height: u16, pixels: Pixels) {
    let isp = on.isp;
    // SAFETY: 0 is every stage off.
    unsafe {
        isp.cntl().write(|w| w.bits(0));
        isp.int_ena().write(|w| w.bits(0));
        isp.int_clr().write(|w| w.bits(u32::MAX));
        isp.clk_en().write(|w| w.bits(0).clk_en().set_bit());
    }
    // Changes count from the next picture.
    // SAFETY: 2 is that.
    isp.shadow_reg_ctrl()
        .modify(|_, w| unsafe { w.shadow_update_sel().bits(2) });
    // Its size is counted from 0. A line that only passes through is one of
    // 32-bit words.
    let (line, order) = match pixels {
        Pixels::Raw => (width / 4, 0),
        Pixels::Yuv420(bayer) => (width, bayer as u8),
    };
    // SAFETY: the values fit their fields; 0 is what is not set.
    unsafe {
        isp.frame_cfg().write(|w| {
            w.bits(0)
                .vadr_num()
                .bits(height - 1)
                .hadr_num()
                .bits(line - 1)
                .bayer_mode()
                .bits(order)
        });
    }
    match pixels {
        Pixels::Raw => {
            // SAFETY: from the lanes, 0, and every stage off.
            unsafe {
                isp.cntl()
                    .write(|w| w.bits(0).isp_in_src().bits(0).mipi_data_en().set_bit());
            }
        }
        Pixels::Yuv420(_) => {
            set_curve(isp);
            // SAFETY: 0 is BT.601 in full range.
            unsafe { isp.yuv_format().write(|w| w.bits(0)) };
            // SAFETY: 8-bit raw data, 0, from the lanes, 0, to 4:2:0, 3.
            unsafe {
                isp.cntl().write(|w| {
                    w.bits(0).isp_data_type().bits(0).isp_in_src().bits(0);
                    w.isp_out_type().bits(3);
                    w.demosaic_en().set_bit().gamma_en().set_bit();
                    w.rgb2yuv_en().set_bit();
                    w.mipi_data_en().set_bit().isp_en().set_bit()
                });
            }
        }
    }
}

/// The brightness curve, the same for each colour.
#[expect(unsafe_code, reason = "registers without a driver")]
fn set_curve(isp: &esp32p4::isp::RegisterBlock) {
    const REGISTERS: ([u32; 2], [u32; 4]) = csi_gamma::registers(&CURVE);
    let ([x1, x2], [y1, y2, y3, y4]) = REGISTERS;
    // SAFETY: `csi_gamma` puts the curve in the registers' form.
    unsafe {
        isp.gamma_rx1().write(|w| w.bits(x1));
        isp.gamma_rx2().write(|w| w.bits(x2));
        isp.gamma_ry1().write(|w| w.bits(y1));
        isp.gamma_ry2().write(|w| w.bits(y2));
        isp.gamma_ry3().write(|w| w.bits(y3));
        isp.gamma_ry4().write(|w| w.bits(y4));
        isp.gamma_gx1().write(|w| w.bits(x1));
        isp.gamma_gx2().write(|w| w.bits(x2));
        isp.gamma_gy1().write(|w| w.bits(y1));
        isp.gamma_gy2().write(|w| w.bits(y2));
        isp.gamma_gy3().write(|w| w.bits(y3));
        isp.gamma_gy4().write(|w| w.bits(y4));
        isp.gamma_bx1().write(|w| w.bits(x1));
        isp.gamma_bx2().write(|w| w.bits(x2));
        isp.gamma_by1().write(|w| w.bits(y1));
        isp.gamma_by2().write(|w| w.bits(y2));
        isp.gamma_by3().write(|w| w.bits(y3));
        isp.gamma_by4().write(|w| w.bits(y4));
    }
    isp.gamma_ctrl().modify(|_, w| w.gamma_update().set_bit());
}

/// The DMA channel: from the FIFO, as fast as it asks.
#[expect(unsafe_code, reason = "registers without a driver")]
fn start_dma(on: &Registers) {
    on.dma
        .cfg0()
        .modify(|_, w| w.dmac_en().set_bit().int_en().clear_bit());
    enable_channel(on, false);
    let channel = on.dma.ch(0);
    // SAFETY: values from ESP-IDF's channel, but for who counts, and for one
    // write under way at a time, without which writes to PSRAM can stall (esp-rs/esp-hal#6739).
    unsafe {
        channel.cfg0().write(|w| {
            w.ch1_src_multblk_type()
                .bits(0)
                .ch1_dst_multblk_type()
                .bits(0)
        });
        channel.cfg1().write(|w| {
            // From a peripheral, 1, to memory, and this channel counts.
            w.ch1_tt_fc()
                .bits(2)
                .ch1_src_per()
                .bits(1)
                .ch1_dst_per()
                .bits(0);
            w.ch1_hs_sel_src().clear_bit().ch1_hs_sel_dst().clear_bit();
            w.ch1_ch_prior().bits(1);
            // Reads and writes under way at a time, from 0.
            w.ch1_src_osr_lmt().bits(4).ch1_dst_osr_lmt().bits(0)
        });
        channel.sstatar0().write(|w| w.bits(FIFO));
        channel.dstatar0().write(|w| w.bits(0));
        // `INTSTATUS0` holds only what is enabled here; no interrupt comes.
        channel
            .intstatus_enable0()
            .write(|w| w.bits(DMA_DONE | DMA_ERRORS | 0xF << 28));
        channel.intsignal_enable0().write(|w| w.bits(0));
        channel.intclear0().write(|w| w.bits(u32::MAX));
    }
}

#[expect(unsafe_code, reason = "registers without a driver")]
fn enable_channel(on: &Registers, enable: bool) {
    // SAFETY: channel 0's bit, with the bit that lets it change.
    unsafe { on.dma.chen0().write(|w| w.bits(1 << 8 | u32::from(enable))) };
}

/// Stop the DMA channel, then the bridge, which has to answer the channel's
/// last reads. Whether the channel stopped.
#[expect(unsafe_code, reason = "registers without a driver")]
fn stop(on: &Registers) -> bool {
    // Until an abort is over, its bit stays set too.
    let running = || (on.dma.chen0().read().bits() | on.dma.chen1().read().bits()) & 1 != 0;
    let wait = |time: Duration| {
        let since = Instant::now();
        while running() && since.elapsed() < time {}
    };
    if running() {
        enable_channel(on, false);
        wait(STOP);
    }
    if running() {
        // SAFETY: channel 0's abort bit, with the bit that lets it change.
        unsafe { on.dma.chen1().write(|w| w.bits(1 << 8 | 1)) };
        wait(Duration::from_millis(5));
    }
    on.bridge
        .csi_en()
        .modify(|_, w| w.csi_brig_en().clear_bit());
    !running()
}
