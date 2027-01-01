//! SDIO interface.
//!
//! Speaks the esp-hosted SDIO transport protocol on top of the [`sdio`] crate's
//! [`SdioCard`]. Works with both `esp-hosted-mcu` and `esp-hosted-fg`.
//!
//! # Packet and streaming mode
//!
//! In *packet mode* each new-packet interrupt maps to a single packet.
//! `esp-hosted-fg` is always packet mode. In *streaming mode*, the default
//! for `esp-hosted-mcu`, the co-processor puts several packets back to back
//! in one transfer, each with its own header. Both work: whatever is pending
//! is read into a stream buffer and handed out one packet at a time.
//!
//! The SDIO payload checksum may be on (the co-processor's default) or off.

use ::sdio::sdio::SdioCard;
use ::sdio::{MmcBus, MmcError};
use aligned::{A4, Aligned};
use embassy_time::{Delay, Duration, Instant, Timer};

use crate::{Interface, PayloadHeader};

const SDIO_FUNC_1: u8 = 1;
const FUNC1_MASK: u8 = 1 << 1;

/// Host-to-co-processor interrupt bit that opens the data path.
const ESP_OPEN_DATA_PATH: u8 = 1 << 0;

// Co-processor registers, masked with `ESP_ADDRESS_MASK` (0x3FF).
const REG_INT_RAW: u32 = 0x050;
const REG_TOKEN_RDATA: u32 = 0x044;
const REG_PACKET_LEN: u32 = 0x060;
const REG_INT_CLR: u32 = 0x0D4;
const REG_HOST_TO_SLAVE_INTR: u32 = 0x08C; // scratch register 7

const NEW_PACKET_INT: u32 = 1 << 23;
/// The co-processor's queue to the radio is nearly full, and has room again.
const START_THROTTLE_INT: u32 = 1 << 7;
const STOP_THROTTLE_INT: u32 = 1 << 6;
/// The longest pause, should its end be missed.
const MAX_PAUSE: Duration = Duration::from_millis(100);

/// CMD53 data window end; data is transferred to/from `ESP_DATA_END_ADDR - len`.
const ESP_DATA_END_ADDR: u32 = 0x1F800;
const ESP_BLOCK_SIZE: usize = 512;

const ESP_RX_BYTE_MAX: u32 = 0x10_0000;
const ESP_LEN_MASK: u32 = 0x0F_FFFF;
const ESP_TX_BUFFER_MAX: u32 = 0x1000;
const ESP_TX_BUFFER_MASK: u32 = 0x0FFF;
/// Co-processor RX buffer size; one packet uses `ceil(len / this)` buffers.
const ESP_RX_BUFFER_SIZE: usize = 1536;

/// Longest single read from the co-processor; more pending data is read in
/// further transfers.
const READ_CHUNK: usize = 8 * ESP_BLOCK_SIZE;
/// Received bytes not yet handed out: a chunk plus a packet cut off at its end.
const STREAM_SIZE: usize = READ_CHUNK + 2048;

/// SDIO interface for esp-hosted.
///
/// Wraps an [`SdioCard`]. Pass the [`MmcBus`] to be used.
pub struct SdioInterface<B: MmcBus> {
    card: SdioCard<B, Delay>,
    freq: u32,
    tx_buf_count: u32,
    rx_byte_count: u32,
    /// Last buffer-grant count read from `TOKEN_RDATA`. Cached so TX doesn't read
    /// the register on every packet; refreshed only when credits run out.
    cached_granted: u32,
    /// Block-aligned landing area for reads from the co-processor.
    chunk: Aligned<A4, [u8; READ_CHUNK]>,
    /// Received packets, back to back, from `stream_start` to `stream_end`.
    stream: [u8; STREAM_SIZE],
    stream_start: usize,
    stream_end: usize,
    /// The last read left bytes on the co-processor.
    more_pending: bool,
    /// The co-processor asked for no network data until then.
    paused_until: Option<Instant>,
}

impl<B: MmcBus> SdioInterface<B> {
    const MAX_WRITE_BUF_RETRIES: u8 = 50;

    /// Create a new SDIO interface targeting `freq_hz` (clamped during acquisition).
    pub fn new(bus: B, freq_hz: u32) -> Self {
        Self {
            card: SdioCard::new_uninit(bus, Delay),
            freq: freq_hz,
            tx_buf_count: 0,
            rx_byte_count: 0,
            cached_granted: 0,
            chunk: Aligned([0; READ_CHUNK]),
            stream: [0; STREAM_SIZE],
            stream_start: 0,
            stream_end: 0,
            more_pending: false,
            paused_until: None,
        }
    }

    /// Length of the first whole packet in the stream buffer, if there is one.
    fn next_packet_len(&self) -> Option<usize> {
        let pending = &self.stream[self.stream_start..self.stream_end];
        if pending.len() < PayloadHeader::SIZE {
            return None;
        }
        let header = PayloadHeader::from_bytes(pending[..PayloadHeader::SIZE].try_into().unwrap());
        let len = usize::from(header.offset) + usize::from(header.len);
        (len >= PayloadHeader::SIZE && len <= pending.len()).then_some(len)
    }

    /// Copies the next whole packet into `buffer`; returns its length, or 0.
    fn take_packet(&mut self, buffer: &mut Aligned<A4, [u8]>) -> usize {
        let Some(len) = self.next_packet_len() else {
            return 0;
        };
        let start = self.stream_start;
        if len > buffer.len() {
            warn!("sdio: rx packet length {} exceeds buffer, dropping", len);
            self.stream_start = self.stream_end;
            return 0;
        }
        buffer[..len].copy_from_slice(&self.stream[start..start + len]);
        self.stream_start += len;
        if self.stream_start == self.stream_end {
            self.stream_start = 0;
            self.stream_end = 0;
        }
        len
    }

    async fn try_init(&mut self) -> Result<(), MmcError> {
        self.card
            .reacquire(self.freq)
            .await
            .inspect_err(|e| warn!("sdio: reacquire failed: {:?}", e))?;

        self.tx_buf_count = 0;
        self.rx_byte_count = 0;
        self.cached_granted = 0;
        self.stream_start = 0;
        self.stream_end = 0;
        self.more_pending = false;
        self.paused_until = None;

        self.card.enable_functions(FUNC1_MASK).await?;
        self.card.set_block_size(0, ESP_BLOCK_SIZE as u16).await?;
        self.card.set_block_size(1, ESP_BLOCK_SIZE as u16).await?;
        self.card.enable_interrupts(FUNC1_MASK).await?;
        self.card
            .cmd52_write(SDIO_FUNC_1, REG_HOST_TO_SLAVE_INTR, ESP_OPEN_DATA_PATH)
            .await?;

        Ok(())
    }

    async fn read_reg32(&mut self, addr: u32) -> Result<u32, MmcError> {
        let mut buf: Aligned<A4, [u8; 4]> = Aligned([0; 4]);
        self.card.cmd53_read_bytes(SDIO_FUNC_1, true, addr, &mut buf).await?;
        Ok(u32::from_le_bytes(*buf))
    }

    async fn write_reg32(&mut self, addr: u32, val: u32) -> Result<(), MmcError> {
        let buf: Aligned<A4, [u8; 4]> = Aligned(val.to_le_bytes());
        self.card.cmd53_write_bytes(SDIO_FUNC_1, true, addr, &buf).await?;
        Ok(())
    }

    /// Read `INT_RAW` and `PACKET_LEN` in a single CMD53, returning
    /// `(interrupts, raw_packet_len)`.
    async fn read_status(&mut self) -> Result<(u32, u32), MmcError> {
        /// Length of the combined status read (`INT_RAW`..=`PACKET_LEN`), in bytes.
        const REG_STATUS_LEN: usize = (REG_PACKET_LEN - REG_INT_RAW + 4) as usize;
        /// Offset of `PACKET_LEN` within the combined status read.
        const PACKET_LEN_OFFSET: usize = (REG_PACKET_LEN - REG_INT_RAW) as usize;

        let mut buf = Aligned([0; REG_STATUS_LEN]);
        self.card
            .cmd53_read_bytes(SDIO_FUNC_1, true, REG_INT_RAW, &mut buf)
            .await?;
        let interrupts = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
        let packet_len = u32::from_le_bytes([
            buf[PACKET_LEN_OFFSET],
            buf[PACKET_LEN_OFFSET + 1],
            buf[PACKET_LEN_OFFSET + 2],
            buf[PACKET_LEN_OFFSET + 3],
        ]);
        Ok((interrupts, packet_len))
    }

    /// Write `len` bytes via a single block-only CMD53. The tail up to the block
    /// boundary is sent from `buffer` and discarded by the co-processor.
    async fn write_data(&mut self, buffer: &Aligned<A4, [u8]>, len: usize) -> Result<(), MmcError> {
        let blocks_n = len.div_ceil(ESP_BLOCK_SIZE);
        // SAFETY: see `read_data`.
        let blocks: &[Aligned<A4, [u8; ESP_BLOCK_SIZE]>] = unsafe {
            core::slice::from_raw_parts(buffer.as_ptr() as *const Aligned<A4, [u8; ESP_BLOCK_SIZE]>, blocks_n)
        };
        self.card
            .cmd53_write_blocks::<ESP_BLOCK_SIZE>(SDIO_FUNC_1, true, ESP_DATA_END_ADDR - len as u32, blocks)
            .await?;
        Ok(())
    }

    fn has_credit(&self, buf_needed: u32) -> bool {
        self.cached_granted.wrapping_sub(self.tx_buf_count) & ESP_TX_BUFFER_MASK >= buf_needed
    }

    async fn write_packet(&mut self, buffer: &Aligned<A4, [u8]>, tx_len: usize) -> Result<(), MmcError> {
        let buf_needed = tx_len.div_ceil(ESP_RX_BUFFER_SIZE) as u32;

        let mut retries = Self::MAX_WRITE_BUF_RETRIES;
        loop {
            // Common path: spend a cached credit without touching the bus.
            if self.has_credit(buf_needed) {
                break;
            }

            // Out of cached credits: refresh from the co-processor.
            let token = self.read_reg32(REG_TOKEN_RDATA).await?;
            self.cached_granted = (token >> 16) & ESP_TX_BUFFER_MASK;

            if self.has_credit(buf_needed) {
                break;
            }
            retries -= 1;
            if retries == 0 {
                warn!("sdio: no write buffers on co-processor, dropping packet");
                return Ok(());
            }
            Timer::after_millis(1).await;
        }
        // The block-only write rounds up to a whole block, so guard the padded length.
        if tx_len.div_ceil(ESP_BLOCK_SIZE) * ESP_BLOCK_SIZE > buffer.len() {
            warn!("sdio: tx packet length {} exceeds buffer", tx_len);
            return Ok(());
        }

        self.write_data(buffer, tx_len).await?;
        self.tx_buf_count = (self.tx_buf_count + buf_needed) % ESP_TX_BUFFER_MAX;

        Ok(())
    }

    /// Reads what the co-processor has pending, up to one chunk, onto the end
    /// of the stream buffer. Returns the number of bytes read.
    async fn read_stream(&mut self) -> Result<usize, MmcError> {
        // First, so that a failure below waits for an interrupt before the next try.
        self.more_pending = false;
        let (interrupts, raw) = self.read_status().await?;
        const HANDLED: u32 = NEW_PACKET_INT | START_THROTTLE_INT | STOP_THROTTLE_INT;
        if interrupts & HANDLED != 0 {
            self.write_reg32(REG_INT_CLR, interrupts).await?;
        }
        if interrupts & START_THROTTLE_INT != 0 {
            self.paused_until = Some(Instant::now() + MAX_PAUSE);
        }
        if interrupts & STOP_THROTTLE_INT != 0 {
            self.paused_until = None;
        }

        // Counted in bytes read, so data left from an earlier partial read
        // shows here without a new interrupt.
        let raw = raw & ESP_LEN_MASK;
        let pending = (raw.wrapping_sub(self.rx_byte_count) & ESP_LEN_MASK) as usize;
        if pending == 0 {
            return Ok(0);
        }
        // The data window is no longer than this. Its heartbeats then stop
        // coming through too, and the runner ends.
        if pending >= ESP_DATA_END_ADDR as usize {
            warn!("sdio: {} bytes pending, impossible", pending);
            return Ok(0);
        }

        // Keep the unread bytes at the front, so a chunk always fits after them.
        if self.stream_start > 0 {
            self.stream.copy_within(self.stream_start..self.stream_end, 0);
            self.stream_end -= self.stream_start;
            self.stream_start = 0;
        }
        let len = pending.min(READ_CHUNK).min(STREAM_SIZE - self.stream_end);
        if len == 0 {
            warn!("sdio: stream buffer full, dropping it");
            self.stream_end = 0;
            return Ok(0);
        }

        // Each read's address encodes the bytes still pending, so a partial
        // read leaves the rest for the next one.
        let blocks_n = len.div_ceil(ESP_BLOCK_SIZE);
        // SAFETY: `chunk` is A4-aligned and holds `READ_CHUNK` bytes, a whole
        // number of blocks no fewer than `blocks_n`.
        let blocks: &mut [Aligned<A4, [u8; ESP_BLOCK_SIZE]>] = unsafe {
            core::slice::from_raw_parts_mut(self.chunk.as_mut_ptr() as *mut Aligned<A4, [u8; ESP_BLOCK_SIZE]>, blocks_n)
        };
        self.card
            .cmd53_read_blocks::<ESP_BLOCK_SIZE>(SDIO_FUNC_1, true, ESP_DATA_END_ADDR - pending as u32, blocks)
            .await?;
        self.rx_byte_count = (self.rx_byte_count + len as u32) % ESP_RX_BYTE_MAX;

        self.stream[self.stream_end..self.stream_end + len].copy_from_slice(&self.chunk[..len]);
        self.stream_end += len;
        self.more_pending = pending > len;
        Ok(len)
    }
}

impl<B: MmcBus> Interface for SdioInterface<B> {
    async fn init(&mut self, cold_boot: bool) {
        if !cold_boot {
            Timer::after_secs(2).await;
        }

        loop {
            match self.try_init().await {
                Ok(()) => {
                    info!("sdio: co-processor ready");
                    return;
                }
                Err(e) => {
                    warn!("sdio: init failed, retrying: {:?}", e);
                    Timer::after_millis(100).await;
                }
            }
        }
    }

    async fn wait_for_handshake(&mut self) {}

    fn paused_until(&self) -> Option<Instant> {
        self.paused_until
    }

    async fn wait_for_ready(&mut self) {
        // Packets left from a streamed transfer, or bytes still pending on
        // the co-processor after a partial read, need no new interrupt.
        if self.next_packet_len().is_some() || self.more_pending {
            return;
        }
        if let Err(e) = self.card.wait_for_event().await {
            warn!("sdio: wait_for_event failed: {:?}", e);
        }
    }

    async fn transfer(&mut self, buffer: &mut Aligned<A4, [u8]>, tx_len: usize) {
        if tx_len > 0
            && let Err(e) = self.write_packet(buffer, tx_len).await
        {
            warn!("sdio: tx failed: {:?}", e);
        }

        let mut received = self.take_packet(buffer);
        if received == 0 {
            match self.read_stream().await {
                Ok(_) => received = self.take_packet(buffer),
                Err(e) => warn!("sdio: rx failed: {:?}", e),
            }
        }

        if received == 0 {
            buffer[..PayloadHeader::SIZE].fill(0);
        }
    }
}
