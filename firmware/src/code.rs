//! A secret in an address, for what is not open to all of the network.

use core::fmt;

use esp_bootloader_esp_idf::partitions::{
    self, FlashStorage, PARTITION_TABLE_MAX_LEN, read_partition_table,
};

use esp32p4_boards::random;

/// Where [`Code::kept`] keeps it: this partition's first bytes.
const PARTITION: &str = "code";
const MAGIC: [u8; 8] = *b"CODE\0\0\0\x01";

/// 64 random bits, shown as 16 hex digits.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Code(u64);

impl fmt::Display for Code {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:016x}", self.0)
    }
}

impl Code {
    /// A new one. It needs a source as [`random::secret`] does.
    #[must_use]
    pub fn random() -> Self {
        let secret = random::secret();
        Self(u64::from_le_bytes(core::array::from_fn(|at| secret[at])))
    }

    /// The board's own, the same after each start and update: the one in
    /// flash, or a new one that is then kept there.
    ///
    /// # Errors
    ///
    /// The flash failed, or has no partition for it.
    ///
    /// # Panics
    ///
    /// As [`random::secret`], when it needs a new one.
    pub fn kept(flash: &mut FlashStorage<'_>) -> Result<Self, partitions::Error> {
        let mut table = [0; PARTITION_TABLE_MAX_LEN];
        let table = read_partition_table(flash, &mut table)?;
        let entry = table
            .iter()
            .find(|entry| entry.label_as_str() == PARTITION)
            .ok_or(partitions::Error::Invalid)?;
        let mut kept = entry.as_auto_flash_region(flash);

        // The magic, the code, and the code's complement.
        let mut bytes = [0; 24];
        kept.read(0, &mut bytes)?;
        let word = |at: usize| {
            bytes
                .get(at..)
                .and_then(<[u8]>::first_chunk)
                .map_or(0, |bytes| u64::from_le_bytes(*bytes))
        };
        if bytes.starts_with(&MAGIC) && word(8) == !word(16) {
            return Ok(Self(word(8)));
        }
        let code = Self::random();
        bytes[..8].copy_from_slice(&MAGIC);
        bytes[8..16].copy_from_slice(&code.0.to_le_bytes());
        bytes[16..].copy_from_slice(&(!code.0).to_le_bytes());
        kept.erase(0, FlashStorage::SECTOR_SIZE)?;
        kept.write(0, &bytes)?;
        Ok(code)
    }

    /// Whether `given` is it.
    #[must_use]
    pub fn is(self, given: &str) -> bool {
        given.len() == 16
            && given.bytes().all(|digit| digit.is_ascii_hexdigit())
            && u64::from_str_radix(given, 16) == Ok(self.0)
    }
}
