//! Signed updates of the program itself, for a board with two program slots.
//!
//! An update is an ESP-IDF application image behind ab-boot's signed header
//! ([`ab_boot::update`]). [`Updates::begin`] checks the header before
//! anything is written: signed by a key the program holds, for this product,
//! and newer than what runs. The image goes to the slot the program does not
//! run from, and is only selected once all of it matches the header, both as
//! it came and as the flash gives it back.
//!
//! The new program is then on trial. ESP-IDF's bootloader, built with
//! `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` (`scripts/bootloader.sh`), starts
//! it once, and goes back to the old one at the next reset unless the program
//! has called [`Updates::confirm`]. So a program should keep a watchdog that
//! resets the chip when it does not get that far.
//!
//! Writing flash stops both cores for up to a few tens of milliseconds at a
//! time.

use ab_boot::update::{HEADER_SIZE, PublicKey, Update, Verifier};
use esp_bootloader_esp_idf::{
    ota::OtaImageState,
    ota_updater::OtaUpdater,
    partitions::{self, FlashStorage, PARTITION_TABLE_MAX_LEN},
};
use esp_hal::{
    flash::{Config, ConfigError},
    peripherals::FLASH,
};

/// What flash erases at once.
const SECTOR: usize = FlashStorage::SECTOR_SIZE as usize;
/// An application image's first byte.
const IMAGE_START: u8 = 0xE9;

/// Why an update did not go in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The header or the image is refused.
    Refused(ab_boot::update::Error),
    /// Signed, but no application image.
    NotAnImage,
    /// The flash failed, or the board has no two slots.
    Flash(partitions::Error),
    /// What the flash gives back is not what was written.
    ReadBack,
}

impl From<ab_boot::update::Error> for Error {
    fn from(error: ab_boot::update::Error) -> Self {
        Self::Refused(error)
    }
}

impl From<partitions::Error> for Error {
    fn from(error: partitions::Error) -> Self {
        Self::Flash(error)
    }
}

/// The board's program slots.
pub struct Updates<'d> {
    flash: FlashStorage<'d>,
    table: [u8; PARTITION_TABLE_MAX_LEN],
}

impl<'d> Updates<'d> {
    /// Take the flash.
    ///
    /// # Errors
    ///
    /// The flash chip does not say what it is.
    pub fn new(flash: FLASH<'d>) -> Result<Self, ConfigError> {
        Ok(Self {
            flash: FlashStorage::new(flash, Config::default())?,
            table: [0; PARTITION_TABLE_MAX_LEN],
        })
    }

    fn slots(&mut self) -> Result<OtaUpdater<'_, 'd>, partitions::Error> {
        OtaUpdater::new(&mut self.flash, &mut self.table)
    }

    /// Whether the program running is an update nobody has confirmed: the
    /// next reset goes back to the one before.
    ///
    /// # Errors
    ///
    /// The flash failed, or the board has no two slots.
    pub fn on_trial(&mut self) -> Result<bool, Error> {
        match self.slots()?.current_ota_state() {
            Ok(state) => Ok(state == OtaImageState::PendingVerify),
            // Nothing was ever selected: the first slot runs.
            Err(partitions::Error::InvalidState) => Ok(false),
            Err(error) => Err(error.into()),
        }
    }

    /// Keep the program that is on trial.
    ///
    /// # Errors
    ///
    /// The flash failed, or the board has no two slots.
    pub fn confirm(&mut self) -> Result<(), Error> {
        Ok(self.slots()?.set_current_ota_state(OtaImageState::Valid)?)
    }

    /// Check an update's `header`: for `product`, signed by one of `keys` and
    /// newer than `running`. The image then goes to the [`Install`].
    ///
    /// # Errors
    ///
    /// The header is refused, or the board has no two slots.
    pub fn begin(
        &mut self,
        header: &[u8; HEADER_SIZE],
        product: &[u8],
        keys: &[PublicKey],
        running: u64,
    ) -> Result<Install<'_, 'd>, Error> {
        let room = self.slots()?.next_partition()?.0.capacity();
        let room = u32::try_from(room).unwrap_or(u32::MAX);
        let update = Update::parse(header, product, keys, running, room)?;
        Ok(Install {
            came: update.verifier(),
            update,
            updates: self,
            sector: [0; SECTOR],
            filled: 0,
            written: 0,
        })
    }
}

/// An update on its way into the spare slot. Dropped, it leaves the program
/// as it was.
pub struct Install<'a, 'd> {
    updates: &'a mut Updates<'d>,
    update: Update,
    /// Digests the image as it comes.
    came: Verifier,
    sector: [u8; SECTOR],
    /// The bytes waiting in `sector`.
    filled: usize,
    /// The bytes in flash.
    written: u32,
}

impl Install<'_, '_> {
    /// The image's length in bytes.
    #[must_use]
    pub fn length(&self) -> u32 {
        self.update.length
    }

    /// Take the image's next bytes, writing each sector they fill.
    ///
    /// # Errors
    ///
    /// It is no application image, it is longer than its header says, or the
    /// flash failed.
    pub fn write(&mut self, mut bytes: &[u8]) -> Result<(), Error> {
        while !bytes.is_empty() {
            let space = self.sector.get_mut(self.filled..).unwrap_or_default();
            let (now, later) = bytes.split_at(space.len().min(bytes.len()));
            if let Some(space) = space.get_mut(..now.len()) {
                space.copy_from_slice(now);
            }
            self.filled += now.len();
            bytes = later;
            if self.filled == SECTOR {
                self.flush()?;
            }
        }
        Ok(())
    }

    fn flush(&mut self) -> Result<(), Error> {
        let bytes = self.sector.get(..self.filled).unwrap_or_default();
        if self.written == 0 && bytes.first() != Some(&IMAGE_START) {
            return Err(Error::NotAnImage);
        }
        let end = u32::try_from(self.filled).map_or(u32::MAX, |len| self.written + len);
        if end > self.update.length {
            return Err(ab_boot::update::Error::Digest.into());
        }
        self.came.update(bytes);
        // Flash is written in whole words.
        let padded = self.filled.next_multiple_of(4);
        if let Some(padding) = self.sector.get_mut(self.filled..padded) {
            padding.fill(0xFF);
        }
        let mut slots = self.updates.slots()?;
        let (mut slot, _) = slots.next_partition()?;
        slot.erase(self.written, self.written + FlashStorage::SECTOR_SIZE)?;
        slot.write(self.written, self.sector.get(..padded).unwrap_or_default())?;
        self.written = end;
        self.filled = 0;
        Ok(())
    }

    /// The image is complete: check it and select it. The next reset starts
    /// it, on trial.
    ///
    /// # Errors
    ///
    /// It does not match its header, or the flash failed. The program then
    /// stays as it was.
    pub fn finish(mut self) -> Result<(), Error> {
        if self.filled > 0 {
            self.flush()?;
        }
        self.came.finish()?;

        let mut slots = self.updates.slots()?;
        let mut kept = self.update.verifier();
        let mut at = 0;
        while at < self.update.length {
            let left = usize::try_from(self.update.length - at).unwrap_or(SECTOR);
            let bytes = self.sector.get_mut(..left.min(SECTOR)).unwrap_or_default();
            slots.next_partition()?.0.read(at, bytes)?;
            kept.update(bytes);
            at += FlashStorage::SECTOR_SIZE;
        }
        kept.finish().map_err(|_| Error::ReadBack)?;

        slots.activate_next_partition()?;
        slots.set_current_ota_state(OtaImageState::New)?;
        Ok(())
    }
}
