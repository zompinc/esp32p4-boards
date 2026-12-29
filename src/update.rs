//! Signed updates of the program itself, for a board with two program slots.
//!
//! An update is an ESP-IDF application image behind ab-boot's signed header
//! ([`ab_boot::update`]). [`Updates::begin`] checks before anything is
//! written: the header is signed by a key the program holds, for this
//! product and newer than what runs, and the same key signed it for this one
//! connection ([`link`]). The image goes to the slot the program does not run
//! from. Its first sector is written last, once all of it matches the header,
//! both as it came and as the flash gives it back: until then, that slot
//! holds nothing the bootloader would start.
//!
//! The new program is then on trial. ESP-IDF's bootloader, built with
//! `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` (`scripts/bootloader.sh`), starts
//! it once, and goes back to the old one at the next reset unless the program
//! has called [`Updates::keep`]. Nothing resets the chip by itself: a program
//! should start a watchdog first of all, and feed it only while it works.
//!
//! Writing flash stops both cores for up to a few tens of milliseconds at a
//! time.

#[cfg(feature = "update")]
mod chip;
pub mod link;
mod product;
#[cfg(feature = "update-server")]
pub mod server;
mod slots;
#[cfg(test)]
mod tests;

use ab_boot::update::{HEADER_SIZE, PublicKey, Update, Verifier};
#[cfg(feature = "update")]
pub use chip::ChipFlash;
use link::{Challenge, PROOF_SIZE};
pub use product::Product;
use slots::Slots;
pub use slots::State;

/// What flash erases at once.
pub const SECTOR: u32 = 4096;
const SECTOR_BYTES: usize = SECTOR as usize;
/// Encrypted flash is written in blocks of this size, and plain in words.
const BLOCK: usize = 16;
/// An application image's first byte.
const IMAGE_START: u8 = 0xE9;

/// A partition that updates use.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// `otadata`, the bootloader's records of which slot to start.
    Records,
    /// `ota_0` or `ota_1`.
    Slot(usize),
}

/// The flash, a partition at a time.
pub trait Flash {
    /// Why it failed.
    type Error;
    /// A partition's size in bytes.
    fn size(&self, part: Part) -> u32;
    /// Fill `bytes` from `at` on.
    ///
    /// # Errors
    ///
    /// The flash failed, or it is not all in the partition.
    fn read(&mut self, part: Part, at: u32, bytes: &mut [u8]) -> Result<(), Self::Error>;
    /// Write whole blocks of 16 bytes to erased flash.
    ///
    /// # Errors
    ///
    /// As for [`Self::read`].
    fn write(&mut self, part: Part, at: u32, bytes: &[u8]) -> Result<(), Self::Error>;
    /// Erase the sector at `at`.
    ///
    /// # Errors
    ///
    /// As for [`Self::read`].
    fn erase(&mut self, part: Part, at: u32) -> Result<(), Self::Error>;
}

/// Why an update did not go in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    /// The header or the image is refused.
    Refused(ab_boot::update::Error),
    /// The key's owner did not ask for it on this connection.
    NotAsked,
    /// The program is on trial itself: the spare slot holds the way back.
    OnTrial,
    /// The bootloader does not go back from an update that fails.
    NoWayBack,
    /// Signed, but no application image.
    NotAnImage,
    /// What the flash gives back is not what was written.
    ReadBack,
    /// The flash failed.
    Flash(E),
}

impl<E> From<ab_boot::update::Error> for Error<E> {
    fn from(error: ab_boot::update::Error) -> Self {
        Self::Refused(error)
    }
}

/// The program that takes the updates.
#[derive(Clone, Copy, Debug)]
pub struct Program<'a> {
    /// What it is.
    pub product: &'a [u8],
    /// Its version: only a higher one is taken.
    pub version: u64,
    /// Who may sign its updates.
    pub keys: &'a [PublicKey],
}

/// The board's program slots.
pub struct Updates<F>(Slots<F>);

impl<F: Flash> Updates<F> {
    /// The slots in `flash`, of which the program runs from `booted`, 0 or 1.
    #[must_use]
    pub fn over(flash: F, booted: usize) -> Self {
        Self(Slots { flash, booted })
    }

    /// Whether the program that runs stays.
    ///
    /// # Errors
    ///
    /// The flash failed.
    pub fn state(&mut self) -> Result<State, F::Error> {
        self.0.state()
    }

    /// Keep the program, if it is on trial.
    ///
    /// # Errors
    ///
    /// The flash failed, or the bootloader would not have gone back.
    pub fn keep(&mut self) -> Result<(), Error<F::Error>> {
        match self.state().map_err(Error::Flash)? {
            State::Kept => Ok(()),
            State::OnTrial => self.0.keep().map_err(Error::Flash),
            State::NoWayBack => Err(Error::NoWayBack),
        }
    }

    /// Check an update's `header`, and the `proof` that the key's owner asks
    /// for it now, by this connection's `challenge`. The image then goes to
    /// the [`Install`].
    ///
    /// # Errors
    ///
    /// It is refused, and nothing was written, or the flash failed.
    pub fn begin(
        &mut self,
        program: &Program<'_>,
        challenge: &Challenge,
        header: &[u8; HEADER_SIZE],
        proof: &[u8; PROOF_SIZE],
    ) -> Result<Install<'_, F>, Error<F::Error>> {
        match self.state().map_err(Error::Flash)? {
            State::Kept => {}
            State::OnTrial => return Err(Error::OnTrial),
            State::NoWayBack => return Err(Error::NoWayBack),
        }
        if !link::proven(
            &link::install_message(challenge, header),
            proof,
            program.keys,
        ) {
            return Err(Error::NotAsked);
        }
        let spare = Part::Slot(1 - self.0.booted);
        let update = Update::parse(
            header,
            program.product,
            program.keys,
            program.version,
            self.0.flash.size(spare),
        )?;
        self.0.settle().map_err(Error::Flash)?;
        self.0.flash.erase(spare, 0).map_err(Error::Flash)?;
        Ok(Install {
            came: update.verifier(),
            update,
            slots: &mut self.0,
            spare,
            first: [0xFF; SECTOR_BYTES],
            sector: [0xFF; SECTOR_BYTES],
            filled: 0,
            taken: 0,
        })
    }
}

/// An update on its way into the spare slot. Dropped, it leaves the program
/// as it was, and the spare slot with nothing that starts.
pub struct Install<'a, F> {
    slots: &'a mut Slots<F>,
    spare: Part,
    update: Update,
    /// Digests the image as it comes.
    came: Verifier,
    /// The image's first sector, held back until the rest is checked.
    first: [u8; SECTOR_BYTES],
    /// The bytes that came last.
    sector: [u8; SECTOR_BYTES],
    /// How many wait in `sector`.
    filled: usize,
    /// The bytes before those.
    taken: u32,
}

impl<F: Flash> Install<'_, F> {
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
    pub fn write(&mut self, mut bytes: &[u8]) -> Result<(), Error<F::Error>> {
        while !bytes.is_empty() {
            let space = self.sector.get_mut(self.filled..).unwrap_or_default();
            let (now, later) = bytes.split_at(space.len().min(bytes.len()));
            if let Some(space) = space.get_mut(..now.len()) {
                space.copy_from_slice(now);
            }
            self.filled += now.len();
            bytes = later;
            if self.filled == SECTOR_BYTES {
                self.flush()?;
            }
        }
        Ok(())
    }

    fn flush(&mut self) -> Result<(), Error<F::Error>> {
        let (bytes, rest) = self
            .sector
            .split_at_mut_checked(self.filled)
            .unwrap_or_default();
        rest.fill(0xFF);
        let end = u32::try_from(self.filled).map_or(u32::MAX, |len| self.taken + len);
        if end > self.update.length {
            return Err(ab_boot::update::Error::Digest.into());
        }
        self.came.update(bytes);
        if self.taken == 0 {
            if bytes.first() != Some(&IMAGE_START) {
                return Err(Error::NotAnImage);
            }
            self.first = self.sector;
        } else {
            let whole = self.filled.next_multiple_of(BLOCK);
            let bytes = self.sector.get(..whole).unwrap_or_default();
            let flash = &mut self.slots.flash;
            flash.erase(self.spare, self.taken).map_err(Error::Flash)?;
            flash
                .write(self.spare, self.taken, bytes)
                .map_err(Error::Flash)?;
        }
        self.taken = end;
        self.filled = 0;
        Ok(())
    }

    /// The image is complete: check it, write its first sector, and select
    /// it. The next reset starts it, on trial.
    ///
    /// # Errors
    ///
    /// It does not match its header, or the flash failed. The program then
    /// stays as it was.
    pub fn finish(mut self) -> Result<(), Error<F::Error>> {
        if self.filled > 0 {
            self.flush()?;
        }
        self.came.finish()?;

        let flash = &mut self.slots.flash;
        let length = self.update.length;
        let within = |at: u32| {
            usize::try_from(length - at).map_or(SECTOR_BYTES, |left| left.min(SECTOR_BYTES))
        };
        let mut kept = self.update.verifier();
        kept.update(self.first.get(..within(0)).unwrap_or_default());
        let mut at = SECTOR;
        while at < length {
            let bytes = self.sector.get_mut(..within(at)).unwrap_or_default();
            flash.read(self.spare, at, bytes).map_err(Error::Flash)?;
            kept.update(bytes);
            at += SECTOR;
        }
        kept.finish().map_err(|_| Error::ReadBack)?;

        flash
            .write(self.spare, 0, &self.first)
            .map_err(Error::Flash)?;
        flash
            .read(self.spare, 0, &mut self.sector)
            .map_err(Error::Flash)?;
        if self.sector != self.first {
            // Not to be left there to start.
            flash.erase(self.spare, 0).map_err(Error::Flash)?;
            return Err(Error::ReadBack);
        }
        self.slots.try_spare().map_err(Error::Flash)
    }
}
