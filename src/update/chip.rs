//! The board's own flash.

use esp_bootloader_esp_idf::partitions::{
    self, AppPartitionSubType, AutoFlashRegion, DataPartitionSubType, FlashStorage,
    PARTITION_TABLE_MAX_LEN, PartitionEntry, PartitionType, read_partition_table,
};
use esp_hal::{flash::Config, peripherals::FLASH};

use super::{Flash, Part, SECTOR, Updates};

/// The chip's flash, by the partition table's `otadata`, `ota_0` and
/// `ota_1`.
pub struct ChipFlash<'d> {
    flash: FlashStorage<'d>,
    records: PartitionEntry,
    slots: [PartitionEntry; 2],
}

impl<'d> ChipFlash<'d> {
    fn part(&mut self, part: Part) -> Result<AutoFlashRegion<'_, 'd>, partitions::Error> {
        let entry = match part {
            Part::Records => self.records,
            Part::Slot(slot) => *self.slots.get(slot).ok_or(partitions::Error::OutOfBounds)?,
        };
        Ok(entry.as_auto_flash_region(&mut self.flash))
    }
}

impl Flash for ChipFlash<'_> {
    type Error = partitions::Error;

    fn size(&self, part: Part) -> u32 {
        match part {
            Part::Records => self.records.len(),
            Part::Slot(slot) => self.slots.get(slot).map_or(0, PartitionEntry::len),
        }
    }

    fn read(&mut self, part: Part, at: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        self.part(part)?.read(at, bytes)
    }

    fn write(&mut self, part: Part, at: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        self.part(part)?.write(at, bytes)
    }

    fn erase(&mut self, part: Part, at: u32) -> Result<(), Self::Error> {
        self.part(part)?.erase(at, at + SECTOR)
    }
}

impl<'d> Updates<ChipFlash<'d>> {
    /// The board's slots.
    ///
    /// # Errors
    ///
    /// The flash failed, or the board has not two slots, or does not run from
    /// one of them.
    pub fn new(flash: FLASH<'d>) -> Result<Self, partitions::Error> {
        let mut flash =
            FlashStorage::new(flash, Config::default()).map_err(|_| partitions::Error::Invalid)?;
        let mut table = [0; PARTITION_TABLE_MAX_LEN];
        let table = read_partition_table(&mut flash, &mut table)?;
        let find = |kind| {
            table
                .find_partition(kind)?
                .ok_or(partitions::Error::Invalid)
        };
        let slots = [
            find(PartitionType::App(AppPartitionSubType::Ota0))?,
            find(PartitionType::App(AppPartitionSubType::Ota1))?,
        ];
        // The bootloader counts the slots, and the records' numbers go by that.
        let count = table
            .iter()
            .filter(|entry| entry.raw_type() == 0 && entry.raw_subtype() & 0xF0 == 0x10)
            .count();
        if count != slots.len() {
            return Err(partitions::Error::Invalid);
        }
        let records = find(PartitionType::Data(DataPartitionSubType::Ota))?;
        let booted = table
            .booted_partition()?
            .ok_or(partitions::Error::Invalid)?;
        let booted = slots
            .iter()
            .position(|slot| slot.offset() == booted.offset())
            .ok_or(partitions::Error::Invalid)?;
        Ok(Self::over(
            ChipFlash {
                flash,
                records,
                slots,
            },
            booted,
        ))
    }
}
