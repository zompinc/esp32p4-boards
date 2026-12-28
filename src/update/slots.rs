//! Which of the two slots ESP-IDF's bootloader starts: the `otadata`
//! partition, two records of which it takes the highest good one.
//!
//! A record is erased and written whole, so a power cut leaves the one before
//! in charge. One that is damaged counts as blank, as it does for the
//! bootloader.

use super::{Flash, Part, SECTOR};

/// A record's state, as the bootloader reads it.
const NEW: u32 = 0;
/// Started once: the bootloader sets it to aborted at the next start.
const ON_TRIAL: u32 = 1;
const VALID: u32 = 2;
const INVALID: u32 = 3;
const ABORTED: u32 = 4;
const UNDEFINED: u32 = u32::MAX;

const RECORD: usize = 32;

/// How the program that runs came to run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// It stays.
    Kept,
    /// It is an update that the next start undoes.
    OnTrial,
    /// It is an update that the bootloader starts for ever, tried or not: it
    /// was built without rollback.
    NoWayBack,
}

/// A record that is not damaged or blank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Record {
    /// The slot is this, less one, modulo two.
    sequence: u32,
    state: u32,
}

impl Record {
    fn slot(self) -> usize {
        usize::from(self.sequence.wrapping_sub(1) % 2 == 1)
    }

    fn starts(self) -> bool {
        self.state != INVALID && self.state != ABORTED
    }

    fn from_bytes(bytes: &[u8; RECORD]) -> Option<Self> {
        let word = |at: usize| {
            bytes
                .get(at..)
                .and_then(<[u8]>::first_chunk)
                .map(|word| u32::from_le_bytes(*word))
        };
        let sequence = word(0)?;
        (sequence != u32::MAX && word(28)? == checksum(sequence)).then_some(Self {
            sequence,
            state: word(24)?,
        })
    }

    fn to_bytes(self) -> [u8; RECORD] {
        let mut bytes = [0xFF; RECORD];
        bytes[..4].copy_from_slice(&self.sequence.to_le_bytes());
        bytes[24..28].copy_from_slice(&self.state.to_le_bytes());
        // Last, so a record cut short is a damaged one.
        bytes[28..].copy_from_slice(&checksum(self.sequence).to_le_bytes());
        bytes
    }
}

/// The CRC-32 the bootloader wants of a record's sequence number: the usual
/// one, started from zero.
fn checksum(sequence: u32) -> u32 {
    !sequence.to_le_bytes().iter().fold(0, |sum, byte| {
        (0..8).fold(sum ^ u32::from(*byte), |sum: u32, _| {
            sum >> 1 ^ (0xEDB8_8320 & (sum & 1).wrapping_neg())
        })
    })
}

/// The next sequence number after `last` that means `slot`.
fn next(last: u32, slot: usize) -> u32 {
    let next = Record {
        sequence: last.wrapping_add(1),
        state: VALID,
    };
    next.sequence.wrapping_add(u32::from(next.slot() != slot))
}

fn sector(index: usize) -> u32 {
    if index == 0 { 0 } else { SECTOR }
}

/// The records, and the slot that runs.
pub(super) struct Slots<F> {
    pub flash: F,
    pub booted: usize,
}

impl<F: Flash> Slots<F> {
    fn records(&mut self) -> Result<[Option<Record>; 2], F::Error> {
        let mut records = [None; 2];
        for (index, record) in records.iter_mut().enumerate() {
            let mut bytes = [0; RECORD];
            self.flash.read(Part::Records, sector(index), &mut bytes)?;
            *record = Record::from_bytes(&bytes);
        }
        Ok(records)
    }

    fn put(&mut self, index: usize, record: Record) -> Result<(), F::Error> {
        self.flash.erase(Part::Records, sector(index))?;
        self.flash
            .write(Part::Records, sector(index), &record.to_bytes())
    }

    pub fn state(&mut self) -> Result<State, F::Error> {
        Ok(match selected(self.records()?) {
            // When another slot is selected and this one runs, the selected
            // one did not start: whatever its record says is not about this
            // one.
            Some((_, record)) if record.slot() == self.booted => match record.state {
                NEW => State::NoWayBack,
                ON_TRIAL => State::OnTrial,
                _ => State::Kept,
            },
            _ => State::Kept,
        })
    }

    /// Keep the program that runs, if it is on trial.
    pub fn keep(&mut self) -> Result<(), F::Error> {
        if self.state()? == State::OnTrial
            && let Some((index, record)) = selected(self.records()?)
        {
            self.put(
                index,
                Record {
                    state: VALID,
                    ..record
                },
            )?;
        }
        Ok(())
    }

    /// Leave no record that starts the spare slot, and one that starts this
    /// one: before the spare slot is written.
    pub fn settle(&mut self) -> Result<(), F::Error> {
        let records = self.records()?;
        let chosen = selected(records);
        let own = match chosen {
            Some((index, record))
                if record.slot() == self.booted && matches!(record.state, VALID | UNDEFINED) =>
            {
                index
            }
            _ => {
                let index = chosen.map_or(0, |(index, _)| 1 - index);
                let sequence = next(last(records), self.booted);
                self.put(
                    index,
                    Record {
                        sequence,
                        state: VALID,
                    },
                )?;
                index
            }
        };
        let other = 1 - own;
        if records
            .get(other)
            .copied()
            .flatten()
            .is_some_and(Record::starts)
        {
            self.flash.erase(Part::Records, sector(other))?;
        }
        Ok(())
    }

    /// Have the next start try the spare slot. [`Self::settle`] came before.
    pub fn try_spare(&mut self) -> Result<(), F::Error> {
        let records = self.records()?;
        let index = selected(records).map_or(0, |(index, _)| 1 - index);
        let sequence = next(last(records), 1 - self.booted);
        self.put(
            index,
            Record {
                sequence,
                state: NEW,
            },
        )
    }
}

/// The record the bootloader goes by.
fn selected(records: [Option<Record>; 2]) -> Option<(usize, Record)> {
    let starts = |index: usize| {
        let record = records.get(index).copied().flatten()?;
        record.starts().then_some((index, record))
    };
    match (starts(0), starts(1)) {
        (Some(first), Some(second)) if second.1.sequence > first.1.sequence => Some(second),
        (first, second) => first.or(second),
    }
}

/// The highest sequence number in use.
fn last(records: [Option<Record>; 2]) -> u32 {
    records
        .iter()
        .flatten()
        .map(|record| record.sequence)
        .max()
        .unwrap_or(0)
}
