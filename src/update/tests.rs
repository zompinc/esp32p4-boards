//! The bootloader's side is modelled here after ESP-IDF v5.5's
//! `bootloader_utility.c`, with rollback. Power is cut at every step.

extern crate std;

use std::{vec, vec::Vec};

use ab_boot::update::{HEADER_SIZE, public_key, sign};

use super::{
    Error, Flash, Part, Program, SECTOR, State, Updates,
    link::{Challenge, install_message, prove},
};

const SEED: [u8; 32] = [7; 32];
const PRODUCT: &[u8] = b"some-product";
const SLOT_SECTORS: usize = 4;
const CHALLENGE: Challenge = [3; 32];
const BLOCK: usize = 16;
/// More than the bootloader takes to start.
const START_STEPS: usize = 13;

/// What the power-cut flash says once its power is gone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Cut;

#[derive(Clone)]
struct Mock {
    records: Vec<u8>,
    slots: [Vec<u8>; 2],
    /// Steps until the power goes: a block written, or half an erase.
    power: usize,
}

impl Mock {
    fn bytes(&mut self, part: Part) -> &mut Vec<u8> {
        match part {
            Part::Records => &mut self.records,
            Part::Slot(slot) => &mut self.slots[slot],
        }
    }

    fn step(&mut self) -> Result<(), Cut> {
        self.power = self.power.checked_sub(1).ok_or(Cut)?;
        Ok(())
    }
}

impl Flash for &mut Mock {
    type Error = Cut;

    fn size(&self, part: Part) -> u32 {
        let bytes = match part {
            Part::Records => &self.records,
            Part::Slot(slot) => &self.slots[slot],
        };
        u32::try_from(bytes.len()).unwrap()
    }

    fn read(&mut self, part: Part, at: u32, bytes: &mut [u8]) -> Result<(), Cut> {
        let at = at as usize;
        bytes.copy_from_slice(&self.bytes(part)[at..at + bytes.len()]);
        Ok(())
    }

    fn write(&mut self, part: Part, at: u32, bytes: &[u8]) -> Result<(), Cut> {
        assert!((at as usize).is_multiple_of(BLOCK) && bytes.len().is_multiple_of(BLOCK));
        // Half a block at a time, so a record can be torn.
        for (index, half) in bytes.chunks(BLOCK / 2).enumerate() {
            self.step()?;
            let at = at as usize + index * BLOCK / 2;
            for (old, new) in self.bytes(part)[at..].iter_mut().zip(half) {
                assert_eq!(*old, 0xFF, "written without an erase");
                *old = *new;
            }
        }
        Ok(())
    }

    fn erase(&mut self, part: Part, at: u32) -> Result<(), Cut> {
        let (at, half) = (at as usize, SECTOR as usize / 2);
        for at in [at, at + half] {
            self.step()?;
            self.bytes(part)[at..at + half].fill(0xFF);
        }
        Ok(())
    }
}

/// An application image: `id` says which, and `loads` whether the bootloader
/// takes it.
fn image(id: u8, loads: bool, len: usize) -> Vec<u8> {
    let mut image = vec![id; len];
    image[0] = 0xE9;
    image[1] = u8::from(loads);
    image[2] = id;
    image[4..8].copy_from_slice(&u32::try_from(len).unwrap().to_le_bytes());
    let last = len - 1;
    image[last] = id ^ 0x5A;
    image
}

/// The image in a slot, if the bootloader would start it: all of it is there.
fn loads(slot: &[u8]) -> Option<u8> {
    let id = slot[2];
    let len = u32::from_le_bytes(slot[4..8].try_into().unwrap()) as usize;
    ((8..=slot.len()).contains(&len) && slot[..len] == image(id, true, len)).then_some(id)
}

/// A board whose first slot runs image 1, and nothing was ever selected.
fn board() -> Mock {
    let mut slot = vec![0xFF; SLOT_SECTORS * SECTOR as usize];
    let spare = slot.clone();
    let old = image(1, true, 5000);
    slot[..old.len()].copy_from_slice(&old);
    Mock {
        records: vec![0xFF; 2 * SECTOR as usize],
        slots: [slot, spare],
        power: usize::MAX,
    }
}

fn record(sequence: u32, state: u32) -> [u8; 32] {
    let mut bytes = [0xFF; 32];
    bytes[..4].copy_from_slice(&sequence.to_le_bytes());
    bytes[24..28].copy_from_slice(&state.to_le_bytes());
    let mut sum = 0u32;
    for byte in sequence.to_le_bytes() {
        sum ^= u32::from(byte);
        for _ in 0..8 {
            sum = if sum & 1 == 1 {
                sum >> 1 ^ 0xEDB8_8320
            } else {
                sum >> 1
            };
        }
    }
    bytes[28..].copy_from_slice(&(!sum).to_le_bytes());
    bytes
}

/// Start the board: the slot that runs, its image, and whether it is tried.
/// `Err` when the power goes on the way, `Ok(None)` when nothing starts.
fn start(mut board: &mut Mock) -> Result<Option<(usize, u8)>, Cut> {
    let read = |board: &Mock, index: usize| {
        let bytes = &board.records[index * SECTOR as usize..][..32];
        let word = |at: usize| u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
        let (sequence, state) = (word(0), word(24));
        (sequence != u32::MAX && bytes[28..] == record(sequence, state)[28..])
            .then_some((sequence, state))
    };
    for index in 0..2 {
        if let Some((sequence, 1)) = read(board, index) {
            let at = u32::try_from(index).unwrap() * SECTOR;
            board.erase(Part::Records, at)?;
            board.write(Part::Records, at, &record(sequence, 4))?;
        }
    }
    let good = |index| read(board, index).filter(|(_, state)| !matches!(state, 3 | 4));
    let chosen = match (good(0), good(1)) {
        (Some(first), Some(second)) => Some(if second.0 > first.0 {
            (1, second)
        } else {
            (0, first)
        }),
        (first, second) => first.map(|r| (0, r)).or(second.map(|r| (1, r))),
    };
    let slot = chosen.map_or(0, |(_, (sequence, _))| {
        (sequence.wrapping_sub(1) % 2) as usize
    });
    if let Some((index, (sequence, 0))) = chosen {
        let at = u32::try_from(index).unwrap() * SECTOR;
        board.erase(Part::Records, at)?;
        board.write(Part::Records, at, &record(sequence, 1))?;
    }
    let started = [slot, 1 - slot]
        .into_iter()
        .find_map(|slot| loads(&board.slots[slot]).map(|id| (slot, id)));
    // The first start of all writes the first record.
    if let Some((slot, _)) = started
        && (0..2).all(|index| board.records[index * SECTOR as usize..][..4] == [0xFF; 4])
    {
        let sequence = u32::try_from(slot).unwrap() + 1;
        board.erase(Part::Records, 0)?;
        board.write(Part::Records, 0, &record(sequence, 2))?;
    }
    Ok(started)
}

fn program(version: u64) -> (Program<'static>, [[u8; 32]; 1]) {
    let keys = [public_key(&SEED)];
    (
        Program {
            product: PRODUCT,
            version,
            keys: &[],
        },
        keys,
    )
}

/// Send `update` to the program of `version` in slot `booted`.
fn send(
    board: &mut Mock,
    booted: usize,
    version: u64,
    update: &[u8],
    proof: Option<[u8; 64]>,
) -> Result<(), Error<Cut>> {
    let (program, keys) = program(version);
    let program = Program {
        keys: &keys,
        ..program
    };
    let (header, image) = update.split_first_chunk::<HEADER_SIZE>().unwrap();
    let proof = proof.unwrap_or_else(|| prove(&install_message(&CHALLENGE, header), &SEED));
    let mut updates = Updates::over(board, booted);
    let mut install = updates.begin(&program, &CHALLENGE, header, &proof)?;
    for bytes in image.chunks(1000) {
        install.write(bytes)?;
    }
    install.finish()
}

fn signed(id: u8, loads: bool, len: usize) -> Vec<u8> {
    sign(PRODUCT, id.into(), &image(id, loads, len), &SEED)
}

#[test]
fn an_update_is_tried_and_kept() {
    // Lengths around the sectors' edges, up to the whole slot.
    for len in [20, 4095, 4096, 4097, 8192, 9001, SLOT_SECTORS * 4096] {
        let mut board = board();
        assert_eq!(start(&mut board), Ok(Some((0, 1))));
        send(&mut board, 0, 1, &signed(2, true, len), None).unwrap();
        assert_eq!(start(&mut board), Ok(Some((1, 2))), "{len}");
        let mut updates = Updates::over(&mut board, 1);
        assert_eq!(updates.state(), Ok(State::OnTrial));
        updates.keep().unwrap();
        assert_eq!(updates.state(), Ok(State::Kept));
        assert_eq!(start(&mut board), Ok(Some((1, 2))));
        // And back into the first slot.
        send(&mut board, 1, 2, &signed(3, true, len), None).unwrap();
        assert_eq!(start(&mut board), Ok(Some((0, 3))));
        // Nobody kept it.
        assert_eq!(start(&mut board), Ok(Some((1, 2))));
        assert_eq!(Updates::over(&mut board, 1).state(), Ok(State::Kept));
        // It can be sent again, or a newer one.
        send(&mut board, 1, 2, &signed(4, true, len), None).unwrap();
        assert_eq!(start(&mut board), Ok(Some((0, 4))));
    }
}

#[test]
fn a_recorded_update_is_refused() {
    let mut board = board();
    let update = signed(2, true, 9000);
    let header = update.first_chunk().unwrap();
    let recorded = prove(&install_message(&[9; 32], header), &SEED);
    let before = board.clone();
    assert_eq!(
        send(&mut board, 0, 1, &update, Some(recorded)),
        Err(Error::NotAsked)
    );
    let stranger = prove(&install_message(&CHALLENGE, header), &[8; 32]);
    assert_eq!(
        send(&mut board, 0, 1, &update, Some(stranger)),
        Err(Error::NotAsked)
    );
    assert!(board.records == before.records && board.slots == before.slots);
}

#[test]
fn an_unsigned_image_never_starts() {
    let mut other = signed(2, true, 9000);
    other.splice(HEADER_SIZE.., image(66, true, 9000));
    let mut short = signed(2, true, 9000);
    short.truncate(HEADER_SIZE + 5000);
    for update in [other, short] {
        // From nothing selected, and with the spare slot kept once.
        for records in [None, Some([record(1, 2), record(2, 2)])] {
            let mut board = board();
            if let Some([first, second]) = records {
                board.records[..32].copy_from_slice(&first);
                board.records[4096..4128].copy_from_slice(&second);
            }
            assert_eq!(
                send(&mut board, 0, 1, &update, None),
                Err(Error::Refused(ab_boot::update::Error::Digest))
            );
            assert_eq!(loads(&board.slots[1]), None);
            // Not even with the running program gone.
            board.slots[0].fill(0xFF);
            assert_eq!(start(&mut board), Ok(None));
        }
    }
}

#[test]
fn an_update_that_does_not_load_is_not_kept() {
    let mut board = board();
    send(&mut board, 0, 1, &signed(2, false, 9000), None).unwrap();
    // The bootloader falls back to the first slot in the same start.
    assert_eq!(start(&mut board), Ok(Some((0, 1))));
    let before = board.records.clone();
    let mut updates = Updates::over(&mut board, 0);
    assert_eq!(updates.state(), Ok(State::Kept));
    updates.keep().unwrap();
    assert!(board.records == before, "kept a slot that does not run");
    send(&mut board, 0, 1, &signed(3, true, 9000), None).unwrap();
    assert_eq!(start(&mut board), Ok(Some((1, 3))));
}

#[test]
fn a_program_on_trial_keeps_its_way_back() {
    let mut board = board();
    send(&mut board, 0, 1, &signed(2, true, 9000), None).unwrap();
    assert_eq!(start(&mut board), Ok(Some((1, 2))));
    let next = signed(3, true, 9000);
    assert_eq!(send(&mut board, 1, 2, &next, None), Err(Error::OnTrial));
    assert_eq!(start(&mut board), Ok(Some((0, 1))));
}

#[test]
fn a_bootloader_without_rollback_gets_no_updates() {
    let mut board = board();
    board.records[..32].copy_from_slice(&record(1, 0));
    let update = signed(2, true, 9000);
    assert_eq!(send(&mut board, 0, 1, &update, None), Err(Error::NoWayBack));
}

#[test]
fn damaged_records_count_as_blank() {
    let mut damaged = record(5, 2);
    damaged[28] ^= 1;
    for (first, second) in [
        (record(1, 2), damaged),
        (damaged, record(1, 2)),
        (damaged, damaged),
    ] {
        let mut board = board();
        board.records[..32].copy_from_slice(&first);
        board.records[4096..4128].copy_from_slice(&second);
        assert_eq!(start(&mut board), Ok(Some((0, 1))));
        assert_eq!(Updates::over(&mut board, 0).state(), Ok(State::Kept));
        send(&mut board, 0, 1, &signed(2, true, 9000), None).unwrap();
        assert_eq!(start(&mut board), Ok(Some((1, 2))));
        Updates::over(&mut board, 1).keep().unwrap();
        assert_eq!(start(&mut board), Ok(Some((1, 2))));
    }
}

/// Cut the power at each step of an update's life in turn, from `board`,
/// whose slot `booted` runs image 1. Whatever happened, a program starts, an
/// update only on trial until it is kept, and the next update goes in.
fn cut_everywhere(board: &Mock, booted: usize) -> usize {
    let update = signed(2, true, 9000);
    let life = |board: &mut Mock, kept: &mut bool| -> Result<(), Cut> {
        match send(board, booted, 1, &update, None) {
            Ok(()) => {}
            Err(Error::Flash(cut)) => return Err(cut),
            Err(error) => panic!("{error:?}"),
        }
        assert_eq!(start(board)?, Some((1 - booted, 2)));
        // From here the update may stay, whether the write ends or not.
        *kept = true;
        match Updates::over(board, 1 - booted).keep() {
            Err(Error::Flash(cut)) => return Err(cut),
            kept => kept.unwrap(),
        }
        Ok(())
    };
    for cut in 0.. {
        let (mut board, mut kept) = (board.clone(), false);
        board.power = cut;
        let whole = life(&mut board, &mut kept).is_ok();
        // Cut the next start as well, at each of its steps.
        for again in (0..START_STEPS).chain([usize::MAX]) {
            let mut board = board.clone();
            board.power = again;
            let first = start(&mut board);
            assert!(again < START_STEPS || first.is_ok());
            board.power = usize::MAX;
            let (slot, id) = match first {
                Ok(started) => started,
                Err(Cut) => start(&mut board).unwrap(),
            }
            .unwrap_or_else(|| panic!("nothing starts, cut at {cut} and {again}"));
            assert_eq!(id, if slot == booted { 1 } else { 2 });
            let state = Updates::over(&mut board, slot).state().unwrap();
            if id == 2 && !kept {
                assert_eq!(state, State::OnTrial, "untried, cut at {cut} and {again}");
            }
            if whole && again == usize::MAX {
                assert_eq!((id, state), (2, State::Kept));
            }
            // The next one goes in, once a trial is over.
            Updates::over(&mut board, slot).keep().unwrap();
            send(&mut board, slot, id.into(), &signed(3, true, 5000), None).unwrap();
            assert_eq!(start(&mut board), Ok(Some((1 - slot, 3))));
            assert_eq!(start(&mut board), Ok(Some((slot, id))), "{cut} {again}");
        }
        if whole {
            return cut;
        }
    }
    unreachable!()
}

#[test]
fn power_cuts_with_nothing_selected() {
    let blank = board();
    let steps = cut_everywhere(&blank, 0);
    assert!(steps > 1000, "only {steps} steps");
}

/// The first slot runs though the second is selected: it did not load.
#[test]
fn power_cuts_after_a_fallback() {
    let mut fallen = board();
    fallen.records[..32].copy_from_slice(&record(1, 2));
    fallen.records[4096..4128].copy_from_slice(&record(2, 2));
    assert_eq!(start(&mut fallen), Ok(Some((0, 1))));
    cut_everywhere(&fallen, 0);
}

#[test]
fn power_cuts_after_an_update() {
    let mut second = board();
    second.slots.swap(0, 1);
    second.records[..32].copy_from_slice(&record(1, 2));
    second.records[4096..4128].copy_from_slice(&record(2, 2));
    assert_eq!(start(&mut second), Ok(Some((1, 1))));
    cut_everywhere(&second, 1);
}
