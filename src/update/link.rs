//! What the board and the PC say to each other: the board greets, the PC
//! asks for one thing, and the board answers with a line of text.
//!
//! The greeting holds a challenge that is new for each connection. The PC
//! signs it with what it asks for, so nothing recorded from an earlier
//! connection can be used again. Nothing is encrypted.

use ab_boot::update::{HEADER_SIZE, PRODUCT_SIZE, PublicKey};
use ed25519_dalek::{Signature, Signer as _, SigningKey, VerifyingKey};

/// The TCP port where a board takes updates.
pub const PORT: u16 = 8266;
/// A [`Greeting`]'s size.
pub const GREETING_SIZE: usize = 72;
/// A proof's size.
pub const PROOF_SIZE: usize = 64;
/// The PC asks to install: this byte, the update's header, the proof
/// ([`install_message`]) and then the image.
pub const INSTALL: u8 = 1;
/// The PC asks to keep the program on trial: this byte and the proof
/// ([`keep_message`]).
pub const KEEP: u8 = 2;

const MAGIC: [u8; 8] = *b"ESP-UPD\x01";
/// A message to sign starts with one of these, and an update's header does
/// not: a signature for one is never one for another.
const INSTALL_TAG: [u8; 16] = *b"esp-upd install\0";
const KEEP_TAG: [u8; 16] = *b"esp-upd keep\0\0\0\0";

/// Random bytes, new for each connection.
pub type Challenge = [u8; 32];

/// What a board says first.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Greeting {
    /// The product the program is, zero padded.
    pub product: [u8; PRODUCT_SIZE],
    /// The program's version.
    pub version: u64,
    /// Whether it is an update on trial.
    pub on_trial: bool,
    /// What the PC has to sign.
    pub challenge: Challenge,
}

impl Greeting {
    /// The bytes to send.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; GREETING_SIZE] {
        let mut bytes = [0; GREETING_SIZE];
        bytes[..8].copy_from_slice(&MAGIC);
        bytes[8..24].copy_from_slice(&self.product);
        bytes[24..32].copy_from_slice(&self.version.to_le_bytes());
        bytes[32] = u8::from(self.on_trial);
        bytes[40..].copy_from_slice(&self.challenge);
        bytes
    }

    /// A greeting from its bytes: `None` when they are not one.
    #[must_use]
    pub fn from_bytes(bytes: &[u8; GREETING_SIZE]) -> Option<Self> {
        Some(Self {
            product: *bytes.strip_prefix(&MAGIC)?.first_chunk()?,
            version: u64::from_le_bytes(*bytes[24..].first_chunk()?),
            on_trial: bytes[32] != 0,
            challenge: *bytes[40..].first_chunk()?,
        })
    }
}

/// What the PC signs to install the update with `header`.
#[must_use]
pub fn install_message(
    challenge: &Challenge,
    header: &[u8; HEADER_SIZE],
) -> [u8; 48 + HEADER_SIZE] {
    message(INSTALL_TAG, challenge, header)
}

/// What the PC signs to keep the program that sent `greeting`.
#[must_use]
pub fn keep_message(greeting: &Greeting) -> [u8; 72] {
    let mut subject = [0; 24];
    subject[..16].copy_from_slice(&greeting.product);
    subject[16..].copy_from_slice(&greeting.version.to_le_bytes());
    message(KEEP_TAG, &greeting.challenge, &subject)
}

fn message<const N: usize>(tag: [u8; 16], challenge: &Challenge, subject: &[u8]) -> [u8; N] {
    let mut message = [0; N];
    message[..16].copy_from_slice(&tag);
    message[16..48].copy_from_slice(challenge);
    message[48..].copy_from_slice(subject);
    message
}

/// The proof for `message`, by the signing key `seed`.
#[must_use]
pub fn prove(message: &[u8], seed: &[u8; 32]) -> [u8; PROOF_SIZE] {
    SigningKey::from_bytes(seed).sign(message).to_bytes()
}

/// Whether one of `keys` signed `message`.
#[must_use]
pub fn proven(message: &[u8], proof: &[u8; PROOF_SIZE], keys: &[PublicKey]) -> bool {
    keys.iter().any(|key| {
        VerifyingKey::from_bytes(key).is_ok_and(|key| {
            key.verify_strict(message, &Signature::from_bytes(proof))
                .is_ok()
        })
    })
}

#[cfg(test)]
mod tests {
    use ab_boot::update::public_key;

    use super::*;

    #[test]
    fn a_greeting_survives_the_way() {
        let greeting = Greeting {
            product: *b"some-product\0\0\0\0",
            version: 0x0102_0304_0506_0708,
            on_trial: true,
            challenge: core::array::from_fn(|at| u8::try_from(at).unwrap()),
        };
        let mut bytes = greeting.to_bytes();
        assert_eq!(Greeting::from_bytes(&bytes), Some(greeting));
        bytes[0] ^= 1;
        assert_eq!(Greeting::from_bytes(&bytes), None);
    }

    #[test]
    fn a_proof_is_for_one_message_and_key() {
        let (seed, keys) = ([7; 32], [public_key(&[7; 32])]);
        let greeting = Greeting {
            product: [1; 16],
            version: 5,
            on_trial: true,
            challenge: [1; 32],
        };
        let message = keep_message(&greeting);
        let proof = prove(&message, &seed);
        assert!(proven(&message, &proof, &keys));
        for other in [
            Greeting {
                product: [2; 16],
                ..greeting
            },
            Greeting {
                version: 6,
                ..greeting
            },
            Greeting {
                challenge: [2; 32],
                ..greeting
            },
        ] {
            assert!(!proven(&keep_message(&other), &proof, &keys));
        }
        assert!(!proven(&message, &proof, &[public_key(&[8; 32])]));
        assert!(!proven(&message, &proof, &[]));
    }
}
