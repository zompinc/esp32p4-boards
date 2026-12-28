//! Secrets from the chip's random number generator.

use esp_hal::{delay::Delay, rng::Trng};
use sha2::{Digest as _, Sha256};

/// 32 bytes nobody can guess, digested from many words: the generator starts
/// with little or no noise from its source, and gives words faster than
/// noise comes in.
///
/// # Panics
///
/// Without an `esp_hal::rng::TrngSource`: the generator is then only
/// pseudo-random, and the IP stack shows the network what it drew.
#[must_use]
pub fn secret() -> [u8; 32] {
    let random = match Trng::try_new() {
        Ok(random) => random,
        Err(error) => panic!("random numbers: {error:?}"),
    };
    let delay = Delay::new();
    delay.delay_millis(10);
    let mut words = Sha256::new();
    for _ in 0..128 {
        delay.delay_micros(100);
        words.update(random.random().to_le_bytes());
    }
    words.finalize().into()
}
