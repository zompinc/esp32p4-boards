//! The header of a WAV stream: 16-bit samples that go on until the
//! connection ends.

/// The bytes of a [`header`].
pub const HEADER_BYTES: usize = 44;
/// Bytes a sample takes.
const SAMPLE_BYTES: u16 = 2;
/// The length of data with no end in sight, as players take it.
const ENDLESS: u32 = u32::MAX;

/// The header of an endless stream of 16-bit little-endian samples:
/// `channels` of them a frame, `rate` frames a second.
#[must_use]
pub fn header(rate: u32, channels: u8) -> [u8; HEADER_BYTES] {
    /// Plain samples, uncompressed.
    const PCM: u16 = 1;
    let frame = u16::from(channels) * SAMPLE_BYTES;
    let mut bytes = [0; HEADER_BYTES];
    let parts: [&[u8]; 13] = [
        b"RIFF",
        &ENDLESS.to_le_bytes(),
        b"WAVE",
        b"fmt ",
        // The bytes of what describes the samples.
        &16_u32.to_le_bytes(),
        &PCM.to_le_bytes(),
        &u16::from(channels).to_le_bytes(),
        &rate.to_le_bytes(),
        &rate.saturating_mul(u32::from(frame)).to_le_bytes(),
        &frame.to_le_bytes(),
        &(8 * SAMPLE_BYTES).to_le_bytes(),
        b"data",
        &ENDLESS.to_le_bytes(),
    ];
    for (to, from) in bytes.iter_mut().zip(parts.into_iter().flatten()) {
        *to = *from;
    }
    bytes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn describes_the_samples() {
        let expected = b"RIFF\xFF\xFF\xFF\xFFWAVEfmt \x10\0\0\0\x01\0\x02\0\
            \x80\x3E\0\0\x00\xFA\0\0\x04\0\x10\0data\xFF\xFF\xFF\xFF";
        assert_eq!(&header(16_000, 2), expected);
    }

    #[test]
    fn one_channel_halves_the_frame() {
        let header = header(48_000, 1);
        assert_eq!(header[22..24], 1_u16.to_le_bytes());
        assert_eq!(header[28..32], 96_000_u32.to_le_bytes());
        assert_eq!(header[32..34], 2_u16.to_le_bytes());
    }
}
