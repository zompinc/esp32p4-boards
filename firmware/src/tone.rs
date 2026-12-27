//! A 1 kHz test tone at 48 kHz, a quarter of full scale, for an earpiece
//! or a speaker.

/// One cycle of a 1 kHz sine at 48 kHz, a quarter of full scale.
pub const TONE: [i16; 48] = [
    0, 1069, 2120, 3135, 4096, 4987, 5793, 6499, 7094, 7568, 7913, 8122, 8192, 8122, 7913, 7568,
    7094, 6499, 5793, 4987, 4096, 3135, 2120, 1069, 0, -1069, -2120, -3135, -4096, -4987, -5793,
    -6499, -7094, -7568, -7913, -8122, -8192, -8122, -7913, -7568, -7094, -6499, -5793, -4987,
    -4096, -3135, -2120, -1069,
];
/// Fill `bytes` with the tone, from `phase` in [`TONE`], the same on every
/// channel: where the next packet starts.
pub fn fill(bytes: &mut [u8], channels: u8, subslot: u8, mut phase: usize) -> usize {
    let frame = usize::from(channels) * usize::from(subslot);
    for chunk in bytes.chunks_exact_mut(frame.max(1)) {
        let sample = TONE[phase].to_le_bytes();
        for slot in chunk.chunks_exact_mut(usize::from(subslot).max(1)) {
            // 16-bit samples in a wider slot sit in its top bytes.
            let (low, high) = slot.split_at_mut(slot.len().saturating_sub(2));
            low.fill(0);
            high.copy_from_slice(sample.get(..high.len()).unwrap_or_default());
        }
        phase = (phase + 1) % TONE.len();
    }
    phase
}
