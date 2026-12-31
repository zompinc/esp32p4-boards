//! The image processor's brightness curve, and how its registers hold it.

/// The curve's 16 straight pieces: where each ends, of 256, and the
/// brightness there. Raw pixels count light, and screens expect about its
/// 2.2nd root. Below 4 it is black, which is where the OV5647 has its own.
/// A piece's length has to be a power of two: they are short where the curve
/// bends.
pub const CURVE: [(u16, u8); 16] = [
    (4, 0),
    (8, 39),
    (16, 64),
    (24, 81),
    (32, 94),
    (48, 115),
    (64, 133),
    (80, 148),
    (96, 161),
    (112, 173),
    (128, 185),
    (144, 195),
    (160, 205),
    (192, 223),
    (224, 240),
    (256, 255),
];

/// A colour's registers: `GAMMA_*X1` and `X2`, then `GAMMA_*Y1` to `Y4`.
///
/// # Panics
///
/// When a piece's length is not a power of two up to 128.
pub const fn registers(curve: &[(u16, u8); 16]) -> ([u32; 2], [u32; 4]) {
    let (mut lengths, mut heights) = ([0; 2], [0; 4]);
    let (mut piece, mut from) = (0, 0);
    while piece < curve.len() {
        let (to, height) = curve[piece];
        let length = to - from;
        assert!(length.is_power_of_two() && length <= 128);
        lengths[piece / 8] |= length.trailing_zeros() << (21 - piece % 8 * 3);
        heights[piece / 4] |= (height as u32) << (24 - piece % 4 * 8);
        from = to;
        piece += 1;
    }
    (lengths, heights)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_curve_covers_all_and_only_rises() {
        assert_eq!(CURVE[15], (256, 255));
        assert!(CURVE.is_sorted_by(|a, b| a.0 < b.0 && a.1 < b.1));
    }

    #[test]
    fn it_is_the_root_that_screens_expect() {
        for (light, height) in CURVE {
            let root = (f64::from(light - 4) / 252.0).powf(1.0 / 2.2) * 255.0;
            assert!((root - f64::from(height)).abs() < 1.0, "{light}: {root}");
        }
    }

    #[test]
    fn the_first_piece_is_in_the_highest_bits() {
        let (lengths, heights) = registers(&CURVE);
        // 4, 4, 8, 8, 8, 16, 16 and 16 long, three bits each.
        assert_eq!(lengths[0], 0o2233_3444);
        assert_eq!(lengths[1], 0o4444_4555);
        assert_eq!(heights[0], 0x0027_4051);
        assert_eq!(heights[3], 0xCDDF_F0FF);
    }
}
