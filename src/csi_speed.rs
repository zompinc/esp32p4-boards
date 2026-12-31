//! The D-PHY's name for a lane's speed, apart from the chip so that it is
//! tested on the host.

/// Each range's first Mbit/s and its code (ESP-IDF's
/// `soc_mipi_csi_phy_pll_ranges`); the last ends at 1,500.
const RANGES: [(u16, u8); 38] = [
    (90, 0x00),
    (100, 0x10),
    (110, 0x20),
    (130, 0x01),
    (140, 0x11),
    (150, 0x21),
    (170, 0x02),
    (180, 0x12),
    (200, 0x22),
    (220, 0x03),
    (240, 0x13),
    (250, 0x23),
    (270, 0x04),
    (300, 0x14),
    (330, 0x05),
    (360, 0x15),
    (400, 0x25),
    (450, 0x06),
    (500, 0x16),
    (550, 0x07),
    (600, 0x17),
    (650, 0x08),
    (700, 0x18),
    (750, 0x09),
    (800, 0x19),
    (850, 0x29),
    (900, 0x39),
    (950, 0x0A),
    (1000, 0x1A),
    (1050, 0x2A),
    (1100, 0x3A),
    (1150, 0x0B),
    (1200, 0x1B),
    (1250, 0x2B),
    (1300, 0x3B),
    (1350, 0x0C),
    (1400, 0x1C),
    (1450, 0x2C),
];

/// The code of the range that `mbps` is in, or the nearest one's.
pub(crate) fn speed_range(mbps: u16) -> u8 {
    RANGES
        .iter()
        .rfind(|(from, _)| *from <= mbps)
        .map_or(0, |(_, code)| *code)
}

#[cfg(test)]
mod tests {
    use super::speed_range;

    #[test]
    fn a_speed_gets_its_range() {
        assert_eq!(speed_range(400), 0x25);
        assert_eq!(speed_range(449), 0x25);
        assert_eq!(speed_range(450), 0x06);
        assert_eq!(speed_range(1500), 0x2C);
    }

    #[test]
    fn a_speed_outside_gets_the_nearest() {
        assert_eq!(speed_range(1), 0x00);
        assert_eq!(speed_range(2000), 0x2C);
    }
}
