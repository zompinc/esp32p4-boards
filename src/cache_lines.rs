//! Which cache lines a driver's flush or invalidate covers, apart from the
//! chip so that it is tested on the host.

use core::ops::Range;

/// The whole `line`-byte lines of `region`, a run of a DMA area, that cover
/// the area's bytes `offset..offset + len`: as offsets from the region's
/// start, or `None` where the two do not meet. The region's length is a
/// multiple of `line`, so the lines stay inside it.
pub(crate) fn lines_in(
    region: &Range<usize>,
    line: usize,
    offset: usize,
    len: usize,
) -> Option<Range<usize>> {
    let end = offset.saturating_add(len).min(region.end);
    let start = offset.max(region.start);
    if line == 0 || start >= end {
        return None;
    }
    let start = (start - region.start) / line * line;
    let stop = (end - region.start).div_ceil(line) * line;
    Some(start..stop)
}

/// Internal RAM, as the processor reaches it through its cache: esp-hal's
/// DRAM, whose cache it maintains.
pub(crate) const INTERNAL_RAM: Range<usize> = 0x4FF4_0000..0x4FFC_0000;
/// Where the processor maps PSRAM.
pub(crate) const PSRAM: Range<usize> = 0x4800_0000..0x4C00_0000;
/// The L1 data cache's line, over internal RAM.
pub(crate) const CACHE_LINE: usize = 64;
/// The line over PSRAM, which the L2 cache backs. Its line is 64 or 128
/// bytes as configured; esp-hal assumes 128, and refuses less.
pub(crate) const PSRAM_CACHE_LINE: usize = 128;

/// The cache line over a pool of `len` bytes at `address`, if the
/// controller can be given it: cached internal RAM or PSRAM, where the
/// processor's address is the controller's too.
pub(crate) fn pool_line(address: usize, len: usize) -> Option<usize> {
    if len == 0 {
        return Some(CACHE_LINE);
    }
    let end = address.checked_add(len)?;
    let within = |memory: &Range<usize>| memory.start <= address && end <= memory.end;
    if within(&INTERNAL_RAM) {
        Some(CACHE_LINE)
    } else if within(&PSRAM) {
        Some(PSRAM_CACHE_LINE)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::{CACHE_LINE, PSRAM_CACHE_LINE, lines_in, pool_line};

    const PAGE: usize = 4096;

    #[test]
    fn a_range_inside_a_region_rounds_out_to_its_lines() {
        let region = 2 * PAGE..4 * PAGE;
        assert_eq!(lines_in(&region, 64, 2 * PAGE + 70, 10), Some(64..128));
        assert_eq!(lines_in(&region, 128, 2 * PAGE + 70, 100), Some(0..256));
    }

    #[test]
    fn whole_lines_stay_as_they_are() {
        let region = 0..PAGE;
        assert_eq!(lines_in(&region, 128, 256, 512), Some(256..768));
    }

    #[test]
    fn a_range_across_two_regions_is_cut_at_each() {
        let first = PAGE..2 * PAGE;
        let second = 2 * PAGE..3 * PAGE;
        let (offset, len) = (2 * PAGE - 10, 20);
        assert_eq!(lines_in(&first, 64, offset, len), Some(PAGE - 64..PAGE));
        assert_eq!(lines_in(&second, 128, offset, len), Some(0..128));
    }

    #[test]
    fn a_range_outside_a_region_or_empty_covers_nothing() {
        let region = PAGE..2 * PAGE;
        assert_eq!(lines_in(&region, 64, 0, PAGE), None);
        assert_eq!(lines_in(&region, 64, 2 * PAGE, 64), None);
        assert_eq!(lines_in(&region, 64, PAGE + 64, 0), None);
        assert_eq!(lines_in(&region, 0, PAGE, 64), None);
    }

    #[test]
    fn a_range_running_past_the_end_stops_at_the_region() {
        let region = PAGE..2 * PAGE;
        assert_eq!(
            lines_in(&region, 64, PAGE + 4000, usize::MAX),
            Some(3968..PAGE)
        );
    }

    #[test]
    fn a_pool_in_internal_ram_or_psram_gets_its_line() {
        assert_eq!(pool_line(0x4FF4_0000, 16 * PAGE), Some(CACHE_LINE));
        assert_eq!(pool_line(0x4800_0000, 128 * PAGE), Some(PSRAM_CACHE_LINE));
    }

    #[test]
    fn a_pool_anywhere_else_is_refused() {
        // The uncached alias of internal RAM.
        assert_eq!(pool_line(0x8FF4_0000, PAGE), None);
        // Internal RAM below esp-hal's DRAM, TCM, and LP RAM.
        assert_eq!(pool_line(0x4FF0_0000, PAGE), None);
        assert_eq!(pool_line(0x3010_0000, PAGE), None);
        assert_eq!(pool_line(0x5010_8000, PAGE), None);
        // Running off the end of internal RAM, or of PSRAM.
        assert_eq!(pool_line(0x4FFC_0000 - PAGE, 2 * PAGE), None);
        assert_eq!(pool_line(0x4C00_0000 - PAGE, 2 * PAGE), None);
    }

    #[test]
    fn an_empty_pool_is_fine_anywhere() {
        assert_eq!(pool_line(0x8FF4_0000, 0), Some(CACHE_LINE));
    }
}
