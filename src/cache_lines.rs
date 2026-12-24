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

#[cfg(test)]
mod tests {
    use super::lines_in;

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
}
