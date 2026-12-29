//! A UVC camera's exposure mode: which terminal takes it, and what to set.
//!
//! A camera can keep its exposure without power. One left on manual at its
//! darkest gives a black picture until something sets it back.
//!
//! Nothing here is about a board: it stays until usb-drivers has it.

/// Descriptor types: an interface, and a class-specific one.
const INTERFACE: u8 = 0x04;
const CS_INTERFACE: u8 = 0x24;
/// The video class, and its control interface's subclass.
const VIDEO_CONTROL: (u8, u8) = (0x0E, 0x01);
/// An input terminal's descriptor subtype, and the camera's type of one.
const INPUT_TERMINAL: u8 = 0x02;
const CAMERA: u16 = 0x0201;
/// The bit of a camera terminal's `bmControls` for the exposure mode.
const HAS_MODE: u8 = 1 << 1;

/// Exposure modes, a bit each: time and iris by hand.
const MANUAL: u8 = 1;
/// Both by the camera.
const AUTO: u8 = 1 << 1;
/// Time by hand, iris by the camera.
const SHUTTER_PRIORITY: u8 = 1 << 2;
/// Time by the camera, iris by hand.
const APERTURE_PRIORITY: u8 = 1 << 3;

/// The number of the camera terminal with an exposure mode that a
/// configuration descriptor has on video control interface `interface`. A
/// descriptor cut short gives what came whole.
#[must_use]
pub fn terminal(configuration: &[u8], interface: u8) -> Option<u8> {
    let mut rest = configuration;
    let mut inside = false;
    while let Some((descriptor, after)) = rest
        .first()
        .filter(|&&length| length >= 2)
        .and_then(|&length| rest.split_at_checked(length.into()))
    {
        rest = after;
        match *descriptor {
            [_, INTERFACE, number, _, _, class, subclass, ..] => {
                inside = (class, subclass) == VIDEO_CONTROL && number == interface;
            }
            // The control bits come after the lens's three focal lengths.
            [
                _,
                CS_INTERFACE,
                INPUT_TERMINAL,
                id,
                low,
                high,
                _,
                _,
                _,
                _,
                _,
                _,
                _,
                _,
                size,
                controls,
                ..,
            ] if inside
                && size > 0
                && u16::from_le_bytes([low, high]) == CAMERA
                && controls & HAS_MODE != 0 =>
            {
                return Some(id);
            }
            _ => {}
        }
    }
    None
}

/// Whether a camera in mode `now` has its exposure time set by hand.
#[must_use]
pub fn by_hand(now: u8) -> bool {
    now == MANUAL || now == SHUTTER_PRIORITY
}

/// The mode to set on a camera that has the modes `supported`,
/// so that it sets its exposure time itself. `None` when it cannot.
#[must_use]
pub fn automatic(supported: u8) -> Option<u8> {
    [AUTO, APERTURE_PRIORITY]
        .into_iter()
        .find(|mode| supported & mode != 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    const HEAD: [u8; 9] = [9, 2, 0, 0, 2, 1, 0, 0x80, 50];
    const AUDIO: [u8; 9] = [9, INTERFACE, 2, 0, 0, 1, 1, 0, 0];
    const VIDEO: [u8; 9] = [9, INTERFACE, 3, 0, 1, 0x0E, 1, 0, 0];

    fn input(id: u8, kind: u16, controls: u8) -> [u8; 18] {
        let [low, high] = kind.to_le_bytes();
        let mut bytes = [0; 18];
        bytes[..6].copy_from_slice(&[18, CS_INTERFACE, INPUT_TERMINAL, id, low, high]);
        bytes[14..16].copy_from_slice(&[3, controls]);
        bytes
    }

    #[test]
    fn finds_the_camera_terminal() {
        // An audio input of the same subtype, and a video input that is no
        // camera, come first.
        let bytes = [
            &HEAD[..],
            &AUDIO,
            &input(7, CAMERA, HAS_MODE),
            &VIDEO,
            &input(4, 0x0401, HAS_MODE),
            &input(5, CAMERA, HAS_MODE),
        ]
        .concat();
        assert_eq!(terminal(&bytes, 3), Some(5));
        // Another video function's is not the one that streams.
        assert_eq!(terminal(&bytes, 4), None);
        // Cut anywhere, it finds nothing and reads nothing past the end.
        for end in 0..bytes.len() {
            assert_eq!(terminal(&bytes[..end], 3), None);
        }
    }

    #[test]
    fn leaves_a_camera_without_the_control() {
        let bytes = [&VIDEO[..], &input(5, CAMERA, !HAS_MODE)].concat();
        assert_eq!(terminal(&bytes, 3), None);
        // A length of 0 or 1 must not keep it in place.
        assert_eq!(terminal(&[0; 16], 0), None);
        assert_eq!(terminal(&[1; 16], 1), None);
        // A terminal too short to have control bits.
        let short = [8, CS_INTERFACE, INPUT_TERMINAL, 5, 1, 2, 0, 0];
        assert_eq!(terminal(&[&VIDEO[..], &short].concat(), 3), None);
    }

    #[test]
    fn changes_only_a_time_set_by_hand() {
        for mode in 0..=u8::MAX {
            assert_eq!(by_hand(mode), mode == MANUAL || mode == SHUTTER_PRIORITY);
        }
        assert_eq!(automatic(MANUAL | AUTO), Some(AUTO));
        assert_eq!(
            automatic(MANUAL | APERTURE_PRIORITY),
            Some(APERTURE_PRIORITY)
        );
        assert_eq!(automatic(0x0F), Some(AUTO));
        assert_eq!(automatic(MANUAL | SHUTTER_PRIORITY), None);
        assert_eq!(automatic(0), None);
    }
}
