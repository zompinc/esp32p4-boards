//! Which program an update is for, and whose updates it takes.

use ab_boot::update::PublicKey;

/// A program that takes updates. Only
/// [`update_product!`](crate::update_product) makes one, so that the program
/// goes by what its signed image says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Product {
    pub(super) name: &'static str,
    pub(super) version: u64,
    pub(super) key: Option<PublicKey>,
}

impl Product {
    /// For [`update_product!`](crate::update_product), which says what these
    /// are.
    ///
    /// # Panics
    ///
    /// When one of them is something else (the message says what), or `version` is 0 with a key: that
    /// would take every update ever signed. In a `static` or `const`, the
    /// program does not build then.
    #[doc(hidden)]
    #[must_use]
    pub const fn new(name: &'static str, version: &str, key: Option<&str>) -> Self {
        assert!(
            !name.is_empty() && name.len() <= 16,
            "a product's name is 1 to 16 bytes"
        );
        let mut at = 0;
        while at < name.len() {
            assert!(
                name.as_bytes()[at].is_ascii_graphic(),
                "a product's name is ASCII without spaces"
            );
            at += 1;
        }
        let Ok(version) = u64::from_str_radix(version, 10) else {
            panic!("the version is not a number");
        };
        let key = match key {
            Some(_) if version == 0 => panic!("no version, so no updates"),
            Some(text) => Some(public_key(text.as_bytes())),
            None => None,
        };
        Self { name, version, key }
    }

    /// Its name, zero padded, as updates carry it.
    #[must_use]
    pub const fn padded_name(&self) -> [u8; 16] {
        let (name, mut padded, mut at) = (self.name.as_bytes(), [0; 16], 0);
        while at < name.len() {
            padded[at] = name[at];
            at += 1;
        }
        padded
    }

    /// Its version.
    #[must_use]
    pub const fn version(&self) -> u64 {
        self.version
    }
}

/// A key from its hex digits.
const fn public_key(text: &[u8]) -> PublicKey {
    assert!(text.len() == 64, "the update key is not 64 hex digits");
    let (mut key, mut at) = ([0; 32], 0);
    while at < 64 {
        let digit = match text[at] {
            digit @ b'0'..=b'9' => digit - b'0',
            digit @ b'a'..=b'f' => digit - b'a' + 10,
            digit @ b'A'..=b'F' => digit - b'A' + 10,
            _ => panic!("the update key is not 64 hex digits"),
        };
        key[at / 2] = key[at / 2] << 4 | digit;
        at += 1;
    }
    key
}

/// Say which product a program is, once in the program: `NAME` is then its
/// [`Product`](crate::update::Product), for the update server, and
/// `tools/update` finds its name and version in the program file.
///
/// ```
/// esp32p4_boards::update_product!(PRODUCT = "blinky", "7", None);
/// assert_eq!(PRODUCT.version(), 7);
/// ```
///
/// - The name is 1 to 16 ASCII characters without spaces. Programs whose
///   updates one key signs need different names: nothing else keeps an update
///   for one of them from another.
/// - The version is in decimal, and an update's must be higher:
///   `major << 48 | minor << 32 | patch`, say. Take it from the program's
///   build, `env!("FIRMWARE_VERSION_NUMBER")`, and let that be 0 when the
///   build cannot tell, as without the repository: with a key, the program
///   then does not build.
/// - The key is the public one its updates are signed with, in 64 hex digits:
///   `option_env!("UPDATE_PUBLIC_KEY")`. Without one it takes no updates. The
///   private key looks the same; given here, it would be in every image.
#[macro_export]
macro_rules! update_product {
    ($product:ident = $name:expr, $version:expr, $key:expr $(,)?) => {
        static $product: $crate::update::Product =
            $crate::update::Product::new($name, $version, $key);
        #[allow(unsafe_code, reason = "the update tool finds these by name")]
        // SAFETY: nothing else has these names.
        #[unsafe(no_mangle)]
        #[used]
        static UPDATE_PRODUCT: [u8; 16] = $product.padded_name();
        #[allow(unsafe_code, reason = "as above")]
        // SAFETY: as above.
        #[unsafe(no_mangle)]
        #[used]
        static UPDATE_VERSION: u64 = $product.version();
    };
}

#[cfg(test)]
mod tests {
    use super::Product;

    const KEY: &str = "00112233445566778899aAbBcCdDeEfF000102030405060708090a0b0c0d0e0f";

    #[test]
    fn a_product_is_what_its_program_says() {
        let product = Product::new("blinky", "4295098368", Some(KEY));
        assert_eq!(&product.padded_name(), b"blinky\0\0\0\0\0\0\0\0\0\0");
        assert_eq!(product.version(), 0x1_0002_0000);
        let key = product.key.expect("a key");
        assert_eq!(key[..4], [0x00, 0x11, 0x22, 0x33]);
        assert_eq!(key[12..18], [0xcc, 0xdd, 0xee, 0xff, 0x00, 0x01]);
        assert_eq!(key[31], 0x0f);

        let product = Product::new("sixteen-letters!", "0", None);
        assert_eq!(&product.padded_name(), b"sixteen-letters!");
        assert_eq!(product.key, None);
    }

    #[test]
    #[should_panic = "1 to 16 bytes"]
    fn a_name_that_is_too_long_is_none() {
        let _ = Product::new("seventeen-letters", "1", None);
    }

    #[test]
    #[should_panic = "1 to 16 bytes"]
    fn neither_is_an_empty_one() {
        let _ = Product::new("", "1", None);
    }

    #[test]
    #[should_panic = "ASCII without spaces"]
    fn nor_one_that_no_update_could_carry() {
        let _ = Product::new("bl\0nky", "1", None);
    }

    #[test]
    #[should_panic = "not a number"]
    fn a_version_is_a_number() {
        let _ = Product::new("blinky", "1.2", None);
    }

    #[test]
    #[should_panic = "no version"]
    fn a_program_without_a_version_takes_no_updates() {
        let _ = Product::new("blinky", "0", Some(KEY));
    }

    #[test]
    #[should_panic = "64 hex digits"]
    fn a_key_has_all_its_digits() {
        let _ = Product::new("blinky", "1", KEY.get(1..));
    }

    #[test]
    #[should_panic = "64 hex digits"]
    fn an_empty_key_is_not_the_lack_of_one() {
        let _ = Product::new("blinky", "1", Some(""));
    }
}
