//! Signs a program and sends it to a board over the network, which installs
//! it beside the one it runs and restarts into it.
//!
//! ```sh
//! update new-key <file>          # a new signing key, once, and <file>.pub
//! update send <elf> <image> <address>
//! ```
//!
//! `<image>` is what `espflash save-image` makes of `<elf>`. The signing key
//! is read from `UPDATE_SIGNING_KEY`. `scripts/update.ps1` does it all.

use std::{
    env, fs,
    io::{Read as _, Write as _},
    net::{Shutdown, TcpStream},
    time::Duration,
};

use ab_boot::update::{
    HEADER_SIZE,
    host::{sign_program, signing_key_from_env},
    public_key,
};
use anyhow::{Context as _, Result, bail};
use zeroize::Zeroizing;

/// Where the board takes updates.
const PORT: u16 = 8266;
/// The board erases and writes as it reads, and checks it all at the end.
const PATIENCE: Duration = Duration::from_secs(30);

fn main() -> Result<()> {
    let args: Vec<String> = env::args().skip(1).collect();
    match args.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        ["new-key", file] => new_key(file),
        ["send", elf, image, address] => send(elf, image, address),
        _ => bail!("update new-key <file> | send <elf> <image> <address>"),
    }
}

/// Write a new key to `file`, which must not exist, and its public half, for
/// the programs, to `file` with `.pub` added.
fn new_key(file: &str) -> Result<()> {
    let mut seed = Zeroizing::new([0; 32]);
    getrandom::fill(&mut *seed).context("random numbers")?;
    let mut options = fs::OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut options, 0o600);
    options
        .open(file)
        .and_then(|mut file| file.write_all(Zeroizing::new(hex(&*seed)).as_bytes()))
        .with_context(|| format!("writing {file}"))?;
    let public = format!("{file}.pub");
    fs::write(&public, hex(&public_key(&seed))).with_context(|| format!("writing {public}"))
}

fn send(elf: &str, image: &str, address: &str) -> Result<()> {
    let key = signing_key_from_env()?;
    let program = fs::read(elf).with_context(|| format!("reading {elf}"))?;
    let image = fs::read(image).with_context(|| format!("reading {image}"))?;
    let (update, program) = sign_program(&program, &image, &key)?;
    println!(
        "{program}: {} bytes to {address}",
        update.len() - HEADER_SIZE
    );

    let mut board =
        TcpStream::connect((address, PORT)).with_context(|| format!("connecting to {address}"))?;
    board.set_read_timeout(Some(PATIENCE))?;
    board.set_write_timeout(Some(PATIENCE))?;
    // A board that refuses the header closes early: its answer says why.
    let sent = board.write_all(&update);
    board.shutdown(Shutdown::Write).ok();
    let mut answer = String::new();
    let heard = board.read_to_string(&mut answer);
    let answer = answer.trim();
    if answer.starts_with("installed") {
        println!("{answer}");
        return Ok(());
    }
    if !answer.is_empty() {
        bail!("the board says: {answer}");
    }
    sent.context("sending")?;
    heard.context("waiting for the board's answer")?;
    bail!("the board closed the connection without an answer")
}

fn hex(bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    bytes.iter().fold(String::new(), |mut text, byte| {
        // Writing to a string cannot fail.
        let _ = write!(text, "{byte:02x}");
        text
    })
}
