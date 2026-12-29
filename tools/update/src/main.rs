//! Signs a program and sends it to a board over the network, which installs
//! it beside the one it runs and restarts into it. Then sees that it runs,
//! opens its page once, and tells the board to keep it.
//!
//! ```sh
//! update new-key <file>          # a new signing key, once, and <file>.pub
//! update send <key file> <elf> <image> <address>
//! ```
//!
//! `<image>` is what `espflash save-image` makes of `<elf>`.
//! `scripts/update.ps1` does it all.

use std::{
    env, fs,
    io::{Read, Write as _},
    net::{Shutdown, SocketAddr, TcpStream, ToSocketAddrs as _},
    thread::sleep,
    time::{Duration, Instant},
};

use ab_boot::update::{
    HEADER_SIZE, VersionText,
    host::{Program, parse_key, sign_program},
    public_key,
};
use anyhow::{Context as _, Result, bail};
use esp32p4_boards::update::link::{
    GREETING_SIZE, Greeting, INSTALL, KEEP, PORT, install_message, keep_message, prove,
};
use zeroize::Zeroizing;

/// The board erases and writes as it reads, and checks it all at the end.
const PATIENCE: Duration = Duration::from_secs(30);
/// How long the new program may take to answer and to show that it works:
/// the board gives it 5 minutes.
const TRIAL: Duration = Duration::from_mins(4);

fn main() -> Result<()> {
    let args: Vec<String> = env::args().skip(1).collect();
    match args.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        ["new-key", file] => new_key(file),
        ["send", key, elf, image, address] => send(key, elf, image, address),
        _ => bail!("update new-key <file> | send <key file> <elf> <image> <address>"),
    }
}

/// Write a new key to `file`, and its public half, for the programs, to
/// `file` with `.pub` added. `file` must not exist, or be empty: one that a
/// script made private before there is a key in it.
fn new_key(file: &str) -> Result<()> {
    if fs::metadata(file).is_ok_and(|found| found.len() > 0) {
        bail!("{file} has a key already");
    }
    let mut seed = Zeroizing::new([0; 32]);
    getrandom::fill(&mut *seed).context("random numbers")?;
    let mut options = fs::OpenOptions::new();
    options.write(true).create(true).truncate(false);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut options, 0o600);
    let mut opened = options
        .open(file)
        .with_context(|| format!("writing {file}"))?;
    #[cfg(unix)]
    opened.set_permissions(std::os::unix::fs::PermissionsExt::from_mode(0o600))?;
    opened
        .write_all(Zeroizing::new(hex(&*seed)).as_bytes())
        .with_context(|| format!("writing {file}"))?;
    let public = format!("{file}.pub");
    fs::write(&public, hex(&public_key(&seed))).with_context(|| format!("writing {public}"))
}

fn send(key: &str, elf: &str, image: &str, address: &str) -> Result<()> {
    let text = Zeroizing::new(fs::read_to_string(key).with_context(|| format!("reading {key}"))?);
    let key = parse_key(&text).with_context(|| format!("{key} has no key"))?;
    let elf = fs::read(elf).with_context(|| format!("reading {elf}"))?;
    let image = fs::read(image).with_context(|| format!("reading {image}"))?;
    let (update, mine) = sign_program(&elf, &image, &key)?;
    let (header, image) = update
        .split_first_chunk::<HEADER_SIZE>()
        .context("no header")?;
    let address = (address, PORT)
        .to_socket_addrs()?
        .next()
        .with_context(|| format!("no address for {address}"))?;

    let (mut board, greeting) = connect(address, &mine)?;
    println!(
        "{mine}: {} bytes to {}, which runs {}",
        image.len(),
        address.ip(),
        VersionText(greeting.version)
    );
    let proof = prove(&install_message(&greeting.challenge, header), &key);
    // A board that refuses the header closes early: its answer says why.
    let sent = board
        .write_all(&[&[INSTALL], &header[..], &proof].concat())
        .and_then(|()| board.write_all(image));
    let answer = answer(&mut board)?;
    if !answer.starts_with("installed") {
        sent.with_context(|| format!("sending; the board says: {answer:?}"))?;
        bail!("the board says: {answer:?}");
    }
    println!("{answer}");
    keep(address, &mine, &key)
}

/// See the board run `mine`, use it once, and have it kept.
fn keep(address: SocketAddr, mine: &Program, key: &[u8; 32]) -> Result<()> {
    let end = Instant::now() + TRIAL;
    let mut last = String::from("the board did not come back");
    while Instant::now() < end {
        sleep(Duration::from_secs(2));
        let (mut board, greeting) = match connect(address, mine) {
            Ok(connected) => connected,
            Err(error) => {
                last = format!("{error:#}");
                continue;
            }
        };
        if greeting.version != mine.version {
            bail!(
                "the new program did not work: the board is back on {}",
                VersionText(greeting.version)
            );
        }
        open_page(address);
        let proof = prove(&keep_message(&greeting), key);
        let sent = board.write_all(&[&[KEEP], &proof[..]].concat());
        match sent.map_err(Into::into).and_then(|()| answer(&mut board)) {
            Ok(answer) if answer == "kept" => {
                println!("it works: {answer}");
                return Ok(());
            }
            Ok(answer) => last = format!("the board says: {answer:?}"),
            Err(error) => last = format!("{error:#}"),
        }
    }
    bail!("not kept, so the board goes back to the program before: {last}")
}

/// Open the program's page, if it has one: its own sign that it works. All of
/// it: the program takes a client that hangs up early for one it has not
/// served.
fn open_page(mut address: SocketAddr) {
    address.set_port(80);
    let Ok(mut page) = TcpStream::connect_timeout(&address, Duration::from_secs(2)) else {
        return;
    };
    let end = Instant::now() + Duration::from_secs(5);
    if page.set_read_timeout(Some(Duration::from_secs(2))).is_ok()
        && write!(page, "GET / HTTP/1.0\r\nHost: {}\r\n\r\n", address.ip()).is_ok()
    {
        let mut bytes = [0; 4096];
        while Instant::now() < end && page.read(&mut bytes).is_ok_and(|len| len > 0) {}
    }
}

/// Connect to the board, which must run the same product as `mine`: what the
/// PC signs next is for that one.
fn connect(address: SocketAddr, mine: &Program) -> Result<(TcpStream, Greeting)> {
    let mut board = TcpStream::connect_timeout(&address, Duration::from_secs(5))
        .with_context(|| format!("connecting to {address}"))?;
    board.set_read_timeout(Some(PATIENCE))?;
    board.set_write_timeout(Some(PATIENCE))?;
    let mut bytes = [0; GREETING_SIZE];
    board
        .read_exact(&mut bytes)
        .context("waiting for the board's greeting")?;
    let greeting = Greeting::from_bytes(&bytes).context("what answers takes no updates")?;
    let product = greeting.product.iter().copied();
    if !product
        .take_while(|byte| *byte != 0)
        .eq(mine.product.iter().copied())
    {
        bail!("the board runs another program: write this one over USB");
    }
    Ok((board, greeting))
}

/// The board's answer: one line.
fn answer(board: &mut TcpStream) -> Result<String> {
    board.shutdown(Shutdown::Write).ok();
    let mut answer = Vec::new();
    board
        .take(200)
        .read_to_end(&mut answer)
        .context("waiting for the board's answer")?;
    Ok(String::from_utf8_lossy(&answer)
        .chars()
        .filter(|c| !c.is_control())
        .collect())
}

fn hex(bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    bytes.iter().fold(String::new(), |mut text, byte| {
        // Writing to a string cannot fail.
        let _ = write!(text, "{byte:02x}");
        text
    })
}
