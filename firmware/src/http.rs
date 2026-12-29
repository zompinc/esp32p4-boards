//! As much of an HTTP/1.0 server as the programs on the network need: one
//! GET a connection, and a deadline on each stage, so that no client holds a
//! socket for long.

use core::fmt::Write;

use embassy_net::tcp::TcpSocket;
use embassy_time::{Duration, with_timeout};
use log::warn;

/// How long a client may take to ask, to take an answer, and to go.
pub const PATIENCE: Duration = Duration::from_secs(5);
/// The longest request line read, method and version included.
pub const LINE_BYTES: usize = 128;

/// Wait for a client on `port`, and read its request: the path it GETs, in
/// `line`. `None` if it asks nothing in time or anything else.
pub async fn request<'a>(
    socket: &mut TcpSocket<'_>,
    port: u16,
    line: &'a mut [u8; LINE_BYTES],
) -> Option<&'a str> {
    socket.set_timeout(Some(PATIENCE));
    // An answer's end would otherwise wait for the client's next ACK.
    socket.set_nagle_enabled(false);
    if let Err(error) = socket.accept(port).await {
        warn!("accept: {error:?}");
        return None;
    }
    let len = with_timeout(PATIENCE, head(socket, line)).await.ok()??;
    core::str::from_utf8(line.get(..len)?)
        .ok()?
        .strip_prefix("GET ")?
        .split(' ')
        .next()
}

/// Wait for a client on `port`, and see what `find` makes of the path it
/// asks for. `None` if that is nothing: the client has its answer then.
pub async fn client<T>(
    socket: &mut TcpSocket<'_>,
    port: u16,
    find: impl FnOnce(&str) -> Option<T>,
) -> Option<T> {
    let mut line = [0; LINE_BYTES];
    let Some(path) = request(socket, port, &mut line).await else {
        refuse(socket).await;
        return None;
    };
    let found = find(path);
    if found.is_none() {
        not_found(socket).await;
        finish(socket).await;
    }
    found
}

/// Read a request up to its blank line, keeping what fits `line` of its
/// first: how much that is. Closing with some of it unread could reset the
/// connection before the client has the answer.
async fn head(socket: &mut TcpSocket<'_>, line: &mut [u8; LINE_BYTES]) -> Option<usize> {
    let (mut len, mut first, mut empty) = (0, true, true);
    let mut bytes = [0; 256];
    loop {
        let read = match socket.read(&mut bytes).await {
            Ok(0) | Err(_) => return None,
            Ok(read) => read,
        };
        for byte in bytes.get(..read)? {
            match byte {
                b'\r' => {}
                b'\n' if empty => return Some(len),
                b'\n' => (first, empty) = (false, true),
                byte => {
                    empty = false;
                    if first {
                        // Too long a line is no request of ours.
                        *line.get_mut(len)? = *byte;
                        len += 1;
                    }
                }
            }
        }
    }
}

/// Answer with `status` (its code and reason) and `body`: whether the client
/// took it in time.
pub async fn answer(socket: &mut TcpSocket<'_>, status: &str, kind: &str, body: &[u8]) -> bool {
    let mut head = heapless::String::<256>::new();
    let written = write!(
        head,
        "HTTP/1.0 {status}\r\nContent-Type: {kind}\r\nContent-Length: {}\r\n\
         Cache-Control: no-store\r\n\r\n",
        body.len()
    );
    let sent = with_timeout(PATIENCE, async {
        written.is_ok() && write_all(socket, head.as_bytes()).await && write_all(socket, body).await
    });
    matches!(sent.await, Ok(true))
}

/// Say there is no such page.
pub async fn not_found(socket: &mut TcpSocket<'_>) {
    answer(socket, "404 Not Found", "text/plain", b"Not found\n").await;
}

/// End a connection whose client asked nothing we answer. It gets no time:
/// one that never answers would hold the socket.
pub async fn refuse(socket: &mut TcpSocket<'_>) {
    socket.abort();
    with_timeout(Duration::from_millis(100), socket.flush())
        .await
        .ok();
}

/// Close the connection. The caller then drops the socket, whatever its
/// state.
pub async fn finish(socket: &mut TcpSocket<'_>) {
    socket.close();
    // Whether the client saw the end is its own concern.
    with_timeout(PATIENCE, socket.flush()).await.ok();
}

/// Whether the client took all of `bytes`.
pub async fn write_all(socket: &mut TcpSocket<'_>, mut bytes: &[u8]) -> bool {
    while !bytes.is_empty() {
        match socket.write(bytes).await {
            Ok(written) if written > 0 => bytes = bytes.get(written..).unwrap_or_default(),
            _ => return false,
        }
    }
    true
}
