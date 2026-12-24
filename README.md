# esp32p4-boards

Support for ESP32-P4 boards on [esp-hal](https://github.com/esp-rs/esp-hal), in bare-metal Rust.

esp-hal drives the chip. This crate says what each board wires where: its console, its USB ports and the rest, taken from the board's schematic. Programs written for one board's layout then find their pins on another. The boards so far:

- **Waveshare ESP32-P4-NANO**: ESP32-C6 radio, Ethernet, an SD card slot, an audio codec.
- **Wireless-Tag WT99P4C5-S1**: ESP32-C5 radio, an SD card slot, Ethernet.

Both carry an ESP32-P4 of revision v3.x, the revision esp-hal supports.

## Building

The toolchain, its version and the board's target come from `rust-toolchain.toml`, so `rustup` installs them on the first build. A program is built for one board, picked by a feature:

```sh
cargo build --release -p esp32p4-boards-firmware --features nano
cargo build --release -p esp32p4-boards-firmware --features wt99p4c5-s1
```

The library's unit tests run on the host:

```sh
cargo test -p esp32p4-boards --lib --target x86_64-unknown-linux-gnu
```

(on Windows, `--target x86_64-pc-windows-msvc`).

## Running

[docs/bench.md](docs/bench.md) has how the boards connect to the PC and how to flash a program. The programs print their version on the console first; `hello` then prints its uptime once a second.

## Layout

- `src/`: the library, one module per board.
- `firmware/`: programs that run on the boards. They take their version from git (`version.json`, read by `firmware/build.rs`).

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
