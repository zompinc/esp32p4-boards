# esp32p4-boards

Support for ESP32-P4 boards on [esp-hal](https://github.com/esp-rs/esp-hal), in bare-metal Rust.

esp-hal drives the chip. This crate says what each board wires where: its console, its USB ports and the rest, taken from the board's schematic. Programs written for one board's layout then find their pins on another. The boards so far:

- **Waveshare ESP32-P4-NANO**: ESP32-C6 radio, Ethernet, an SD card slot, an audio codec.
- **Wireless-Tag WT99P4C5-S1**: ESP32-C5 radio, an SD card slot, Ethernet.

Both carry an ESP32-P4 of revision v3.x, the revision esp-hal supports.

The `usb-host` feature hands the high-speed OTG controller to [usb-drivers](https://github.com/zompinc/usb-drivers)' `usb_host::dwc2` as a USB host: its registers, the memory it walks with the cache handled, and a clock. The `ethernet` feature starts the ESP32-P4-NANO's Ethernet on esp-hal's driver, and `network` puts embassy's IP stack on it. The `update` feature installs a signed program beside the one that runs, with a way back when it does not work, and `update-server` takes such updates from the network. The `csi` feature receives a ribbon camera's pictures over MIPI-CSI, raw or in colour as the JPEG encoder takes them, and `ov5647` sets up that camera sensor.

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

[docs/bench.md](docs/bench.md) has how the boards connect to the PC and how to flash a program. The programs print their version on the console first; `hello` then prints its uptime once a second. `usb-host-probe` brings the high-speed port up as a host, prints the registers it set, and reads the descriptors of each device plugged into it. `usb-webcam-probe` streams a UVC webcam on that port, MJPEG at 640x480 and then 1920x1080, and reports each second the frames that arrived whole; 1080p needs its buffers in PSRAM (`--features nano,psram-pool`). `usb-headset-probe` drives a USB headset there: a 1 kHz tone to its earpiece and its microphone's level, for 30 s. `usb-hub-probe` walks a tree of hubs on that port, addresses every device and streams a headset found behind them. `usb-keyboard-probe` reads a full-speed boot keyboard's key presses for 60 s. `usb-hfnum-probe` checks the controller's frame number register for reads that jump ahead. `ethernet-probe` takes an address by DHCP on the ESP32-P4-NANO, answers pings, and sends to whoever connects to port 5001 for 5 s to measure the rate. `webcam-stream-probe` does both at once on that board: it reads a UVC webcam and serves its pictures to one browser or other HTTP client, at an address the console shows, unencrypted. Use the programs on the network only on one you trust: any host there can stop the board. `csi-probe` takes pictures from an OV5647 ribbon camera on the ESP32-P4-NANO, in both sizes, and reports each second those that arrived whole. `climate-probe` reads SHT3x temperature and humidity sensors on the ESP32-P4-NANO's I2C bus. `room-page` serves the first one's readings as a web page, to anyone on the network, streams a USB webcam as `webcam-stream-probe` does if there is one, and the sound of its microphone, and takes signed updates of itself ([docs/bench.md](docs/bench.md#updating-over-the-network)). `memory-cost` times a cache line's writeback and invalidate, and word accesses to cached and uncached RAM.

## Layout

- `src/`: the library, one module per board, and `usb_host` for the `usb-host` feature.
- `firmware/`: programs that run on the boards, and what they share (`firmware/src/lib.rs`). They take their version from git (`version.json`, read by `firmware/build.rs`).

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.
