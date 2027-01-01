# Local patches

`embassy-net-esp-hosted` from embassy's main branch at c135b62af805273792354b9fe460b46582edc956 (MIT OR Apache-2.0, [embassy-rs/embassy](https://github.com/embassy-rs/embassy)), unreleased because its SDIO transport (embassy-rs/embassy#6424, #6481) came after 0.3.0. Changed here:

1. Built against the released embassy crates esp-hal uses (`embassy-sync` 0.8, `embassy-time` 0.5, `embassy-futures` 0.1, `embassy-net-driver-channel` 0.4) instead of path dependencies: patching all of embassy to main breaks esp-hal's crates. That takes the 0.4 channel API: `State<MTU, N_RX, N_TX>`, `tx_buf`/`tx_done`, `try_rx_buf`/`rx_done`, and `Control` keeping the MAC address itself, since 0.4 cannot read it back.
1. Access point mode for esp-hosted-mcu: `Control::start_ap(ssid, password, channel)` sets the mode, sends a WPA2 (CCMP) `wifi_ap_config` and starts WiFi, and data frames then go out on the AP interface (2) and come in on either. The nested `pmf_cfg` and `bss_max_idle_cfg` are always sent: without them the C6 stopped answering and its heartbeat stopped.
1. SDIO streaming mode, the default of esp-hosted-mcu and what Waveshare's C6 firmware runs: the SDIO interface reads whatever is pending (in chunks of up to 4 KiB, each read's address encoding the bytes still pending) into a stream buffer and hands the back-to-back packets out one at a time, without waiting for another interrupt while packets or pending bytes are left. Upstream supports packet mode only, and dropped the first transfer holding two packets.
1. A received checksum of zero is accepted. Waveshare's C6 firmware on the ESP32-P4-NANO is built with the SDIO checksum off and sends zero, which ESP-Hosted's own host accepts too.
1. Flow control for esp-hosted-mcu: the co-processor's start message is answered with ESP-Hosted's throttling thresholds, and network data waits while the co-processor asks for a pause (SDIO interrupts 7 and 6). Without the answer it drops what the radio cannot take at once: a WT99P4C5-S1 then sent 0.2 Mbit/s over TCP, and read 17. The channel has 16 receive and 8 transmit buffers instead of 4 and 4.
1. `Control::set_power_saving(on)` for esp-hosted-mcu, with its request (270, 526) enabled by hand in the `.proto` and in the generated `mod.rs`. By default the radio sleeps between beacons: a WT99P4C5-S1 then answered a ping in 62 ms on average, and in 2 ms with it off.
1. Upstream's requests are logged by their kind or length alone, and packets by their header, as `connect`'s holds the password; an answer that is too long or has a short MAC address is an error instead of a panic; and the heartbeat's end is noticed also while the interface is always ready.

The first commit of this directory is the unchanged upstream copy, so `git diff` against it shows the patch.

Known gap: after a header that makes no sense, the SDIO stream is not brought back in step. The heartbeat then usually stops, and the runner ends after 20 s.

`LICENSE-MIT` and `LICENSE-APACHE` are embassy's, from the same commit. The `.proto` files are Espressif's, with their own notices.
