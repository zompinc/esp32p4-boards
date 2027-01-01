# Local patches

`embassy-net-esp-hosted` from embassy's main branch at c135b62af805273792354b9fe460b46582edc956 (MIT OR Apache-2.0, [embassy-rs/embassy](https://github.com/embassy-rs/embassy)), unreleased because its SDIO transport (embassy-rs/embassy#6424, #6481) came after 0.3.0. Changed here:

1. Built against the released embassy crates esp-hal uses (`embassy-sync` 0.8, `embassy-time` 0.5, `embassy-futures` 0.1, `embassy-net-driver-channel` 0.4) instead of path dependencies: patching all of embassy to main breaks esp-hal's crates. That takes the 0.4 channel API: `State<MTU, N_RX, N_TX>`, `tx_buf`/`tx_done`, `try_rx_buf`/`rx_done`, and `Control` keeping the MAC address itself, since 0.4 cannot read it back.
1. Access point mode for esp-hosted-mcu: `Control::start_ap(ssid, password, channel)` sets the mode, sends a WPA2 (CCMP) `wifi_ap_config` and starts WiFi, and data frames then go out on the AP interface (2) and come in on either. The nested `pmf_cfg` and `bss_max_idle_cfg` are always sent: without them the C6 stopped answering and its heartbeat stopped.
1. SDIO streaming mode, the default of esp-hosted-mcu and what Waveshare's C6 firmware runs: the SDIO interface reads whatever is pending (in chunks of up to 4 KiB, each read's address encoding the bytes still pending) into a stream buffer and hands the back-to-back packets out one at a time, without waiting for another interrupt while packets or pending bytes are left. Upstream supports packet mode only, and dropped the first transfer holding two packets.
1. A received checksum of zero is accepted. Waveshare's C6 firmware on the ESP32-P4-NANO is built with the SDIO checksum off and sends zero, which ESP-Hosted's own host accepts too.

The first commit of this directory is the unchanged upstream copy, so `git diff` against it shows the patch.
