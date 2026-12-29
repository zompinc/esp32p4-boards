# Bench

How the boards are wired to the PC, how to flash them and how to reset them. The conventions for sharing a PC with other boards' sessions are in the `zomp-bench` skill.

## Connections

| Board         | Console (UART0, 115,200 baud)                                 | Other USB                                                                                                                                           |
| ------------- | ------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| ESP32-P4-NANO | its USB-C socket: a CH343 (`1A86:55D3`), which also powers it | Type-A: the high-speed OTG port, a host port. Full-speed USB only on header P1 (pins 18, 19, 20), through a USB-C breakout; leave its VBUS unwired. |
| WT99P4C5-S1   | USB-C J1: a CP2102N (`10C4:EA60`), which also powers it       | Type-A J4 (or USB-C J3, not both): the high-speed OTG port. USB-C J2: full-speed PHY 0, device only.                                                |

Find a board's serial port by its bridge's USB ID and serial number, not by the order ports appear.

## Running a program

`scripts/run.ps1` builds a program for a board, flashes it, resets the board and logs its console, keeping the bench's busy file while it runs:

```sh
pwsh scripts/run.ps1 -Board nano -Program usb-webcam-probe -Seconds 90
```

It finds the port by the bridge's USB ID; `-Serial` picks among several, `-Port` names one. The steps it takes by hand are below.

## A temperature and humidity sensor on the ESP32-P4-NANO

`climate-probe` reads an SHT3x breakout on header P1, the one on the Ethernet jack's side. Wire it with the board unpowered:

| Sensor | Header P1    |
| ------ | ------------ |
| VIN    | pin 1, 3.3 V |
| SDA    | pin 3, GPIO7 |
| SCL    | pin 5, GPIO8 |
| GND    | pin 9        |

Pins 2 and 4, beside them, are 5 V: keep off them. The board has the bus's pull-ups (2.2k), and its audio codec answers there at `0x18`. The sensor answers at `0x44`, or at `0x45` with its address pin wired to 3.3 V, so two can share the bus.

## Flashing

Both boards boot ESP-IDF's second-stage bootloader, which starts the app at `0x10000`. The chips here are revision v3.2: ESP-IDF v5.5.1's bootloader does not boot them (it loops on a watchdog reset), and v5.5.7 does. Keep a bootloader from v5.5.7 or later on the board, and write only the program:

```sh
espflash save-image --chip esp32p4 target/riscv32imafc-unknown-none-elf/release/hello hello.bin
python -m esptool --chip esp32p4 -p <port> write-flash 0x10000 hello.bin
```

A board with no bootloader yet gets one with any ESP-IDF v5.5.7 build: `idf.py build merge-bin` in Espressif's `espressif/idf:release-v5.5` container, then `write-flash 0x0 build/merged-binary.bin`.

## Updating over the network

`room-page` on the ESP32-P4-NANO takes signed updates of itself. Set the board up over USB once:

1. Make the signing key: `pwsh scripts/update.ps1 -NewKey`. Keep a copy of it: without it, the board takes a program only over USB.
1. Build the bootloader and the partition table with two program slots: `sh scripts/bootloader.sh`. This bootloader goes back to the old program when a new one resets before it has shown that it works.
1. Write them: `python -m esptool --chip esp32p4 -p <port> write-flash 0x2000 target/bootloader/bootloader.bin 0x8000 target/bootloader/partition-table.bin`.
1. Write the program with `scripts/run.ps1`, which builds the key's public half into it.

From then on:

```sh
pwsh scripts/update.ps1 -Program room-page -Address <address>
```

The board takes only a newer version, so commit first: the version counts commits. It restarts into the new program within seconds. The script then sees that it answers, opens its page, and after 30 seconds tells the board to keep it. If that does not happen within 5 minutes, or the program crashes first, the old one comes back. Only a program that hangs before it starts its watchdog needs the power cut for that.

A program on another branch can have a lower version, and one of another name is refused. Write those over USB.

## The webcam's address

`room-page` shows a USB webcam's pictures only at an address with a secret code, which the console shows at the start: `http://<address>:8080/<code>/480`, or `/1080`. The sound of its microphone, if it has a USB Audio 1.0 one, is a WAV stream with the same code: `http://<address>:8081/<code>/sound`. Each serves one client at a time. The board makes the code at its first start and keeps it in the partition table's `code` partition, so a board with an older table needs `partition-table.bin` written again. Without that partition the code changes each start. For a new code, erase it: `python -m esptool --chip esp32p4 -p <port> erase-region 0x810000 0x1000`.

Whoever has the address can watch, and nothing is encrypted.

## Resetting

1. **The bridge's RTS line** resets the chip: both bridges wire RTS to EN and DTR to the boot pin. esptool resets the chip before and after it flashes. A serial terminal that opens the port with RTS asserted holds the chip in reset, so open it with RTS and DTR low.
1. **Download mode** (`esptool --after no-reset ...`) leaves the ROM running, with its USB serial/JTAG unit on full-speed PHY 0. It is a quick check that PHY 0's wiring reaches the PC: a working connection shows `303A:1001`.

The board is back when its console prints the bootloader's banner, then the program's first line.
