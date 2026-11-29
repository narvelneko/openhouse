# doorman dongle firmware (`doorman/dongle-fw`)

nRF52840 Dongle (PCA10059 or compatible), tinyusb, polled main loop (no radio interrupts). Sources:
`src/main.c` (USB commands, crash record, bootloader entry), `src/link.c` (the air link: slots,
joining/pairing, hopping, go-back-N, codec), `src/usb_descriptors.c`, `src/dongle.h` (`DONGLE_FW_VERSION`,
VID/PID 6767:0727, command numbers).

## Boards (`doorman/boards/*.json`)

One file per build; the file name is the board name. `doorman/tools/boards.py` turns them into
`build/board_<name>.h` (passed with `-include`: BOARD_ID, DONGLE_PRODUCT, LED, FEM, REGOUT0, PAIR_PAGE,
GPREGRET values), `build/boards.mk` (which boards to build, chip and layout) and the apps' table
`src/common/doorman_boards.hpp` (checked in; CI runs `check-cpp`). Left-out fields take defaults.
The flash layout follows from the fields: `idx` for the Index radio, `833_uf2` for an nRF52833, `sd` with a
SoftDevice, else `std`. Ids 0-4 are openhouse's own boards (their own installer tiles); higher ids are listed
under Other Dongles. A board with and without a SoftDevice shares one id (two files).
How to add one: `doorman/boards/ADDING_DEVICES.md`. `make check-nrf52833` builds only the nRF52833 boards.

## Packages: one zip per board

`make` also writes `build/zips/<board>.zip` (`boards.py zip`): board.json (the board, the firmware version),
the install image (install.uf2 or install.hex; image.bin for the Index radio), bank-a.bin and bank-b.bin.
`scripts/stage-firmwares.py` puts them in `firmwares/dongle/`. CI's firmware job builds `firmwares/` once and
the Linux and Windows jobs package that (OPENHOUSE_FIRMWARES); `scripts/build-all.sh` does the same locally.

## Two builds (same code, different flash base)

| UF2 | For | App base | RAM |
|---|---|---|---|
| `doorman_dongle_sd.uf2` | dongles whose UF2 bootloader sits on Nordic's MBR/SoftDevice (the usual Adafruit-style bootloader) | 0x26000 (`ld/app_sd.ld`) | from 0x20003400 (SoftDevice RAM untouched) |
| `doorman_dongle_nosd.uf2` | UF2 bootloader without SoftDevice | 0x1000 (`ld/app_nosd.ld`) | from 0x20000000 |

Info (cmd 0x01) reports which variant is running, whether the SoftDevice magic is still in flash and
the board (byte 57: 0 UF2, 1 Holyiot 21017, 2 Nordic nRF52840 Dongle PCA10059);
doorman-dongle-manager picks the file name from that. Flash end 0xED000; the **paired table** is page 0xEC000
(magic "OHPR", never erased if the code grows into it). RAM from 0x2003E000 holds the crash record.

## Install / update

* `CMD_DFU_UF2` (0x10) sets GPREGRET and resets into the UF2 bootloader; the drive appears, the UF2 is
  copied, the bootloader starts the app. `tools/dongle.py flash sd|nosd|FILE` and doorman-dongle-manager's
  Firmware page do exactly this. By hand: double-tap reset.
* Holyiot 21017 (`doorman_dongle_holyiot.hex`, Nordic's open USB DFU bootloader): 0x10 sets GPREGRET 0xB1
  instead and the bootloader's serial port (1915:521F) appears; openhouse-installer and doorman-dongle-manager
  flash it with Nordic's serial DFU (`src/common/nordic_dfu.cpp`). Pairings live at 0xDA000 there (the
  bootloader owns 0xE0000+), the SKY66112 amplifier is switched by CTX P0.24 / CRX P0.22, TX power -4 dBm.
* PCA10059 (`doorman_dongle_pca10059.hex`): the same layout, bootloader, LED (P0.06) and update path as the
  Holyiot, no amplifier (TX +8 dBm). It runs off USB (VDDH): on first boot it sets UICR REGOUT0 to 3.0 V
  once (an unset chip gives 1.8 V GPIO, too low for the LEDs), like Nordic's board code. The bootloader
  looks the same on USB for both boards (1915:521F): the installer flashes the image of the board picked.
* 0x11 enters serial DFU instead. A brand-new PCA10059 with Nordic's stock bootloader needs a UF2 bootloader
  first (not automated).

## Robustness

* Watchdog; crash record (HardFault/MemManage/BusFault/UsageFault/WDT with pc, lr, CFSR, HFSR, count)
  survives resets and is read with cmd 0x01, cleared with 0x14; 0x13 forces one (test).
* Quick-crash counter: repeated crashes right after boot are counted (cmd 0x01 byte 52).

## Timing and capacity

See `protocol.md` for the air schedule. Per-slot overhead ~450 µs (turnaround, headers, guard), so bigger
responses win: 6 devices × 120 B = 6.3 ms cycle, ~18 kB/s each against ~8 kB/s needed on air. USB is the
other limit: one 64 B report per ms per HID interface, hence two interfaces (even/odd slots). Realistic
ceiling ≈ 8 devices per dongle (needs `DML_SLOTS` and the USB split changed); 16–20 only with worse latency.

## USB name, control path, hang detector (0x0019-0x001B)

* Product string names the board: "Doorman Dongle Pro Micro" (sd/nosd UF2), "Doorman Dongle Holyiot",
  "Doorman Dongle PCA10059". Host code (driver, dongle manager, `dongle.py`) matches the
  "Doorman Dongle" prefix.
* Commands also work over the control endpoint: a feature SET_REPORT carries the command (as the OUT
  report does), a feature GET_REPORT on interface 0 returns the last reply. Kept on purpose: a dongle
  whose interrupt endpoints don't get through (seen behind one USB hub: control worked, interrupt
  transfers were never scheduled) can still be read and sent to DFU.
* 0x7E: USB controller state (usb_rx/tx, EPSTATUS, EPDATASTATUS, EPIN/OUTEN, USBADDR, SIZE.EPOUT1-4,
  mounted, safe mode, FICR part/variant, HFCLKSTAT).
* Hang detector: SysTick (highest priority) checks a heartbeat stamped by the main loop and
  usb_service(); stale for 2 s, it records the stuck pc/lr as crash type 6 ("hang") and resets. The boot
  after a hang runs in safe mode (no radio, USB only; cmd 0x01 byte 58) until a power cycle.

## Local tinyusb change: EP0 after a misread SETUP (openhouse #158)

* `third_party/tinyusb/src/portable/nordic/nrf5x/dcd_nrf5x.c` carries a local change, marked `doorman:` and
  listed in `third_party/VERSIONS.txt`. Without it, dongles wedged: EP0 OUT stayed armed for a data stage that
  never came, so every later control-IN status stage failed `TU_ASSERT(!xfer->started)` and string requests
  timed out (5 s each) until a reset, while the HID endpoints kept working. This fits a GET_DESCRIPTOR whose
  direction bit read as OUT during an OUT EasyDMA (tinyusb #4060); 0.17's usbd doesn't check that bit.
* The change: wait (bounded) for a running EasyDMA's END before reading SETUP (tinyusb #4164); a new SETUP
  retires EP0 OUT; the status stage and EP0DATADONE use the direction captured with the SETUP; an OUT END for
  a retired transfer skips that endpoint (tinyusb #4059).
* Updating tinyusb: drop the change once the new version has #4164 (merged after 0.21.0); otherwise carry it
  over, or the wedge comes back with nothing in the diff to explain it.

## Kuroshin dongle (nRF52840, Nordic SDK open USB bootloader)

* Runs the PCA10059 image. Pads: shorting pad 1 and pad 5 (RESET P0.18 and GND, the 5-pad row on the
  chip side) enters DFU (1915:521F); then flash like a PCA10059.
* Its bootloader only enters DFU on a pin reset or an invalid app: GPREGRET entry is compiled out, and
  before starting the app it ACL-locks the MBR, the app image, itself and its settings. So DFU can't be
  requested from software: the app can't invalidate itself, and driving P0.18 as a GPIO bus-faults.
  Every update needs the pads.
* Behind one USB hub its interrupt endpoints never got through (control worked); on another port it
  works. After flashing, the host sometimes doesn't see it again until it's replugged.

## Two-bank layout and self-update (0x0020, every board)

* Flash: a boot stub at the app start (0x1000; 0x26000 for the Pro Micro "sd" build); then bank A and bank B, each a 4 KB header page + image (`src/banks.h`):
  "std" A 0x10000 / B 0x70000 (0x60000 each), "sd" A 0x30000 / B 0x8E000 (0x5E000 each, to the pairing
  page). nRF52833: "833_uf2" A 0x10000 / B 0x30000 (0x20000 each), "833_sd" (S140 7.3.0, the stub
  at 0x27000) A 0x32000 / B 0x48000 (0x16000 each, to 0x5E000, below the pairing page 0x5F000). Header: magic "OHBK", sequence, size, CRC32, origin (CRC of the stub payload the chain started from).
* The stub boots the valid bank with the highest sequence. What a bootloader installs (first install,
  rescue, downgrade) always takes effect, in one of two ways by the board's bootloader:
* UF2 boards (Pro Micro sd/nosd, the generic UF2 boards): the install image writes bank A itself
  (`tools/mkinstall.py`): the stub (464 B), a staged header {magic and sequence erased, size, CRC, origin =
  the CRC, "OHST" in word 5; the rest of its 256 B erased} and bank A's image at its address, in that order.
  The Adafruit bootloader writes each 256 B block where it says and checks neither size nor CRC, so the
  install image is limited only by the bank (sd 380,928 B). On boot the stub checks the staged image's CRC,
  then writes the sequence (bank B's + 1, or 1) and then the magic: both only clear bits of erased words,
  and each header word is written twice since its erase (the bootloader's page write, the stub), the chip's
  n_WRITE. If power was lost in one of those two writes (the sequence written or torn, the magic torn), the
  next boot erases the header page and writes the whole header again from a copy, magic last; a power loss
  during that leaves bank A invalid, as a cut copy does. A copy cut short leaves bank A staged and invalid
  (the bootloader writes the header page before any image page): bank B runs if valid, else nothing until
  the copy is repeated. Older firmware and stubs read a staged header as an invalid bank; an older install
  image flashed over a staged install (or the other way round) takes effect as usual. The build checks each
  UF2 block by block (`mkinstall.py check`: aligned, family, numbered, ascending, at most the bootloader's
  block count, only the stub and bank A and below the app area's end of bootloader 0.6.0 and older (0xAD000
  nRF52840, 0x6D000 nRF52833), exactly the install's blocks and bytes). `make stubtest` runs every board's
  stub in an emulator (unicorn) against models of the flash (bit-clearing writes, READY, n_WRITE, torn
  writes), the bootloader (one cached page, written out on a page change) and the bank updates: installs,
  bank updates both ways, re-flashing while bank B is newest, cut copies, blocks out of order, power loss
  and torn writes in the stub (and again during the rewrite), a damaged image, a 370 KB image, the vectors
  each bank is entered with, and with `OLD=<build dir>` the older format over the new and back (CI builds
  that from 58baac8).
* Nordic DFU boards (Holyiot, PCA10059, Kuroshin, the generic DFU boards): the bootloader CRC-checks and
  write-protects the image it installed on every boot, so nothing in it may change and bank A can't be in
  it. The stub carries bank A's image as payload: with no valid bank, or when the newest bank's origin isn't
  its payload (a bootloader just installed a new one), it installs its payload into bank A first
  (sequence + 1). Limit: the stub region, 61,440 B (std).
* The payload is bank A's image packed (`src/lz_unpack.h`, `tools/lzpack.py`; about 89 %), which the "sd"
  stub needed while it carried one (only 0x26000-0x30000 for itself and the payload). The stub unpacks it straight into bank A and writes the
  header only once the CRC the payload names matches. Every build unpacks each payload again on the host with
  the stub's own code (`tools/lzcheck.c`) and fails if it isn't the bank image byte for byte. Only install
  images changed: bank images and self-updates are as before, and a dongle keeps its stub until a bootloader
  installs another, so dongles installed before this need nothing.
* The firmware is built with LTO; functions only called from inline asm (`crash_entry`, `systick_c`) are
  marked `used`, or LTO drops them. `link.c`'s `#pragma GCC optimize("O2")` still holds under LTO (GCC 14:
  `decode_step` 3.9 KB with it, 1.2 KB without).
* Self-update (no bootloader): 0x40 [size][crc] erases the other bank (header page first), 0x41
  [offset][n][bytes] writes into it, 0x42 checks the CRC, writes the header (sequence + 1, origin copied)
  and restarts. A failed or interrupted update leaves the running bank as it was. `dongle.py bank-update`,
  the dongle manager's Update button and the installer do this; the bootloader is only for a first
  install or a rescue.
* Build outputs: `doorman_dongle_<board>.hex/.uf2` (the install image: staged for UF2 boards, stub + payload
  for Nordic DFU) and
  `doorman_dongle_<board>_a.bin / _b.bin` (bank images), packed into the board's zip.
  cmd 0x01 byte 59: the running bank (1 A, 2 B).
* Verified 2026-11-21: Pro Micro (sd) converted through UF2, two bank updates both ways, a bootloader
  flash of a different build won over the banks and a second one brought the first back; Kuroshin bank
  updates both ways; an update interrupted after the erase and half the writes left the old bank running.
* Verified 2026-11-29, staged install on a fresh nice!nano clone (UF2 Bootloader 0.6.0, S140 6.1.1, sd): the
  first install booted bank A with sequence 1; bank updates both ways; re-flashing while bank B was newest
  took over in A; the older stub + payload UF2 over it and the staged one back again both took effect; a
  300 KB image booted from bank A; a copy of half the blocks (block count cut, so the bootloader reset on its
  own) left bank B running and a full copy then took over.
