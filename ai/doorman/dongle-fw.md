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
The flash layout follows from the fields: `valve` for the Index and NekoVR radios, `833_uf2` for an nRF52833, `sd` with a
SoftDevice, else `std`. Ids 0-4 are openhouse's own boards (their own installer tiles); higher ids are listed
under Other Dongles. A board with and without a SoftDevice shares one id (two files).
How to add one: `doorman/boards/ADDING_DEVICES.md`. `make check-nrf52833` builds only the nRF52833 boards.

## Packages: one zip per board

`make` also writes `build/zips/<board>.zip` (`boards.py zip`): board.json (the board, the firmware version),
the install image (install.uf2 or install.hex; image.bin, the stub image, for the Valve radios), bank-a.bin and bank-b.bin.
`scripts/stage-firmwares.py` puts them in `firmwares/dongle/`. CI's firmware job builds `firmwares/` once and
the Linux and Windows jobs package that (OPENHOUSE_FIRMWARES); `scripts/build-all.sh` does the same locally.

## Two builds (same code, different flash base)

| UF2 | For | App base | RAM |
|---|---|---|---|
| `doorman_dongle_sd.uf2` | dongles whose UF2 bootloader sits on Nordic's MBR/SoftDevice (the usual Adafruit-style bootloader) | 0x27000 (`ld/stub_sd.ld`); the installer adds a jump at the SoftDevice's own end (any version) | from 0x20003400 (SoftDevice RAM untouched) |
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
  "Doorman Dongle PCA10059". The driver (`doorman_dongle.cpp`) and `dongle.py` match the
  "Doorman " prefix and the dongle manager matches `6767:0727` only, so the Index and NekoVR radio builds
  ("Doorman Valve Index Radio", "Doorman NekoVR Radio") are found too;
  `dongle.py`'s commands that rewrite its firmware or can drop it into a bootloader (flash, dfu, bank-update,
  crash-test) take only "Doorman Dongle", and say so when the device asked for is a radio.
  The driver also takes a dongle whose product string is empty (`doorman_dongle.cpp:130`); `dongle.py`
  doesn't (none seen yet).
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

## TinyUSB's asserts are counted (0x0056)

* `src/tusb_config.h` defines `TU_ASSERT` (TinyUSB's `tusb_verify.h` only defines it when it isn't), so a failed
  assert counts and keeps its `__LINE__` instead of returning silently (read with CMD_STATS, `protocol.md`). It's
  app-side: no change to TinyUSB itself. The driver logs `usb: asserts N (last line L), ...`.
* Line numbers are unique across the TinyUSB files built, so the line names the site. The ones that matter:
  | line | file | meaning |
  |---|---|---|
  | 346 | `device/usbd.c` | `queue_event`: event queue full (16), an event dropped (tinyusb's task starved: see the gap in bytes 36-37) |
  | 1322 | `device/usbd.c` | `usbd_edpt_xfer` on a busy endpoint |
  | 402 | `class/hid/hid_device.c` | HID OUT not re-armed after a report |
  | 439 | `portable/nordic/nrf5x/dcd_nrf5x.c` | a DMA started on an endpoint already started |
* Telling a closed dongle's cases apart in a log: assert line 346 with `dma defers` rising is tinyusb #4059; an
  unasked `usb:` line (`last command 2.0 s ago`, then 4, 8 ...) with no new assert and `up` still counting is OUT
  stuck with TinyUSB healthy (the host side, or the DCD); nothing after `a read failed`, then a boot line with a
  small `up`, is a reset. A dongle opened with OUT already stuck (no info reply) logs the unasked lines only after its
  first `a write failed`, and the next can take as long as the dongle has already been stuck.
* Updating TinyUSB: these lines move. Update this table with it (`grep -n TU_ASSERT` over the files in the Makefile).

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

* Flash: a boot stub at the app start (0x1000; 0x27000 for the "sd" build, above any SoftDevice that fits: the installer reads the installed one's end from CURRENT.UF2, word 0x3008, and puts a copy of the stub's vector table there), with bank A's image
  as payload; then bank A and bank B, each a 4 KB header page + image (`src/banks.h`):
  "std" A 0x10000 / B 0x70000 (0x60000 each), "sd" A 0x30000 / B 0x8E000 (0x5E000 each, to the pairing
  page). nRF52833: "833_uf2" A 0x10000 / B 0x30000 (0x20000 each), "833_sd" (S140 7.3.0, the stub
  at 0x27000) A 0x32000 / B 0x48000 (0x16000 each, to 0x5E000, below the pairing page 0x5F000). "valve" (the Index and
  NekoVR radios, Valve's bootloader; index-radio.md) stub at 0x26000, A 0x40000 / B 0x88000 (0x48000 each, to 0xD0000). Header: magic "OHBK", sequence, size, CRC32, origin (CRC of the stub payload the chain started from).
* The stub boots the valid bank with the highest sequence. With no valid bank, or when the newest bank's
  origin isn't its payload (a bootloader just installed a new one), it installs its payload into bank A
  first (sequence + 1). So a bootloader flash always takes effect (rescue, downgrade).
* The payload is bank A's image packed (`src/lz_unpack.h`, `tools/lzpack.py`; about 89 %; deflate,
  `src/inflate.h`, `lzpack.py --deflate`, about 78 %, on the "std" and "833_uf2" boards). Where it sits: in bank
  B's place on "sd" / "833_sd"; past bank B (0xD0000 / 0x50000, below the pairing page) on UF2 boards of "std" /
  "833_uf2", which no update writes; beside the stub on Nordic DFU boards (their bootloader writes one image from
  the app start) and the Valve radios. `boards.py` picks it (`stub_<board>`, `pack_<board>`); signed builds need
  the room (the signature and link-key code, ~6 KB packed). `doorman/test/stub_emu.py` runs every board's install
  image in Unicorn, `doorman/test/inflate_test.py` fuzzes inflate against zlib. The stub unpacks it straight into bank A and writes the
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
* Build outputs: `doorman_dongle_<board>.hex/.uf2` (stub + payload, for bootloaders) and
  `doorman_dongle_<board>_a.bin / _b.bin` (bank images), packed into the board's zip.
  cmd 0x01 byte 59: the running bank (1 A, 2 B).
* Verified 2026-11-21: Pro Micro (sd) converted through UF2, two bank updates both ways, a bootloader
  flash of a different build won over the banks and a second one brought the first back; Kuroshin bank
  updates both ways; an update interrupted after the erase and half the writes left the old bank running.

## Doorman Dongle (board 100, `doormandongle`) and antenna diversity

* The board (`doorman/boards/doormandongle.json`, hardware in the doormandongle repo, `docs/FIRMWARE.md`): nRF52840 on
  USB (VDDH), Adafruit UF2 bootloader without SoftDevice (board id `nRF52840-Doorman-v0.1`), so the `std` layout
  and pairing page 0xEC000. REGOUT0 3.3 V (board field `"regout0": "3v3"`, set once like the PCA10059's 3.0 V). RGB
  LED, common anode: R P1.03, G P0.06, B P1.06 (`rgb_scale` 30/100/100: its red is much brighter). Button P1.04 to
  GND, internal pull-up: a short press wakes the light, 3-10 s opens pairing for 30 s (cyan while held, red past
  10 s = nothing), cmd 0x02 byte 42 = 2 | pressed. Antenna switch PE4259, control P1.02: high (and hi-Z, a 100 k
  pull-up) = antenna A (J2), low = B (J3). P1.02-P1.06 are low-frequency pins: standard drive, slow toggling only.
  SYNC test pad P1.00 (defined, unused). It stays in this fork for now.
* Everything is behind board-header switches (`BOARD_HAS_ANTSW`, `BOARD_HAS_BUTTON`, `BOARD_RGB_SCALE_*`,
  `BOARD_REGOUT0_3V3`): every other board builds byte for byte as before.
* Antenna diversity: the decisions are in `src/antsel.h` (pure C, no registers or globals; `doorman/test/antsel_test.c`
  runs it on the host in `make -C doorman/test check`), the switch in `link.c` (`ant_set`). One `antsel_slot_t` per
  partner: each device slot, each repeater (a main's NEEDs that want an SREP), the main (a repeater's cycles).
  - Poll on the preferred antenna. After a miss the next poll goes to the other one (alternating while misses go on);
    a retry that answered stays there `hold_n` (4) polls, since a fade lasts several polls. In a burst-fade model
    (antsel_test 9) this loses 3.7 % against 8.2 % on one antenna (5.6 % without the hold).
  - The preference moves only when the other antenna is clearly better: `loss_pct` (25) points less loss over ~64
    polls each, or `hyst_db` (4) dB stronger smoothed RSSI (1/16 filter, `min_samples` 4) without being much lossier.
  - Every `explore_n` (20) answered polls one goes to the other antenna; `fail_max` (3) misses there in a row back it
    off to every `backoff_n` (200) polls (nothing connected to B) until it answers again; meanwhile a miss run tries
    it every 4th poll.
  - The pin changes only with the radio disabled: in `poll_one` before `txrx` or before timing mode 3 arms the
    compare (the 40 us ramp-up covers the switch's ~1.5 us), and the answer is received on the POLL's antenna. The
    re-poll of cmd 0x2F is a retry, so it goes out on the other antenna (counted on 0x71 page 0xFF). JOIN beacons and
    the join-channel listens (dongles in step, an idle main looking for a busy one) take A and B in turn, each on
    its own toggle (`antsel_turn`): one shared toggle put every beacon of a leader (1 beacon + 3 listens a sync
    period) on one antenna, and a rank-1 follower's listens on one and its beacons on the other. A repeater
    changes antenna only where it restarts its receiver (`sv_rx_start`: after the NEED / SREP or where it coasts into
    the next cycle), treats each such listen as an exchange with its main (answered when a POLL or NEED of the main
    came), and while searching alternates every 50 ms.
  - Costs: +2.0 KB code, +8 B data, +0.67 KB RAM (`doorman_dongle_doormandongle_a.elf`: text 46918, data 204,
    bss 95848). Mode and tuning are RAM only: auto after every start.
* Commands (boards with a switch; on others status 1 as unknown commands, the cases are compiled out):
  - 0x70 `[set][flags][mode][hyst_db][explore_n][backoff_n][fail_max][loss_pct][min_samples][hold_n]`: bit k of
    set writes field k (byte 4 + k), flags bit 0 restores the defaults first; `0 0` only reads. mode 0 auto, 1 A only,
    2 B only (the A/B test of the doormandongle repo's `docs/ANTENNAS.md` §6). Status 2 (nothing changed) for mode > 2,
    hyst_db > 40, loss_pct 0 or > 100, min_samples 0. Reply `[1][the 8 fields][antenna now 0 A / 1 B][DML_SLOTS]
    [the 8 defaults]`.
  - 0x71 `[page][1: clear its counters after this read]`: page 0-9 a device slot, 0x80 + id a repeater, 0xFE the
    main (on a repeater): `[page][pref][last][miss run][other's miss run][polls on pref since the other]` then u32
    polls A @6, answers A @10, polls B @14, answers B @18; u16 -dBm x16 A @22, B @24 (0: none); RSSI samples A @26,
    B @27; age (polls since it answered, 255 long ago) A @28, B @29; u16 loss (4096 = all) A @30, B @32; u16
    preference changes @34; u32 retries on the other antenna @36, answered @40; polls still held @44; why the last
    pick @45 (0 preferred, 1 retry, 2 explore, 3 forced, 4 held). Page 0xFF: `[0xFF][mode][antenna now][role]`, u32
    JOIN beacons on A @4, on B @8, answered on A @12, on B @16, re-polls on the other antenna @20, answered @24, the
    last scan's antenna @28; clearing it clears every page.
  - 0x22 `[first][antenna]`: the RSSI scan on 0 the default (A, or a forced mode's), 1 A, 2 B. Older hosts send
    nothing there (0).
  - `dongle.py ant [auto|a|b] [hyst=N explore=N backoff=N fails=N loss=N samples=N hold=N] [defaults]`,
    `dongle.py antstats [SECS] [clear]`, `dongle.py scan [a|b]`.
* For the ANTENNAS.md §6 test: `antstats 0 clear`, then per mode (`ant a`, `ant b`, `ant auto`) a fixed time and an
  `antstats` read: per device, polls/answers and RSSI on each antenna.
