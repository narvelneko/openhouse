# Adding devices

Every doorman dongle has a corresponding device descriptor file that is in this folder. You can look at examples here on how you can add support for another device!
- Adafruit (UF2) bootloader for nRF52840: [generic840.json](generic840.json)
- Adafruit (UF2) bootloader for nRF52833: [generic833.json](generic833.json)
- Nordic's open DFU bootloader for nRF52840: [generic840_dfu.json](generic840_dfu.json)
- Nordic's open DFU bootloader for nRF52833: [generic833_dfu.json](generic833_dfu.json)

If the device you're porting can also have a SoftDevice (most Adafruit ones do, check `INFO_UF2.TXT` on its drive), you
need a second file for that build too, like [generic840_sd.json](generic840_sd.json).

## Entries

- `id`: the board id the dongle reports. Pick the next free one. A device that can have a SoftDevice should have a second file with the same id
- `display`: the name shown in the installer and the dongle manager
- `product`: the USB product string
- `note`: a note about the device. Usually it is the type of bootloader it uses
- `soc`: `nrf52840` or `nrf52833`
- `bootloader`: `nordic_dfu` for Nordic's Open DFU, `uf2` for UF2 outputs for nRF52840 and `833_uf2` for UF2 outputs for nRF52833
- `softdevice`: `true` if the bootloader keeps a SoftDevice
- `led`: `{"pin": "PIN_NUMBER", "active_low": ACTIVE_LOW}` PIN_NUMBER is the pin number of the LED, denoted as P0.06 for example. And ACTIVE_LOW is to set it as active low. if set to false, it will be active high. Optional `"rgb": ["R", "G", "B"]` adds a 3-pin RGB LED, or `"ws2812_spi": {"mosi": "P1.09", "sck": "P0.02"}` drives a single WS2812B LED over SPIM2. Don't define it if the board doesn't have an LED
- `fem`: only for boards with a front-end amplifier, like the Holyiot. `ctx` and `crx` pins and the adio's `txpower`. Don't define it if your dongle doesn't have it
- `regout0`: `"3v0"` or `"3v3"` if the board runs straight off USB (VDDH): a blank chip gives its GPIOs 1.8 V, so its LED is dim (like the PCA10059). The firmware sets it once, on a chip where nothing set it yet. The older `"regout0_3v0": true` is the same as `"3v0"` (use one or the other)
- `led` `rgb_outputs`: optional `true` with `rgb`: the firmware sets the RGB pins as outputs (off) before the PWM takes them. Use it when the bootloader puts every pin back to its reset state before starting the app (Adafruit's UF2 bootloader does), because the PWM only drives a pin configured as an output. Leave it out and the pins stay as the bootloader left them
- `rgb_scale`: optional `[R, G, B]`, each channel's brightness in percent (1-100), to balance an RGB LED whose red is much brighter than its green and blue. Leave it out for full brightness
- `antsw`: only for boards with an antenna switch (two antennas, one control pin): `{"pin": "P1.02", "a_high": true}`. `a_high`: the pin high selects antenna A, which the firmware drives at startup. The link then picks the antenna per device, per exchange (antenna diversity: `dongle-fw/src/antsel.h`, cmds 0x70 / 0x71, `ai/doorman/dongle-fw.md`).
- `button`: only for boards with a user button (not the reset): `{"pin": "P1.04", "active_low": true, "pull": "up"}`. `pull` (`up`, `down` or `none`) is the internal pull resistor to enable; `up` for a switch to GND with no resistor on the board
- `sync_pin`: optional debug pin for a scope, like `"P1.00"`: the firmware may pulse it at timestamps
- `pair_page`: where pairings are kept. It has to be below the bootloader. Copy it from the example
- `dfu_by_pads`: `true` if the bootloader can only be entered from pads on the board (like the Kuroshin)
- `slimevr_board`: optional exact `CONFIG_BOARD` name reported by SlimeVR nRF Receiver's `info` console command (used by `openhouse-installer` for auto-detection)

## Building

In `doorman/dongle-fw`, run `make`. Your board's zip is in `build/zips/`. Then run `python3 doorman/tools/boards.py cpp src/common/doorman_boards.hpp` so the apps are also updated with it!
