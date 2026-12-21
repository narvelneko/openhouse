#!/usr/bin/env python3
"""Doorman dongle boards: one file per board in doorman/boards/*.json, and what's made from them.

  boards.py header NAME OUT.h   the firmware's board header (dongle-fw: built with -include)
  boards.py mk OUT.mk           the dongle-fw Makefile's board list
  boards.py cpp OUT.hpp         the apps' board table (src/common/doorman_boards.hpp, kept in the repo)
  boards.py check-cpp FILE      fails when FILE isn't what `cpp` makes now
  boards.py zip NAME BUILD OUT   the board's zip from the dongle-fw build folder (firmwares/dongle/<name>.zip)
  boards.py list                the boards, one per line

A board file (see doorman/boards/ADDING_DEVICES.md), named after the board (<name>.json: its builds are
build/doorman_dongle_<name>*, its zip <name>.zip):
  id          cmd 0x01 byte 57; boards sharing one (the Pro Micro's two builds) tell apart by softdevice
  display     name shown in the apps; note: the line under it
  product     the USB product string, after "Doorman " (the apps find dongles by that prefix)
              Ids 0-4 are openhouse's own dongles (the installer's tiles); the rest are listed under
              Other Dongles, by id.
  soc         nrf52840 | nrf52833
  softdevice  its bootloader keeps a SoftDevice (the app starts at 0x26000, 0x27000 on an nRF52833). The flash
              layout built (banks.h, ld/) follows from it, the SoC and the kind: sd with one, std without, the
              nRF52833's own addresses (833_sd, 833_uf2), the Valve radios' (valve: the Index and NekoVR builds).
  bootloader  uf2 (Adafruit) | nordic_dfu (Nordic's open USB DFU) | valve_serial (Valve's radio DFU)
  led         {"pin": "P0.06", "active_low": true}, or left out: a board whose LED isn't known drives no pin.
              "rgb": ["P0.08", "P1.09", "P0.12"] adds an RGB LED (red, green, blue; same active_low): it shows
              the status and the plain LED stays off
              "rgb_outputs": true: the firmware makes the RGB pins GPIO outputs (off) before the PWM takes them,
              for a bootloader that hands every pin over in its reset state (Adafruit's board_teardown):
              the PWM drives only a pin configured as an output. Left out: the pins as the bootloader left them
  fem         {"ctx": "P0.24", "crx": "P0.22", "txpower": "Neg4dBm"}: a SKY66112-style front-end amplifier
  regout0     "3v0" | "3v3": sets the GPIO supply (UICR REGOUT0) once, for a board running off VDDH whose blank
              chip would give it 1.8 V. The older "regout0_3v0": true still means "3v0" (not both)
  rgb_scale   [r, g, b], percent 1-100 of each RGB channel's brightness: colour balance for an LED whose red is
              far brighter than its green and blue. Left out: 100 each
  antsw       {"pin": "P1.02", "a_high": true}: an antenna switch (PE4259-style SPDT, one control pin) choosing
              between two antennas; a_high: the pin high selects antenna A, the default the firmware starts on
  button      {"pin": "P1.04", "active_low": true, "pull": "up"}: a user button (not a reset); pull: up | down |
              none, the internal pull resistor the firmware enables
  sync_pin    "P1.00": a debug pin the firmware may pulse at timestamps, for a scope
  pair_page   the flash page that keeps pairings
  kind        dongle (default) | index_radio | nekovr_radio | check (built in CI, never shipped)
  dfu_by_pads its bootloader only starts from its pads
  sync        a NekoVR receiver radio on a synced receiver (radio 1 drives the board's sync line; Valve VR Radio)
  tundra      a Tundra Labs SW receiver's radio (kind nekovr_radio: the same build and flashing; its stock firmware is
              Valve VR Radio, as a synced NekoVR receiver's)
"""
import json
import pathlib
import re
import sys
import zipfile

HERE = pathlib.Path(__file__).resolve().parent
BOARDS = HERE.parent / 'boards'
GPREGRET = {'uf2': (0x57, 0x4E), 'nordic_dfu': (0xB1, 0x4E), 'valve_serial': (0xB1, 0xB1)}
UF2_FAMILY = {'nrf52840': '0xADA52840', 'nrf52833': '0x621E937A'}


def load():
    boards = []
    for p in sorted(BOARDS.glob('*.json')):
        b = json.loads(p.read_text())
        if 'name' in b:
            sys.exit(f'boards: {p.name}: no "name": the file name is the board\'s name')
        b = {'name': p.stem, **b}
        b.setdefault('kind', 'dongle')
        b.setdefault('led', None)
        b.setdefault('fem', None)
        if 'layout' in b:
            sys.exit(f'boards: {p.name}: no "layout": it follows from "softdevice"')
        b.setdefault('softdevice', False)
        # the flash layout built (banks.h, ld/): the Valve radios' (Valve's bootloader), the nRF52833's own, sd or std
        if b['kind'] in ('index_radio', 'nekovr_radio'): b['flash'] = 'valve'
        elif b['soc'] == 'nrf52833': b['flash'] = '833_sd' if b['softdevice'] else '833_uf2'
        else: b['flash'] = 'sd' if b['softdevice'] else 'std'

        boards.append(b)
    ids = {}
    for b in boards:
        if b['kind'] == 'check':
            continue
        key = (b['id'], b['softdevice'])
        if key in ids:
            sys.exit(f'boards: {b["name"]} and {ids[key]} share id {b["id"]} (and softdevice)')
        ids[key] = b['name']
    return boards


def pin(b, text, what):
    """ "P0.06" -> (port, pin); P1 goes to P1.15 on an nRF52840, P1.09 on an nRF52833."""
    m = re.fullmatch(r'P([01])\.(\d{1,2})', str(text))
    top = {0: 31, 1: 15 if b['soc'] == 'nrf52840' else 9}
    if not m or int(m.group(2)) > top[int(m.group(1))]:
        sys.exit(f'boards: {b["name"]}.json: {what} {text!r} isn\'t a pin of the {b["soc"]} (like "P0.06")')
    return int(m.group(1)), int(m.group(2))


def fields(b, obj, what, keys):
    """A board file's object entry: a dict with only the keys given (key -> required)."""
    if not isinstance(obj, dict):
        sys.exit(f'boards: {b["name"]}.json: {what} is an object, like {{"pin": "P1.02", ...}}')
    for k in obj:
        if k not in keys:
            sys.exit(f'boards: {b["name"]}.json: {what} has no {k!r} (it takes {", ".join(keys)})')
    for k, required in keys.items():
        if required and k not in obj:
            sys.exit(f'boards: {b["name"]}.json: {what} needs {k!r}')
    return obj


def regout0(b):
    """The GPIO supply the board sets: None (left as it is), "3v0" or "3v3"."""
    v = b.get('regout0')
    if v is not None and b.get('regout0_3v0') is not None:
        sys.exit(f'boards: {b["name"]}.json: "regout0" or the older "regout0_3v0", not both')
    if v is None:
        return '3v0' if b.get('regout0_3v0') else None
    if v not in ('3v0', '3v3'):
        sys.exit(f'boards: {b["name"]}.json: regout0 {v!r} is "3v0" or "3v3"')
    return v


def board(name):
    for b in load():
        if b['name'] == name:
            return b
    sys.exit(f'boards: no board {name!r}')


def header(b):
    uf2, serial = GPREGRET[b['bootloader']]
    led, fem = b['led'], b['fem']
    has_plain_led = led is not None and 'pin' in led
    ws = (led or {}).get('ws2812_spi')
    lines = [
        f'/* Board {b["name"]}: made by doorman/tools/boards.py from doorman/boards/{b["name"]}.json. Don\'t edit. */',
        '#pragma once',
        f'#define BOARD_NAME "{b["name"]}"',
        f'#define BOARD_ID {b["id"]}',
        f'#define DONGLE_PRODUCT "Doorman {b["product"]}"',
        f'#define VARIANT_SD {int(b["softdevice"])}',
        f'#define BANK_LAYOUT_SD {int(b["flash"] == "sd")}',
        f'#define BANK_LAYOUT_833_UF2 {int(b["flash"] == "833_uf2")}',
        f'#define BANK_LAYOUT_833_SD {int(b["flash"] == "833_sd")}',
        f'#define BANK_LAYOUT_VALVE {int(b["flash"] == "valve")}',
        f'#define BOARD_NORDIC_DFU {int(b["bootloader"] != "uf2")}',
        f'#define BOARD_PAIR_PAGE {b["pair_page"]}u',
        f'#define BOARD_NEKO_SYNC {int(bool(b.get("sync")))}',
        f'#define BOARD_NEKO_RADIO {int(b["kind"] == "nekovr_radio")}',
        f'#define GPREGRET_UF2_DFU 0x{uf2:02X}',
        f'#define GPREGRET_SERIAL_DFU 0x{serial:02X}',
        f'#define BOARD_HAS_LED {int(has_plain_led)}',
    ]
    if has_plain_led:
        port, n = pin(b, led['pin'], 'led pin')
        lines += [f'#define BOARD_LED_PORT {port}', f'#define BOARD_LED_PIN {n}',
                  f'#define BOARD_LED_ACTIVE_LOW {int(led["active_low"])}']
    rgb = (led or {}).get('rgb')
    if rgb is not None and len(rgb) != 3:
        sys.exit(f'{b["name"]}: led rgb takes 3 pins (red, green, blue)')
    lines.append(f'#define BOARD_HAS_RGB {int(rgb is not None)}')
    if rgb is not None:   # PWM PSEL takes port * 32 + pin
        for c, p in zip('RGB', rgb):
            port, n = pin(b, p, 'led rgb')
            lines.append(f'#define BOARD_RGB_{c}_PIN {port * 32 + n}')
        outs = led.get('rgb_outputs')
        if outs is not None:   # only when given: a board without it builds exactly as before
            if not isinstance(outs, bool):
                sys.exit(f'boards: {b["name"]}.json: led rgb_outputs is true or false')
            lines.append(f'#define BOARD_RGB_OUTPUTS {int(outs)}')
    lines.append(f'#define BOARD_HAS_WS2812_SPI {int(ws is not None)}')
    if ws is not None:
        mosi, sck = pin(b, ws['mosi'], 'ws2812 mosi'), pin(b, ws['sck'], 'ws2812 sck')
        lines += [f'#define BOARD_WS2812_MOSI_PIN {mosi[0] * 32 + mosi[1]}',
                  f'#define BOARD_WS2812_SCK_PIN {sck[0] * 32 + sck[1]}']
    lines.append(f'#define BOARD_HAS_FEM {int(fem is not None)}')
    if fem is not None:   # GPIOTE takes port * 32 + pin
        ctx, crx = pin(b, fem['ctx'], 'fem ctx'), pin(b, fem['crx'], 'fem crx')
        lines += [f'#define BOARD_FEM_CTX_PIN {ctx[0] * 32 + ctx[1]}', f'#define BOARD_FEM_CRX_PIN {crx[0] * 32 + crx[1]}']
    lines.append(f'#define BOARD_RADIO_TXPOWER RADIO_TXPOWER_TXPOWER_{(fem or {}).get("txpower", "Pos8dBm")}')
    scale = b.get('rgb_scale')
    if scale is not None:   # only when given: a board without it builds exactly as before
        if rgb is None:
            sys.exit(f'boards: {b["name"]}.json: rgb_scale is for an RGB LED (led rgb)')
        if (not isinstance(scale, list) or len(scale) != 3
                or not all(isinstance(v, int) and not isinstance(v, bool) and 1 <= v <= 100 for v in scale)):
            sys.exit(f'boards: {b["name"]}.json: rgb_scale takes 3 percentages 1-100 (red, green, blue)')
        lines += [f'#define BOARD_RGB_SCALE_{c} {v}' for c, v in zip('RGB', scale)]
    vout = regout0(b)
    lines.append(f'#define BOARD_REGOUT0_3V0 {int(vout == "3v0")}')
    lines.append(f'#define BOARD_REGOUT0_3V3 {int(vout == "3v3")}')
    antsw = b.get('antsw')
    lines.append(f'#define BOARD_HAS_ANTSW {int(antsw is not None)}')
    if antsw is not None:
        fields(b, antsw, 'antsw', {'pin': True, 'a_high': True})
        if not isinstance(antsw['a_high'], bool):
            sys.exit(f'boards: {b["name"]}.json: antsw a_high is true or false')
        port, n = pin(b, antsw['pin'], 'antsw pin')
        lines += [f'#define BOARD_ANTSW_PORT {port}', f'#define BOARD_ANTSW_PIN {n}',
                  f'#define BOARD_ANTSW_A_HIGH {int(antsw["a_high"])}']
    button = b.get('button')
    lines.append(f'#define BOARD_HAS_BUTTON {int(button is not None)}')
    if button is not None:
        fields(b, button, 'button', {'pin': True, 'active_low': True, 'pull': False})
        if not isinstance(button['active_low'], bool):
            sys.exit(f'boards: {b["name"]}.json: button active_low is true or false')
        pull = {'up': 'Pullup', 'down': 'Pulldown', 'none': 'Disabled'}.get(button.get('pull', 'none'))
        if pull is None:
            sys.exit(f'boards: {b["name"]}.json: button pull {button["pull"]!r} is "up", "down" or "none"')
        port, n = pin(b, button['pin'], 'button pin')
        lines += [f'#define BOARD_BUTTON_PORT {port}', f'#define BOARD_BUTTON_PIN {n}',
                  f'#define BOARD_BUTTON_ACTIVE_LOW {int(button["active_low"])}',
                  f'#define BOARD_BUTTON_PULL GPIO_PIN_CNF_PULL_{pull}']   # the PIN_CNF PULL field's value
    sync = b.get('sync_pin')                  # (not 'sync': that one marks a synced NekoVR radio)
    lines.append(f'#define BOARD_HAS_SYNC {int(sync is not None)}')
    if sync is not None:
        port, n = pin(b, sync, 'sync_pin')
        lines += [f'#define BOARD_SYNC_PORT {port}', f'#define BOARD_SYNC_PIN {n}']
    return '\n'.join(lines) + '\n'


def mk(boards):
    banked = [b['name'] for b in boards]
    out = ['# made by doorman/tools/boards.py from doorman/boards/*.json. Don\'t edit.',
           'VARIANTS = ' + ' '.join(b['name'] for b in boards if b['kind'] == 'dongle'),
           'CHECKS = ' + ' '.join(b['name'] for b in boards if b['kind'] == 'check'),
           'BANKED = ' + ' '.join(banked),
           'VALVE_RADIOS = ' + ' '.join(b['name'] for b in boards if b['flash'] == 'valve')]
    for b in boards:
        # The install image's stub: UF2 boards keep its payload in free flash past bank B (stub_*_far.ld); a Nordic DFU
        # bootloader writes one image from the app start, so there it stays beside the stub. Both deflated
        # (src/inflate.h): the payload is most of the room either way.
        far = b['flash'] in ('std', '833_uf2') and b['bootloader'] == 'uf2'
        df = b['flash'] in ('std', '833_uf2')
        out += [f'stub_{b["name"]} = {b["flash"]}{"_far" if far else ""}', f'pack_{b["name"]} = {"df" if df else "lz"}']
        out += [f'soc_{b["name"]} = {b["soc"]}', f'layout_{b["name"]} = {b["flash"]}',
                f'bootloader_{b["name"]} = {b["bootloader"]}', f'family_{b["name"]} = {UF2_FAMILY[b["soc"]]}']
    return '\n'.join(out) + '\n'


def cstr(s):
    return 'nullptr' if s is None else json.dumps(s)


def cpp(boards):
    rows = []
    for b in sorted((b for b in boards if b['kind'] != 'check'), key=lambda b: (b['id'], b['softdevice'], b['name'])):
        rows.append('  {%s, %d, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s},' % (
            cstr(b['name']), b['id'], 'true' if b['softdevice'] else 'false', cstr(b['display']), cstr(b.get('note', '')),
            cstr(b['soc']), cstr(b['bootloader']),
            'true' if b['kind'] == 'index_radio' else 'false', 'true' if b['kind'] == 'nekovr_radio' else 'false',
            'true' if b.get('sync') else 'false',
            'true' if b.get('tundra') else 'false',
            'true' if b.get('dfu_by_pads') else 'false',
            cstr(b.get('slimevr_board', ''))))
    return f'''// Doorman dongle boards, made by doorman/tools/boards.py from doorman/boards/*.json. Don't edit:
// change the board files and run `python3 doorman/tools/boards.py cpp src/common/doorman_boards.hpp`.
#pragma once
#include <algorithm>
#include <cctype>
#include <cstring>
#include <string>

namespace lh::doorman_boards {{

struct Board {{
  const char* name;        // build name: firmwares/dongle/<name>.zip
  int id;                  // cmd 0x01 byte 57
  bool softdevice;         // its bootloader keeps a SoftDevice (cmd 0x01 byte 6)
  const char* display;
  const char* note;
  const char* soc;         // "nrf52840" or "nrf52833"
  const char* bootloader;  // "uf2", "nordic_dfu" or "valve_serial"
  bool indexRadio;
  bool nekoRadio;            // a NekoVR receiver's radio build (same flash as the Index, its own product string)
  bool nekoSync;             // ... for a synced receiver (its stock firmware: the Valve VR Radio sync build)
  bool tundra;               // ... for a Tundra receiver (its stock firmware: Valve VR Radio)
  bool dfuByPads;
  const char* slimevrBoard;  // optional CONFIG_BOARD name from SlimeVR nRF Receiver `info`
}};

// Ids up to this are openhouse's own dongles (the installer's tiles); the others are listed under Other Dongles.
inline constexpr int kLastOwnId = 4;
inline bool Other(const Board& b) {{ return b.id > kLastOwnId; }}

inline constexpr Board kBoards[] = {{
{chr(10).join(rows)}
}};

// The board a dongle runs: by its id, and for boards sharing one, whether its bootloader keeps a SoftDevice.
inline const Board* Find(int id, bool softdevice) {{
  const Board* any = nullptr;
  for (const auto& b : kBoards)
    if (b.id == id) {{
      if (b.softdevice == softdevice) return &b;
      if (!any) any = &b;
    }}
  return any;
}}

// Strict lookup: returns nullptr when the exact (id, softdevice) variant is not packaged.
inline const Board* FindExact(int id, bool softdevice) {{
  for (const auto& b : kBoards)
    if (b.id == id && b.softdevice == softdevice) return &b;
  return nullptr;
}}

inline const Board* Named(const std::string& name) {{
  for (const auto& b : kBoards)
    if (name == b.name) return &b;
  return nullptr;
}}

// Exact identifier match against SlimeVR `info` Board (or Target's board token before '/').
// Never substring-matches so unknown board revisions (e.g. foxdongle_uf2_rev2) are rejected.
inline const Board* BySlimeVrBoard(const std::string& board, const std::string& target) {{
  auto normalize = [](std::string s) {{
    size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    size_t z = s.size();
    while (z > a && std::isspace(static_cast<unsigned char>(s[z - 1]))) --z;
    s = s.substr(a, z - a);
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {{ return char(std::tolower(c)); }});
    return s;
  }};
  const std::string b = normalize(board);
  std::string t = normalize(target);
  const size_t slash = t.find('/');
  if (slash != std::string::npos) t = t.substr(0, slash);
  if (b.empty() && t.empty()) return nullptr;
  for (const auto& entry : kBoards) {{
    if (!entry.slimevrBoard || !entry.slimevrBoard[0]) continue;
    const std::string id = normalize(entry.slimevrBoard);
    const std::string idSoc = id + "_" + normalize(entry.soc);
    if ((!b.empty() && (b == id || b == idSoc)) || (!t.empty() && (t == id || t == idSoc))) return &entry;
  }}
  return nullptr;
}}

inline std::string SlimeVrUnsupportedReason(const std::string& board, const std::string& target) {{
  auto lower = [](std::string s) {{
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {{ return char(std::tolower(c)); }});
    return s;
  }};
  const std::string b = lower(board), t = lower(target);
  if (b == "butterfly_p3" || b == "kounolab_dongle_uf2" || t.find("/nrf52820") != std::string::npos || t == "nrf52820")
    return "nRF52820 (32 KB RAM) cannot run Doorman firmware (requires >= 128 KB RAM)";
  if (b == "butterfly_p1_uf2" || b == "butterfly_p1" || t.find("nrf21540") != std::string::npos)
    return "nRF21540 4-pin FEM is not yet supported";
  if (b == "xiao_ble" || b == "xiao_ble_nrf52840" || t.rfind("xiao_ble/", 0) == 0)
    return "Seeed XIAO BLE (0x27000 SoftDevice layout) is not yet supported";
  return {{}};
}}

// Its zip in a package (firmwares/dongle/<name>.zip) and the files in it.
inline std::string ZipName(const Board& b) {{ return std::string(b.name) + ".zip"; }}
inline const char* InstallEntry(const Board& b) {{
  return std::strcmp(b.bootloader, "uf2") == 0 ? "install.uf2" : std::strcmp(b.bootloader, "valve_serial") == 0 ? "image.bin" : "install.hex";
}}
// The bank image to send for a self-update: the bank that isn't running (runningBank: 1 A, 2 B).
inline const char* BankEntry(int runningBank) {{ return runningBank == 1 ? "bank-b.bin" : "bank-a.bin"; }}

}}  // namespace lh::doorman_boards
'''


def firmware_version():
    text = (HERE.parent / 'common' / 'doorman_versions.h').read_text()
    return int(re.search(r'#define\s+DONGLE_FW_VERSION\s+(0x[0-9A-Fa-f]+)', text).group(1), 16)


def install_entry(b):
    return {'uf2': 'install.uf2', 'valve_serial': 'image.bin'}.get(b['bootloader'], 'install.hex')


def make_zip(b, build, out):
    """One board's firmware: board.json (the board file, the firmware version and what's inside), the
    install image its bootloader takes, and for a two-bank board the images a self-update writes."""
    build = pathlib.Path(build)
    stem = f'doorman_dongle_{b["name"]}'
    files = {}
    # the Valve radios' bootloader takes a raw image from the app start: the stub with its payload
    install = {'uf2': f'{stem}.uf2', 'valve_serial': f'{stem}.bin'}.get(b['bootloader'], f'{stem}.hex')
    files[install_entry(b)] = build / install
    files['bank-a.bin'] = build / f'{stem}_a.bin'
    files['bank-b.bin'] = build / f'{stem}_b.bin'
    meta = dict(b, firmware=f'0x{firmware_version():04X}', files=sorted(files))
    entries = [('board.json', (json.dumps(meta, indent=2) + '\n').encode())]
    entries += [(name, path.read_bytes()) for name, path in sorted(files.items())]
    tmp = pathlib.Path(str(out) + '.tmp')
    with zipfile.ZipFile(tmp, 'w', zipfile.ZIP_DEFLATED, compresslevel=9) as z:
        for name, data in entries:
            info = zipfile.ZipInfo(name, date_time=(2020, 1, 1, 0, 0, 0))   # fixed: the same build, the same zip
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o644 << 16
            z.writestr(info, data)
    tmp.replace(out)


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else ''
    if cmd == 'header':
        out = header(board(sys.argv[2]))
        p = pathlib.Path(sys.argv[3])
        if not p.exists() or p.read_text() != out:
            p.write_text(out)
    elif cmd == 'mk':
        p = pathlib.Path(sys.argv[2])
        out = mk(load())
        if not p.exists() or p.read_text() != out:
            p.write_text(out)
    elif cmd == 'cpp':
        pathlib.Path(sys.argv[2]).write_text(cpp(load()))
    elif cmd == 'check-cpp':
        if pathlib.Path(sys.argv[2]).read_text() != cpp(load()):
            sys.exit(f'boards: {sys.argv[2]} is out of date: python3 doorman/tools/boards.py cpp {sys.argv[2]}')
    elif cmd == 'zip':
        make_zip(board(sys.argv[2]), sys.argv[3], sys.argv[4])
    elif cmd == 'list':
        for b in load():
            print(b['name'], b['id'], b['kind'], b['bootloader'], b['soc'], 'softdevice' if b['softdevice'] else '-', b['flash'])
    else:
        sys.exit(__doc__)


if __name__ == '__main__':
    main()
