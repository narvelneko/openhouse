#!/usr/bin/env python3
"""Host tool for the doorman dongle (nRF52840, doorman/dongle-fw).

  dongle.py info | stats | echo TEXT | reset | crash-clear
  dongle.py bootinfo                 read INFO_UF2.TXT from a mounted UF2 drive (no flashing)
  dongle.py flash sd|nosd|FILE.uf2   app -> UF2 bootloader -> copy -> wait for the app to return
  dongle.py scan [a|b]               RSSI per 1 MHz channel 2400..2500 MHz (pauses the link); a / b: on that
                                     antenna (boards with an antenna switch; default A, or the forced one)
  dongle.py ant [auto|a|b] [NAME=N ...] [defaults]   antenna diversity (boards with a switch, RAM only):
                                     mode, and hyst explore backoff fails loss samples hold (cmd 0x70);
                                     no arguments: what is in effect. "antenna" and --NAME N work too
  dongle.py antstats [SECS|watch] [clear]   per device: polls, loss, RSSI on each antenna, preferred one
                                     (cmd 0x71; also "ant stats ...")
  dongle.py stats | link on|off | listen [SECS]   tracker link counters / frame rates
  dongle.py signal [SECS [SLOT]]     signal strength both ways + where polls get lost
  dongle.py slots | pair [SECS [SLOT [any]]] | forget SLOT|all | channels | slotstats SLOT
  dongle.py home [MASK]              hop channels of its own (0x00FF / 0xFF00 for two side by side;
                                     0xFFFF = all 16; at least 4 channels (5 before fw 0x003A, 8 before 0x0030); RAM only, a replug clears it)
  dongle.py sync [SECS] | on|off      in step with other dongles (fw 0x0035+): leading/following, error, slot
  dongle.py crash-test 1             deliberate HardFault (tests the crash record)
  dongle.py bank-update [DIR]        update over USB: write the bank it isn't running from
                                     DIR/doorman_dongle_<board>_a.bin / _b.bin, restart into it
  dongle.py repeater status [SECS]   a main: its repeaters, per slot loss, main alone, relayed; a repeater
                                     (on USB): sync and what it hears (cmds 0x3C-0x3F, protocol.md)
  dongle.py repeater set MAIN [ID]   make this dongle a repeater of the dongle MAIN (both plugged in)
  dongle.py repeater clear           back to a normal dongle (its main, if plugged in, stops asking it)
  dongle.py repeater use on|off [ID] on a main: ask repeater ID (default 0) or not
  DONGLE=Kuroshin dongle.py ...      with several dongles: the one whose name or serial has this
Only touches 6767:0727 devices and UF2 drives with INFO_UF2.TXT; never Valve dongles (28de:*).
"""
import glob, os, pathlib, shutil, struct, subprocess, sys, time
import hid

VID, PID = 0x6767, 0x0727
HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, "..", "dongle-fw", "build")

def dongles(prefix="Doorman "):
    for d in hid.enumerate(VID, PID):
        if (d.get("product_string") or "").startswith(prefix) and d.get("interface_number", 0) <= 0: yield d

def open_dev(want=None, prefix="Doorman "):
    want = os.environ.get("DONGLE", "") if want is None else want   # with several: part of a name or serial
    for d in sorted(dongles(prefix), key=lambda d: not d["product_string"].startswith("Doorman Dongle")):   # real dongles before the Index radio
        if want in d["product_string"] or want in (d.get("serial_number") or ""): return hid.Device(path=d["path"])
    if prefix == "Doorman Dongle":   # a radio build (Index, NekoVR) only updates through Valve's bootloader
        for d in dongles():
            name, serial = d["product_string"], d.get("serial_number") or ""
            if want in name or want in serial:
                sys.exit(f"{name} {serial} is a radio: dongle.py doesn't do this on radios (updates: openhouse-installer)")
    sys.exit(f"dongle app not found (6767:0727 '{prefix}…'{' ' + want if want else ''})")

_seq = 0
def cmd(h, c, args=b"", timeout=1000):
    global _seq
    _seq = 0x80 | ((_seq + 1) & 0x7F)   # 128..255: the driver uses 1..127 and sees our replies
    h.write(bytes([0, c, _seq]) + bytes(args) + bytes(64 - 2 - len(args)))
    t = time.time()
    while time.time() - t < timeout / 1000:
        r = h.read(64, 100)
        if r and r[0] == c and r[1] == _seq:
            return r[2], bytes(r[3:])
    raise TimeoutError(f"no reply to 0x{c:02x}")

def find_uf2_drives():
    out = []
    for f in glob.glob("/run/media/*/*/INFO_UF2.TXT") + glob.glob("/media/*/*/INFO_UF2.TXT"):
        out.append(os.path.dirname(f))
    return out

def try_mount():
    # udisks automount may be off: mount any small FAT disk whose label looks like a UF2 bootloader
    try:
        lsblk = subprocess.run(["lsblk", "-rno", "NAME,LABEL,FSTYPE,MOUNTPOINT"], capture_output=True, text=True).stdout
    except FileNotFoundError:
        return
    for line in lsblk.splitlines():
        p = line.split(" ")
        if len(p) >= 3 and p[2] == "vfat" and (len(p) < 4 or not p[3]) and p[1]:
            lab = p[1].replace("\\x20", " ")
            if any(k in lab.upper() for k in ("NICENANO", "UF2", "PROMICRO", "NRF52")):
                subprocess.run(["udisksctl", "mount", "-b", "/dev/" + p[0]], capture_output=True)

def wait_drive(timeout=15):
    t = time.time()
    while time.time() - t < timeout:
        d = find_uf2_drives()
        if d: return d[0]
        try_mount(); time.sleep(0.5)
    return None

def info(want=None):
    h = open_dev(want); st, d = cmd(h, 0x01)
    magic, ver, variant, wdt, base, rr, up, id0, id1 = struct.unpack_from("<4sHBBIIIII", d)
    print(f"magic {magic} fw {ver:#06x} variant {'sd' if variant else 'nosd'} wdt {wdt} app@{base:#x}")
    print(f"resetreas {rr:#x} uptime {up/1000:.1f}s deviceid {id1:08x}{id0:08x} quick-crashes {d[52]} softdevice-in-flash {d[53]}"
          f" board {d[57]}{'  SAFE MODE (radio off after a hang)' if d[58] else ''}")
    cnt, typ, pc, lr, cfsr, hfsr = struct.unpack_from("<6I", d, 28)
    if cnt:
        names = {1: "HardFault", 2: "MemManage", 3: "BusFault", 4: "UsageFault", 5: "WDT", 6: "hang"}
        print(f"last crash: {names.get(typ, typ)} pc={pc:#x} lr={lr:#x} cfsr={cfsr:#x} hfsr={hfsr:#x} (total {cnt})")

def flash(arg):
    path = arg if arg.endswith(".uf2") else os.path.join(BUILD, f"doorman_dongle_{arg}.uf2")
    if not os.path.exists(path): sys.exit(f"{path} missing: run make in doorman/dongle-fw")
    drive = (find_uf2_drives() or [None])[0]
    serial = None   # the dongle we rebooted: with several plugged in, the one to wait for (unknown if a drive was already up)
    if not drive:
        h = open_dev(prefix="Doorman Dongle"); serial = h.serial or None; cmd(h, 0x10); h.close()
        print("dongle -> UF2 bootloader ...")
        drive = wait_drive()
        if not drive: sys.exit("UF2 drive did not appear (double-tap reset puts it there by hand)")
    print(open(os.path.join(drive, "INFO_UF2.TXT")).read().strip())
    print(f"copy {os.path.basename(path)} -> {drive}")
    try:
        shutil.copyfile(path, os.path.join(drive, "NEW.UF2")); os.sync()
    except OSError:
        pass   # the drive disappears when the bootloader restarts into the app
    t = time.time()
    while time.time() - t < 15:
        if any((d.get("product_string") or "").startswith("Doorman Dongle") and serial in (None, d.get("serial_number"))
               for d in hid.enumerate(VID, PID)):
            time.sleep(0.3); info(serial); return
        time.sleep(0.3)
    sys.exit("app did not come back within 15 s (check with bootinfo / dmesg)")

def scan(ant=""):
    h = open_dev(); rows = []
    a = {"": 0, "a": 1, "b": 2}.get(ant.lower())             # [first][antenna]: 0 the default (older firmware ignores it)
    if a is None: sys.exit("scan [a|b]")
    for first in (0, 60):
        st, d = cmd(h, 0x22, bytes([first, a]), 3000); rows += list(d[:60])
    for ch in range(101):
        v = rows[ch]
        if v == 0xFF: continue
        print(f"{2400+ch} MHz  -{v:3d} dBm  " + "#" * max(0, 100 - v))

NAMES = {0x70: "p imu", 0x71: "q light", 0x51: "Q ctrl", 0x56: "V status", 0x50: "P reply", 0x52: "connected", 0x53: "disc"}

def listen(secs, slot=0):
    """Decode the tracker frame stream ([0x80][slot][n][bytes] reports -> [len][frame]...), print rates."""
    h = open_dev(); buf = bytearray(); counts = {}; nbytes = 0
    t0 = tick = time.time()
    while not secs or time.time() - t0 < secs:
        r = h.read(64, 100)
        if r and r[0] == 0x80 and r[1] == slot:
            buf = bytearray(r[3:3 + r[2]]); nbytes += r[2]        # whole frames per report
            while buf and len(buf) >= 1 + buf[0]:
                n = buf[0]; f = bytes(buf[1:1 + n]); del buf[:1 + n]
                if f: counts[f[0]] = counts.get(f[0], 0) + 1
        if time.time() - tick >= 1:
            dt = time.time() - tick; tick = time.time()
            print("  ".join(f"{NAMES.get(k, hex(k))}: {v/dt:.0f}/s" for k, v in sorted(counts.items())) + f"  | {nbytes/dt/1000:.1f} kB/s", flush=True)
            counts.clear(); nbytes = 0

SLOT_STATS = "polls resp_ok crc_err timeouts dup frames_up bytes_up drops down_frames down_resends rssi_dongle rssi_tracker tracker_missed tracker_crc ms_since_resp".split()

def slot_stats(h, slot):
    return dict(zip(SLOT_STATS, struct.unpack_from("<15I", cmd(h, 0x23, bytes([slot]))[1])))

def signal(secs, slot=0):
    """Per second: signal strength both ways and where polls are lost (one slot)."""
    h = open_dev(); prev = None; t0 = time.time()
    while not secs or time.time() - t0 < secs:
        s = slot_stats(h, slot)
        if prev:
            dp = s["polls"] - prev["polls"] or 1
            lost = (s["timeouts"] + s["crc_err"]) - (prev["timeouts"] + prev["crc_err"])
            tm = s["tracker_missed"] - prev["tracker_missed"]; tc = s["tracker_crc"] - prev["tracker_crc"]
            print(f"slot {slot}: rssi dongle<-tracker -{s['rssi_dongle']} dBm  tracker<-dongle -{s['rssi_tracker']} dBm"
                  f" | polls {dp}/s unanswered {100*lost/dp:.1f}% (crc {s['crc_err']-prev['crc_err']})"
                  f" | tracker missed {tm} (crc {tc}) | dup/out-of-order {s['dup']-prev['dup']}", flush=True)
        prev = s
        time.sleep(1)

def slots():
    h = open_dev()
    _, i = cmd(h, 0x01)
    n = i[60] if 1 <= i[60] <= 16 else 8                   # slots it has (0 from firmware before 0x002A: 8)
    for first in range(0, n, 6):                           # 6 slots per reply
        st, d = cmd(h, 0x25, bytes([first]))
        for k in range(first, min(first + 6, n)):
            e = d[(k - first) * 10:(k - first) * 10 + 10]
            if e[0]: print(f"slot {k}: tracker {e[2:10][::-1].hex()}  {'ACTIVE' if e[1] else 'absent'}")
    print("pairing open" if d[60] else "pairing closed")

def channels():
    st, d = cmd(open_dev(), 0x27)
    m = d[0] | d[1] << 8
    for k in range(16):
        print(f"  {2400+d[2+k]} MHz  {'on ' if m >> k & 1 else 'OFF'}  loss {d[18+k]:3d}%")
    print("join requests heard", struct.unpack_from("<I", d, 34)[0], " network base", hex(struct.unpack_from("<I", d, 38)[0]))

def board_name(board_id, softdevice):
    """The board a dongle runs (cmd 0x01 byte 57, byte 6), from doorman/boards/*.json."""
    import json
    found = None
    for p in sorted(pathlib.Path(__file__).resolve().parent.parent.joinpath("boards").glob("*.json")):
        b = json.loads(p.read_text())
        if b.get("kind") == "check" or b["id"] != board_id:
            continue
        if bool(b.get("softdevice")) == softdevice:
            return p.stem
        found = found or p.stem
    if not found:
        sys.exit(f"board id {board_id} isn't in doorman/boards")
    return found


def bank_update(folder):
    """Self-update of a two-bank board (dongle-fw/src/banks.h): no bootloader, no reset pin."""
    import zlib
    h = open_dev(prefix="Doorman Dongle")
    st, d = cmd(h, 0x01)
    if d[59] not in (1, 2): sys.exit("older firmware without banks: update it through its bootloader (flash)")
    running = "a" if d[59] == 1 else "b"
    target = "b" if running == "a" else "a"
    board = board_name(d[57], bool(d[6]))
    img = open(os.path.join(folder, f"doorman_dongle_{board}_{target}.bin"), "rb").read()
    img += b"\xff" * (-len(img) % 4)
    print(f"{board}: fw {d[4] | d[5] << 8:#06x} in bank {running.upper()}; writing {len(img)} bytes to bank {target.upper()}")
    st, r = cmd(h, 0x40, struct.pack("<II", len(img), zlib.crc32(img)), timeout=15000)   # erases first
    if st: sys.exit(f"begin failed ({st})")
    for off in range(0, len(img), 56):
        chunk = img[off:off + 56]
        st, _ = cmd(h, 0x41, struct.pack("<IB", off, len(chunk)) + chunk)
        if st: sys.exit(f"write failed at {off} ({st})")
    st, r = cmd(h, 0x42)
    if st: sys.exit(f"commit failed ({st}): the CRC didn't match")
    print(f"committed (sequence {struct.unpack_from('<I', r)[0]}), restarting")
    serial = h.serial or None   # come back to this dongle, not another one plugged in
    h.close()
    for _ in range(50):
        time.sleep(0.2)
        try:
            h = open_dev(want=serial, prefix="Doorman Dongle"); st, d = cmd(h, 0x01)
            print(f"back: fw {d[4] | d[5] << 8:#06x} in bank {'A' if d[59] == 1 else 'B'}"); return
        except (SystemExit, TimeoutError, OSError, hid.HIDException):
            pass
    sys.exit("the dongle didn't come back")

u32 = lambda b, o: struct.unpack_from("<I", b, o)[0]

def role(h):
    st, r = cmd(h, 0x3F, b"\xff")
    if st == 1: sys.exit("this dongle's firmware has no repeaters: update it")
    return dict(role=r[0], id=r[1], main=u32(r, 2), net=u32(r, 6), mask=r[10])

def main_of(base, skip):
    """The other plugged-in dongle whose network base is base, or None."""
    for d in dongles():
        if d.get("serial_number") == skip: continue
        h = hid.Device(path=d["path"])
        st, r = cmd(h, 0x3F, b"\xff")
        if st == 0 and u32(r, 6) == base: return h
        h.close()
    return None

def set_mask(h, mask, save):   # save: also write to flash now (0x005B+: in 1 ms slices; before, it stopped the radio ~85 ms)
    st, _ = cmd(h, 0x3C, bytes([mask, 1 if save else 0]))
    if st: sys.exit(f"the main refused repeater mask {mask:#x} ({st})")

def repeater(a):
    h = open_dev(); me = role(h); c = a[0] if a else "status"
    if c == "set":
        if len(a) < 2: sys.exit("repeater set MAIN [ID]")
        m = open_dev(a[1])
        if m.serial == h.serial: sys.exit("MAIN must be another dongle")
        mr = role(m)
        if mr["role"]: sys.exit("MAIN is a repeater itself")
        rid = int(a[2]) if len(a) > 2 else next((k for k in range(2) if not mr["mask"] >> k & 1), -1)
        if rid not in (0, 1): sys.exit("the main already uses two repeaters (give ID 0 or 1)")
        st, _ = cmd(h, 0x3F, bytes([1, rid]) + struct.pack("<I", mr["net"]))
        if st: sys.exit(f"the dongle refused the role ({st})")
        set_mask(m, mr["mask"] | 1 << rid, True)
        print(f"repeater {rid} of network {mr['net']:#010x}. Unplug it, power it from a USB charger across the room."
              "\nLED on with a short gap each second: following the main; fast blinking: searching.")
    elif c == "clear":
        if me["role"] == 0: sys.exit("not a repeater")
        cmd(h, 0x3F, bytes(6))
        m = main_of(me["main"], h.serial)
        if m: set_mask(m, role(m)["mask"] & ~(1 << me["id"]), True); print("a normal dongle again; its main no longer uses it")
        else: print(f"a normal dongle again; its main isn't plugged in: run 'repeater use off {me['id']}' on it later")
    elif c == "use":
        if len(a) < 2 or a[1] not in ("on", "off") or me["role"]: sys.exit("repeater use on|off [ID], on a main")
        rid = int(a[2]) if len(a) > 2 else 0
        set_mask(h, me["mask"] & ~(1 << rid) | (1 << rid if a[1] == "on" else 0), False)
    elif c == "auto":
        if me["role"] == 0 and me["mask"]: sys.exit("this dongle uses repeaters itself")
        st, _ = cmd(h, 0x3F, bytes([1, 0]) + struct.pack("<I", 0))
        if st: sys.exit(f"the dongle refused ({st}): firmware 0x0032+")
        print("repeater, picks a main itself")
    elif c == "mains":
        if not me["role"]: sys.exit("mains: on a repeater")
        st, d = cmd(h, 0x3D, b"\2")
        if st: sys.exit("firmware too old (0x0032+)")
        print("network     -dBm  loss  repeaters")
        for k in range(8):
            e = d[1 + 7 * k: 8 + 7 * k]
            if not u32(e, 0): continue
            loss = "?" if e[5] == 0xFF else f"{e[5]}%"
            reps = "?" if e[6] == 0xFF else f"{bin(e[6] & 3).count('1')}{' relaying' if e[6] & 0x80 else ''}"
            print(f"{u32(e, 0):#010x}  {e[4]:4}  {loss:>4}  {reps}")
    elif c == "status":
        secs = float(a[1]) if len(a) > 1 else 2
        if me["role"]:
            read = lambda: (cmd(h, 0x3D, b"\0")[1], cmd(h, 0x3D, b"\1")[1])
            (a0, b0), _, (a1, b1) = read(), time.sleep(secs), read()
            r = lambda x, y, o: (u32(y, o) - u32(x, o)) / secs
            print(f"repeater {me['id']} of network {me['main']:#010x}: " + (f"following the main on {2400 + a1[3]} MHz, main at -{a1[16]} dBm"
                  if a1[1] else "searching for the main") + f"; per s: cycles {r(a0, a1, 4):.0f}, NEEDs {r(a0, a1, 8):.0f}, answers {r(a0, a1, 12):.0f}")
            for i in range(10):
                if r(b0, b1, 1 + 4 * i) >= 0.5: print(f"  slot {i}: heard {r(b0, b1, 1 + 4 * i):.0f}/s at -{b1[41 + i]} dBm")
            return
        read = lambda: [cmd(h, 0x3E, p)[1] for p in (b"\0", b"\1\0", b"\1\4")] + [cmd(h, 0x23, bytes([i]))[1] for i in range(10)]
        x, _, y = read(), time.sleep(secs), read()
        d = lambda p, o: (u32(y[p], o) - u32(x[p], o)) / secs
        print(f"main, network {me['net']:#010x}, repeaters in use {me['mask']:#x}, time reserved for them per cycle {y[0][34] | y[0][35] << 8} us"
              + ((", relaying now" if y[0][36] == 1 else f", not relaying, repeater useless: tried again in {y[0][37]} s" if y[0][37]
                 else ", not relaying (no loss)") if me['mask'] else ""))
        st2, z = cmd(h, 0x3E, b"\2\0")
        if not st2:
            boards = {0: "Pro Micro", 1: "Holyiot", 2: "PCA10059", 3: "Kuroshin"}
            leds = {0: "looking for a main", 1: "standby", 2: "relaying", 3: "weak signal"}
            for k in range(2):
                e = z[1 + 20 * k: 21 + 20 * k]   # base, id x8, board, fw x2, -dBm of main, led, -dBm at main, 0.1 s since
                if not u32(e, 0): continue
                print(f"  repeater {k}, wireless: {boards.get(e[12], '?')} {u32(e, 4):08X} fw {e[13] | e[14] << 8:#06x}, {leds.get(e[16], '?')}, "
                      f"hears the main at -{e[15]} dBm, heard at -{e[17]} dBm, last asked {(e[18] | e[19] << 8) / 10:.1f} s ago")
        for k in range(2):
            o = 1 + 16 * k; ms = u32(y[0], o + 12)
            if me["mask"] >> k & 1:
                print(f"  repeater {k}: asked {d(0, o):.0f}/s, answered {d(0, o + 4):.0f}/s, taken {d(0, o + 8):.0f}/s, "
                      + ("never answered" if ms == 0xFFFFFFFF else f"last answer {ms / 1000:.1f} s ago"))
        print("  slot  polls/s   loss  main alone  relayed/s  taken/s  -dBm at repeater")
        for i in range(10):
            polls, ok = d(3 + i, 0), d(3 + i, 4)
            if polls < 0.5: continue
            pg, e = (1, 1 + 9 * i) if i < 6 else (2, 1 + 9 * (i - 4))   # 0x3E page 1: slots 0-5, 4-9
            loss = 100 * (1 - min(ok, polls) / polls)
            print(f"  {i:4d}  {polls:7.0f}  {loss:4.1f}%  {min(100, loss + 100 * d(pg, e) / polls):9.1f}%  {d(pg, e):9.0f}  {d(pg, e + 4):7.0f}  {y[pg][e + 8]}")
    else: sys.exit("repeater status [SECS] | set MAIN [ID] | clear | use on|off [ID]")

def sync(secs):
    h = open_dev()
    t = time.time()
    while True:
        st, d = cmd(h, 0x44)
        if st: sys.exit("this dongle firmware can't run in step (0x0035+)")
        mode, rank, cnt, slot8, n = d[0], d[1], d[2], d[3], d[4]
        err, = struct.unpack_from("<h", d, 5)
        hits, lost, root = struct.unpack_from("<3I", d, 7)
        print(f"{['alone', 'leading', 'following'][mode] if mode < 3 else mode} rank {rank} cycle {cnt}/8 "
              f"slot {slot8 * 8} us x {n} | error {err:+d} us, corrections {hits}, lost leader {lost}x, "
              f"leader {root:08x}, beacon lag {d[19]} us, dongles heard {d[20]}"
              + (" | windows %d heard %d behind %d room %d us" % (*struct.unpack_from("<3I", d, 21), d[33] * 8) if len(d) > 33 else ""))
        if time.time() - t >= secs: break
        time.sleep(1)

# Antenna diversity (boards with an antenna switch, the Doorman Dongle; link.c over antsel.h): cmd 0x70 mode and
# tuning (RAM only: defaults again at every start), cmd 0x71 counters per partner. A board without a switch (and
# firmware from before them) answers both with status 1.
ANT_FIELDS = "mode hyst explore backoff fails loss samples hold".split()       # 0x70's fields, in request order
ANT_MODES = ("auto", "a", "b")
ANT_WHY = "pref retry explore forced held".split()                             # antsel.h ANTSEL_WHY_*
NO_ANTSW = "this dongle has no antenna switch (or its firmware predates cmds 0x70 / 0x71)"

def ant_args(a):
    """ant's words -> 0x70's [set][flags][8 values]: auto|a|b, NAME=N (or --NAME N), defaults (every field back
    to its default first, then whatever else is given)."""
    setm = flags = 0; v = [0] * 8; a = list(a)
    while a:
        x = a.pop(0)
        if x.lower() in ANT_MODES: k, n = 0, ANT_MODES.index(x.lower())
        elif x.lstrip("-") == "defaults": flags |= 1; continue
        else:
            name, eq, n = x.lstrip("-").partition("=")
            if name not in ANT_FIELDS[1:]:
                sys.exit(f"ant: what is {x!r}? (auto|a|b, {' '.join(f + '=N' for f in ANT_FIELDS[1:])}, defaults)")
            if not eq and x.startswith("--") and a: n = a.pop(0)               # --hyst 6 as well as hyst=6
            try: n = int(n, 0)
            except ValueError: sys.exit(f"ant: {name} takes a number, not {n!r}")
            if not 0 <= n <= 255: sys.exit(f"ant: {name} {n} doesn't fit a byte (0-255)")
            k = ANT_FIELDS.index(name)
        setm |= 1 << k; v[k] = n
    return setm, flags, v

def ant_mode(m):
    return ["auto", "A only", "B only"][m] if m < 3 else str(m)

def ant(a):
    """Read (no arguments) or change the mode and tuning, then print what is in effect."""
    setm, flags, v = ant_args(a)
    st, d = cmd(open_dev(), 0x70, bytes([setm, flags] + v))
    if st == 1: sys.exit(NO_ANTSW)
    if st: sys.exit(f"refused, nothing changed: hyst 0-40, loss 1-100, samples 1 or more (status {st})")
    cur, dflt = d[1:9], d[11:19]
    unit = {"hyst": " dB", "loss": "%"}
    print(f"antenna switch: mode {ant_mode(cur[0])}, on {'AB'[d[9] & 1]} now ({d[10]} slots){', changed' if setm or flags else ''}")
    print("  " + "  ".join(f"{k} {cur[i]}{unit.get(k, '')}" + ("" if cur[i] == dflt[i] else f" (default {dflt[i]})")
                           for i, k in enumerate(ANT_FIELDS) if i))

ANT_HDR = (f"  {'':11} pref last why    | {'A polls':>8} {'lost':>6} {'recent':>6} {'dBm':>6} {'age':>3}"
           f" | {'B polls':>8} {'lost':>6} {'recent':>6} {'dBm':>6} {'age':>3} | switches retries held")

def ant_row(name, d):
    """One 0x71 partner page as a table row (ANT_HDR): per antenna its polls, the share of them unanswered, the
    firmware's recent loss (about the last 64 polls on it), smoothed RSSI and polls since it last answered."""
    pa, aa, pb, ab = struct.unpack_from("<4I", d, 6); ra, rb = struct.unpack_from("<2H", d, 22)
    la, lb, sw = struct.unpack_from("<3H", d, 30); rt, rok = struct.unpack_from("<2I", d, 36)
    def one(polls, answers, r16, loss, age):
        if not polls: return f"{'-':>8} {'':6} {'':6} {'':6} {'':3}"
        return (f"{polls:8d} {100 * (polls - answers) / polls:5.1f}% {100 * loss / 4096:5.1f}%"
                f" {f'{-r16 / 16:.1f}' if r16 else '-':>6} {'old' if age == 255 else age:>3}")   # 0: no RSSI yet
    why = ANT_WHY[d[45]] if d[45] < len(ANT_WHY) else str(d[45])
    return (f"  {name:11} {'AB'[d[1] & 1]:>4} {'AB'[d[2] & 1]:>4} {why:7}| {one(pa, aa, ra, la, d[28])}"
            f" | {one(pb, ab, rb, lb, d[29])} | {sw:8d} {f'{rok}/{rt}':>7} {d[44]:4d}")

def antstats(secs, clear):
    """The dongle's antenna counters, then a row per partner that has been polled; every second for SECS
    (watch: until ^C). clear: zero them all after the first read."""
    h = open_dev(); t = time.time()
    st, p = cmd(h, 0x70, b"\0\0")                  # a read: how many slots
    if st == 1: sys.exit(NO_ANTSW)
    pages = [(f"slot {k}", k) for k in range(p[10])] + [(f"repeater {k}", 0x80 + k) for k in range(2)] + [("main", 0xFE)]
    while True:
        st, g = cmd(h, 0x71, b"\xff")
        if st == 1: sys.exit(NO_ANTSW)
        ba, bb, ja, jb, rp, rpok = struct.unpack_from("<6I", g, 4)
        print(f"mode {ant_mode(g[1])}, antenna {'AB'[g[2] & 1]} now, {'repeater' if g[3] else 'main'} | JOIN beacons"
              f" A {ba} (answered {ja}) B {bb} ({jb}) | re-polls on the other antenna {rpok}/{rp}"
              f" | last scan on {'AB'[g[28] & 1]}")
        rows = []
        for name, pg in pages:
            st, d = cmd(h, 0x71, bytes([pg]))                # status 2: no such repeater id on this firmware
            if st == 0 and (struct.unpack_from("<I", d, 6)[0] or struct.unpack_from("<I", d, 14)[0]): rows.append(ant_row(name, d))
        print("\n".join([ANT_HDR] + rows) if rows else "  nothing polled yet", flush=True)
        if clear: cmd(h, 0x71, bytes([0xFF, 1])); clear = False
        if time.time() - t >= secs: break
        time.sleep(1)

def main():
    a = sys.argv[1:] or ["info"]
    c = a[0]
    if c == "info": info()
    elif c == "stats":
        h = open_dev(); st, d = cmd(h, 0x02)
        print(dict(zip("usb_rx usb_tx uptime_ms".split(), struct.unpack_from("<3I", d))))
        print(dict(zip("asserts last_assert_line bus_resets suspends dma_defers max_task_gap_ms ms_since_command".split(),   # 0 before 0x0056
                       struct.unpack_from("<4HIHI", d, 24))))
        if len(d) > 48 and d[48] & 2: print("button", "pressed" if d[48] & 1 else "up")   # a board with one (byte 48)
        for k in range(6):
            s = slot_stats(h, k)
            if s["polls"]: print(f"slot {k}:", s)
    elif c == "sync" and len(a) > 1 and a[1] in ("on", "off"):
        cmd(open_dev(), 0x44, bytes([1, 1 if a[1] == "off" else 0])); print("sync", a[1])
    elif c == "sync": sync(float(a[1]) if len(a) > 1 else 0)
    elif c == "signal": signal(float(a[1]) if len(a) > 1 else 0, int(a[2]) if len(a) > 2 else 0)
    elif c == "slots": slots()
    elif c == "pair":
        secs = int(a[1]) if len(a) > 1 else 30
        slot = int(a[2]) if len(a) > 2 else -1
        anyd = len(a) > 3 and a[3] == "any"
        if anyd and slot < 0: sys.exit("pair SECS SLOT any: 'any' needs a slot")
        cmd(open_dev(), 0x24, bytes([secs, slot + 1 if slot >= 0 else 0, 1 if anyd else 0]))
        print("pairing open" + (f" for slot {slot}" if slot >= 0 else "") + (", any unknown device" if anyd else ""))
    elif c == "forget": cmd(open_dev(), 0x26, bytes([0xFF if len(a) < 2 or a[1] == "all" else int(a[1])])); slots()
    elif c == "channels": channels()
    elif c == "latency":                          # low latency 0 off / 1 on (fw 0x0051+), no arg: read
        st, d = cmd(open_dev(), 0x4A, bytes([int(a[1]) if len(a) > 1 else 0xFF]))
        if st: sys.exit("refused (0 or 1; firmware 0x0051+)")
        print(f"low latency {'on' if d[0] else 'off'}  radios:", " ".join("-" if v == 0xFF else str(v) for v in d[1:11]))
    elif c == "home":
        h = open_dev(); want = int(a[1], 0) if len(a) > 1 else 0
        st, d = cmd(h, 0x36, struct.pack("<H", want))
        if st: sys.exit("refused: a home needs at least 4 channels (5 before firmware 0x003A, 8 before 0x0030)" if st == 2 else "this dongle firmware has no home channels (cmd 0x36)")
        if want:                                  # taken at the next cycle start: the reply still has the old mask
            time.sleep(0.05); st, d = cmd(h, 0x36, struct.pack("<H", 0))
        home, mask = struct.unpack_from("<2H", d)
        print(f"home 0x{home:04X}, mask in use 0x{mask:04X}, keeps {d[4]} on (down to {d[5]} for a clearly bad one)")
    elif c == "codec":
        h = open_dev(); slot = int(a[1]) if len(a) > 1 else 0
        a0, b0, _ = struct.unpack_from("<3I", cmd(h, 0x28, bytes([slot]))[1]); time.sleep(3)
        a1, b1, bad = struct.unpack_from("<3I", cmd(h, 0x28, bytes([slot]))[1])
        print(f"slot {slot}: air {(a1-a0)/3/1000:.1f} kB/s for {(b1-b0)/3/1000:.1f} kB/s of frames ({100*(a1-a0)/max(1,b1-b0):.0f}%), bad frames {bad}")
    elif c == "slotstats": print(slot_stats(open_dev(), int(a[1]) if len(a) > 1 else 0))
    elif c == "link": print("link", cmd(open_dev(), 0x20, bytes([{"on": 1, "off": 0}.get(a[1] if len(a) > 1 else "", 0xFF)]))[1][0])
    elif c == "listen": listen(float(a[1]) if len(a) > 1 else 0, int(a[2]) if len(a) > 2 else 0)
    elif c == "echo": print(cmd(open_dev(), 0x03, " ".join(a[1:]).encode()[:61])[1].rstrip(b"\0"))
    elif c == "reset": cmd(open_dev(), 0x12)
    elif c == "crash-clear": cmd(open_dev(), 0x14)
    elif c == "crash-test": cmd(open_dev(prefix="Doorman Dongle"), 0x13, bytes([int(a[1])]))
    elif c == "dfu": cmd(open_dev(prefix="Doorman Dongle"), 0x10); print("drive:", wait_drive())
    elif c == "bootinfo":
        d = wait_drive(3)
        print(open(os.path.join(d, "INFO_UF2.TXT")).read() if d else "no UF2 drive mounted")
    elif c == "flash": flash(a[1])
    elif c == "scan": scan(a[1] if len(a) > 1 else "")
    elif c in ("ant", "antenna") and a[1:2] != ["stats"]: ant(a[1:])
    elif c in ("antstats", "ant", "antenna"):                # antstats, or ant / antenna stats
        w = [x.lstrip("-") for x in a[1 + (c != "antstats"):]]
        n = [x for x in w if x not in ("clear", "watch")]
        antstats(float("inf") if "watch" in w else float(n[0]) if n else 0, "clear" in w)
    elif c == "bank-update": bank_update(a[1] if len(a) > 1 else BUILD)
    elif c == "repeater": repeater(a[1:])
    else: print(__doc__)

if __name__ == "__main__":
    main()
