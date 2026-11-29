#!/usr/bin/env python3
"""Runs the real boot stubs (src/stub.c) in an emulator against a model of the chip's flash, the Adafruit
UF2 bootloader's writes and the firmware's own bank updates (cmd 0x40-0x42), and checks which bank boots.

usage: uv run --with unicorn tools/stubtest.py [--old DIR] [VARIANT ...]     (make stubtest)
VARIANT: a UF2 board of build/ (default: every one built). --old DIR: a build/ of the previous install
format (stub + payload), to check flashing one format over the other.

Flash model: erased = 0xFF, a write only clears bits, NVMC CONFIG must allow the operation, READY reads 0
once after each write or erase and nothing may be written, erased or configured until it reads 1 again,
and each word may be written at most twice between erases (the nRF52840/833's n_WRITE). A power loss can
come after any write, or tear one (some of its bits not cleared). At a bank's entry the stub must have set
VTOR, MSP and the PC from that bank's vector table.

Bootloader model (Adafruit msc_uf2.c / flash_nrf5x.c): blocks are taken in file order into one cached 4 KB
page, which is written out (erase, write; skipped when flash already holds it) when a block for another
page arrives and after the last block. A copy cut short never writes out its last page. Blocks must lie
in the app area (from the stub, below 0xAD000 on the nRF52840 / 0x6D000 on the nRF52833 as in 0.6.0).
"""
import os
import struct
import subprocess
import sys
import tempfile
import zlib

from unicorn import Uc, UcError, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, \
    UC_HOOK_MEM_WRITE, UC_HOOK_MEM_READ
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_PC

sys.path.insert(0, os.path.dirname(__file__))
import mkinstall  # noqa: E402

FLASH, RAM, NVMC, SCB = 0x100000, 0x20000000, 0x4001E000, 0xE000E000
BANK_MAGIC = 0x4B42484F
PAGE = 0x1000
WEN, EEN = 1, 2
N_WRITE = 2


class Chip:
    def __init__(self):
        self.flash = bytearray(b'\xff' * FLASH)
        self.writes = {}                 # word address -> writes since its erase

    def rd32(self, a):
        return struct.unpack_from('<I', self.flash, a)[0]

    def erase(self, page):
        self.flash[page:page + PAGE] = b'\xff' * PAGE
        for a in range(page, page + PAGE, 4):
            self.writes.pop(a, None)

    def write32(self, a, v):
        n = self.writes.get(a, 0) + 1
        if n > N_WRITE:
            raise AssertionError(f'word 0x{a:x} written {n} times since its erase')
        self.writes[a] = n
        struct.pack_into('<I', self.flash, a, self.rd32(a) & v)

    def write(self, a, data):
        for i in range(0, len(data), 4):
            self.write32(a + i, struct.unpack_from('<I', data.ljust(len(data) + (-len(data) % 4), b'\xff'), i)[0])

    # The Adafruit bootloader taking a UF2 (see the top): `order` the blocks' order (default: as in the
    # file), `upto` how many of them arrive before the copy is cut.
    def uf2(self, data, family, app_start, upto=None, order=None):
        app_end = mkinstall.CHIPS[family][1]
        n = len(data) // 512
        idx = list(range(n)) if order is None else list(order)
        cut = upto is not None and upto < len(idx)
        cur, buf = None, None

        def flush():
            if cur is not None and bytes(buf) != bytes(self.flash[cur:cur + PAGE]):
                self.erase(cur)
                self.write(cur, bytes(buf))
        for i in idx[:upto]:
            m0, m1, flags, addr, size, _, _, fam = struct.unpack_from('<8I', data, i * 512)
            assert (m0, m1) == (0x0A324655, 0x9E5D5157) and fam == family and size == 256 and not addr & 0xFF
            assert app_start <= addr and addr + 256 <= app_end, f'block at 0x{addr:x} outside the app area'
            page = addr & ~(PAGE - 1)
            if page != cur:
                flush()
                cur, buf = page, bytearray(self.flash[page:page + PAGE])
            buf[addr - page:addr - page + 256] = data[i * 512 + 32:i * 512 + 288]
        if not cut:
            flush()

    # Nordic DFU: the image written from the app start, whole pages erased first.
    def dfu(self, at, image):
        for p in range(at, at + len(image) + PAGE - 1, PAGE):
            self.erase(p & ~(PAGE - 1))
        self.write(at, image)

    def header(self, bank):
        return struct.unpack_from('<5I', self.flash, bank)

    # The firmware's self-update from `running` (main.c CMD_BANK_BEGIN / WRITE / COMMIT).
    def bank_update(self, running, other, image):
        image = mkinstall.pad4(image)
        for p in range(other, other + PAGE + len(image), PAGE):     # header page first, then the image
            self.erase(p)
        self.write(other + PAGE, image)
        cur = self.header(running)
        self.write(other, struct.pack('<5I', BANK_MAGIC, (cur[1] + 1) & 0xFFFFFFFF, len(image), zlib.crc32(image), cur[4]))

    # Reset: run whatever sits at the app start until it jumps into a bank, waits for ever or fails.
    # stop_after_writes=k: power is lost right after the k-th flash write; tear=True: that write is torn.
    def boot(self, app_start, banks, bank_size, stop_after_writes=None, tear=False):
        uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        uc.mem_map(0, FLASH)
        uc.mem_write(0, bytes(self.flash))
        uc.mem_map(RAM, 0x40000)
        uc.mem_map(NVMC, PAGE)
        uc.mem_map(SCB, PAGE)
        READY = NVMC + 0x400
        uc.mem_write(READY, struct.pack('<I', 1))
        st = {'config': 0, 'pending': [], 'result': None, 'writes': 0, 'err': None, 'busy': False}

        def fail(msg):
            st['err'] = msg
            uc.emu_stop()

        def flush():
            for a in st['pending']:
                uc.mem_write(a, bytes(self.flash[a:a + 4]))
            st['pending'] = []

        def busy():
            st['busy'] = True
            uc.mem_write(READY, struct.pack('<I', 0))

        def nvmc_w(uc, access, addr, size, value, _):
            if st['busy']:
                return fail(f'NVMC 0x{addr - NVMC:x} written while busy (no wait for READY)')
            if addr == NVMC + 0x504:
                st['config'] = value
            elif addr == NVMC + 0x508:
                if st['config'] != EEN or value & (PAGE - 1):
                    return fail(f'ERASEPAGE 0x{value:x} with CONFIG {st["config"]}')
                self.erase(value)
                uc.mem_write(value, b'\xff' * PAGE)
                busy()

        def nvmc_r(uc, access, addr, size, value, _):
            if addr == READY and st['busy']:      # this read still sees 0; the next one 1
                st['busy'] = False
                return
            flush()
            uc.mem_write(READY, struct.pack('<I', 1))

        def flash_w(uc, access, addr, size, value, _):
            value &= 0xFFFFFFFF
            try:
                if st['busy']:
                    raise AssertionError(f'flash write at 0x{addr:x} while busy (no wait for READY)')
                if st['config'] != WEN or size != 4 or addr & 3:
                    raise AssertionError(f'flash write {size} B at 0x{addr:x} with CONFIG {st["config"]}')
                last = stop_after_writes is not None and st['writes'] + 1 >= stop_after_writes
                if last and tear:     # some of the bits this write clears stay set
                    old = self.rd32(addr)
                    for m in (0x55555555, 0xAAAAAAAA, 0x0F0F0F0F, 0xF0F0F0F0):
                        v = old & (value | m)
                        if v != old & value:
                            value = v
                            break
                self.write32(addr, value)
            except AssertionError as e:
                return fail(str(e))
            st['pending'].append(addr)
            st['writes'] += 1
            busy()
            if last:
                st['result'] = 'power lost'
                uc.emu_stop()

        def entered(uc, addr, size, bank):
            sp, reset = struct.unpack_from('<2I', self.flash, bank + PAGE)
            vtor = struct.unpack('<I', uc.mem_read(SCB + 0xD08, 4))[0]
            if (addr, uc.reg_read(UC_ARM_REG_SP), vtor) != (reset & ~1, sp, bank + PAGE):
                return fail(f'entered 0x{addr:x} with SP 0x{uc.reg_read(UC_ARM_REG_SP):x} VTOR 0x{vtor:x}, '
                            f'the bank\'s vectors say 0x{reset & ~1:x} / 0x{sp:x}')
            st['result'] = bank
            uc.emu_stop()

        def halted(uc, addr, size, _):
            st['result'] = 'halt'
            uc.emu_stop()

        uc.hook_add(UC_HOOK_MEM_WRITE, nvmc_w, begin=NVMC, end=NVMC + PAGE - 1)
        uc.hook_add(UC_HOOK_MEM_READ, nvmc_r, begin=NVMC, end=NVMC + PAGE - 1)
        uc.hook_add(UC_HOOK_MEM_WRITE, flash_w, begin=0, end=FLASH - 1)
        for b in banks:
            uc.hook_add(UC_HOOK_CODE, entered, b, begin=b + PAGE, end=b + bank_size - 1)
        stub_end = min(banks)
        for a in range(app_start, stub_end - 1, 2):          # __WFE() (0xBF20) in the stub's area
            if self.flash[a:a + 2] == b'\x20\xbf':
                uc.hook_add(UC_HOOK_CODE, halted, begin=a, end=a)
        sp, pc = struct.unpack_from('<2I', self.flash, app_start)
        uc.reg_write(UC_ARM_REG_SP, sp)
        try:
            uc.emu_start(pc | 1, 0xFFFFFFFF, count=400_000_000)
        except UcError as e:
            st['err'] = f'{e} at pc 0x{uc.reg_read(UC_ARM_REG_PC):x}'
        flush()
        if st['err']:
            raise AssertionError(st['err'])
        return st['result'] or 'ran out of instructions'


class Board:
    def __init__(self, build, v):
        self.v = v
        p = lambda s: os.path.join(build, f'doorman_dongle_{v}{s}')  # noqa: E731
        self.stub_at, _ = mkinstall.read_hex(p('_stub.hex'))
        a_img, _ = mkinstall.read_hex(p('_a.hex'))
        b_img, _ = mkinstall.read_hex(p('_b.hex'))
        self.A, self.B = a_img - PAGE, b_img - PAGE
        self.size = self.B - self.A
        self.uf2 = open(p('.uf2'), 'rb').read()
        self.family = struct.unpack_from('<I', self.uf2, 28)[0]
        self.a_bin = open(p('_a.bin'), 'rb').read()
        self.b_bin = open(p('_b.bin'), 'rb').read()
        self.paths = p

    def boot(self, chip, **kw):
        try:
            r = chip.boot(self.stub_at, (self.A, self.B), self.size, **kw)
        except AssertionError as e:      # the flash model refused a write or erase: report it as the result
            return f'error: {e}'
        return {self.A: 'A', self.B: 'B'}.get(r, r)


def staged_uf2(board, image):
    """A UF2 of this board's stub with `image` (any size) staged into bank A, via mkinstall and uf2conv."""
    with tempfile.TemporaryDirectory() as d:
        _, stub = mkinstall.read_hex(board.paths('_stub.hex'))
        hx, u = os.path.join(d, 'i.hex'), os.path.join(d, 'i.uf2')
        mkinstall.write_hex(hx, mkinstall.ranges(board.stub_at, stub, board.A, mkinstall.pad4(image)))
        subprocess.run([sys.executable, os.path.join(os.path.dirname(__file__), 'uf2conv.py'), '-f',
                        hex(board.family), '-c', '-o', u, hx], check=True, stdout=subprocess.DEVNULL)
        return open(u, 'rb').read()


def shuffled(n):
    """A fixed shuffle of 0..n-1 (no random module: the same order every run)."""
    return sorted(range(n), key=lambda i: (i * 2654435761) % 4294967291)


def run(board, old):
    fails = []

    def check(name, got, want):
        ok = got == want
        print(f'  {"ok  " if ok else "FAIL"} {name}: {got}' + ('' if ok else f' (want {want})'))
        if not ok:
            fails.append(name)

    def seq(chip, bank):
        return chip.header(board.A if bank == 'A' else board.B)[1]

    def flash(chip, data=None, upto=None, order=None):
        chip.uf2(board.uf2 if data is None else data, board.family, board.stub_at, upto, order)

    def update(chip, frm):
        if frm == 'A':
            chip.bank_update(board.A, board.B, board.b_bin)
        else:
            chip.bank_update(board.B, board.A, board.a_bin)

    c = Chip()
    flash(c)
    check('blank chip, staged install', (board.boot(c), seq(c, 'A')), ('A', 1))
    check('header words written at most twice', max(c.writes[a] for a in range(board.A, board.A + 24, 4)), 2)
    check('boots A again', board.boot(c), 'A')
    update(c, 'A')
    check('bank update A -> B', (board.boot(c), seq(c, 'B')), ('B', 2))
    update(c, 'B')
    check('bank update B -> A', (board.boot(c), seq(c, 'A')), ('A', 3))
    update(c, 'A')
    flash(c)
    check('re-flash while B is newest', (board.boot(c), seq(c, 'A')), ('A', 5))

    # interrupted copies of another image (as a newer build: bytes differ after the vector table), with bank B valid: B
    # keeps running, a retry wins
    other_img = board.a_bin[:1024] + bytes(b ^ 0x5A for b in board.a_bin[1024:]) + bytes(256)   # vectors kept
    other = staged_uf2(board, other_img)
    n = len(other) // 512
    hdr_block = [struct.unpack_from('<I', other, i * 512 + 12)[0] for i in range(n)].index(board.A)
    for upto in (1, hdr_block, hdr_block + 1, hdr_block + 2, n // 2, n - 1):
        c = Chip()
        flash(c)
        board.boot(c)
        update(c, 'A')
        flash(c, other, upto=upto)
        r1 = board.boot(c)
        m1 = c.header(board.A)[0]
        flash(c, other)
        check(f'copy cut after {upto} of {n} blocks, B valid; retry', (r1, board.boot(c)), ('B', 'A'))
        if upto > hdr_block + 1:   # the header page went out (a block for the next page came): it stays staged
            check('  ... bank A left staged', hex(m1), hex(0xFFFFFFFF))

    # interrupted copy with only bank A: nothing to run until the retry
    c = Chip()
    flash(c)
    board.boot(c)
    flash(c, other, upto=n // 2)
    r1 = board.boot(c)
    flash(c, other)
    check('copy cut, only A was valid; retry', (r1, board.boot(c)), ('halt', 'A'))

    # power lost in the stub's header writes (after the sequence; the sequence torn; the magic torn), with and
    # without a valid bank B: the next boot completes it (the header page again, from a copy)
    for k, tear, what in ((1, False, 'after the sequence write'), (1, True, 'tearing the sequence write'),
                          (2, True, 'tearing the magic write')):
        for with_b in (True, False):
            c = Chip()
            flash(c)
            board.boot(c)
            if with_b:
                update(c, 'A')
            flash(c, other)
            r1 = board.boot(c, stop_after_writes=k, tear=tear)
            got = (r1, board.boot(c), seq(c, 'A'), c.header(board.A)[2])
            check(f'power lost {what}, B {"valid" if with_b else "none"}', got,
                  ('power lost', 'A', 3 if with_b else 1, len(other_img)))
            # and once more while the page is written again, then the bootloader as the way in
            c = Chip()
            flash(c)
            board.boot(c)
            if with_b:
                update(c, 'A')
            flash(c, other)
            board.boot(c, stop_after_writes=k, tear=tear)
            r2 = board.boot(c, stop_after_writes=2)
            r3 = board.boot(c)
            flash(c, other)
            check('  ... power lost again while the header is rewritten; re-flash',
                  (r2, r3, board.boot(c)), ('power lost', 'B' if with_b else 'halt', 'A'))
    check('  ... header words written at most twice', max(c.writes.get(a, 0) for a in range(board.A, board.A + 24, 4)), 2)

    # blocks in another order (a host copying out of order): reversed and shuffled, cut and whole
    for name, order in (('reversed', list(range(n))[::-1]), ('shuffled', shuffled(n))):
        for upto in (n // 3, 2 * n // 3, None):
            c = Chip()
            flash(c)
            board.boot(c)
            update(c, 'A')
            flash(c, other, upto=upto, order=order)
            r1 = board.boot(c)
            flash(c, other, order=order)
            check(f'{name} blocks, {"cut at " + str(upto) if upto else "whole"}, B valid; again',
                  (r1, board.boot(c)), ('A' if upto is None else 'B', 'A'))

    # a damaged image never becomes valid
    c = Chip()
    flash(c)
    board.boot(c)
    update(c, 'A')
    bad = bytearray(staged_uf2(board, board.a_bin))
    bad[(len(bad) // 512 - 1) * 512 + 40] ^= 0x01
    flash(c, bytes(bad))
    check('damaged staged image, B valid', board.boot(c), 'B')

    # an image far over the old 40 KB: the bank's own limit
    big = board.a_bin + bytes(range(256)) * ((board.size - PAGE - len(board.a_bin) - 4096) // 256)
    c = Chip()
    flash(c, staged_uf2(board, big))
    check(f'{len(big)} B image staged', (board.boot(c), c.header(board.A)[2]), ('A', len(big)))
    update(c, 'A')
    check('  ... then a bank update', board.boot(c), 'B')

    if old:
        o = open(os.path.join(old, f'doorman_dongle_{board.v}.uf2'), 'rb').read()
        c = Chip()
        flash(c, o)
        r0 = board.boot(c)
        update(c, 'A')
        flash(c)
        check('old install, B updated, then staged install', (r0, board.boot(c), seq(c, 'A')), ('A', 'A', 3))
        update(c, 'A')
        flash(c, o)
        check('staged install, B updated, then an old install', board.boot(c), 'A')
        c = Chip()
        flash(c, o)
        flash(c)
        check('staged over old, nothing run in between', board.boot(c), 'A')
    return fails


def run_dfu(build, v):
    """The Nordic DFU boards keep stub + payload: a quick regression of that path."""
    fails = []
    p = lambda s: os.path.join(build, f'doorman_dongle_{v}{s}')  # noqa: E731
    at, image = mkinstall.read_hex(p('.hex'))
    A = mkinstall.read_hex(p('_a.hex'))[0] - PAGE
    B = mkinstall.read_hex(p('_b.hex'))[0] - PAGE
    a_bin, b_bin = open(p('_a.bin'), 'rb').read(), open(p('_b.bin'), 'rb').read()
    c = Chip()
    c.dfu(at, image)
    got = [c.boot(at, (A, B), B - A)]
    c.bank_update(A, B, b_bin)
    got.append(c.boot(at, (A, B), B - A))
    c.bank_update(B, A, a_bin)
    got.append(c.boot(at, (A, B), B - A))
    want = [A, B, A]
    print(f'  {"ok  " if got == want else "FAIL"} DFU install, updates A -> B -> A')
    return [] if got == want else [v]


def main():
    args = sys.argv[1:]
    old = None
    if args[:1] == ['--old']:
        old, args = args[1], args[2:]
    build = os.path.join(os.path.dirname(__file__), '..', 'build')
    mk = open(os.path.join(build, 'boards.mk')).read()
    bl = {line.split()[0][len('bootloader_'):]: line.split()[2] for line in mk.splitlines()
          if line.startswith('bootloader_')}
    banked = [line.split('=', 1)[1].split() for line in mk.splitlines() if line.startswith('BANKED')][0]
    uf2 = args or [v for v in banked if bl.get(v) == 'uf2' and os.path.exists(os.path.join(build, f'doorman_dongle_{v}.uf2'))]
    fails = []
    for v in uf2:
        print(v)
        fails += [f'{v}: {f}' for f in run(Board(build, v), old)]
    if not args:
        for v in banked:
            if bl.get(v) != 'uf2' and os.path.exists(os.path.join(build, f'doorman_dongle_{v}.hex')):
                print(v)
                fails += run_dfu(build, v)
    print('ALL OK' if not fails else f'{len(fails)} FAILED: ' + ', '.join(fails))
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
