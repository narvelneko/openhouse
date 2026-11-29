#!/usr/bin/env python3
"""The install image for a UF2 board (src/banks.h, ai/doorman/dongle-fw.md): what its bootloader writes.

usage: mkinstall.py hex STUB.hex A.hex A.bin B.hex BOARD.h OUT.hex
       mkinstall.py check FILE.uf2 STUB.hex A.hex A.bin B.hex BOARD.h FAMILY
(A.hex, B.hex: the bank images' addresses; A.bin: bank A's image as a bank update writes it;
BOARD.h: build/board_<v>.h, for its pairing page; FAMILY: the UF2 family, which names the chip)

hex:   the stub at the app start, a staged header at bank A (its 256 bytes padded with 0xFF, so the rest
       of the header page stays erased as after a bank update), bank A's image right after it, in that
       order. The header is {magic, seq: erased; size, crc, origin = crc; BANK_STAGED}; the stub completes
       it (src/stub.c). The image is A.bin itself, so an install and a bank update of that file put the
       same CRC in the header.
check: the UF2 as the Adafruit bootloader takes it: each block 256 bytes at a 256-aligned address, the
       board's family, blocks numbered 0..n-1 of n and at most the bootloader's block count, addresses
       ascending (the header page is written before any image page: a cut copy never leaves a complete
       header over part of an image); nothing below the stub, in bank B or from the pairing page up,
       nothing past the app area's end of bootloader 0.6.0 and older; and exactly the blocks of the stub,
       the staged header and the image, with those bytes.
Bank addresses come from the images' own link addresses (image = bank + 0x1000), so no table here.
"""
import struct
import sys
import zlib

BANK_IMAGE_OFS = 0x1000
BANK_STAGED = 0x5453484F    # "OHST"
ERASED = 0xFFFFFFFF
# by UF2 family: flash size (the bootloader takes up to size / 256 + 100 blocks) and where the app area
# ends in Adafruit bootloader 0.6.0 and older (0.6.1 moved it up)
CHIPS = {0xADA52840: (0x100000, 0xAD000), 0x621E937A: (0x80000, 0x6D000)}
UF2_MAGIC = (0x0A324655, 0x9E5D5157, 0x0AB16F30)


def read_hex(path):
    """Intel HEX -> (start, bytes): one contiguous range, as objcopy writes for these images."""
    data, upper, start = {}, 0, None
    for line in open(path):
        line = line.strip()
        if not line.startswith(':'):
            continue
        rec = bytes.fromhex(line[1:])
        n, addr, tp = rec[0], (rec[1] << 8) | rec[2], rec[3]
        if sum(rec) & 0xFF:
            sys.exit(f'{path}: bad checksum')
        if tp == 0:
            for i in range(n):
                data[upper + addr + i] = rec[4 + i]
        elif tp == 4:
            upper = ((rec[4] << 8) | rec[5]) << 16
        elif tp == 2:
            upper = ((rec[4] << 8) | rec[5]) << 4
        elif tp == 1:
            break
    if not data:
        sys.exit(f'{path}: empty')
    start, end = min(data), max(data) + 1
    if len(data) != end - start:
        sys.exit(f'{path}: not one contiguous range')
    return start, bytes(data[a] for a in range(start, end))


def pair_page_of(board_h):
    for line in open(board_h):
        p = line.split()
        if len(p) == 3 and p[:2] == ['#define', 'BOARD_PAIR_PAGE']:
            return int(p[2].rstrip('u'), 0)
    sys.exit(f'{board_h}: no BOARD_PAIR_PAGE')


def pad4(b):
    return b + bytes(-len(b) % 4)


def staged_header(image):
    crc = zlib.crc32(image)
    return struct.pack('<6I', ERASED, ERASED, len(image), crc, crc, BANK_STAGED).ljust(256, b'\xff')


def layout(stub_hex, a_hex, a_bin, b_hex, pair_page, app_end):
    stub_at, stub = read_hex(stub_hex)
    a_img, _ = read_hex(a_hex)
    b_img, _ = read_hex(b_hex)
    bank_a, bank_b = a_img - BANK_IMAGE_OFS, b_img - BANK_IMAGE_OFS
    image = open(a_bin, 'rb').read()
    if not image or len(image) % 4:
        sys.exit(f'{a_bin}: not whole words')
    lim = min(bank_b, app_end)
    if stub_at + len(stub) > bank_a:
        sys.exit(f'stub 0x{stub_at:x}+{len(stub)} runs into bank A at 0x{bank_a:x}')
    if a_img + len(image) > lim:
        sys.exit(f'bank A image {len(image)} B ends past 0x{lim:x}')
    if not bank_a < bank_b < pair_page:
        sys.exit(f'banks 0x{bank_a:x} / 0x{bank_b:x} and pairing page 0x{pair_page:x} out of order')
    return stub_at, stub, bank_a, bank_b, image


def ranges(stub_at, stub, bank_a, image):
    return [(stub_at, stub), (bank_a, staged_header(image)), (bank_a + BANK_IMAGE_OFS, image)]


def write_hex(path, parts):
    out, upper = [], None

    def rec(tp, addr, data):
        r = bytes([len(data), addr >> 8 & 0xFF, addr & 0xFF, tp]) + data
        out.append(':' + (r + bytes([-sum(r) & 0xFF])).hex().upper())
    for at, data in parts:
        for i in range(0, len(data), 16):
            a = at + i
            if a >> 16 != upper:
                upper = a >> 16
                rec(4, 0, struct.pack('>H', upper))
            rec(0, a & 0xFFFF, data[i:i + 16])
    rec(1, 0, b'')
    open(path, 'w').write('\n'.join(out) + '\n')


def cmd_hex(stub_hex, a_hex, a_bin, b_hex, board_h, out):
    stub_at, stub, bank_a, bank_b, image = layout(stub_hex, a_hex, a_bin, b_hex, pair_page_of(board_h), 1 << 32)
    write_hex(out, ranges(stub_at, stub, bank_a, image))
    room = bank_b - bank_a - BANK_IMAGE_OFS
    print(f'{out}: stub {len(stub)} B at 0x{stub_at:x}, bank A image {len(image)} B of {room} '
          f'({room - len(image)} free)')


def cmd_check(uf2, stub_hex, a_hex, a_bin, b_hex, board_h, family):
    pair_page, family = pair_page_of(board_h), int(family, 0)
    if family not in CHIPS:
        sys.exit(f'unknown UF2 family 0x{family:x}')
    flash_size, app_end = CHIPS[family]
    stub_at, stub, bank_a, bank_b, image = layout(stub_hex, a_hex, a_bin, b_hex, pair_page, app_end)
    want = {}                                  # the blocks the install should consist of, 0xFF-filled
    for at, data in ranges(stub_at, stub, bank_a, image):
        for i, x in enumerate(data):
            want.setdefault((at + i) & ~0xFF, bytearray(b'\xff' * 256))[(at + i) & 0xFF] = x
    buf = open(uf2, 'rb').read()
    if not buf or len(buf) % 512:
        sys.exit(f'{uf2}: not whole 512-byte blocks')
    n = len(buf) // 512
    if n > flash_size // 256 + 100:
        sys.exit(f'{uf2}: {n} blocks, more than the bootloader takes')
    prev = -1
    for i in range(n):
        blk = buf[i * 512:(i + 1) * 512]
        m0, m1, flags, addr, size, no, total, fam = struct.unpack('<8I', blk[:32])
        err = None
        if (m0, m1) != UF2_MAGIC[:2] or struct.unpack('<I', blk[508:])[0] != UF2_MAGIC[2]:
            err = 'bad magic'
        elif flags & 1 or not flags & 0x2000 or fam != family:
            err = f'flags 0x{flags:x} family 0x{fam:x}'
        elif size != 256 or addr & 0xFF:
            err = f'{size} B at 0x{addr:x}'
        elif no != i or total != n:
            err = f'numbered {no} of {total}'
        elif addr <= prev:
            err = f'0x{addr:x} not above the block before'
        elif addr < stub_at or addr + 256 > app_end or addr + 256 > pair_page \
                or (addr + 256 > bank_b and addr < bank_b + (bank_b - bank_a)):
            err = f'0x{addr:x} outside the stub and bank A'
        elif addr not in want:
            err = f'0x{addr:x} is not part of the install'
        elif blk[32:288] != want[addr]:
            err = f'0x{addr:x} holds other bytes than the install'
        if err:
            sys.exit(f'{uf2}: block {i}: {err}')
        prev = addr
    if n != len(want):
        sys.exit(f'{uf2}: {n} blocks, the install has {len(want)}')
    hdr = struct.unpack_from('<6I', want[bank_a])
    if hdr[:2] != (ERASED, ERASED) or hdr[2] != len(image) or hdr[3] != zlib.crc32(image) or hdr[4] != hdr[3] \
            or hdr[5] != BANK_STAGED:
        sys.exit(f'{uf2}: bank A header is not staged for this image: {hdr}')
    print(f'{uf2}: {n} blocks ok (stub, staged header, {hdr[2]} B image, CRC 0x{hdr[3]:08x})')


if __name__ == '__main__':
    if len(sys.argv) == 8 and sys.argv[1] == 'hex':
        cmd_hex(*sys.argv[2:])
    elif len(sys.argv) == 9 and sys.argv[1] == 'check':
        cmd_check(*sys.argv[2:])
    else:
        sys.exit(__doc__)
