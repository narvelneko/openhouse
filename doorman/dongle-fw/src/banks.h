#pragma once
/* Two-bank layout, every board (ai/doorman/dongle-fw.md). A bootloader installs a small boot stub and the
   firmware: a UF2 bootloader writes bank A itself (a staged header, completed by the stub), a Nordic DFU
   bootloader installs the stub with a copy of the firmware as payload, which the stub copies into bank A.
   The firmware runs from one of two banks above the stub and updates itself over USB by writing the
   other bank. The bootloader is only needed for a first install or a rescue (and a Kuroshin's can't even
   be entered from software).

   bank: [header page, 4 KB][image]. The header is written last, after the image's CRC checked out. The
   stub boots the valid bank with the highest sequence number. Each header carries the CRC of the stub
   payload its chain started from (origin): a different payload means the bootloader installed a new
   one, which then wins over the banks. A staged header (UF2 install images) has magic and sequence still
   erased and BANK_STAGED in the word after the header; its origin is the image's CRC.

   Layouts: "std" (MBR only: Nordic DFU boards and the Pro Micro "nosd" build): stub at 0x1000, banks at
   0x10000 / 0x70000. "sd" (Pro Micro with the SoftDevice area kept): stub at 0x26000, banks at 0x30000 /
   0x8E000, ending at the pairing page (0xEC000). "833_uf2" (nRF52833, MBR only): stub at 0x1000, banks at
   0x10000 / 0x30000. "833_sd" (nRF52833 with S140 7.3.0, up to 0x27000): stub at 0x27000, banks at
   0x32000 / 0x48000, ending below the pairing page (0x5F000). */
#include <stdint.h>
#include "dongle.h"

#if defined(NRF52833_XXAA) != (BANK_LAYOUT_833_UF2 || BANK_LAYOUT_833_SD)
#error "Select a supported flash layout for the target SoC"
#endif

#if BOARD_IDX
/* Index HMD radio: no banks, one image at 0x26000 updated through Valve's serial DFU (ai/doorman/index-radio.md). */
#define BANK_A          0x00026000u
#define BANK_B          0x00026000u
#define BANK_SIZE       0x000B9000u
#elif BANK_LAYOUT_833_UF2
/* UF2 without SoftDevice, app at 0x1000. Keep the original receiver storage at 0x6E000. */
#define BANK_A          0x00010000u
#define BANK_B          0x00030000u
#define BANK_SIZE       0x00020000u
#elif BANK_LAYOUT_833_SD
#define BANK_A          0x00032000u
#define BANK_B          0x00048000u
#define BANK_SIZE       0x00016000u
#elif BANK_LAYOUT_SD
#define BANK_A          0x00030000u
#define BANK_B          0x0008E000u
#define BANK_SIZE       0x0005E000u
#else
#define BANK_A          0x00010000u
#define BANK_B          0x00070000u
#define BANK_SIZE       0x00060000u
#endif
/* The pairing page: the board's (doorman/boards): Index 0xDF000 (last before Valve's bootloader at 0xE0000),
   833 0x5F000, Nordic DFU boards 0xDA000 (Nordic's bootloader is at 0xE0000), others 0xEC000. */
#define PAIR_PAGE       BOARD_PAIR_PAGE
#define BANK_IMAGE_OFS  0x1000u            /* header page, then the image */
#define BANK_IMAGE_MAX  (BANK_SIZE - BANK_IMAGE_OFS)
#define BANK_MAGIC      0x4B42484Fu        /* "OHBK" */
#define BANK_STAGED     0x5453484Fu        /* "OHST": word 5 of a staged header (tools/mkinstall.py) */

typedef struct { uint32_t magic, seq, size, crc, origin; } bank_header_t;

static inline uint32_t bank_crc32(const uint8_t *p, uint32_t n)
{
  uint32_t c = 0xFFFFFFFFu;
  while (n--) { c ^= *p++; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
  return ~c;
}

static inline const bank_header_t *bank_header(uint32_t base) { return (const bank_header_t *)base; }

/* The bank's image is complete and matches its header. */
static inline int bank_valid(uint32_t base)
{
  const bank_header_t *h = bank_header(base);
  if (h->magic != BANK_MAGIC || !h->size || h->size > BANK_IMAGE_MAX || (h->size & 3)) return 0;
  return bank_crc32((const uint8_t *)(base + BANK_IMAGE_OFS), h->size) == h->crc;
}
