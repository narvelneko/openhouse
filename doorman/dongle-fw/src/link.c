/* openhouse link v1, dongle side (see common/doorman_link.h): slots, joining/pairing, hopping, go-back-N.
 * A main dongle runs everything from the main loop. A repeater dongle receives in the RADIO interrupt, so it
 * doesn't miss packets while the main loop serves USB.
 *
 * Timers and PPI channels:
 *   TIMER3  1 MHz, free running: the link's microsecond clock. CC[0]: us_now(). CC[1]: the compare that
 *           starts a POLL in timing mode 3, or a repeater's SREP. CC[2]: time of the last RADIO ADDRESS.
 *           CC[4]: time of the last RADIO TXREADY.
 *   TIMER2  counts RADIO END events, so a repeater's interrupt can tell that it ran too late for one.
 *   PPI 0   the amplifier's turnaround (Holyiot only, see fem_*).
 *   PPI 1   TIMER3 CC[1] -> RADIO TXEN; its fork switches the amplifier to TX (Holyiot).
 *   PPI 2   RADIO DISABLED -> RADIO RXEN: receive the answer right after a POLL is sent. It's in PPI group 0,
 *           which its fork disables, so it fires once each time it's armed.
 *   PPI 3   RADIO ADDRESS -> TIMER3 CAPTURE[2].  PPI 7: RADIO TXREADY -> TIMER3 CAPTURE[4].
 *   PPI 6   RADIO END -> TIMER2 COUNT. */
#include <stddef.h>
#include <string.h>
#include "nrf.h"
#include "doorman_link.h"
#pragma GCC push_options
#pragma GCC optimize("O2")   /* the codec: see decode_step */
#include "doorman_codec.h"
#include "doorman_lh2p.h"
#pragma GCC pop_options
#include "sizing.h"
#include "link.h"
#include "dongle.h"
#include "banks.h"
#include "ohauth.h"                 /* link keys: ai/doorman/link-keys.md */
#if BOARD_HAS_ANTSW
#include "antsel.h"
#endif

extern volatile uint32_t ms_ticks;
/* Code size (the image has to fit the SoftDevice boot stub, ld/stub_sd.ld):
   KEEP_PTR hides how a pointer was computed, so the compiler keeps it in a register. At -Os it otherwise works
   out &sl[i] again (sl + i * sizeof, 8 bytes) at every use.
   GRP_*: variables that share a section are reached through one address (a section anchor). With -fdata-sections
   every other variable is a section of its own and costs each function that uses it 4 bytes for its address.
   The big buffers stay out: with them in a group, the offsets no longer fit the short instructions. */
#define KEEP_PTR(p) __asm__("" : "+r"(p))
#define GRP_M __attribute__((section(".bss.link_m")))    /* repeaters, main side; timing mode 3 */
#define GRP_R __attribute__((section(".bss.link_r")))    /* repeater side */
#define GRP_D __attribute__((section(".data.link")))     /* either, with an initial value */
static uint32_t us_now(void) { NRF_TIMER3->TASKS_CAPTURE[0] = 1; return NRF_TIMER3->CC[0]; }
/* us_now() out of line: half the bytes a use, ~0.1 us slower. For where that is fine. */
static __attribute__((noinline)) uint32_t us_time(void) { return us_now(); }

/* ---------------- paired trackers (persisted in the last app flash page) ---------------- */
#define PAIR_MAGIC  0x3150484Fu        /* "OHP1": DML_SLOTS slots */
#define PAIR_MAGIC8 0x5250484Fu        /* "OHPR": the 8-slot page of fw 0x0029 and earlier, moved over at boot */
/* Names (cmd 0x34/0x35), the user's own for each paired device, kept here so they go wherever the
   dongle goes. A page from older firmware ends after id[] (erased: names_magic is 0xFFFFFFFF), and
   reads as no names. UTF-8, NUL-padded; at most DML_NAME_MAX bytes (what one command carries). */
#define NAME_MAGIC  0x4D4E484Fu        /* "OHNM" */
#define DML_NAME_MAX 43                /* the pairing list's PNAME_LEN - 1 (59 before 0x003B) */
/* Radio versions (cmd 0x38): each paired device's radio firmware as it last said ('X' answers seen on
   their way to the host), so a host can tell a device needs an update while it's off. An older page
   ends before them (erased: radios_magic 0xFFFFFFFF) and reads as none known. */
#define RADIO_MAGIC 0x5652484Fu        /* "OHRV" */
static int pairs_dirty;                /* a radio version changed: saved from link_poll, not mid-frame */
#define ROLE_MAGIC  0x4C52484Fu        /* "OHRL" */
/* The repeater settings (cmd 0x3F) follow the radio versions. Older firmware ignores them, so a repeater that
   is downgraded keeps its pairings and names and works as a normal dongle. Anything stored after them must
   come after this block, with a magic of its own. */
typedef struct {
  uint32_t rmagic;                     /* ROLE_MAGIC: the fields below are set (else: a main, no repeaters) */
  uint8_t role;                        /* 0: main (a normal dongle), 1: repeater */
  uint8_t sat_id;                      /* repeater: its id, 0 or 1 */
  uint8_t sat_mask;                    /* main: the repeater ids it uses, one bit each */
  uint8_t flags;                       /* ROLE_F_*: 0 on firmware before 0x0035 (its "unused" byte) */
  uint32_t main_base;                  /* repeater: the network base of the main it serves */
} role_store_t;
#define ROLE_F_NO_AUTO 0x01u                 /* repeater mode disabled (cmd 0x31): never a repeater on its own */
#define ROLE_F_DEFAULTED 0x02u               /* a NekoVR radio's default (repeater mode off) was applied once */
#define ROLE_F_LAT_SHIFT 2                   /* bits 2-3: low latency on (nonzero; cmd 0x4A, air 'Q'); 0 as ever */
#define ROLE_F_LAT_MASK  0x0Cu
#define ROLE_F_LED_ALWAYS 0x10u              /* keep LED always on (cmd 0x4D): disables 60 s auto-dim */
#define ROLE_F_COMPAT 0x20u                  /* compatibility mode (cmd 0x4E): COMPAT_SLOTS slots, 2 USB interfaces */
typedef struct {
  uint32_t magic, used; uint8_t id[DML_SLOTS][8]; uint32_t names_magic; char name[DML_SLOTS][64];
  uint32_t radios_magic; uint32_t radio[DML_SLOTS];
  role_store_t r;
} pair_store_t;
static pair_store_t pairs;
/* The pairing list (fw 0x003B+): up to PAIR_LIST_MAX devices paired, DML_SLOTS of them bound to a slot each. A
   device keeps its slot: it comes back to it whenever it's on. One paired here without a slot (a spare) takes a
   free slot, or the slot of the device that has been off the longest, once it answers. `pairs` above stays the
   slot view everything else reads (the host's commands, the polling): view_slot keeps it in step with the list.
   Its name, radio version and id follow the device, not the slot. One flash page: 64 x 60 bytes. Firmware older
   than 0x003B reads this page as empty (pairings lost on a downgrade). */
#define PLIST_MAGIC   0x4C50484Fu      /* "OHPL" */
#define PAIR_LIST_MAX 64
#define PNAME_LEN     44
/* key: the low half of the epoch of the link key the device showed it has (ohauth.h; 0: none yet). Firmware before
   link keys left it 0. */
typedef struct { uint8_t id[8]; uint32_t radio; uint8_t slot, used; uint16_t key; char name[PNAME_LEN]; } pair_entry_t;
/* After the list: the secret every device's link key comes from (au_dev_key), each entry's epoch high half, and how
   many epochs are reserved (kx_reserved: every exchange takes a new one, never used before, so a key an impostor got
   is never anyone's). Older firmware's page ends before it; a downgrade and back makes a new secret (and an exchange
   with every device). */
#define KMAGIC 0x534B484Fu             /* "OHKS" */
typedef struct {
  uint32_t magic, pad; role_store_t r; pair_entry_t e[PAIR_LIST_MAX];
  uint32_t kmagic; uint8_t master[32]; uint16_t ep_hi[PAIR_LIST_MAX]; uint32_t kx_reserved;
} pair_list_t;
_Static_assert(sizeof(pair_list_t) <= 4096, "the pairing list must fit one flash page");
static pair_list_t plist;
/* Slots that take devices: SLOTS_ON, or COMPAT_SLOTS in compatibility mode. The rest keep their pairings and wait. */
static uint8_t slots_live = SLOTS_ON;
static int8_t slot_ent[DML_SLOTS];     /* the list entry bound to each slot, -1 none */
static uint8_t tst_dcdc[DML_SLOTS];    /* per slot, cmd 0x4C: 0 the testing switch, 1 converter off, 2 on (RAM only; kept
                                          through a rejoin, moved with its device, cleared when another device takes the slot) */
static uint32_t ent_else_ms[PAIR_LIST_MAX];   /* another dongle was heard taking this device (0: never) */
static void view_push(void);
static uint32_t kx_issued;             /* epochs handed out (<= plist.kx_reserved) */
/* The repeater ids the main uses (cmd 0x3C). A change applies in RAM at once. It's written to flash
   (pairs.r.sat_mask) only when the host asks, or once no device is connected: erasing the page stops the CPU
   for ~85 ms, long enough for connected devices to lose the dongle's hopping. */
static GRP_M uint8_t sat_on;
/* Repeaters that asked for a place on their own (SREQ, not saved to flash): their net base and when they last
   asked or answered. Dropped after SAT_AUTO_DROP_MS without either. */
#define SAT_AUTO_DROP_MS 12000u
static GRP_M uint8_t sat_auto, sat_annc;
/* How strongly the main hears each repeater (its SREPs and SREQs), -dBm x16. Weaker than SAT_WEAK_DBM costs
   relays (the driver tells the user to bring them closer; the repeater flashes its LED). */
#define SAT_WEAK_DBM 75u   /* (at ~-70 dBm a repeater already answered only 55-65 % of the NEEDs) */
static GRP_M uint16_t sat_rssi16[2];
static GRP_M uint8_t sat_info[2][DML_SREQ_LEN_X - DML_SREQ_LEN];   /* each auto repeater's status (SREQ from byte 9) */
static void sat_rssi_add(int k, uint8_t v) { sat_rssi16[k] = sat_rssi16[k] ? (uint16_t)(sat_rssi16[k] - sat_rssi16[k] / 8 + v * 2) : (uint16_t)(v * 16); }
typedef struct { uint32_t asks, sreps, acc, last_ms; uint16_t quiet; } satst_t;
static GRP_M satst_t sats[DML_SAT_MAX];
static GRP_M uint32_t sat_rbase[2], sat_seen_ms[2];

static void nvmc_wait(void) { while (!NRF_NVMC->READY) {} }
/* the 8-slot page; repeater firmware 0x0028 kept its settings right after it */
typedef struct { uint32_t magic, used; uint8_t id[8][8]; uint32_t names_magic; char name[8][64]; role_store_t r; } pair_store8_t;
static void pairs_save(void);
static void view_slot(int k);
/* A NekoVR receiver's radios sit centimetres apart: one as another's repeater hears nothing the other doesn't, costs
   it airtime and takes it out of step. So they start with repeater mode off, once (the user can turn it back on). */
static void role_defaults(int neko_radio)
{
  if (!neko_radio || (pairs.r.flags & ROLE_F_DEFAULTED)) return;
  pairs.r.flags |= ROLE_F_NO_AUTO | ROLE_F_DEFAULTED;
  pairs.r.role = 0;                                         /* (set up as a repeater before: a dongle again) */
  pairs_dirty = 1;
}

static void pairs_load(void)
{
  const pair_store8_t *old = (const pair_store8_t *)PAIR_PAGE;
  const int convert = old->magic == PAIR_MAGIC8;
  if (convert) {                                            /* 8 slots: same pairings, names and role, two slots more */
    memset(&pairs, 0, sizeof pairs);
    pairs.magic = PAIR_MAGIC; pairs.used = old->used & 0xFF;
    memcpy(pairs.id, old->id, sizeof old->id);
    pairs.names_magic = NAME_MAGIC;
    pairs.radios_magic = RADIO_MAGIC;
    if (old->names_magic == NAME_MAGIC) memcpy(pairs.name, old->name, sizeof old->name);
    pairs.r = old->r;
  } else memcpy(&pairs, (const void *)PAIR_PAGE, sizeof pairs);
  const pair_list_t *pl = (const pair_list_t *)PAIR_PAGE;
  /* A save cut short (a crash, unplugged) writes the secret first and the magic last (pairs_step): with the secret
     there the list is used as far as it got. Without this a new secret was made, and every device needed pairing again. */
  const int listed = pl->magic == PLIST_MAGIC || (pl->magic == 0xFFFFFFFFu && pl->kmagic == KMAGIC);
  if (listed) {                                             /* the list: the slot view is built from it */
    memcpy(&plist, pl, sizeof plist);
    memset(&pairs, 0, sizeof pairs);
    pairs.magic = PAIR_MAGIC; pairs.names_magic = NAME_MAGIC; pairs.radios_magic = RADIO_MAGIC; pairs.r = plist.r;
  }
  if (pairs.magic != PAIR_MAGIC) { memset(&pairs, 0, sizeof pairs); pairs.magic = PAIR_MAGIC; }
  if (pairs.names_magic != NAME_MAGIC) { memset(pairs.name, 0, sizeof pairs.name); pairs.names_magic = NAME_MAGIC; }
  if (pairs.radios_magic != RADIO_MAGIC) { memset(pairs.radio, 0, sizeof pairs.radio); pairs.radios_magic = RADIO_MAGIC; }
  role_store_t *r = &pairs.r;
  if (r->rmagic != ROLE_MAGIC || r->role > 1 || r->sat_id >= DML_SAT_MAX) {
    r->rmagic = ROLE_MAGIC; r->role = 0; r->sat_id = 0; r->sat_mask = 0; r->flags = 0; r->main_base = 0;
  }
  r->sat_mask &= (1u << DML_SAT_MAX) - 1;
  if (!listed || plist.kmagic != KMAGIC) {                  /* no secret yet: a new one */
    NRF_RNG->CONFIG = 1; NRF_RNG->EVENTS_VALRDY = 0; NRF_RNG->TASKS_START = 1;
    for (int i = 0; i < 32; i++) { while (!NRF_RNG->EVENTS_VALRDY) {} NRF_RNG->EVENTS_VALRDY = 0; plist.master[i] = (uint8_t)NRF_RNG->VALUE; }
    NRF_RNG->TASKS_STOP = 1;
    plist.kmagic = KMAGIC; memset(plist.ep_hi, 0, sizeof plist.ep_hi); plist.kx_reserved = 0;
    for (int i = 0; i < PAIR_LIST_MAX; i++) plist.e[i].key = 0;
    if (listed) pairs_dirty = 1;                            /* (an unlisted page is saved below) */
  }
  kx_issued = plist.kx_reserved;                            /* (epochs reserved before a reset are skipped) */
  r->flags &= ROLE_F_NO_AUTO | ROLE_F_DEFAULTED | ROLE_F_LAT_MASK | ROLE_F_LED_ALWAYS | ROLE_F_COMPAT;
  slots_live = (r->flags & ROLE_F_COMPAT) && COMPAT_SLOTS < SLOTS_ON ? COMPAT_SLOTS : SLOTS_ON;
  role_defaults(BOARD_NEKO_RADIO);
  /* a repeater without a main (main_base 0) picks one itself */
  for (int k = 0; k < DML_SLOTS; k++) slot_ent[k] = -1;
  if (listed) {
    for (int i = 0; i < PAIR_LIST_MAX; i++) {
      pair_entry_t *e = &plist.e[i];
      if (e->used != 1) { memset(e, 0, sizeof *e); e->slot = 0xFF; plist.ep_hi[i] = 0; continue; }
      e->name[PNAME_LEN - 1] = 0;
      if (e->slot < SLOTS_ON && slot_ent[e->slot] < 0) slot_ent[e->slot] = (int8_t)i; else e->slot = 0xFF;
    }
    for (int k = 0; k < DML_SLOTS; k++) view_slot(k);
  } else {                                                  /* the old slot page: each slot's device on the list */
    uint8_t master[32]; memcpy(master, plist.master, 32);  /* the secret just made: kept (it was saved as zeros) */
    memset(&plist, 0, sizeof plist);
    plist.kmagic = KMAGIC; memcpy(plist.master, master, 32);
    for (int i = 0; i < PAIR_LIST_MAX; i++) plist.e[i].slot = 0xFF;
    view_push();
    for (int k = SLOTS_ON; k < DML_SLOTS; k++)              /* a test build with fewer slots: the rest are spares */
      if (slot_ent[k] >= 0) { plist.e[slot_ent[k]].slot = 0xFF; slot_ent[k] = -1; }
    for (int k = 0; k < DML_SLOTS; k++) view_slot(k);       /* names cut to the list's length */
    pairs_save();
  }
}
/* Saving the page without stopping the dongle. A page erase halts the CPU for ~85 ms (the code runs from flash):
   every cycle restarted, the devices lost data, a follower fell out of step. So the page is erased in 1 ms slices
   (ERASEPAGEPARTIAL) and written a few words at a time, a step per cycle from link_poll (pairs_step), ~0.2 s in
   all. A change while one runs saves again after it, so what ends in flash is whole. link_flush() finishes it at
   once, before a reset. */
#define SAVE_WORDS 16u                                      /* written a step: ~0.7 ms */
static uint8_t sv_state, sv_again;                          /* 0 idle, 1 erasing, 2 writing */
static uint16_t sv_word, sv_slices;
static int pair_page_ok(void)
{
  extern uint32_t __etext;                                  /* never erase our own code */
  return (uint32_t)&__etext <= PAIR_PAGE;
}
static void pairs_save(void)
{
  view_push();
  if (!pair_page_ok()) return;
  if (sv_state) { sv_again = 1; return; }
  sv_state = 1; sv_slices = 0;
}
static int pair_page_erased(void)
{
  const volatile uint32_t *p = (const volatile uint32_t *)PAIR_PAGE;
  for (unsigned i = 0; i < 1024u; i++) if (p[i] != 0xFFFFFFFFu) return 0;
  return 1;
}
static void pairs_step(void)
{
  if (sv_state == 1) {
    STALL_MARK(SM_ERASE);
    if (sv_slices && pair_page_erased()) { sv_state = 2; sv_word = 0; plist.magic = PLIST_MAGIC; plist.r = pairs.r; return; }
    NRF_NVMC->CONFIG = 2; nvmc_wait();
    if (sv_slices < 200u) {
      NRF_NVMC->ERASEPAGEPARTIALCFG = 1;                    /* ms */
      NRF_NVMC->ERASEPAGEPARTIAL = PAIR_PAGE;
    } else NRF_NVMC->ERASEPAGE = PAIR_PAGE;                 /* (never: the slices add up to ~90) */
    nvmc_wait();
    NRF_NVMC->CONFIG = 0; nvmc_wait();
    sv_slices++;
  } else if (sv_state == 2) {
    STALL_MARK(SM_WRITE);
    /* In this order: the secret and the epochs, the list, the magic. Cut short, the page has no magic and pairs_load
       keeps the secret (the devices' keys stay valid) with the list as far as it got. */
    const uint32_t *w = (const uint32_t *)&plist;
    const unsigned n = sizeof plist / 4, tail = offsetof(pair_list_t, kmagic) / 4;
    NRF_NVMC->CONFIG = 1; nvmc_wait();
    for (unsigned k = 0; k < SAVE_WORDS && sv_word < n; k++, sv_word++) {
      const unsigned i = sv_word < n - tail ? tail + sv_word : sv_word == n - 1 ? 0 : sv_word - (n - tail) + 1;
      if (w[i] != 0xFFFFFFFFu) { ((volatile uint32_t *)PAIR_PAGE)[i] = w[i]; nvmc_wait(); }
    }
    NRF_NVMC->CONFIG = 0; nvmc_wait();
    if (sv_word >= n) { sv_state = 0; if (sv_again) { sv_again = 0; pairs_save(); } }
  }
}
void link_flush(void)
{
  while (sv_state) pairs_step();
}

/* ---------------- per-slot state ---------------- */
#define UPQ 1024
#define UPQ_REPLIES 256                 /* kept for replies: data may only fill UPQ - this */
typedef struct {
  uint8_t active;                       /* answered recently */
  uint8_t last_seq;                     /* last in-order RESP seq (the ack we send) */
  uint8_t dseq, down_len, down_buf[200];
  uint32_t last_resp_ms;
  uint32_t poll_t;                      /* start time of its last POLL */
  uint8_t down_sent;                    /* downlink bytes sent and not yet acked: the start of down_buf */
  uint8_t upq[UPQ]; uint16_t up_head, up_tail;
  /* stats */
  uint32_t polls, resp_ok, crc_err, timeouts, dup, frames_up, bytes_up, drops, down_frames, down_resends;
  uint32_t rssi_d16, rssi_t16, t_missed, t_crc;
  uint8_t last_missed, last_crc, have_tel;
  uint8_t dup_run;                      /* consecutive out-of-order answers (a stalled uplink) */
  uint8_t check;                        /* its radio adds the codec CRC-8 (JREQ DML_JF_CHECK) */
  uint8_t batch;                        /* its radio sends batches (JREQ DML_JF_BATCH) */
  uint32_t rx_t, imu_q_t;               /* latency (cmd 0x3A): its last answer in, its last IMU sample queued */
  uint16_t batch_mismatch;              /* answers that didn't match the agreed batches: made to rejoin */
  /* a batch being decoded, a frame a step; its frames held until its CRC-8 passes, so a corrupted one
     never reaches the host */
  dmp_state_t lh2p;
  dmb_r_t br;
  uint8_t in_batch, bn, bql[DMB_MAX_W];
  /* Selective ack: an answer that came while the one before it was lost, kept until that one arrives (both then go
     on in order) and announced in the POLL (DML_F_SACK), so the radio resends only the lost one. Go-back alone cost
     two cycles and a wasted answer per loss. */
  uint8_t held, held_seq, held_n, held_buf[DML_MAXLEN];
  uint8_t late_state;                   /* its radio's late answers as it last said (0xFF: not known yet) */
  uint8_t lat_state;                    /* its radio's low latency state as it last said (0xFF: not known yet) */
  uint32_t lat_ask_ms;                  /* when the level was last sent to it (0: nothing waiting) */
  uint8_t tst_state;                    /* its radio's testing switches as it last said (0xFF: not known yet) */
  uint8_t tst_mask;                     /* the switches its radio takes, as it said (air 'q' [3]; older radios: 0x07) */
  uint32_t tst_ask_ms;                  /* when they were last sent to it (0: nothing waiting) */
  uint8_t ver_asked;                    /* its radio was asked for its version (air 'X') since it joined */
  uint32_t late_ask_ms;                 /* when late answers were last sent to it (0: nothing waiting) */
  uint32_t held_used, held_set;
  uint8_t bq[DMB_MAX_W][DMB_MAXF];          /* a batch's frames, held until its CRC-8 passes */
  uint32_t resyncs;                     /* codec out of step: made to rejoin */
  uint32_t skip_until;                  /* ms_ticks until which this slot is not polled */
  uint32_t join_ms;                     /* when its device was last given the slot */
  dmc_state_t codec; uint32_t air_bytes, bad_frames;
  uint16_t dev_drops, dev_reply_drops;   /* the radio's own drop totals (its 'D' frames) */
  uint8_t rssi_last_d, rssi_last_t, rssi_min_d, rssi_max_d;
  uint8_t ident[16];                    /* last 'H' frame, ident[0] = 0: none yet */
  uint16_t frag_left;                   /* bytes of a big frame still to send as 0x81 fragments */
  uint16_t pk_rest;                     /* packed reports: bytes of an item that started in an earlier report */
  uint8_t pk_seq;
  uint16_t upq_hw;                      /* most bytes waiting for USB since the last 0x28 read */
  uint8_t pend[DML_MAXLEN], pend_n, pend_k;   /* the last answer's frames, decoded from pend_k on */
  /* Ghost-follow: the hop state the device took from its last two answered POLLs (when the POLL went out, cycle,
     announced mask, period as the device keeps it; [0] valid when g_have), and the polls it missed since */
  uint32_t g_t[2]; uint16_t g_mask[2], g_per[2], g_miss; uint8_t g_cyc[2], g_have;
  uint32_t load_bytes, load_budget;     /* test load (0x2B): filler queued, and owed */
  /* link keys (ohauth.h): the device's id as assigned; its session nonce ('N'); downlink tagged (au_on) with au_key,
     counter au_ctr, the batch in flight's au_bctr (0: not yet tagged) */
  uint8_t au_id[8], au_nonce[8], au_have, au_on, au_dev_keyed, au_bad, au_key[16], au_pkey[16];
  uint32_t au_pend;                     /* an exchange's epoch (au_pkey its key), until the device shows it has it */
  uint8_t au_kx, au_n_due, au_n[OHAUTH_N_LEN + 8], au_n_len;
  uint8_t au_proved;                    /* this session: a tagged 'k' went out (a keyed device stays only after one) */
  uint8_t au_wait;                      /* too early for a handout: 'n' every second until its 'N' can have one */
  uint32_t au_ctr, au_bctr, au_kx_ms, au_pair_ms, au_ask_ms;
  int16_t au_w_end;                     /* the 'w' frame's end in down_buf while it isn't acked (0: none) */   /* raw -dBm; min/max reset on read (0x29) */
} slot_t;
static slot_t sl[DML_SLOTS];

/* ---------------- the pairing list ---------------- */
/* A name cut to `max` bytes without splitting a UTF-8 character. */
static void name_cut(char *dst, const char *src, int max)
{
  int n = 0;
  while (n < max && src[n]) n++;
  while (n > 0 && src[n] && ((uint8_t)src[n] & 0xC0) == 0x80) n--;   /* cut inside a character: before it */
  memcpy(dst, src, (size_t)n); dst[n] = 0;
}
/* The slot view of slot k, from the list. */
static void view_slot(int k)
{
  const int e = slot_ent[k];
  memset(pairs.name[k], 0, sizeof pairs.name[k]);
  if (e < 0) { pairs.used &= ~(1u << k); memset(pairs.id[k], 0, 8); pairs.radio[k] = 0; return; }
  pairs.used |= 1u << k;
  memcpy(pairs.id[k], plist.e[e].id, 8);
  name_cut(pairs.name[k], plist.e[e].name, PNAME_LEN - 1);
  pairs.radio[k] = plist.e[e].radio;
}
static int ent_find(const uint8_t *id)
{
  for (int i = 0; i < PAIR_LIST_MAX; i++) if (plist.e[i].used == 1 && memcmp(plist.e[i].id, id, 8) == 0) return i;
  return -1;
}
/* A free entry; evict: else the first without a slot (only when the slot view gained a device behind its back). */
static int ent_alloc(int evict)
{
  for (int i = 0; i < PAIR_LIST_MAX; i++) if (plist.e[i].used != 1) { memset(&plist.e[i], 0, sizeof plist.e[i]); plist.e[i].slot = 0xFF; plist.ep_hi[i] = 0; return i; }
  if (evict) for (int i = 0; i < PAIR_LIST_MAX; i++) if (plist.e[i].slot >= DML_SLOTS) { memset(&plist.e[i], 0, sizeof plist.e[i]); plist.e[i].slot = 0xFF; plist.ep_hi[i] = 0; return i; }
  return -1;
}
static void ent_forget(int e)
{
  const uint8_t k = plist.e[e].slot;
  memset(&plist.e[e], 0, sizeof plist.e[e]); plist.e[e].slot = 0xFF; plist.ep_hi[e] = 0; ent_else_ms[e] = 0;
  if (k < DML_SLOTS && slot_ent[k] == e) { slot_ent[k] = -1; tst_dcdc[k] = 0; view_slot(k); }
}
/* Entry e takes slot k; whoever had k stays on the list without a slot. */
static void bind(int e, int k)
{
  const int old = slot_ent[k];
  if (old == e) return;
  if (old >= 0) plist.e[old].slot = 0xFF;
  const uint8_t was = plist.e[e].slot;
  uint8_t dc = 0;                                          /* its own converter setting goes with it */
  if (was < DML_SLOTS && slot_ent[was] == e) { slot_ent[was] = -1; dc = tst_dcdc[was]; tst_dcdc[was] = 0; view_slot(was); }
  plist.e[e].slot = (uint8_t)k; slot_ent[k] = (int8_t)e; tst_dcdc[k] = dc;
  view_slot(k);
}
/* Changes made to the slot view (the host's commands, a radio's version, a test) onto the list. */
static void view_push(void)
{
  for (int k = 0; k < DML_SLOTS; k++) {
    const int used = (pairs.used >> k) & 1;
    int e = slot_ent[k];
    if (!used) { if (e >= 0) ent_forget(e); continue; }
    if (e < 0 || memcmp(plist.e[e].id, pairs.id[k], 8)) {   /* a device put on the slot directly */
      const int empty = e < 0;                              /* else the slot's name and radio are its last device's */
      const int other = ent_find(pairs.id[k]);
      const int spare = other >= 0 && plist.e[other].slot >= DML_SLOTS;
      e = spare ? other : ent_alloc(1);
      if (e < 0) continue;
      memcpy(plist.e[e].id, pairs.id[k], 8); plist.e[e].used = 1;
      if (empty && !spare) {                                /* new to the list (the old page's import) */
        name_cut(plist.e[e].name, pairs.name[k], PNAME_LEN - 1);
        plist.e[e].radio = pairs.radio[k];
      }
      bind(e, k);                                           /* bind refreshes the slot from the list */
      continue;
    }
    name_cut(plist.e[e].name, pairs.name[k], PNAME_LEN - 1);
    plist.e[e].radio = pairs.radio[k];
  }
}
/* A device paired here that has no slot: taken over once it answers (it may have joined another dongle). */
static int8_t pend_ent = -1;
static uint8_t pend_slot = 0xFF;
static uint32_t pend_ms;
#define SLOT_TAKE_MS 3000u                 /* a slot's device off this long: a spare may take the slot (a dropout rejoins sooner) */
/* A slot whose device is on, wanted by a device being paired (into that slot, or as a spare with every slot's device
   on): its device is first dropped (not polled until its radio gives the dongle up, ~1 s), then the new one assigned.
   Two radios answering on one slot showed the old device there until it was unpaired. */
#define KICK_MS 1300u
static uint8_t kick_slot = 0xFF, kick_id[8], kick_guest, kick_stage;
/* cmd 0x24 [5] 1: with every slot's device on, the device being paired replaces the one connected last (SteamVR's
   pairing, the manager's "Replace a slot"), instead of being paired as a spare */
static uint8_t pair_replace;
static const uint8_t power_off[7] = { 'P', 0x9f, 4, 'o', 'f', 'f', '!' };   /* as a host turns a device off */
static uint32_t kick_until_ms;
/* Paired as a spare with every slot's device on: the device is connected on a borrowed slot just long enough to be
   turned off (a device in pairing mode takes no power-off: only joining ends its pairing). Its data never reaches the
   host; the slot stays its own device's, which comes back once the guest is gone. */
static uint8_t guest_slot = 0xFF, guest_answered, guest_off_sent;
static uint32_t guest_ms;
#define GUEST_MAX_MS 8000u
static int guest_on(void) { return guest_slot < DML_SLOTS; }
static uint8_t link_on = 1;
static uint32_t net_base;
static uint8_t cycle;
static uint16_t mask = 0xFFFF, next_mask = 0xFFFF;
static uint8_t cur_ch;
/* Home (cmd 0x36): the channels this dongle may hop on at all, default all 16. Two dongles side by side hop
   over the same channels in the same order, so whenever their cycles line up they collide for many cycles in
   a row; on disjoint homes (0x00FF / 0xFF00) they never share a channel. Devices follow it through the mask
   like any mask change. RAM only: the host sets it. */
static uint16_t home = 0xFFFF;
static uint8_t home_set;                   /* a new home, taken at the next cycle start */

/* per hop channel loss statistics (for adaptive hopping) */
static struct { uint16_t polls, lost; uint32_t off_until_ms; uint8_t loss_pct, strikes; } chs[DML_NHOP];
static uint32_t ch_eval_ms;

/* pairing */
static uint32_t pairing_until_ms;
static uint8_t pair_target = 0xFF;   /* slot the next pairing goes to (0xFF: first free) */
/* Pairing open for a device that isn't in pairing mode itself: one with no working buttons, or whose
   main firmware never tells the radio to pair (a Vive wand's "pair" over USB). Only into a chosen slot,
   only while pairing is open, and only a device this dongle doesn't know: ends with the first one. */
static uint8_t pair_any;
static uint8_t assign_id[8], assign_slot = 0xFF, assign_left;
/* The slot for a device paired here without one: a free slot, else the one whose device has been off the longest
   (and at least SLOT_TAKE_MS, so a dropout never loses its slot). -1: every slot's device is on or was just now.
   paired: being paired by hand, which may take any slot whose device is off. */
static int slot_pick(int paired)
{
  const int pend = pend_ent >= 0 && ms_ticks - pend_ms < 3000u;
  for (int k = 0; k < slots_live; k++)
    if (slot_ent[k] < 0 && !(pend && pend_slot == k) && !(assign_left && assign_slot == k) && k != kick_slot && k != guest_slot) return k;
  if (!paired && ms_ticks < 2u * SLOT_TAKE_MS) return -1;   /* just started: the devices it has may still come */
  int best = -1;
  for (int k = 0; k < slots_live; k++) {
    if (sl[k].active || (pend && pend_slot == k) || (assign_left && assign_slot == k) || k == kick_slot || k == guest_slot) continue;
    if (!paired && sl[k].last_resp_ms && ms_ticks - sl[k].last_resp_ms < SLOT_TAKE_MS) continue;
    if (best < 0 || (int32_t)(sl[k].last_resp_ms - sl[best].last_resp_ms) < 0) best = k;
  }
  return best;
}
/* Another dongle's JOIN gave a device this one has paired a slot: it's there. Not answered here for a while (two
   dongles with the same device would otherwise each take it in turn), and an assignment of it here stops. */
static void other_assign(const uint8_t *id)
{
  const int e = ent_find(id);
  if (e < 0) return;
  ent_else_ms[e] = ms_ticks ? ms_ticks : 1;
  if (assign_left && memcmp(assign_id, id, 8) == 0) assign_left = 0;
  if (pend_ent == e) { pend_ent = -1; pend_slot = 0xFF; }
}
/* The device paired last: its slot and until when its join beacons still say "pairing open". Pairing
   closes here the moment the device is stored, but the device stays in pairing mode until it joins, and
   a device in pairing mode only takes a beacon with pairing open: without this it ignored its own slot
   assignment until its pairing timed out (~35 s), shown here as paired with 100% loss. Ends when it
   answers a poll: a pairing started after that needs pairing open again. */
static uint8_t just_paired_slot = 0xFF;
static uint32_t just_paired_until_ms;
static uint32_t last_join_ms, joins_heard;

static uint8_t pkt_tx[2 + DML_MAXLEN], pkt_rx[2 + DML_MAXLEN];
static uint32_t period_us = 2000, slot_us = 1450;
#define PERIOD_MAX_US (255u * 50u)              /* what POLL p[6] / JOIN p[18] can say */
static sizing_t sizing;                    /* answer size by saturation (sizing.h) */
static int plan_n;                         /* devices in this cycle's plan */
static uint32_t sizing_ms;
static uint8_t max_resp = DML_MAXLEN;
static void (*idle_hook)(void);
/* Where USB is serviced inside a radio exchange (cmd 0x2C, for A/B tests): bit 0 while the POLL goes
   out, bit 1 while listening for the answer, bit 2 between decoded frames. Measured with six devices:
   0 -> ~500 reports/s per interface, 2 or 3 -> 1021/s (the USB limit). Bit 0 is off: while the packet
   goes out, the shortcuts turn the radio around to receive on their own, and USB work there can outlast
   the whole answer, which is then missed. Join requests got lost that way (Tracker 1.0s couldn't pair).
   Bit 2 delays the next POLL and loss went to ~18%, so it's off too. */
static uint8_t usb_in_radio = 2;
/* Exchange timing (POLL out, answer in): the 90th percentile of each 32 cycles sizes the slots; a longer
   exchange just starts the next POLL a little late (the slowest one alone kept every slot at the bound). */
#define EX_BUCKETS 50                         /* 50 us each, up to 2.5 ms */
static uint16_t ex_hist[EX_BUCKETS]; static uint32_t ex_hn;
#define SLOT_GUARD_US 120u
#define SLOW_RADIO_GUARD_US 100u
static uint16_t slot_len[DML_SLOTS];                         /* this cycle's slot lengths (us), planned slots */                             /* more while a radio without batches is on (link_poll) */
#define SLOW_RADIO_US 1700u                                  /* the shortest cycle with a radio without batches */
#define MIN_CYCLE_US 2000u                                   /* the shortest cycle (see the plan) */
#define JOIN_TAIL_US 100u                                    /* a cycle without a join window: after its last slot */
/* Test switches (cmd 0x3B), off at power-on: the join window in every cycle (as before 0x002E), slots left
   out of the cycle (their devices drop out and rejoin when let back in), and answers dropped as if lost. */
static uint8_t test_join_always, test_drop_pct;
static uint16_t test_skip;
static uint32_t test_rng = 0x2545F491u;
static uint32_t cycle_len = 2000;
static uint8_t adaptive = 1, repoll = 0;   /* repoll: tried, ~8% of re-polls were answered (a miss repeats on the same channel) */
static uint32_t repolls, repolls_ok;
/* Ghost-follow (cmd 0x32, on by default). A device that missed the one POLL announcing a new mask (or period) keeps
   hopping on what it heard last (radio main.c: cycle = last + round(dt / P), dml_channel() with the old mask), and
   hears its dongle again only where the old and new channels happen to coincide: 0.1-1 s, or it rejoins. While a
   slot misses polls, its POLL goes where the device listens by that same rule, worked out from what the dongle sent
   in the device's last answered POLL (misses 1, 4, 7, ..), in the one before (2, 5, ..: a POLL received with a bad
   CRC is still answered but not used), and on the cycle's channel (3, 6, ..). Only within 1 s of the last answered
   POLL (the device rejoins after that). Where the device's rule gives the cycle's channel, nothing changes.
   Ghost polls stay out of the per-channel loss statistics. */
static uint8_t ghost = 1;
static uint32_t ghost_polls, ghost_ok;
/* A rebase can leave a slot empty this cycle. Mark its first actual attempt, even if later. */
static uint16_t rebase_slots;
#define RECOVERY_GAP_CYCLES 4u
static uint32_t ex_budget, ex_cycles, ex_sum, ex_n, ex_max;
void link_set_idle_hook(void (*f)(void)) { idle_hook = f; }
static int decode_some(void);
static uint8_t defer_decode = 1;           /* cmd 0x2E: 0 decodes each answer at once (A/B) */
static void wait_until(uint32_t t)
{
  while ((int32_t)(us_now() - t) < 0) {
    if (idle_hook) idle_hook();
    if ((int32_t)(us_now() - t) < -150) decode_some();     /* a frame takes up to ~100 us */
  }
}

static uint16_t upq_used(const slot_t *s) { return (uint16_t)((s->up_tail - s->up_head) & (UPQ - 1)); }
/* One frame into a slot's USB queue; 0 if dropped. The queue's last UPQ_REPLIES bytes are for replies
   (feature/config answers, identity): with the queue filling, they were dropped like IMU and light, and
   every config read over a busy link failed and was retried, which made it busier. A light or IMU frame
   can be lost; a reply can't. */
static int upq_push(slot_t *s, const uint8_t *f, int gl)
{
  const int reply = f[0] == 'P' || f[0] == 'H' || f[0] == DML_TAGGED_REPLY || f[0] == DML_AIR_UPD;   /* + radio update answers */
  if (upq_used(s) + gl + 1 >= (reply ? UPQ : UPQ - UPQ_REPLIES)) { s->drops++; return 0; }
  s->upq[s->up_tail] = (uint8_t)gl; s->up_tail = (s->up_tail + 1) & (UPQ - 1);
  for (int i = 0; i < gl; i++) { s->upq[s->up_tail] = f[i]; s->up_tail = (s->up_tail + 1) & (UPQ - 1); }
  if (upq_used(s) > s->upq_hw) s->upq_hw = upq_used(s);
  return 1;
}
/* The air codec is decoded here for every device: speed over size (~4700 frames/s at 10). Only the decoder:
   the rest of the file stays at -Os, or the image no longer fits the SoftDevice boot stub (ld/stub_sd.ld). */
#pragma GCC push_options
#pragma GCC optimize("O2")
/* Decodes one frame of a slot's kept answer (in order: the air codec's state follows every frame);
   0 when there's nothing left. */
static uint32_t dec_sum, dec_n, dec_max;
/* Latency counters (cmd 0x3A, cleared by each read), 250 us buckets, the last open-ended: dec, from an answer's
   end to its IMU sample decoded and queued for USB; usb, from that to the report carrying it being queued. */
static uint16_t h_dec[8], h_usb[8];
static void lat_hist(uint16_t *h, uint32_t us) { uint32_t b = us / 250u; h[b > 7 ? 7 : b]++; }
/* A decoded frame on its way to the host. */
static void deliver(slot_t *s, const uint8_t *f, int gl)
{
  if (s - sl == guest_slot) return;                         /* a spare connected only to be turned off */
  if (f[0] == 'H' && gl <= 16) { memset(s->ident, 0, 16); memcpy(s->ident, f, gl); }
  if (f[0] == 0xF0 && f[1] == 'X' && gl >= 6) {            /* its radio's version: kept for when it's off */
    const int k = (int)(s - sl);
    const uint32_t v = (uint32_t)f[2] | (uint32_t)f[3] << 8 | (uint32_t)f[4] << 16 | (uint32_t)f[5] << 24;
    if (k >= 0 && k < DML_SLOTS && ((pairs.used >> k) & 1) && v && pairs.radio[k] != v) { pairs.radio[k] = v; pairs_dirty = 1; }
  }
  if (f[0] == 0xF0 && f[1] == '[' && gl >= 3 && f[2] == 0) {   /* a new radio committed: its version is unknown */
    const int k = (int)(s - sl);                            /* until it says (or the installer sets it, 0x39) */
    if (k >= 0 && k < DML_SLOTS && pairs.radio[k]) { pairs.radio[k] = 0; pairs_dirty = 1; }
  }
  if (f[0] == 0xF0 && f[1] == 'A' && gl >= 3) { s->late_state = f[2] ? 1 : 0; s->late_ask_ms = 0; }   /* late answers: its state */
  if (f[0] == 0xF0 && f[1] == 'Q' && gl >= 3) { s->lat_state = f[2]; s->lat_ask_ms = 0; }   /* latency level: its state */
  if (f[0] == 0xF0 && f[1] == 'q' && gl >= 3) {          /* testing switches: its state, and which it takes */
    s->tst_state = f[2]; s->tst_mask = gl >= 4 ? f[3] : 0x07u; s->tst_ask_ms = 0;
  }
  if (f[0] == 0xF0 && f[1] == 'W' && gl >= 13 && s->tst_state != 0xFF && s->tst_mask != 0xFF && (s->tst_mask & DML_TST_DCDC)) {
    /* air 'W' [6] set its converter itself ([12] says): known now, so late_tick puts back the dongle's setting */
    s->tst_state = (uint8_t)(f[12] ? s->tst_state | DML_TST_DCDC : s->tst_state & ~DML_TST_DCDC); s->tst_ask_ms = 0;
  }
  if (f[0] == 0xF0 && f[1] == 'N' && (gl == OHAUTH_N_LEN || gl == OHAUTH_N_LEN + 8)) {   /* link keys: handled in au_tick */
    memcpy(s->au_n, f, (size_t)gl); s->au_n_len = (uint8_t)gl; s->au_n_due = 1; return;
  }
  if (f[0] == 'D' && gl >= 5) { s->dev_drops = (uint16_t)(f[1] | f[2] << 8); s->dev_reply_drops = (uint16_t)(f[3] | f[4] << 8); }
  else {
    s->frames_up++; s->bytes_up += (uint32_t)gl;
    if (upq_push(s, f, gl) && f[0] == 'p' && gl == 18) { const uint32_t t = us_now(); lat_hist(h_dec, t - s->rx_t); s->imu_q_t = t; }
  }
}
/* Not what the radio coded: the coders are out of step for good (every frame after it decodes as
   garbage). Left alone past the radio's 1 s "dongle gone", it rejoins and both ends reset. */
static void codec_lost(slot_t *s)
{
  s->bad_frames++; s->resyncs++; s->pend_k = s->pend_n; s->in_batch = 0;
  s->skip_until = ms_ticks + 1200;
}
static int decode_step(slot_t *s)
{
  if (s->in_batch) {
    const uint32_t td = us_now();
    const int g = dmb_next(&s->br, &s->codec, &s->lh2p, s->bq[s->bn], s->check);
    if (g <= 0) { codec_lost(s); return 0; }
    s->bql[s->bn++] = (uint8_t)g;
    if (s->br.left == 0) {                                  /* whole, CRC passed: hand it on */
      for (int i = 0; i < s->bn; i++) deliver(s, s->bq[i], s->bql[i]);
      s->in_batch = 0;
    }
    const uint32_t dd = us_now() - td;
    dec_sum += dd; dec_n++; if (dd > dec_max) dec_max = dd;
    return 1;
  }
  if (s->pend_k >= s->pend_n) return 0;
  const uint32_t td = us_now();
  const uint8_t *r = s->pend; const int n = s->pend_n, k = s->pend_k;
  uint8_t fl = r[k];
  if (fl == 0 || k + 1 + fl > n) { s->bad_frames++; s->pend_k = s->pend_n; return 0; }
  const uint8_t *f = r + k + 1;
  s->pend_k = (uint8_t)(k + 1 + fl);
  /* Batches are agreed at join and both ends keep to it: with them on, only replies come outside a batch.
     Anything else means the radio and we disagree (it kept what it agreed with a dongle before ours): we
     skip it past its 1 s timeout and it rejoins, negotiating again. Without this it ran without batches,
     at 3x the airtime, until it happened to rejoin. */
  const int reply = f[0] == 'P' || f[0] == 'H' || f[0] == 'D' || f[0] == DML_TAGGED_REPLY;
  const int is_batch = f[0] == DMC_BATCH || f[0] == DMC_BATCH_W;
  if (!reply && is_batch != (s->batch != 0)) { s->batch_mismatch++; codec_lost(s); return 0; }
  if (is_batch && s->batch) {                     /* its frames come out a step at a time */
    if (!dmb_open(&s->br, f, fl)) { codec_lost(s); return 0; }
    s->in_batch = 1; s->bn = 0;
    return 1;
  }
  uint8_t g[DMB_MAXF]; int gl = fl;
  if (f[0] >= DMC_IMU && f[0] <= DMC_LH2) {
    gl = dmc_decode(&s->codec, f, fl, g); f = g;
    if (!gl) { codec_lost(s); return 0; }
  }
  else { dmc_observe(&s->codec, f, fl); if (s->batch) dmp_observe(&s->lh2p, f, fl); }
  deliver(s, f, gl);
  const uint32_t dd = us_now() - td;
  dec_sum += dd; dec_n++; if (dd > dec_max) dec_max = dd;
  return 1;
}
/* One frame of whichever slot has a kept answer; 0 if none. */
static int decode_some(void)
{
  for (int i = 0; i < DML_SLOTS; i++) if (decode_step(&sl[i])) return 1;
  return 0;
}
#pragma GCC pop_options

/* ---------------- front-end amplifier (the board's "fem": SKY66112 on the Holyiot 21017, CTX P0.24 / CRX P0.22) ----
   Both pins are GPIOTE task outputs. Software raises CTX before TXEN and CRX before RXEN; the TX->RX
   turnaround (DISABLED_RXEN shortcut) is too fast for the CPU, so PPI swaps CTX->CRX on that DISABLED. */
#if BOARD_HAS_FEM
#define FEM_CTX_PIN BOARD_FEM_CTX_PIN
#define FEM_CRX_PIN BOARD_FEM_CRX_PIN
#define FEM_GT_CTX 6
#define FEM_GT_CRX 7
#define FEM_PPI 0
static void fem_init(void)
{
  NRF_GPIOTE->CONFIG[FEM_GT_CTX] = 3 | (FEM_CTX_PIN << 8);   /* task mode, starts low */
  NRF_GPIOTE->CONFIG[FEM_GT_CRX] = 3 | (FEM_CRX_PIN << 8);
  NRF_PPI->CH[FEM_PPI].EEP = (uint32_t)&NRF_RADIO->EVENTS_DISABLED;
  NRF_PPI->CH[FEM_PPI].TEP = (uint32_t)&NRF_GPIOTE->TASKS_CLR[FEM_GT_CTX];
  NRF_PPI->FORK[FEM_PPI].TEP = (uint32_t)&NRF_GPIOTE->TASKS_SET[FEM_GT_CRX];
  NRF_PPI->CHENCLR = 1u << FEM_PPI;
}
static void fem_tx(void)  { NRF_GPIOTE->TASKS_CLR[FEM_GT_CRX] = 1; NRF_GPIOTE->TASKS_SET[FEM_GT_CTX] = 1; }
static void fem_rx(void)  { NRF_GPIOTE->TASKS_CLR[FEM_GT_CTX] = 1; NRF_GPIOTE->TASKS_SET[FEM_GT_CRX] = 1; }
static void fem_off(void) { NRF_PPI->CHENCLR = 1u << FEM_PPI;
                            NRF_GPIOTE->TASKS_CLR[FEM_GT_CTX] = 1; NRF_GPIOTE->TASKS_CLR[FEM_GT_CRX] = 1; }
static void fem_turnaround_arm(void)    { NRF_PPI->CHENSET = 1u << FEM_PPI; }
static void fem_turnaround_disarm(void) { NRF_PPI->CHENCLR = 1u << FEM_PPI; }
/* the board's "txpower": SKY66112 adds ~22 dB, so -4 dBm at the chip is ~+18 dBm out, under the 20 dBm EIRP limit */
#define RADIO_TXPOWER BOARD_RADIO_TXPOWER
#else
static void fem_init(void) {}
static void fem_tx(void) {}
static void fem_rx(void) {}
static void fem_off(void) {}
static void fem_turnaround_arm(void) {}
static void fem_turnaround_disarm(void) {}
#define RADIO_TXPOWER BOARD_RADIO_TXPOWER
#endif

/* ---------------- antenna diversity (the board's "antsw": the Doorman Dongle's PE4259 on P1.02) ----------------
   Two antennas, one switch pin, no amplifier: the level picks antenna A or B (BOARD_ANTSW_A_HIGH: high is A), and
   the switch settles in ~1.5 us. It's set while the radio is disabled, before the TXEN or RXEN of an exchange (or
   before the compare that starts one is armed, timing mode 3): the 40 us ramp-up covers the settling, and the POLL
   and its answer use the same antenna. It never changes while the radio receives. main() drives it to A first.
   The choices are antsel.h's (pure, also built on the host): per device slot and per repeater on a main, for the
   main on a repeater. Exchanges nobody answers to an antenna (JOIN beacons, listening on the join channel) take
   the two in turn, beacons and listens each on their own. Mode and tuning are RAM only (cmd 0x70), like the
   timing modes: auto at every start. */
#if BOARD_HAS_ANTSW
#define ANT_GPIO (BOARD_ANTSW_PORT ? NRF_P1 : NRF_P0)
static antsel_params_t ant_p = ANTSEL_PARAMS_DEFAULT;
static const antsel_params_t ant_p_def = ANTSEL_PARAMS_DEFAULT;
static antsel_slot_t ant_sl[DML_SLOTS];        /* device slots (main) */
static antsel_slot_t ant_rep[DML_SAT_MAX];     /* repeaters, for their NEEDs (main) */
static antsel_slot_t ant_main;                 /* the main, for its cycles (repeater) */
static uint8_t ant_cur;                        /* the antenna the pin selects now (main(): A) */
static uint8_t ant_beacon_tog, ant_listen_tog; /* join channel: the antenna its beacons, its listens used last */
static uint8_t ant_scan, ant_scan_used;        /* cmd 0x22's antenna byte; the antenna the last scan used */
static uint32_t ant_beacons[2], ant_join_heard[2], ant_repoll_alt, ant_repoll_alt_ok;
/* Only ever called with the radio disabled. */
static void ant_set(uint8_t a)
{
  if (a == ant_cur) return;
  ant_cur = a;
  if ((a == ANTSEL_A) == (BOARD_ANTSW_A_HIGH != 0)) ANT_GPIO->OUTSET = 1u << BOARD_ANTSW_PIN;
  else ANT_GPIO->OUTCLR = 1u << BOARD_ANTSW_PIN;
}
/* The join channel's antenna: a forced mode's, else the two in turn (a device joining may only hear one), the
   beacons and the listens each on their own (antsel_turn): a dongle in step beacons once and listens 0-3 times a
   SYNC_EVERY period, so one toggle for both would put every beacon (or every listen) on the same antenna. */
static uint8_t ant_join(uint8_t *tog) { return antsel_turn(&ant_p, tog); }
#endif

/* ---------------- radio primitives ---------------- */
#define PPI_LAUNCH 1                   /* TIMER3 COMPARE[1] -> TXEN; fork: amplifier to TX (Holyiot) */
#define PPI_TURN   2                   /* RADIO DISABLED -> RXEN; fork: disables group 0 (fires once) */
#define PPI_ADDR   3                   /* RADIO ADDRESS -> TIMER3 CAPTURE[2] */
#define PPI_ENDCNT 6                   /* RADIO END -> TIMER2 COUNT */
#define PPI_TXRDY  7                   /* RADIO TXREADY -> TIMER3 CAPTURE[4] */
#define HX_GROUP   0                   /* PPI group: PPI_TURN (and the amplifier's turnaround, Holyiot) */
#define CC_LAUNCH  1
#define CC_ADDR    2
#define CC_TXRDY   4
static void radio_off(void)
{
  NRF_RADIO->INTENCLR = 0xFFFFFFFF;                         /* a repeater's receive interrupts */
  NRF_PPI->CHENCLR = 1u << PPI_LAUNCH;                      /* else it fires again when TIMER3 wraps */
  NRF_PPI->TASKS_CHG[HX_GROUP].DIS = 1;
  NRF_RADIO->SHORTS = 0;
  fem_turnaround_disarm();
  NRF_RADIO->EVENTS_DISABLED = 0; NRF_RADIO->TASKS_DISABLE = 1;
  uint32_t t = us_now(); while (!NRF_RADIO->EVENTS_DISABLED && us_now() - t < 200) {}
  NRF_RADIO->EVENTS_DISABLED = 0;
  fem_off();
}
/* send pkt_tx, then listen for one answer into pkt_rx. Returns answer length (payload) or -1/-2. */
static uint32_t txrx_ta;
struct join_timing { uint32_t tail, slot_start; };

/* The packet and radio are ready before choosing the compare. Keep the timer capture,
   packet updates and PPI arm together so an interrupt cannot use up the lead time. */
static void join_launch(const struct join_timing *timing)
{
  uint8_t *p = pkt_tx + 1;
  __disable_irq();
  NRF_TIMER3->EVENTS_COMPARE[CC_LAUNCH] = 0;
  const uint32_t soon = us_now() + 20u;
  const uint32_t target = (int32_t)(timing->tail - soon) < 0 ? soon : timing->tail;
  const uint32_t lag = target - timing->tail;
  p[33] = (uint8_t)(lag > UINT8_MAX ? UINT8_MAX : lag);       /* one-byte on-air field */
  if (p[14] < DML_SLOTS) {
    const uint32_t since = target - timing->slot_start;
    const uint32_t age = since > UINT16_MAX ? UINT16_MAX : since;
    p[19] = (uint8_t)age; p[20] = (uint8_t)(age >> 8);
  }
  NRF_TIMER3->CC[CC_LAUNCH] = target;
  NRF_PPI->CHENSET = 1u << PPI_LAUNCH;                       /* also starts the Holyiot TX amplifier */
  __enable_irq();
}

static int txrx(uint8_t ch, uint32_t base, uint8_t prefix, uint32_t wait_us, const struct join_timing *timing)
{
  NRF_RADIO->FREQUENCY = ch;
  NRF_RADIO->BASE0 = base; NRF_RADIO->PREFIX0 = prefix;
  NRF_RADIO->TXADDRESS = 0; NRF_RADIO->RXADDRESSES = 1;
  NRF_RADIO->PACKETPTR = (uint32_t)pkt_tx;
  NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk | RADIO_SHORTS_DISABLED_RXEN_Msk;
  NRF_RADIO->EVENTS_DISABLED = 0; NRF_RADIO->EVENTS_ADDRESS = 0;
  if (timing) {
    fem_turnaround_arm();
    join_launch(timing);
  } else {
    fem_tx(); fem_turnaround_arm();                         /* PPI flips to RX on the turnaround */
    NRF_RADIO->TASKS_TXEN = 1;
  }
  uint32_t t0 = us_now();
  while (!NRF_RADIO->EVENTS_ADDRESS) if (us_now() - t0 > 1500) { radio_off(); return -2; }
  if (timing) NRF_PPI->CHENCLR = 1u << PPI_LAUNCH;
  NRF_RADIO->EVENTS_ADDRESS = 0;
  txrx_ta = NRF_TIMER3->CC[CC_ADDR];                        /* when its own packet's address went out */
  NRF_RADIO->PACKETPTR = (uint32_t)pkt_rx;                  /* latched at the RX START */
  /* From here the radio runs on its own (shortcuts): USB is serviced while it sends and listens. The
     exchange took up to ~2.5 ms per slot with USB untouched, and with six devices the interfaces got
     one report out per 2 ms instead of per 1 ms (measured: ~470/s with the link on, 1021/s off). */
  while (!NRF_RADIO->EVENTS_DISABLED) {
    if (us_now() - t0 > 2500) { radio_off(); return -2; }
    if (idle_hook && (usb_in_radio & 1)) idle_hook();
  }
  NRF_RADIO->EVENTS_DISABLED = 0;                           /* TX done, RXEN fired by the shortcut */
  fem_turnaround_disarm();                                  /* the RX end must not re-trigger it */
  NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk | RADIO_SHORTS_ADDRESS_RSSISTART_Msk;
  uint32_t t1 = us_now();
  for (;;) {
    if (NRF_RADIO->EVENTS_DISABLED) break;
    uint32_t dt = us_now() - t1;
    if (NRF_RADIO->EVENTS_ADDRESS ? dt > 1600 : dt > wait_us) { radio_off(); return -1; }
    if (usb_in_radio & 2) { if (idle_hook) idle_hook(); decode_some(); }   /* the radio receives on its own */
  }
  NRF_RADIO->EVENTS_DISABLED = 0;
  NRF_RADIO->SHORTS = 0;
  fem_off();
  if (!NRF_RADIO->CRCSTATUS) return -3;
  return pkt_rx[0];
}

/* ---------------- one poll ---------------- */
/* Consecutive out-of-order answers after which a slot is left alone so its radio rejoins. At the
   poll rate (a few hundred a second per slot) this is a few hundred ms of a link that is receiving
   answers but cannot advance, not a loss burst. */
#define DUP_RUN_LIMIT 64
static int slot_skipping(const slot_t *s) { return s->skip_until && (int32_t)(ms_ticks - s->skip_until) < 0; }
/* Its radio gives up after 1 s without a POLL and is usually back 1.0-1.2 s after the skip starts, sometimes
   later (1.3 s seen); slot_reset ends the skip then. Polled again before that, the slot goes inactive and the
   host drops the device. */
static void slot_skip(slot_t *s) { s->skip_until = ms_ticks + 1500; if (!s->skip_until) s->skip_until = 1; }
static int hop_of(uint8_t ch) { for (int k = 0; k < DML_NHOP; k++) if (dml_hop_ch[k] == ch) return k; return -1; }

/* ---------------- link keys (ohauth.h, ai/doorman/link-keys.md) ---------------- */
#define AU_HOLD_MS  600u                /* after a join, protected downlink waits this long for the device's 'N' */
/* Each entry's last exchange epoch until its device confirms it (RAM): it outlives the slot's session, so a device
   that rejoined right after taking the key (saving it stalls the radio) still gets it confirmed. */
static uint32_t au_pe[PAIR_LIST_MAX];
#define AU_KX_MS    5000u               /* an exchange step not answered by then: over (a new one may start) */
#define AU_KX_GAP_MS 3000u              /* exchanges with one device at least this far apart */
#define AU_KX_GAP_KEYED_MS 30000u       /* ... once it has shown a key (it lost it, or someone says so for it) */
/* How long ago a stamp was (stamps are ms_ticks | 1, 0 meaning none: one may be 1 ms "ahead", and reads -1). */
static int32_t au_age(uint32_t t) { return (int32_t)(ms_ticks - t); }
/* Frames a keyed device takes only in a tagged POLL: the ones that change it for good (opening, writing and committing
   a radio update, the bootloader) and 'k' (the tag is its point). Everything else goes untagged: no tag to check on
   the device (SipHash on the nRF51 took long enough to miss the next POLL when it was alone on the dongle). */
static int au_prot_frame(const uint8_t *f)
{
  return f[0] >= 2 && f[1] == DML_AIR_UPD && (f[2] == 'Y' || f[2] == 'Z' || f[2] == '[' || f[2] == 'U' || f[2] == 'k' ||
                                              (f[2] == 'q' && f[0] >= 3 && (f[3] & DML_TST_KEYS_OFF)));
}

/* Builds slot i's POLL in b (b[0]: length). Its downlink is picked only when nothing is in flight: whole
   frames from down_buf, at most down_max bytes. Until the device acks them, every POLL resends the same bytes,
   and frames queued meanwhile wait for a later POLL. Returns ch's hop index, or -1 for a ghost-follow channel. */
static int poll_build(slot_t *s, uint8_t *b, uint8_t i, uint8_t ch, int down_max)
{
  uint8_t *p = b + 1;
  int len = DML_POLL_HDR;
  p[0] = DML_POLL; p[1] = i;
  p[2] = (uint8_t)((s->last_seq & DML_F_SEQ_MASK) | (s->dseq ? DML_F_DSEQ : 0) | (s->held ? DML_F_SACK : 0));
  p[3] = cycle; p[4] = (uint8_t)next_mask; p[5] = (uint8_t)(next_mask >> 8);
  p[6] = (uint8_t)(period_us >= PERIOD_MAX_US ? 255 : period_us / 50); p[7] = max_resp;
  /* Link keys: a device that has a key takes only tagged downlink (and the exchange's frames without). Right after
     a join, what needs a tag waits for its 'N' (radios without link keys never send one); everything else goes
     at once, so feature reports and commands are never held up. */
  const int hold = !s->au_have && ms_ticks - s->join_ms < AU_HOLD_MS;
  if (!s->down_sent)
    while (s->down_sent < s->down_len && s->down_sent + 1 + s->down_buf[s->down_sent] <= down_max &&
           (!au_prot_frame(s->down_buf + s->down_sent) || (!hold && (s->au_on || !s->au_dev_keyed))))
      s->down_sent = (uint8_t)(s->down_sent + 1 + s->down_buf[s->down_sent]);
  if (s->down_sent) {
    p[2] |= DML_F_DOWN;
    int prot = 0;
    for (int k = 0; k < s->down_sent; k += 1 + s->down_buf[k]) prot |= au_prot_frame(s->down_buf + k);
    /* tagged: what changes the device for good, and everything while a new key waits for the device's 'N' (a tag
       under it is what makes the device take the key) */
    if (s->au_on && (prot || s->au_kx >= 3)) {              /* [13][DML_AUTH][ctr][tag] first */
      if (!s->au_bctr) s->au_bctr = ++s->au_ctr;
      p[len] = OHAUTH_FRAME_LEN; p[len + 1] = DML_AUTH; memcpy(p + len + 2, &s->au_bctr, 4);
      ohauth_poll_tag(s->au_key, s->au_nonce, s->au_bctr, i, s->down_buf, s->down_sent, p + len + 6);
      len += 1 + OHAUTH_FRAME_LEN;
    }
    memcpy(p + len, s->down_buf, s->down_sent); len += s->down_sent;
  }
  b[0] = (uint8_t)len;
  s->polls++;
  const int hop = ch == cur_ch ? hop_of(ch) : -1;           /* (cur_ch is always a hop channel: -1 only for a ghost) */
  if (hop >= 0) chs[hop].polls++;
  else ghost_polls++;                                       /* ghost polls stay out of the channel statistics */
  return hop;
}
static void answer_take(slot_t *s, uint8_t i, const uint8_t *r, int n, uint8_t rd, int now);
static void answer_state(slot_t *s, uint8_t i, const uint8_t *r, uint8_t rd);
/* The end of slot i's exchange: n bytes received in b (or the receive error; -3 is a CRC error), hop from
   poll_build. Counts a POLL that got no valid answer, or takes the answer. 1: it answered. */
static int poll_end(slot_t *s, uint8_t i, const uint8_t *b, int n, int hop)
{
  if (test_drop_pct && n > 0) {                             /* test: lost as if in the air (the device resends); */
    test_rng = test_rng * 1664525u + 1013904223u;           /* here, so every timing mode's POLLs take it */
    if ((test_rng >> 16) % 100u < test_drop_pct) n = -2;
  }
  const uint8_t *r = b + 1;
  if (n < DML_RESP_HDR || r[0] != DML_RESP || r[1] != i) {
    if (n == -3) s->crc_err++; else s->timeouts++;
    if (hop >= 0) chs[hop].lost++;
    if (s->active && ms_ticks - s->last_resp_ms > 1000) s->active = 0;
    if (s->g_miss < 0xFFFF) s->g_miss++;
#if BOARD_HAS_ANTSW
    antsel_done(&ant_sl[i], &ant_p, 0, 0);                  /* (a CRC error too: nothing usable came) */
#endif
    return 0;
  }
  if (hop < 0) ghost_ok++;
#if BOARD_HAS_ANTSW
  antsel_done(&ant_sl[i], &ant_p, 1, (uint8_t)NRF_RADIO->RSSISAMPLE);
#endif
  answer_take(s, i, r, n, (uint8_t)NRF_RADIO->RSSISAMPLE, 1);
  return 1;
}
static int poll_slot(slot_t *s, uint8_t i, uint8_t ch, uint32_t t_tx)   /* 1: it answered; ch: cur_ch, or a ghost-follow channel */
{
  while (decode_step(s)) {}                                 /* its last answer first: the ack is for it */
  const int hop = poll_build(s, pkt_tx, i, ch, 255);
  s->poll_t = t_tx;
  int n = txrx(ch, net_base, (uint8_t)(DML_SLOT_PREFIX + i), 400, NULL);
  return poll_end(s, i, pkt_rx, n, hop);
}
/* Takes a valid answer (type and slot already checked) from slot i, heard directly or relayed by a repeater.
   rd: its signal here in -dBm, 0 if relayed. now: it answers this cycle's POLL (a repeater can also relay one
   from the cycle before, which only fills the gap in the sequence: the device's hop timing, telemetry and
   downlink ack are newer than it). */
static void answer_take(slot_t *s, uint8_t i, const uint8_t *r, int n, uint8_t rd, int now)
{
  if (now) answer_state(s, i, r, rd);
  uint8_t seq = r[2] & DML_F_SEQ_MASK;
  if (seq != ((s->last_seq + 1) & DML_F_SEQ_MASK)) {                          /* duplicate / out of order */
    if (!s->held && seq == ((s->last_seq + 2) & DML_F_SEQ_MASK) && n - DML_RESP_HDR <= DML_MAXLEN) {   /* the one after a lost one */
      s->held = 1; s->held_seq = seq; s->held_n = (uint8_t)(n - DML_RESP_HDR); s->held_set++;
      memcpy(s->held_buf, r + DML_RESP_HDR, s->held_n);
      s->dup_run = 0;
      return;
    }
    s->dup++;
    /* Go-back gives one or two of these in a row. A long run means the radio is repeating a seq we
       already accepted and cannot hear which one we want - a POLL whose ack bits were corrupted but
       whose CRC passed, and whose answer was lost (issue #130). Nothing we send can break that, so
       leave the slot alone for longer than the radio's 1 s "dongle gone" timeout: it rejoins, which
       resets the sequence on both sides. DUP_RUN_LIMIT is well above any loss burst: a lost answer
       is a timeout, not a dup. */
    if (++s->dup_run >= DUP_RUN_LIMIT) { s->dup_run = 0; slot_skip(s); }
    return;
  }
  s->dup_run = 0;
  s->last_seq = seq;
  s->air_bytes += (uint32_t)(n - DML_RESP_HDR);
  sizing_answer(&sizing, i, n, r[2], s->check, plan_n);   /* radios with the CRC-8 set the "more" flag too */
  /* Kept and decoded while the radio is busy with the next exchange (decode_some): decoding here took
     ~320 us of each ~870 us exchange (up to 720) with the radio idle, every slot waiting on it. */
  s->rx_t = us_now();
  memcpy(s->pend, r + DML_RESP_HDR, (size_t)(n - DML_RESP_HDR));
  s->pend_n = (uint8_t)(n - DML_RESP_HDR); s->pend_k = 0;
  if (s->held) {
    if (s->held_seq == ((seq + 1) & DML_F_SEQ_MASK)) {      /* the lost one came: it, then the kept one, in order */
      while (decode_step(s)) {}
      s->last_seq = s->held_seq; s->air_bytes += s->held_n; s->held_used++;
      memcpy(s->pend, s->held_buf, s->held_n);
      s->pend_n = s->held_n; s->pend_k = 0;
    }
    s->held = 0;                                           /* (otherwise stale: the radio went back further) */
  }
  if (!defer_decode) while (decode_step(s)) {}
}
/* What an answer to this cycle's POLL says about the device: it's there, its hop timing, signal, telemetry,
   and whether it has the downlink in flight. */
static void answer_state(slot_t *s, uint8_t i, const uint8_t *r, uint8_t rd)
{
  s->resp_ok++;
  s->g_t[1] = s->g_t[0]; s->g_cyc[1] = s->g_cyc[0]; s->g_mask[1] = s->g_mask[0];
  s->g_per[1] = s->g_have ? s->g_per[0] : 0;               /* 0: no earlier record */
  s->g_t[0] = s->poll_t; s->g_cyc[0] = cycle; s->g_mask[0] = next_mask;
  s->g_per[0] = (uint16_t)(period_us / 50 * 50); s->g_have = 1;   /* what the device keeps of p[6] */
  s->g_miss = 0;
  if (i == guest_slot) guest_answered = 1;
  if (pend_ent >= 0 && i == pend_slot) {                   /* the spare answered: the slot is its own now */
    bind(pend_ent, i); pend_ent = -1; pend_slot = 0xFF; pairs_dirty = 1;
  }
  s->active = 1; s->last_resp_ms = ms_ticks;
  if (i == just_paired_slot) just_paired_slot = 0xFF;     /* it joined: its pairing is over, the next one needs pairing open */
  s->rssi_last_t = r[3];
  if (rd) {
    s->rssi_last_d = rd;
    if (!s->rssi_min_d || rd < s->rssi_min_d) s->rssi_min_d = rd;   /* strongest (smallest -dBm) */
    if (rd > s->rssi_max_d) s->rssi_max_d = rd;                      /* weakest */
    s->rssi_d16 = s->rssi_d16 ? s->rssi_d16 - s->rssi_d16 / 16 + rd : (uint32_t)rd * 16;
  }
  s->rssi_t16 = s->rssi_t16 ? s->rssi_t16 - s->rssi_t16 / 16 + r[3] : (uint32_t)r[3] * 16;
  if (s->have_tel) { s->t_missed += (uint8_t)(r[4] - s->last_missed); s->t_crc += (uint8_t)(r[5] - s->last_crc); }
  s->last_missed = r[4]; s->last_crc = r[5]; s->have_tel = 1;
  uint8_t dack = (r[2] & DML_F_DSEQ) ? 1 : 0;
  if (s->down_sent) {
    if (dack == s->dseq) {                                  /* acked: drop the sent bytes, keep what was queued since */
      const uint8_t *from = s->down_buf + s->down_sent;
      const int left = s->down_len - s->down_sent;
      for (int k = 0; k < left; k++) s->down_buf[k] = from[k];   /* (memmove would add 52 B of libc) */
      if (s->au_w_end) {                                    /* the key went over: tagged from now on (au_tick confirms) */
        if (s->au_w_end <= s->down_sent) { s->au_w_end = 0; memcpy(s->au_key, s->au_pkey, 16); s->au_on = 1; s->au_kx = 3; }
        else s->au_w_end = (int16_t)(s->au_w_end - s->down_sent);
      }
      s->down_len = (uint8_t)left; s->down_sent = 0; s->dseq ^= 1; s->au_bctr = 0;
    } else s->down_resends++;
  }
}

/* ---------------- timing mode 3 (cmd 0x2D): compare-started POLLs ----------------
   The same schedule as mode 1, but the hardware starts each POLL: TIMER3 COMPARE[1] triggers TXEN through
   PPI, and a one-shot PPI link (DISABLED -> RXEN) switches the radio to receive the answer into the same
   buffer. The CPU has no deadline inside an exchange, so it can serve USB while one is on the air. */
static GRP_D uint8_t tmode = 3, tmode_req = 3;
#define HX_RAMP_US       40u           /* radio ramp-up, TXEN to TXREADY (fast mode) */
#define HX_ARM_MIN_US    10            /* a start closer than this is done by software */
#define HX_DOWN_MAX      64            /* max downlink bytes per POLL (one air-update block) */
#define HX_PREP_US       30u           /* after an exchange: take the answer, set up the next */
static uint8_t hx_buf[2 + DML_MAXLEN];
static GRP_D uint32_t hx_usb_cost = 100;    /* recent worst idle_hook() (USB) pass, us; decays */
static GRP_M uint32_t ex_t_tx;              /* TXREADY time of the last exchange (start + ramp-up) */

/* Prepares one exchange (address and channel already set): send pkt, then receive the answer into it. */
static void hx_setup(const uint8_t *pkt)
{
  NRF_RADIO->PACKETPTR = (uint32_t)pkt;
  NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk | RADIO_SHORTS_ADDRESS_RSSISTART_Msk;
  /* the events hx_txrx reads (DISABLED is cleared where an exchange ends; a main never reads END or READY) */
  NRF_RADIO->EVENTS_ADDRESS = 0; NRF_RADIO->EVENTS_TXREADY = 0; NRF_RADIO->EVENTS_RXREADY = 0;
  NRF_RADIO->EVENTS_CRCOK = 0; NRF_RADIO->EVENTS_CRCERROR = 0;
  fem_off();
  NRF_PPI->TASKS_CHG[HX_GROUP].EN = 1;                     /* arm the turnaround: DISABLED -> RXEN, once */
  NRF_TIMER3->EVENTS_COMPARE[CC_LAUNCH] = 0;
}
/* Starts the prepared exchange at target through the compare, or from software right away when it isn't
   timed or target is too close. Call with interrupts off. Returns the start time. */
static uint32_t hx_launch(uint32_t target, int timed)
{
  if (timed && (int32_t)(target - us_time()) >= HX_ARM_MIN_US) {
    NRF_TIMER3->CC[CC_LAUNCH] = target;
    NRF_PPI->CHENSET = 1u << PPI_LAUNCH;
    if ((int32_t)(target - us_time()) > 0) return target;   /* still ahead of the timer: the compare will fire */
  }
  NRF_PPI->CHENCLR = 1u << PPI_LAUNCH;
  const uint32_t tstart = us_time();
  if (NRF_RADIO->STATE == RADIO_STATE_STATE_Disabled && !NRF_TIMER3->EVENTS_COMPARE[CC_LAUNCH]) {
    fem_tx(); NRF_RADIO->TASKS_TXEN = 1;                   /* the compare didn't fire: start now */
  }
  return tstart;
}
/* Serves USB and decodes frames while an exchange is on the air, if there's time before the next start
   (next_t; 0: no next start). s: the slot whose frames are decoded first. */
static void hx_service(uint32_t now, uint32_t next_t, slot_t *s)
{
  const int32_t left = next_t ? (int32_t)(next_t - now) : 0x7FFFFFFF;
  if (idle_hook && left > (int32_t)(hx_usb_cost + HX_PREP_US)) {
    idle_hook();
    const uint32_t d = us_time() - now;
    if (d > hx_usb_cost) hx_usb_cost = d > 200 ? 200 : d;   /* longer: a flash write or enumeration */
  }
  /* a frame takes up to ~100 us */
  if ((int32_t)(next_t ? next_t - us_time() : 0x7FFFFFFF) > (int32_t)(100u + HX_PREP_US))
    if (!(s && decode_step(s))) decode_some();
}
/* Sends hx_buf at target, then receives one answer into hx_buf, serving USB while it waits. Returns the
   answer's length, -1 for no answer, -3 for a CRC error. */
static int hx_txrx(uint8_t ch, uint32_t base, uint8_t prefix, uint32_t target, int timed, uint32_t next_t,
                   uint32_t wait_us, slot_t *s)
{
  const uint8_t plen = hx_buf[0];
  NRF_RADIO->FREQUENCY = ch;
  NRF_RADIO->BASE0 = base; NRF_RADIO->PREFIX0 = prefix;
  NRF_RADIO->TXADDRESS = 0; NRF_RADIO->RXADDRESSES = 1;
  hx_setup(hx_buf);
  __disable_irq();
  const uint32_t tstart = hx_launch(target, timed);
  __enable_irq();
  uint32_t t_rx = 0;
  int r, rx = 0;
  for (;;) {
    /* received; the END -> DISABLE short stops the radio */
    if (NRF_RADIO->EVENTS_CRCOK || NRF_RADIO->EVENTS_CRCERROR) {
      const uint32_t t = us_time();
      while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled && us_time() - t < 20) {}
      r = NRF_RADIO->EVENTS_CRCOK ? hx_buf[0] : -3;
      break;
    }
    const uint32_t now2 = us_time();
    /* The answer has begun: an ADDRESS after the receiver came up. (The POLL's own ADDRESS is at start + 64 us,
       so one after start + 150 us is the answer's.) */
    if (!rx && NRF_RADIO->EVENTS_RXREADY && NRF_RADIO->EVENTS_ADDRESS &&
        (int32_t)(NRF_TIMER3->CC[CC_ADDR] - (tstart + 150u)) > 0) { rx = 1; t_rx = NRF_TIMER3->CC[CC_ADDR]; }
    if (rx ? (int32_t)(now2 - t_rx) > 1600 : (int32_t)(now2 - (tstart + HX_RAMP_US + 4u * (9u + plen) + 4u + wait_us)) > 0) {
      radio_off(); r = -1; break;
    }
    hx_service(now2, next_t, s);
  }
  NRF_PPI->CHENCLR = 1u << PPI_LAUNCH;                      /* disarm after every exchange */
  NRF_PPI->TASKS_CHG[HX_GROUP].DIS = 1;
  NRF_RADIO->SHORTS = 0; NRF_RADIO->EVENTS_DISABLED = 0;
  fem_off();
  ex_t_tx = NRF_RADIO->EVENTS_TXREADY ? NRF_TIMER3->CC[CC_TXRDY] : tstart + HX_RAMP_US;
  return r;
}
/* poll_slot() for timing mode 3. Differences: at most HX_DOWN_MAX downlink bytes per POLL, and the slot's
   previous answer is decoded while the exchange is on the air instead of before it. */
/* Index-family radios can get POLLs with a 16-bit preamble (DML_TST_LONG_PRE; off by default, as in 1.0.5): at the edge of range ~4 points less loss (64 -> 60 %),
   the same up close. Either side receives both lengths, so an older radio or a repeater listening in is fine. */
static uint8_t tst_flags;                     /* testing switches (cmd 0x4B, DML_TST_*): RAM only */
static void radio_pre(int p16)
{
  NRF_RADIO->PCNF0 = (8 << RADIO_PCNF0_LFLEN_Pos) |
                     ((p16 ? RADIO_PCNF0_PLEN_16bit : RADIO_PCNF0_PLEN_8bit) << RADIO_PCNF0_PLEN_Pos);
}
static int poll_slot_hw(slot_t *s, uint8_t i, uint8_t ch, uint32_t target, int timed, uint32_t next_t)
{
  const int hop = poll_build(s, hx_buf, i, ch, HX_DOWN_MAX);
  const int p16 = pairs.radio[i] >> 24 == 0x6Au && (tst_flags & DML_TST_LONG_PRE);   /* (off by default, as in 1.0.5) */
  if (p16) radio_pre(1);
  int n = hx_txrx(ch, net_base, (uint8_t)(DML_SLOT_PREFIX + i), target, timed, next_t, 400, s);
  if (p16) radio_pre(0);
  s->poll_t = ex_t_tx - HX_RAMP_US;
  while (decode_step(s)) {}                                 /* its previous answer first (usually done by now) */
  return poll_end(s, i, hx_buf, n, hop);
}
/* One POLL in the timing mode in use: poll_slot_hw(), or poll_slot() at once (t: the time now). Not inlined:
   it has two callers. */
static __attribute__((noinline)) int poll_one(uint8_t i, uint8_t ch, uint32_t t, int timed, uint32_t next_t)
{
  slot_t *s = &sl[i]; KEEP_PTR(s);
#if BOARD_HAS_ANTSW
  /* The last exchange is over (the radio is disabled), this one isn't armed yet: TXEN, by software or by the
     compare, comes after the switch has settled. A retry after a miss (the re-poll of cmd 0x2F too) goes out on
     the other antenna. */
  ant_set(antsel_pick(&ant_sl[i], &ant_p));
#endif
  return tmode == 3 ? poll_slot_hw(s, i, ch, t, timed, next_t) : poll_slot(s, i, ch, t);
}

/* ---------------- test load (0x2B) ---------------- */
/* Filler 'Z' frames queued for USB as if devices sent them, at load_kbps kB/s on each slot in load_mask
   (empty slots too): the dongle's queues, USB and the host's reader carry them like data (the driver
   skips them), so a busy eight-device dongle can be tried with a few real devices. Off by default. */
static uint8_t load_mask, load_kbps;
static uint32_t load_at;
static void load_tick(void)
{
  STALL_MARK(SM_LOAD);
  const uint32_t now = ms_ticks, dt = now - load_at;
  load_at = now;
  if (!load_mask || !load_kbps || dt > 100) return;
  static uint8_t z[40] = { 'Z' };
  for (int i = 0; i < DML_SLOTS; i++) {
    if (!((load_mask >> i) & 1)) continue;
    slot_t *s = &sl[i];
    s->load_budget += (uint32_t)load_kbps * dt;                 /* kB/s x ms = bytes */
    while (s->load_budget >= sizeof z) {
      s->load_budget -= sizeof z;
      z[1]++;
      if (upq_push(s, z, sizeof z)) s->load_bytes += sizeof z;
    }
  }
}

/* ---------------- joining ---------------- */
/* Late answers (Index-family radios 0x6A000029+, air 'A'): the radio builds its answer just before the POLL it
   expects instead of right after the last one, so the answer carries newer data, by up to a cycle. A POLL that
   comes earlier than it expected gets no answer (a lost exchange). Measured with 6 devices: at ~5 ms cycles they
   cost clean devices 1-1.5 points of loss and saved no delay; at ~9 ms about even, the worst delays a little
   better. So the dongle turns them on only while cycles are long, and off otherwise (radios boot with them on).
   HTC radios keep theirs off (it cost them 4-5 points). */
#define LATE_ON_US     8000u           /* on from this cycle length */
#define LATE_OFF_US    7000u           /* off below this one */
#define LATE_HOLD_MS   2000u           /* past a threshold this long before switching */
#define LATE_RETRY_MS  500u            /* no reply from the radio: sent again */
/* Low latency (cmd 0x4A, kept in flash): radios from these versions keep a shorter backlog when it's on and
   answers are lost (radio main.c lat_level), dropping frames instead of delivering them late. Sent alongside the
   late-answers switch, and again to a radio that rejoins. */
#define LAT_RADIO_IDX  0x6A000035u
#define LAT_RADIO_HTC  0x0A000028u
#define TST_RADIO_IDX  0x6A000036u               /* radios that take the testing switches (air 'q') */
#define TST_RADIO_HTC  0x0A000029u
/* In RAM at once; into flash (pairs.r.flags) only once no device is connected, as the repeater mask: a page erase
   stops the CPU long enough for connected devices to lose the hopping. 0xFF: not loaded yet. */
static uint8_t lat_level = 0xFF;
static void lat_save(void)
{
  if (lat_level > 1) return;
  const uint8_t f = (uint8_t)((pairs.r.flags & ~ROLE_F_LAT_MASK) | lat_level << ROLE_F_LAT_SHIFT);
  if (f != pairs.r.flags) { pairs.r.flags = f; pairs_save(); }
}
static uint32_t plan;                        /* (the cycle's planned slots, below) */
static uint8_t late_want;                    /* late answers on (1) or off (0) for every Index-family radio */
static uint32_t late_cross_ms;               /* when the cycle went past the threshold to switch (0: it hasn't) */
static int down_push(slot_t *s, const uint8_t *f, uint8_t n)   /* a downlink frame of the dongle's own */
{
  if (s->down_len + 1u + n > sizeof s->down_buf) return 0;
  s->down_buf[s->down_len++] = n; memcpy(s->down_buf + s->down_len, f, n); s->down_len += n;
  return 1;
}
/* The guest: turned off once it answers; gone (or GUEST_MAX_MS on), its slot is its own device's again. */
static void guest_tick(void)
{
  STALL_MARK(SM_GUEST);
  if (!guest_on()) return;
  slot_t *s = &sl[guest_slot];
  if (guest_answered && !guest_off_sent) {
    if (down_push(s, power_off, sizeof power_off)) guest_off_sent = 1;
  }
  if ((guest_off_sent && !s->active) || ms_ticks - guest_ms > GUEST_MAX_MS) {
    if (s->active) slot_skip(s);                            /* still on: dropped all the same */
    guest_slot = 0xFF; guest_answered = guest_off_sent = 0;
  }
}
/* Once a cycle: decides from the cycle's length (forbid: off regardless) and tells the planned slots' radios. */
static void late_tick(uint32_t period, int forbid)
{
  /* Low latency takes the loss for the fresher data: late answers always. */
  const uint32_t on_us = lat_level == 1 ? 0u : LATE_ON_US;
  const uint32_t off_us = lat_level == 1 ? 0u : LATE_OFF_US;
  const int want = forbid ? 0 : late_want ? period >= off_us : period >= on_us;
  if (want == late_want) late_cross_ms = 0;
  else if (forbid) { late_want = 0; late_cross_ms = 0; }
  else if (!late_cross_ms) late_cross_ms = ms_ticks | 1u;
  else if (ms_ticks - late_cross_ms >= LATE_HOLD_MS || lat_level == 1) { late_want = (uint8_t)want; late_cross_ms = 0; }
  for (uint8_t k = 0; k < DML_SLOTS; k++) {
    slot_t *s = &sl[k];
    if (!((plan >> k) & 1) || !s->active || slot_skipping(s)) continue;
    const uint32_t v = pairs.radio[k];
    if (!v) {                                               /* not known (no driver asked): ask it once */
      static const uint8_t ask[2] = { DML_AIR_UPD, 'X' };
      if (!s->ver_asked && down_push(s, ask, 2)) s->ver_asked = 1;
      continue;
    }
    if (v >= (v >> 24 == 0x6Au ? LAT_RADIO_IDX : LAT_RADIO_HTC) && s->lat_state != lat_level &&
        (!s->lat_ask_ms || ms_ticks - s->lat_ask_ms >= LATE_RETRY_MS)) {
      const uint8_t q[3] = { DML_AIR_UPD, 'Q', lat_level };
      if (down_push(s, q, 3)) s->lat_ask_ms = ms_ticks | 1u;
    }
    uint8_t tw = tst_flags & DML_TST_RADIO;
    if (tst_dcdc[k]) tw = (uint8_t)(tst_dcdc[k] == 2 ? tw | DML_TST_DCDC : tw & ~DML_TST_DCDC);
    if (v >= (v >> 24 == 0x6Au ? TST_RADIO_IDX : TST_RADIO_HTC) && s->tst_state != (tw & s->tst_mask) &&
        (!s->tst_ask_ms || ms_ticks - s->tst_ask_ms >= LATE_RETRY_MS)) {
      const uint8_t q[3] = { DML_AIR_UPD, 'q', tw };
      if (down_push(s, q, 3)) s->tst_ask_ms = ms_ticks | 1u;
    }
    if (v >> 24 != 0x6Au || v < 0x6A000029u || s->late_state == late_want) continue;
    if (s->late_ask_ms && ms_ticks - s->late_ask_ms < LATE_RETRY_MS) continue;
    const uint8_t a[3] = { DML_AIR_UPD, 'A', late_want };
    if (down_push(s, a, 3)) s->late_ask_ms = ms_ticks | 1u;
  }
}

/* An unpaired slot isn't polled, so it never timed out: it stayed active, its old device's key and signal shown
   on an empty slot. */
static void forget_slot_state(int k)
{
  sl[k].active = 0;
  sl[k].au_have = 0; sl[k].au_on = 0; sl[k].au_dev_keyed = 0; sl[k].au_kx = 0; sl[k].au_proved = 0;
}
static void slot_reset(uint8_t i)
{
  slot_t *s = &sl[i];
  s->last_seq = 7; s->dseq = 0; s->down_len = 0; s->have_tel = 0;
  s->dup_run = 0; s->skip_until = 0; s->join_ms = ms_ticks;
  dmc_reset(&s->codec);
  s->codec.check = s->check;
  dmp_reset(&s->lh2p);
  s->in_batch = 0;
  memset(s->ident, 0, sizeof s->ident);
  s->up_head = s->up_tail; s->frag_left = 0; s->pk_rest = 0; s->down_sent = 0;
  s->pend_n = s->pend_k = 0;                               /* the old device's answer isn't for the new codec */
  s->held = 0;
  s->late_state = 0xFF; s->ver_asked = 0; s->late_ask_ms = 0;   /* told again: a radio that rebooted has them on */
  s->lat_state = 0xFF; s->lat_ask_ms = 0;                  /* (a joining radio is back at off) */
  s->tst_state = 0xFF; s->tst_mask = 0xFF; s->tst_ask_ms = 0;
  s->g_have = 0; s->g_miss = 0; s->g_per[1] = 0;           /* joined afresh from a beacon: no old hop state */
  s->au_have = 0; s->au_on = 0; s->au_dev_keyed = 0; s->au_kx = 0; s->au_n_due = 0;   /* a new session */
  s->au_ctr = 0; s->au_bctr = 0; s->au_w_end = 0; s->au_pend = 0; s->au_proved = 0; s->au_wait = 0;
  rebase_slots &= (uint16_t)~(1u << i);
#if BOARD_HAS_ANTSW
  antsel_reset(&ant_sl[i]);                                 /* maybe somewhere else now: learnt afresh */
#endif
  s->active = 1; s->last_resp_ms = ms_ticks;               /* poll it right away */
}
static uint32_t t_c;                                       /* current cycle start */
/* The slots polled this cycle: paired and connected. A paired device that's off costs no airtime;
   when it comes back it rejoins through the join beacons (its slot_reset puts it back in). */
static uint32_t plan;
static GRP_M uint16_t ru_worst_pm;   /* the worst device loss as the main alone, per mille (~2 s, ru_tick) */
static uint8_t sat_on_b, ru_on_b;    /* for the beacon: repeaters in use, relaying now */
/* Every dongle is a normal one (a main) until it hears a main with devices connected while it has none of its
   own: then it's a repeater on its own (auto_rep, RAM only: it starts as a dongle again after a reset).
   Back to a dongle after AUTO_ALONE_MS without hearing such a main, when pairing starts, or when one of its own
   devices answers the short JOIN beacon it keeps sending (every AUTO_OWN_JOIN_MS). Two dongles without devices
   both stay dongles: a main without devices doesn't count. A repeater set by hand (0x3F) stays one. */
#define AUTO_ALONE_MS     15000u
#define AUTO_LISTEN_EVERY 1000u      /* a main without devices listens for others this often... */
#define AUTO_LISTEN_US    22000u     /* ...this long: beacons are 20 ms apart */
#define AUTO_OWN_JOIN_MS  100u
/* A dongle that had a device of its own this recently stays a dongle. Without it, a device that lost a few
   answers (both dongles still hopping on the same channels, the host's channel split not made yet) left it with
   none connected for a moment: it became a repeater, dropped the device altogether, the device's next JOIN
   answer made it a dongle again, and so on, every few seconds, with heavy loss on both dongles. */
#define AUTO_IDLE_MS      30000u
static GRP_M uint8_t auto_rep;
static GRP_M uint32_t auto_listen_ms, auto_busy_ms, auto_own_ms, own_dev_ms;
/* With n devices of its own connected: may it listen for a busy main now, to become a repeater? */
static int auto_may_listen(int n)
{
  if (n) own_dev_ms = ms_ticks;
  return !n && !pairs.r.role && !(pairs.r.flags & ROLE_F_NO_AUTO) && ms_ticks >= pairing_until_ms &&
         (ms_ticks - own_dev_ms >= AUTO_IDLE_MS || !pairs.used) &&   /* nothing paired: nothing to wait for */
         ms_ticks - auto_listen_ms >= AUTO_LISTEN_EVERY;
}
/* ---- dongles in step (0x0035) ----
   Dongles side by side deafen each other: one's POLL, centimetres away, swamps the other's receiver while it
   listens for a far device's answer, on any channel (measured: a second dongle on the other 8 channels doubled
   a dongle's loss; with Holyiot amplifiers 2-5% became 20-30%). So dongles that hear each other run in step:
   the same cycle start, slot length and slot count, so every one sends its POLLs at the same moments and listens
   at the same moments. The one with the lowest net base leads; the others follow its beacon.
     Leader: a fixed cycle (count x slot + the 700 us join window, every cycle), its beacon every SYNC_EVERY
       cycles at the window's start, listening for the others' beacons in the window of the cycles between.
     Follower: takes count and slot from the leader's beacon, and its cycle start from the beacon's time
       (address capture), corrected every SYNC_EVERY cycles; its own beacon on its rank's turn (sy_turn: up to SYNC_EVERY in step).
   Dongles find each other with a 22 ms listen every SYNC_DISCOVER_MS while on their own. While a dongle uses
   repeaters it runs on its own (their NEEDs move its cycle). */
#define TX_ADDR_US     64u             /* TXEN to the packet's ADDRESS: 40 ramp-up + 24 */
/* One probe before JOIN: 60 us tail, 172 us NEED (10 wanted), 300 us for a 31-byte SREP with
   turnaround and processing, 60 us for a late setup (including 20 us to arm), and 560 us for
   a POLL that ran past its slot. need_round still skips a probe if the last answer runs too late. */
#define SAT_PROBE_US  1152u
#define SYNC_EVERY       8u
#define SYNC_DISCOVER_MS 5000u
#define SYNC_RECOVER_MISSES 2u                 /* leader JOINs missed in a row before the spare tails listen too */
#define SYNC_RECOVER_LATE_MS (SYNC_RETRY_MS * 3u / 4u)   /* 375 ms without one: the retry scan is near */
#define SYNC_RECOVER_EARLY_US 700u             /* a late recovery listen opens this long before the tail, not 200 us */
#define SYNC_RECOVER_MIN_US 300u               /* a JOIN needs this: 40 us ramp, 180 us on the air, and margin */
#define SYNC_RETRY_MS     500u
#define SYNC_LISTEN_US   22000u
#define SYNC_RX_GUARD_US   1000u                 /* radio ramp, JOIN airtime and transmit lag */
#define SYNC_PERIOD_GROWTH_US 400u               /* per-cycle growth allowed for in a recovery scan */
#define SYNC_RECOVER_MAX_US (SYNC_EVERY * PERIOD_MAX_US + SYNC_RX_GUARD_US)
#define SYNC_PEER_MS     6000u                 /* a dongle not heard this long is gone */
#define SYNC_LOST_MS     2000u                 /* a follower without its leader's beacon this long: on its own */
#define SYNC_PEERS       ((int)SYNC_EVERY - 1)
enum { SY_ALONE, SY_LEAD, SY_FOLLOW };
static GRP_M struct { uint32_t base, ms; uint8_t slot8, n, flags, r8; } sy_peer[SYNC_PEERS];
static GRP_M uint8_t sy_mode, sy_cnt, sy_rank, sy_slot8, sy_n, sy_anchor_new, sy_d, sy_my_beacon;
static GRP_M uint32_t sy_root, sy_root_ms, sy_disc_ms, sy_anchor, sy_tail, sy_hits, sy_lost, sy_lost_ms;
static GRP_M int32_t sy_err;                   /* the last error found against the leader, us */
static GRP_M uint16_t sy_need_slot;            /* the slot length this dongle needs alone */
static GRP_M uint8_t sy_need_n;
static GRP_M uint8_t sy_next_slot8, sy_next_n;
/* Repeaters in step too: every cycle has the same room for NEEDs and SREPs (the most any of them needs), between
   the slots and the join window. A repeater follows its main, so it's in step with all of them. */
static GRP_M uint8_t sy_r8, sy_next_r8, sy_need_r8;
static GRP_M uint8_t sy_off;                   /* cmd 0x44 [1][1]: never in step (RAM only, for tests) */   /* leader: the shared cycle its next beacon announces */
static uint32_t sy_period(void) { return (uint32_t)(sy_n ? sy_n : 1) * sy_slot8 * 8u + sy_r8 * 8u + 700u; }
/* More devices of its own than the shared count (sy_n): a follower that just took a leader's tuple (the leader learns
   its count only from its JOIN), or a leader that gained one until its next count-0 beacon. Its POLLs then ran past
   the fixed period every cycle and each cycle restarted ("fell behind"): ~260 a second with 8 devices behind a
   newly promoted leader's 472 us x 1, its listens off the leader's grid, for seconds. Now it polls sy_n of them a
   cycle, in turn, and stays on the grid; its beacon still carries the whole count, so the leader grows the tuple. */
static GRP_M uint8_t sy_trim_rr;
static GRP_M uint32_t sy_trims;                /* cycles polled short that way (cmd 0x44 [34]) */

/* Probe on an occasional own beacon turn, even when no other follower is known.
   The first turn is staggered by base. Then the gaps encode two base bits each,
   with a unique 4-turn gap between repeats, so equal initial phases cannot lock. */
static GRP_M uint8_t sy_probe_left, sy_probe_shift, sy_sibling_rx;
static int sy_probe(void)
{
  if (!sy_probe_left) sy_probe_left = (uint8_t)(1u + ((net_base ^ (net_base >> 1)) & 3u));
  if (--sy_probe_left) return 0;
  if (sy_probe_shift == 32u) { sy_probe_left = 4; sy_probe_shift = 0; }
  else {
    sy_probe_left = (uint8_t)(5u + ((net_base >> sy_probe_shift) & 3u));
    sy_probe_shift += 2;
  }
  return 1;
}

enum { SY_RX_NONE, SY_RX_SYNC, SY_RX_SIBLING, SY_RX_RECOVER };
/* Beacon turns: the leader on count 0, followers 1-3 on the even counts (2 4 6) and 4-7 on the odd ones (1 3 5 7).
   Up to 4 in step the odd counts stay quiet (the tails a follower's recovery listens use); the 5th to 8th take them. */
static unsigned sy_turn(unsigned rank) { return rank < 4u ? 2u * rank : 2u * (rank - 4u) + 1u; }
static unsigned sy_turn_rank(unsigned cnt) { return cnt & 1u ? 4u + cnt / 2u : cnt / 2u; }
static void sy_schedule(int *beacon, int *listen)
{
  STALL_MARK(SM_SYNC);
  *beacon = sy_cnt == sy_turn(sy_rank) && (sy_mode != SY_FOLLOW || !sy_probe());
  *listen = SY_RX_NONE;
  if (*beacon) return;
  if (sy_mode == SY_LEAD || sy_cnt == 0) *listen = SY_RX_SYNC;
  else if (sy_turn_rank(sy_cnt) <= sy_rank) *listen = SY_RX_SIBLING;   /* a lower follower's turn (its own: a probe) */
}

/* A JOIN heard from another dongle (p: its frame, n its length, ta: its address time). */
static GRP_M uint32_t sy_root_heard;
static GRP_M uint8_t sy_root_misses;
static uint32_t sy_hits0(void) { return sy_root_heard; }
static void sy_heard(const uint8_t *p, int n, uint32_t ta)
{
  uint32_t nb; memcpy(&nb, p + 1, 4);
  if (nb != net_base && n >= 15 && p[14] < DML_SLOTS) other_assign(p + 6);
  if (nb == net_base || n < DML_JOIN_LEN_S) return;       /* (an older dongle: not in step) */
  /* A sibling turn takes only the followers below it. With the leader's JOINs missed it takes the leader's
     too: after a missed change of period its beacon can sit on a turn that never listened for it. */
  if (sy_sibling_rx && (!(p[30] & DML_SYNC_F_FOLLOW) || nb <= sy_root || nb >= net_base) &&
      (nb != sy_root || sy_root_misses < SYNC_RECOVER_MISSES)) return;
  int k = -1, old = 0;
  for (int i = 0; i < SYNC_PEERS; i++) if (sy_peer[i].base == nb) k = i;
  if (k < 0) for (int i = 0; i < SYNC_PEERS; i++)
    if (!sy_peer[i].base || ms_ticks - sy_peer[i].ms > SYNC_PEER_MS) { k = i; break; }
  if (k < 0) for (int i = 1; i < SYNC_PEERS; i++) if ((int32_t)(sy_peer[i].ms - sy_peer[old].ms) < 0) old = i;
  if (k < 0) k = old;
  sy_peer[k].base = nb; sy_peer[k].ms = ms_ticks; sy_peer[k].slot8 = p[28]; sy_peer[k].n = p[29]; sy_peer[k].flags = p[30];
  sy_peer[k].r8 = p[34];
  /* the leader's beacon: its next cycle starts 700 us after the beacon's start (its address - TX_ADDR_US - its
     own lag, p[33]) */
  if ((p[30] & DML_SYNC_F_LEAD) && nb < net_base && (sy_mode != SY_FOLLOW || nb == sy_root || nb < sy_root) && p[31] && p[32]) {
    if (nb != sy_root) sy_hits = 0;
    sy_root_heard++;
    sy_root_misses = 0;
    sy_root = nb; sy_root_ms = ms_ticks;
    sy_slot8 = p[31]; sy_n = p[32]; sy_r8 = p[35];
    sy_anchor = ta - TX_ADDR_US - p[33] + 700u;
    sy_anchor_new = 1;
    sy_mode = SY_FOLLOW;
  }
}
/* Listens on the join channel until `until` for other dongles' JOINs. */
static void sy_listen(uint32_t until, int service, int stop_on_root)
{
  const uint32_t heard = sy_hits0();
  radio_off();
#if BOARD_HAS_ANTSW
  ant_set(ant_join(&ant_listen_tog));
#endif
  NRF_RADIO->FREQUENCY = DML_JOIN_CHANNEL;
  NRF_RADIO->BASE0 = DML_JOIN_BASE; NRF_RADIO->PREFIX0 = DML_JOIN_PREFIX; NRF_RADIO->RXADDRESSES = 1;
  NRF_RADIO->PACKETPTR = (uint32_t)pkt_rx;
  NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk;
  NRF_RADIO->EVENTS_END = 0;
  fem_rx();
  NRF_RADIO->TASKS_RXEN = 1;
  while ((int32_t)(until - us_now()) > 0) {
    if (NRF_RADIO->EVENTS_END) {
      NRF_RADIO->EVENTS_END = 0;
      const uint32_t ta = NRF_TIMER3->CC[CC_ADDR];
      const uint8_t *p = pkt_rx + 1;
      const int n = pkt_rx[0] > DML_MAXLEN ? DML_MAXLEN : pkt_rx[0];
      if (NRF_RADIO->CRCSTATUS && n >= DML_JOIN_LEN && p[0] == DML_JOIN) {
        sy_heard(p, n, ta);
        if (stop_on_root && sy_hits0() != heard) break;
      }
      NRF_RADIO->TASKS_START = 1;
    }
    if (service && idle_hook) idle_hook();
  }
  radio_off();
}
/* The end of a cycle in step: the join window, the same for all of them (period_us: this cycle's length). */
static uint8_t sy_in;                          /* this cycle runs in step */
static GRP_M uint32_t sy_win, sy_win_ok, sy_behind;   /* windows listened in, the leader heard in them; restarts */
static void join_beacon(int timed);
static void sy_window(int beacon, int listen)
{
  sy_tail = t_c + period_us - 700u;                         /* (SAT_JOIN_US) */
  if (beacon) {
    const int timed = sy_mode == SY_LEAD;
    wait_until(timed ? sy_tail - 40u : sy_tail);             /* leave time to prepare and arm the radio */
    sy_my_beacon = 1; last_join_ms = ms_ticks;
    join_beacon(timed);
  }
  else if (listen) {
    /* Only the late recovery listens open early: the retry scan after them blocks POLLs.
       A sibling turn is one of them while the leader's JOINs are missed (sy_heard). */
    const int recover = listen == SY_RX_RECOVER || (listen == SY_RX_SIBLING && sy_root_misses == SYNC_RECOVER_MISSES);
    const int wide = recover && ms_ticks - sy_root_ms >= SYNC_RECOVER_LATE_MS;
    const uint32_t h = sy_hits0();
    sy_sibling_rx = listen == SY_RX_SIBLING;
    wait_until(sy_tail - (wide ? SYNC_RECOVER_EARLY_US : 200u));
    const uint32_t end = sy_tail + 600u;
    /* A POLL or NEED that ran late can leave no room for a whole JOIN. */
    if (listen != SY_RX_RECOVER || (int32_t)(end - us_now()) >= (int32_t)SYNC_RECOVER_MIN_US)
      sy_listen(end, 0, listen == SY_RX_RECOVER);
    sy_sibling_rx = 0;
    if (listen == SY_RX_SYNC) {
      sy_win++;
      if (sy_hits0() != h) sy_win_ok++;
      else if (sy_mode == SY_FOLLOW && sy_root_misses < SYNC_RECOVER_MISSES) sy_root_misses++;
    }
  }
}
static int sy_discover_due(int n)
{
  if (!n || sy_off) return 0;
  if (sy_mode == SY_FOLLOW) {
    /* A missed JOIN can leave us using a stale period, so the next scheduled listens
       may miss clean beacons too. Try the discovery listen before giving up the leader. */
    const uint32_t age = ms_ticks - sy_root_ms;
    return age >= SYNC_RETRY_MS && age < SYNC_LOST_MS && ms_ticks - sy_disc_ms >= SYNC_RETRY_MS;
  }
  const uint32_t interval = sy_lost && ms_ticks - sy_lost_ms < 10000u ? SYNC_RETRY_MS : SYNC_DISCOVER_MS;
  return sy_mode == SY_ALONE && ms_ticks - sy_disc_ms >= interval;
}

static uint32_t sy_discover_us(void)
{
  if (sy_mode != SY_FOLLOW) return SYNC_LISTEN_US;
  /* A missed JOIN can announce the full probe reserve at once. */
  const uint32_t stale = sy_period();
  const uint32_t probe_period = stale - sy_r8 * 8u + SAT_PROBE_US;
  uint32_t period = stale + SYNC_PERIOD_GROWTH_US;
  if (period < probe_period) period = probe_period;
  const uint32_t listen = SYNC_EVERY * period + SYNC_RX_GUARD_US;
  return listen < SYNC_RECOVER_MAX_US ? listen : SYNC_RECOVER_MAX_US;
}

/* Once a cycle, before it's planned: who leads, who follows. */
static void sy_decide(int n, int sat)
{
  const int announced = sy_mode == SY_LEAD && sy_cnt == 0 && sy_slot8;
  uint32_t lowest = net_base;
  int live = 0;
  for (int i = 0; i < SYNC_PEERS; i++) {
    if (!sy_peer[i].base || ms_ticks - sy_peer[i].ms > SYNC_PEER_MS) { sy_peer[i].base = 0; continue; }
    live++;
    if (sy_peer[i].base < lowest) lowest = sy_peer[i].base;
  }
  (void)sat;
  if (!link_on || sy_off) { sy_mode = SY_ALONE; return; }      /* repeaters move its cycle: on its own */
  if (sy_mode == SY_FOLLOW && (ms_ticks - sy_root_ms > SYNC_LOST_MS || sy_root != lowest)) { sy_mode = SY_ALONE; sy_lost++; sy_lost_ms = ms_ticks; }
  if (sy_mode != SY_FOLLOW) sy_mode = live && lowest == net_base ? SY_LEAD : SY_ALONE;
  if (sy_mode == SY_LEAD) {                                 /* the shared cycle: the most any of them needs */
    /* The count-0 cycle just ended with its beacon. Take the tuple its followers heard before
       working out what the next beacon will announce. */
    if (announced) { sy_slot8 = sy_next_slot8; sy_n = sy_next_n; sy_r8 = sy_next_r8; }
    uint32_t sl8 = sy_need_slot / 8u + 1u, cnt = (uint32_t)n, r8 = sy_need_r8;
    for (int i = 0; i < SYNC_PEERS; i++) if (sy_peer[i].base) {
      if (sy_peer[i].slot8 > sl8) sl8 = sy_peer[i].slot8;
      if (sy_peer[i].n > cnt) cnt = sy_peer[i].n;
      if (sy_peer[i].r8 > r8) r8 = sy_peer[i].r8;
    }
    if (!cnt) cnt = 1;
    if (r8 * 8u + 700u + cnt * 8u * 32u > PERIOD_MAX_US) r8 = 0;   /* (no room: the repeaters wait) */
    if (cnt * sl8 * 8u + r8 * 8u + 700u > PERIOD_MAX_US) sl8 = (PERIOD_MAX_US - 700u - r8 * 8u) / (cnt * 8u);
    sy_next_r8 = (uint8_t)r8;
    sy_next_slot8 = (uint8_t)(sl8 > 255 ? 255 : sl8); sy_next_n = (uint8_t)cnt;
    if (!announced && (!sy_slot8 || sy_cnt == 0)) { sy_slot8 = sy_next_slot8; sy_n = sy_next_n; sy_r8 = sy_next_r8; }   /* starting to lead */
    sy_rank = 0;
  } else if (sy_mode == SY_FOLLOW) {                        /* its place for a beacon: after the ones below it */
    int r = 1;
    for (int i = 0; i < SYNC_PEERS; i++) if (sy_peer[i].base && sy_peer[i].base > sy_root && sy_peer[i].base < net_base) r++;
    if (r > (int)(SYNC_EVERY - 1)) { sy_mode = SY_ALONE; return; }   /* more than SYNC_EVERY in step: this one on its own */
    sy_rank = (uint8_t)r;
  }
  (void)n;
}

static void join_request(const uint8_t *r, int n);
static void join_beacon(int timed)
{
  uint8_t *p = pkt_tx + 1;
  p[0] = DML_JOIN; memcpy(p + 1, &net_base, 4);
  p[5] = ms_ticks < pairing_until_ms ||
         (assign_left && assign_slot == just_paired_slot && (int32_t)(just_paired_until_ms - ms_ticks) > 0) ? 1 : 0;
  if (assign_left) {
    memcpy(p + 6, assign_id, 8); p[14] = assign_slot; assign_left--;
    if (assign_slot < DML_SLOTS) {                          /* (DML_SPARE: no slot) */
      if (sl[assign_slot].check) p[5] |= DML_JF_CHECK;      /* only for a radio that asked: an old one reads p[5] as "pairing open" */
      if (sl[assign_slot].batch) p[5] |= DML_JF_BATCH;
      if (sl[assign_slot].batch == 2) p[5] |= DML_JF_BATCH32;
    }
  }
  else { memset(p + 6, 0, 8); p[14] = 0xFF; }
  p[15] = (uint8_t)next_mask; p[16] = (uint8_t)(next_mask >> 8); p[17] = cycle; p[18] = (uint8_t)(period_us >= PERIOD_MAX_US ? 255 : period_us / 50);
  uint32_t since = 0, slot_start = 0;
  if (p[14] < DML_SLOTS) {                                  /* the assigned slot's place in this cycle */
    uint32_t at = 0;
    const uint32_t in = plan | 1u << p[14];               /* it's in the next cycle's plan */
    for (int i = 0; i < p[14]; i++) if ((in >> i) & 1) at += (plan >> i) & 1 ? slot_len[i] : slot_us;
    slot_start = t_c + at;
    if (!timed) {
      since = us_now() - slot_start;
      if (since > UINT16_MAX) since = UINT16_MAX;
    }
  }
  p[19] = (uint8_t)since; p[20] = (uint8_t)(since >> 8);
  p[21] = (uint8_t)(ru_worst_pm >= 1000 ? 100 : ru_worst_pm / 10);
  p[22] = (uint8_t)((sat_on_b & 3) | (ru_on_b ? 0x80 : 0) | (plan ? 0x40 : 0));   /* 0x40: devices connected */
  p[23] = 0; memset(p + 24, 0, 4);
  for (int t = 0; t < 2; t++) {                             /* the auto repeaters in turn */
    sat_annc ^= 1;
    if ((sat_auto >> sat_annc) & 1) { p[23] = (uint8_t)(0x80 | sat_annc); memcpy(p + 24, &sat_rbase[sat_annc], 4); break; }
  }
  p[28] = (uint8_t)(sy_need_slot / 8u + 1u > 255 ? 255 : sy_need_slot / 8u + 1u); p[29] = sy_need_n;
  p[30] = (uint8_t)(sy_mode == SY_FOLLOW ? DML_SYNC_F_FOLLOW : sy_mode == SY_LEAD ? DML_SYNC_F_LEAD : 0);
  p[31] = sy_mode == SY_LEAD ? sy_next_slot8 : 0; p[32] = sy_mode == SY_LEAD ? sy_next_n : 0; p[33] = sy_d;
  p[34] = sy_need_r8; p[35] = sy_mode == SY_LEAD ? sy_next_r8 : 0;
  pkt_tx[0] = DML_JOIN_LEN_S;
#if BOARD_HAS_ANTSW
  const uint8_t ja = ant_join(&ant_beacon_tog); ant_set(ja); ant_beacons[ja]++;   /* the JREQ / SREQ answer comes on it too */
#endif
  const struct join_timing timing = { sy_tail, slot_start };
  int n = txrx(DML_JOIN_CHANNEL, DML_JOIN_BASE, DML_JOIN_PREFIX, 400, timed ? &timing : NULL);
#if BOARD_HAS_ANTSW
  if (n > 0) ant_join_heard[ja]++;
#endif
  if (sy_my_beacon) {                                       /* measured lateness, also the byte for legacy JOINs */
    const int32_t d = (int32_t)(txrx_ta - TX_ADDR_US - sy_tail);
    sy_d = (uint8_t)(d < 0 ? 0 : d > 255 ? 255 : d);
    sy_my_beacon = 0;
  }
  const uint8_t *r = pkt_rx + 1;
  if (n >= DML_SREQ_LEN && r[0] == DML_SREQ) {               /* a repeater asking for (or keeping) a place */
    uint32_t rb, mb; memcpy(&rb, r + 1, 4); memcpy(&mb, r + 5, 4);
    if (mb != net_base) return;
    int id = -1;
    for (int k = 0; k < 2; k++) if ((sat_auto >> k) & 1 && sat_rbase[k] == rb) id = k;
    if (id < 0) for (int k = 0; k < 2 && id < 0; k++) if (!((sat_on >> k) & 1)) id = k;
    if (id < 0) return;                                     /* full: it looks elsewhere */
    if (!((sat_auto >> id) & 1)) {
      memset(&sats[id], 0, sizeof sats[id]); memset(sat_info[id], 0, sizeof sat_info[id]);
      sat_rbase[id] = rb; sat_auto |= (uint8_t)(1u << id); sat_on |= (uint8_t)(1u << id); sat_rssi16[id] = 0;
    }
    sat_seen_ms[id] = ms_ticks; sat_rssi_add(id, (uint8_t)NRF_RADIO->RSSISAMPLE);
    if (n >= DML_SREQ_LEN_X) memcpy(sat_info[id], r + DML_SREQ_LEN, sizeof sat_info[id]);
    return;
  }
  if (n >= DML_SBYE_LEN && r[0] == DML_SBYE) {               /* a repeater leaving: dropped at once */
    uint32_t rb, mb; memcpy(&rb, r + 1, 4); memcpy(&mb, r + 5, 4);
    if (mb != net_base) return;
    for (int k = 0; k < 2; k++)
      if (((sat_auto >> k) & 1 && sat_rbase[k] == rb) || ((r[9] & 0x80) && (r[9] & 1) == k)) {
        sat_auto &= (uint8_t)~(1u << k); sat_on &= (uint8_t)~(1u << k);   /* (the saved mask follows once idle) */
        memset(&sats[k], 0, sizeof sats[k]); sat_rbase[k] = 0;
      }
    return;
  }
  join_request(r, n);
}

/* A device's JREQ heard after a JOIN: the slot it gets, if any (assigned in the next JOINs). */
static void join_request(const uint8_t *r, int n)
{
  if (n < DML_JREQ_LEN || r[0] != DML_JREQ) return;
  joins_heard++;
  const uint8_t *id = r + 1;
  int pairing = r[9] & DML_JF_PAIR;                         /* the device is in pairing mode */
  view_push();
  int e = ent_find(id);
  int slot = e >= 0 && plist.e[e].slot < DML_SLOTS ? plist.e[e].slot : -1;
  if (!pairing && pair_any && e < 0 && pair_target < DML_SLOTS && ms_ticks < pairing_until_ms) {
    pairing = 1; pair_any = 0;
  }
  /* Like stock, a new pairing takes both sides: pairing open here, and the device in pairing mode
     (its pairing buttons, or a host's pair command). Known devices just reconnect. */
  int paired_now = 0;
  if (pairing && ms_ticks < pairing_until_ms) {
    paired_now = 1;
    /* paired here: a new device, one already paired here (re-paired), or one moving to the chosen slot */
    int fresh = 0;
    if (e < 0) {
      e = ent_alloc(0);
      if (e < 0) return;                                    /* the list is full */
      memcpy(plist.e[e].id, id, 8); plist.e[e].used = 1; fresh = 1;
    }
    int to = pair_target < slots_live ? pair_target : slot >= 0 && slot < slots_live ? slot : slot_pick(1);
    int guest = 0;
    if (kick_slot < DML_SLOTS && !memcmp(kick_id, id, 8)) { to = kick_slot; guest = kick_guest; }   /* already under way */
    else if (to < 0) {                                           /* every slot's device on: a spare, via a borrowed slot */
      for (int k = 0; k < slots_live; k++)                  /* the one connected last */
        if (sl[k].active && (to < 0 || (int32_t)(sl[k].join_ms - sl[to].join_ms) > 0)) to = k;
      if (to < 0) { if (fresh) ent_forget(e); return; }
      guest = !pair_replace;
    }
    /* another device on that slot is on: dropped first, assigned once its radio gave up */
    const int busy = sl[to].active && slot_ent[to] != e;
    if (busy && kick_slot != to) {
      kick_slot = (uint8_t)to; memcpy(kick_id, id, 8); kick_guest = (uint8_t)guest;
      if (guest) { kick_stage = 1; slot_skip(&sl[to]); kick_until_ms = ms_ticks + KICK_MS; }   /* lent: it comes back */
      else {                                                /* replaced: turned off (a new device is here to take it) */
        down_push(&sl[to], power_off, sizeof power_off);    /* polled a moment more to get it there */
        kick_stage = 0; kick_until_ms = ms_ticks + 500u;
      }
      if ((int32_t)(pairing_until_ms - (ms_ticks + 5000u)) < 0) pairing_until_ms = ms_ticks + 5000u;   /* open meanwhile */
      if (fresh) pairs_save();
      return;
    }
    if (kick_slot == to) {
      if (memcmp(kick_id, id, 8)) return;                   /* another device is being put there */
      if ((int32_t)(ms_ticks - kick_until_ms) < 0) { if (kick_stage) slot_skip(&sl[to]); return; }   /* still dropping it */
      if (!kick_stage) { kick_stage = 1; slot_skip(&sl[to]); kick_until_ms = ms_ticks + KICK_MS; return; }
      kick_slot = 0xFF;
    }
    if (guest) {
      if (fresh) pairs_save();
      guest_slot = (uint8_t)to; guest_ms = ms_ticks; guest_answered = guest_off_sent = 0;
      slot = to;                                            /* assigned below; the entry keeps no slot */
    } else if (to != slot || fresh) {
      if (pend_slot == to) { pend_ent = -1; pend_slot = 0xFF; }
      bind(e, to);                                          /* whoever had the slot stays paired, without it */
      slot = to;
      pairs_save();
    }
    ent_else_ms[e] = 0;
    pairing_until_ms = 0;
    just_paired_slot = (uint8_t)slot; just_paired_until_ms = ms_ticks + 35000u;
  } else if (pairing && !(slot >= 0 && slot == just_paired_slot && (int32_t)(just_paired_until_ms - ms_ticks) > 0)) {
    /* in pairing mode but not pairing here: it only joins a beacon with pairing open, so assigning it
       would show it connected at 100% loss until its pairing times out. Left alone until then. */
    return;
  }
  if (e < 0) return;
  if (ent_else_ms[e] && ms_ticks - ent_else_ms[e] < 3000u) return;   /* another dongle just took it */
  if (!paired_now && slot >= 0 && (slot == guest_slot || slot == kick_slot)) return;   /* lent out a moment, or being given away */
  if (slot < 0) {                                           /* paired here without a slot: a spare */
    slot = slot_pick(0);
    if (slot < 0) return;                                   /* every slot's device is on: it waits */
    if (slot_ent[slot] < 0) { bind(e, slot); pairs_dirty = 1; }
    else { pend_ent = (int8_t)e; pend_slot = (uint8_t)slot; pend_ms = ms_ticks; }
  }
  if (slot < 0 || slot >= slots_live) return;              /* compatibility mode: its slot is off, the pairing kept */
  memcpy(assign_id, id, 8); assign_slot = (uint8_t)slot; assign_left = 5;
  memcpy(sl[slot].au_id, id, 8);
  if (paired_now) sl[slot].au_pair_ms = ms_ticks | 1u;      /* just paired: a key exchange is offered */
  sl[slot].check = (r[9] & DML_JF_CHECK) ? 1 : 0;
  sl[slot].batch = (r[9] & DML_JF_BATCH) ? ((r[9] & DML_JF_BATCH32) ? 2 : 1) : 0;   /* 2: wide batches */
  slot_reset((uint8_t)slot);
}

/* ---------------- adaptive hopping ---------------- */
/* Every 2 s: drop the WORST channel over the threshold (repeatedly, down to CH_MIN_ON), bring back at
 * most one channel whose time off is over, and keep repeat offenders off longer (30 s doubling to 5 min;
 * a channel that stays clean for a while is forgiven). Dropping worst-first matters when most of the band
 * is busy (Wi-Fi): dropping in frequency order kept the worst ones once the minimum was reached. */
#define CH_MIN_ON   8
#define CH_BAD_PCT  8                   /* 4 (testing switch DML_TST_CH_NEW) struck a channel losing 9 % sooner, but testers'
                                           setups lost packets on 0x0051 with it: back to 1.0.5's */
#define CH_EVERYWHERE_PCT 20
/* Every bad channel goes while more than `keep` are on: CH_MIN_ON on all 16, HOME_KEEP in a home (a floor of 8 would
   hold every channel of an 8-channel home, Wi-Fi hit or not). Below that, a channel losing clearly more than the rest
   (bad, at least twice the typical loss, and CH_CLEAR_LOST polls lost so chance can't do it) still goes, down to
   HOME_MIN. With Wi-Fi over most of the band, a hard floor of 8 kept 4-5 channels losing 12-25 % on, and the whole
   link lost 8-20 %; the 3 or 4 clean ones alone lose about 2 %. */
#define HOME_KEEP   4
#define HOME_MIN    3
#define CH_CLEAR_LOST 5
/* The smallest home cmd 0x36 takes: 4, so four dongles split the 16 channels (4 each, all kept on; a clearly
   bad one may still go down to HOME_MIN). 5 before 0x003A, 8 before 0x0030. */
#define HOME_MIN_SIZE 4
/* Dynamic adaptive-hopping tuning (cmd 0x30, RAM only, fw 0x0034+). Defaults match the compile-time
   constants above; ch_min_on == 0 keeps the built-in floor rule (CH_MIN_ON on 0xFFFF, HOME_KEEP/HOME_MIN
   inside a home). */
#define CH_F_QUARTILE 0x01u   /* judge against lower quartile (25th pct) instead of median */
#define CH_F_LOCK     0x02u   /* pause adaptive dropping: keep every channel of `home` on */
static GRP_D struct { uint8_t bad, min_on, everywhere, flags; } ch_cfg = { CH_BAD_PCT, 0, CH_EVERYWHERE_PCT, 0 };
static int popc(uint32_t v) { int n = 0; for (; v; v &= v - 1) n++; return n; }
static void home_floors(int *keep, int *least)
{
  if (ch_cfg.min_on) {
    const int hn = popc(home);
    int m = ch_cfg.min_on > hn ? hn : ch_cfg.min_on;
    if (m < HOME_MIN) m = HOME_MIN;
    *keep = *least = m;
    return;
  }
  *keep = home == 0xFFFF ? CH_MIN_ON : HOME_KEEP; *least = HOME_MIN;
}
/* A channel is bad when it loses clearly more than the channels around it. Loss a device has on
   every channel (weak signal, body in the way) is not the channel's fault: judged on absolute loss,
   one weak device struck clean channels until only a few were left to hop on.
   low: the lower median. In a home, with 3-8 channels on, the upper one is often a bad channel itself
   (8 on, 4 of them bad: nothing would ever drop). */
static uint8_t channels_typical_loss(uint16_t m, int low);
/* The cleanest quarter's loss (lower quartile): what the channels without interference lose. */
static uint8_t channels_clean_loss(uint16_t m)
{
  uint8_t v[DML_NHOP]; int n = 0;
  for (int k = 0; k < DML_NHOP; k++)
    if ((m >> k) & 1 && chs[k].polls >= 20) {
      uint8_t x = chs[k].loss_pct; int i = n++;
      while (i > 0 && v[i - 1] > x) { v[i] = v[i - 1]; i--; }
      v[i] = x;
    }
  return n ? v[(n - 1) / 4] : 0;
}
static uint8_t channels_typical_loss(uint16_t m, int low)
{
  uint8_t v[DML_NHOP]; int n = 0;
  for (int k = 0; k < DML_NHOP; k++)
    if ((m >> k) & 1 && chs[k].polls >= 20) {
      uint8_t x = chs[k].loss_pct; int i = n++;
      while (i > 0 && v[i - 1] > x) { v[i] = v[i - 1]; i--; }
      v[i] = x;
    }
  if (!n) return 0;
  if (ch_cfg.flags & CH_F_QUARTILE) return v[(n - 1) / 4];
  return v[low ? (n - 1) / 2 : n / 2];
}
static void channels_eval(void)
{
  if (ms_ticks - ch_eval_ms < 2000) return;
  ch_eval_ms = ms_ticks;
  uint16_t m = mask & home;
  if (!m) m = home;
  const int in_home = home != 0xFFFF;
  int on = 0, keep, least, home_first = 0;
  home_floors(&keep, &least);
  for (int k = DML_NHOP - 1; k >= 0; k--) if ((home >> k) & 1) home_first = k;
  for (int k = 0; k < DML_NHOP; k++) {
    chs[k].loss_pct = chs[k].polls ? (uint8_t)(100u * chs[k].lost / chs[k].polls) : 0;
    if ((m >> k) & 1) {
      on++;
      if (chs[k].polls >= 20 && chs[k].loss_pct <= 2 + channels_typical_loss(m, in_home) && chs[k].strikes && ms_ticks - chs[k].off_until_ms > 120000)
        chs[k].strikes--;                                    /* clean for 2 min since it came back */
    }
  }
  if (ch_cfg.flags & CH_F_LOCK) {
    for (int k = 0; k < DML_NHOP; k++) {
      if ((home >> k) & 1) chs[k].off_until_ms = ms_ticks;
      chs[k].polls = 0; chs[k].lost = 0;
    }
    next_mask = home;
    return;
  }
  unsigned typical = channels_typical_loss(m, in_home);
  /* Wi-Fi over most of the band: the median channel is itself a bad one, so nothing looked bad against it and
     (at 20%+) the loss read as "everywhere": hopping stopped adapting just when the clean channels mattered.
     When the cleanest quarter is clearly better than the median, judge against it instead. */
  const unsigned clean = channels_clean_loss(m);
  const unsigned bad_pct = (tst_flags & DML_TST_CH_NEW) && ch_cfg.bad == CH_BAD_PCT ? 4u : ch_cfg.bad;   /* (testing: 4) */
  if (typical > clean + bad_pct) typical = clean;
  const unsigned bad = bad_pct + typical;
  /* Loss this high even on the clean channels is the link being full (or every channel bad alike: a body in the
     way), not some channels: striking them only narrowed the hopping down to the floor (8 of 16 with 8 busy
     devices). */
  const int everywhere = typical >= ch_cfg.everywhere;
  for (;;) {                                                 /* drop the worst bad channel, again and again */
    int worst = -1;
    for (int k = 0; k < DML_NHOP; k++)
      if ((m >> k) & 1 && chs[k].polls >= 20 && chs[k].loss_pct > bad &&
          (worst < 0 || chs[k].loss_pct > chs[worst].loss_pct)) worst = k;
    if (worst < 0 || everywhere) break;
    if (on <= keep && (on <= least || chs[worst].loss_pct < 2 * typical || chs[worst].lost < CH_CLEAR_LOST))
      break;                                                 /* below keep: clearly bad only */
    m &= (uint16_t)~(1u << worst); on--;
    uint32_t off = 30000u << (chs[worst].strikes < 4 ? chs[worst].strikes : 4);
    if (off > 300000u) off = 300000u;
    chs[worst].off_until_ms = ms_ticks + off;
    if (chs[worst].strikes < 8) chs[worst].strikes++;
  }
  int back = -1;                                             /* one expired channel back per round */
  for (int k = 0; k < DML_NHOP; k++)
    if (!((m >> k) & 1) && ((home >> k) & 1) && (int32_t)(ms_ticks - chs[k].off_until_ms) >= 0 &&
        (back < 0 || (int32_t)(chs[k].off_until_ms - chs[back].off_until_ms) < 0)) back = k;
  if (back >= 0 || on == 0) { if (back < 0) back = home_first; m |= (uint16_t)(1u << back); chs[back].off_until_ms = ms_ticks; on++; }
  while (on < least) {                                       /* e.g. ch_min_on was raised via cmd 0x30 */
    int c1 = -1;
    for (int c = 0; c < DML_NHOP; c++)
      if (!((m >> c) & 1) && ((home >> c) & 1) &&
          (c1 < 0 || (int32_t)(chs[c].off_until_ms - chs[c1].off_until_ms) < 0)) c1 = c;
    if (c1 < 0) break;
    m |= (uint16_t)(1u << c1); chs[c1].off_until_ms = ms_ticks; on++;
  }
  /* Too few polls to judge (one device over 16 channels: ~15 a round): counted on into the next round. */
  for (int k = 0; k < DML_NHOP; k++)
    if (chs[k].polls >= 20 || !((m >> k) & 1) || chs[k].polls > 4000) { chs[k].polls = 0; chs[k].lost = 0; }
  next_mask = m;
}
/* The hopping at each cycle start: the mask announced in the last cycle is used from now on, the 2 s round
   is judged (next_mask, announced in this cycle), and a new home is taken. On its own so a host test can
   drive it (doorman/test/hop_test.c). */
static void hop_cycle_start(void)
{
  cycle++;
  mask = next_mask;
  cur_ch = dml_channel(cycle, mask);
  channels_eval();                                          /* sets next_mask (announced in this cycle) */
  if (home_set && home == 0xFFFF) {    /* back to all 16: the channels that aren't timed out, at least floor */
    home_set = 0;
    uint16_t m = home;
    int on = DML_NHOP;
    if (ch_cfg.flags & CH_F_LOCK) {
      for (int c = 0; c < DML_NHOP; c++) chs[c].off_until_ms = ms_ticks;
    } else {
      int keep, least; home_floors(&keep, &least);
      /* Time-outs are at most 300 s: one further ahead is an old value read the wrong way round, and over.
         Outside the home nothing updates them, so after 24.8 days (ms_ticks on by 2^31) a signed compare
         would keep those channels off, even ones never struck (0) on a dongle up that long. */
      for (int c = 0; c < DML_NHOP; c++) if (chs[c].off_until_ms - ms_ticks - 1u < 300000u) { m &= (uint16_t)~(1u << c); on--; }
      while (on < keep) {                                /* the ones due back soonest */
        int c1 = -1;
        for (int c = 0; c < DML_NHOP; c++)
          if (!((m >> c) & 1) && (c1 < 0 || (int32_t)(chs[c].off_until_ms - chs[c1].off_until_ms) < 0)) c1 = c;
        m |= (uint16_t)(1u << c1); chs[c1].off_until_ms = ms_ticks; on++;
      }
    }
    next_mask = m;
  } else if (home_set) {
    /* A new home is judged on its own: all its channels on and a fresh 2 s round. Time-outs from the whole
       band would otherwise leave it on whatever survived them (3 of 8 seen) until they end; strikes stay, so
       a channel dropped again stays off longer. */
    home_set = 0;
    for (int c = 0; c < DML_NHOP; c++) {
      if ((home >> c) & 1) chs[c].off_until_ms = ms_ticks;
      chs[c].polls = 0; chs[c].lost = 0;
    }
    ch_eval_ms = ms_ticks;
    next_mask = home;
  }
}

/* ---------------- repeater dongles (the code calls them satellites: sat_*, sv_*) ----------------
 * A repeater listens through the whole cycle and keeps every device answer (RESP) it hears. After the device
 * slots, the main sends each repeater a NEED that lists the answers it missed, and the repeater replies with an
 * SREP carrying the ones it has. The main takes those through answer_take(), like direct answers, and only if
 * each is the next in sequence. None of this runs while sat_on is 0 (no repeaters in use). */
#define SAT_NEED_US    220u            /* cycle time per repeater: a NEED with 8 seqs + set-up */
#define SAT_WAIT_US    200u            /* NEED end -> SREP ADDRESS wait (it comes at ~124) */
#define SAT_TAIL_US    60u             /* kept free before the next cycle's first POLL */
#define SAT_PROC_US    40u             /* to take an SREP's records */
#define SAT_JOIN_US    700u            /* the join window */
#define SAT_MIN_SREP (DML_SREP_HDR + DML_SLOTS + 2 + DML_RESP_HDR + 8)   /* one short answer with RSSIs */
/* RADIO END events so far (TIMER2 counts them) */
static uint32_t end_count(void) { NRF_TIMER2->TASKS_CAPTURE[0] = 1; return NRF_TIMER2->CC[0]; }
/* ---- main side ---- */
static GRP_M uint8_t join_cyc;               /* this cycle ends with a join beacon (decided at its start) */
/* Each NEED tells the repeater when the next cycle starts, and link_poll starts it then (sat_next_t). */
static GRP_M uint32_t sat_len;               /* this cycle's planned length: slots, join window, reserve */
static GRP_M uint32_t sat_next_t;            /* the next start, as the last NEED announced it */
static GRP_M uint8_t sat_next_ok;            /* sat_next_t is set */
/* Per repeater: NEEDs that asked for something, SREPs received, answers taken from them, ms_ticks of its
   last SREP, NEEDs unanswered in a row. */
/* Per slot: answers relayed with the expected seq, answers taken, and its -dBm at the repeater. */
static GRP_M struct { uint32_t relayed, acc; uint8_t rssi; } rly[DML_SLOTS];
/* Relaying only while it's needed. A repeater in use costs every device on the main ~0.9 ms a cycle (the reserve
   and the join window kept in every cycle), lossy or not, so the main relays only while some device loses
   answers. Each slot's loss as the main alone (what the repeater took back counts as lost), per mille, is
   averaged over ~2 s (fast) and ~10 s (slow): on once one's fast average reaches RU_ON_PCT %, off once every
   slow one is under RU_OFF_PCT %. Single seconds were too noisy for this: clean devices at 1.5-1.8 % went over
   2 % now and then and kept it on. A repeater that takes back under a tenth of what's lost over RU_USELESS_S
   seconds (out of range, badly placed, unplugged), with at least RU_USELESS_N lost, isn't asked for
   RU_BACKOFF_S seconds. (Judged per second, a slot losing ~20 a second fell short of the count now and then
   and an unplugged repeater stayed in use, the join window kept in every cycle.) Meanwhile the repeater keeps time
   from the main's POLLs and JOIN beacons. */
#define RU_ON_PCT      4u
#define RU_OFF_PCT_X10 25u             /* 2.5 % */
#define RU_USELESS_S   10u
#define RU_USELESS_N   50u
#define RU_BACKOFF_S   15u
static GRP_M uint8_t ru_on;                  /* relaying now */
static GRP_M uint8_t ru_win_s;               /* seconds into the current RU_USELESS_S window */
static GRP_M uint32_t ru_win_lost, ru_win_taken;   /* answers lost (as the main alone) and taken back in it */
static GRP_M uint16_t ru_fast[DML_SLOTS], ru_slow[DML_SLOTS];   /* loss per mille, averaged ~2 s and ~10 s */
static GRP_M uint16_t ru_backoff_s;          /* seconds left before a useless repeater is tried again */
static GRP_M uint32_t ru_ms, ru_polls[DML_SLOTS], ru_lost[DML_SLOTS], ru_taken[DML_SLOTS];
static void ru_tick(void)
{
  if (ms_ticks - ru_ms < 1000u) return;
  ru_ms = ms_ticks;
  uint32_t fast = 0, slow = 0, lost_all = 0, taken_all = 0;  /* the highest averages, per mille */
  for (int i = 0; i < DML_SLOTS; i++) {
    const slot_t *s = &sl[i];
    const uint32_t polls = s->polls - ru_polls[i], lost = (s->polls - s->resp_ok) - ru_lost[i], taken = rly[i].acc - ru_taken[i];
    ru_polls[i] = s->polls; ru_lost[i] = s->polls - s->resp_ok; ru_taken[i] = rly[i].acc;
    if (!((plan >> i) & 1) || polls < 20) { ru_fast[i] = ru_slow[i] = 0; continue; }   /* (just joined or left) */
    const uint32_t alone = lost + taken;
    const uint32_t pm = 1000u * alone / polls;
    ru_fast[i] = (uint16_t)((ru_fast[i] + pm) / 2u);
    ru_slow[i] = (uint16_t)(ru_slow[i] + ((int32_t)pm - ru_slow[i]) / 8);
    if (ru_fast[i] > fast) fast = ru_fast[i];
    if (ru_slow[i] > slow) slow = ru_slow[i];
    lost_all += alone; taken_all += taken;
  }
  ru_worst_pm = (uint16_t)fast;
  if (ru_backoff_s) ru_backoff_s--;
  for (int k = 0; k < 2; k++) {                             /* auto repeaters gone quiet */
    if (!((sat_auto >> k) & 1)) continue;
    const uint32_t last = sats[k].last_ms && (int32_t)(sats[k].last_ms - sat_seen_ms[k]) > 0 ? sats[k].last_ms : sat_seen_ms[k];
    if (ms_ticks - last > SAT_AUTO_DROP_MS) {   /* gone: no trace of it either (apps show recent ones) */
      sat_auto &= (uint8_t)~(1u << k); sat_on &= (uint8_t)~(1u << k);
      memset(&sats[k], 0, sizeof sats[k]); sat_rssi16[k] = 0;
    }
  }
  if (!sat_on) { ru_on = 0; return; }
  if (!ru_on) {
    if (fast >= RU_ON_PCT * 10u && !ru_backoff_s) { ru_on = 1; ru_win_s = 0; ru_win_lost = ru_win_taken = 0; }
    return;
  }
  ru_win_lost += lost_all; ru_win_taken += taken_all;
  if (slow < RU_OFF_PCT_X10) { ru_on = 0; return; }
  if (++ru_win_s >= RU_USELESS_S) {
    if (ru_win_lost >= RU_USELESS_N && ru_win_taken * 10u < ru_win_lost) { ru_on = 0; ru_backoff_s = RU_BACKOFF_S; }
    ru_win_s = 0; ru_win_lost = ru_win_taken = 0;
  }
}

/* Writes the repeater ids in use (sat_on) to flash, if they changed. */
static void sat_save(void) { const uint8_t m = (uint8_t)(sat_on & ~sat_auto); if (pairs.r.sat_mask != m) { pairs.r.sat_mask = m; pairs_save(); } }

/* The repeater reserve: time added to every cycle while repeaters are in use, whether anything was missed or
   not. It must stay steady, because a device that misses a POLL keeps hopping on the last period it heard.
   It covers the NEEDs, plus the part of a full SREP that doesn't fit in the join window. */
static GRP_M uint32_t sat_r;                 /* the reserve in use; follows sat_reserve() by at most 8 us a cycle */
/* A command for a repeater (cmd 0x43, DML_NEED_F_CMD): sent with a NEED every cycle until its reply comes back.
   rc_state 0 none, 1 waiting for the reply, 2 replied (rr_*). */
static GRP_M uint8_t rc_state, rc_sid, rc_seq, rc_len, rc_buf[DML_CMD_MAX], rr_len, rr_buf[DML_CMD_MAX];
/* the cycle time a command NEED and its SREP take */
#define RC_RESERVE_US (SAT_NEED_US + DML_SREP_TURN_US + 76u + SAT_PROC_US + 4u * (DML_SREP_HDR + DML_SLOTS + 3u + DML_CMD_MAX))
#define SAT_ABSENT_N   16              /* NEEDs unanswered in a row: the repeater counts as absent */
#define SAT_ABSENT_EVERY 16            /* an absent repeater still gets every 16th NEED, to resync if it's back */
static int sat_absent(int sid) { return sats[sid].quiet >= SAT_ABSENT_N; }
static uint32_t sat_reserve(void)
{
  int n = 0;
  for (int k = 0; k < DML_SAT_MAX; k++) if ((sat_on >> k) & 1 && !sat_absent(k)) n++;
  if (!n) return 0;                                         /* no repeater answering: no reserve */
  const uint32_t one = DML_SREP_TURN_US + 76u + SAT_PROC_US + 4u * (DML_SREP_HDR + DML_SLOTS + 2u + max_resp);
  const uint32_t idle = SAT_JOIN_US - SAT_TAIL_US;
  return (uint32_t)n * SAT_NEED_US + (one > idle ? one - idle : 0u);
}
/* The slots a repeater listens to next cycle: every planned one, or with more than it can hear, those that
   lost the most answers lately (loss16: per slot, 16x the share of the last ~16 cycles' POLLs lost). */
static GRP_M uint16_t loss16[DML_SLOTS];
static uint16_t sat_listen(uint32_t missed)
{
  uint16_t listen = (uint16_t)plan; int n = popc(plan);   /* (in step it may poll fewer than plan_n: sy_trims) */
  for (int i = 0; i < DML_SLOTS; i++)
    if ((plan >> i) & 1) loss16[i] = (uint16_t)(loss16[i] - (loss16[i] + 15) / 16 + ((missed >> i) & 1 ? 16 : 0));
  while (n > DML_SAT_LISTEN) {                              /* drop the least lossy (the highest slot on a tie) */
    int lo = -1;
    for (int i = 0; i < DML_SLOTS; i++) if ((listen >> i) & 1 && (lo < 0 || loss16[i] <= loss16[lo])) lo = i;
    listen &= (uint16_t)~(1u << lo); n--;
  }
  return listen;
}
/* Sends one NEED to repeater sid at target and takes the answers its SREP relays. want: the slots still
   missing an answer; listen: the slots it should listen to next cycle; t_next: the next cycle's start; t_lim:
   the SREP must end by then. Returns the slots whose missing answer was taken. */
static uint16_t need_one(uint8_t sid, uint16_t want, uint16_t listen, uint32_t target, uint32_t t_next, uint32_t t_lim, int cmd)
{
  satst_t *st = &sats[sid];
  /* An absent repeater must answer its probe even if every direct answer got through. */
  const uint16_t wanted = want;
  if (sy_in && !want && !cmd && sat_absent(sid)) want = (uint16_t)(listen & -listen);
  /* At least 20 us ahead, so the compare starts it (unless building the NEED takes more than 10 us). */
  const uint32_t soon = us_time() + 20;
  if ((int32_t)(target - soon) < 0) target = soon;
  int len = DML_NEED_HDR + popc(want) + (cmd ? 2 + rc_len : 0);
  const uint32_t t_end = target + HX_RAMP_US + 4u * (9u + (uint32_t)len);
  const int32_t room = (int32_t)(t_lim - t_end) - (int32_t)SAT_PROC_US;
  /* SREP bytes: 4 us each after 76 us ramp-up and framing (negative: no room at all) */
  int cap = (room - (int32_t)(DML_SREP_TURN_US + 76)) >> 2;
  if (cap > DML_MAXLEN) cap = DML_MAXLEN;
  /* No room for a useful SREP (one small answer; that's 260 us of room, more than the SAT_WAIT_US the main waits
     for one): the NEED still goes out (it carries the next cycle's timing), asking for nothing. */
  if (cmd && cap < DML_SREP_HDR + DML_SLOTS + 3 + DML_CMD_MAX) { cmd = 0; len -= 2 + rc_len; }   /* next cycle */
  if (cap < SAT_MIN_SREP) { want = 0; len = DML_NEED_HDR + (cmd ? 2 + rc_len : 0); if (!cmd) cap = 0; }
  /* A probe that ran out of room must still keep JOIN clear. */
  if (sy_in && !want && !cmd && sat_absent(sid) &&
      (int32_t)(t_lim - target) < (int32_t)(HX_RAMP_US + 4u * (9u + DML_NEED_HDR))) return 0;
  uint8_t *p = hx_buf + 1;
  uint32_t to_next = t_next - (target + TX_ADDR_US);
  const uint8_t late = (int32_t)to_next <= 0 || to_next > 0xFFFFu;   /* this cycle overran: no next start to announce */
  if (late) to_next = 0;
  p[0] = DML_NEED; p[1] = sid; p[2] = (uint8_t)(cycle + 1); p[3] = (uint8_t)next_mask; p[4] = (uint8_t)(next_mask >> 8);
  p[5] = (uint8_t)(sat_len / 50);                          /* this cycle's length: the repeater's estimate */
  p[6] = (uint8_t)to_next; p[7] = (uint8_t)(to_next >> 8);
  p[8] = (uint8_t)listen; p[9] = (uint8_t)(listen >> 8); p[10] = (uint8_t)want; p[11] = (uint8_t)(want >> 8);
  p[12] = (uint8_t)cap; p[13] = (uint8_t)((late ? DML_NEED_F_NOSTART : 0) | (cmd ? DML_NEED_F_CMD : 0));
  int k = DML_NEED_HDR;
  for (uint8_t i = 0; i < DML_SLOTS; i++) if ((want >> i) & 1) p[k++] = (uint8_t)((sl[i].last_seq + 1) & DML_F_SEQ_MASK);
  if (cmd) { p[k++] = rc_seq; p[k++] = rc_len; memcpy(p + k, rc_buf, rc_len); k += rc_len; }
  hx_buf[0] = (uint8_t)len;
  if (want) st->asks++;
#if BOARD_HAS_ANTSW
  /* Each repeater as a partner of its own: a NEED that wants an SREP is an exchange to learn from; one that
     wants none goes out on the repeater's preferred antenna. */
  antsel_slot_t *as = &ant_rep[sid];
  ant_set(want || cmd ? antsel_pick(as, &ant_p) : antsel_pref(as, &ant_p));
#endif
  const int n = hx_txrx(cur_ch, DML_SAT_BASE(net_base), (uint8_t)(DML_SAT_PREFIX + sid), target, 1, t_next,
                        want || cmd ? SAT_WAIT_US : 30u, 0);   /* nothing wanted: no reply, wait 30 us past the end */
  if (!want && !cmd) return 0;
  const uint8_t *r = hx_buf + 1;
  if (n < DML_SREP_HDR || r[0] != DML_SREP || r[1] != sid || r[2] != cycle) {
#if BOARD_HAS_ANTSW
    antsel_done(as, &ant_p, 0, 0);
#endif
    if (st->quiet < 0xFFFF) st->quiet++;
    return 0;
  }
#if BOARD_HAS_ANTSW
  antsel_done(as, &ant_p, 1, (uint8_t)NRF_RADIO->RSSISAMPLE);
#endif
  st->quiet = 0; st->sreps++; st->last_ms = ms_ticks; sat_rssi_add(sid, (uint8_t)NRF_RADIO->RSSISAMPLE);
  want &= wanted;                                          /* the probe only checks presence */
  const uint16_t heard = (uint16_t)(r[3] | r[4] << 8);
  int q = DML_SREP_HDR;
  for (uint8_t i = 0; i < DML_SLOTS; i++) if ((heard >> i) & 1) { rly[i].rssi = q < n ? r[q] : 0; q++; }
  uint16_t got = 0;
  const int hop = hop_of(cur_ch);                           /* (>= 0: cur_ch is always a hop channel) */
  while (q + 2 <= n) {                                      /* records [slot, 0x80: from the cycle before][len][RESP] */
    const uint8_t i = r[q] & 0x7F, rl = r[q + 1], now = !(r[q] & 0x80);
    const uint8_t *rp = r + q + 2;
    q += 2 + rl;
    if (q > n) break;
    if (i == DML_SREP_CMD) {                                /* a relayed command's reply */
      if (cmd && rc_state == 1 && rl >= 2 && rp[0] == rc_seq) {
        rr_len = (uint8_t)(rl - 1 > DML_CMD_MAX ? DML_CMD_MAX : rl - 1); memcpy(rr_buf, rp + 1, rr_len); rc_state = 2;
      }
      continue;
    }
    /* (the repeater keeps only RESPs, each under its own slot: no need to check rp[0] and rp[1] again) */
    if (i >= DML_SLOTS || !((want >> i) & 1) || rl < DML_RESP_HDR) continue;
    slot_t *s = &sl[i]; KEEP_PTR(s);
    /* The expected seq (it goes on, and so does a held one after it), or the one after it (kept, as a selective
       ack: the POLL then asks the device for the missing one only). Anything else is old. */
    const uint8_t d = (uint8_t)((rp[2] - s->last_seq) & DML_F_SEQ_MASK);
    if (d != 1 && !(d == 2 && !s->held)) continue;
    rly[i].relayed++;
    while (decode_step(s)) {}                                /* its previous answer first, to keep frames in order */
    if (slot_skipping(s)) continue;                          /* that answer made the slot rejoin: drop this one */
    answer_take(s, i, rp, rl, 0, now);                       /* d 1: taken; d 2: kept, the slot still lacks its answer */
    st->acc++; rly[i].acc++;
    if (d == 1) got |= (uint16_t)(1u << i);
    if (now && chs[hop].lost) chs[hop].lost--;   /* this cycle's answer came after all: not lost on this channel */
  }
  return got;
}
/* After the device slots: one NEED to each repeater in use (the second asks only for what the first didn't
   deliver), then the join beacon if it's due and fits; otherwise it waits for the next cycle. Returns 1 if the
   beacon was sent. */
static int need_round(uint16_t want, uint16_t listen, uint32_t target, uint32_t t_plan)
{
  const uint32_t t_next = t_c + sat_len;
  sat_next_t = t_next; sat_next_ok = 1;
  /* A due beacon normally gives way to the NEEDs and moves to the next cycle. After 40 ms without one (twice
     its interval), its window is kept free first. */
  const int join_force = ms_ticks - last_join_ms >= 40 || sy_in;   /* in step: the window is every one's */
  const uint32_t t_lim = t_next - SAT_TAIL_US - (join_force ? SAT_JOIN_US : 0u);
  uint8_t ask = 0;
  for (uint8_t sid = 0; sid < DML_SAT_MAX; sid++) {
    /* Stagger absent repeaters in step. Walk the phase so a late POLL on the same hop cannot block every probe. */
    const int phase = sy_in ? cycle / SAT_ABSENT_EVERY + sid * (SAT_ABSENT_EVERY / DML_SAT_MAX) : 0;
    const int probe = cycle % SAT_ABSENT_EVERY == phase % SAT_ABSENT_EVERY;
    if (((sat_on >> sid) & 1 && (!sat_absent(sid) || probe)) || (rc_state == 1 && rc_sid == sid))
      ask |= (uint8_t)(1u << sid);
  }
  const uint8_t scheduled = sy_in ? ask : sat_on;
  const uint32_t last_start = t_lim - (uint32_t)popc(scheduled) * SAT_NEED_US;  /* latest start that fits all NEEDs */
  /* The NEEDs were pushed back to wait out a late answer from the last slot and no longer fit: none this
     cycle, rather than send over that answer. */
  const int skip = (int32_t)(target - last_start) > 0 && (int32_t)(target - t_plan) > 0;
  for (uint8_t sid = 0; sid < DML_SAT_MAX && !skip; sid++) {
    if (!((ask >> sid) & 1)) continue;
    const uint32_t later = (uint32_t)popc(ask >> (sid + 1)) * SAT_NEED_US;   /* room for the NEEDs after this one */
    want &= (uint16_t)~need_one(sid, want, listen, target, t_next, t_lim - later, rc_state == 1 && rc_sid == sid);
    target = us_time();
  }
  if (sy_in) return 0;                                      /* in step: sy_window sends or listens */
  if (join_cyc || join_force) {
    if ((int32_t)(t_next - us_time()) >= (int32_t)SAT_JOIN_US) {
      wait_until(t_next - SAT_JOIN_US);
      last_join_ms = ms_ticks; join_beacon(0);
      return 1;
    }
  }
  return 0;                                                 /* no room: next cycle (join_cyc stays set) */
}

/* ---- repeater side ----
   All radio work happens in the RADIO interrupt, which has priority over USB. sat_poll (its link_poll) only
   moves to the next cycle when no NEED came, and restarts after timeouts. */
/* SP_RX listening; SP_RETUNE stopping to change channel; SP_TXWAIT stopping the receiver for an SREP;
   SP_TXON SREP armed or on the air. */
enum { SP_OFF, SP_RX, SP_RETUNE, SP_TXWAIT, SP_TXON };
static GRP_R volatile uint8_t sp_phase;
static GRP_M uint8_t role_run, sv_started;   /* the role running; the repeater has started */
/* Leaving: it says so to its main (SBYE, in reply to the main's JOIN) before it becomes a dongle again.
   sv_bye: listening for that JOIN; sv_bye_sent: armed; bye_until_ms: it goes anyway after this. */
static GRP_R volatile uint8_t sv_bye, sv_bye_sent;
static GRP_M uint32_t bye_until_ms;
/* A relayed command (DML_NEED_F_CMD): taken in the NEED's interrupt, run by main.c, its reply sent with the
   SREPs after. rq_seen: the last seq taken (a resend of it isn't run again). */
static uint8_t rq_in[DML_CMD_MAX], rq_out[DML_CMD_MAX];
static GRP_R volatile uint8_t rq_len, rq_new, rq_seen, rq_any, rq_out_len, rq_out_seq, rq_run_seq;
int link_remote_take(uint8_t *in64)
{
  if (!rq_new) return 0;
  __disable_irq();
  const int n = rq_len;
  memcpy(in64, rq_in, n);
  rq_run_seq = rq_seen;
  rq_new = 0;
  __enable_irq();
  return n;
}
void link_remote_reply(const uint8_t *reply, int n)
{
  if (n > DML_CMD_MAX) n = DML_CMD_MAX;
  __disable_irq();
  memcpy(rq_out, reply, (size_t)n); rq_out_len = (uint8_t)n; rq_out_seq = rq_run_seq;
  __enable_irq();
}
static uint8_t sr_buf[2][2 + DML_MAXLEN], sr_tx[2 + DML_MAXLEN];   /* 2 receive buffers in turn; the SREP */
static GRP_R uint8_t sr_cur;           /* the receive buffer in use */
/* The last two RESPs heard from each slot ([0] the newer), tagged with their cycle and ms_ticks. A NEED is
   answered from those of its cycle and the one before (no older: one could carry the expected 3-bit seq and be
   another answer). The older one fills a gap the main keeps a later answer behind (DML_F_SACK). */
typedef struct { uint8_t valid, rssi, cyc; uint32_t ms; uint8_t b[2 + DML_MAXLEN]; } kept_t;
static kept_t kept[DML_SLOTS][2];
static GRP_R uint32_t sv_endc;               /* END count at the last interrupt (+2: one was missed) */
/* The main followed and our id on it: set by hand (0x3F), or, for a repeater without a set main (sv_auto), the
   main it chose and the place that main gave it (SREQ, then named in its JOIN). */
static GRP_R volatile uint32_t sv_mbase;
static GRP_R volatile uint8_t sv_id, sv_auto;
static GRP_R volatile uint32_t sv_want;                  /* auto: the main it asks */
static GRP_R volatile uint8_t sv_confirm;
static GRP_R volatile uint8_t sv_keep;                   /* auto: renew the place (an SREQ) from the next JOIN */                /* auto: asked, not yet named in a JOIN */
static GRP_R volatile uint32_t sv_txt, sv_need_ms;   /* when the armed SREP or SREQ starts */
static GRP_R volatile uint32_t sv_ask_ms, sv_asked_first_ms, sv_kept_ms, sv_since_ms, sv_full_base, sv_full_ms;
static GRP_R volatile uint8_t sv_search;  /* 1: looking for the main's JOIN beacon (ch 80); sv_begin starts with it */
static GRP_R uint8_t sv_cyc, sv_ch;          /* the main's cycle, its channel */
static GRP_R uint16_t sv_listen;              /* the slots the main asked us to listen to (NEED listen) */
static GRP_R uint16_t sv_cmask, sv_nmask;   /* channel mask of this cycle and the next (from the JOIN beacon on) */
/* Keeping time. A POLL's period field is the time from the previous cycle's start to this one's, in 50 us
   steps. Only a NEED gives the exact time to the next start; without one the repeater coasts on its estimate. */
static GRP_D uint32_t sv_period = 6000;      /* estimate of the time from this cycle's start to the next's */
static GRP_R uint32_t sv_tcs, sv_tprev;      /* this cycle's start (estimated), the previous one's */
static GRP_R uint8_t sv_exact, sv_p50;       /* sv_tcs came from a NEED/JOIN; sv_period's period field */
static GRP_R volatile uint32_t sv_heard_ms, sv_isr_ms;   /* ms_ticks when the main was last heard; of the last interrupt */
static GRP_R uint32_t sv_cycles, sv_needs, sv_sreps;     /* status counters (cmd 0x3D) */
static GRP_R uint8_t sv_coast_run;           /* cycles in a row without a NEED */
#define SV_COAST_MAX 64                /* then resync from the JOIN beacon (every ~20 ms) */
static GRP_R uint32_t sv_heard[DML_SLOTS];                 /* RESPs heard per slot */
static GRP_R uint16_t sv_rssi16[DML_SLOTS], sv_mrssi16;    /* -dBm x16, smoothed: per slot, and of the main */

static void sv_rssi(uint16_t *a, uint8_t v) { *a = *a ? (uint16_t)(*a - *a / 16 + v) : (uint16_t)(v * 16); }
/* With the radio disabled: listen on this cycle's channel, or for the JOIN beacon while searching. */
/* Mains heard on the join channel while searching (cmd 0x3D page 2): to choose one. */
#define SV_MAINS 8
static GRP_R struct { uint32_t base, ms; uint16_t rssi16; uint8_t loss, reps, beacons; } sv_mains[SV_MAINS];
static void sv_main_heard(const uint8_t *p, int n, uint8_t rssi)
{
  uint32_t nb; memcpy(&nb, p + 1, 4);
  int e = -1, old = 0;
  for (int i = 0; i < SV_MAINS; i++) {
    if (sv_mains[i].base == nb) { e = i; break; }
    if (ms_ticks - sv_mains[i].ms > ms_ticks - sv_mains[old].ms) old = i;
  }
  if (e < 0) { e = old; sv_mains[e].base = nb; sv_mains[e].rssi16 = 0; sv_mains[e].beacons = 0; }
  sv_mains[e].ms = ms_ticks; sv_rssi(&sv_mains[e].rssi16, rssi);
  if (sv_mains[e].beacons < 255) sv_mains[e].beacons++;
  sv_mains[e].loss = n >= DML_JOIN_LEN + 2 ? p[21] : 0xFF;   /* 0xFF: older main, doesn't say */
  sv_mains[e].reps = n >= DML_JOIN_LEN + 2 ? p[22] : 0xFF;
  if (n >= DML_JOIN_LEN + 2 && (p[22] & 0x40)) auto_busy_ms = ms_ticks;   /* a main with devices: not alone */
}
#if BOARD_HAS_ANTSW
/* A repeater's antenna: the one its main is heard best on. It changes only where the receiver is started again
   (sv_rx_start: the radio is disabled), which a following repeater does once a cycle, after the NEED (or its SREP)
   or where it coasts into the next cycle. Each such listen is one exchange with the main for antsel.h: answered
   when a POLL or NEED of the main was heard in it, with that packet's RSSI; a listen without one is retried on the
   other antenna. While searching (the join channel), the two in turn: sat_poll restarts the receiver every
   SV_ANT_SEARCH_MS (2-3 of the main's beacons) when nothing else did. The SREP, SREQ and SBYE go out on the
   antenna the packet they answer came in on. */
#define SV_ANT_SEARCH_MS 50u
static GRP_R uint8_t sv_ant_open, sv_ant_heard, sv_ant_rssi;   /* a listen counted; the main heard in it, -dBm */
static GRP_R uint32_t sv_ant_ms;                                /* when the receiver last started */
static void sv_ant_next(void)
{
  uint8_t a;
  if (sv_search) { sv_ant_open = 0; a = ant_join(&ant_listen_tog); }
  else {
    if (sv_ant_open) antsel_done(&ant_main, &ant_p, sv_ant_heard, sv_ant_rssi);
    a = antsel_pick(&ant_main, &ant_p); sv_ant_open = 1;
  }
  sv_ant_heard = 0; sv_ant_ms = ms_ticks;
  ant_set(a);
}
static void sv_ant_main(uint8_t rssi) { sv_ant_heard = 1; sv_ant_rssi = rssi; }
#endif
static void sv_rx_start(void)
{
#if BOARD_HAS_ANTSW
  sv_ant_next();                                            /* (the radio is disabled: see sv_ant_next) */
#endif
  NRF_RADIO->SHORTS = 0;
  uint32_t pw[2] = { DML_JOIN_PREFIX, 0 }, base = DML_JOIN_BASE, rxa = 1;   /* PREFIX0 and 1: logical addresses 0-7 */
  uint8_t ch = DML_JOIN_CHANNEL;
  if (!sv_search) {
    /* Logical address 0 is our own, for NEEDs. 1-7 are device slots on the main's network: the planned ones
       first, then the rest (devices that may join). The radio has 8, so with 8 devices one slot isn't heard. */
    ch = dml_channel(sv_cyc, sv_cmask);
    base = DML_SAT_BASE(sv_mbase); NRF_RADIO->BASE1 = sv_mbase;
    uint8_t *pf = (uint8_t *)pw;
    pf[0] = (uint8_t)(DML_SAT_PREFIX + sv_id);
    int k = 1;
    uint16_t m = sv_listen;
    for (int pass = 0; pass < 2; pass++, m = (uint16_t)~m)
      for (int i = 0; i < DML_SLOTS && k < 8; i++) if ((m >> i) & 1) pf[k++] = (uint8_t)(DML_SLOT_PREFIX + i);
    rxa = 0xFF;
  }
  NRF_RADIO->FREQUENCY = sv_ch = ch;
  NRF_RADIO->BASE0 = base; NRF_RADIO->PREFIX0 = pw[0]; NRF_RADIO->PREFIX1 = pw[1];
  NRF_RADIO->RXADDRESSES = rxa;
  sv_endc = end_count();
  NRF_RADIO->PACKETPTR = (uint32_t)sr_buf[0]; sr_cur = 0;   /* this START uses buffer 0; READY points at 1 */
  NRF_RADIO->EVENTS_READY = 0; NRF_RADIO->EVENTS_END = 0; NRF_RADIO->EVENTS_DISABLED = 0;
  NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_START_Msk | RADIO_SHORTS_ADDRESS_RSSISTART_Msk;
  sp_phase = SP_RX;
  fem_rx();
  NRF_RADIO->TASKS_RXEN = 1;
}
/* Stops the receiver; the DISABLED interrupt then starts it on the current channel (sv_rx_start). */
static void sv_retune(void)
{
  NRF_RADIO->SHORTS = 0;
  sp_phase = SP_RETUNE;
  NRF_RADIO->TASKS_DISABLE = 1;
}
/* A packet of this cycle heard at ta, so the cycle can't end before ta + 500 us. Coasting on the period from
   the POLLs (rounded to 50 us) drifts; this moves an end estimated too early back. */
static void sv_seen(uint32_t ta)
{
  if ((int32_t)(ta + 500u - (sv_tcs + sv_period)) > 0) sv_tcs = ta + 500u - sv_period;
}
/* The exact period is the time between one slot's POLLs in consecutive cycles (the announced one is rounded
   down to 50 us). The last POLL heard per slot: */
static GRP_R struct { uint32_t t; uint8_t cyc, per50; } sv_lp[DML_SLOTS];
/* A POLL to slot k heard at ta: take the cycle, the next channel mask and the period from it. */
static void sv_poll_heard(uint8_t k, uint8_t cyc, uint16_t nm, uint8_t per50, uint8_t rssi, uint32_t ta)
{
  sv_heard_ms = ms_ticks; sv_rssi(&sv_mrssi16, rssi);
#if BOARD_HAS_ANTSW
  sv_ant_main(rssi);
#endif
  const uint32_t est = per50 * 50u + 25u;                  /* mid-step: the main rounds down */
  if (cyc != sv_cyc) {                                      /* another cycle on our channel: follow it */
    for (int i = 0; i < DML_SLOTS; i++) kept[i][0].valid = kept[i][1].valid = 0;   /* the kept RESPs are another cycle's */
    sv_cyc = cyc; sv_tcs = ta - TX_ADDR_US; sv_tprev = sv_tcs - est; sv_exact = 0;   /* as if it were the first POLL */
  } else if (!sv_exact && per50 && per50 != sv_p50) sv_tcs = sv_tprev + est;   /* period changed while coasting */
  sv_nmask = nm;
  if (per50) {
    const uint32_t dt = ta - sv_lp[k].t;                    /* one cycle later: exact if nothing changed */
    if ((uint8_t)(sv_lp[k].cyc + 1) == cyc && sv_lp[k].per50 == per50 && dt - est + 26u <= 52u) sv_period = dt;   /* est +- 26 */
    else if (per50 != sv_p50) sv_period = est;
    sv_p50 = per50;
    sv_lp[k].t = ta; sv_lp[k].cyc = cyc; sv_lp[k].per50 = per50;
  }
  sv_seen(ta);
}
/* Slot i's kept RESP of cycle cyc, if any. */
static const kept_t *kept_of(int i, uint8_t cyc)
{
  for (int e = 0; e < 2; e++) {
    const kept_t *x = &kept[i][e]; KEEP_PTR(x);
    if (x->valid && x->cyc == cyc && ms_ticks - x->ms < 40) return x;   /* (40 ms: no stale one from a wrapped cycle) */
  }
  return 0;
}
/* A NEED for us: arms the SREP if anything is wanted, then takes the next cycle's number, mask and start
   from it. Returns 1 if the SREP is armed, 0 to retune for the next cycle. */
static int sv_need(const uint8_t *p, int n, uint8_t rssi, uint32_t ta)
{
  sv_needs++; sv_heard_ms = ms_ticks; sv_need_ms = ms_ticks; sv_rssi(&sv_mrssi16, rssi);
#if BOARD_HAS_ANTSW
  sv_ant_main(rssi);
#endif
  const uint16_t want = (uint16_t)(p[10] | p[11] << 8);
  const uint8_t cap = p[12] > DML_MAXLEN ? DML_MAXLEN : p[12];   /* no more than sr_tx holds */
  int armed = 0;
  const int has_cmd = (p[13] & DML_NEED_F_CMD) != 0;
  if (has_cmd) {                                            /* a relayed command after the expected seqs */
    const int k = DML_NEED_HDR + popc(want);
    if (k + 2 <= n && p[k + 1] && p[k + 1] <= DML_CMD_MAX && k + 2 + p[k + 1] <= n && (!rq_any || p[k] != rq_seen) && !rq_new) {
      memcpy(rq_in, p + k + 2, p[k + 1]); rq_len = p[k + 1]; rq_seen = p[k]; rq_any = 1; rq_new = 1;
    }
  }
  if (want || has_cmd) {
    uint8_t *q = sr_tx + 1;
    uint16_t heard = 0;
    const uint8_t cyc = (uint8_t)(p[2] - 1);               /* the cycle the NEED is about */
    int len = DML_SREP_HDR, k = DML_NEED_HDR;
    for (int i = 0; i < DML_SLOTS; i++) {
      const kept_t *e = kept_of(i, cyc);
      if (e) { heard |= (uint16_t)(1u << i); q[len++] = e->rssi; }
    }
    q[0] = DML_SREP; q[1] = sv_id; q[2] = sv_cyc; q[3] = (uint8_t)heard; q[4] = (uint8_t)(heard >> 8);   /* the main checks the cycle */
    for (int i = 0; i < DML_SLOTS; i++) {
      if (!((want >> i) & 1)) continue;
      if (k >= n) break;
      const uint8_t exp = p[k++] & DML_F_SEQ_MASK;
      for (int m = 0; m < 2; m++) {                         /* the expected answer, then the one after it */
        const uint8_t ws = (uint8_t)((exp + m) & DML_F_SEQ_MASK);
        const kept_t *e = 0;
        int old = 0;                                        /* from this cycle, or else (1) from the one before */
        for (; old < 2; old++) { e = kept_of(i, (uint8_t)(cyc - old)); if (e && (e->b[1 + 2] & DML_F_SEQ_MASK) == ws) break; }
        if (old == 2) continue;
        const uint8_t rl = e->b[0];
        if (len + 2 + rl > cap) break;
        q[len++] = (uint8_t)(i | old << 7); q[len++] = rl; memcpy(q + len, e->b + 1, rl); len += rl;
      }
    }
    if (has_cmd && rq_out_len && len + 3 + rq_out_len <= cap) {   /* the reply to the last command run */
      q[len++] = DML_SREP_CMD; q[len++] = (uint8_t)(rq_out_len + 1); q[len++] = rq_out_seq;
      memcpy(q + len, rq_out, rq_out_len); len += rq_out_len;
    }
    sr_tx[0] = (uint8_t)len;
    const uint32_t t_tx = ta + 4u * (3u + (uint32_t)n) + DML_SREP_TURN_US;   /* NEED end + turnaround */
    if ((int32_t)(t_tx - us_now()) > HX_ARM_MIN_US && len <= cap) {
      NRF_RADIO->SHORTS = 0;
      NRF_RADIO->TASKS_DISABLE = 1;
      NRF_RADIO->PACKETPTR = (uint32_t)sr_tx; NRF_RADIO->TXADDRESS = 0;
      NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
      fem_off();                                            /* PPI_LAUNCH's fork sets the amplifier to TX (Holyiot) */
      NRF_TIMER3->EVENTS_COMPARE[CC_LAUNCH] = 0;
      NRF_TIMER3->CC[CC_LAUNCH] = t_tx; sv_txt = t_tx;
      NRF_PPI->CHENSET = 1u << PPI_LAUNCH;
      if ((int32_t)(t_tx - us_now()) > 0) { sp_phase = SP_TXWAIT; sv_sreps++; armed = 1; }
      else { NRF_PPI->CHENCLR = 1u << PPI_LAUNCH; sp_phase = SP_RETUNE; }   /* start passed while arming: no SREP */
    }
  }
  /* The next cycle: number, channel mask and start; listen to the planned slots first. */
  sv_cyc = p[2]; sv_cmask = sv_nmask = (uint16_t)(p[3] | p[4] << 8);
  const int nostart = p[13] & DML_NEED_F_NOSTART;           /* main's cycle overran: next one starts now */
  const uint32_t tn = nostart ? ta + 4u * (3u + (uint32_t)n) + 300u : ta + (uint32_t)(p[6] | p[7] << 8);
  if (p[5] && p[5] != sv_p50) { sv_period = p[5] * 50u + 25u; sv_p50 = p[5]; }
  sv_tprev = sv_tcs; sv_tcs = tn; sv_exact = !nostart;
  sv_listen = (uint16_t)(p[8] | p[9] << 8);
  sv_cycles++; sv_coast_run = 0;
  return armed;
}
/* Sends sr_tx at t_tx on the current address 0 (the receiver stops first). Returns 1 if armed. */
static int sv_tx_at(uint32_t t_tx)
{
  if ((int32_t)(t_tx - us_now()) <= HX_ARM_MIN_US) return 0;
  sv_txt = t_tx;
  NRF_RADIO->SHORTS = 0;
  NRF_RADIO->TASKS_DISABLE = 1;
  NRF_RADIO->PACKETPTR = (uint32_t)sr_tx; NRF_RADIO->TXADDRESS = 0;
  NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
  fem_off();
  NRF_TIMER3->EVENTS_COMPARE[CC_LAUNCH] = 0;
  NRF_TIMER3->CC[CC_LAUNCH] = t_tx;
  NRF_PPI->CHENSET = 1u << PPI_LAUNCH;
  if ((int32_t)(t_tx - us_now()) > 0) { sp_phase = SP_TXWAIT; return 1; }
  NRF_PPI->CHENCLR = 1u << PPI_LAUNCH; sp_phase = SP_RETUNE; return 0;
}
/* A JOIN from main nb, ending 4*(3+n) us after ta: an auto repeater asks it for a place, or keeps it. Returns 1
   if the SREQ is armed, 0 if it's named (follow it now), -1 to keep listening. */
static int sv_auto_join(const uint8_t *p, int n, uint32_t nb, uint32_t ta)
{
  if (!sv_want || nb != sv_want) return -1;
  if (sv_keep && !sv_confirm) {                             /* renewing: send, whatever the JOIN says */
    sv_keep = 0; sv_ask_ms = ms_ticks - 4000;
  } else if (n >= DML_JOIN_LEN_X && (p[23] & 0x80) && !memcmp(p + 24, &net_base, 4)) {   /* named: our place */
    if (sv_mbase != nb) sv_since_ms = ms_ticks;
    sv_id = p[23] & 1; sv_mbase = nb; sv_confirm = 0;
    return 0;
  }
  if (!sv_confirm && sv_mbase == nb && ms_ticks - sv_ask_ms < 4000) return -1;   /* the JOIN names the other one: wait for ours */
  if (ms_ticks - sv_ask_ms < 60) return -1;               /* a few beacons for the answer */
  if (!sv_confirm) { sv_confirm = 1; sv_asked_first_ms = ms_ticks; }
  sv_ask_ms = ms_ticks;
  uint8_t *q = sr_tx + 1;
  q[0] = DML_SREQ; memcpy(q + 1, &net_base, 4); memcpy(q + 5, &nb, 4);
  const uint32_t id[2] = { NRF_FICR->DEVICEID[1], NRF_FICR->DEVICEID[0] };
  memcpy(q + 9, id, 8); q[17] = BOARD_ID; q[18] = (uint8_t)DONGLE_FW_VERSION; q[19] = (uint8_t)(DONGLE_FW_VERSION >> 8);
  q[20] = (uint8_t)(sv_mrssi16 / 16); q[21] = (uint8_t)link_led();
  sr_tx[0] = DML_SREQ_LEN_X;
  return sv_tx_at(ta + 4u * (3u + (uint32_t)n) + DML_SREP_TURN_US);
}
/* Auto: the main to ask. The one losing the most (what a repeater is for), then the one with fewer repeaters,
   then the strongest; not one that was full in the last 30 s, nor an older main (it can't take one itself). */
static uint32_t sv_choose(uint32_t skip)
{
  int best = -1; int32_t bs = 0;
  for (int i = 0; i < SV_MAINS; i++) {
    if (!sv_mains[i].base || ms_ticks - sv_mains[i].ms > 3000 || sv_mains[i].base == skip || sv_mains[i].reps == 0xFF) continue;
    if (auto_rep && !(sv_mains[i].reps & 0x40)) continue;   /* on its own: only mains with devices */
    if (sv_mains[i].base == sv_full_base && ms_ticks - sv_full_ms < 30000) continue;
    const int loss = sv_mains[i].loss > 100 ? 0 : sv_mains[i].loss;
    const int32_t sc = loss * 1000 - popc(sv_mains[i].reps & 3) * 300 - sv_mains[i].rssi16 / 16;
    if (best < 0 || sc > bs) { best = i; bs = sc; }
  }
  return best < 0 ? 0 : sv_mains[best].base;
}
void RADIO_IRQHandler(void)                                 /* repeaters only: a main never sets INTEN */
{
  sv_isr_ms = ms_ticks;
  if (NRF_RADIO->EVENTS_READY) {
    NRF_RADIO->EVENTS_READY = 0;
    /* START took buffer 0; the next packet uses 1 */
    if (sp_phase == SP_RX) NRF_RADIO->PACKETPTR = (uint32_t)sr_buf[1];
  }
  if (NRF_RADIO->EVENTS_END) {
    NRF_RADIO->EVENTS_END = 0;
    if (sp_phase == SP_RX) {
      uint8_t *b = sr_buf[sr_cur];
      const uint8_t crc = (uint8_t)NRF_RADIO->CRCSTATUS, la = (uint8_t)NRF_RADIO->RXMATCH, rssi = (uint8_t)NRF_RADIO->RSSISAMPLE;
      const uint32_t ta = NRF_TIMER3->CC[CC_ADDR];
      int act = -1;                                         /* -1 keep listening, 0 retune, 1 SREP armed */
      const int n = b[0] > DML_MAXLEN ? DML_MAXLEN : b[0];
      const uint8_t *p = b + 1;
      const uint32_t ec = end_count();
      const int late = ec - sv_endc > 1;                    /* ran after the next END too: its CRC etc. */
      sv_endc = ec;
      if (late || !crc) {}                                  /* drop it */
      else if (sv_search) {
        uint32_t nb; memcpy(&nb, p + 1, 4);
        int aj = -1;
        if (sv_bye && n >= DML_JOIN_LEN && p[0] == DML_JOIN && sv_mbase && nb == sv_mbase) {
          uint8_t *q = sr_tx + 1;
          q[0] = DML_SBYE; memcpy(q + 1, &net_base, 4); memcpy(q + 5, &nb, 4);
          q[9] = sv_auto ? 0 : (uint8_t)(0x80 | (sv_id & 1));
          sr_tx[0] = DML_SBYE_LEN;
          if (sv_tx_at(ta + 4u * (3u + (uint32_t)n) + DML_SREP_TURN_US) == 1) { sv_bye_sent = 1; act = 1; }
        } else if (!sv_bye && n >= DML_JOIN_LEN && p[0] == DML_JOIN) { sv_main_heard(p, n, rssi); if (sv_auto) aj = sv_auto_join(p, n, nb, ta); }
        if (aj == 1) act = 1;
        else if (n >= DML_JOIN_LEN && p[0] == DML_JOIN && sv_mbase && nb == sv_mbase && (!sv_auto || aj == 0)) {
          sv_cyc = (uint8_t)(p[17] + 1); sv_cmask = sv_nmask = (uint16_t)(p[15] | p[16] << 8);
          if (p[18]) { sv_period = p[18] * 50u + 25u; sv_p50 = p[18]; }
          sv_tcs = ta + SAT_JOIN_US - TX_ADDR_US;           /* next cycle: 700 us after the beacon */
          sv_tprev = sv_tcs - sv_period; sv_exact = 1;
          sv_search = 0; sv_heard_ms = ms_ticks; sv_rssi(&sv_mrssi16, rssi);
          act = 0;
        }
      } else if (la == 0) {
        if (n >= DML_NEED_HDR && p[0] == DML_NEED && p[1] == sv_id) act = sv_need(p, n, rssi, ta);
      } else if (p[0] == DML_RESP && n >= DML_RESP_HDR && p[1] < DML_SLOTS) {
        kept_t *e = kept[p[1]]; KEEP_PTR(e);
        if (e[0].valid && e[0].cyc != sv_cyc) e[1] = e[0];  /* (a second RESP in the same cycle replaces the first) */
        e[0].valid = 1; e[0].rssi = rssi; e[0].cyc = sv_cyc; e[0].ms = ms_ticks; memcpy(e[0].b, b, (size_t)n + 1);
        sv_heard[p[1]]++; sv_rssi(&sv_rssi16[p[1]], rssi); sv_heard_ms = ms_ticks;
        sv_seen(ta);
      } else if (p[0] == DML_POLL && n >= DML_POLL_HDR && p[1] < DML_SLOTS) sv_poll_heard(p[1], p[3], (uint16_t)(p[4] | p[5] << 8), p[6], rssi, ta);
      if (act == 0) sv_retune();
      else if (act < 0) { NRF_RADIO->PACKETPTR = (uint32_t)b; sr_cur ^= 1; }   /* for the packet after the next one */
    }
  }
  if (NRF_RADIO->EVENTS_DISABLED) {
    NRF_RADIO->EVENTS_DISABLED = 0;
    const uint8_t ph = sp_phase;
    if (ph == SP_TXWAIT) sp_phase = SP_TXON;               /* receiver off: the compare starts the SREP */
    else if (ph != SP_OFF) {                                /* SREP sent, retune, or the receiver stopped: listen */
      if (ph == SP_TXON) { NRF_PPI->CHENCLR = 1u << PPI_LAUNCH; fem_off(); }
      sv_rx_start();
    }
  }
  (void)NRF_RADIO->EVENTS_DISABLED;
}
static void sv_begin(void)   /* (re)start the repeater: look for the main's JOIN beacon */
{
  radio_off();
  sp_phase = SP_OFF;
  /* TinyUSB stops the crystal when VBUS drops (a weak charger), and the radio needs it */
  if (!(NRF_CLOCK->HFCLKSTAT & CLOCK_HFCLKSTAT_SRC_Msk)) NRF_CLOCK->TASKS_HFCLKSTART = 1;
  sv_search = 1; sv_started = 1; sv_listen = 0;
  sv_auto = !pairs.r.role || pairs.r.main_base == 0;      /* a normal dongle can retain a former pin */
  if (!sv_auto) { sv_mbase = pairs.r.main_base; sv_id = pairs.r.sat_id; }
  else { sv_mbase = 0; sv_want = 0; sv_confirm = 0; }
  sv_heard_ms = sv_isr_ms = ms_ticks;
  __disable_irq();
  sv_rx_start();                                            /* clears the three events: no interrupt for an old one */
  NRF_RADIO->INTENSET = RADIO_INTENSET_READY_Msk | RADIO_INTENSET_END_Msk | RADIO_INTENSET_DISABLED_Msk;
  __enable_irq();
}
/* link_poll for a repeater. It never blocks, so it runs without a USB host. Moves to the next cycle when no
   NEED came, and goes back to the JOIN beacon after 1 s without hearing the main. */
static void sat_poll(void)
{
  /* No radio interrupt for 3 s: start over. Compared signed, because the interrupt can set sv_isr_ms to a
     newer tick than the ms_ticks read just before it. */
  if (!sv_started || (int32_t)(ms_ticks - sv_isr_ms) > 3000) sv_begin();
  __disable_irq();
  /* an SREP that never finished */
  if (sp_phase >= SP_TXWAIT && (int32_t)(us_time() - sv_txt) > 3000) {   /* (from its start: sv_tcs is stale while searching) */   /* (SP_TXWAIT or SP_TXON) */
    NRF_PPI->CHENCLR = 1u << PPI_LAUNCH;
    if (NRF_RADIO->STATE == RADIO_STATE_STATE_Disabled) sv_rx_start(); else sv_retune();
  }
  if (sv_auto && sp_phase == SP_RX) {
    if (sv_confirm && ms_ticks - sv_asked_first_ms > 2000) {   /* no place given: full, or it doesn't hear us */
      sv_full_base = sv_want; sv_full_ms = ms_ticks; sv_want = 0; sv_mbase = 0; sv_confirm = 0;
    }
    if (!sv_want && sv_search && ms_ticks - sv_kept_ms > 1000) { sv_want = sv_choose(0); sv_kept_ms = ms_ticks; }
    if (sv_mbase && !sv_search && ms_ticks - sv_kept_ms > 4000) {   /* keep the place: ask again from the JOIN */
      sv_keep = 1; sv_kept_ms = ms_ticks; sv_search = 1; sv_retune();
    }
    /* Once a minute: move to a main losing much more than ours (what we hear while keeping the place) */
    if (sv_mbase && !sv_confirm && ms_ticks - sv_since_ms > 60000) {
      sv_since_ms = ms_ticks;
      const uint32_t o = sv_choose(sv_mbase);
      int lo = -1, lc = 0;
      for (int i = 0; i < SV_MAINS; i++) {
        if (sv_mains[i].base == o) lo = sv_mains[i].loss > 100 ? 0 : sv_mains[i].loss;
        if (sv_mains[i].base == sv_mbase) lc = sv_mains[i].loss > 100 ? 0 : sv_mains[i].loss;
      }
      if (o && lo >= lc + 10) { sv_mbase = 0; sv_want = o; sv_search = 1; sv_retune(); }
    }
  }
#if BOARD_HAS_ANTSW
  /* searching: the other antenna for a while (sv_ant_next), unless a mode forces one */
  if (sp_phase == SP_RX && sv_search && ant_p.mode == ANTSEL_AUTO && ms_ticks - sv_ant_ms >= SV_ANT_SEARCH_MS) sv_retune();
#endif
  if (sp_phase == SP_RX && !sv_search) {
    if (ms_ticks - sv_heard_ms > 1000) { sv_search = 1; sv_retune(); }
    /* just before the next start (its ADDRESS: +64) */
    else if ((int32_t)(us_time() - (sv_tcs + sv_period - 60u)) > 0) {
      sv_cyc++; sv_cmask = sv_nmask; sv_tprev = sv_tcs; sv_tcs += sv_period; sv_exact = 0; sv_cycles++;
      if (++sv_coast_run >= SV_COAST_MAX) { sv_coast_run = 0; sv_search = 1; }   /* no NEEDs: resync from the beacon */
      sv_retune();
    }
  }
  __enable_irq();
}
int link_led_always(void)
{
  return (pairs.r.flags & ROLE_F_LED_ALWAYS) != 0;
}
int link_led(void)                                          /* for main.c's LED, see link.h */
{
  if (!role_run) return -1;
  if (!sv_mbase || (sv_search && ms_ticks - sv_heard_ms > 1000)) return 0;
  if (sv_mrssi16 / 16 >= SAT_WEAK_DBM) return 3;
  return ms_ticks - sv_need_ms < 300 ? 2 : 1;
}
/* What the status light shows, for main.c to dim it when nothing changes: which devices are connected,
   or the repeater's state with live and standby told apart over a few seconds (gaps in traffic are normal). */
uint32_t link_led_state(void)
{
  if (role_run) {
    const int r = link_led();
    return 0x10000u | (uint32_t)(r == 1 || r == 2 ? (ms_ticks - sv_need_ms < 5000 ? 2 : 1) : r);
  }
  uint32_t connected = 0;
  for (int i = 0; i < DML_SLOTS; i++) if ((pairs.used >> i) & 1 && sl[i].active) connected |= 1u << i;
  return connected;
}
int link_pairing(void) { return ms_ticks < pairing_until_ms; }
#if BOARD_HAS_BUTTON
/* The board's button (main.c): pairing opened as the host's pair command (0x24) opens it with no slot and no "any",
   so the first device in pairing mode goes to the first free slot. A repeater never opens a network: 0. */
int link_pair_open(uint8_t secs)
{
  if (pairs.r.role) return 0;
  pairing_until_ms = ms_ticks + 1000u * secs;
  pair_target = 0xFF; pair_any = 0;
  return 1;
}
#endif

/* ---------------- main-loop entry points ---------------- */
void link_init(void)
{
  NRF_TIMER3->MODE = 0; NRF_TIMER3->BITMODE = 3; NRF_TIMER3->PRESCALER = 4;   /* 1 MHz */
  NRF_TIMER3->TASKS_CLEAR = 1; NRF_TIMER3->TASKS_START = 1;
  NRF_CLOCK->EVENTS_HFCLKSTARTED = 0; NRF_CLOCK->TASKS_HFCLKSTART = 1;
  uint32_t t = us_now(); while (!NRF_CLOCK->EVENTS_HFCLKSTARTED && us_now() - t < 5000) {}
  NRF_RADIO->POWER = 1;
  NRF_RADIO->MODE = RADIO_MODE_MODE_Nrf_2Mbit;
  NRF_RADIO->MODECNF0 = RADIO_MODECNF0_RU_Fast << RADIO_MODECNF0_RU_Pos;   /* 40 us ramp-up */
  NRF_RADIO->TXPOWER = RADIO_TXPOWER;
  NRF_RADIO->PCNF0 = (8 << RADIO_PCNF0_LFLEN_Pos) | (RADIO_PCNF0_PLEN_8bit << RADIO_PCNF0_PLEN_Pos);
  NRF_RADIO->PCNF1 = (DML_MAXLEN << RADIO_PCNF1_MAXLEN_Pos) | (4 << RADIO_PCNF1_BALEN_Pos) |
                     (RADIO_PCNF1_ENDIAN_Big << RADIO_PCNF1_ENDIAN_Pos);
  NRF_RADIO->CRCCNF = RADIO_CRCCNF_LEN_Two; NRF_RADIO->CRCINIT = 0xFFFF; NRF_RADIO->CRCPOLY = 0x11021;
  NRF_RADIO->INTENCLR = 0xFFFFFFFF;
  uint32_t h = NRF_FICR->DEVICEID[0] * 2654435761u ^ NRF_FICR->DEVICEID[1];
  net_base = (h & 0x7F7F7F7Fu) | 0x01010101u;               /* per-dongle network address */
  fem_init();
  /* PPI, see the top of the file. The compare start and the one-shot turnaround stay off until an exchange
     arms them; the other channels are always on. Group 0 holds the turnaround (and the amplifier's, Holyiot);
     PPI_TURN's fork disables the group at the first DISABLED, so each fires once. */
  NRF_PPI->CHENCLR = 1u << PPI_LAUNCH | 1u << PPI_TURN;
  NRF_PPI->CH[PPI_LAUNCH].EEP = (uint32_t)&NRF_TIMER3->EVENTS_COMPARE[CC_LAUNCH];
  NRF_PPI->CH[PPI_LAUNCH].TEP = (uint32_t)&NRF_RADIO->TASKS_TXEN;
#if BOARD_HAS_FEM
  NRF_PPI->FORK[PPI_LAUNCH].TEP = (uint32_t)&NRF_GPIOTE->TASKS_SET[FEM_GT_CTX];   /* amplifier TX on (fem_tx) */
  NRF_PPI->CHG[HX_GROUP] = 1u << PPI_TURN | 1u << FEM_PPI;
#else
  NRF_PPI->FORK[PPI_LAUNCH].TEP = 0;
  NRF_PPI->CHG[HX_GROUP] = 1u << PPI_TURN;
#endif
  NRF_PPI->CH[PPI_TURN].EEP = (uint32_t)&NRF_RADIO->EVENTS_DISABLED;
  NRF_PPI->CH[PPI_TURN].TEP = (uint32_t)&NRF_RADIO->TASKS_RXEN;
  NRF_PPI->FORK[PPI_TURN].TEP = (uint32_t)&NRF_PPI->TASKS_CHG[HX_GROUP].DIS;
  NRF_PPI->CH[PPI_ADDR].EEP = (uint32_t)&NRF_RADIO->EVENTS_ADDRESS;
  NRF_PPI->CH[PPI_ADDR].TEP = (uint32_t)&NRF_TIMER3->TASKS_CAPTURE[CC_ADDR];
  NRF_PPI->CH[PPI_TXRDY].EEP = (uint32_t)&NRF_RADIO->EVENTS_TXREADY;
  NRF_PPI->CH[PPI_TXRDY].TEP = (uint32_t)&NRF_TIMER3->TASKS_CAPTURE[CC_TXRDY];
  NRF_TIMER2->TASKS_STOP = 1; NRF_TIMER2->MODE = 2; NRF_TIMER2->BITMODE = 3;   /* RADIO END counter */
  NRF_TIMER2->TASKS_CLEAR = 1; NRF_TIMER2->TASKS_START = 1;
  NRF_PPI->CH[PPI_ENDCNT].EEP = (uint32_t)&NRF_RADIO->EVENTS_END;
  NRF_PPI->CH[PPI_ENDCNT].TEP = (uint32_t)&NRF_TIMER2->TASKS_COUNT;
  NVIC_SetPriority(RADIO_IRQn, 1);                          /* above USBD (2), below SysTick (0) */
  NVIC_ClearPendingIRQ(RADIO_IRQn); NVIC_EnableIRQ(RADIO_IRQn);   /* a main never sets INTEN: no interrupts */
  NRF_PPI->CHENSET = 1u << PPI_ADDR | 1u << PPI_TXRDY | 1u << PPI_ENDCNT;
  pairs_load(); sat_on = pairs.r.sat_mask;
  for (int i = 0; i < DML_SLOTS; i++) { sl[i].last_seq = 7; sl[i].dseq = 0; sl[i].lat_state = 0xFF; sl[i].tst_state = 0xFF; sl[i].tst_mask = 0xFF; }
#if BOARD_HAS_ANTSW
  for (int i = 0; i < DML_SLOTS; i++) antsel_reset(&ant_sl[i]);   /* (pref A: zeroed) */
  for (int k = 0; k < DML_SAT_MAX; k++) antsel_reset(&ant_rep[k]);
  antsel_reset(&ant_main);
#endif
}

/* A main with no devices: listens on the join channel for a JOIN from another main that has some. */
static int hear_busy_main(uint32_t us)
{
  radio_off();
#if BOARD_HAS_ANTSW
  ant_set(ant_join(&ant_listen_tog));
#endif
  NRF_RADIO->FREQUENCY = DML_JOIN_CHANNEL;
  NRF_RADIO->BASE0 = DML_JOIN_BASE; NRF_RADIO->PREFIX0 = DML_JOIN_PREFIX; NRF_RADIO->RXADDRESSES = 1;
  NRF_RADIO->PACKETPTR = (uint32_t)pkt_rx;
  NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk;
  NRF_RADIO->EVENTS_END = 0;
  fem_rx();
  NRF_RADIO->TASKS_RXEN = 1;
  const uint32_t t0 = us_now();
  int found = 0;
  while (!found && us_now() - t0 < us) {
    if (NRF_RADIO->EVENTS_END) {
      NRF_RADIO->EVENTS_END = 0;
      const uint8_t *p = pkt_rx + 1;
      uint32_t nb; memcpy(&nb, p + 1, 4);
      if (NRF_RADIO->CRCSTATUS && pkt_rx[0] >= DML_JOIN_LEN + 2 && p[0] == DML_JOIN && nb != net_base && (p[22] & 0x40)) found = 1;
      else NRF_RADIO->TASKS_START = 1;
    }
    if (idle_hook) idle_hook();
  }
  radio_off();
  return found;
}
/* An auto repeater with devices paired: its own JOIN, so a device of its that turns on can find it. Returns 1 if
   one did (then it's a dongle again). */
static int own_join(void)
{
  NRF_RADIO->INTENCLR = 0xFFFFFFFF;
  radio_off();
  join_beacon(0);
  radio_off();
  NVIC_ClearPendingIRQ(RADIO_IRQn);
  for (int i = 0; i < DML_SLOTS; i++) if ((pairs.used >> i) & 1 && sl[i].active) return 1;
  __disable_irq();
  sv_rx_start();
  NRF_RADIO->INTENSET = RADIO_INTENSET_READY_Msk | RADIO_INTENSET_END_Msk | RADIO_INTENSET_DISABLED_Msk;
  __enable_irq();
  return 0;
}
/* Each device's link key, from the secret (BLAKE2s keyed with it). */
static void au_dev_key(const uint8_t id[8], uint32_t epoch, uint8_t key[16])
{
  ohauth_b2s_t c;
  const uint8_t m[16] = { 'o', 'h', 'd', 'k', id[0], id[1], id[2], id[3], id[4], id[5], id[6], id[7],
                          (uint8_t)epoch, (uint8_t)(epoch >> 8), (uint8_t)(epoch >> 16), (uint8_t)(epoch >> 24) };
  ohauth_b2s_init(&c, 16, plist.master, 32); ohauth_b2s_update(&c, m, sizeof m); ohauth_b2s_final(&c, key);
}
static uint32_t ent_epoch(int e) { return plist.e[e].key | (uint32_t)plist.ep_hi[e] << 16; }
static uint32_t au_next_epoch(void)                       /* reserved 256 at a time: a flash save per 256 exchanges */
{
  if (kx_issued >= plist.kx_reserved) { plist.kx_reserved = kx_issued + 256u; pairs_save(); }
  return ++kx_issued;
}
/* Drops downlink a keyed device won't take (sent without a tag): what's queued, and a batch it refused. */
static void au_purge(slot_t *s, int in_flight)
{
  if (in_flight) s->down_sent = 0;                          /* (refused: not taken, dseq unchanged on both sides) */
  if (!s->down_sent) { s->down_len = 0; s->au_bctr = 0; s->au_w_end = 0; }
  else s->down_len = s->down_sent;
}
/* For the host (cmd 0x29 byte 0, bits 2-4): 0 not said (a radio without link keys), 1 no key, 2 exchanging, 3 keyed
   (and shown to it: tagged), 4 another dongle's key (pair it again), 5 keyed, its 'N' not checked yet. */
static uint8_t au_state(const slot_t *s)
{
  if (!s->au_have) return 0;
  if (s->au_kx) return 2;
  if (s->au_bad) return 4;
  if (s->au_on && s->au_dev_keyed) return 3;
  return s->au_dev_keyed ? 5 : 1;
}
/* Hands the device a new key (a new epoch's), plainly: pending until its tagged 'N' shows it has it. */
static void au_offer(slot_t *s, int e)
{
#ifdef AU_NO_KX
  return;                                                  /* rescue build: no keys handed out */
#endif
  if (tst_flags & DML_TST_KEYS_OFF) return;                /* testing: none either */
  s->au_pend = au_next_epoch(); au_pe[e] = s->au_pend;
  au_dev_key(s->au_id, s->au_pend, s->au_pkey);
  uint8_t f[18] = { DML_AIR_UPD, 'w' }; memcpy(f + 2, s->au_pkey, 16);
  s->au_on = 0;
  if (s->au_dev_keyed) au_purge(s, 0);
  if (down_push(s, f, sizeof f)) { s->au_w_end = s->down_len; s->au_kx = 2; s->au_kx_ms = ms_ticks | 1u; }
  else s->au_pend = 0;
}
/* From link_poll: each slot's 'N' and key handouts (the slow part: key derivation). A handout gives a
   pending key; the device's key only changes here once its 'N' shows it has the new one, so an 'N' anyone sends for it
   ("no key") never cuts the real device off. */
static void au_tick(void)
{
  STALL_MARK(SM_AUTH);
  for (int k = 0; k < DML_SLOTS; k++) {
    slot_t *s = &sl[k];
    if (!s->active) continue;                               /* (a guest too: au_id is its own) */
    const int e = ent_find(s->au_id);
    if (e < 0) continue;
    const uint32_t conf = ent_epoch(e);
    if (s->au_kx && s->au_kx != 3 && au_age(s->au_kx_ms) > (int32_t)AU_KX_MS) {   /* not answered: as before it */
      s->au_kx = 0; s->au_pend = 0; s->au_on = 0;
      static const uint8_t n[2] = { DML_AIR_UPD, 'n' };     /* its 'N' says where it stands */
      down_push(s, n, 2);
    }
    if (s->au_wait && (!s->au_ask_ms || au_age(s->au_ask_ms) >= 1000)) {   /* asked again: its 'N' decides */
      static const uint8_t n[2] = { DML_AIR_UPD, 'n' };
      if (down_push(s, n, 2)) { s->au_wait = 0; s->au_ask_ms = ms_ticks | 1u; }
    }
    if (s->au_kx == 3) {                                    /* the key went over: a tagged 'n' asks for its 'N' */
      static const uint8_t n[2] = { DML_AIR_UPD, 'n' };
      if (down_push(s, n, 2)) { s->au_kx = 4; s->au_kx_ms = ms_ticks | 1u; }
      continue;
    }
    if (!s->au_n_due) continue;
    s->au_n_due = 0;
    const uint8_t *f = s->au_n, flags = f[10];
    if (!s->au_have || memcmp(s->au_nonce, f + 2, 8)) {     /* a new session: counting starts over */
      memcpy(s->au_nonce, f + 2, 8); s->au_ctr = 0; s->au_bctr = 0;
    }
    s->au_have = 1;
    s->au_dev_keyed = (flags & OHAUTH_F_KEYED) ? 1 : 0;
    uint8_t t[8], key[16];
    const int tagged = s->au_dev_keyed && s->au_n_len == OHAUTH_N_LEN + 8;
    if (tagged && !s->au_pend && au_pe[e]) {                /* an exchange from an earlier session of it */
      s->au_pend = au_pe[e]; au_dev_key(s->au_id, s->au_pend, s->au_pkey);
    }
    if (tagged && s->au_pend) {                             /* the exchange's key: it's the device's now */
      ohauth_n_tag(s->au_pkey, s->au_nonce, flags, t);
      if (ohauth_eq8(t, f + 11)) {
        au_pe[e] = 0;
        if (!s->au_proved) {                                /* (a new session: it waits for a tag) */
          static const uint8_t kf[2] = { DML_AIR_UPD, 'k' };
          down_push(s, kf, 2);
        }
        plist.e[e].key = (uint16_t)s->au_pend; plist.ep_hi[e] = (uint16_t)(s->au_pend >> 16); pairs_dirty = 1;
        memcpy(s->au_key, s->au_pkey, 16); s->au_pend = 0; s->au_proved = 1;   /* (its tagged 'n' showed it) */
        s->au_on = 1; s->au_bad = 0; s->au_kx = 0; s->au_pair_ms = 0;
        if (flags & OHAUTH_F_REJECTED) au_purge(s, 1);
        continue;
      }
    }
    if (tagged && conf) {                                   /* the key it had: as it was (any exchange is dropped) */
      au_dev_key(s->au_id, conf, key);
      ohauth_n_tag(key, s->au_nonce, flags, t);
      if (ohauth_eq8(t, f + 11)) {
        memcpy(s->au_key, key, 16); s->au_on = 1; s->au_bad = 0;
        if (!s->au_proved) {                                /* tagged: it shows the device we have its key */
          static const uint8_t kf[2] = { DML_AIR_UPD, 'k' };
          if (down_push(s, kf, 2)) s->au_proved = 1;
        }
        if (s->au_kx >= 2) { s->au_kx = 0; s->au_pend = 0; }
        au_pe[e] = 0;                                       /* (it kept the key it had) */
        if (flags & OHAUTH_F_REJECTED) au_purge(s, 1);
        continue;
      }
    }
    s->au_on = 0;
    if (s->au_dev_keyed) {                                  /* untagged it refuses an update: that can't wait */
      int prot = 0;
      for (int k = 0; k < s->down_len; k += 1 + s->down_buf[k]) prot |= au_prot_frame(s->down_buf + k);
      if (prot) au_purge(s, 1);
    }
    if (s->au_kx) continue;                                 /* an exchange under way */
    /* No key of ours: an exchange if it takes one (no key, or it just paired). Otherwise it has another dongle's key:
       it must pair again (au_bad, for the host). */
    if (!(flags & OHAUTH_F_KEYABLE)) { s->au_bad = s->au_dev_keyed; continue; }
    s->au_bad = 0;
    const int window = s->au_pair_ms && au_age(s->au_pair_ms) < (int32_t)OHAUTH_PAIR_WINDOW_MS;
    const int32_t gap = (int32_t)(conf && !window ? AU_KX_GAP_KEYED_MS : AU_KX_GAP_MS);
    if (!(flags & OHAUTH_F_READY) || (s->au_kx_ms && au_age(s->au_kx_ms) < gap)) {
      s->au_wait = 1;                                       /* not yet: asked again in a second (above), until it is */
      continue;
    }
    s->au_wait = 0;
    au_offer(s, e);
  }
}
void link_poll(void)
{
  STALL_MARK(SM_POLL);
  load_tick();
  guest_tick();
  if (pairs_dirty) { pairs_dirty = 0; pairs_save(); }
  if (sv_state) pairs_step();
  au_tick();
  if (!link_on) { radio_off(); sv_started = 0; return; }
  /* role changed (0x3F): restart in it */
  if (pairs.r.role || (pairs.r.flags & ROLE_F_NO_AUTO)) auto_rep = 0;
  if (auto_rep) {
    if (ms_ticks < pairing_until_ms || ms_ticks - auto_busy_ms > AUTO_ALONE_MS) auto_rep = 0;
    else if (pairs.used && sp_phase == SP_RX && ms_ticks - auto_own_ms >= AUTO_OWN_JOIN_MS) {
      auto_own_ms = ms_ticks;
      if (own_join()) { auto_rep = 0; own_dev_ms = ms_ticks; }
    }
  }
  const uint8_t want_role = pairs.r.role ? 1 : auto_rep;
  if (role_run == 1 && want_role == 0 && sv_started && sv_mbase) {
    /* Leaving its main: it tells it first (SBYE to its next JOIN, on the join channel), or gives up after 300 ms. */
    if (!sv_bye) {
      __disable_irq();
      sv_bye = 1; sv_bye_sent = 0; bye_until_ms = ms_ticks + 300;
      sv_search = 1; sv_retune();
      __enable_irq();
    }
    if (!sv_bye_sent && (int32_t)(ms_ticks - bye_until_ms) < 0) { sat_poll(); return; }
    if (sv_bye_sent && sp_phase >= SP_TXWAIT && (int32_t)(ms_ticks - bye_until_ms) < 0) { sat_poll(); return; }   /* on the air */
  }
  sv_bye = 0;
  if (role_run != want_role) {
    NRF_RADIO->INTENCLR = 0xFFFFFFFF; radio_off(); NVIC_ClearPendingIRQ(RADIO_IRQn);
    role_run = want_role; sv_started = 0;
  }
  if (role_run) { sat_poll(); return; }                     /* a repeater never sends a JOIN or POLL */
  tmode = tmode_req; adaptive = tmode & 1;                  /* a mode change (0x2D) applies here */
  const int hw = tmode == 3;
  /* TDMA plan, rebuilt each cycle from the connected slots: the k-th polled at t_c + k*slot_us, then the
     join window. Radios don't need their place in it: they listen for their own address and take the
     period from each POLL, so the plan can change from one cycle to the next. */
  plan = 0;
  int n = 0;
  for (int i = 0; i < DML_SLOTS; i++) {
    if (sl[i].skip_until && !slot_skipping(&sl[i])) sl[i].skip_until = 0;   /* over (and no wrap later) */
    /* A skipping slot keeps its place, with no POLL in it: the cycle's length and every other
       slot's time stay as they were (and so does where they fall against another dongle's). */
    if (((pairs.used >> i) & 1) && sl[i].active && !((test_skip >> i) & 1)) { plan |= 1u << i; n++; }
  }
  /* bigger responses amortise the ~450 us per-slot overhead: 6 x 120 B = 6.3 ms cycle, ~18 kB/s per device
     (72 B gave 12.9 kB/s, too little headroom for resends; queues overflowed). 7-8 devices: 176 B, 9.9 ms
     and ~17.7 kB/s each at 8, over the ~13 kB/s a device sends at its worst (LH1, two bases) */
  plan_n = n;
  if (auto_may_listen(n)) {
    auto_listen_ms = ms_ticks;
    if (hear_busy_main(AUTO_LISTEN_US)) { auto_rep = 1; auto_busy_ms = ms_ticks; return; }   /* a repeater from the next call */
  }
  /* Find other mains, or reacquire the leader when the scheduled listens have gone quiet. */
  if (sy_discover_due(n)) {
    sy_disc_ms = ms_ticks;
    sy_listen(us_now() + sy_discover_us(), 1, sy_mode == SY_FOLLOW);
  }
  if (ms_ticks - sizing_ms >= 2000) { sizing_ms = ms_ticks; sizing_eval(&sizing); }
  max_resp = (uint8_t)sizing_resp(&sizing, n);   /* sizing.h: the size for this many devices, or large answers while saturated */
  if (lat_level == 1) max_resp = (uint8_t)sizing_base(n);   /* low latency: never the large answers (up to ~2.4 ms more cycle) */
  /* The cycle goes out as one byte of 50 us (POLL p[6], JOIN p[18]): 12.75 ms at most. Nine or ten devices with
     large answers made it longer, the byte wrapped, and every device hopped on a wrong clock and missed polls.
     So with many devices the answers stay short enough for it: 10 -> 188 B, 9 -> 222 B, 8 or fewer unchanged. */
  if (n) {                                                  /* (and the repeater reserve, when in use) */
    const int cap = (int)(((PERIOD_MAX_US - 700u - sat_r) / (uint32_t)n - 450u) / 4u);
    if (max_resp > cap) max_resp = (uint8_t)cap;
  }
  /* Each slot's share of the cycle: what the slowest exchange of the last 32 cycles took plus a guard,
     not the worst case (450 us + 4 us per byte of a full answer, kept as the bound). Answers are
     rarely full, so the cycle is shorter and every device is polled more often. Off: cmd 0x2D 0. */
  const uint32_t worst = 450u + 4u * max_resp;
  /* A Tracker 1.0's answer sometimes starts late (its nRF51's turnaround varies): with the plain guard ~1.8 % of
     its answers ran past the slot and were lost, on every channel. 100 us more: ~1.2 %, at ~14 % fewer polls. */
  uint32_t guard = SLOT_GUARD_US;
  for (int k = 0; k < DML_SLOTS; k++) if (sl[k].active && !sl[k].batch) { guard += SLOW_RADIO_GUARD_US; break; }
  slot_us = adaptive && ex_budget ? (ex_budget + guard < worst ? ex_budget + guard : worst) : worst;
  ru_tick();
  sat_on_b = (uint8_t)sat_on; ru_on_b = ru_on;
  const int sat = (sat_on && ru_on) || sat_r || rc_state == 1;   /* once per cycle: the mask command can run mid-cycle */
  /* in step with other dongles: their shared slot (answers kept short enough for it) */
  /* (what its exchanges take, measured: the worst case halved the poll rate) */
  sy_need_slot = (uint16_t)slot_us; sy_need_n = (uint8_t)n;
  {                                                         /* its repeaters' room, the join window kept clear */
    uint32_t r = sat_on && ru_on ? sat_reserve() : 0u;
    if (rc_state == 1 && r < RC_RESERVE_US) r = RC_RESERVE_US;   /* a relayed command's reply (before the window: */
    if (r) r += SAT_JOIN_US - SAT_TAIL_US;                       /* in step the NEEDs end ahead of it too) */
    else if (sat_on && ru_on) r = SAT_PROBE_US;               /* all absent: one short probe before JOIN */
    r = (r + 7u) / 8u;
    sy_need_r8 = (uint8_t)(r > 255u ? 255u : r);
  }
  sy_decide(n, sat);
  const int sync = sy_mode != SY_ALONE && sy_slot8;
  if (sync) {
    const uint32_t own = slot_us;
    slot_us = sy_slot8 * 8u;
    /* the shared slot shorter than its own: answers kept short enough for it */
    if (own > slot_us && worst > slot_us) max_resp = (uint8_t)(slot_us > 450u + 4u * 32u ? (slot_us - 450u) / 4u : 32u);
    sy_cnt = (uint8_t)((sy_cnt + 1u) % SYNC_EVERY);
  }
  if (sync && n > (int)sy_n && sy_n) {                      /* (n, sy_need_n, max_resp: still the whole count) */
    uint32_t keep = 0; int c = 0, last = sy_trim_rr;
    for (int j = 0; j < DML_SLOTS && c < (int)sy_n; j++) {
      const int i = (sy_trim_rr + j) % DML_SLOTS;
      if ((plan >> i) & 1) { keep |= 1u << i; c++; last = i; }
    }
    sy_trim_rr = (uint8_t)((last + 1) % DML_SLOTS);
    plan = keep; sy_trims++;
  }
  /* Each slot as long as its own device needs: only a Tracker 1.0's has the extra guard, so with one on, the
     Index family's slots stay short. In step and with repeaters every slot is the same (the shared slot, the
     NEEDs' timing); slot_us is the longest. */
  {
    const int each = !sync && !sat && adaptive && ex_budget;
    uint32_t longest = 0;
    for (int i = 0; i < DML_SLOTS; i++) {
      if (!((plan >> i) & 1)) continue;
      uint32_t len = slot_us;
      if (each) {
        len = ex_budget + SLOT_GUARD_US + (sl[i].batch ? 0u : SLOW_RADIO_GUARD_US);
        if (len > worst) len = worst;
      }
      slot_len[i] = (uint16_t)len;
      if (len > longest) longest = len;
    }
    if (each && longest) slot_us = longest;
  }
  /* The join window (700 us) only in the cycles that send a JOIN beacon (every 20 ms): every cycle kept
     it, and at a 4.5 ms cycle three in four carried 700 us of nothing (15% of the cycle, longer between
     each device's polls). The others end JOIN_TAIL_US after their last slot. Radios take the period from
     each POLL and find their polls by address, so cycles of two lengths are no trouble to them. With
     repeaters every cycle keeps it: their SREPs use it, and the cycle has to stay steady (sat_reserve). */
  int join = ms_ticks - last_join_ms >= 20;
  period_us = (sat || join || test_join_always ? 700u : JOIN_TAIL_US);
  for (int i = 0; i < DML_SLOTS; i++) if ((plan >> i) & 1) period_us += slot_len[i];
  /* A radio without batches (the Tracker 1.0's nRF51) can't turn around in a short cycle: alone on the dongle
     (~0.8 ms) it heard only every other POLL. The cycle stays at least SLOW_RADIO_US while one is on. */
  for (int k = 0; k < DML_SLOTS; k++)
    if (sl[k].active && !sl[k].batch && period_us < SLOW_RADIO_US) { period_us = SLOW_RADIO_US; break; }
  /* At least MIN_CYCLE_US: alone or with one other, a device was polled every ~0.7 ms, too often for its receiver to
     sleep between polls (radio 0x6A000039: it does from ~1 ms up); an Index controller drew ~12 mA more for it.
     Half a millisecond more of data age on average, only on a dongle with one or two devices. */
  if (period_us < MIN_CYCLE_US) period_us = MIN_CYCLE_US;
  if (sync) period_us = sy_period();                        /* fixed: the window every cycle */
  /* no device connected: safe to save */
  if (lat_level > 1) lat_level = (pairs.r.flags & ROLE_F_LAT_MASK) ? 1 : 0;   /* loaded by now */
  if (!plan) { sat_save(); lat_save(); }
  if (sat && sync) {                                        /* in step: the shared room, the cycle fixed */
    sat_r = sy_r8 * 8u; sat_len = period_us; sat_next_ok = 0;
  } else if (sat) {                                         /* repeaters in use: room for NEEDs and SREPs */
    join_cyc = join_cyc || ms_ticks - last_join_ms + (period_us + 999u) / 1000u >= 20u;
    uint32_t want_r = sat_on && ru_on ? sat_reserve() : 0u;   /* by <= 8 us a cycle, so devices don't drift */
    if (rc_state == 1 && want_r < RC_RESERVE_US) want_r = RC_RESERVE_US;
    sat_r = want_r > sat_r + 8u ? sat_r + 8u : want_r + 8u < sat_r ? sat_r - 8u : want_r;
    /* at most PERIOD_MAX_US: the POLL sends period/50 in a byte (period_us alone is within it: max_resp's cap) */
    sat_len = period_us + sat_r <= PERIOD_MAX_US ? period_us + sat_r : PERIOD_MAX_US;
    const uint32_t pr = sat_next_t - t_c;                   /* keep the start the last NEED announced */
    if (sat_next_ok && pr > 0 && pr <= PERIOD_MAX_US) period_us = cycle_len = pr;
    else period_us = sat_len;
  } else sat_next_ok = 0;
  t_c += cycle_len;                                         /* the previous cycle's own length */
  cycle_len = period_us;
  late_tick(period_us, sat);                                /* off while relaying: early POLLs doubled the loss */
  const int32_t late = (int32_t)(us_now() - t_c);
  if (sync && late > (int32_t)period_us && late < (int32_t)(64u * period_us))
  {                                                         /* in step and held up (USB, flash): skip the cycles missed */
    /* Whole cycles, so it stays on the shared grid: a new start at once missed the leader's beacons (a follower),
       or moved every follower's (the leader). The devices missed their POLLs and are placed again (rebase_slots). */
    const uint32_t k = (uint32_t)late / period_us;
    t_c += k * period_us;
    if (sy_mode != SY_FOLLOW) sy_cnt = (uint8_t)((sy_cnt + k) % SYNC_EVERY);
    rebase_slots = pairs.used;
    sy_behind++;
    if (sy_mode == SY_FOLLOW) sy_anchor_new = 1;            /* (on the grid already: the count from it) */
  }
  else if (late > (int32_t)period_us || (int32_t)(t_c - us_now()) > (int32_t)period_us)
  {                                                         /* fell behind / first run: restart the plan */
    t_c = us_now();
    rebase_slots = pairs.used;
    /* In step: back on the leader's grid at once (it's fixed; the last beacon still places it), not a random
       start that missed its beacons until it counted as lost and was found again seconds later. */
    if (sync) { sy_behind++; if (sy_mode == SY_FOLLOW) sy_anchor_new = 1; }
  }
  if (sync && sy_mode == SY_FOLLOW && sy_anchor_new) {
    /* The leader's cycle starts at sy_anchor + j x P: this cycle is made longer (or, by a little, shorter) so
       the next one starts with one of them. Never longer than a POLL can say: the rest the cycle after. */
    const int32_t P = (int32_t)period_us;
    int32_t m = (int32_t)(t_c - sy_anchor) % P;
    if (m < -P / 2) m += P;
    if (m >= P / 2) m -= P;
    /* small ones halved: one late beacon (USB at the leader) moved every cycle after it */
    int32_t corr = m > 150 ? P - m : m < -150 ? -m : -m / 2;
    sy_anchor_new = 0;
    if ((uint32_t)((int32_t)period_us + corr) > PERIOD_MAX_US) { corr = (int32_t)(PERIOD_MAX_US - period_us); sy_anchor_new = 1; }
    period_us = (uint32_t)((int32_t)period_us + corr); cycle_len = period_us;
    if (sat) sat_len = period_us;                           /* (the NEEDs announce the corrected start) */
    /* the leader's cycle at sy_anchor is number 1 (after its beacon's): this one's number from the next's */
    const int32_t j = ((int32_t)(t_c + period_us - sy_anchor) + P / 2) / P;
    if (!sy_anchor_new) sy_cnt = (uint8_t)(((j % (int32_t)SYNC_EVERY) + (int32_t)SYNC_EVERY) % (int32_t)SYNC_EVERY);
    sy_err = m; sy_hits++;
  }
  int sy_rx = SY_RX_NONE;
  if (sync) {
    sy_schedule(&join, &sy_rx);
    /* The leader's JOINs missed: a changed period may have moved them out of the count-0 window,
       so the spare tails listen too. Its own JOIN and the sibling turns stay. */
    if (n && !join && sy_rx == SY_RX_NONE && sy_mode == SY_FOLLOW && sy_root_misses == SYNC_RECOVER_MISSES)
      sy_rx = SY_RX_RECOVER;
  }
  if (!hw || !n) wait_until(t_c);                           /* mode 3: the compare starts the first POLL */
  if (hx_usb_cost > 40) hx_usb_cost -= (hx_usb_cost - 40 + 15) / 16;   /* decays back toward 40 us */
  hop_cycle_start();
  int k = 0;
  uint32_t missed = 0, off = 0;
  for (uint8_t i = 0; i < DML_SLOTS; i++) {
    if (!((plan >> i) & 1)) continue;
    const uint32_t target = t_c + off, len = slot_len[i];
    off += len;
    if (!hw) wait_until(target);
    k++;
    if (slot_skipping(&sl[i])) continue;                    /* its place, left empty */
    uint32_t t0 = hw ? target : us_now();
    uint8_t ch = cur_ch;
    const slot_t *g = &sl[i];
    if (ghost && g->g_have && t0 - g->g_t[0] < 1000000u) {
      const unsigned misses = g->g_miss % 3u;
      /* No failed exchange drove the usual ghost rotation while this slot was off air.
         Use its latest anchor once, leaving the POLL's cycle, next mask and period intact. */
      const int recover = !g->g_miss &&
        ((rebase_slots & (1u << i)) || t0 - g->g_t[0] >= RECOVERY_GAP_CYCLES * g->g_per[0]);
      if (misses || recover) {
        const int e = misses == 2 && g->g_per[1] ? 1 : 0;
        uint32_t j = (t0 - g->g_t[e] + g->g_per[e] / 2u) / g->g_per[e];   /* the device's own rule */
        if (j < 1) j = 1;                                  /* it went to the next channel on that POLL */
        const uint8_t predicted = dml_channel((uint8_t)(g->g_cyc[e] + j), g->g_mask[e]);
        /* Extra recovery may use an old mask, but cannot transmit outside our current home. */
        if (!recover || (home & (1u << hop_of(predicted)))) ch = predicted;
      }
    }
    if (!poll_one(i, ch, t0, 1, target + len)) missed |= 1u << i;   /* (mode 3: t0 is target) */
    if (hw) t0 = ex_t_tx - HX_RAMP_US;                      /* measured from its actual start */
    if ((rebase_slots & (1u << i)) && (!hw || NRF_RADIO->EVENTS_TXREADY))
      rebase_slots &= (uint16_t)~(1u << i);
    const uint32_t dur = us_now() - t0;
    ex_hist[dur / 50 < EX_BUCKETS ? dur / 50 : EX_BUCKETS - 1]++; ex_hn++;
    ex_sum += dur; ex_n++;
    if (dur > ex_max) ex_max = dur;
  }
  if (++ex_cycles >= 32) {                                  /* 90th percentile of the last 32 cycles */
    uint32_t c = 0, b = 0;
    while (b < EX_BUCKETS - 1 && (c += ex_hist[b]) * 10 < ex_hn * 9) b++;
    ex_budget = (b + 1) * 50u;
    memset(ex_hist, 0, sizeof ex_hist); ex_hn = 0; ex_cycles = 0;
  }
  if (sat) {                                                /* repeaters: NEEDs, then the join beacon (no re-polls) */
    const uint32_t tn = t_c + (uint32_t)(sync ? sy_n : k) * slot_us;   /* in step: after every one's slots */
    /* The last POLL got no answer, but a late one may still be on the air: start the NEEDs only after the
       longest possible answer (turnaround + full RESP) would have ended. */
    uint32_t tg = tn;
    const int last = 31 - __builtin_clz(plan | 1u);
    if ((missed >> last) & 1) {                              /* (only planned slots are in missed) */
      const uint32_t safe = NRF_TIMER3->CC[CC_TXRDY] + 4u * (9u + DML_POLL_HDR + sl[last].down_sent) + 400u + 4u * (9u + max_resp) - HX_RAMP_US;
      if ((int32_t)(safe - tg) > 0) tg = safe;
    }
    /* Wanted: the slots that lost this cycle's answer, and those holding an answer behind a lost one (the
       repeater may have the lost one from the cycle before). Not slots rejoining after a dup run. */
    uint16_t want = 0;
    for (int i = 0; i < DML_SLOTS; i++)
      if ((plan >> i) & 1 && ((missed >> i) & 1 || sl[i].held) && !slot_skipping(&sl[i])) want |= (uint16_t)(1u << i);
    sy_in = (uint8_t)sync;
    if (need_round(want, sat_listen(missed), tg, tn)) join_cyc = 0;
    if (sync) sy_window(join, sy_rx);
    return;
  }
  /* A slot that missed its POLL is polled again in this cycle's spare time (cycles without a join
     window, while a whole slot still fits): its data waited a full cycle otherwise, and a weak link
     losing a few in a row piled those up. Off by default: with six devices only 106 of 1357 re-polls
     were answered (whatever lost the POLL was still there on the same channel). On: cmd 0x2F 1. */
  if (repoll && !join && sy_rx != SY_RX_SIBLING)            /* leave the join window for a sibling */
    for (uint8_t i = 0; i < DML_SLOTS && missed; i++) {
      if (!((missed >> i) & 1)) continue;
      missed &= ~(1u << i);
      const uint32_t tr = us_now();
      if ((int32_t)(t_c + period_us - (tr + slot_us)) < 0) break;
      repolls++;
#if BOARD_HAS_ANTSW
      {                                                     /* on the other antenna (antsel.h rule 2), mostly */
        const int ok = poll_one(i, cur_ch, tr, 0, 0);
        repolls_ok += (uint32_t)ok;
        if (ant_sl[i].why == ANTSEL_WHY_RETRY) { ant_repoll_alt++; ant_repoll_alt_ok += (uint32_t)ok; }
      }
#else
      if (poll_one(i, cur_ch, tr, 0, 0)) repolls_ok++;
#endif
      if ((rebase_slots & (1u << i)) && (!hw || NRF_RADIO->EVENTS_TXREADY))
        rebase_slots &= (uint16_t)~(1u << i);
    }
  if (sync) { sy_window(join, sy_rx); return; }
  if (join) {
    wait_until(t_c + off);
    last_join_ms = ms_ticks; join_beacon(0);
  }
}

/* 0x80 [slot][n][whole [len][frame] items]; a frame too big for one report goes as consecutive
   0x81 [slot][n][raw bytes of [len][frame]] fragments */
/* Packed stream (cmd 0x37, the host asks for it): [0x82][slot][n][seq][first][n bytes], the slot's
   [len][frame] items back to back across reports, so every report goes out full: whole frames left LH2's
   ~35-byte frames one to a report, and two busy devices filled an interface's 1000 reports a second. seq
   counts the slot's reports (a gap: the host starts again), first is where the first item starting in this
   report begins (0xFF: none). */
static uint8_t usb_packed;
static int stream_pop_packed(uint8_t *rep, slot_t *s, uint8_t si)
{
  const int used = upq_used(s);
  if (!used) return 0;
  const int n = used < 59 ? used : 59;
  int first = s->pk_rest < n ? s->pk_rest : 0xFF;
  if (first != 0xFF) {                                     /* where the next report's first item begins */
    int pos = first;
    while (pos < n) pos += 1 + s->upq[(s->up_head + pos) & (UPQ - 1)];
    s->pk_rest = (uint16_t)(pos - n);
  } else s->pk_rest = (uint16_t)(s->pk_rest - n);
  for (int i = 0; i < n; i++) rep[5 + i] = s->upq[(s->up_head + i) & (UPQ - 1)];
  s->up_head = (s->up_head + n) & (UPQ - 1);
  rep[0] = 0x82; rep[1] = si; rep[2] = (uint8_t)n; rep[3] = s->pk_seq++; rep[4] = (uint8_t)first;
  return 1;
}
int link_stream_pop(uint8_t *rep, int itf)
{
  STALL_MARK(SM_STREAM);
  static uint8_t rrs[DONGLE_NIF];                /* round-robin position per interface */
  uint8_t rr = rrs[itf];
  const int nif = usb_nif();
  for (int k = 0; k < DML_SLOTS; k++) {
    uint8_t si = (uint8_t)((rr + k) % DML_SLOTS);
    if (si % nif != itf) continue;                /* each slot stays on one interface: fragments in order */
    slot_t *s = &sl[si];
    if (usb_packed) {
      if (!stream_pop_packed(rep, s, si)) continue;
      if (s->imu_q_t) { lat_hist(h_usb, us_now() - s->imu_q_t); s->imu_q_t = 0; }
      rrs[itf] = (uint8_t)(si + 1);
      return 1;
    }
    int n = 0;
    if (!s->frag_left) {
      while (upq_used(s)) {
        uint8_t fl = s->upq[s->up_head];
        if (n + 1 + fl > 61) break;
        for (int i = 0; i <= fl; i++) rep[3 + n + i] = s->upq[(s->up_head + i) & (UPQ - 1)];
        s->up_head = (s->up_head + 1 + fl) & (UPQ - 1);
        n += 1 + fl;
      }
      if (!n && upq_used(s)) s->frag_left = (uint16_t)(1 + s->upq[s->up_head]);
    }
    if (s->frag_left) {
      n = s->frag_left > 61 ? 61 : s->frag_left;
      for (int i = 0; i < n; i++) rep[3 + i] = s->upq[(s->up_head + i) & (UPQ - 1)];
      s->up_head = (s->up_head + n) & (UPQ - 1);
      s->frag_left = (uint16_t)(s->frag_left - n);
      rep[0] = 0x81; rep[1] = si; rep[2] = (uint8_t)n;
      rrs[itf] = (uint8_t)(si + 1);
      return 1;
    }
    if (!n) continue;
    rep[0] = 0x80; rep[1] = si; rep[2] = (uint8_t)n;
    rrs[itf] = (uint8_t)(si + 1);
    return 1;
  }
  return 0;
}

static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
static void put16_(uint8_t *p, uint16_t v) { memcpy(p, &v, 2); }
#if BOARD_HAS_ANTSW
/* cmd 0x71: one partner's antenna state and counters, from byte 1 (byte 0 is the page). */
static void ant_page(uint8_t *d, const antsel_slot_t *a)
{
  d[1] = a->pref; d[2] = a->last; d[3] = a->miss_run; d[4] = a->other_fail; d[5] = a->since_other;
  put32(d + 6, a->polls[0]); put32(d + 10, a->answers[0]); put32(d + 14, a->polls[1]); put32(d + 18, a->answers[1]);
  put16_(d + 22, a->rssi16[0]); put16_(d + 24, a->rssi16[1]); d[26] = a->samples[0]; d[27] = a->samples[1];
  d[28] = a->age[0]; d[29] = a->age[1]; put16_(d + 30, a->loss[0]); put16_(d + 32, a->loss[1]);
  put16_(d + 34, a->switches); put32(d + 36, a->retries); put32(d + 40, a->retries_ok);
  d[44] = a->hold; d[45] = a->why;
}
#endif

int link_cmd(const uint8_t *in, uint8_t *d, uint8_t *st)    /* 0x20..0x3F, 0x43, 0x44, 0x46..0x4A, 0x70, 0x71; d = 61 bytes */
{
  STALL_MARK(SM_LINKCMD);
  uint8_t i = in[2] < DML_SLOTS ? in[2] : 0;
  slot_t *s = &sl[i];
  switch (in[0]) {
  case 0x20: if (in[2] != 0xFF) link_on = in[2]; d[0] = link_on; return 1;   /* radio_off happens in link_poll */
  case 0x21: {                                              /* down: [slot][len][frame] */
    uint8_t n = in[3];
    if (pairs.r.role) { *st = 2; return 1; }                  /* a repeater has no devices */
    if (n == 0 || n > 63 || s->down_len + 1u + n > sizeof s->down_buf) { *st = 2; return 1; }
    s->down_buf[s->down_len++] = n; memcpy(s->down_buf + s->down_len, in + 4, n); s->down_len += n;
    s->down_frames++;
    return 1;
  }
  case 0x23: {                                              /* per-slot stats */
    uint32_t v[15] = { s->polls, s->resp_ok, s->crc_err, s->timeouts, s->dup, s->frames_up, s->bytes_up,
                       s->drops, s->down_frames, s->down_resends, s->rssi_d16 / 16, s->rssi_t16 / 16,
                       s->t_missed, s->t_crc, ms_ticks - s->last_resp_ms };
    memcpy(d, v, sizeof v);
    return 1;
  }
  case 0x29: {                                              /* live: per slot 10 B, slots [first..first+5] */
    const int first = in[2] < DML_SLOTS ? in[2] : 0;
    for (int k = first; k < DML_SLOTS && k < first + 6; k++) {
      uint8_t *e = d + (k - first) * 10; slot_t *q = &sl[k];
      e[0] = (pairs.used >> k) & 1 ? (uint8_t)(1 | (q->active << 1) | (au_state(q) << 2)) : 0;   /* bits 2-4: link key */
      e[1] = q->rssi_last_d; e[2] = q->rssi_last_t; e[3] = q->rssi_min_d; e[4] = q->rssi_max_d;
      e[5] = cur_ch;
      put32(e + 6, ms_ticks - q->last_resp_ms);
      q->rssi_min_d = 0; q->rssi_max_d = 0;
    }
    return 1;
  }
  case 0x2A: memcpy(d, s->ident, 16); return 1;
  case 0x2C: if (in[2] != 0xFF) usb_in_radio = in[2]; d[0] = usb_in_radio; return 1;   /* USB inside radio exchanges */
  case 0x2F:                                                /* re-poll missed slots: [0/1, 0xFF keeps] */
    if (in[2] != 0xFF) repoll = in[2];
    d[0] = repoll; put32(d + 1, repolls); put32(d + 5, repolls_ok); return 1;
  case 0x32:                                                /* ghost-follow: [0/1, 0xFF keeps] */
    if (in[2] > 1 && in[2] != 0xFF) { *st = 2; return 1; }
    if (in[2] != 0xFF) ghost = in[2];
    d[0] = ghost; put32(d + 2, ghost_polls); put32(d + 6, ghost_ok); return 1;
  case 0x3C:                                                /* main: repeaters in use [mask, 0xFF: read][1: save now] */
    if (in[2] != 0xFF) {
      if (in[2] >> DML_SAT_MAX || pairs.r.role) { *st = 2; return 1; }   /* bad mask, or we're a repeater */
      /* in RAM at once; a newly used id starts with clear stats */
      if (in[2] != sat_on) {
        for (int k = 0; k < DML_SAT_MAX; k++) if ((in[2] >> k) & 1 && !((sat_on >> k) & 1)) memset(&sats[k], 0, sizeof sats[k]);
        sat_auto &= (uint8_t)~in[2];                        /* set by hand now */
        sat_on = (uint8_t)(in[2] | sat_auto);
      }
      /* setup: save to flash now */
      if (in[3] == 1) sat_save();
    }
    d[0] = sat_on; d[1] = pairs.r.sat_mask; return 1;
  case 0x3D:                                                /* repeater status [page]; counters are totals */
    if (in[2] == 1) {                                       /* per slot: RESPs heard (u32 from 1), -dBm (average, from 41) */
      d[0] = 1;
      for (int k = 0; k < DML_SLOTS; k++) { put32(d + 1 + 4 * k, sv_heard[k]); d[1 + 4 * DML_SLOTS + k] = (uint8_t)(sv_rssi16[k] / 16); }
      return 1;
    }
    if (in[2] == 2) {                                       /* mains heard: 8 x 7 B from 1 (base u32, -dBm, loss %, repeaters) */
      d[0] = 2;
      for (int k = 0; k < SV_MAINS; k++) {
        uint8_t *e = d + 1 + 7 * k;
        if (!sv_mains[k].base || ms_ticks - sv_mains[k].ms > 30000) { memset(e, 0, 7); continue; }
        put32(e, sv_mains[k].base); e[4] = (uint8_t)(sv_mains[k].rssi16 / 16); e[5] = sv_mains[k].loss; e[6] = sv_mains[k].reps;
      }
      return 1;
    }
    if (in[2]) { *st = 2; return 1; }
    d[0] = role_run; d[1] = link_led() > 0;   /* the role it runs: a repeater on its own too */ d[30] = (uint8_t)link_led(); d[2] = sv_id; d[3] = sv_ch; put32(d + 17, sv_mbase);   /* (the main it follows: auto too) */
    put32(d + 4, sv_cycles); put32(d + 8, sv_needs); put32(d + 12, sv_sreps); d[16] = (uint8_t)(sv_mrssi16 / 16);
    return 1;
  case 0x3E:                                                /* main: relay stats [page][first]; totals */
    d[0] = in[2];
    if (in[2] == 0) {                                       /* per repeater: 16 B each from byte 1 */
      for (int k = 0; k < DML_SAT_MAX; k++) {
        uint8_t *e = d + 1 + 16 * k; const satst_t *q = &sats[k];
        put32(e, q->asks); put32(e + 4, q->sreps); put32(e + 8, q->acc);
        put32(e + 12, q->last_ms ? ms_ticks - q->last_ms : 0xFFFFFFFFu);
      }
      d[33] = sat_on; d[34] = (uint8_t)sat_r; d[35] = (uint8_t)(sat_r >> 8);
      d[36] = ru_on; d[37] = (uint8_t)(ru_backoff_s > 255 ? 255 : ru_backoff_s);
      d[38] = sat_auto; put32(d + 39, sat_rbase[0]); put32(d + 43, sat_rbase[1]); d[52] = (uint8_t)(sat_rssi16[0] / 16); d[53] = (uint8_t)(sat_rssi16[1] / 16);   /* auto repeaters, their bases; -dBm each repeater is heard at (0: not yet) */
    } else if (in[2] == 1) {                                /* 6 slots from [first 0-4], 9 B each */
      if (in[3] > DML_SLOTS - 6) { *st = 2; return 1; }
      for (int k = 0; k < 6; k++) {
        const int j = in[3] + k; uint8_t *e = d + 1 + 9 * k;
        put32(e, rly[j].relayed); put32(e + 4, rly[j].acc); e[8] = rly[j].rssi;
      }
    } else if (in[2] == 2) {                                /* repeaters that came on their own: 2 x 20 B from 1 */
      for (int k = 0; k < 2; k++) {
        uint8_t *e = d + 1 + 20 * k;
        memset(e, 0, 20);
        if (!((sat_auto >> k) & 1)) continue;
        put32(e, sat_rbase[k]); memcpy(e + 4, sat_info[k], sizeof sat_info[k]);   /* base, then SREQ bytes 9-21 */
        e[17] = (uint8_t)(sat_rssi16[k] / 16);              /* -dBm the main hears it at */
        put16_(e + 18, (uint16_t)((ms_ticks - sat_seen_ms[k]) / 100u > 0xFFFF ? 0xFFFF : (ms_ticks - sat_seen_ms[k]) / 100u));   /* 0.1 s since it asked */
      }
    } else *st = 2;
    return 1;
  /* role: [0 main/1 repeater, 0xFF: read][id][main's base u32] */
  case 0x3F:
    if (in[2] != 0xFF) {
      uint32_t mb; memcpy(&mb, in + 4, 4);
      /* the main's base must be a valid network base, and not our own */
      const int okb = (mb & 0x80808080u) == 0 && (mb & 0x01010101u) == 0x01010101u && mb != net_base;
      if (in[2] > 1 || (in[2] == 1 && mb && (in[3] >= DML_SAT_MAX || !okb))) { *st = 2; return 1; }   /* base 0: picks a main itself */
      const int same = pairs.r.role == in[2] && (in[2] == 0 || (pairs.r.sat_id == in[3] && pairs.r.main_base == mb));
      if (in[2] == 1) { pairs.r.sat_id = in[3]; pairs.r.main_base = mb; pairs.r.sat_mask = 0; sat_on = 0; }
      if (!same) { pairs.r.role = in[2]; pairs_save(); sv_started = 0; }   /* (another main, or auto: start over) */      /* link_poll switches to it */
    }
    d[0] = pairs.r.role; d[1] = pairs.r.sat_id; put32(d + 2, pairs.r.main_base); put32(d + 6, net_base);
    d[10] = sat_on; d[11] = role_run;
    d[12] = (pairs.r.flags & ROLE_F_NO_AUTO) ? 0 : 1;      /* repeater mode enabled (0x0035+; 0 before: read 0x31) */
    d[13] = (pairs.r.flags & ROLE_F_LED_ALWAYS) ? 1 : 0;   /* keep LED always on (0x0059+; 0 before) */
    return 1;
  /* a command for repeater [id] (fw 0x0035+): [id][n][n bytes: [cmd][seq][args]] -> [state]; [0xFF] reads:
     [state 0 none / 1 waiting / 2 replied][seq][n][n bytes: the repeater's reply]; [0xFF][offset]: from that byte
     of the reply on (a reply longer than the 58 bytes one read carries). One at a time; a new one replaces one
     still waiting. */
  case 0x43:
    if (in[2] == 0xFF) {
      const uint8_t off = in[3] < rr_len ? in[3] : rr_len, m = (uint8_t)(rr_len - off);
      d[0] = rc_state; d[1] = rc_seq; d[2] = rr_len; memcpy(d + 3, rr_buf + off, m > 58 ? 58 : m);
      return 1;
    }
    if (pairs.r.role || in[2] >= DML_SAT_MAX || !in[3] || in[3] > 58) { *st = 2; return 1; }
    rc_sid = in[2]; rc_len = in[3]; memcpy(rc_buf, in + 4, rc_len); rc_seq++; rr_len = 0; rc_state = 1;
    d[0] = rc_state; d[1] = rc_seq;
    return 1;
  /* in step with other dongles (fw 0x0035+): [1][1 off / 0 on] switches it (RAM only, tests), else reads: [mode 0 alone/1 leading/2 following][rank][cycle of 8]
     [slot / 8 us][slot count][error us s16][corrections u32][times it lost its leader u32][leader's base u32]
     [its beacon's lag us][dongles heard][windows u32 @21][leader heard u32 @25][restarts u32 @29][reserve / 8 us @33]
     [cycles polled short, more devices than the shared count u32 @34] */
  case 0x44: {
    if (in[2] == 1) { sy_off = in[3] ? 1 : 0; if (sy_off) sy_mode = SY_ALONE; }
    d[0] = sy_mode; d[1] = sy_rank; d[2] = sy_cnt; d[3] = sy_slot8; d[4] = sy_n;
    const int16_t e = (int16_t)(sy_err > 32767 ? 32767 : sy_err < -32768 ? -32768 : sy_err);
    memcpy(d + 5, &e, 2); put32(d + 7, sy_hits); put32(d + 11, sy_lost); put32(d + 15, sy_root); d[19] = sy_d;
    int live = 0;
    for (int i = 0; i < SYNC_PEERS; i++) live += sy_peer[i].base && ms_ticks - sy_peer[i].ms <= SYNC_PEER_MS;
    d[20] = (uint8_t)live;
    put32(d + 21, sy_win); put32(d + 25, sy_win_ok); put32(d + 29, sy_behind); d[33] = sy_r8;
    put32(d + 34, sy_trims);                                /* cycles that polled only sy_n of its devices */
    return 1;
  }
#if BOARD_HAS_ANTSW
  /* Antenna diversity (boards with an antenna switch; on others both are unknown commands, status 1). RAM only.
     0x70 [set][flags][mode][hyst_db][explore_n][backoff_n][fail_max][loss_pct][min_samples][hold_n] (antsel_params_t,
     antsel.h): bit k of set writes field k (byte 4 + k); flags bit 0 first puts every field back to its default.
     set 0, flags 0 only reads. mode 0 auto, 1 A only, 2 B only; hyst_db <= 40; loss_pct 1-100; min_samples >= 1
     (else status 2, nothing changed). -> [1: has a switch][the 8 fields][antenna selected now: 0 A, 1 B][DML_SLOTS]
     [the 8 defaults] */
  case 0x70: {
    const antsel_params_t *b = (in[3] & 1) ? &ant_p_def : &ant_p;
    uint8_t v[8] = { b->mode, b->hyst_db, b->explore_n, b->backoff_n, b->fail_max, b->loss_pct, b->min_samples, b->hold_n };
    for (int k = 0; k < 8; k++) if ((in[2] >> k) & 1) v[k] = in[4 + k];
    if (v[0] > ANTSEL_ONLY_B || v[1] > 40 || !v[5] || v[5] > 100 || !v[6]) { *st = 2; return 1; }
    ant_p.mode = v[0]; ant_p.hyst_db = v[1]; ant_p.explore_n = v[2]; ant_p.backoff_n = v[3];
    ant_p.fail_max = v[4]; ant_p.loss_pct = v[5]; ant_p.min_samples = v[6]; ant_p.hold_n = v[7];
    const antsel_params_t *df = &ant_p_def;
    const uint8_t dv[8] = { df->mode, df->hyst_db, df->explore_n, df->backoff_n, df->fail_max, df->loss_pct, df->min_samples, df->hold_n };
    d[0] = 1; memcpy(d + 1, v, 8); d[9] = ant_cur; d[10] = DML_SLOTS; memcpy(d + 11, dv, 8);
    return 1;
  }
  /* 0x71 [page][1: clear its counters after this read]: page 0-9 a device slot, 0x80 + id a repeater (on a main),
     0xFE the main (on a repeater), each as ant_page: [page][pref][last][misses in a row][other's misses in a row]
     [polls on pref since the other][polls A u32 @6][answers A u32 @10][polls B u32 @14][answers B u32 @18]
     [-dBm x16 A u16 @22][B u16 @24][RSSI samples A @26][B @27][age A @28][B @29][loss A u16 @30][B u16 @32, 4096 =
     all lost][preference changes u16 @34][retries on the other antenna u32 @36][answered u32 @40][polls still held
     there @44][why the last pick @45: antsel.h ANTSEL_WHY_*]. Page 0xFF the
     dongle: [0xFF][mode][antenna now][role running][JOIN beacons on A u32 @4][on B u32 @8][answered on A u32 @12]
     [on B u32 @16][re-polls (0x2F) on the other antenna u32 @20][answered u32 @24][the last scan's antenna @28];
     its clear clears every page. Other pages: status 2. */
  case 0x71: {
    const uint8_t pg = in[2];
    antsel_slot_t *a = pg < DML_SLOTS ? &ant_sl[pg] : pg >= 0x80 && pg < 0x80 + DML_SAT_MAX ? &ant_rep[pg - 0x80] :
                       pg == 0xFE ? &ant_main : 0;
    d[0] = pg;
    if (a) { ant_page(d, a); if (in[3] == 1) antsel_clear_counts(a); return 1; }
    if (pg != 0xFF) { *st = 2; return 1; }
    d[1] = ant_p.mode; d[2] = ant_cur; d[3] = role_run;
    put32(d + 4, ant_beacons[0]); put32(d + 8, ant_beacons[1]); put32(d + 12, ant_join_heard[0]); put32(d + 16, ant_join_heard[1]);
    put32(d + 20, ant_repoll_alt); put32(d + 24, ant_repoll_alt_ok); d[28] = ant_scan_used;
    if (in[3] == 1) {
      for (int k = 0; k < DML_SLOTS; k++) antsel_clear_counts(&ant_sl[k]);
      for (int k = 0; k < DML_SAT_MAX; k++) antsel_clear_counts(&ant_rep[k]);
      antsel_clear_counts(&ant_main);
      memset(ant_beacons, 0, sizeof ant_beacons); memset(ant_join_heard, 0, sizeof ant_join_heard);
      ant_repoll_alt = ant_repoll_alt_ok = 0;
    }
    return 1;
  }
#endif
  /* repeater mode: [0 disable / 1 enable / 0xFF read] -> [enabled]. Disabled: never a repeater, on its own or
     set by hand (that role is cleared too). Kept in flash with the pairings. */
  case 0x31:
    if (in[2] != 0xFF) {
      if (in[2] > 1) { *st = 2; return 1; }
      const uint8_t f = in[2] ? (uint8_t)(pairs.r.flags & ~ROLE_F_NO_AUTO) : (uint8_t)(pairs.r.flags | ROLE_F_NO_AUTO);
      const int clear_role = !in[2] && pairs.r.role;
      if (f != pairs.r.flags || clear_role) {
        pairs.r.flags = f;
        if (clear_role) { pairs.r.role = 0; sv_started = 0; }
        pairs_dirty = 1;                                    /* saved from link_poll, not mid-frame */
      }
      if (!in[2]) auto_rep = 0;                             /* link_poll switches back to a dongle */
    }
    d[0] = (pairs.r.flags & ROLE_F_NO_AUTO) ? 0 : 1;
    return 1;
  case 0x4B:                                                /* testing switches: [DML_TST_*, 0xFF keeps] -> them, per slot radio state */
    if (in[2] != 0xFF) tst_flags = in[2] & (DML_TST_RADIO | DML_TST_CH_NEW);
    d[0] = tst_flags;
    for (int k = 0; k < DML_SLOTS; k++) {
      d[1 + k] = sl[k].tst_state;                           /* 0xFF: not known (old radio, or not yet) */
      d[1 + DML_SLOTS + k] = sl[k].tst_mask;                /* (0x0058+) the switches it takes, 0xFF: not known */
    }
    return 1;
  case 0x4C:                                                /* (0x0058+) converter per slot: [slot][0 the switch / 1 off / 2 on,
                                                              0xFF keeps] -> each slot's setting (sent again at every rejoin) */
    if (in[2] != 0xFF) {
      if (in[2] >= DML_SLOTS || (in[3] > 2 && in[3] != 0xFF)) { *st = 2; return 1; }
      if (in[3] != 0xFF) { tst_dcdc[in[2]] = in[3]; sl[in[2]].tst_ask_ms = 0; }
    }
    memcpy(d, tst_dcdc, DML_SLOTS);
    return 1;
  case 0x4D:                                                /* (0x0059+) keep LED always on: [0 auto-dim / 1 always on / 0xFF read] -> [state] */
    if (in[2] != 0xFF) {
      if (in[2] > 1) { *st = 2; return 1; }
      const uint8_t f = in[2] ? (uint8_t)(pairs.r.flags | ROLE_F_LED_ALWAYS) : (uint8_t)(pairs.r.flags & ~ROLE_F_LED_ALWAYS);
      if (f != pairs.r.flags) {
        pairs.r.flags = f;
        pairs_dirty = 1;
      }
    }
    d[0] = (pairs.r.flags & ROLE_F_LED_ALWAYS) ? 1 : 0;
    return 1;
  case 0x4A:                                                /* low latency: [0 off / 1 on, 0xFF keeps] -> state, per slot state */
    if (in[2] != 0xFF) {
      if (in[2] > 1) { *st = 2; return 1; }
      lat_level = in[2];                                    /* saved once nothing is connected (lat_save) */
    }
    d[0] = lat_level <= 1 ? lat_level : (pairs.r.flags & ROLE_F_LAT_MASK) ? 1 : 0;
    for (int k = 0; k < DML_SLOTS; k++) d[1 + k] = sl[k].lat_state;   /* 0xFF: not known (old radio, or not yet) */
    return 1;
  case 0x33:                                                /* make a slot's radio rejoin: [slot] */
    /* Not polled past the radio's 1 s "dongle gone" timeout, as after a long dup run. The
       host asks for it when a connected device has sent nothing for seconds. */
    if (in[2] >= DML_SLOTS || !((pairs.used >> in[2]) & 1)) { *st = 2; return 1; }
    slot_skip(s);
    d[0] = in[2]; return 1;
  case 0x2E: if (in[2] != 0xFF) defer_decode = in[2]; d[0] = defer_decode; return 1;   /* deferred decode */
  case 0x2D:                                                /* timing: [mode 0, 1, 3; 0xFF keeps] */
    if (in[2] != 0xFF) {
      if (in[2] > 3 || in[2] == 2) { *st = 2; return 1; }
      tmode_req = in[2];
    }
    put32(d, period_us); put32(d + 4, slot_us); put32(d + 8, ex_budget);
    put32(d + 12, ex_n ? ex_sum / ex_n : 0); put32(d + 16, ex_max); d[20] = tmode_req; d[21] = max_resp;
    put32(d + 22, dec_n ? dec_sum / dec_n : 0); put32(d + 26, dec_max);
    d[30] = sizing.worst; d[31] = sizing.big; d[32] = (uint8_t)sizing_base(plan_n); d[33] = (uint8_t)plan_n;
    for (int k = 0; k < DML_SLOTS; k++) d[34 + k] = sizing.pct[k];   /* saturation: worst, large answers, normal size, devices, per slot */
    d[44] = tmode;                                          /* 20: mode requested; 44: in effect */
    ex_sum = ex_n = ex_max = dec_sum = dec_n = dec_max = 0;
    return 1;
  case 0x37:                                                /* packed stream reports on/off (0x82) */
    if (usb_packed != (in[2] ? 1 : 0)) {                    /* both kinds of report start clean */
      usb_packed = in[2] ? 1 : 0;
      for (int k = 0; k < DML_SLOTS; k++) { sl[k].up_head = sl[k].up_tail; sl[k].frag_left = 0; sl[k].pk_rest = 0; }
    }
    d[0] = usb_packed; return 1;
  case 0x2B: load_mask = in[2]; load_kbps = in[3]; d[0] = load_mask; d[1] = load_kbps; return 1;   /* test load */            /* identity ('H' frame) of a slot */
  case 0x28:                                                /* codec, and the radio's own drops */
    put32(d, s->air_bytes); put32(d + 4, s->bytes_up); put32(d + 8, s->bad_frames);
    put32(d + 12, s->dev_drops); put32(d + 16, s->dev_reply_drops);
    d[20] = (uint8_t)s->upq_hw; d[21] = (uint8_t)(s->upq_hw >> 8); s->upq_hw = 0;   /* USB queue high-water, reset on read */
    put32(d + 22, s->load_bytes);                                                    /* test load queued (0x2B) */
    put32(d + 26, s->resyncs); d[30] = s->check; d[31] = s->batch;                   /* codec resyncs, CRC-8 on, batches */
    put32(d + 32, s->held_set); put32(d + 36, s->held_used);                         /* selective ack: answers kept, delivered */
    return 1;
  case 0x24:                                                /* pair SECS [SLOT+1] [ANY] (0/absent: first free slot) */
    if (pairs.r.role) { *st = 2; return 1; }                  /* a repeater never opens a network */
    pairing_until_ms = in[2] ? ms_ticks + 1000u * in[2] : 0;
    pair_target = in[3] >= 1 && in[3] <= slots_live ? (uint8_t)(in[3] - 1) : 0xFF;
    pair_any = in[4] == 1 && pair_target < DML_SLOTS;       /* [4] 1: any unknown device, not only pairing ones */
    pair_replace = in[5] == 1;                              /* [5] 1: replace, never a spare (0x003C+) */
    d[0] = in[2]; d[1] = pair_target; d[2] = pair_any; return 1;
  case 0x25: {                                              /* slots [first..first+5]: used, active, id x8 */
    const int first = in[2] < DML_SLOTS ? in[2] : 0;
    for (int k = first; k < DML_SLOTS && k < first + 6; k++) {
      uint8_t *e = d + (k - first) * 10;
      e[0] = (pairs.used >> k) & 1; e[1] = sl[k].active;
      memcpy(e + 2, pairs.id[k], 8);
    }
    d[60] = ms_ticks < pairing_until_ms ? (uint8_t)(1 | (pair_target < DML_SLOTS ? (pair_target + 1) << 1 : 0)) : 0;
    return 1;
  }
  case 0x26:                                                /* forget slot (0xFF = all) */
    if (in[2] == 0xFF) {                                    /* every pairing, the list's too */
      for (int i = 0; i < PAIR_LIST_MAX; i++) if (plist.e[i].used == 1) ent_forget(i);
      pend_ent = -1; pend_slot = 0xFF;
      for (int k = 0; k < DML_SLOTS; k++) if (!((pairs.used >> k) & 1)) forget_slot_state(k);
    }
    else if (in[2] < DML_SLOTS) {
      pairs.used &= ~(1u << in[2]); memset(pairs.name[in[2]], 0, sizeof pairs.name[in[2]]); pairs.radio[in[2]] = 0;
      forget_slot_state(in[2]);
    }
    pairs_save();
    return 1;
  /* The pairing list (fw 0x003B+): every device paired here, DML_SLOTS of them with a slot. */
  case 0x46: {                                              /* an entry: [index] -> [max][count][used][slot or 0xFF] */
    view_push();                                            /* [on][id x8][radio u32][name len][UTF-8] */
    if (in[2] >= PAIR_LIST_MAX) { *st = 2; return 1; }
    const pair_entry_t *x = &plist.e[in[2]];
    int count = 0;
    for (int i = 0; i < PAIR_LIST_MAX; i++) count += plist.e[i].used == 1;
    d[0] = PAIR_LIST_MAX; d[1] = (uint8_t)count;
    if (x->used != 1) { d[2] = 0; d[3] = 0xFF; return 1; }
    d[2] = 1; d[3] = x->slot; d[4] = x->slot < DML_SLOTS && slot_ent[x->slot] == in[2] && sl[x->slot].active;
    memcpy(d + 5, x->id, 8); put32(d + 13, x->radio);
    uint8_t n = 0;
    while (n < DML_NAME_MAX && x->name[n]) n++;
    d[17] = n; memcpy(d + 18, x->name, n); return 1;
  }
  case 0x48:                                                /* forget an entry (and free its slot): [index] */
    view_push();
    if (in[2] >= PAIR_LIST_MAX || plist.e[in[2]].used != 1) { *st = 2; return 1; }
    if (pend_ent == in[2]) { pend_ent = -1; pend_slot = 0xFF; }
    ent_forget(in[2]); pairs_save();
    d[0] = in[2]; return 1;
  case 0x49: {                                              /* set an entry's name: [index][len][UTF-8] (0 clears) */
    view_push();
    const uint8_t n = in[3];
    if (in[2] >= PAIR_LIST_MAX || plist.e[in[2]].used != 1 || n > DML_NAME_MAX) { *st = 2; return 1; }
    char name[PNAME_LEN] = {0};
    memcpy(name, in + 4, n);
    pair_entry_t *x = &plist.e[in[2]];
    if (memcmp(name, x->name, sizeof name)) {
      memcpy(x->name, name, sizeof name);
      if (x->slot < DML_SLOTS && slot_ent[x->slot] == in[2]) view_slot(x->slot);
      pairs_save();
    }
    d[0] = in[2]; return 1;
  }
  case 0x34: {                                              /* set a slot's name: [slot][len][UTF-8] (len 0 clears) */
    const uint8_t n = in[3];
    if (in[2] >= DML_SLOTS || !((pairs.used >> in[2]) & 1) || n > DML_NAME_MAX) { *st = 2; return 1; }
    char name[64] = {0};
    memcpy(name, in + 4, n);
    if (memcmp(name, pairs.name[in[2]], sizeof name)) { memcpy(pairs.name[in[2]], name, sizeof name); pairs_save(); }
    d[0] = in[2]; return 1;
  }
  case 0x39: {                                              /* a slot's radio version: [slot][u32 LE] (the installer, */
    uint32_t v;                                             /* after updating it: the device is off, it can't say) */
    if (in[2] >= DML_SLOTS || !((pairs.used >> in[2]) & 1)) { *st = 2; return 1; }
    memcpy(&v, in + 3, 4);
    if (pairs.radio[in[2]] != v) { pairs.radio[in[2]] = v; pairs_dirty = 1; }
    d[0] = in[2]; return 1;
  }
  case 0x3B:                                                /* test switches: [what][a][b] -> join_always, skip u16, drop % */
    if (in[2] == 0) test_join_always = in[3] != 0;          /* 0: join window every cycle (a) */
    else if (in[2] == 1) test_skip = (uint16_t)(in[3] | in[4] << 8);   /* 1: slots left out (mask a|b<<8) */
    else if (in[2] == 2) test_drop_pct = in[3] > 100 ? 100 : in[3];    /* 2: answers dropped, % (a) */
    d[0] = test_join_always; d[1] = (uint8_t)test_skip; d[2] = (uint8_t)(test_skip >> 8); d[3] = test_drop_pct;
    return 1;
  case 0x3A:                                                /* latency counters: dec[8] usb[8], u16 each */
    memcpy(d, h_dec, 16); memcpy(d + 16, h_usb, 16); memset(h_dec, 0, 16); memset(h_usb, 0, 16);
    return 1;
  case 0x38:                                                /* radio versions: -> [n][u32 LE per slot] (0 unknown) */
    d[0] = DML_SLOTS;
    for (int k = 0; k < DML_SLOTS; k++) put32(d + 1 + 4 * k, ((pairs.used >> k) & 1) ? pairs.radio[k] : 0);
    return 1;
  case 0x35: {                                              /* a slot's name: [slot] -> [len][UTF-8] */
    if (in[2] >= DML_SLOTS) { *st = 2; return 1; }
    const char *name = pairs.name[in[2]];
    uint8_t n = 0;
    while (n < DML_NAME_MAX && name[n]) n++;
    d[0] = n; memcpy(d + 1, name, n); return 1;
  }
  case 0x30: {                                              /* hop tuning (fw 0x0034+): [bad_pct][min_on][everywhere_pct][flags] */
    /* 0 = keep; 0xFF = reset to default. flags uses bit 7 (0x80) as write-enable so an all-zero call is read-only. */
    const uint8_t b = in[2], mn = in[3], ev = in[4], fl = in[5];
    if (b && b != 0xFF && (b < 2 || b > 25)) { *st = 2; return 1; }
    if (mn && mn != 0xFF && (mn < HOME_MIN || mn > DML_NHOP)) { *st = 2; return 1; }
    if (ev && ev != 0xFF && (ev < 10 || ev > 50)) { *st = 2; return 1; }
    if (fl && fl != 0xFF && ((fl & 0x80u) == 0 || (fl & ~0x83u) != 0)) { *st = 2; return 1; }
    const uint8_t prev_flags = ch_cfg.flags;
    if (b == 0xFF) ch_cfg.bad = CH_BAD_PCT; else if (b) ch_cfg.bad = b;
    if (mn == 0xFF) ch_cfg.min_on = 0; else if (mn) ch_cfg.min_on = mn;
    if (ev == 0xFF) ch_cfg.everywhere = CH_EVERYWHERE_PCT; else if (ev) ch_cfg.everywhere = ev;
    if (fl == 0xFF) ch_cfg.flags = 0; else if (fl & 0x80u) ch_cfg.flags = (uint8_t)(fl & 0x03u);
    if ((ch_cfg.flags & CH_F_LOCK) && !(prev_flags & CH_F_LOCK)) home_set = 1;  /* restore all channels in home on next cycle */
    d[0] = ch_cfg.bad; d[1] = ch_cfg.min_on; d[2] = ch_cfg.everywhere; d[3] = ch_cfg.flags;
    d[4] = CH_BAD_PCT; d[5] = CH_MIN_ON; d[6] = CH_EVERYWHERE_PCT; return 1;
  }
  case 0x36: {                                              /* home: [lo][hi], 0 only reads; 0xFFFF = all 16 */
    const uint16_t h = (uint16_t)(in[2] | in[3] << 8);
    int hn = 0;
    for (int k = 0; k < DML_NHOP; k++) hn += (h >> k) & 1;
    if (h && hn < HOME_MIN_SIZE) { *st = 2; return 1; }     /* fewer than 4 channels: refused, nothing changed */
    if (h && h != home) { home = h; home_set = 1; }         /* taken at the next cycle start; the same home again: nothing */
    int keep, least; home_floors(&keep, &least);
    d[0] = (uint8_t)home; d[1] = (uint8_t)(home >> 8); d[2] = (uint8_t)mask; d[3] = (uint8_t)(mask >> 8);
    d[4] = (uint8_t)keep; d[5] = (uint8_t)least; return 1;
  }
  case 0x27:                                                /* channels: mask, loss % per hop channel */
    d[0] = (uint8_t)mask; d[1] = (uint8_t)(mask >> 8);
    for (int k = 0; k < DML_NHOP; k++) { d[2 + k] = dml_hop_ch[k]; d[18 + k] = chs[k].loss_pct; }
    put32(d + 34, joins_heard); put32(d + 38, net_base);
    return 1;
  }
  return 0;
}

#if BOARD_HAS_ANTSW
/* cmd 0x22's second byte: the antenna the scan listens on. 0 (older hosts send nothing there): the one a forced
   mode uses, else A; 1 A, 2 B; anything else as 0. */
void link_scan_antenna(uint8_t a) { ant_scan = a; }
#endif
void link_rssi_scan(uint8_t first, uint8_t *out, int n)    /* -dBm per channel, 0xFF = no sample */
{
  uint8_t was_on = link_on;
  link_on = 0; radio_off(); sv_started = 0;                 /* a repeater restarts its receiver after */
#if BOARD_HAS_ANTSW
  {
    const int f = antsel_forced(&ant_p);
    ant_scan_used = ant_scan == 1 ? ANTSEL_A : ant_scan == 2 ? ANTSEL_B : f >= 0 ? (uint8_t)f : ANTSEL_A;
    ant_set(ant_scan_used);                                 /* the radio is off; every exchange after sets its own */
  }
#endif
  for (int i = 0; i < n; i++) {
    uint8_t ch = (uint8_t)(first + i);
    if (ch > 100) { out[i] = 0xFF; continue; }
    NRF_RADIO->FREQUENCY = ch;
    NRF_RADIO->SHORTS = 0;
    NRF_RADIO->EVENTS_READY = 0; fem_rx(); NRF_RADIO->TASKS_RXEN = 1;
    uint32_t t = us_now(); while (!NRF_RADIO->EVENTS_READY && us_now() - t < 2000) {}
    uint8_t best = 0xFF;
    for (int k = 0; k < 8; k++) {
      NRF_RADIO->EVENTS_RSSIEND = 0; NRF_RADIO->TASKS_RSSISTART = 1;
      uint32_t g = 0; while (!NRF_RADIO->EVENTS_RSSIEND && ++g < 2000) {}
      uint8_t v = (uint8_t)NRF_RADIO->RSSISAMPLE;
      if (v < best) best = v;
    }
    out[i] = best;
    radio_off();
  }
  link_on = was_on;
}

/* Compatibility mode (cmd 0x4E): stored with the role flags; it takes effect at the next start (the USB
   descriptor is read once). */
int link_compat(void) { return (pairs.r.flags & ROLE_F_COMPAT) != 0; }
int link_slots_live(void) { return slots_live; }
void link_set_compat(int on)
{
  const uint8_t f = on ? (uint8_t)(pairs.r.flags | ROLE_F_COMPAT) : (uint8_t)(pairs.r.flags & ~ROLE_F_COMPAT);
  if (f == pairs.r.flags) return;
  pairs.r.flags = f;
  pairs_save();
}
