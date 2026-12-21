/* Host test of the dongle's hopping: the real doorman/dongle-fw/src/link.c built on the PC (stub/nrf.h), its
 * hop step (hop_cycle_start: the mask taken at a cycle start, the 2 s adaptive round, a new home from cmd 0x36)
 * driven directly with made-up per-channel loss. Nothing here runs the radio.
 *   1. No home, and an explicit 0x36 0xFFFF: the mask equals master's rule round for round (ref_eval below is
 *      master's channels_eval as of f4269bb, copied, with 0x0035's clean-quarter baseline), over thousands of
 *      random rounds.
 *   2. Homes 0x00FF and 0xFF00: every mask and every channel hopped on is inside the home; never fewer than
 *      HOME_MIN on; a new home starts with all its channels on.
 *   3. Fixed cases: floors inside a home, a home mostly hit by Wi-Fi, refused homes, back to all 16 (at least 8
 *      on, time-outs carried over, and one read the wrong way round after 2^31 ms treated as over).
 *   4. Repeater mode (cmd 0x31, AUTO_IDLE_MS): on by default, off and on again, off clears a repeater role set by
 *      hand; a dongle that had a device of its own lately never becomes a repeater on its own.
 *   5. Dongle sync: the leader takes the slot, count and reserve its last beacon gave the followers.
 *      A follower that misses a changed period can find the leader again before the sync timeout.
 *   6. Saved repeater target filters JOINs, and returning to normal restores automatic selection.
 *   7. Follower rank: keep hearing lower siblings, split a contested turn, and recover after a sibling leaves.
 *   8. An in-step group recovers when all its previously absent repeaters return.
 *   9. Boot import from both legacy pairing pages keeps the slot data and repeater settings.
 *  10. A follower that missed a change of period, with the leader back on the old one: which phases its tail
 *      listens find without the retry scan (spare tails, sibling turns, probe turns), also while relaying.
 *  11. In step with more devices than the shared count: no restart storm, every device polled in turn.
 *  12. Antenna diversity (antsel.h, a board with antsw): over the in-step schedule of ranks 0-3, the join channel's
 *      beacons and its listens each take both antennas, in turn.
 *   hop_test            exit status 0 when every check passed */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nrf.h"

/* Allow radio_off's timer wait to finish when a test starts the stub receiver. */
static int run_radio_clock;
static void (*radio_step)(void);
static NRF_TIMER_Type *test_timer3(void)
{
  if (run_radio_clock) {
    stub_timer3.CC[0]++;
    if (radio_step) radio_step();
  }
  return &stub_timer3;
}
#undef NRF_TIMER3
#define NRF_TIMER3 test_timer3()
/* Give the boot import a RAM-backed flash page. */
static uintptr_t test_pair_page;
/* An erase register written erases that page, at the next access. The register holds 32 bits, not the host
   address: the one page there is is erased. */
extern NRF_NVMC_Type stub_nvmc;
static NRF_NVMC_Type *test_nvmc(void)
{
  if (stub_nvmc.ERASEPAGE || stub_nvmc.ERASEPAGEPARTIAL) {
    if (test_pair_page) memset((void *)test_pair_page, 0xFF, 4096);
    stub_nvmc.ERASEPAGE = stub_nvmc.ERASEPAGEPARTIAL = 0;
  }
  return &stub_nvmc;
}
#undef NRF_NVMC
#define NRF_NVMC test_nvmc()
#undef BOARD_PAIR_PAGE
#define BOARD_PAIR_PAGE test_pair_page
#include "../dongle-fw/src/link.c"
#include "antsel.h"   /* (link.c only includes it for a board with antsw; built here as the Pro Micro) */

/* main.c's: this test links link.c alone; the USB interface count is the full DONGLE_NIF (no compatibility/fail-safe). */
int usb_nif(void) { return DONGLE_NIF; }

volatile uint32_t ms_ticks;
volatile uint16_t stall_marks;                             /* main.c's */
NRF_RADIO_Type stub_radio;
NRF_TIMER_Type stub_timer1, stub_timer2, stub_timer3;
NRF_PPI_Type stub_ppi;
NRF_CLOCK_Type stub_clock;
NRF_FICR_Type stub_ficr;
NRF_NVMC_Type stub_nvmc;
static NRF_RNG_Type stub_rng_regs;
NRF_RNG_Type *stub_rng(void) { stub_rng_regs.EVENTS_VALRDY = 1; stub_rng_regs.VALUE = (uint32_t)rand() & 0xFF; return &stub_rng_regs; }

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; if (fails <= 20) { printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint32_t rs = 0x9E3779B9u;
static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }
/* popc: link.c's own (included above) */

/* ---- master's rule (f4269bb link.c, channels_typical_loss / channels_eval), on its own state; since 0x003B all 16
   may go below CH_MIN_ON to HOME_MIN for clearly bad channels, as a home does ---- */
static struct { uint16_t polls, lost; uint32_t off_until_ms; uint8_t loss_pct, strikes; } rc[DML_NHOP];
static uint16_t ref_mask = 0xFFFF, ref_next = 0xFFFF;
static uint32_t ref_eval_ms;
static uint8_t ref_typical(uint16_t m)
{
  uint8_t v[DML_NHOP]; int n = 0;
  for (int k = 0; k < DML_NHOP; k++)
    if ((m >> k) & 1 && rc[k].polls >= 20) {
      uint8_t x = rc[k].loss_pct; int i = n++;
      while (i > 0 && v[i - 1] > x) { v[i] = v[i - 1]; i--; }
      v[i] = x;
    }
  return n ? v[n / 2] : 0;
}
static void ref_eval(void)
{
  if (ms_ticks - ref_eval_ms < 2000) return;
  ref_eval_ms = ms_ticks;
  uint16_t m = ref_mask;
  int on = 0;
  for (int k = 0; k < DML_NHOP; k++) {
    rc[k].loss_pct = rc[k].polls ? (uint8_t)(100u * rc[k].lost / rc[k].polls) : 0;
    if ((m >> k) & 1) {
      on++;
      if (rc[k].polls >= 20 && rc[k].loss_pct <= 2 + ref_typical(m) && rc[k].strikes && ms_ticks - rc[k].off_until_ms > 120000)
        rc[k].strikes--;
    }
  }
  unsigned typical = ref_typical(m);
  {                                                          /* 0x0035: the clean quarter when clearly better */
    uint8_t v[DML_NHOP]; int n = 0;
    for (int k = 0; k < DML_NHOP; k++)
      if ((m >> k) & 1 && rc[k].polls >= 20) { uint8_t x = rc[k].loss_pct; int i = n++; while (i > 0 && v[i - 1] > x) { v[i] = v[i - 1]; i--; } v[i] = x; }
    const unsigned clean = n ? v[(n - 1) / 4] : 0;
    if (typical > clean + CH_BAD_PCT) typical = clean;
  }
  const unsigned bad = CH_BAD_PCT + typical;
  const int everywhere = typical >= CH_EVERYWHERE_PCT;
  for (;;) {
    int worst = -1;
    for (int k = 0; k < DML_NHOP; k++)
      if ((m >> k) & 1 && rc[k].polls >= 20 && rc[k].loss_pct > bad &&
          (worst < 0 || rc[k].loss_pct > rc[worst].loss_pct)) worst = k;
    if (worst < 0 || everywhere) break;
    if (on <= CH_MIN_ON && (on <= HOME_MIN || rc[worst].loss_pct < 2 * typical || rc[worst].lost < CH_CLEAR_LOST)) break;
    m &= (uint16_t)~(1u << worst); on--;
    uint32_t off = 30000u << (rc[worst].strikes < 4 ? rc[worst].strikes : 4);
    if (off > 300000u) off = 300000u;
    rc[worst].off_until_ms = ms_ticks + off;
    if (rc[worst].strikes < 8) rc[worst].strikes++;
  }
  int back = -1;
  for (int k = 0; k < DML_NHOP; k++)
    if (!((m >> k) & 1) && (int32_t)(ms_ticks - rc[k].off_until_ms) >= 0 &&
        (back < 0 || (int32_t)(rc[k].off_until_ms - rc[back].off_until_ms) < 0)) back = k;
  if (back >= 0 || on == 0) { if (back < 0) back = 0; m |= (uint16_t)(1u << back); rc[back].off_until_ms = ms_ticks; }
  for (int k = 0; k < DML_NHOP; k++) { rc[k].polls = 0; rc[k].lost = 0; }
  ref_next = m;
}

/* ---- driving link.c ---- */
static void reset_all(uint32_t ms)
{
  memset(chs, 0, sizeof chs); memset(rc, 0, sizeof rc);
  mask = next_mask = 0xFFFF; home = 0xFFFF; home_set = 0; ch_eval_ms = 0; cycle = 0;
  ch_cfg.bad = CH_BAD_PCT; ch_cfg.min_on = 0; ch_cfg.everywhere = CH_EVERYWHERE_PCT; ch_cfg.flags = 0;
  ref_mask = ref_next = 0xFFFF; ref_eval_ms = 0;
  ms_ticks = ms;
}
static int cmd_tuning(uint8_t bad, uint8_t min_on, uint8_t everywhere, uint8_t flags, uint8_t out[7])
{
  uint8_t in[64] = { 0x30, 1, bad, min_on, everywhere, flags }, d[61] = { 0 }, st = 0;
  CHECK(link_cmd(in, d, &st) == 1, "0x30 not handled");
  if (out) memcpy(out, d, 7);
  return st;
}
static int cmd_home(uint16_t h, uint16_t *home_out, uint16_t *mask_out)
{
  uint8_t in[64] = { 0x36, 1, (uint8_t)h, (uint8_t)(h >> 8) }, d[61] = { 0 }, st = 0;
  CHECK(link_cmd(in, d, &st) == 1, "0x36 not handled");
  if (home_out) *home_out = (uint16_t)(d[0] | d[1] << 8);
  if (mask_out) *mask_out = (uint16_t)(d[2] | d[3] << 8);
  return st;
}
/* One round's statistics on the channels in use (what the dongle counts over 2 s), the same for both. */
static void make_round(uint16_t polls[DML_NHOP], uint16_t lost[DML_NHOP])
{
  const uint32_t kind = rnd() % 100;
  int lo = 0, hi = -1;
  if (kind >= 50 && kind < 70) { lo = (int)(rnd() % 12); hi = lo + 3 + (int)(rnd() % 7); }   /* a Wi-Fi block */
  for (int k = 0; k < DML_NHOP; k++) {
    unsigned pct;
    if (kind < 50) pct = rnd() % 6 + (rnd() % 100 < 25 ? 15 + rnd() % 45 : 0);   /* clean, a few bad */
    else if (kind < 70) pct = (k >= lo && k <= hi) ? 20 + rnd() % 30 : rnd() % 5;
    else if (kind < 85) pct = 18 + rnd() % 25;                                     /* the link full: loss everywhere */
    else pct = rnd() % 101;
    polls[k] = (uint16_t)(rnd() % 100 < 10 ? rnd() % 20 : 20 + rnd() % 230);
    lost[k] = (uint16_t)(polls[k] * pct / 100);
  }
}
/* One 2 s round: the time moves on (sometimes minutes, so time-outs end), both rules judge the same loss. */
static void round_both(int with_ref)
{
  uint16_t p[DML_NHOP], l[DML_NHOP];
  make_round(p, l);
  ms_ticks += rnd() % 100 < 3 ? 60000 + rnd() % 300000 : 2000 + rnd() % 400;
  for (int k = 0; k < DML_NHOP; k++) {
    const int fw_on = (next_mask >> k) & 1, ref_on = (ref_next >> k) & 1;
    chs[k].polls = fw_on ? p[k] : 0; chs[k].lost = fw_on ? l[k] : 0;
    if (with_ref) { rc[k].polls = ref_on ? p[k] : 0; rc[k].lost = ref_on ? l[k] : 0; }
  }
  hop_cycle_start();                                       /* this cycle: mask taken, the round judged */
  if (with_ref) { ref_mask = ref_next; ref_eval(); }
}
/* Cycles between rounds: every channel hopped on is in the mask (and in the home). */
static void cycles(int n, uint16_t within)
{
  for (int i = 0; i < n; i++) {
    hop_cycle_start();
    int ok = 0;
    for (int k = 0; k < DML_NHOP; k++) if (((mask & within) >> k) & 1 && dml_hop_ch[k] == cur_ch) ok = 1;
    CHECK(ok, "cycle %u: channel %u outside mask %04x / home %04x", cycle, cur_ch, mask, within);
  }
}

static void test_master_equal(int explicit_ffff, int rounds)
{
  reset_all(1000);
  if (explicit_ffff) {
    uint16_t h = 0;
    CHECK(cmd_home(0xFFFF, &h, 0) == 0 && h == 0xFFFF, "0x36 0xFFFF refused");
    CHECK(!home_set, "0x36 0xFFFF on a dongle on all 16 should change nothing");
  }
  int diverged = 0;
  for (int r = 0; r < rounds && !diverged; r++) {
    round_both(1);
    if (mask != ref_mask || next_mask != ref_next) diverged = 1;
    CHECK(mask == ref_mask && next_mask == ref_next, "%s round %d: mask %04x next %04x, master %04x next %04x",
          explicit_ffff ? "0xFFFF" : "no home", r, mask, next_mask, ref_mask, ref_next);
    CHECK(popc(next_mask) >= HOME_MIN, "all 16: fewer than %d on (%04x)", HOME_MIN, next_mask);
    cycles(3, 0xFFFF);
  }
}

static void test_home_random(uint16_t h, int rounds)
{
  reset_all(5000);
  for (int r = 0; r < 50; r++) round_both(0);              /* some history on all 16 first */
  uint16_t hh = 0, mm = 0;
  CHECK(cmd_home(h, &hh, &mm) == 0 && hh == h, "home %04x refused", h);
  hop_cycle_start();                                       /* taken at the next cycle start */
  CHECK(next_mask == h, "home %04x: the new home starts with all its channels on, next mask %04x", h, next_mask);
  hop_cycle_start();
  CHECK(mask == h, "home %04x: mask %04x one cycle later", h, mask);
  int minon = 16;
  for (int r = 0; r < rounds; r++) {
    round_both(0);
    CHECK((next_mask & (uint16_t)~h) == 0 && next_mask, "home %04x round %d: next mask %04x leaves it", h, r, next_mask);
    if (popc(next_mask) < minon) minon = popc(next_mask);
    CHECK(popc(next_mask) >= HOME_MIN, "home %04x round %d: %d on", h, r, popc(next_mask));
    cycles(3, h);
  }
  printf("  home %04x: %d rounds, fewest on %d\n", h, rounds, minon);
}

/* fixed loss on the channels in use, then one round and the cycle start that takes its result */
static void fixed_round(const uint8_t pct[DML_NHOP])
{
  ms_ticks += 2000;
  for (int k = 0; k < DML_NHOP; k++) {
    const int on = (next_mask >> k) & 1;
    chs[k].polls = on ? 200 : 0; chs[k].lost = on ? (uint16_t)(200 * pct[k] / 100) : 0;
  }
  hop_cycle_start();
  hop_cycle_start();
}

static void test_fixed(void)
{
  uint8_t clean[DML_NHOP], two[DML_NHOP], wifi[DML_NHOP];
  for (int k = 0; k < DML_NHOP; k++) { clean[k] = 2; two[k] = 2; wifi[k] = 2; }
  two[1] = 40; two[5] = 35;
  for (int k = 0; k <= 6; k++) wifi[k] = 35;                /* 7 of 0x00FF's 8 lossy, as Wi-Fi 1 + 6 hits that home */

  /* refused / read-only */
  reset_all(1000);
  CHECK(cmd_home(0x0007, 0, 0) == 2 && home == 0xFFFF && !home_set, "3 channels must be refused, nothing changed");
  CHECK(cmd_home(0x0000, 0, 0) == 0 && home == 0xFFFF && !home_set, "0 only reads");
  uint16_t hh, mm;
  CHECK(cmd_home(0x00FF, &hh, &mm) == 0 && hh == 0x00FF && home_set, "0x00FF taken");
  CHECK(cmd_home(0x00FF, 0, 0) == 0 && home == 0x00FF, "the same home again: nothing");
  hop_cycle_start(); hop_cycle_start();
  CHECK(mask == 0x00FF, "home 0x00FF: mask %04x", mask);

  /* inside a home: clean keeps all 8; two bad ones go */
  for (int i = 0; i < 3; i++) fixed_round(clean);
  CHECK(mask == 0x00FF, "home, clean: mask %04x", mask);
  fixed_round(two);
  CHECK(mask == (0x00FF & ~0x0022), "home, two bad (bits 1, 5): mask %04x", mask);

  /* half of the home bad: judged on the lower median (the upper one is a bad channel), all four go */
  uint8_t half[DML_NHOP], mild[DML_NHOP];
  for (int k = 0; k < DML_NHOP; k++) { half[k] = 2; mild[k] = 10; }
  half[0] = 30; half[2] = 35; half[4] = 40; half[6] = 45;
  mild[3] = 19; mild[7] = 19;                               /* bad (over 10 + 8), not twice the typical */
  reset_all(1000);
  cmd_home(0x00FF, 0, 0); hop_cycle_start(); hop_cycle_start();
  fixed_round(half);
  CHECK(mask == 0x00AA, "home, 4 of 8 bad: mask %04x (the four bad ones dropped)", mask);
  /* above HOME_KEEP every bad channel goes, clearly bad or not */
  reset_all(1000);
  cmd_home(0x00FF, 0, 0); hop_cycle_start(); hop_cycle_start();
  fixed_round(mild);
  CHECK(mask == 0x0077, "home, typical 10 %%, two at 19 %%: mask %04x (both dropped above keep)", mask);

  /* a home mostly hit (7 of 8 lossy): the typical channel is a lossy one, nothing is dropped (the doc says so) */
  reset_all(1000);
  cmd_home(0x00FF, 0, 0); hop_cycle_start(); hop_cycle_start();
  for (int i = 0; i < 5; i++) fixed_round(wifi);
  CHECK(mask == 0x00FF, "home 0x00FF with 7 of 8 hit: mask %04x (stays on all 8; documented limit)", mask);

  /* all 16 with those 7 lossy: master's rule drops the 7 (7 of 16 is under half; Wi-Fi 1 + 6 hits 8 of 16,
     and then master drops nothing) */
  reset_all(1000);
  for (int i = 0; i < 5; i++) fixed_round(wifi);
  CHECK(mask == 0xFF80, "all 16, 7 hit: mask %04x (the 7 dropped, the 9 clean ones kept)", mask);

  /* back to all 16: at least 8 on; a fresh time-out carries over */
  reset_all(1000);
  cmd_home(0x00FF, 0, 0); hop_cycle_start(); hop_cycle_start();
  for (int i = 0; i < 3; i++) fixed_round(two);           /* bits 1 and 5 timed out (30 s+) */
  cmd_home(0xFFFF, 0, 0); hop_cycle_start(); hop_cycle_start();
  CHECK(popc(mask) >= CH_MIN_ON && !(mask & 0x0022), "back to 16 at once: mask %04x (1 and 5 still timed out)", mask);

  /* back to all 16 after a home held for more than 2^31 ms: time-outs from before read as over */
  reset_all(1000);
  chs[12].off_until_ms = ms_ticks + 30000;                  /* struck on all 16, then a home without it */
  cmd_home(0x00FF, 0, 0); hop_cycle_start(); hop_cycle_start();
  ms_ticks += 0x80000000u + 60000u;                         /* 24.8 days and a minute on */
  chs[3].off_until_ms = ms_ticks + 30000;                   /* and one struck just now, inside the home */
  cmd_home(0xFFFF, 0, 0); hop_cycle_start(); hop_cycle_start();
  CHECK(mask == 0xFFF7, "after 2^31 ms: old time-outs (12) and never-struck channels read as over, the fresh one (3) "
        "stays: mask %04x", mask);
}

/* Wi-Fi over most of the band, as a user's 1-dongle, 6-device room measured it (2404, 2449, 2474, 2479 clean; the
   rest 12-30 %): Auto must reach the clean channels on its own. `total` polls a round, split over the channels on
   (one device: ~250). Returns the average loss over rounds 100-400 (channels coming back after their time off
   included), in tenths of a percent. */
static int wifi_band_loss(unsigned total)
{
  static const uint8_t pct[DML_NHOP] = { 3, 21, 25, 22, 25, 26, 25, 24, 17, 2, 14, 24, 16, 12, 3, 0 };
  reset_all(1000);
  unsigned long sum = 0, polls = 0;
  for (int r = 0; r < 400; r++) {
    ms_ticks += 2000;
    const int on = popc(next_mask);
    for (int k = 0; k < DML_NHOP; k++) {
      const int is_on = (next_mask >> k) & 1;
      const uint16_t p = is_on ? (uint16_t)(total / (unsigned)on) : 0;
      chs[k].polls += p; chs[k].lost += (uint16_t)(p * pct[k] / 100);   /* as the radio counts: on top of what is left */
      if (r >= 100) { sum += chs[k].lost; polls += p; }
    }
    hop_cycle_start(); hop_cycle_start();
    CHECK(popc(next_mask) >= HOME_MIN, "wifi band round %d: %d on", r, popc(next_mask));
  }
  return polls ? (int)(1000 * sum / polls) : 0;
}

static void test_wifi_band(void)
{
  const int six = wifi_band_loss(6u * 250u), one = wifi_band_loss(250u);
  CHECK(six < 50, "Wi-Fi over most of the band, 6 devices: %d.%d %% loss (the clean channels alone lose ~2 %%)", six / 10, six % 10);
  CHECK(one < 60, "Wi-Fi over most of the band, 1 device: %d.%d %% loss", one / 10, one % 10);
  CHECK(!(mask & 0x3DFE) || popc(mask) > 4, "settled on the clean channels: mask %04x", mask);
  printf("  Wi-Fi over most of the band: %d.%d %% loss with 6 devices, %d.%d %% with 1 (a floor of 8: 8.2 %% and 6.5 %%)\n",
         six / 10, six % 10, one / 10, one % 10);
}

/* ---- the pairing list (fw 0x003B): 64 paired, 10 slots, a device keeps its slot ---- */
static void list_reset(void)
{
  memset(&plist, 0, sizeof plist); memset(&pairs, 0, sizeof pairs); memset(ent_else_ms, 0, sizeof ent_else_ms);
  for (int i = 0; i < PAIR_LIST_MAX; i++) plist.e[i].slot = 0xFF;
  for (int k = 0; k < DML_SLOTS; k++) { slot_ent[k] = -1; sl[k].active = 0; sl[k].last_resp_ms = 0; }
  pend_ent = -1; pend_slot = 0xFF; assign_left = 0; pairing_until_ms = 0; pair_target = 0xFF; pair_any = 0;
  just_paired_slot = 0xFF; kick_slot = 0xFF; guest_slot = 0xFF; pair_replace = 0; guest_answered = guest_off_sent = 0;
  for (int k = 0; k < DML_SLOTS; k++) { sl[k].skip_until = 0; sl[k].join_ms = 0; sl[k].down_len = 0; }
}
static void dev_id(int i, uint8_t id[8]) { memset(id, 0, 8); id[0] = 0xA0; id[1] = (uint8_t)i; id[7] = 0x5A; }
static void jreq(int dev, int pairing)
{
  uint8_t r[DML_JREQ_LEN + 4] = { DML_JREQ };
  dev_id(dev, r + 1);
  r[9] = pairing ? DML_JF_PAIR : 0;
  join_request(r, DML_JREQ_LEN);
}
static int slot_of(int dev) { uint8_t id[8]; dev_id(dev, id); const int e = ent_find(id); return e < 0 ? -2 : plist.e[e].slot < DML_SLOTS ? plist.e[e].slot : -1; }
static void answered(int k) { uint8_t r[16] = { 0 }; answer_state(&sl[k], (uint8_t)k, r, 0); assign_left = 0; }
static int list_cmd(uint8_t c, uint8_t a, uint8_t b, const char *txt, uint8_t d[61])
{
  uint8_t in[64] = { c, 1, a, b }, st = 0;
  if (txt) memcpy(in + 4, txt, strlen(txt));
  memset(d, 0, 61);
  CHECK(link_cmd(in, d, &st), "command %02x handled", c);
  return st;
}

static void check_pair_import(const char *format, uint32_t used, const uint8_t id[][8],
                              const char name[][64], const uint32_t *radio, const role_store_t *role)
{
  pairs_load();
  link_flush();                                             /* the save runs in steps */
  CHECK(pairs.used == used, "%s keeps the used slots", format);
  CHECK(!memcmp(&pairs.r, role, sizeof *role), "%s keeps the role in the slot view", format);
  CHECK(!memcmp(&plist.r, role, sizeof *role), "%s keeps the role in the list", format);
  CHECK(plist.magic == PLIST_MAGIC && !memcmp((const void *)PAIR_PAGE, &plist, sizeof plist),
        "%s saves the imported list", format);
  for (int k = 0; k < DML_SLOTS; k++) {
    if (!((used >> k) & 1)) {
      CHECK(slot_ent[k] == -1, "%s slot %d stays empty", format, k);
      continue;
    }
    const int e = ent_find(id[k]);
    CHECK(e >= 0 && plist.e[e].slot == k && slot_ent[k] == e, "%s slot %d keeps its list entry", format, k);
    CHECK(!memcmp(pairs.id[k], id[k], 8), "%s slot %d keeps its id", format, k);
    CHECK(e >= 0 && !strcmp(plist.e[e].name, name[k]), "%s slot %d keeps its list name", format, k);
    CHECK(!strcmp(pairs.name[k], name[k]), "%s slot %d keeps its slot name", format, k);
    CHECK(e >= 0 && plist.e[e].radio == radio[k], "%s slot %d keeps its list radio version", format, k);
    CHECK(pairs.radio[k] == radio[k], "%s slot %d keeps its slot radio version", format, k);
  }
}

/* A save cut short (a crash or unplug partway): the secret survives, so every device's key stays valid. */
static void test_torn_save(void)
{
  void *page = malloc(4096);
  if (!page) abort();
  test_pair_page = (uintptr_t)page;
  stub_nvmc.READY = 1;
  memset(page, 0xFF, 4096);
  pairs_load(); link_flush();                               /* a fresh secret, saved */
  uint8_t master[32]; memcpy(master, plist.master, 32);
  uint8_t id[8]; dev_id(2, id);
  const int e = ent_alloc(0);
  if (e >= 0) { memcpy(plist.e[e].id, id, 8); plist.e[e].used = 1; }
  CHECK(e >= 0, "torn save: an entry added");
  if (e < 0) { test_pair_page = 0; free(page); return; }
  bind(e, 2); plist.e[e].key = 7; link_flush();
  const unsigned n = sizeof plist / 4;
  int kept = 0, tries = 0;
  for (unsigned stop = 1; stop < n + SAVE_WORDS; stop += 37, tries++) {
    pairs_save();
    while (sv_state == 1) pairs_step();                     /* erased */
    while (sv_state == 2 && sv_word < stop) pairs_step();   /* then cut short */
    sv_state = 0; sv_again = 0;
    pairs_load();
    kept += !memcmp(plist.master, master, 32);
    link_flush();
  }
  CHECK(kept == tries, "torn save: the secret kept every time (%d of %d)", kept, tries);
  /* cut just before the magic: the list is whole and kept */
  int g = ent_find(id);
  if (g < 0) { g = ent_alloc(0); if (g >= 0) { memcpy(plist.e[g].id, id, 8); plist.e[g].used = 1; } }
  if (g >= 0) { bind(g, 2); plist.e[g].key = 7; }
  pairs_save();
  while (sv_state == 1) pairs_step();
  while (sv_state == 2 && sv_word + SAVE_WORDS < n) pairs_step();
  pairs_step();                                             /* the rest, the magic last: then wiped as if cut off */
  ((pair_list_t *)page)->magic = 0xFFFFFFFFu;
  sv_state = 0; sv_again = 0;
  pairs_load();
  const int f = ent_find(id);
  CHECK(f >= 0 && plist.e[f].key == 7 && slot_ent[2] == f, "torn save: the pairing and its key epoch kept");
  stub_nvmc.READY = 0;
  test_pair_page = 0;
  free(page);
  list_reset();
}

static void test_pair_import(void)
{
  const size_t page_size = 4096;
  void *page = malloc(page_size);
  if (!page) abort();
  test_pair_page = (uintptr_t)page;
  stub_nvmc.READY = 1;

  pair_store_t old = {
    .magic = PAIR_MAGIC, .used = (1u << 0) | (1u << 4) | (1u << 9), .names_magic = NAME_MAGIC,
    .name = { [0] = "One", [4] = "Two", [9] = "Three" },
    .radios_magic = RADIO_MAGIC,
    .radio = { [0] = 0x6A00002B, [4] = 0x6A00002A, [9] = 0x6A000029 },
    .r = { .rmagic = ROLE_MAGIC, .sat_mask = 3, .flags = ROLE_F_NO_AUTO | 1u << ROLE_F_LAT_SHIFT }
  };
  for (int k = 0; k < DML_SLOTS; k++) if ((old.used >> k) & 1) dev_id(k, old.id[k]);
  memset(page, 0xFF, page_size);
  memcpy(page, &old, sizeof old);
  check_pair_import("OHP1", old.used, old.id, old.name, old.radio, &old.r);

  pair_store8_t old8 = {
    .magic = PAIR_MAGIC8, .used = (1u << 0) | (1u << 4) | (1u << 7), .names_magic = NAME_MAGIC,
    .name = { [0] = "Four", [4] = "Five", [7] = "Six" },
    .r = { .rmagic = ROLE_MAGIC, .role = 1, .sat_id = 1, .main_base = 0x13573579 }
  };
  const uint32_t no_radio[8] = { 0 };                        /* OHPR did not store radio versions */
  for (int k = 0; k < 8; k++) if ((old8.used >> k) & 1) dev_id(k, old8.id[k]);
  memset(page, 0xFF, page_size);
  memcpy(page, &old8, sizeof old8);
  check_pair_import("OHPR", old8.used, old8.id, old8.name, no_radio, &old8.r);

  stub_nvmc.READY = 0;
  test_pair_page = 0;
  free(page);
  list_reset();                                             /* leave no imported list or repeater role behind */
}

static void test_pair_list(void)
{
  uint8_t d[61], id[8];
  list_reset(); ms_ticks = 1000;
  for (int i = 0; i < 10; i++) {                            /* ten paired: slots 0-9 in order */
    pairing_until_ms = ms_ticks + 30000; jreq(i, 1);
    CHECK(slot_of(i) == i, "device %d paired into slot %d", i, slot_of(i));
    answered(i);
  }
  CHECK(pairs.used == 0x3FF, "slot view: all ten used (%03x)", (unsigned)pairs.used);
  ms_ticks = 100000;
  for (int k = 0; k < 10; k++) { sl[k].active = 0; sl[k].last_resp_ms = 60000 + 1000u * (uint32_t)k; }
  sl[3].last_resp_ms = 30000;                               /* all off; 3 off the longest */
  pairing_until_ms = ms_ticks + 30000; jreq(10, 1);          /* an 11th, paired by hand: the longest-off slot */
  CHECK(slot_of(10) == 3 && slot_of(3) == -1, "11th paired into slot 3 (%d), device 3 kept without a slot (%d)", slot_of(10), slot_of(3));
  dev_id(10, id);
  CHECK(!memcmp(pairs.id[3], id, 8), "slot 3's id is the new device's");
  answered(3); sl[3].active = 1;
  CHECK(list_cmd(0x46, 0, 0, 0, d) == 0 && d[0] == PAIR_LIST_MAX && d[1] == 11, "11 on the list (%u of %u)", d[1], d[0]);

  /* device 3 comes back as a spare: the longest-off slot past SLOT_TAKE_MS, taken only once it answers */
  sl[0].last_resp_ms = 98000;                               /* off 2 s: a dropout, not taken */
  jreq(3, 0);
  CHECK(pend_ent >= 0 && pend_slot == 1, "spare waits on slot 1 (slot 0 just dropped): %d", pend_slot);
  CHECK(slot_of(1) == 1 && slot_of(3) == -1, "nothing moves before it answers");
  answered(1);
  CHECK(slot_of(3) == 1 && slot_of(1) == -1 && pend_ent < 0, "answered: device 3 on slot 1, device 1 without a slot");
  sl[1].active = 1;

  /* its own slot: a device bound to a slot always gets it back */
  jreq(5, 0);
  CHECK(assign_slot == 5 && assign_left, "device 5 back on its own slot");
  assign_left = 0;

  /* every slot's device on: a spare waits */
  for (int k = 0; k < 10; k++) { sl[k].active = 1; sl[k].last_resp_ms = ms_ticks; }
  jreq(1, 0);
  CHECK(pend_ent < 0 && !assign_left && slot_of(1) == -1, "all on: the spare gets nothing");
  /* paired as a spare with every slot's device on: the slot connected last is lent for a moment, its device dropped
     first; the spare connects there only to be turned off, then the slot's own device comes back */
  for (int k = 0; k < 10; k++) sl[k].join_ms = 1000u + (uint32_t)k;
  sl[4].join_ms = 90000;                                    /* slot 4's device connected last */
  pairing_until_ms = ms_ticks + 30000; jreq(20, 1);
  CHECK(kick_slot == 4 && slot_skipping(&sl[4]) && !assign_left && slot_of(20) == -1, "slot 4's device dropped first (kick %u)", kick_slot);
  CHECK(pairing_until_ms > ms_ticks, "pairing stays open meanwhile");
  ms_ticks += 500; jreq(20, 1);
  CHECK(!assign_left, "not before its radio has given the dongle up");
  ms_ticks += 1000; sl[4].active = 0; jreq(20, 1);
  CHECK(guest_slot == 4 && assign_left && assign_slot == 4 && slot_of(20) == -1 && kick_slot == 0xFF,
        "then the spare is connected on slot 4 as a guest, keeping no slot (guest %u assign %u/%u slot %d kick %u)", guest_slot, assign_left, assign_slot, slot_of(20), kick_slot);
  dev_id(4, id);
  CHECK(!memcmp(pairs.id[4], id, 8), "slot 4 stays its own device's");
  answered(4);
  sl[4].down_len = 0; guest_tick();
  CHECK(guest_off_sent && sl[4].down_len == 8 && sl[4].down_buf[1] == 'P', "the guest is turned off once it answers");
  jreq(4, 0);
  CHECK(!assign_left, "slot 4's device waits while the guest is there");
  sl[4].active = 0; guest_tick();
  CHECK(guest_slot == 0xFF, "the guest gone, the slot is free again");
  jreq(4, 0);
  CHECK(assign_left && assign_slot == 4, "slot 4's device comes back to it");
  assign_left = 0;
  /* pairing into a slot whose device is on: dropped first, then the new device takes it */
  for (int k = 0; k < 10; k++) sl[k].active = 1;
  sl[6].down_len = 0;
  pair_target = 6; pairing_until_ms = ms_ticks + 30000; jreq(21, 1);
  CHECK(kick_slot == 6 && !assign_left && slot_of(21) == -1 && sl[6].down_len == 8 && sl[6].down_buf[1] == 'P' && !slot_skipping(&sl[6]),
        "replacing slot 6: its device is turned off (still polled to get it there), the new one not there yet");
  ms_ticks += 600; jreq(21, 1);
  CHECK(slot_skipping(&sl[6]) && !assign_left, "then dropped");
  ms_ticks += 1400; sl[6].active = 0; jreq(21, 1);
  CHECK(slot_of(21) == 6 && assign_left && assign_slot == 6 && slot_of(6) == -1, "then slot 6 is the new device's, the old one a spare");
  pair_target = 0xFF; assign_left = 0;
  /* the replace flag (SteamVR's pairing, "Replace a slot"): with every slot's device on, the one connected last is
     replaced (turned off) instead of the new device being a spare */
  for (int k = 0; k < 10; k++) { sl[k].active = 1; sl[k].last_resp_ms = ms_ticks; sl[k].join_ms = 1000u + (uint32_t)k; sl[k].down_len = 0; sl[k].skip_until = 0; }
  sl[2].join_ms = ms_ticks;
  pair_replace = 1; pairing_until_ms = ms_ticks + 30000; jreq(22, 1);
  CHECK(kick_slot == 2 && !kick_guest && sl[2].down_len == 8, "replace: slot 2 (connected last) is turned off");
  ms_ticks += 600; jreq(22, 1); ms_ticks += 1400; sl[2].active = 0; jreq(22, 1);
  CHECK(slot_of(22) == 2 && guest_slot == 0xFF, "and the new device keeps slot 2");
  pair_replace = 0; assign_left = 0;
  /* not paired by anything: nobody is turned off */
  for (int k = 0; k < 10; k++) { sl[k].active = 1; sl[k].down_len = 0; }
  pairing_until_ms = ms_ticks + 30000;
  int any = 0; for (int k = 0; k < 10; k++) any |= sl[k].down_len != 0;
  CHECK(!any && kick_slot == 0xFF, "opening pairing alone turns nothing off");

  /* another dongle took a device paired here too: not answered for a while */
  for (int k = 0; k < 10; k++) sl[k].active = 0;
  ms_ticks += 60000;
  dev_id(1, id);
  other_assign(id);
  jreq(1, 0);
  CHECK(pend_ent < 0 && !assign_left, "a device another dongle just took is left to it");
  ms_ticks += 4000;
  jreq(1, 0);
  CHECK(pend_ent >= 0 || assign_left, "later it may come here again");
  pend_ent = -1; pend_slot = 0xFF; assign_left = 0;

  /* just started: a spare doesn't take a slot whose device may still come */
  const uint32_t keep = ms_ticks; ms_ticks = 5000;
  jreq(1, 0);
  CHECK(pend_ent < 0 && !assign_left, "right after a restart, no slot taken");
  ms_ticks = keep;

  /* names: 43 bytes, cut before a split character */
  CHECK(list_cmd(0x49, 0, 44, "0123456789012345678901234567890123456789abcd", d) == 2, "a 44-byte name refused");
  dev_id(5, id); const int e5 = ent_find(id);
  CHECK(list_cmd(0x49, (uint8_t)e5, 9, "Left foot", d) == 0 && !strcmp(pairs.name[5], "Left foot"), "an entry's name shows on its slot (%s)", pairs.name[5]);
  CHECK(list_cmd(0x46, (uint8_t)e5, 0, 0, d) == 0 && d[2] == 1 && d[3] == 5 && d[17] == 9 && !memcmp(d + 18, "Left foot", 9), "entry read back");
  char cut[64]; name_cut(cut, "abc\xE6\x97\xA5", 5);
  CHECK(!strcmp(cut, "abc"), "a cut name ends before a split character (%s)", cut);
  CHECK(list_cmd(0x34, 6, 4, "Hand", d) == 0 && list_cmd(0x46, (uint8_t)ent_find(pairs.id[6]), 0, 0, d) == 0 && d[17] == 4,
        "a slot's name (0x34) lands on its device's entry");

  /* forgetting: an entry, a slot, everything */
  CHECK(list_cmd(0x48, (uint8_t)e5, 0, 0, d) == 0 && slot_of(5) == -2 && !((pairs.used >> 5) & 1), "entry forgotten frees its slot");
  uint8_t in[64] = { 0x26, 1, 2 }, st = 0;
  link_cmd(in, d, &st);
  CHECK(slot_of(22) == -2, "0x26 on a slot forgets its device");
  in[2] = 0xFF; link_cmd(in, d, &st);
  CHECK(list_cmd(0x46, 0, 0, 0, d) == 0 && d[1] == 0 && !pairs.used, "0x26 0xFF forgets the whole list");

  /* the list fills: 64, then pairing a 65th is refused without touching the others */
  for (int i = 0; i < PAIR_LIST_MAX; i++) { pairing_until_ms = ms_ticks + 30000; jreq(100 + i, 1); }
  CHECK(list_cmd(0x46, 0, 0, 0, d) == 0 && d[1] == PAIR_LIST_MAX, "64 paired (%u)", d[1]);
  pairing_until_ms = ms_ticks + 30000; jreq(200, 1);
  CHECK(slot_of(200) == -2 && list_cmd(0x46, 0, 0, 0, d) == 0 && d[1] == PAIR_LIST_MAX, "a 65th refused, the list intact");
  list_reset();
  printf("  pairing list: %d entries, slots kept, spares take slots of devices off %u s+\n", PAIR_LIST_MAX, SLOT_TAKE_MS / 1000);
}

static void test_tuning(void)
{
  /* read-only & validation */
  reset_all(1000);
  uint8_t out[7] = { 0 };
  CHECK(cmd_tuning(0, 0, 0, 0, out) == 0 && out[0] == CH_BAD_PCT && out[1] == 0 && out[2] == CH_EVERYWHERE_PCT && out[3] == 0,
        "0x30 read defaults: %u %u %u %u", out[0], out[1], out[2], out[3]);
  CHECK(cmd_tuning(1, 0, 0, 0, 0) == 2 && ch_cfg.bad == CH_BAD_PCT, "bad_pct 1 rejected");
  CHECK(cmd_tuning(26, 0, 0, 0, 0) == 2 && ch_cfg.bad == CH_BAD_PCT, "bad_pct 26 rejected");
  CHECK(cmd_tuning(0, 2, 0, 0, 0) == 2 && ch_cfg.min_on == 0, "min_on 2 rejected");
  CHECK(cmd_tuning(0, 17, 0, 0, 0) == 2 && ch_cfg.min_on == 0, "min_on 17 rejected");
  CHECK(cmd_tuning(0, 0, 9, 0, 0) == 2 && ch_cfg.everywhere == CH_EVERYWHERE_PCT, "everywhere 9 rejected");
  CHECK(cmd_tuning(0, 0, 51, 0, 0) == 2 && ch_cfg.everywhere == CH_EVERYWHERE_PCT, "everywhere 51 rejected");
  CHECK(cmd_tuning(0, 0, 0, 0x01, 0) == 2 && ch_cfg.flags == 0, "flags without write bit 0x80 rejected");
  CHECK(cmd_tuning(0, 0, 0, 0x84, 0) == 2 && ch_cfg.flags == 0, "unknown flag bit rejected");

  /* bad_pct 4 catches a moderately noisy channel (7% vs 2%); the default (8, as in 1.0.5) ignores it */
  uint8_t mod[DML_NHOP];
  for (int k = 0; k < DML_NHOP; k++) mod[k] = 2;
  mod[3] = 7;
  reset_all(1000);
  CHECK(cmd_tuning(8, 0, 0, 0, out) == 0 && out[0] == 8, "set bad_pct=8");
  fixed_round(mod);
  CHECK(mask == 0xFFFF, "bad_pct=8 ignores 7%% vs 2%%: mask %04x", mask);
  CHECK(cmd_tuning(0xFF, 0, 0, 0, out) == 0 && out[0] == CH_BAD_PCT, "back to the default");
  CHECK(cmd_tuning(4, 0, 0, 0, out) == 0 && out[0] == 4, "set bad_pct=4");
  fixed_round(mod);
  CHECK(mask == (0xFFFF & ~(1u << 3)), "bad_pct=4 drops the 7%% channel: mask %04x", mask);
  CHECK(cmd_tuning(0xFF, 0, 0, 0, out) == 0 && out[0] == CH_BAD_PCT, "back to the default");

  /* over half the band hit by Wi-Fi (10 of 16 at 10%, 6 clean at 1%): median drops nothing,
     lower-quartile + min_on=5 narrows cleanly to the 6 clean channels (and raising min_on brings channels back) */
  uint8_t wide[DML_NHOP], occl[DML_NHOP];
  for (int k = 0; k < DML_NHOP; k++) { wide[k] = k < 10 ? 10 : 1; occl[k] = 25; }
  reset_all(1000);
  fixed_round(wide);
  CHECK(mask == 0xFC00, "10/16 dirty: judged against the clean quarter, all 10 dirty ones dropped (clearly bad): mask %04x", mask);
  CHECK(cmd_tuning(5, 5, 20, 0x80 | CH_F_QUARTILE, out) == 0 && out[1] == 5 && out[3] == CH_F_QUARTILE, "set quartile+min5");
  fixed_round(wide);
  CHECK(mask == 0xFC00, "quartile+min5 drops all 10 dirty channels, keeps 6 clean: mask %04x", mask);
  /* raising min_on to 10 restores 4 channels on the next round */
  CHECK(cmd_tuning(0, 10, 0, 0, 0) == 0, "raise min_on=10");
  fixed_round(wide);
  CHECK(popc(mask) >= 10, "raising min_on=10 restores at least 10 channels: %d (%04x)", popc(mask), mask);

  /* full-band occlusion (all 16 at 25%) still hits everywhere cutoff even with quartile flag */
  reset_all(1000);
  CHECK(cmd_tuning(4, 5, 20, 0x80 | CH_F_QUARTILE, 0) == 0, "quartile+everywhere=20");
  fixed_round(occl);
  CHECK(mask == 0xFFFF, "all-band 25%% loss hits everywhere cutoff: mask %04x", mask);

  /* lock flag disables adaptive dropping and immediately restores all channels in home */
  reset_all(1000);
  cmd_home(0xFFF0, 0, 0); hop_cycle_start(); hop_cycle_start();
  fixed_round(wide);   /* bits 4..9 are 10%, bits 10..15 are 1% -> default home drops dirty channels */
  CHECK(popc(mask) < 12, "before lock, bad channels dropped: mask %04x", mask);
  CHECK(cmd_tuning(0, 0, 0, 0x80 | CH_F_LOCK, 0) == 0, "enable lock");
  hop_cycle_start(); hop_cycle_start();
  CHECK(mask == 0xFFF0, "lock restores entire home at once: mask %04x", mask);
  fixed_round(wide);
  CHECK(mask == 0xFFF0, "lock keeps entire home on despite loss: mask %04x", mask);

  /* reset all back to defaults */
  CHECK(cmd_tuning(0xFF, 0xFF, 0xFF, 0xFF, out) == 0 && out[0] == CH_BAD_PCT && out[1] == 0 &&
        out[2] == CH_EVERYWHERE_PCT && out[3] == 0, "0xFF resets all tuning fields");
}

static int cmd_repeater_mode(uint8_t v, uint8_t *enabled)
{
  uint8_t in[64] = { 0x31, 1, v }, d[61] = { 0 }, st = 0;
  CHECK(link_cmd(in, d, &st) == 1, "0x31 not handled");
  if (enabled) *enabled = d[0];
  return st;
}
static void test_repeater_mode(void)
{
  memset(&pairs.r, 0, sizeof pairs.r); pairs.r.rmagic = ROLE_MAGIC;
  pairing_until_ms = 0; own_dev_ms = 0; auto_listen_ms = 0; auto_rep = 0; pairs_dirty = 0;
  uint8_t en = 9;
  CHECK(cmd_repeater_mode(0xFF, &en) == 0 && en == 1, "repeater mode on by default: %u", en);
  CHECK(cmd_repeater_mode(2, 0) == 2, "0x31 value 2 refused");
  /* with nothing connected for a while: it may listen (become a repeater on its own) */
  ms_ticks = 100000;
  CHECK(auto_may_listen(0), "idle dongle may become a repeater");
  /* nothing paired: right after start-up too */
  const uint16_t used = pairs.used; pairs.used = 0; own_dev_ms = 0; ms_ticks = 1000; auto_listen_ms = 0;
  CHECK(auto_may_listen(0), "nothing paired: listens at once after start-up");
  pairs.used = 1; auto_listen_ms = 0;
  CHECK(!auto_may_listen(0), "paired: waits AUTO_IDLE_MS after start-up");
  ms_ticks = 100000;
  /* the hysteresis: a device of its own seen, then gone: not for AUTO_IDLE_MS */
  auto_may_listen(1);
  ms_ticks += 2000;
  CHECK(!auto_may_listen(0), "a device 2 s ago: stays a dongle");
  ms_ticks += AUTO_IDLE_MS - 2000 - 1;
  CHECK(!auto_may_listen(0), "just under AUTO_IDLE_MS: stays a dongle");
  ms_ticks += 2;
  CHECK(auto_may_listen(0), "past AUTO_IDLE_MS: may listen again");
  /* off: never, and an automatic repeater turns back into a dongle; kept for the flash */
  auto_rep = 1;
  CHECK(cmd_repeater_mode(0, &en) == 0 && en == 0, "disable");
  CHECK(!auto_rep && (pairs.r.flags & ROLE_F_NO_AUTO) && pairs_dirty, "disabled: auto repeater off, saved");
  ms_ticks += 100000;
  CHECK(!auto_may_listen(0), "disabled: never listens");
  pairs.used = used;
  /* a repeater set by hand: off clears it too */
  CHECK(cmd_repeater_mode(1, &en) == 0 && en == 1 && !(pairs.r.flags & ROLE_F_NO_AUTO), "enable");
  pairs.r.role = 1;
  CHECK(cmd_repeater_mode(0, 0) == 0 && pairs.r.role == 0, "disable clears a hand-set repeater role");
  /* 0x3F reports it at d[12] */
  uint8_t in[64] = { 0x3F, 1, 0xFF }, d[61] = { 0 }, st = 0;
  link_cmd(in, d, &st);
  CHECK(st == 0 && d[12] == 0, "0x3F d[12] says disabled: %u", d[12]);
  cmd_repeater_mode(1, 0);
  memset(d, 0, sizeof d); link_cmd(in, d, &st);
  CHECK(d[12] == 1, "0x3F d[12] says enabled: %u", d[12]);
}

static void repeater_join(uint32_t base, uint8_t len, uint8_t loss, uint32_t named)
{
  uint8_t *b = sr_buf[sr_cur], *p = b + 1;
  memset(b, 0, 1 + DML_JOIN_LEN_X);
  b[0] = len; p[0] = DML_JOIN;
  memcpy(p + 1, &base, 4);
  p[21] = loss; p[22] = 0x40;
  if (named) { p[23] = 0x80; memcpy(p + 24, &named, 4); }
  stub_radio.CRCSTATUS = 1;
  stub_radio.RSSISAMPLE = 45;
  stub_radio.EVENTS_END = 1;
  RADIO_IRQHandler();
}

static void test_repeater_target(void)
{
  const uint32_t pinned = 0x11131517, other = 0x21232527;
  net_base = 0x31333537;
  ms_ticks = 100000;
  run_radio_clock = 1;
  pairs.r.role = 1; pairs.r.sat_id = 1; pairs.r.main_base = pinned;
  sv_begin();
  CHECK(!sv_auto && sv_search && sv_mbase == pinned && sv_id == 1, "saved repeater starts by looking for its main and id");
  repeater_join(other, DML_JOIN_LEN_X, 75, net_base);
  CHECK(sv_search && sv_mbase == pinned, "pinned repeater ignores a busier main even if named");
  repeater_join(pinned, DML_JOIN_LEN, 0, 0);
  CHECK(!sv_search && sv_mbase == pinned, "pinned repeater accepts the older 21-byte JOIN from its main");

  stub_radio.EVENTS_DISABLED = 1;
  RADIO_IRQHandler();
  ms_ticks += 1001;
  sat_poll();
  CHECK(sv_search && sv_mbase == pinned, "after signal loss the repeater searches for the same main");

  /* The existing return-to-normal / mode-off paths can leave main_base in a role-0 saved page. */
  CHECK(cmd_repeater_mode(0, NULL) == 0 && pairs.r.role == 0, "turning repeater mode off clears the manual role");
  CHECK(cmd_repeater_mode(1, NULL) == 0, "turn automatic mode back on");
  pairs.r.main_base = pinned;  /* simulate an existing role-0 page containing the old pin */
  memset(sv_mains, 0, sizeof sv_mains);
  ms_ticks += AUTO_ALONE_MS + 1;
  CHECK(auto_may_listen(0), "back to normal may start automatic repeater mode");
  auto_rep = 1;
  sv_begin();
  CHECK(sv_auto && sv_search && !sv_mbase, "automatic start ignores a stale pin in a role-0 page");
  repeater_join(pinned, DML_JOIN_LEN_X, 5, 0);
  repeater_join(other, DML_JOIN_LEN_X, 75, 0);
  ms_ticks += 1001;
  sat_poll();
  CHECK(sv_want == other, "automatic repeater chooses the other main when it needs more help");
  repeater_join(other, DML_JOIN_LEN_X, 75, net_base);
  CHECK(!sv_search && sv_mbase == other && sv_id == 0, "automatic repeater takes the id assigned by its new main");

  auto_rep = 0; pairs.r.role = 1; pairs.r.main_base = 0;
  sv_begin();
  CHECK(sv_auto && sv_search && !sv_mbase, "dedicated repeater with base zero may still choose a main automatically");
  memset(&pairs.r, 0, sizeof pairs.r); pairs_dirty = 0;
  run_radio_clock = 0;
}

static void test_sync_cycle(void)
{
  uint8_t beacon[DML_JOIN_LEN_S] = { DML_JOIN };
  ms_ticks = 1000; link_on = 1; net_base = 1;
  sy_peer[0].base = 2; sy_peer[0].ms = ms_ticks;
  sy_need_slot = 799; sy_need_r8 = 0;
  sy_decide(5, 0);
  CHECK(sy_mode == SY_LEAD && sy_rank == 0 && sy_period() == 4700, "first leader cycle uses current needs");

  sy_cnt = SYNC_EVERY - 1;
  sy_decide(5, 0);
  sy_cnt = 0;                                               /* the count-0 JOIN, without running the radio */
  memcpy(beacon + 1, &net_base, 4);
  beacon[30] = DML_SYNC_F_LEAD;
  beacon[31] = sy_next_slot8; beacon[32] = sy_next_n; beacon[35] = sy_next_r8;
  sy_need_slot = 847; sy_need_r8 = 16;
  for (unsigned i = 0; i < SYNC_EVERY; i++) {
    sy_decide(6, 1);
    CHECK(sy_slot8 == beacon[31] && sy_n == beacon[32] && sy_r8 == beacon[35],
          "cycle %u after JOIN: got %u/%u/%u, announced %u/%u/%u", i + 1,
          sy_slot8, sy_n, sy_r8, beacon[31], beacon[32], beacon[35]);
    sy_cnt = (uint8_t)((sy_cnt + 1u) % SYNC_EVERY);
  }
  CHECK(sy_next_slot8 == 106 && sy_next_n == 6 && sy_next_r8 == 16, "the next JOIN advertises the new needs");
  sy_decide(6, 1);
  CHECK(sy_slot8 == 106 && sy_n == 6 && sy_r8 == 16 && sy_period() == 5916, "take the next JOIN's tuple");

  net_base = 3;
  sy_heard(beacon, sizeof beacon, 10000);
  sy_decide(8, 1);
  CHECK(sy_mode == SY_FOLLOW && sy_rank == 2 && sy_slot8 == 100 && sy_n == 5 && !sy_r8 && sy_period() == 4700,
        "rank-2 follower takes the beacon's tuple regardless of its own needs");
}

static uint32_t sync_missed_period(uint8_t slot8, uint8_t slots, uint8_t from, uint8_t to, unsigned *scans)
{
  const uint32_t last_tail = 1000000;
  const uint32_t root = 1;
  uint8_t beacon[DML_JOIN_LEN_S] = { DML_JOIN };
  memcpy(beacon + 1, &root, sizeof root);
  beacon[30] = DML_SYNC_F_LEAD;
  beacon[31] = slot8;
  beacon[32] = slots;
  beacon[35] = from;
  memset(sy_peer, 0, sizeof sy_peer);
  net_base = 2; sy_mode = SY_ALONE; sy_disc_ms = 0; sy_lost = 0;
  ms_ticks = last_tail / 1000u;
  sy_heard(beacon, sizeof beacon, last_tail + TX_ADDR_US);
  const uint32_t old_period = sy_period();

  /* Skip the announcing JOIN one old interval later, then send on the new grid. */
  beacon[35] = to;
  const uint32_t new_period = (uint32_t)slots * slot8 * 8u + to * 8u + 700u;
  uint32_t next_tail = last_tail + SYNC_EVERY * (old_period + new_period);
  const uint32_t frame_us = TX_ADDR_US + 4u * (3u + sizeof beacon);
  uint32_t acquired_us = 0;
  *scans = 0;
  for (unsigned cycle_no = 1; ; cycle_no++) {
    const uint32_t now = last_tail + 700u + (cycle_no - 1u) * old_period;
    const uint32_t tail = now + old_period - 700u;
    ms_ticks = now / 1000u;
    uint32_t start = 0, end = 0;
    if (sy_discover_due(slots)) {
      sy_disc_ms = ms_ticks;
      (*scans)++;
      start = now;
      end = now + sy_discover_us();
    } else if (cycle_no % SYNC_EVERY == 0) {
      start = tail - 200u; end = tail + 600u;
    }
    if (end) {
      while (next_tail < start) next_tail += SYNC_EVERY * new_period;
      if (next_tail + frame_us < end) {
        acquired_us = next_tail - last_tail;
        ms_ticks = next_tail / 1000u;
        sy_heard(beacon, sizeof beacon, next_tail + TX_ADDR_US);
      }
    }
    sy_decide(slots, 1);
    if (acquired_us || sy_mode != SY_FOLLOW) break;
  }
  return !sy_lost && sy_mode == SY_FOLLOW && sy_period() == new_period ? acquired_us : 0;
}

static void test_sync_missed_period(void)
{
  unsigned scans;
  const uint32_t legacy = sync_missed_period(250, 5, 100, 150, &scans);
  CHECK(legacy && legacy <= 600000u && scans == 1,
        "single missed period change: recovered at %u us with %u scan(s)", legacy, scans);
  printf("  missed period change: reacquired after %u us with %u scan(s)\n", legacy, scans);
  sy_r8 = 100;
  CHECK(sy_period() == 11500u, "last heard period is 11500 us");
  CHECK(sy_discover_us() == 96200u, "recovery covers the stale interval plus period growth and RX guard");

  for (unsigned falling = 0; falling < 2; falling++) {
    const uint8_t from = falling ? 144 : 0, to = falling ? 0 : 144;
    unsigned grids = 0, recovered = 0, max_scans = 0;
    uint32_t worst = 0;
    for (uint8_t slots = 1; slots <= DML_SLOTS; slots++) {
      for (unsigned slot8 = 32; slot8 <= 255; slot8++) {
        if (slots * slot8 * 8u + 1152u + 700u > PERIOD_MAX_US) break;
        const uint32_t delay = sync_missed_period((uint8_t)slot8, slots, from, to, &scans);
        CHECK(delay && delay < SYNC_LOST_MS * 1000u,
              "dropped reserve JOIN %u -> %u us on %u x %u us grid: %u us, %u scan(s)",
              from * 8u, to * 8u, slots, slot8 * 8u, delay, scans);
        grids++;
        if (delay) recovered++;
        if (delay > worst) worst = delay;
        if (scans > max_scans) max_scans = scans;
      }
    }
    printf("  dropped reserve JOIN %u -> %u us: %u/%u grids reacquired, worst %u us, up to %u scan(s)\n",
           from * 8u, to * 8u, recovered, grids, worst, max_scans);
  }

  /* A fresh beacon suppresses a scan, and in a continuing drought an attempt is rate-limited. */
  sy_mode = SY_FOLLOW;
  sy_root_ms = 5000; sy_disc_ms = 5000;
  ms_ticks = 5092;
  CHECK(!sy_discover_due(5), "isolated missed beacon stays on the ordinary grid");
  ms_ticks = 5500;
  CHECK(sy_discover_due(5), "500 ms without a beacon starts a recovery scan");
  sy_disc_ms = ms_ticks;
  ms_ticks = 5999;
  CHECK(!sy_discover_due(5), "a recovery scan waits 500 ms before retry");
  ms_ticks = 6000;
  CHECK(sy_discover_due(5) && !sy_discover_due(0), "retry only with active devices");
  sy_r8 = 255;
  CHECK(sy_discover_us() == 103000u, "recovery is capped at the largest legal beacon interval plus RX guard");
  sy_mode = SY_ALONE;
  CHECK(sy_discover_us() == 22000u, "ordinary discovery still listens for 22 ms");
  sy_mode = SY_FOLLOW;
  sy_off = 1;
  CHECK(!sy_discover_due(5), "sync off suppresses recovery");
  sy_off = 0;
  ms_ticks = 7001;
  CHECK(!sy_discover_due(5), "expired follower proceeds to normal loss handling");
  sy_mode = SY_LEAD;
  CHECK(!sy_discover_due(5), "leader does not scan");
}

static void rank_hear(uint32_t base, uint8_t flags)
{
  uint8_t beacon[DML_JOIN_LEN_S] = { DML_JOIN };
  memcpy(beacon + 1, &base, sizeof base);
  beacon[30] = flags;
  if (flags & DML_SYNC_F_LEAD) { beacon[31] = 103; beacon[32] = 3; }
  sy_heard(beacon, sizeof beacon, 10000);
}

/* Eight in step: every count is one dongle's turn, each follower listens in the turns of those below it, and a
   ninth runs on its own. Dongles from before 0x0040 (flags 0x01 / 0x02) are neither followed nor counted as in step. */
static void test_sync_eight(void)
{
  const uint32_t root = 0x01000000u;
  unsigned taken = 0;
  for (int me = 1; me <= 8; me++) {
    memset(sy_peer, 0, sizeof sy_peer);
    ms_ticks = 1000; link_on = 1; sy_off = 0; sy_mode = SY_ALONE; sy_root_misses = 0;
    net_base = root + (uint32_t)me;
    rank_hear(root, DML_SYNC_F_LEAD);
    for (int k = 1; k < me; k++) {                          /* the followers below it */
      sy_sibling_rx = 1; rank_hear(root + (uint32_t)k, DML_SYNC_F_FOLLOW); sy_sibling_rx = 0;
    }
    sy_decide(3, 0);
    if (me == 8) { CHECK(sy_mode == SY_ALONE, "a ninth dongle runs on its own"); continue; }
    CHECK(sy_mode == SY_FOLLOW && sy_rank == me, "follower %d of 7 takes rank %d (got %d)", me, me, sy_rank);
    unsigned own = 0, heard = 0;
    for (sy_cnt = 0; sy_cnt < SYNC_EVERY; sy_cnt++) {
      sy_probe_left = 2;                                    /* (no probe this turn) */
      int tx, rx;
      sy_schedule(&tx, &rx);
      if (tx) own |= 1u << sy_cnt;
      if (rx == SY_RX_SIBLING) heard |= 1u << sy_cnt;
      if (sy_cnt == 0) CHECK(!tx && rx == SY_RX_SYNC, "rank %d listens for the leader on count 0", me);
    }
    CHECK(own == (1u << sy_turn((unsigned)me)) && !(taken & own), "rank %d beacons on a count of its own", me);
    unsigned below = 0;
    for (int k = 1; k < me; k++) below |= 1u << sy_turn((unsigned)k);
    CHECK(heard == below, "rank %d listens in every lower follower's turn and nowhere else", me);
    if (me <= 3) CHECK(!(own & 0xAAu) && !(heard & 0xAAu), "up to 4 in step the odd counts stay quiet");
    taken |= own;
  }
  CHECK(taken == 0xFEu, "seven followers fill counts 1-7");

  /* the leader of eight listens in all seven turns */
  memset(sy_peer, 0, sizeof sy_peer);
  net_base = root; sy_mode = SY_ALONE;
  for (int k = 1; k <= 7; k++) rank_hear(root + (uint32_t)k, DML_SYNC_F_FOLLOW);
  sy_decide(3, 0);
  CHECK(sy_mode == SY_LEAD, "the lowest base leads seven");
  unsigned lead_rx = 0;
  for (sy_cnt = 0; sy_cnt < SYNC_EVERY; sy_cnt++) {
    int tx, rx; sy_schedule(&tx, &rx);
    if (rx == SY_RX_SYNC) lead_rx |= 1u << sy_cnt;
    if (sy_cnt == 0) CHECK(tx, "the leader beacons on count 0");
  }
  CHECK(lead_rx == 0xFEu, "the leader listens on counts 1-7");

  /* an older dongle's flags: never followed */
  memset(sy_peer, 0, sizeof sy_peer);
  net_base = root + 5u; sy_mode = SY_ALONE;
  uint8_t old_lead[DML_JOIN_LEN_S] = { DML_JOIN };
  memcpy(old_lead + 1, &root, sizeof root);
  old_lead[30] = 0x02; old_lead[31] = 103; old_lead[32] = 3;
  sy_heard(old_lead, sizeof old_lead, 10000);
  sy_decide(3, 0);
  CHECK(sy_mode == SY_ALONE, "a dongle from before 0x0040 isn't followed");
  CHECK((DML_SYNC_F_LEAD | DML_SYNC_F_FOLLOW) & 0x03u ? 0 : 1, "the flags don't overlap the old ones");
}

/* A NekoVR radio starts with repeater mode off, once: turned back on, it stays on through restarts. Other boards
   keep it on. */
static void test_neko_repeater_default(void)
{
  const role_store_t saved = pairs.r;
  const int dirty = pairs_dirty;
  uint8_t d[61], st;
  memset(&pairs.r, 0, sizeof pairs.r);
  role_defaults(0);
  CHECK(!(pairs.r.flags & ROLE_F_NO_AUTO), "other boards keep repeater mode on");
  pairs.r.role = 1;                                          /* a repeater it became before this build */
  role_defaults(1);
  CHECK((pairs.r.flags & ROLE_F_NO_AUTO) && !pairs.r.role && pairs_dirty, "a NekoVR radio starts with repeater mode off");
  CHECK(!auto_may_listen(0), "a NekoVR radio with nothing on doesn't look for a main to repeat");
  uint8_t on[64] = { 0x31, 0, 1 };
  memset(d, 0, sizeof d); st = 0;
  CHECK(link_cmd(on, d, &st) == 1 && !st && d[0] == 1, "repeater mode can be turned back on");
  role_defaults(1);                                          /* restarted */
  CHECK(!(pairs.r.flags & ROLE_F_NO_AUTO) && (pairs.r.flags & ROLE_F_DEFAULTED), "turned back on, it stays on");
  pairs.r = saved;
  pairs_dirty = dirty;
}

/* The lower-base follower also arrives at rank 1, with a fresh probe schedule. */
static void rank_contest(uint32_t lower)
{
  uint8_t lower_left = 0, lower_shift = 0;
  const uint32_t higher = net_base;
  for (unsigned turn = 0; turn < 140 && sy_rank == 1; turn++) {
    sy_cnt = 2;
    const uint8_t higher_left = sy_probe_left, higher_shift = sy_probe_shift;
    net_base = lower; sy_probe_left = lower_left; sy_probe_shift = lower_shift;
    int lower_tx, lower_rx;
    sy_schedule(&lower_tx, &lower_rx);
    lower_left = sy_probe_left; lower_shift = sy_probe_shift;
    net_base = higher; sy_probe_left = higher_left; sy_probe_shift = higher_shift;
    int tx, rx;
    sy_schedule(&tx, &rx);
    if (rx == SY_RX_SIBLING && lower_tx) {
      sy_sibling_rx = 1;
      rank_hear(lower, DML_SYNC_F_FOLLOW);
      sy_sibling_rx = 0;
    }
    ms_ticks += 32;
    rank_hear(sy_root, DML_SYNC_F_LEAD);
    sy_decide(3, 0);
  }
  CHECK(sy_rank == 2, "the higher base yields even when the initial probe phases match");
}

static void test_sync_follower_rank(void)
{
  const uint32_t root = 0x01010101u, lower = 0x01010105u, higher = 0x41010105u;
  memset(sy_peer, 0, sizeof sy_peer);
  ms_ticks = 1000; link_on = 1; sy_off = 0; sy_mode = SY_ALONE; net_base = higher;
  sy_probe_left = sy_probe_shift = sy_sibling_rx = 0;
  const uint32_t losses = sy_lost;
  rank_hear(root, DML_SYNC_F_LEAD);
  int tx, rx;
  for (unsigned turn = 0, last_tx = 0; turn < 64; turn++) {
    /* With two mains the follower still takes timing only from cycle 0 and
       advertises often enough to keep its entry at the leader. */
    for (sy_cnt = 0; sy_cnt < SYNC_EVERY; sy_cnt++) {
      sy_decide(3, 0);
      sy_schedule(&tx, &rx);
      if (sy_cnt == 0) {
        CHECK(!tx && rx == SY_RX_SYNC, "two mains: receive every leader beacon");
        rank_hear(root, DML_SYNC_F_LEAD);
      } else if (sy_cnt == 2) {
        CHECK(tx ? rx == SY_RX_NONE : rx == SY_RX_SIBLING, "two mains: only probe in own slot");
        CHECK(turn - last_tx <= 2, "two mains: no consecutive skipped JOINs");
        if (tx) last_tx = turn;
      } else CHECK(!tx && rx == SY_RX_NONE, "two mains: no other beacon or receive window");
    }
    ms_ticks += 32;
  }
  CHECK(sy_rank == 1 && sy_lost == losses, "two mains: keep rank and timing");
  sy_sibling_rx = 1;
  rank_hear(lower, 0);
  rank_hear(1, DML_SYNC_F_LEAD);
  sy_sibling_rx = 0;
  sy_decide(3, 0);
  CHECK(sy_rank == 1 && sy_root == root, "sibling windows ignore unrelated JOINs");
  sy_probe_left = sy_probe_shift = 0;
  rank_contest(lower);

  sy_cnt = 2; sy_schedule(&tx, &rx);
  CHECK(!tx && rx == SY_RX_SIBLING, "rank 2 listens in the lower follower's turn");
  for (unsigned turn = 0; turn < 250; turn++) {
    ms_ticks += 32;
    rank_hear(root, DML_SYNC_F_LEAD);
    sy_sibling_rx = 1;
    rank_hear(lower, DML_SYNC_F_FOLLOW);
    sy_sibling_rx = 0;
    sy_decide(3, 0);
  }
  CHECK(sy_rank == 2, "the lower slot's JOINs refresh rank through a cache lifetime");

  const uint32_t last_lower = ms_ticks;
  while (ms_ticks - last_lower < 10000u) {
    ms_ticks += 40;
    rank_hear(root, DML_SYNC_F_LEAD);
    sy_decide(3, 0);
  }
  CHECK(sy_rank == 1 && sy_mode == SY_FOLLOW, "ten seconds without a sibling frees its rank");
  rank_contest(lower);
  CHECK(sy_mode == SY_FOLLOW && sy_lost == losses, "returning sibling does not cost leader timing");
}

/* Run the main scheduler against a clocked radio. The last tracker loses every even reply. The test
   supplies POLLs/RESPs heard by the repeater and lets the real sv_need() build its replies. */
static uint8_t air_repeaters, air_slots, air_reply[1 + DML_MAXLEN];
static uint8_t air_cap[DML_SAT_MAX], air_dense, air_delivered;
static uint32_t air_launch, air_join, air_outside, air_reply_addr, air_reply_end;
static uint32_t air_needs[DML_SAT_MAX], air_need_end;
static uint8_t air_sibling[1 + DML_JOIN_LEN_S];
static uint32_t air_sibling_tx, air_sibling_rx;
static void air_need(const uint8_t *p, int len, uint32_t start, uint32_t end)
{
  air_needs[p[1]]++;
  air_need_end = end;
  air_cap[p[1]] = p[12];
  if (sy_in && (int32_t)(end - (t_c + sat_len - SAT_JOIN_US)) > 0) air_outside++;
  if (!(air_repeaters & (1u << p[1]))) return;

  const NRF_RADIO_Type radio = stub_radio;
  const NRF_TIMER_Type timer = stub_timer3;
  const NRF_PPI_Type ppi = stub_ppi;
  radio_step = NULL;
  const uint16_t want = (uint16_t)(p[10] | p[11] << 8);
  int k = DML_NEED_HDR;
  for (int i = 0; i < DML_SLOTS; i++) {
    kept_t *e = &kept[i][0];
    e->valid = 0;
    const int wanted = (want >> i) & 1;
    const uint8_t seq = wanted ? p[k++] : 0;
    if (!air_dense && (!wanted || i != air_slots - 1 || (cycle & 1u))) continue;
    const uint8_t reply[1 + DML_RESP_HDR + 8] = {
      (uint8_t)(DML_RESP_HDR + (air_dense ? 8 : 0)), DML_RESP, (uint8_t)i, seq, 0, 0, 0
    };
    memcpy(e->b, reply, sizeof reply);
    e->valid = 1; e->cyc = cycle; e->ms = ms_ticks; e->rssi = 45;
  }
  sv_id = p[1]; sv_cyc = cycle;
  if (sv_need(p, len, 45, start + TX_ADDR_US)) {
    memcpy(air_reply, sr_tx, sr_tx[0] + 1u);
    air_reply_addr = end + DML_SREP_TURN_US + TX_ADDR_US;
    air_reply_end = end + DML_SREP_TURN_US + HX_RAMP_US + 4u * (9u + air_reply[0]);
    if (sy_in && (int32_t)(air_reply_end - (t_c + sat_len - SAT_JOIN_US)) > 0) air_outside++;
  }
  stub_radio = radio;
  stub_timer3 = timer;
  stub_ppi = ppi;
}

static int (*air_tracker_poll)(uint32_t, uint8_t, const uint8_t *);
static void (*observe_air_join)(uint32_t, const uint8_t *);
static unsigned air_join_compares;

static void repeater_air(void)
{
  const uint32_t now = stub_timer3.CC[0];
  if (stub_radio.TASKS_DISABLE) {
    stub_radio.TASKS_DISABLE = 0;
    stub_radio.EVENTS_DISABLED = 1;
  }
  /* Model the JOIN's TIMER3 -> PPI -> TXEN path, at the same tick as the compare. */
  if (stub_ppi.CHENCLR & (1u << PPI_LAUNCH)) {
    stub_ppi.CHENCLR &= ~(1u << PPI_LAUNCH);
    stub_ppi.CHENSET &= ~(1u << PPI_LAUNCH);
  }
  if (stub_radio.PACKETPTR == (uint32_t)(uintptr_t)pkt_tx &&
      (stub_ppi.CHENSET & (1u << PPI_LAUNCH)) && now == stub_timer3.CC[CC_LAUNCH]) {
    stub_ppi.CHENSET &= ~(1u << PPI_LAUNCH);
    stub_timer3.EVENTS_COMPARE[CC_LAUNCH] = 1;
    stub_radio.TASKS_TXEN = 1;
    air_join_compares++;
  }
  if (stub_radio.TASKS_TXEN) {
    stub_radio.TASKS_TXEN = 0;
    if (stub_radio.PACKETPTR == (uint32_t)(uintptr_t)pkt_tx) {
      air_join = now;
      if (observe_air_join) observe_air_join(now, pkt_tx);
    } else stub_timer3.CC[CC_LAUNCH] = now;
  }
  if (air_join) {
    if (now == air_join + TX_ADDR_US) {
      stub_timer3.CC[CC_ADDR] = now;
      stub_radio.EVENTS_ADDRESS = 1;
    }
    if (now == air_join + HX_RAMP_US + 4u * (9u + pkt_tx[0])) {
      stub_radio.EVENTS_DISABLED = 1;
      air_join = 0;
    }
  }
  if (air_sibling_tx && stub_radio.PACKETPTR == (uint32_t)(uintptr_t)pkt_rx &&
      stub_radio.FREQUENCY == DML_JOIN_CHANNEL && stub_radio.SHORTS == RADIO_SHORTS_READY_START_Msk) {
    if (stub_radio.TASKS_RXEN) {
      stub_radio.TASKS_RXEN = 0;
      air_sibling_rx = now;
    }
    const uint32_t addr = air_sibling_tx + TX_ADDR_US;
    if (air_sibling_rx && air_sibling_rx <= air_sibling_tx && now == addr + 4u * (3u + air_sibling[0])) {
      memcpy(pkt_rx, air_sibling, sizeof air_sibling);
      stub_timer3.CC[CC_ADDR] = addr;
      stub_radio.CRCSTATUS = stub_radio.EVENTS_END = 1;
      air_sibling_tx = 0;
    }
  }
  if (stub_radio.PACKETPTR != (uint32_t)(uintptr_t)hx_buf || stub_radio.EVENTS_CRCOK ||
      stub_radio.SHORTS != (RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk |
                            RADIO_SHORTS_ADDRESS_RSSISTART_Msk)) return;
  const uint8_t *p = hx_buf + 1;
  if (p[0] != DML_POLL && p[0] != DML_NEED) return;
  const uint32_t start = stub_timer3.CC[CC_LAUNCH];
  const uint32_t end = start + HX_RAMP_US + 4u * (9u + hx_buf[0]);
  if ((air_launch == start && air_delivered) || (int32_t)(now - end) < 0) return;
  stub_timer3.CC[CC_TXRDY] = start + HX_RAMP_US;
  stub_radio.EVENTS_TXREADY = 1;
  if (air_launch != start) {
    air_launch = start;
    air_delivered = 0; air_reply_end = 0;
    if (p[0] == DML_NEED) {
      void (*const step)(void) = radio_step;                /* air_need stops the clocked air while it runs */
      air_need(p, hx_buf[0], start, end);
      radio_step = step;
    }
    else if (air_tracker_poll ? air_tracker_poll(start, stub_radio.FREQUENCY, p) :
             p[1] != air_slots - 1 || (p[3] & 1u)) {
      const uint8_t seq = (uint8_t)(((p[2] + 1u) & DML_F_SEQ_MASK) | (p[2] & DML_F_DSEQ));
      const uint8_t reply[] = { DML_RESP_HDR, DML_RESP, p[1], seq, 0, 0, 0 };
      memcpy(air_reply, reply, sizeof reply);
      air_reply_addr = end + 175u;
      air_reply_end = air_reply_addr + 4u * (3u + DML_RESP_HDR);
    }
  }
  if (!air_reply_end || (int32_t)(now - air_reply_addr) < 0) return;
  stub_radio.EVENTS_RXREADY = 1;
  stub_radio.EVENTS_ADDRESS = 1;
  stub_timer3.CC[CC_ADDR] = air_reply_addr;
  if ((int32_t)(now - air_reply_end) < 0) return;
  memcpy(hx_buf, air_reply, air_reply[0] + 1u);
  air_delivered = 1; stub_radio.EVENTS_CRCOK = 1;
}

static void repeater_main(uint8_t pinned, uint8_t present, int slots)
{
  const uint32_t start = 100000;
  reset_all(start);
  memset(sy_peer, 0, sizeof sy_peer);
  memset(sats, 0, sizeof sats); memset(rly, 0, sizeof rly); memset(loss16, 0, sizeof loss16);
  memset(sl, 0, sizeof sl); memset(&pairs, 0, sizeof pairs); memset(&sizing, 0, sizeof sizing);
  memset(ru_fast, 0, sizeof ru_fast); memset(ru_slow, 0, sizeof ru_slow);
  memset(ru_polls, 0, sizeof ru_polls); memset(ru_lost, 0, sizeof ru_lost); memset(ru_taken, 0, sizeof ru_taken);
  memset(ex_hist, 0, sizeof ex_hist); memset(kept, 0, sizeof kept);
  memset(&stub_radio, 0, sizeof stub_radio); memset(&stub_timer3, 0, sizeof stub_timer3);
  ru_ms = sizing_ms = last_join_ms = start;
  ru_on = ru_win_s = ru_backoff_s = ru_win_lost = ru_win_taken = 0;
  sy_off = sy_cnt = sy_n = sy_slot8 = sy_r8 = sy_next_r8 = sy_anchor_new = sy_sibling_rx = 0;
  sy_probe_left = sy_probe_shift = sy_root_misses = 0;
  sy_mode = SY_ALONE; net_base = 1; link_on = 1;
  sat_r = sat_next_ok = sat_auto = rc_state = rr_len = join_cyc = 0;
  sv_started = 1; sv_search = sv_coast_run = sv_auto = rq_new = rq_any = rq_out_len = 0;
  ex_budget = ex_cycles = ex_hn = 0; tmode_req = 3; test_drop_pct = test_skip = ghost = 0;
  pairs.r.sat_mask = sat_on = pinned; pairs.r.flags = ROLE_F_NO_AUTO; pairs_dirty = role_run = 0;
  for (int i = 0; i < slots; i++) {
    pairs.used |= 1u << i;
    pairs.radio[i] = 0x6A000026u;
    sl[i].active = 1; sl[i].last_resp_ms = start; sl[i].last_seq = 7;
  }
  t_c = stub_timer3.CC[0] = start * 1000u; cycle_len = 0;
  air_slots = (uint8_t)slots; air_repeaters = present;
  memset(air_needs, 0, sizeof air_needs);
  air_need_end = air_sibling_tx = air_sibling_rx = 0;
  memset(air_cap, 0, sizeof air_cap);
  air_dense = air_delivered = 0; air_join = air_launch = air_outside = 0;
  run_radio_clock = 1; radio_step = repeater_air;
}

static uint32_t follower_beacon, follower_beacon_interval;
static uint32_t follower_revert_at, follower_steady_interval;
static uint8_t follower_steady_slot;

static void follower_recovery_air(void)
{
  const uint32_t now = stub_timer3.CC[0];
  ms_ticks = now / 1000u;
  if (stub_radio.TASKS_DISABLE) air_sibling_rx = 0;
  if (now == follower_beacon + TX_ADDR_US + 4u * (3u + DML_JOIN_LEN_S) + 1u) {
    if (follower_beacon == follower_revert_at)
      follower_beacon_interval = follower_steady_interval;
    follower_beacon += follower_beacon_interval;
    if (follower_beacon == follower_revert_at)
      air_sibling[1 + 31] = follower_steady_slot;
    air_sibling_tx = follower_beacon;
  }
  repeater_air();
}

/* A follower misses the leader's JOIN that announces slot `to`. After shift_beacons JOINs on the changed grid
   the leader announces `from` again and keeps that phase (0: it stays on `to`). Rank 2 has a lower follower in
   its table, so its count 2 is a sibling turn. probe: its first probe turn (0: from its base). A pinned
   repeater relays before the JOIN is missed. Returns 1 when the follower found the leader again without the
   retry scan or a grid restart. */
static int follower_restart_resume(uint8_t from, uint8_t to, unsigned shift_beacons, int rank, unsigned probe,
                                   uint8_t pinned, uint32_t *longest)
{
  repeater_main(pinned, pinned, 3);
  const uint32_t root = 1, lower = 2, reserve = 864u;
  const uint32_t old_period = 3u * 8u * from + reserve + 700u;
  const uint32_t new_period = 3u * 8u * to + reserve + 700u;
  const uint32_t last_beacon = t_c - 700u;
  uint8_t *join = air_sibling + 1;
  memset(air_sibling, 0, sizeof air_sibling);
  air_sibling[0] = DML_JOIN_LEN_S;
  join[0] = DML_JOIN;
  memcpy(join + 1, &root, sizeof root);
  join[30] = DML_SYNC_F_LEAD;
  join[31] = from; join[32] = 3; join[35] = reserve / 8u;

  net_base = rank == 2 ? lower + 1u : lower;
  sy_heard(join, DML_JOIN_LEN_S, last_beacon + TX_ADDR_US);
  if (rank == 2) rank_hear(lower, DML_SYNC_F_FOLLOW);
  sy_probe_left = (uint8_t)probe;
  t_c -= old_period; cycle_len = old_period;
  follower_steady_slot = from;
  follower_steady_interval = follower_beacon_interval = SYNC_EVERY * old_period;
  follower_beacon = last_beacon + follower_steady_interval;
  follower_revert_at = 0;
  air_sibling_tx = follower_beacon;
  radio_step = follower_recovery_air;
  if (pinned) {                                             /* on the old grid until its repeater relays */
    const uint32_t warm = ms_ticks;
    while (ms_ticks - warm < 3000u && !(ru_on && sats[0].sreps >= 8u)) link_poll();
    CHECK(ru_on && sats[0].sreps >= 8u && sy_mode == SY_FOLLOW && !sy_behind,
          "the follower's repeater relays before the missed JOIN (%u SREPs)", sats[0].sreps);
  }
  /* The JOIN that announces the change is lost. The next ones come on the new grid. */
  join[31] = shift_beacons == 1 ? from : to;
  follower_beacon_interval = SYNC_EVERY * new_period;
  follower_beacon += follower_beacon_interval;
  /* The JOIN that goes back is still sent on the changed grid. Later JOINs keep that phase. */
  follower_revert_at = shift_beacons ? follower_beacon + (shift_beacons - 1) * follower_beacon_interval : 0;
  air_sibling_tx = follower_beacon;
  sy_disc_ms = ms_ticks; sy_behind = sy_lost = 0;
  const uint32_t start_ms = ms_ticks, heard_before = sy_hits0(), relayed = sats[0].sreps;
  const uint32_t period = shift_beacons ? old_period : new_period;
  uint32_t previous_poll = 0, max_gap = 0;
  while (ms_ticks - start_ms < 700u) {
    link_poll();
    uint32_t gap = air_launch - previous_poll;
    if (previous_poll && gap > max_gap) max_gap = gap;
    previous_poll = air_launch;
  }
  CHECK(sy_mode == SY_FOLLOW && sy_rank == rank && !sy_lost && sy_period() == period && sy_hits0() > heard_before,
        "changed slot %u -> %u us (revert after %u JOINs, rank %d): follower reacquires the leader and adopts its current tuple",
        from * 8u, to * 8u, shift_beacons, rank);
  if (pinned) CHECK(ru_on && sats[0].sreps > relayed, "the repeater keeps relaying while the follower recovers");
  *longest = max_gap;
  return !sy_behind && sy_disc_ms == start_ms && max_gap < 2u * period;
}

static void test_follower_restart_resume(uint8_t from, uint8_t to, unsigned shift_beacons, uint8_t pinned)
{
  uint32_t gap;
  const int found = follower_restart_resume(from, to, shift_beacons, 1, 0, pinned, &gap);
  CHECK(found, "changed slot %u -> %u us (revert after %u JOINs%s): no discovery or grid restart, longest POLL gap %u us, restarts %u",
        from * 8u, to * 8u, shift_beacons, pinned ? ", relaying" : "", gap, sy_behind);
  printf("  changed slot %u -> %u us (revert after %u JOINs%s): longest POLL gap %u us, restarts %u, sync losses %u\n",
         from * 8u, to * 8u, shift_beacons, pinned ? ", relaying" : "", gap, sy_behind, sy_lost);
}

/* Once the leader is back on the old slot its JOIN stays at one count and offset of the follower's stale grid.
   A tail listen takes it from 700 us before a tail until a JOIN no longer ends inside the listen. Every other
   offset is among the POLL slots, where only the retry scan finds it: those phases are printed, not required.
   Rank 2 listens at every tail but its own beacon's (count 4). */
static void test_follower_restart_phases(void)
{
  static const struct { uint8_t from, to; uint16_t tails; } sweep[] = {   /* bit k: found after k shifted JOINs */
    { 91, 97, 1u << 3 | 1u << 6 },                          /* 6: 584 us before count 2's tail, a sibling turn */
    { 97, 103, 1u << 3 | 1u << 7 | 1u << 8 | 1u << 9 },     /* 7 on: the 7th passes 280 us after count 2's tail */
    { 97, 91, 1u << 7 },
    { 103, 97, 1u << 4 | 1u << 7 | 1u << 8 | 1u << 9 },
  };
  for (unsigned i = 0; i < sizeof sweep / sizeof *sweep; i++) {
    char tails[32] = "", scan[32] = "";
    for (unsigned k = 2; k <= 9; k++) {
      uint32_t gap;
      const int found = follower_restart_resume(sweep[i].from, sweep[i].to, k, 2, 0, 0, &gap);
      if ((sweep[i].tails >> k) & 1)
        CHECK(found, "rank 2, slot %u -> %u us and back after %u JOINs: no discovery or grid restart, longest POLL gap %u us, restarts %u",
              sweep[i].from * 8u, sweep[i].to * 8u, k, gap, sy_behind);
      char *list = found ? tails : scan;
      sprintf(list + strlen(list), " %u", k);
    }
    printf("  rank 2, slot %u -> %u us and back after k JOINs: tail listens find k =%s; the retry scan k =%s\n",
           sweep[i].from * 8u, sweep[i].to * 8u, tails, scan);
  }

  /* Rank 1 beacons at count 2 itself. Its probe turns listen there instead, every 5 to 8 beacons, so a JOIN
     584 us before that tail is found when a probe turn falls in the last 125 ms before the retry scan. */
  unsigned own = 0;
  for (unsigned probe = 1; probe <= 8; probe++) {
    uint32_t gap;
    own += (unsigned)follower_restart_resume(91, 97, 6, 1, probe, 0, &gap);
  }
  printf("  rank 1, leader's JOIN at its own beacon turn: a probe turn finds it for %u of 8 first probe turns\n", own);
  CHECK(own >= 6, "a probe turn hears the leader at the follower's own beacon turn (%u of 8 probe phases)", own);
}

/* A sibling turn drops every JOIN but a lower follower's, until the leader's JOINs are missed. */
static void test_sibling_turn_recovery(void)
{
  repeater_main(0, 0, 3);
  const uint32_t root = 0x01010101u, lower = 0x01010105u;
  net_base = 0x41010105u;
  uint8_t lead[DML_JOIN_LEN_S] = { DML_JOIN };
  memcpy(lead + 1, &root, sizeof root);
  lead[30] = DML_SYNC_F_LEAD; lead[31] = 91; lead[32] = 3; lead[33] = 37; lead[35] = 108;
  sy_heard(lead, sizeof lead, t_c);
  rank_hear(lower, DML_SYNC_F_FOLLOW);
  sy_decide(3, 0);
  const uint32_t anchor = sy_anchor, heard = sy_hits0(), ta = t_c + 123456u;
  sy_anchor_new = 0;
  CHECK(sy_mode == SY_FOLLOW && sy_rank == 2 && anchor == t_c - TX_ADDR_US - 37u + 700u, "fixture follows at rank 2");

  sy_sibling_rx = 1;
  sy_root_misses = SYNC_RECOVER_MISSES - 1u;
  lead[31] = 97;
  sy_heard(lead, sizeof lead, ta);
  CHECK(sy_anchor == anchor && sy_hits0() == heard && sy_slot8 == 91 && sy_root_misses == SYNC_RECOVER_MISSES - 1u,
        "a sibling turn ignores the leader after one missed JOIN");
  sy_root_misses = SYNC_RECOVER_MISSES;
  rank_hear(lower, DML_SYNC_F_LEAD);                       /* a follower that claims to lead */
  rank_hear(1, DML_SYNC_F_LEAD);                           /* a lower leader: left to the count-0 window */
  rank_hear(lower, DML_SYNC_F_FOLLOW);
  CHECK(sy_anchor == anchor && sy_hits0() == heard && sy_root == root && sy_root_misses == SYNC_RECOVER_MISSES,
        "with the leader's JOINs missed a sibling turn still takes no timing from anyone else");
  sy_heard(lead, sizeof lead, ta);
  CHECK(sy_anchor == ta - TX_ADDR_US - 37u + 700u && sy_anchor_new && sy_hits0() == heard + 1u && sy_slot8 == 97 &&
        !sy_root_misses && sy_root == root,
        "with the leader's JOINs missed a sibling turn re-anchors from its JOIN (address time, its lag)");
  sy_sibling_rx = 0;

  /* The sibling listen opens 700 us before the tail only late in a run of missed JOINs. */
  static const struct { uint8_t misses; uint16_t age, lead_us; } open[] = {
    { 0, 400, 200 }, { SYNC_RECOVER_MISSES, 374, 200 }, { SYNC_RECOVER_MISSES, 375, 700 },
  };
  for (unsigned i = 0; i < sizeof open / sizeof *open; i++) {
    sy_root_misses = open[i].misses; sy_root_ms = ms_ticks - open[i].age;
    period_us = sy_period();
    const uint32_t tail = t_c + period_us - 700u;
    stub_timer3.CC[0] = tail - 1000u;
    air_sibling_rx = 0; air_sibling_tx = tail + 5000u;     /* (nothing on the air: only the listen's start) */
    sy_window(0, SY_RX_SIBLING);
    const uint32_t lead_us = tail - air_sibling_rx;
    CHECK(air_sibling_rx && lead_us <= open[i].lead_us && lead_us + 20u > open[i].lead_us,
          "sibling listen with %u missed JOINs, %u ms after the last: opens %u us before the tail (expected %u)",
          open[i].misses, open[i].age, lead_us, open[i].lead_us);
  }
  air_sibling_tx = 0;
}

/* A spare listen needs room for a whole JOIN. A JOIN that would still fit is taken with 350 us left. */
static void test_recovery_listen_room(void)
{
  static const uint16_t left[] = { 350, 250 };
  for (unsigned i = 0; i < 2; i++) {
    repeater_main(0, 0, 3);
    const uint32_t root = 1;
    net_base = 2;
    uint8_t *join = air_sibling + 1;
    memset(air_sibling, 0, sizeof air_sibling);
    air_sibling[0] = DML_JOIN_LEN_S;
    join[0] = DML_JOIN;
    memcpy(join + 1, &root, sizeof root);
    join[30] = DML_SYNC_F_LEAD; join[31] = 91; join[32] = 3; join[35] = 108;
    sy_heard(join, DML_JOIN_LEN_S, t_c);
    const uint32_t heard = sy_hits0();
    sy_root_misses = SYNC_RECOVER_MISSES;
    period_us = sy_period();
    const uint32_t end = t_c + period_us - 700u + 600u;
    stub_timer3.CC[0] = end - left[i];                      /* a POLL or NEED ran this late */
    air_sibling_rx = 0; air_sibling_tx = end - left[i] + 40u;
    sy_window(0, SY_RX_RECOVER);
    CHECK(left[i] >= 300u ? air_sibling_rx && sy_hits0() == heard + 1u && !sy_root_misses
                                         : !air_sibling_rx && sy_hits0() == heard && sy_root_misses == SYNC_RECOVER_MISSES,
          "spare listen with %u us left: %s", left[i], left[i] >= 300u ? "takes the JOIN" : "not started");
    air_sibling_tx = 0;
  }
}

/* A follower's JOIN gives the group six-slot test a 5.788 ms zero-reserve grid. */
static void repeater_peer(uint32_t base, uint8_t r8)
{
  uint8_t beacon[DML_JOIN_LEN_S] = { DML_JOIN };
  memcpy(beacon + 1, &base, sizeof base);
  beacon[28] = 106; beacon[29] = 6; beacon[30] = DML_SYNC_F_FOLLOW; beacon[34] = r8;
  sy_heard(beacon, sizeof beacon, t_c);
}

static void repeater_cycle(void)
{
  repeater_peer(2, 0);
  repeater_peer(3, 0);
  link_poll();
  ms_ticks = (t_c + cycle_len) / 1000u;
}

static void test_repeater_controls(uint8_t pinned)
{
  repeater_main(pinned, pinned, 6);
  const uint32_t start = ms_ticks;
  uint32_t relaying = 0, first_room = 0, first_relay = 0, trace = 2166136261u;
  uint32_t last_need[DML_SAT_MAX] = { 0 };
  uint8_t coast[DML_SAT_MAX] = { 0 };
  unsigned ix = 0, max_gap = 0; int searched = 0;
  while (ms_ticks - start < 12000u) {
    repeater_cycle();
    if (ru_on && !relaying) relaying = t_c / 1000u - start;
    if (sy_r8 && !first_room) first_room = t_c / 1000u - start;
    if (!first_relay && (sats[0].acc || sats[1].acc)) first_relay = t_c / 1000u - start;
    for (int sid = 0; sid < DML_SAT_MAX; sid++) {
      if (!ru_on || !((pinned >> sid) & 1) || air_needs[sid] != last_need[sid]) {
        coast[sid] = 0; last_need[sid] = air_needs[sid];
        continue;
      }
      /* Coast a cycle in the actual repeater state machine if this repeater missed its NEED. */
      const NRF_TIMER_Type timer = stub_timer3;
      const NRF_RADIO_Type radio = stub_radio;
      radio_step = NULL;
      sv_started = 1; sv_isr_ms = sv_heard_ms = ms_ticks; sp_phase = SP_RX;
      sv_search = 0; sv_coast_run = coast[sid]; sv_tcs = t_c; sv_period = cycle_len;
      stub_timer3.CC[0] = t_c + cycle_len - 59u;
      sat_poll();
      searched |= sv_search; coast[sid] = sv_coast_run;
      if (coast[sid] > max_gap) max_gap = coast[sid];
      stub_timer3 = timer; stub_radio = radio;
      radio_step = repeater_air;
    }
    trace = (trace ^ sy_need_r8) * 16777619u;
    trace = (trace ^ sy_r8) * 16777619u;
    trace = (trace ^ cycle_len) * 16777619u;
    trace = (trace ^ ru_on) * 16777619u;
    ix++;
  }
  printf("  control %s: %u cycles, relaying %u ms, reserve %u ms/%u us, first relay %u ms, trace %08x\n",
         pinned == 3 ? "two healthy" : pinned ? "healthy" : "none", ix, relaying, first_room, sy_r8 * 8u, first_relay, trace);
  CHECK(pinned ? ru_on && first_room && first_relay && !ru_backoff_s : !ru_on && !sy_r8 && !air_needs[0] && !air_needs[1],
        "%s control kept its expected relaying and reserve", pinned ? "healthy" : "no repeater");
  if (pinned) {
    printf("  healthy repeaters: at most %u cycles without a NEED while relaying starts or is on\n", max_gap);
    CHECK(max_gap < SV_COAST_MAX && !searched, "healthy repeater never returns to JOIN search while relaying");
  }
}

static void test_sync_absent_repeaters(void)
{
  repeater_main(1, 0, 6);
  const uint32_t start = ms_ticks, returned = start + 12000u;
  const uint32_t end = start + 38500u;
  satst_t followers[2] = { { .quiet = SAT_ABSENT_N }, { .quiet = SAT_ABSENT_N } };
  sats[0].quiet = SAT_ABSENT_N;                            /* start in the outage state */
  uint32_t demand = 0, room = 0, got[3] = { 0 }, backoff = 0;
  int zero_at_return = 0;
  while (ms_ticks < end) {
    if (!air_repeaters && ms_ticks >= returned) {
      zero_at_return = !ru_on && !sy_r8;
      air_repeaters = 1;
    }
    const uint32_t now = ms_ticks;
    repeater_cycle();
    if (ru_backoff_s && !backoff) backoff = now - start;
    if (air_repeaters && ru_on && !demand) demand = now - start;
    if (demand && sy_r8 && !room) room = now - start;
    if (sats[0].sreps && !got[0]) got[0] = now - start;
    if (ru_on) {
      const uint32_t after = stub_timer3.CC[0], slots_end = t_c + sy_n * slot_us;
      const satst_t leader = sats[0];
      const uint8_t leader_cycle = cycle;
      for (int i = 0; i < 2; i++) {
        sats[0] = followers[i];
        stub_timer3.CC[0] = slots_end - 30u;
        air_launch = 0;
        cycle = (uint8_t)(leader_cycle + 5u * (i + 1u));
        need_round(i == 0 ? 1 : 0, 3, slots_end, slots_end);
        followers[i] = sats[0];
        if (sats[0].sreps && !got[i + 1]) got[i + 1] = now - start;
      }
      cycle = leader_cycle;
      sats[0] = leader;
      stub_timer3.CC[0] = after;
    }
  }
  const uint32_t last = got[0] > got[1] ? got[0] : got[1];
  const uint32_t all = last > got[2] ? last : got[2];
  printf("  outage: backoff %u ms, return %u ms, demand %u ms, reserve %u ms, first SREPs %u/%u/%u ms\n",
         backoff, returned - start, demand, room, got[0], got[1], got[2]);
  CHECK(zero_at_return && backoff >= RU_USELESS_S * 1000u && demand > returned - start,
        "real useless/backoff logic returns to zero before the repeaters return");
  CHECK(room && room - demand <= 2u * SYNC_EVERY * PERIOD_MAX_US / 1000u,
        "reserve rises from zero within two JOIN intervals (%u to %u ms)", demand, room);
  CHECK(got[0] && got[1] && got[2] && all - room < 3000 && ru_on && !ru_backoff_s,
        "all three repeaters recover and relaying survives the next useless window: %u/%u/%u SREPs",
        sats[0].sreps, followers[0].sreps, followers[1].sreps);
  CHECK(!air_outside, "absent probes leave the JOIN window clear (%u overlaps)", air_outside);
}

/* Exercise a full 10-sequence NEED with only repeater 1 back, at the end of the late-POLL budget. */
static void test_repeater_probe_room(void)
{
  repeater_main(3, 0, DML_SLOTS);
  sats[0].quiet = sats[1].quiet = SAT_ABSENT_N;
  const uint32_t start = ms_ticks;
  while (ms_ticks - start < 1500u) repeater_cycle();
  const uint32_t slots_end = t_c + sy_n * slot_us;
  const uint16_t wanted = (uint16_t)((1u << DML_SLOTS) - 1u);
  air_dense = 1; air_repeaters = 2; air_outside = 0;
  cycle = SAT_ABSENT_EVERY / 2;
  stub_timer3.CC[0] = slots_end + 560u + 36u;             /* late POLL, then late on the CPU */
  need_round(wanted, wanted, slots_end + 560u, slots_end);
  CHECK(sat_absent(0) && !sat_absent(1) && air_cap[1] >= 31 && air_reply[0] >= 31 && !air_outside,
        "late 10-slot probe fits a 31-byte SREP from repeater 1 (cap %u, %u replies, %u overlaps)",
        air_cap[1], sats[1].sreps, air_outside);
  printf("  late 10-slot probe: %u us reserve, cap %u, %u SREPs\n", sy_r8 * 8u, air_cap[1], sats[1].sreps);

  /* With no reserve even the empty NEED would have to use the JOIN window. */
  sat_on = 1;
  sat_len = slots_end - t_c + SAT_JOIN_US;
  cycle = 0; stub_timer3.CC[0] = slots_end; air_outside = 0;
  need_round(0, wanted, slots_end, slots_end);
  CHECK(!air_outside, "a zero-reserve absent probe cannot transmit into JOIN (%u overlaps)", air_outside);
}

/* A dense late probe uses some of the early listen window. The lower sibling still starts at JOIN. */
static void test_repeater_probe_sibling(void)
{
  repeater_main(1, 1, DML_SLOTS);
  sats[0].quiet = SAT_ABSENT_N;
  const uint32_t root = 1, lower = 2;
  net_base = 3;
  rank_hear(root, DML_SYNC_F_LEAD);
  rank_hear(lower, DML_SYNC_F_FOLLOW);
  const uint32_t anchor = sy_anchor;
  ms_ticks++;
  sy_slot8 = 106; sy_n = DML_SLOTS; sy_r8 = 144; sy_cnt = 2; sy_in = 1;
  period_us = sat_len = sy_period();
  sy_decide(DML_SLOTS, 1);
  int tx, rx;
  sy_schedule(&tx, &rx);
  const uint32_t slots_end = t_c + sy_n * sy_slot8 * 8u;
  const uint32_t join = t_c + period_us - SAT_JOIN_US;
  const uint16_t wanted = (uint16_t)((1u << DML_SLOTS) - 1u);
  air_dense = 1;
  stub_timer3.CC[0] = slots_end + 596u;
  need_round(wanted, wanted, slots_end + 560u, slots_end);

  memset(air_sibling, 0, sizeof air_sibling);
  air_sibling[0] = DML_JOIN_LEN_S; air_sibling[1] = DML_JOIN; air_sibling[31] = DML_SYNC_F_FOLLOW;
  memcpy(air_sibling + 2, &lower, sizeof lower);
  air_sibling_tx = join;
  sy_window(tx, rx);
  const long margin = (long)(int32_t)(join - air_sibling_rx);
  printf("  sibling JOIN on probe cycle: SREP ends %u us before JOIN, RX starts %ld us before JOIN\n",
         join - air_reply_end, margin);
  CHECK(sats[0].sreps == 1 && !air_outside && rx == SY_RX_SIBLING && margin > 0 && margin < 200 &&
        sy_peer[1].base == lower && sy_peer[1].ms == ms_ticks && sy_rank == 2 && sy_anchor == anchor,
        "a late dense probe leaves time for a sibling JOIN and rank refresh");
}

/* Repeater 1 supplies the reserve and still has a NEED after the returning repeater's dense probe. */
static void test_repeater_mixed_probe(unsigned late, int fits)
{
  repeater_main(3, 3, DML_SLOTS);
  sats[0].quiet = SAT_ABSENT_N;
  max_resp = 100;                                            /* one healthy ID requests 864 us in step */
  const uint32_t reserve = (sat_reserve() + SAT_JOIN_US - SAT_TAIL_US + 7u) & ~7u;
  const uint32_t slots_end = t_c + 848u * DML_SLOTS;
  const uint16_t wanted = (uint16_t)((1u << DML_SLOTS) - 1u);
  sy_in = 1; sat_len = slots_end - t_c + reserve + SAT_JOIN_US;
  air_dense = 1; cycle = 0;
  stub_timer3.CC[0] = slots_end + 80u;
  need_round(wanted, wanted, slots_end + late, slots_end);
  printf("  mixed probe at +%u us: %u us reserve, ID 0 cap %u, %u SREPs, NEEDs %u/%u, %u overlaps\n",
         late, reserve, air_cap[0], sats[0].sreps, air_needs[0], air_needs[1], air_outside);
  CHECK(reserve == 864u && air_needs[0] == 1 && air_needs[1] == 1 && !sat_absent(1) && !air_outside,
        "mixed round schedules both NEEDs with the healthy repeater's reserve");
  CHECK(fits ? air_cap[0] == 31 && sats[0].sreps == 1 && !sat_absent(0) : air_cap[0] == 0 && sat_absent(0),
        "mixed 10-slot probe %s at +%u us", fits ? "recovers" : "waits for room", late);
}

/* With one short adaptive slot, a lost maximum-size answer can delay the NEED past its budget.
   A probe must have a chance on a different cycle even when the same tracker always loses on even cycles. */
static void test_repeater_probe_phase(void)
{
  repeater_main(1, 0, 1);
  sats[0].quiet = SAT_ABSENT_N;
  const uint32_t start = ms_ticks, back = start + 1500u;
  uint32_t recovered = 0;
  while (ms_ticks - start < 3000u) {
    const uint32_t now = ms_ticks;
    air_repeaters = now >= back;
    repeater_peer(2, 0);
    sy_peer[0].slot8 = 1; sy_peer[0].n = 1;
    ex_budget = 550;                                    /* a short measured slot, with a 250-byte answer limit */
    link_poll();
    ms_ticks = (t_c + cycle_len) / 1000u;
    if (sats[0].sreps && !recovered) recovered = now - back;
  }
  CHECK(recovered && recovered < 500u && !air_outside,
        "short adaptive slot: a phase with room for a probe recovers in under 500 ms (saw %u ms)", recovered);
  printf("  short-slot probe: %u ms after return, %u us slot, %u overlaps\n", recovered, slot_us, air_outside);
}

/* The command arrives after the leader has already announced its reserve for this cycle. */
static void test_repeater_late_command(void)
{
  repeater_main(1, 0, 1);
  sats[0].quiet = SAT_ABSENT_N;                              /* pinned but off phase on cycle 2 */
  cycle = 1;
  ex_budget = 624;                                          /* 744 us adaptive slot with a 250-byte cap */
  for (int k = 0; k < DML_SLOTS; k++) sl[k].batch = 1;     /* (batching radios: no Tracker 1.0 guard) */
  repeater_peer(2, 108);
  sy_peer[0].slot8 = 93; sy_peer[0].n = 1;
  sy_mode = SY_LEAD; sy_cnt = 1; sy_slot8 = 93; sy_n = 1; sy_r8 = 108;
  cycle_len = sy_period();
  stub_timer3.CC[0] = t_c + cycle_len - 100u;

  const uint8_t cmd[64] = { 0x43, 1, 1, 2, 0x01, 0x80 };
  uint8_t out[61] = { 0 }, status = 0;
  CHECK(link_cmd(cmd, out, &status) && !status && out[0] == 1 && !sats[1].quiet,
        "manager queues a command for disabled repeater 1 with fresh quiet state");
  link_poll();
  const uint32_t slots_end = t_c + slot_us;
  const uint32_t late = sl[0].poll_t + 4u * (9u + DML_POLL_HDR + sl[0].down_sent) +
                        400u + 4u * (9u + max_resp) - slots_end;
  CHECK(sy_in && sy_r8 * 8u == 864 && slot_us == 744 && max_resp == 250 && !sl[0].down_sent && late == 760,
        "late command fixture uses the announced 864 us reserve and a 760 us late-POLL guard (got %u us)", late);
  const long overrun = air_need_end ? (long)(int32_t)(air_need_end - sy_tail) : 0;
  printf("  late command to disabled ID 1: %u NEEDs, %ld us into JOIN\n", air_needs[1], overrun);
  CHECK(rc_state == 1 && !air_needs[0] && !air_needs[1] && !air_outside,
        "late command waits for the next cycle (%u NEEDs, %ld us into JOIN)", air_needs[1], overrun);
}

static void test_repeater_cold_command(void)
{
  repeater_main(1, 1, 6);
  repeater_cycle();
  const uint32_t start = ms_ticks;
  uint8_t cmd[64] = { 0x43, 1, 0, 2, 0x01, 0x80 }, out[61] = { 0 }, status = 0;
  CHECK(sy_mode == SY_LEAD && !sy_r8 && link_cmd(cmd, out, &status) && !status && out[0] == 1,
        "manager queues a repeater info query on a leader at reserve zero");
  const uint8_t seq = out[1];
  uint8_t info[64] = { 0x01, 0x80, 0, 'O', 'H', 'D', 'G' }, request[64];
  int length = 0;
  cmd[2] = 0xFF; cmd[3] = 0;
  do {
    repeater_cycle();
    if (link_remote_take(request) == 2 && request[0] == 0x01 && request[1] == 0x80)
      link_remote_reply(info, sizeof info);
    link_cmd(cmd, out, &status);
    if (out[0] == 2 && out[1] == seq) length = out[2];
  } while (!length && ms_ticks - start < 3000u);
  CHECK(length == sizeof info && !memcmp(out + 3, info, 58) && ms_ticks - start < 3000u,
        "manager gets the repeater info reply in under 3000 ms (%u ms, %d bytes)", ms_ticks - start, length);
  cmd[3] = 58;
  CHECK(link_cmd(cmd, out, &status) && !memcmp(out + 3, info + 58, 6), "manager can read the rest of that reply");
  printf("  cold manager info: %u ms, %d bytes\n", ms_ticks - start, length);
}

static void test_repeater_restart(void)
{
  repeater_main(1, 1, 6);
  const uint8_t healthy = (uint8_t)((sat_reserve() + SAT_JOIN_US - SAT_TAIL_US + 7u) / 8u);
  CHECK(!sy_r8, "restarted leader starts at zero reserve");
  repeater_peer(2, healthy);
  link_poll();
  CHECK(sy_mode == SY_LEAD && sy_r8 == healthy,
        "restarted leader takes its healthy follower's full reserve on the first cycle");

  /* The follower's local demand goes into its JOIN even if the leader still announces zero. */
  repeater_main(1, 0, 6);
  net_base = 2; sats[0].quiet = SAT_ABSENT_N;
  uint8_t lead[DML_JOIN_LEN_S] = { DML_JOIN, 1 };
  lead[28] = lead[31] = 106; lead[29] = lead[32] = 6; lead[30] = DML_SYNC_F_LEAD;
  const uint32_t start = ms_ticks;
  for (unsigned i = 0; ms_ticks - start < 1500u; i++) {
    if (i % SYNC_EVERY == 0) sy_heard(lead, sizeof lead, t_c + cycle_len - SAT_JOIN_US + TX_ADDR_US);
    link_poll();
    ms_ticks = (t_c + cycle_len) / 1000u;
  }
  uint8_t follow[DML_JOIN_LEN_S];
  memcpy(follow, pkt_tx + 1, sizeof follow);
  CHECK(sy_mode == SY_FOLLOW && !sy_r8 && follow[30] == DML_SYNC_F_FOLLOW && follow[34] > 0,
        "absent follower requests probe reserve even at shared zero (advertises %u us)", follow[34] * 8u);

  repeater_main(1, 0, 6);
  sy_heard(follow, sizeof follow, t_c);
  link_poll();
  CHECK(sy_mode == SY_LEAD && sy_r8 && sy_r8 == follow[34],
        "restarted leader takes the absent follower's entire probe reserve on its first cycle (got %u us)", sy_r8 * 8u);
  printf("  leader restart: first cycle reserve %u us (healthy), %u us (absent follower)\n",
         healthy * 8u, sy_r8 * 8u);
}

/* Tracker receive clock: anchor at POLL ADDRESS, then round elapsed time using the
 * quantized advertised period. Advance even when the POLL is on a different channel. */
static struct coast_rx {
  uint64_t anchor;
  uint16_t mask, period;
  uint8_t tag, have;
} coast[DML_SLOTS];
static struct coast_poll {
  uint32_t time;
  uint8_t tag, tx, rx, normal, heard, direct;
} coast_log[DML_SLOTS][32];
static unsigned coast_n[DML_SLOTS];
static uint32_t coast_epoch;
static int coast_ppm, coast_drop;
static int coast_air_poll(uint32_t start, uint8_t ch, const uint8_t *p)
{
  const unsigned slot = p[1];
  struct coast_rx *rx = &coast[slot];
  const uint32_t elapsed = start + TX_ADDR_US - coast_epoch;
  const uint64_t now = (uint64_t)((int64_t)elapsed + (int64_t)elapsed * coast_ppm / 1000000);
  uint8_t listen = ch;                                      /* the first POLL starts a joined fixture */
  if (rx->have) {
    const uint32_t dt = (uint32_t)(now - rx->anchor);
    uint32_t hops = (dt + rx->period / 2u) / rx->period;
    if (!hops) hops = 1;                                    /* RX goes straight to tag + 1 on a valid POLL */
    listen = dt > 1000000u ? DML_JOIN_CHANNEL : dml_channel((uint8_t)(rx->tag + hops), rx->mask);
  }
  const int heard = ch == listen;
  if (heard) {
    rx->anchor = now; rx->tag = p[3]; rx->mask = (uint16_t)(p[4] | p[5] << 8);
    rx->period = (uint16_t)(50u * p[6]); rx->have = 1;
  }
  const int direct = heard && !(coast_drop & (1u << slot));
  if (coast_n[slot] < 32)
    coast_log[slot][coast_n[slot]] = (struct coast_poll){ start, p[3], ch, listen, cur_ch, heard, direct };
  coast_n[slot]++;
  return direct;
}

enum { COAST_PERIOD = 3748, COAST_OLD_MASK = 0x0417, COAST_NEW_MASK = 0x0BA8 };
static void coast_follower(uint8_t tag, int ppm, uint8_t pinned)
{
  repeater_main(pinned, pinned, 3);
  if (pinned) { ru_on = 1; ru_ms = ms_ticks; }
  ghost = 1;
  sy_disc_ms = ms_ticks; sy_behind = sy_lost = 0;
  sy_my_beacon = sy_d = sy_rank = sy_root_misses = 0;
  net_base = 2;
  uint8_t beacon[DML_JOIN_LEN_S] = { DML_JOIN, 1 };
  beacon[30] = DML_SYNC_F_LEAD;
  beacon[31] = 91;                                          /* 728 us slots */
  beacon[32] = 3;
  beacon[35] = 108;                                         /* 864 us reserve */
  t_c += 1000;
  sy_heard(beacon, sizeof beacon, t_c - 700u + TX_ADDR_US);
  CHECK(sy_mode == SY_FOLLOW && sy_period() == COAST_PERIOD, "coast fixture is a follower at 3748 us");
  t_c -= COAST_PERIOD;
  cycle_len = COAST_PERIOD;
  cycle = (uint8_t)(tag - 1);
  home = 0x0FFF; mask = next_mask = COAST_OLD_MASK; ch_eval_ms = ms_ticks;
  memset(coast, 0, sizeof coast);
  memset(coast_n, 0, sizeof coast_n);
  coast_epoch = stub_timer3.CC[0]; coast_ppm = ppm; coast_drop = 0;
  air_tracker_poll = coast_air_poll;
}
static void coast_cycle(void)
{
  ms_ticks = stub_timer3.CC[0] / 1000u;
  link_poll();
}
static void coast_gap(unsigned periods)
{
  stub_timer3.CC[0] = coast_log[0][coast_n[0] - 1].time + periods * COAST_PERIOD;
}

static void test_coast_rebase(uint8_t tag, int ppm, int change_mask)
{
  coast_follower(tag, ppm, 0);

  coast_cycle();
  coast_gap(8);
  if (change_mask) next_mask = COAST_NEW_MASK;
  for (int n = 0; n < 4; n++) coast_cycle();
  CHECK(sy_mode == SY_FOLLOW && sy_behind == 1 && !sy_lost, "one follower rebase in coast fixture");
  for (unsigned i = 0; i < 3; i++) {
    const struct coast_poll *p = coast_log[i];
    CHECK(coast_n[i] == 5 && p[0].direct && p[0].tag == tag, "slot %u acquired its anchor", i);
    CHECK(p[1].tag == (uint8_t)(tag + 1) && p[1].normal != p[1].rx &&
          p[1].tx == p[1].rx && p[1].direct,
          "slot %u first after rebase: tag %u, TX %u, nominal %u, RX %u, direct %u",
          i, p[1].tag, p[1].tx, p[1].normal, p[1].rx, p[1].direct);
    CHECK(p[2].tag == (uint8_t)(tag + 2) && p[2].direct &&
          p[2].tx == p[2].normal && p[3].direct && p[3].tx == p[3].normal &&
          p[4].direct && p[4].tx == p[4].normal,
          "slot %u direct on attempts 2 and 3, back to nominal after recovery", i);

  }
  printf("  coast rebase tag %u: gap %u us, TX/RX %u/%u, next TX/RX %u/%u\n",
         tag, coast_log[0][1].time - coast_log[0][0].time,
         coast_log[0][1].tx, coast_log[0][1].rx, coast_log[0][2].tx, coast_log[0][2].rx);
  air_tracker_poll = NULL;
}

static void test_coast_skipped_slot(void)
{
  coast_follower(100, 0, 0);

  coast_cycle();
  test_skip = 1u << 2;                                      /* leave slot 2 out of three plans */
  for (int n = 0; n < 3; n++) coast_cycle();
  test_skip = 0;
  next_mask = COAST_NEW_MASK;
  for (int n = 0; n < 4; n++) coast_cycle();
  const struct coast_poll *p = coast_log[2];
  CHECK(!sy_behind && coast_n[2] == 5 && p[1].time - p[0].time >= 4u * 3700u,
        "slot 2 resumes after four periods, with no main rebase");
  CHECK(p[1].tx == p[1].rx && p[1].tx != p[1].normal && p[1].direct &&
        p[2].tx == p[2].normal && p[2].direct && p[3].direct && p[4].direct,
        "skipped slot uses the old mask once and adopts the next mask");

  air_tracker_poll = NULL;
}

static void test_coast_home_change(void)
{
  coast_follower(100, 0, 0);

  coast_cycle();
  coast_gap(8);
  CHECK(!cmd_home(COAST_NEW_MASK, NULL, NULL), "accept a new, disjoint home");
  coast_cycle();
  const struct coast_poll *p = &coast_log[0][1];
  CHECK(sy_behind == 1 && p->tx == p->normal && p->tx != p->rx && !p->direct,
        "extra recovery respects a new, disjoint home");
  air_tracker_poll = NULL;
}

static void test_coast_lost_resp(void)
{
  coast_follower(100, 0, 0);

  coast_cycle();
  coast_drop = 1;
  /* Both masks use the same channel for tag 101. The tracker hears the POLL and learns the
     new mask, while the main still holds the old mask because the RESP was lost. */
  const uint16_t new_mask = 0x0017;
  next_mask = new_mask;
  coast_cycle();
  CHECK(coast_log[0][1].heard && !coast_log[0][1].direct && sl[0].g_miss == 1,
        "lost RESP does not prevent a valid POLL from re-anchoring the receiver");
  coast_drop = 0;
  coast_gap(8);
  coast_cycle();
  const struct coast_poll *p = &coast_log[0][2];
  CHECK(sy_behind == 1 && p->tx == dml_channel(109, COAST_OLD_MASK) &&
        p->rx == dml_channel(109, new_mask) && !p->direct,
        "a lost RESP preserves the normal ghost rotation and can leave a stale anchor");
  air_tracker_poll = NULL;
}

static void test_coast_steady(void)
{
  coast_follower(254, 100, 0);

  for (int n = 0; n < 16; n++) coast_cycle();
  for (unsigned i = 0; i < 3; i++) {
    CHECK(coast_n[i] == 16 && !sy_behind && !sy_lost, "steady follower slot %u", i);
    for (unsigned n = 0; n < coast_n[i]; n++) {
      const struct coast_poll *p = &coast_log[i][n];
      CHECK(p->tag == (uint8_t)(254u + n) && p->tx == p->normal && p->direct,
            "slot %u steady through 8-bit rollover, attempt %u", i, n);
    }
  }
  air_tracker_poll = NULL;
}

static uint32_t timed_join_launch;
static uint8_t timed_join_frame[1 + DML_JOIN_LEN_S];

static void capture_timed_join(uint32_t now, const uint8_t *frame)
{
  timed_join_launch = now;
  memcpy(timed_join_frame, frame, sizeof timed_join_frame);
}

static void test_current_join_lag(void)
{
  repeater_main(0, 0, 3);
  sy_mode = SY_LEAD;
  sy_next_slot8 = 140; sy_next_n = 3; sy_next_r8 = 0;
  sy_d = 77;                                                /* must not leak into the first JOIN */
  period_us = 4060; slot_us = 1120;
  observe_air_join = capture_timed_join;
  const uint32_t tails[] = { UINT32_MAX - 16u, 3000000u, 3100000u, 3200000u };
  const int delays[] = { 32, 220, -120, 650 };
  const uint32_t expected[] = { 54, 242, 0, 672 };
  const unsigned previous = air_join_compares;
  for (unsigned i = 0; i < sizeof tails / sizeof tails[0]; i++) {
    t_c = tails[i] + 700u - period_us;
    stub_timer3.CC[0] = tails[i] + delays[i];
    assign_left = 1; assign_slot = 0;
    sy_window(1, SY_RX_NONE);
    const uint32_t actual = timed_join_launch - tails[i];
    const uint8_t lag = timed_join_frame[1 + 33];
    const uint32_t since = timed_join_frame[1 + 19] | (uint32_t)timed_join_frame[1 + 20] << 8;
    CHECK(timed_join_frame[0] == DML_JOIN_LEN_S && air_join_compares == previous + i + 1 &&
          (delays[i] < 0 ? actual == 0 : actual >= (uint32_t)delays[i] + 20 && actual <= expected[i] + 5) &&
          lag == (actual > UINT8_MAX ? UINT8_MAX : actual) && since == timed_join_launch - t_c,
          "timed JOIN %u: lag %u, actual %u, assignment age %u", i, lag, actual, since);
  }
  observe_air_join = NULL;
  radio_step = NULL; run_radio_clock = 0;
}

/* Link keys (ohauth.h): the dongle's side of an exchange, its tagged POLLs, and what it refuses to do for an impostor's
   'N' / 'd' (the uplink isn't authenticated: anyone can send them). */
static const uint8_t *au_find(slot_t *s, char op)            /* a queued frame F0 op, or 0 */
{
  for (int i = 0; i < s->down_len; i += 1 + s->down_buf[i])
    if (s->down_buf[i] >= 2 && s->down_buf[i + 1] == 0xF0 && s->down_buf[i + 2] == (uint8_t)op) return s->down_buf + i + 1;
  return 0;
}
static void au_ack(slot_t *s, uint8_t k)                     /* the device takes what's in flight */
{
  uint8_t r[16] = { 0 }; r[2] = s->dseq ? DML_F_DSEQ : 0;
  answer_state(s, k, r, 40);
}
static int au_n(slot_t *s, const uint8_t nonce[8], uint8_t flags, const uint8_t *key)   /* a device's 'N' */
{
  uint8_t f[19] = { 0xF0, 'N' }; memcpy(f + 2, nonce, 8); f[10] = flags;
  if (key) ohauth_n_tag(key, nonce, flags, f + 11);
  deliver(s, f, key ? 19 : 11); au_tick();
  return 0;
}
static void test_link_keys(void)
{
  list_reset(); ms_ticks = 1000;
  pairing_until_ms = ms_ticks + 30000; jreq(0, 1); answered(0);
  slot_t *s = &sl[0];
  uint8_t id[8]; dev_id(0, id);
  CHECK(!memcmp(s->au_id, id, 8) && s->au_pair_ms, "link keys: the slot knows its device and that it just paired");
  uint8_t nonce[8] = { 1, 2, 3, 4, 5, 6, 7, 8 }, key[16], b[2 + DML_MAXLEN], tag[8];
  uint32_t ctr;
  const int fs = 1 + DML_POLL_HDR + 1 + OHAUTH_FRAME_LEN;
  static const uint8_t feat[3] = { 'P', 0x05, 0 };
  static const uint8_t zf[8] = { 0xF0, 'Z', 0, 0, 0, 0, 0xAA, 0xBB };   /* a radio update write: protected */

  /* right after the join (no 'N' yet): everyday downlink goes at once, an update frame waits for its 'N' */
  down_push(s, feat, 3);
  poll_build(s, b, 0, cur_ch, 255);
  CHECK(s->down_sent == 4 && b[1 + DML_POLL_HDR + 1] != DML_AUTH, "link keys: a feature read right after a join goes at once, untagged");
  au_ack(s, 0);
  down_push(s, zf, sizeof zf);
  poll_build(s, b, 0, cur_ch, 255);
  CHECK(!s->down_sent, "link keys: an update frame right after a join waits for its 'N'");
  s->down_len = 0;
  /* 'N' without a key: the key handed out plainly ('w'), pending */
  au_n(s, nonce, OHAUTH_F_KEYABLE | OHAUTH_F_READY, 0);
  const uint8_t *wf = au_find(s, 'w');
  uint8_t k1[16]; au_dev_key(id, 1, k1);
  CHECK(s->au_kx == 2 && wf && s->au_pend == 1 && !memcmp(wf + 2, k1, 16) && ent_epoch(slot_ent[0]) == 0 &&
        plist.kx_reserved == 256, "link keys: 'N' without a key -> 'w' with epoch 1's key, pending (reserved %u)",
        (unsigned)plist.kx_reserved);
  CHECK(au_state(s) == 2, "link keys: the host sees 'exchanging' (%u)", au_state(s));
  if (!wf) { list_reset(); return; }
  memcpy(key, wf + 2, 16);
  /* an impostor's second 'N' right away: no second handout */
  au_n(s, nonce, OHAUTH_F_KEYABLE | OHAUTH_F_READY, 0);
  int nw = 0;
  for (int k = 0; k < s->down_len; k += 1 + s->down_buf[k]) nw += s->down_buf[k + 1] == 0xF0 && s->down_buf[k + 2] == 'w';
  CHECK(s->au_kx == 2 && s->au_pend == 1 && nw == 1, "link keys: a repeated 'N' doesn't hand out another key (%d)", nw);
  poll_build(s, b, 0, cur_ch, 255);
  CHECK(s->down_sent && b[1 + DML_POLL_HDR + 1] != DML_AUTH, "link keys: untagged to a device without a key");
  au_ack(s, 0);
  CHECK(s->au_on && s->au_kx == 3 && !memcmp(s->au_key, key, 16), "link keys: 'w' taken -> the pending key in use");
  au_tick();
  CHECK(au_find(s, 'n') && s->au_kx == 4, "link keys: ... then 'n' asks for its 'N'");
  poll_build(s, b, 0, cur_ch, 255);
  memcpy(&ctr, b + 1 + DML_POLL_HDR + 2, 4);
  ohauth_poll_tag(key, nonce, ctr, 0, b + fs, (uint32_t)(b[0] + 1 - fs), tag);
  CHECK(b[1 + DML_POLL_HDR + 1] == DML_AUTH && !memcmp(tag, b + 1 + DML_POLL_HDR + 6, 8),
        "link keys: ... tagged under the new key (that's what makes the device take it)");
  au_ack(s, 0);
  /* it took the key and rejoined before its 'N' (saving the key stalls its radio): the slot starts over, the
     handout is still confirmed by its 'N' in the new session, and a 'k' tells it so */
  slot_reset(0); s->active = 1; s->down_len = s->down_sent = 0;
  CHECK(!s->au_pend && au_pe[slot_ent[0]] == 1, "link keys: rejoined mid-handout: the entry keeps epoch 1 pending");
  au_n(s, nonce, OHAUTH_F_KEYED, key);
  CHECK(s->au_on && !s->au_pend && ent_epoch(slot_ent[0]) == 1 && !au_pe[slot_ent[0]] && au_find(s, 'k'),
        "link keys: ... its 'N' in the new session confirms it, and a 'k' goes out");
  CHECK(au_state(s) == 3, "link keys: the host sees 'ok' (%u)", au_state(s));
  /* the 'k' is tagged (the tag is its point) */
  poll_build(s, b, 0, cur_ch, 255);
  memcpy(&ctr, b + 1 + DML_POLL_HDR + 2, 4);
  ohauth_poll_tag(key, nonce, ctr, 0, b + fs, (uint32_t)(b[0] + 1 - fs), tag);
  CHECK(b[1 + DML_POLL_HDR + 1] == DML_AUTH && ctr == 1 && !memcmp(tag, b + 1 + DML_POLL_HDR + 6, 8),
        "link keys: the 'k' goes in a POLL with a valid tag");
  au_ack(s, 0);
  au_n(s, nonce, OHAUTH_F_KEYED, key);
  CHECK(!au_find(s, 'k'), "link keys: no second 'k' in the session");
  /* keyed: everyday downlink untagged (no tag to check on the device), an update write tagged */
  s->down_len = s->down_sent = 0;
  down_push(s, feat, 3); poll_build(s, b, 0, cur_ch, 255);
  CHECK(s->down_sent && b[1 + DML_POLL_HDR + 1] != DML_AUTH, "link keys: keyed: a feature read goes untagged");
  au_ack(s, 0);
  down_push(s, zf, 8); poll_build(s, b, 0, cur_ch, 255);
  memcpy(&ctr, b + 1 + DML_POLL_HDR + 2, 4);
  ohauth_poll_tag(key, nonce, ctr, 0, b + fs, (uint32_t)(b[0] + 1 - fs), tag);
  CHECK(b[1 + DML_POLL_HDR + 1] == DML_AUTH && ctr == 2 && !memcmp(tag, b + 1 + DML_POLL_HDR + 6, 8),
        "link keys: keyed: an update write goes tagged, the counter on (%u)", (unsigned)ctr);
  au_ack(s, 0);

  /* an impostor's keyed 'N' with a bad tag, not taking a key: nothing changes, no update goes out meanwhile */
  ms_ticks += OHAUTH_PAIR_WINDOW_MS + 1000;
  uint8_t bogus[16] = { 9 };
  s->down_len = s->down_sent = 0;
  au_n(s, nonce, OHAUTH_F_KEYED, bogus);
  CHECK(!s->au_on && !s->au_kx && s->au_bad && ent_epoch(slot_ent[0]) == 1, "link keys: keyed 'N' with a bad tag -> no handout, key kept");
  down_push(s, zf, 8); poll_build(s, b, 0, cur_ch, 255);
  CHECK(!s->down_sent, "link keys: ... an update write isn't sent untagged");
  s->down_len = s->down_sent = 0;
  down_push(s, feat, 3); poll_build(s, b, 0, cur_ch, 255);
  CHECK(s->down_sent && b[1 + DML_POLL_HDR + 1] != DML_AUTH, "link keys: ... everyday downlink still goes");
  au_ack(s, 0);
  au_n(s, nonce, OHAUTH_F_KEYED, key);
  CHECK(s->au_on && !s->au_bad, "link keys: the real device's 'N' puts it right");
  /* "no key" for a device that has one (it lost it, or an impostor says so): a handout, at most every 30 s */
  uint8_t nonce2[8] = { 9, 9, 9, 9, 9, 9, 9, 9 };
  s->down_len = s->down_sent = 0;
  au_n(s, nonce2, OHAUTH_F_KEYABLE | OHAUTH_F_READY, 0);
  CHECK(s->au_kx == 2 && au_find(s, 'w') && s->au_pend == 2 && ent_epoch(slot_ent[0]) == 1,
        "link keys: 'N' without a key for a keyed device -> epoch 2 handed out, pending, 1 kept");
  poll_build(s, b, 0, cur_ch, 255); au_ack(s, 0); au_tick();
  /* the real device (key 1) never got it and says so: back to key 1 */
  au_n(s, nonce2, OHAUTH_F_KEYED | OHAUTH_F_REJECTED, key);
  CHECK(s->au_on && !s->au_pend && !s->au_kx && !memcmp(s->au_key, key, 16) && ent_epoch(slot_ent[0]) == 1,
        "link keys: the real device's 'N' -> its key, the impostor's pending one dropped");
  au_n(s, nonce2, OHAUTH_F_KEYABLE | OHAUTH_F_READY, 0);
  CHECK(!s->au_kx, "link keys: another \"no key\" within 30 s -> no handout");
  ms_ticks += AU_KX_GAP_KEYED_MS + 1;
  s->down_len = s->down_sent = 0;
  au_n(s, nonce2, OHAUTH_F_KEYABLE | OHAUTH_F_READY, 0);
  CHECK(s->au_kx == 2, "link keys: after 30 s -> a handout");
  /* never taken: over after 5 s, the kept key stays */
  ms_ticks += AU_KX_MS + 1; au_tick();
  CHECK(!s->au_kx && !s->au_pend && ent_epoch(slot_ent[0]) == 1, "link keys: a handout never taken ends, key kept");
  /* a device that really lost its key: the handout completes, the new epoch is kept */
  ms_ticks += AU_KX_GAP_KEYED_MS + 1;
  s->down_len = s->down_sent = 0;
  au_n(s, nonce2, OHAUTH_F_KEYABLE | OHAUTH_F_READY, 0);
  wf = au_find(s, 'w');
  if (!wf) { CHECK(0, "link keys: no 'w' for a device that lost its key"); list_reset(); return; }
  memcpy(key, wf + 2, 16);
  poll_build(s, b, 0, cur_ch, 255); au_ack(s, 0); au_tick();
  au_n(s, nonce2, OHAUTH_F_KEYED, key);
  CHECK(s->au_on && ent_epoch(slot_ent[0]) > 2, "link keys: lost key -> a new one, kept (epoch %u)", (unsigned)ent_epoch(slot_ent[0]));
  /* a new session: its keyed 'N' gets one tagged 'k' back */
  slot_reset(0); s->active = 1;
  s->down_len = s->down_sent = 0;
  au_n(s, nonce2, OHAUTH_F_KEYED, key);
  CHECK(au_find(s, 'k') && s->au_on && s->au_proved, "link keys: a keyed 'N' in a new session -> a 'k' queued");
  /* epochs are never handed out twice, across resets too */
  const uint32_t res = plist.kx_reserved; kx_issued = res;
  CHECK(au_next_epoch() == res + 1 && plist.kx_reserved == res + 256, "link keys: after a reset, epochs go on past the reserved ones");
  /* it lost its key (a radio update that drops an older key record) right after a handout: too early for another,
     so the dongle asks again every second, also when the device answers at once, until one is due */
  s->down_len = s->down_sent = 0; s->au_kx = 0; s->au_kx_ms = ms_ticks | 1u; s->au_ask_ms = 0;
  au_n(s, nonce2, OHAUTH_F_KEYABLE | OHAUTH_F_READY, 0);
  CHECK(!au_find(s, 'w') && s->au_wait, "link keys: no key again right after a handout: none yet, waiting");
  int asks = 0;
  for (int i = 0; i < 40; i++) {
    ms_ticks += 1000; s->down_len = s->down_sent = 0;
    au_tick();
    if (au_find(s, 'n')) { asks++; s->down_len = 0; au_n(s, nonce2, OHAUTH_F_KEYABLE | OHAUTH_F_READY, 0); }   /* answered at once */
    if (au_find(s, 'w')) break;
  }
  CHECK(au_find(s, 'w') && asks >= 25, "link keys: ... asked every second (%d), and the key handed out once due", asks);
  s->down_len = s->down_sent = 0; s->au_kx = 0; s->au_pend = 0; s->au_wait = 0;
  /* another dongle's key, not taking a key: nothing to do but pair again */
  s->down_len = s->down_sent = 0;
  au_n(s, nonce2, OHAUTH_F_KEYED, bogus);
  CHECK(!s->au_on && s->au_bad && !s->au_kx, "link keys: another dongle's key -> marked, no handout");
  CHECK(au_state(s) == 4, "link keys: the host sees 'other dongle' (%u)", au_state(s));
  s->down_len = s->down_sent = 0;
  /* a radio without link keys: no 'N', untagged after the hold */
  list_reset(); ms_ticks = 5000;
  pairing_until_ms = ms_ticks + 30000; jreq(1, 1);
  const int k1s = slot_of(1);
  CHECK(k1s >= 0, "link keys: paired (slot %d)", k1s);
  if (k1s < 0) { list_reset(); return; }
  answered(k1s);
  down_push(&sl[k1s], zf, sizeof zf);
  poll_build(&sl[k1s], b, (uint8_t)k1s, cur_ch, 255);
  CHECK(!sl[k1s].down_sent, "link keys: an update frame held at first");
  ms_ticks += AU_HOLD_MS + 1;
  poll_build(&sl[k1s], b, (uint8_t)k1s, cur_ch, 255);
  CHECK(sl[k1s].down_sent && b[1 + DML_POLL_HDR + 1] != DML_AUTH, "link keys: a radio without them: untagged after %u ms", AU_HOLD_MS);
  list_reset();
}

/* The join channel's antennas on a board with a switch (link.c's ant_join, antsel_turn): run the in-step schedule
   (sy_schedule) of a leader and followers of rank 1-3 and give each beacon and each listen its antenna. A dongle
   that hears another one only on one antenna has to get its beacons on that antenna too, so both kinds must take
   both. One toggle shared by the two kinds didn't: per SYNC_EVERY cycles the leader beacons once and listens 3
   times, a rank-1 follower listens once and beacons once, so every beacon (and, rank 1, every listen) landed on the
   same antenna. */
static void test_join_antennas(void)
{
  const antsel_params_t P = ANTSEL_PARAMS_DEFAULT;
  for (unsigned rank = 0; rank < 4; rank++) {
    memset(sy_peer, 0, sizeof sy_peer);
    sy_mode = rank ? SY_FOLLOW : SY_LEAD; sy_rank = (uint8_t)rank; net_base = 0x41010105u + rank;
    sy_probe_left = sy_probe_shift = sy_sibling_rx = 0;
    uint8_t btog = 0, ltog = 0;
    unsigned bcn[2] = { 0, 0 }, lst[2] = { 0, 0 };
    int tx, rx;
    for (unsigned period = 0; period < 64; period++)
      for (sy_cnt = 0; sy_cnt < SYNC_EVERY; sy_cnt++) {
        sy_schedule(&tx, &rx);
        if (tx) bcn[antsel_turn(&P, &btog)]++;
        else if (rx != SY_RX_NONE) lst[antsel_turn(&P, &ltog)]++;
      }
    CHECK(bcn[0] && bcn[0] + 1 >= bcn[1] && bcn[1] + 1 >= bcn[0], "rank %u: beacons A %u, B %u: want both, in turn",
          rank, bcn[0], bcn[1]);
    CHECK(lst[0] && lst[0] + 1 >= lst[1] && lst[1] + 1 >= lst[0], "rank %u: listens A %u, B %u: want both, in turn",
          rank, lst[0], lst[1]);
  }
  /* a forced antenna: everything on it */
  antsel_params_t pb = ANTSEL_PARAMS_DEFAULT; pb.mode = ANTSEL_ONLY_B;
  uint8_t tog = 0;
  CHECK(antsel_turn(&pb, &tog) == ANTSEL_B && antsel_turn(&pb, &tog) == ANTSEL_B && tog == 0, "B only: B, toggle untouched");
}

/* ---- In step with more devices than the shared count (also `hop_test storm`, with a timeline): a follower with more devices than its leader announced (a user's log: a dongle that was an
   automatic repeater became a main again when its one tracker turned on, and led at once with 472 us x 1; the busy
   dongle, 8 devices, followed). In step a follower's cycle is the leader's fixed period (sy_period: count x shared
   slot + reserve + 700 us), but it still polls every one of its own devices in shared-slot steps, so with more
   devices than the count its POLLs run past the period's end every cycle and link_poll's "fell behind" restarts
   it (sy_behind), up to ~260 a second here as in the log. The leader takes the follower's count only from the
   follower's own JOIN beacon (sy_peer), on the leader's next count-0 cycle. Modelled leader: beacons on its grid
   every SYNC_EVERY cycles, the count rising to the follower's need once it has heard a follower JOIN carrying it.
   Before sy_trims it restarted every cycle (259 a second; 135 in 0.55 s on the air). Now it polls sy_n of its
   devices a cycle, in turn, until the leader grows the count. ---- */
static unsigned storm_joins; static uint8_t storm_need_n, storm_need_slot8;
static int storm_air;                                     /* 1: each side hears the other only in its listens */
static uint32_t storm_grid, storm_P;                       /* the leader: a cycle start, its period */
static unsigned storm_heard;
static void storm_join(uint32_t t, const uint8_t *pkt)
{
  const uint8_t *p = pkt + 1;
  if (p[0] != DML_JOIN || pkt[0] < DML_JOIN_LEN_S) return;
  storm_joins++;
  if (storm_air) {                                        /* the leader listens 200 us before to 600 us after each tail */
    const uint32_t ph = (t - (storm_grid - 700u)) % storm_P;
    if (!(ph >= storm_P - 200u || ph + 180u <= 600u)) return;
  }
  storm_heard++; storm_need_slot8 = p[28]; storm_need_n = p[29];
}
static unsigned storm_polled[DML_SLOTS], storm_gap[DML_SLOTS], storm_since[DML_SLOTS], storm_cycle;
static int storm_answer(uint32_t start, uint8_t ch, const uint8_t *p)
{
  (void)start; (void)ch;
  const unsigned i = p[1];
  if (i < DML_SLOTS) {
    if (storm_polled[i] && storm_cycle - storm_since[i] > storm_gap[i]) storm_gap[i] = storm_cycle - storm_since[i];
    storm_polled[i]++; storm_since[i] = storm_cycle;
  }
  return 1;
}
static unsigned storm_run(int own, uint8_t lead_n, int leader_learns, unsigned ms, int verbose)
{
  repeater_main(0, 0, own);
  net_base = 2; pairs.r.flags = ROLE_F_NO_AUTO;
  air_tracker_poll = storm_answer; observe_air_join = storm_join;
  storm_joins = storm_heard = 0; storm_need_n = storm_need_slot8 = 0; storm_air = leader_learns == 2;
  memset(storm_polled, 0, sizeof storm_polled); memset(storm_gap, 0, sizeof storm_gap); storm_cycle = 0;
  const uint32_t root = 1, t0 = stub_timer3.CC[0];
  uint8_t slot8 = 59, n = lead_n;                         /* 472 us x lead_n, no reserve */
  uint32_t anchor = t0 + 300u;                            /* the leader's grid: its cycle starts */
  uint8_t beacon[DML_JOIN_LEN_S] = { DML_JOIN };
  memcpy(beacon + 1, &root, sizeof root);
  beacon[30] = DML_SYNC_F_LEAD;
  unsigned cycles = 0, last_report = 0, b_last = sy_behind, learned_at = 0;
  const uint32_t win0 = sy_win, ok0 = sy_win_ok;
  const uint32_t behind0 = sy_behind;
  uint32_t next_beacon = anchor;
  storm_grid = anchor; storm_P = (uint32_t)n * slot8 * 8u + 700u;
  while (stub_timer3.CC[0] - t0 < ms * 1000u) {
    const uint32_t now = stub_timer3.CC[0];
    const uint32_t P = (uint32_t)n * slot8 * 8u + 700u;
    if ((int32_t)(now - next_beacon) >= 0) {              /* the leader's count-0 beacon: heard as sent */
      if (leader_learns && storm_need_n > n && !learned_at) learned_at = (now - t0) / 1000u ? (now - t0) / 1000u : 1;
      if (leader_learns && storm_need_n > n) { n = storm_need_n; if (storm_need_slot8 > slot8) slot8 = storm_need_slot8; }
      const uint32_t Pn = (uint32_t)n * slot8 * 8u + 700u;
      beacon[31] = slot8; beacon[32] = n; beacon[35] = 0; beacon[33] = 0;
      ms_ticks = now / 1000u;
      if (storm_air && next_beacon != anchor) {           /* on the air at the tail: heard only if it listens then */
        memset(air_sibling, 0, sizeof air_sibling);
        air_sibling[0] = DML_JOIN_LEN_S; memcpy(air_sibling + 1, beacon, sizeof beacon);
        air_sibling_rx = 0; air_sibling_tx = next_beacon + SYNC_EVERY * Pn - 700u;
      } else sy_heard(beacon, sizeof beacon, next_beacon - 700u + TX_ADDR_US);
      storm_grid = next_beacon; storm_P = Pn;
      next_beacon += SYNC_EVERY * Pn;
      (void)P;
    }
    ms_ticks = stub_timer3.CC[0] / 1000u;
    link_poll();
    cycles++; storm_cycle++;
    if (verbose && (stub_timer3.CC[0] - t0) / 100000u != last_report) {
      last_report = (stub_timer3.CC[0] - t0) / 100000u;
      printf("    %4u ms: %s, shared %u us x %u, follower restarts +%u, its JOINs %u (leader heard %u), windows %u heard %u\n",
             last_report * 100u, sy_mode == SY_FOLLOW ? "following" : sy_mode == SY_LEAD ? "leading" : "alone",
             sy_slot8 * 8u, sy_n, sy_behind - b_last, storm_joins, storm_heard, sy_win - win0, sy_win_ok - ok0);
      b_last = sy_behind;
    }
  }
  air_tracker_poll = NULL; observe_air_join = NULL;
  if (verbose && leader_learns) printf("    leader learnt the count at %u ms\n", learned_at);
  air_sibling_tx = 0; storm_air = 0;
  (void)cycles;
  return sy_behind - behind0;
}
static void test_sync_storm(int verbose)
{
  if (verbose) printf("follower with 8 devices, leader announcing 472 us x 1, leader never learns (1 s):\n");
  const unsigned a = storm_run(8, 1, 0, 1000, verbose);
  if (verbose) printf("same, leader takes the follower's count from its JOIN (1 s):\n");
  const unsigned b = storm_run(8, 1, 1, 1000, verbose);
  if (verbose) printf("both on the air, each hears the other only inside its own listens (5 s):\n");
  const unsigned d = storm_run(8, 1, 2, 5000, verbose);
  const unsigned c = storm_run(8, 8, 0, 1000, 0);
  CHECK(a < 10, "a follower with more devices than the leader's count restarted %u times in 1 s", a);
  CHECK(b < 10, "until the leader took the follower's count: %u restarts in 1 s", b);
  CHECK(d < 10, "on the air: %u restarts in 5 s", d);
  CHECK(c < 10, "control: %u restarts in 1 s", c);
  {                                                       /* polled in turn: every device, none left for long */
    storm_run(8, 1, 0, 300, 0);
    unsigned worst = 0, least = ~0u;
    for (int i = 0; i < 8; i++) { if (storm_gap[i] > worst) worst = storm_gap[i]; if (storm_polled[i] < least) least = storm_polled[i]; }
    CHECK(least > 0 && worst <= 8, "with 1 of 8 polled a cycle: every device in turn (least polled %u, longest gap %u cycles)", least, worst);
    if (verbose) printf("  1 of 8 a cycle: least polled %u, longest gap %u cycles, short cycles %u\n", least, worst, sy_trims);
  }
  printf("  in step with more devices than the shared count: %u / %u / %u restarts (no learning / learning / on the air), control %u\n", a, b, d, c);
}
static int run_storm(void)
{
  test_sync_storm(1);
  printf("hop_test storm: %d checks, %d failed\n", checks, fails);
  return fails != 0;
}

int main(int argc, char **argv)
{
  if (argc > 1 && !strcmp(argv[1], "storm")) return run_storm();
  test_master_equal(0, 20000);
  test_master_equal(1, 20000);
  printf("  all 16: 2 x 20000 rounds against master's rule\n");
  test_home_random(0x00FF, 5000);
  test_home_random(0xFF00, 5000);
  test_home_random(0x5555, 2000);
  test_home_random(0x7FFF, 2000);
  test_home_random(0x001F, 3000);   /* the three-dongle split: 5 + 5 + 6 */
  test_home_random(0x03E0, 3000);
  test_home_random(0xFC00, 3000);
  test_home_random(0x000F, 3000);   /* the four-dongle split: 4 each */
  test_home_random(0xF000, 3000);
  test_fixed();
  test_wifi_band();
  test_pair_import();
  test_pair_list();
  test_tuning();
  test_repeater_mode();
  test_repeater_target();
  test_sync_cycle();
  test_sync_missed_period();
  test_sync_follower_rank();
  test_sync_eight();
  test_neko_repeater_default();
  test_link_keys();
  test_repeater_controls(0);
  test_repeater_controls(1);
  test_repeater_controls(3);
  test_sync_absent_repeaters();
  test_repeater_probe_room();
  test_repeater_probe_sibling();
  test_repeater_mixed_probe(112, 1);
  test_repeater_mixed_probe(120, 0);
  test_repeater_probe_phase();
  test_repeater_late_command();
  test_repeater_cold_command();
  test_repeater_restart();
  test_follower_restart_resume(91, 97, 0, 0);
  test_follower_restart_resume(97, 91, 0, 0);
  /* After three shifted JOIN intervals, the root stays 292/436 us ahead of a spare tail. */
  test_follower_restart_resume(91, 97, 3, 0);
  test_follower_restart_resume(97, 103, 3, 0);
  test_follower_restart_resume(91, 97, 3, 1);
  test_follower_restart_phases();
  test_sibling_turn_recovery();
  test_recovery_listen_room();
  test_coast_rebase(100, 0, 0);
  test_coast_rebase(250, -100, 1);
  test_coast_skipped_slot();
  test_coast_home_change();
  test_coast_lost_resp();
  test_coast_steady();
  radio_step = NULL; run_radio_clock = 0;
  test_current_join_lag();
  test_join_antennas();
  run_radio_clock = 1; test_sync_storm(0); run_radio_clock = 0; radio_step = NULL;
  test_torn_save();                                         /* last: it leaves a list behind */
  printf("hop_test: %d checks, %d failed\n", checks, fails);
  return fails != 0;
}
