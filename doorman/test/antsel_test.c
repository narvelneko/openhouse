/* Host test of the dongle's antenna diversity decisions (doorman/dongle-fw/src/antsel.h, included unchanged): one
 * partner polled against made-up antennas, each with its own loss and RSSI, and the rules checked.
 *   1. Both antennas alike: the preference stays, one poll in explore_n + 1 goes to the other antenna.
 *   2. A miss: the next poll on the other antenna; misses going on alternate the two. A retry that answered holds
 *      the other antenna for hold_n polls, ended by a miss.
 *   3. RSSI: the other antenna 6 dB stronger takes over; 3 dB (under the 4 dB margin) never does.
 *   4. Nothing on B: exploring backs off to ~1 in backoff_n, a miss run tries B every 4th poll (past 255 misses
 *      too); B answering again brings exploring back.
 *   5. Loss: the preferred antenna losing much more moves the preference, and it stays (no back and forth).
 *   6. A stronger antenna that loses much more doesn't win on RSSI (the two rules never hand it back and forth).
 *   7. Forced modes: one antenna only, counters still counted.
 *   8. A link dead on A and alive on B is found on B at once, and B becomes the preference.
 *   9. Burst fades, independent on the two antennas (good 1 % / bad 80 % loss, bad ~9 % of the time in runs of ~10
 *      polls): auto loses clearly less than one antenna alone, and the preference rarely moves.
 *   antsel_test         exit status 0 when every check passed */
#include <stdio.h>
#include <string.h>
#include "antsel.h"

static int checks, failed;
#define CHECK(c, ...) do { checks++; if (!(c)) { failed++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#ifndef SEED
#define SEED 12345
#endif
static uint32_t rng = SEED;
static uint32_t rnd(uint32_t n) { rng = rng * 1664525u + 1013904223u; return (rng >> 8) % n; }

/* An antenna as the partner hears it: loss in per mille, RSSI in -dBm with +-jitter. */
typedef struct { unsigned loss_pm, dbm, jitter; } ant_t;
typedef struct { unsigned polls[2], why[5]; } run_t;
static int exchange(antsel_slot_t *s, const antsel_params_t *p, const ant_t *ab, run_t *r)
{
  const uint8_t a = antsel_pick(s, p);
  const ant_t *x = &ab[a];
  const int ok = rnd(1000) >= x->loss_pm;
  const uint8_t rssi = (uint8_t)(x->dbm + (x->jitter ? rnd(2 * x->jitter + 1) : 0) - x->jitter);
  antsel_done(s, p, ok, ok ? rssi : 0);
  if (r) { r->polls[a]++; r->why[s->why]++; }
  return ok;
}
static void fresh(antsel_slot_t *s) { memset(s, 0, sizeof *s); antsel_reset(s); }
static void run(antsel_slot_t *s, const antsel_params_t *p, const ant_t *ab, int n, run_t *r)
{
  for (int k = 0; k < n; k++) exchange(s, p, ab, r);
}

int main(void)
{
  const antsel_params_t P = ANTSEL_PARAMS_DEFAULT;
  antsel_slot_t s;

  { /* 1 */
    fresh(&s);
    const ant_t ab[2] = { { 0, 50, 1 }, { 0, 50, 1 } };
    run_t r = { 0 };
    run(&s, &P, ab, 21000, &r);
    CHECK(s.pref == ANTSEL_A && s.switches == 0, "alike: pref %u switches %u", s.pref, s.switches);
    CHECK(r.polls[1] >= 990 && r.polls[1] <= 1010, "alike: %u of 21000 on B, want ~1000", r.polls[1]);
    CHECK(r.why[ANTSEL_WHY_EXPLORE] == r.polls[1] && r.why[ANTSEL_WHY_RETRY] == 0, "alike: only explores on B");
  }
  { /* 2 */
    fresh(&s);
    antsel_pick(&s, &P); antsel_done(&s, &P, 1, 50);
    CHECK(antsel_pick(&s, &P) == ANTSEL_A, "answered: stays on A");
    antsel_done(&s, &P, 0, 0);
    uint8_t a = antsel_pick(&s, &P);
    CHECK(a == ANTSEL_B && s.why == ANTSEL_WHY_RETRY, "after a miss on A: B (got %u, why %u)", a, s.why);
    antsel_done(&s, &P, 0, 0);
    uint8_t seq[6];
    for (int k = 0; k < 6; k++) { seq[k] = antsel_pick(&s, &P); antsel_done(&s, &P, 0, 0); }
    /* B missed once before (other_fail 1); it backs off at fail_max 3, so the first misses alternate */
    CHECK(seq[0] == ANTSEL_A && seq[1] == ANTSEL_B && seq[2] == ANTSEL_A, "misses alternate: %u %u %u", seq[0], seq[1], seq[2]);
    CHECK(s.retries >= 2 && s.retries_ok == 0, "retries counted: %u", s.retries);
    antsel_pick(&s, &P); antsel_done(&s, &P, 1, 50);
    CHECK(s.miss_run == 0, "an answer ends the run");
    /* a retry that answered: hold_n more polls there, then back to the preferred one */
    fresh(&s);
    antsel_pick(&s, &P); antsel_done(&s, &P, 0, 0);
    CHECK(antsel_pick(&s, &P) == ANTSEL_B, "retry on B"); antsel_done(&s, &P, 1, 50);
    int held = 0;
    while (antsel_pick(&s, &P) == ANTSEL_B && held < 100) { CHECK(s.why == ANTSEL_WHY_HOLD, "held"); held++; antsel_done(&s, &P, 1, 50); }
    CHECK(held == P.hold_n, "held %d polls on B, want %u", held, P.hold_n);
    antsel_done(&s, &P, 1, 50);
    fresh(&s);                                               /* a held poll that misses: straight back */
    antsel_pick(&s, &P); antsel_done(&s, &P, 0, 0); antsel_pick(&s, &P); antsel_done(&s, &P, 1, 50);
    antsel_pick(&s, &P); antsel_done(&s, &P, 0, 0);
    CHECK(antsel_pick(&s, &P) == ANTSEL_A && s.hold == 0, "a held poll missed: back on A");
  }
  { /* 3 */
    fresh(&s);
    const ant_t b6[2] = { { 20, 60, 2 }, { 20, 54, 2 } };
    run(&s, &P, b6, 3000, 0);
    CHECK(s.pref == ANTSEL_B && s.switches == 1, "6 dB: pref %u after %u switches", s.pref, s.switches);
    fresh(&s);
    const ant_t b3[2] = { { 20, 57, 1 }, { 20, 54, 1 } };
    run(&s, &P, b3, 20000, 0);
    CHECK(s.pref == ANTSEL_A && s.switches == 0, "3 dB: pref %u switches %u", s.pref, s.switches);
    /* and a 6 dB difference the other way round once on B: back to A */
    fresh(&s); s.pref = ANTSEL_B; antsel_reset(&s);
    const ant_t a6[2] = { { 20, 50, 2 }, { 20, 56, 2 } };
    run(&s, &P, a6, 3000, 0);
    CHECK(s.pref == ANTSEL_A, "6 dB back to A");
  }
  { /* 4 */
    fresh(&s);
    const ant_t noB[2] = { { 50, 50, 1 }, { 1000, 50, 0 } };
    run(&s, &P, noB, 2000, 0);                               /* settle into the back-off */
    CHECK(antsel_backed_off(&s, &P), "nothing on B: backed off (other_fail %u)", s.other_fail);
    run_t r = { 0 };
    run(&s, &P, noB, 40000, &r);
    const unsigned onB = r.polls[1];
    /* ~2000 misses on A, a quarter of the runs reaching... at most one retry per 4 misses in a run, plus ~1/201 explores */
    CHECK(onB < 40000 / 100, "backed off: %u of 40000 on B, want < 1%%", onB);
    CHECK(r.why[ANTSEL_WHY_EXPLORE] >= 150 && r.why[ANTSEL_WHY_EXPLORE] <= 230, "backed-off explores %u, want ~190", r.why[ANTSEL_WHY_EXPLORE]);
    CHECK(s.pref == ANTSEL_A, "nothing on B: stays on A");
    const ant_t both[2] = { { 50, 50, 1 }, { 50, 50, 1 } };
    run_t r2 = { 0 };
    run(&s, &P, both, 2000, 0);                              /* B answers an explore: back to 1/20 */
    CHECK(!antsel_backed_off(&s, &P), "B back: no longer backed off");
    run(&s, &P, both, 21000, &r2);
    /* B's polls: explores, a retry after each of A's ~1050 misses and the polls held there after it (each restarts
       the explore count); backed off it got ~1 % */
    CHECK(r2.polls[1] >= 1400, "B back: %u of 21000 on B, want > 1400", r2.polls[1]);
    /* backed off, a dead run: B every 4th miss */
    fresh(&s); s.other_fail = 3; s.since_other = 0;
    uint8_t seq[8];
    for (int k = 0; k < 9; k++) { const uint8_t a = antsel_pick(&s, &P); if (k) seq[k - 1] = a; antsel_done(&s, &P, 0, 0); }
    CHECK(seq[0] == ANTSEL_A && seq[1] == ANTSEL_A && seq[2] == ANTSEL_A && seq[3] == ANTSEL_B && seq[4] == ANTSEL_A &&
          seq[7] == ANTSEL_B, "backed-off dead run: %u%u%u%u%u%u%u%u", seq[0], seq[1], seq[2], seq[3], seq[4], seq[5], seq[6], seq[7]);
    /* and past 255 misses (miss_run can't count on): still B every 4th */
    for (int k = 0; k < 300; k++) { antsel_pick(&s, &P); antsel_done(&s, &P, 0, 0); }
    unsigned late = 0;
    for (int k = 0; k < 40; k++) { late += antsel_pick(&s, &P) == ANTSEL_B; antsel_done(&s, &P, 0, 0); }
    CHECK(late == 10, "backed-off dead run past 255 misses: %u of 40 on B, want 10", late);
  }
  { /* 5 */
    fresh(&s);
    const ant_t lossA[2] = { { 600, 50, 1 }, { 50, 50, 1 } };
    run(&s, &P, lossA, 3000, 0);
    CHECK(s.pref == ANTSEL_B, "A loses 60 %%, B 5 %%: pref %u", s.pref);
    const unsigned sw = s.switches;
    run(&s, &P, lossA, 50000, 0);
    CHECK(s.pref == ANTSEL_B && s.switches == sw, "stays on B: %u switches more", s.switches - sw);
    fresh(&s);
    const ant_t close_[2] = { { 100, 50, 1 }, { 50, 50, 1 } };   /* 10 vs 5 %: under the 25 point margin */
    run(&s, &P, close_, 30000, 0);
    CHECK(s.switches == 0, "10 %% vs 5 %%: %u switches", s.switches);
  }
  { /* 6 */
    fresh(&s);
    const ant_t lossy_strong[2] = { { 100, 56, 1 }, { 700, 48, 1 } };   /* B 8 dB stronger, loses 70 % */
    run(&s, &P, lossy_strong, 50000, 0);
    CHECK(s.pref == ANTSEL_A && s.switches == 0, "strong but lossy B: pref %u switches %u", s.pref, s.switches);
  }
  { /* 7 */
    fresh(&s);
    antsel_params_t pb = P; pb.mode = ANTSEL_ONLY_B;
    const ant_t ab[2] = { { 0, 40, 0 }, { 300, 70, 0 } };
    run_t r = { 0 };
    run(&s, &pb, ab, 5000, &r);
    CHECK(r.polls[0] == 0 && r.polls[1] == 5000 && r.why[ANTSEL_WHY_FORCED] == 5000, "B only: %u on A", r.polls[0]);
    CHECK(s.polls[1] == 5000 && s.answers[1] > 3300 && s.answers[1] < 3700 && s.switches == 0, "B only: counted %u/%u",
          s.answers[1], s.polls[1]);
    CHECK(antsel_pref(&s, &pb) == ANTSEL_B, "B only: pref for unanswered exchanges");
    antsel_params_t pa = P; pa.mode = ANTSEL_ONLY_A;
    run_t r2 = { 0 };
    run(&s, &pa, ab, 1000, &r2);
    CHECK(r2.polls[1] == 0, "A only: %u on B", r2.polls[1]);
    antsel_clear_counts(&s);
    CHECK(!s.polls[0] && !s.polls[1] && !s.answers[1] && !s.retries, "counts cleared");
  }
  { /* 8 */
    fresh(&s);
    const ant_t good[2] = { { 20, 50, 1 }, { 20, 52, 1 } };
    run(&s, &P, good, 2000, 0);
    const ant_t deadA[2] = { { 1000, 50, 0 }, { 20, 52, 1 } };
    int first_ok = -1;
    for (int k = 0; k < 4000; k++) if (exchange(&s, &P, deadA, 0) && first_ok < 0) first_ok = k;
    CHECK(first_ok >= 0 && first_ok <= 3, "dead on A: answered on B after %d polls", first_ok);
    CHECK(s.pref == ANTSEL_B, "dead on A: pref moved to B");
  }
  { /* 9 */
    unsigned lost[2] = { 0, 0 }, switches = 0;              /* [0] auto, [1] A only */
    const int n = 200000;
    for (int m = 0; m < 2; m++) {
      antsel_params_t pm = P; pm.mode = m ? ANTSEL_ONLY_A : ANTSEL_AUTO;
      fresh(&s);
      int bad[2] = { 0, 0 };
      for (int k = 0; k < n; k++) {
        for (int a = 0; a < 2; a++) bad[a] = bad[a] ? rnd(1000) >= 100 : rnd(1000) < 10;   /* runs of ~10, ~9 % */
        const uint8_t a = antsel_pick(&s, &pm);
        const int ok = rnd(1000) >= (bad[a] ? 800u : 10u);
        antsel_done(&s, &pm, ok, ok ? (uint8_t)(bad[a] ? 70 : 50) : 0);
        lost[m] += !ok;
      }
      if (!m) switches = s.switches;
    }
    printf("  burst fades: auto %.2f %% lost (%u preference changes in %d polls), A only %.2f %%\n",
           100.0 * lost[0] / n, switches, n, 100.0 * lost[1] / n);
    CHECK(lost[0] * 10u < lost[1] * 6u, "burst fades: auto %u lost vs A only %u, want < 60 %%", lost[0], lost[1]);
    CHECK(switches < n / 1000u, "burst fades: %u preference changes", switches);
  }
  printf("antsel_test: %d checks, %d failed\n", checks, failed);
  return failed != 0;
}
