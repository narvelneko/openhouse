/* Antenna diversity: which of a board's two antennas each exchange uses (the Doorman Dongle: a PE4259 switch between
 * antenna A, J2, and antenna B, J3; board field "antsw", BOARD_HAS_ANTSW). Only the decisions live here: no registers,
 * no globals, nothing but <stdint.h>, so a host simulator can include this file unchanged. link.c owns the switch pin
 * and calls in around every exchange whose answer it waits for:
 *     a = antsel_pick(&st, &params);      switch to a, then send the POLL and receive its answer on it
 *     antsel_done(&st, &params, answered, rssi);
 * One antsel_slot_t per partner: each device slot and each repeater (on a main), the main (on a repeater).
 *
 * Fades on two antennas a few centimetres apart are mostly independent, so most of the gain is in trying the other
 * antenna right after a miss; the rest is in keeping each partner on the antenna that hears it best. Auto mode:
 *   1. Poll on the preferred antenna.
 *   2. After a miss the next poll goes to the antenna that didn't just miss: one try on the other one, back to the
 *      preferred one if that misses too, and alternating while the misses go on, so a link that died on one antenna
 *      is found on the other. A retry that answered keeps the partner on that antenna for hold_n more polls: a fade
 *      lasts several polls, and going straight back into it lost every other poll of it (doorman/test/antsel_test.c,
 *      burst fades: 5.6 % lost with no hold, 3.7 % with 4, 8.2 % on one antenna). While the other antenna is backed
 *      off (5) a miss run tries it only every ANTSEL_DEAD_EVERY-th poll: without that, a board with nothing on B lost
 *      one more poll after every miss. A run longer than 255 polls (1.3 s) keeps doing so: miss_run stopping at
 *      255, no multiple of 4, would never try the other antenna again until the partner rejoined.
 *   3. The preference moves only when the other antenna is clearly better (at least ANTSEL_LOSS_MIN polls on each):
 *      - it misses loss_pct points less often (each antenna over its own last ~64 polls), or
 *      - its smoothed RSSI is stronger by hyst_db or more (min_samples answers on both, neither stale), and it
 *        doesn't miss loss_pct points more often (else the two rules would hand a partner back and forth).
 *   4. Explore: after explore_n polls in a row on the preferred antenna, all answered, one on the other, so its
 *      RSSI and loss stay current.
 *   5. Back-off: fail_max polls in a row missed on the other antenna (nothing connected there, or it's blocked)
 *      stretch the exploring to every backoff_n polls, until it answers again.
 * Modes ONLY_A / ONLY_B poll on that antenna alone (doormandongle docs/ANTENNAS.md §6: A-only, B-only, auto); the
 * counters go on counting, so one read per mode gives the test its numbers.
 * Its retry picks the other antenna on the next poll of that partner: the next cycle, or the same one when the dongle
 * re-polls (cmd 0x2F). The loss of the non-preferred antenna is measured mostly in fades (its retries come right after
 * a miss), so it reads worse than it is: that only makes a loss-driven switch more careful. */
#pragma once
#include <stdint.h>

#define ANTSEL_A 0u
#define ANTSEL_B 1u
enum { ANTSEL_AUTO = 0, ANTSEL_ONLY_A = 1, ANTSEL_ONLY_B = 2 };
/* Why the last pick was made (antsel_slot_t.why). */
enum { ANTSEL_WHY_PREF = 0, ANTSEL_WHY_RETRY = 1, ANTSEL_WHY_EXPLORE = 2, ANTSEL_WHY_FORCED = 3, ANTSEL_WHY_HOLD = 4 };
#define ANTSEL_DEAD_EVERY 4u           /* backed off: a miss run tries the other antenna every 4th poll */
#define ANTSEL_LOSS_MIN   16u          /* polls in both loss filters before the preference can move */
#define ANTSEL_RSSI_N     16           /* the RSSI filter: 1/16 (as link.c's rssi_d16) */
#define ANTSEL_LOSS_N     64           /* the loss filter: 1/64. Over 16 polls one short fade on the preferred antenna
                                          (a few misses, each retried on the other) read as a 25-point gap */

typedef struct {
  uint8_t mode;                        /* ANTSEL_AUTO, ANTSEL_ONLY_A, ANTSEL_ONLY_B */
  uint8_t hyst_db;                     /* RSSI margin for a switch, dB */
  uint8_t explore_n;                   /* one poll on the other antenna after this many on the preferred one (0: never) */
  uint8_t backoff_n;                   /* the same while the other antenna is backed off (0: never) */
  uint8_t fail_max;                    /* misses in a row on the other antenna that back it off (0: never backs off) */
  uint8_t loss_pct;                    /* loss margin for a switch, percentage points (1-100; 100: loss never switches) */
  uint8_t min_samples;                 /* answers in each RSSI filter before RSSI can move the preference */
  uint8_t hold_n;                      /* polls kept on the other antenna after a retry there answered (0: none) */
} antsel_params_t;
#define ANTSEL_PARAMS_DEFAULT { ANTSEL_AUTO, 4, 20, 200, 3, 25, 4, 4 }

typedef struct {
  /* decisions: antsel_reset clears these and keeps pref */
  uint8_t pref;                        /* the preferred antenna */
  uint8_t last, why;                   /* the last pick and why (ANTSEL_WHY_*): antsel_done counts it */
  uint8_t miss_run;                    /* polls missed in a row, either antenna; past 255 it cycles through the
                                          last ANTSEL_DEAD_EVERY values, so a backed-off retry still comes round */
  uint8_t since_other;                 /* polls on the preferred antenna since the other one was used (saturates) */
  uint8_t other_fail;                  /* polls on the non-preferred antenna missed in a row (saturates) */
  uint8_t hold;                        /* polls still to stay on the other antenna (rule 2) */
  uint8_t age[2];                      /* polls since that antenna last answered; 255: long ago or never */
  uint8_t samples[2];                  /* answers in its RSSI filter (saturates) */
  uint8_t tried[2];                    /* polls in its loss filter (saturates) */
  uint16_t rssi16[2];                  /* -dBm x16, smoothed (antsel_avg, ANTSEL_RSSI_N); 0: none */
  uint16_t loss[2];                    /* share of its recent polls missed, 4096 = all (antsel_avg, ANTSEL_LOSS_N) */
  /* counters: antsel_reset keeps them, antsel_clear_counts clears them */
  uint16_t switches;                   /* preference changes (saturates) */
  uint32_t polls[2], answers[2];       /* per antenna */
  uint32_t retries, retries_ok;        /* polls on the other antenna right after a miss, and those answered */
} antsel_slot_t;

/* The antenna a forced mode uses, or -1 in auto. */
static inline int antsel_forced(const antsel_params_t *p)
{
  return p->mode == ANTSEL_ONLY_A ? (int)ANTSEL_A : p->mode == ANTSEL_ONLY_B ? (int)ANTSEL_B : -1;
}
/* The antenna for an exchange nobody answers to an antenna (a beacon, a listen): a forced mode's, else the two
   in turn. tog is the antenna that kind of exchange used last; each kind needs its own: with one shared, an even
   number of the others between two of one kind (a JOIN beacon and 3 sync listens a period) puts it on the same
   antenna every time. */
static inline uint8_t antsel_turn(const antsel_params_t *p, uint8_t *tog)
{
  const int f = antsel_forced(p);
  return f >= 0 ? (uint8_t)f : (*tog ^= 1u);
}
/* The antenna to use for an exchange whose answer isn't waited for (nothing to learn from): no state changes. */
static inline uint8_t antsel_pref(const antsel_slot_t *s, const antsel_params_t *p)
{
  const int f = antsel_forced(p);
  return f >= 0 ? (uint8_t)f : s->pref;
}
static inline int antsel_backed_off(const antsel_slot_t *s, const antsel_params_t *p)
{
  return p->fail_max && s->other_fail >= p->fail_max;
}
/* A new partner on the slot (a device joined afresh): what was learnt goes, the preference and counters stay. */
static inline void antsel_reset(antsel_slot_t *s)
{
  s->last = s->pref; s->why = ANTSEL_WHY_PREF;
  s->miss_run = 0; s->since_other = 0; s->other_fail = 0; s->hold = 0;
  for (int a = 0; a < 2; a++) { s->age[a] = 255; s->samples[a] = 0; s->tried[a] = 0; s->rssi16[a] = 0; s->loss[a] = 0; }
}
static inline void antsel_clear_counts(antsel_slot_t *s)
{
  s->switches = 0; s->retries = s->retries_ok = 0;
  for (int a = 0; a < 2; a++) s->polls[a] = s->answers[a] = 0;
}
/* The antenna for the next exchange with this partner. Remembered (last, why) for antsel_done. */
static inline uint8_t antsel_pick(antsel_slot_t *s, const antsel_params_t *p)
{
  const int f = antsel_forced(p);
  const uint8_t o = (uint8_t)(s->pref ^ 1u);
  uint8_t a = s->pref, why = ANTSEL_WHY_PREF;
  if (f >= 0) { a = (uint8_t)f; why = ANTSEL_WHY_FORCED; }
  else if (s->miss_run) {                                   /* rule 2: not the antenna that just missed */
    if (!antsel_backed_off(s, p)) a = (uint8_t)(s->last ^ 1u);
    else if (s->miss_run % ANTSEL_DEAD_EVERY == 0) a = o;
    if (a == o) why = ANTSEL_WHY_RETRY;
  } else if (s->hold) { a = o; why = ANTSEL_WHY_HOLD; s->hold--; }   /* rule 2: the fade likely isn't over */
  else {                                                  /* rule 4 (5: less often while backed off) */
    const uint8_t every = antsel_backed_off(s, p) ? p->backoff_n : p->explore_n;
    if (every && s->since_other >= every) { a = o; why = ANTSEL_WHY_EXPLORE; }
  }
  s->last = a; s->why = why;
  return a;
}
/* Rule 3, after each exchange in auto mode. */
static inline void antsel_judge(antsel_slot_t *s, const antsel_params_t *p)
{
  const uint8_t pf = s->pref, o = (uint8_t)(pf ^ 1u);
  const uint32_t margin = (uint32_t)p->loss_pct * 4096u / 100u;
  const uint8_t need = p->min_samples ? p->min_samples : 1;
  uint32_t fresh = 2u * p->explore_n + 16u;                 /* a filter not updated for longer is stale */
  if (fresh > 254u) fresh = 254u;
  int sw = s->tried[o] >= ANTSEL_LOSS_MIN && s->tried[pf] >= ANTSEL_LOSS_MIN && s->loss[pf] >= s->loss[o] + margin;
  if (!sw && s->samples[o] >= need && s->samples[pf] >= need && s->age[o] <= fresh && s->age[pf] <= fresh &&
      s->tried[o] >= ANTSEL_LOSS_MIN && s->tried[pf] >= ANTSEL_LOSS_MIN &&
      s->rssi16[pf] >= s->rssi16[o] + 16u * p->hyst_db && s->loss[o] < s->loss[pf] + margin) sw = 1;
  if (!sw) return;
  s->pref = o; s->since_other = 0; s->other_fail = 0; s->hold = 0;   /* (the new other one was answering) */
  if (s->switches < 0xFFFFu) s->switches++;
}
/* The filters (RSSI, loss): the mean of their first n inputs, then 1/n of each new one, so the first few samples
   count alike instead of the first one weighing most. had: inputs so far (saturating). */
static inline uint16_t antsel_avg(uint16_t v, int32_t x, uint8_t had, int32_t n)
{
  const int32_t k = had < n - 1 ? (int32_t)had + 1 : n;
  return (uint16_t)((int32_t)v + (x - (int32_t)v) / k);
}
/* The end of the exchange antsel_pick chose the antenna for: answered with a valid packet, rssi its -dBm (0: not
   known). Counts it, updates both antennas' state and, in auto mode, the preference. */
static inline void antsel_done(antsel_slot_t *s, const antsel_params_t *p, int answered, uint8_t rssi)
{
  const uint8_t a = s->last;
  const int stale = s->age[a] == 255;                       /* its RSSI from long ago: start the filter over */
  s->polls[a]++;
  for (int k = 0; k < 2; k++) if (s->age[k] < 255) s->age[k]++;
  s->loss[a] = antsel_avg(s->loss[a], answered ? 0 : 4096, s->tried[a], ANTSEL_LOSS_N);
  if (s->tried[a] < 255) s->tried[a]++;
  if (s->why == ANTSEL_WHY_RETRY) { s->retries++; if (answered) { s->retries_ok++; s->hold = p->hold_n; } }
  if (!answered) s->hold = 0;
  if (answered) {
    s->answers[a]++;
    if (rssi) {
      if (stale) s->samples[a] = 0;
      s->rssi16[a] = antsel_avg(s->rssi16[a], (int32_t)rssi * 16, s->samples[a], ANTSEL_RSSI_N);
      if (s->samples[a] < 255) s->samples[a]++;
    }
    s->age[a] = 0; s->miss_run = 0;
  } else s->miss_run = (uint8_t)(s->miss_run < 255 ? s->miss_run + 1u : 256u - ANTSEL_DEAD_EVERY);
  if (a == s->pref) { if (s->since_other < 255) s->since_other++; }
  else {
    s->since_other = 0;
    s->other_fail = answered ? 0 : (uint8_t)(s->other_fail < 255 ? s->other_fail + 1 : 255);
  }
  if (p->mode == ANTSEL_AUTO) antsel_judge(s, p);
}
