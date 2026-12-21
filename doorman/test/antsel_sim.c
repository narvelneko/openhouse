/* Monte Carlo of the dongle's antenna diversity (doorman/dongle-fw/src/antsel.h, included unchanged) against a
 * channel model, to see whether its defaults are reasonable before boards exist. What decides it is the one thing
 * doormandongle docs/ANTENNAS.md §6 names: how often a tracker loses several cycles in a row, not the average RSSI.
 * A model, not the firmware: one POLL per tracker per cycle (200 cycles/s), optionally the same cycle's re-poll
 * (cmd 0x2F) of a missed one ~2 ms later on the same channel, and every strategy run against the very same channel
 * (common random numbers), so the differences between them are the strategies' own.
 *
 * The channel, per tracker and antenna, in dB on top of a mean RSSI:
 *   - shadowing: a log-normal walk (Ornstein-Uhlenbeck in dB, sigma SH_DB, ~SH_TAU), partly shared by the two
 *     antennas (correlation sh_rho: the tracker moving away moves away from both);
 *   - fast fading: Rayleigh, as two halves of the complex gain: one that moves with the body (Doppler, ~FF_TAU)
 *     and one redrawn every cycle (the cycle hops to another channel; frequency-selective), independent on the
 *     two antennas (a few centimetres apart). A re-poll is on the same channel 2 ms later: nearly the same fade;
 *   - body blocking: events of 15-30 dB for 0.2-2 s, ~BLK_RATE per second, on both antennas (probability blk_both)
 *     or on one;
 *   - answered when above -90 dBm (a logistic 1 dB wide around it); "B disconnected": B at -100 dBm, never.
 * Strategies: A only, B only (antsel's forced modes), auto (ANTSEL_PARAMS_DEFAULT and a sweep of hyst_db and
 * explore_n), and an oracle that knows each exchange's better antenna (the bound for any selection rule).
 *   antsel_sim [SECS [TRACKERS [SEED]]]     (180 s, 6 trackers, seed 1) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "antsel.h"

#define CYCLE_S   0.005                /* 200 cycles/s */
#define REPOLL_S  0.002                /* a re-poll ~2 ms after its POLL, same channel */
#define SENS_DBM  (-90.0)
#define SLOPE_DB  1.0
#define SH_DB     4.0
#define SH_TAU    2.0
#define FF_TAU    0.040                /* ~1 m/s at 2.4 GHz: Doppler ~8 Hz */
#define FF_HOP    0.5                  /* share of the fading power redrawn by each hop */
#define BLK_RATE  0.05
#define MAX_TRK   16

static uint64_t rs;
static double urand(void)
{
  rs ^= rs >> 12; rs ^= rs << 25; rs ^= rs >> 27;
  return ((rs * 2685821657736338717ull) >> 11) * (1.0 / 9007199254740992.0);
}
static double gauss(void)
{
  double u = urand(); if (u < 1e-300) u = 1e-300;
  return sqrt(-2.0 * log(u)) * cos(6.283185307179586 * urand());
}

typedef struct {
  const char *name, *note;
  double mean_spread;                  /* tracker k's A mean: -64 - mean_spread * k / (n - 1) dBm */
  double b_off;                        /* B's mean minus A's, +-b_off (alternating sign, growing with k) */
  double sh_rho, blk_both;
  int b_dead;
} scen_t;

typedef struct {
  double meanA, meanB, sh_c, sh_i[2];  /* shadowing: common and own (unit OU processes) */
  double ht[2][2], hf[2][2];           /* fading: time part, hop part (re, im), unit power each */
  double blk[2], blk_end;
} chan_t;

/* One exchange's view of the channel: RSSI and the uniform that decides it on each antenna. */
typedef struct { double dbm[2], u[2]; } look_t;

static void ou(double *x, double dt, double tau) { const double r = exp(-dt / tau); *x = r * *x + sqrt(1 - r * r) * gauss(); }
static void ar(double h[2], double dt, double tau)
{
  const double r = exp(-dt / tau), q = sqrt((1 - r * r) / 2);
  h[0] = r * h[0] + q * gauss(); h[1] = r * h[1] + q * gauss();
}
static void look(const chan_t *c, const scen_t *sc, look_t *l)
{
  for (int a = 0; a < 2; a++) {
    const double sh = SH_DB * (sqrt(sc->sh_rho) * c->sh_c + sqrt(1 - sc->sh_rho) * c->sh_i[a]);
    const double re = sqrt(1 - FF_HOP) * c->ht[a][0] + sqrt(FF_HOP) * c->hf[a][0];
    const double im = sqrt(1 - FF_HOP) * c->ht[a][1] + sqrt(FF_HOP) * c->hf[a][1];
    const double p = re * re + im * im;
    l->dbm[a] = (a ? c->meanB : c->meanA) + sh - c->blk[a] + 10 * log10(p > 1e-12 ? p : 1e-12);
    l->u[a] = urand();
  }
  if (sc->b_dead) l->dbm[1] = -100;
}
static int heard(const look_t *l, int a)
{
  if (l->dbm[a] < SENS_DBM - 8) return 0;
  return l->u[a] < 1 / (1 + exp(-(l->dbm[a] - SENS_DBM) / SLOPE_DB));
}
static uint8_t rssi_of(const look_t *l, int a)
{
  const long v = lround(-l->dbm[a]);
  return (uint8_t)(v < 1 ? 1 : v > 127 ? 127 : v);
}

enum { K_ANTSEL, K_ORACLE };
typedef struct { const char *name; int kind; antsel_params_t p; } strat_t;
typedef struct {
  antsel_slot_t s[MAX_TRK];
  int run[MAX_TRK];
  long cycles, lost, runs3, runs10, runs40, maxrun, polls, pollsB, switches, repolls, repolls_ok;
} res_t;

static void close_run(res_t *r, int k)
{
  const int n = r->run[k];
  if (n >= 3) r->runs3++;
  if (n >= 10) r->runs10++;
  if (n >= 40) r->runs40++;
  if (n > r->maxrun) r->maxrun = n;
  r->run[k] = 0;
}
/* One exchange of strategy st with tracker k: answered or not. */
static int exch(const strat_t *st, res_t *r, int k, const look_t *l)
{
  int a, ok;
  if (st->kind == K_ORACLE) {
    a = heard(l, 0) ? 0 : heard(l, 1) ? 1 : l->dbm[1] > l->dbm[0];
    ok = heard(l, a);
  } else {
    a = antsel_pick(&r->s[k], &st->p);
    ok = heard(l, a);
    antsel_done(&r->s[k], &st->p, ok, ok ? rssi_of(l, a) : 0);
  }
  r->polls++; r->pollsB += a;
  return ok;
}

static void simulate(const scen_t *sc, const strat_t *st, int ns, res_t *res, double secs, int ntrk, unsigned seed,
                     int repoll)
{
  chan_t ch[MAX_TRK];
  rs = 0x9E3779B97F4A7C15ull ^ ((uint64_t)seed << 20);
  for (int i = 0; i < ntrk; i++) {
    chan_t *c = &ch[i];
    memset(c, 0, sizeof *c);
    c->meanA = -64 - sc->mean_spread * i / (ntrk > 1 ? ntrk - 1 : 1);
    c->meanB = c->meanA + (i & 1 ? -1 : 1) * sc->b_off * (i + 1) / ntrk;
    c->sh_c = gauss(); c->sh_i[0] = gauss(); c->sh_i[1] = gauss();
    for (int a = 0; a < 2; a++)
      for (int z = 0; z < 2; z++) { c->ht[a][z] = gauss() / sqrt(2); c->hf[a][z] = gauss() / sqrt(2); }
  }
  memset(res, 0, sizeof *res * (size_t)ns);
  for (int j = 0; j < ns; j++) for (int i = 0; i < ntrk; i++) antsel_reset(&res[j].s[i]);
  const long cycles = lround(secs / CYCLE_S);
  for (long n = 0; n < cycles; n++) {
    const double t = n * CYCLE_S;
    for (int i = 0; i < ntrk; i++) {
      chan_t *c = &ch[i];
      look_t l0, l1;
      for (int a = 0; a < 2; a++)                                 /* this cycle's hop: a new channel */
        for (int z = 0; z < 2; z++) c->hf[a][z] = gauss() / sqrt(2);
      look(c, sc, &l0);
      for (int a = 0; a < 2; a++) ar(c->ht[a], REPOLL_S, FF_TAU);  /* the re-poll: same channel, 2 ms on */
      look(c, sc, &l1);
      for (int a = 0; a < 2; a++) ar(c->ht[a], CYCLE_S - REPOLL_S, FF_TAU);
      ou(&c->sh_c, CYCLE_S, SH_TAU); ou(&c->sh_i[0], CYCLE_S, SH_TAU); ou(&c->sh_i[1], CYCLE_S, SH_TAU);
      if (t >= c->blk_end) {
        c->blk[0] = c->blk[1] = 0;
        if (urand() < BLK_RATE * CYCLE_S) {
          const double d = 15 + 15 * urand();
          c->blk_end = t + 0.2 + 1.8 * urand();
          if (urand() < sc->blk_both) { c->blk[0] = d; c->blk[1] = d + 6 * (urand() - 0.5); }
          else c->blk[urand() < 0.5] = d;
        }
      }
      for (int j = 0; j < ns; j++) {
        res_t *r = &res[j];
        int ok = exch(&st[j], r, i, &l0);
        if (!ok && repoll) { r->repolls++; ok = exch(&st[j], r, i, &l1); r->repolls_ok += ok; }
        r->cycles++;
        if (ok) close_run(r, i);
        else { r->lost++; r->run[i]++; }
      }
    }
  }
  for (int j = 0; j < ns; j++) {
    for (int i = 0; i < ntrk; i++) { close_run(&res[j], i); res[j].switches += res[j].s[i].switches; }
  }
}

static void row(const char *name, const res_t *r, double trk_min)
{
  printf("  %-24s %6.2f %8.2f %8.2f %8.3f %6ld %7.2f %6.1f\n", name, 100.0 * r->lost / r->cycles, r->runs3 / trk_min,
         r->runs10 / trk_min, r->runs40 / trk_min, r->maxrun, r->switches / trk_min, 100.0 * r->pollsB / r->polls);
}

int main(int argc, char **argv)
{
  const double secs = argc > 1 ? atof(argv[1]) : 180;
  int ntrk = argc > 2 ? atoi(argv[2]) : 6;
  const unsigned seed = argc > 3 ? (unsigned)atoi(argv[3]) : 1;
  if (ntrk < 1) ntrk = 1;
  if (ntrk > MAX_TRK) ntrk = MAX_TRK;
  const scen_t scen[] = {
    { "one spot", "crossed dipoles together: similar means, shadowing and blocking mostly shared", 12, 2, 0.8, 0.7, 0 },
    { "opposite corners", "antennas apart: means up to 10 dB apart, shadowing and blocking mostly not shared", 12, 10,
      0.2, 0.15, 0 },
    { "B disconnected", "nothing on J3: B at -100 dBm", 12, 0, 0.8, 0.7, 1 },
  };
  const int hy[] = { 2, 3, 4, 6 }, ex[] = { 10, 20, 50 };
  enum { NBASE = 6, NSW = 12 };
  static strat_t st[NBASE + NSW];
  static char names[NSW][32];
  const antsel_params_t def = ANTSEL_PARAMS_DEFAULT;
  st[0] = (strat_t){ "A only", K_ANTSEL, def }; st[0].p.mode = ANTSEL_ONLY_A;
  st[1] = (strat_t){ "B only", K_ANTSEL, def }; st[1].p.mode = ANTSEL_ONLY_B;
  st[2] = (strat_t){ "auto (defaults)", K_ANTSEL, def };
  st[3] = (strat_t){ "auto, hold 0", K_ANTSEL, def }; st[3].p.hold_n = 0;
  st[4] = (strat_t){ "auto, no explore", K_ANTSEL, def }; st[4].p.explore_n = 0; st[4].p.backoff_n = 0;
  st[5] = (strat_t){ "oracle", K_ORACLE, def };
  for (int h = 0; h < 4; h++)
    for (int e = 0; e < 3; e++) {
      const int j = h * 3 + e;
      snprintf(names[j], sizeof names[j], "hyst %d explore %d", hy[h], ex[e]);
      st[NBASE + j] = (strat_t){ names[j], K_ANTSEL, def };
      st[NBASE + j].p.hyst_db = (uint8_t)hy[h]; st[NBASE + j].p.explore_n = (uint8_t)ex[e];
    }
  static res_t res[NBASE + NSW];
  const double trk_min = secs * ntrk / 60.0;
  printf("antsel_sim: %d trackers x %.0f s at 200 cycles/s, seed %u; defaults hyst %u explore %u backoff %u fails %u "
         "loss %u%% samples %u hold %u\n", ntrk, secs, seed, def.hyst_db, def.explore_n, def.backoff_n, def.fail_max,
         def.loss_pct, def.min_samples, def.hold_n);
  printf("Columns: cycles lost %%, loss runs of >= 3 / >= 10 / >= 40 cycles (15 / 50 / 200 ms) per tracker-minute, the\n"
         "longest run, preference changes per tracker-minute, polls on B %%.\n");
  for (unsigned s = 0; s < sizeof scen / sizeof scen[0]; s++)
    for (int rp = 0; rp < 2; rp++) {
      simulate(&scen[s], st, NBASE + NSW, res, secs, ntrk, seed * 7919u + s, rp);
      printf("\n== %s, re-poll %s (%s)\n", scen[s].name, rp ? "on (cmd 0x2F 1)" : "off", scen[s].note);
      printf("  %-24s %6s %8s %8s %8s %6s %7s %6s\n", "strategy", "lost%", ">=3/min", ">=10/min", ">=40/min", "max",
             "sw/min", "B%");
      for (int j = 0; j < NBASE; j++) row(st[j].name, &res[j], trk_min);
      if (rp) {
        printf("  re-polls answered: A only %.1f %%, auto %.1f %%, oracle %.1f %%\n",
               100.0 * res[0].repolls_ok / (res[0].repolls ? res[0].repolls : 1),
               100.0 * res[2].repolls_ok / (res[2].repolls ? res[2].repolls : 1),
               100.0 * res[5].repolls_ok / (res[5].repolls ? res[5].repolls : 1));
        continue;
      }
      printf("  sweep (auto):\n");
      for (int j = NBASE; j < NBASE + NSW; j++) row(st[j].name, &res[j], trk_min);
    }
  return 0;
}
