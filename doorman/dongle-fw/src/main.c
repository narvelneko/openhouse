// openhouse nRF52840 dongle, v0: USB command channel, self-update via the UF2 bootloader,
// crash safety, and raw 2 Mbit radio test commands. Same code for both flash variants.
#include <string.h>
#include "tusb.h"
#include "device/dcd.h"      /* the event ids, for tud_event_hook_cb */
#include "dongle.h"
#include "doorman_link.h"
#include "link.h"
#include "banks.h"
#include "target.h"
#include "ohsign.h"
#include "ohsign_key.h"   /* build/, from scripts/ohsign.py: the signing key (none: a test build) */

#ifndef VARIANT_SD
#error "build with -DVARIANT_SD=0 or 1"
#endif
#ifndef USE_WDT
#define USE_WDT 0   /* off by default: a running WDT also keeps running inside the bootloader */
#endif

extern uint32_t __isr_vector[];
#if !BOARD_HAS_LED
/* A board whose LED (if any) isn't known (the Index radio, generic boards): never drive a pin we don't own. */
#define LED_INIT() do {} while (0)
#define LED_ON()   do {} while (0)
#define LED_OFF()  do {} while (0)
#else
#define LED_PIN BOARD_LED_PIN
#define LED_GPIO (BOARD_LED_PORT ? NRF_P1 : NRF_P0)
#define LED_INIT() (LED_GPIO->PIN_CNF[LED_PIN] = 1)
#if BOARD_LED_ACTIVE_LOW
#define LED_ON()  (LED_GPIO->OUTCLR = 1u << LED_PIN)
#define LED_OFF() (LED_GPIO->OUTSET = 1u << LED_PIN)
#else
#define LED_ON()  (LED_GPIO->OUTSET = 1u << LED_PIN)
#define LED_OFF() (LED_GPIO->OUTCLR = 1u << LED_PIN)
#endif
#endif

/* LEDs on PWM0 at 1 kHz, so they can pulse. A first-edge-rising PWM is low for COMP of TOP counts: an active-low
   LED is lit for COMP, an active-high one for TOP - COMP. A board with an RGB LED (the PCA10059 and the Holyiot
   21017, a copy of it) shows everything on it; other boards on their one LED. */
#ifndef BOARD_HAS_WS2812_SPI
#define BOARD_HAS_WS2812_SPI 0
#endif
#ifndef BOARD_RGB_OUTPUTS
#define BOARD_RGB_OUTPUTS 0   /* the board file's led rgb_outputs */
#endif
#define HAVE_RGB (BOARD_HAS_RGB || BOARD_HAS_WS2812_SPI)
#if BOARD_HAS_WS2812_SPI
/* Single WS2812B driven over 4 MHz SPIM2 (one 8-bit SPI frame per WS2812 bit: 0x70 = 1, 0x40 = 0). */
static uint8_t ws_buf[24];
static uint8_t ws_on;
static void led_ws_init(void)
{
  NRF_SPIM2->PSEL.SCK  = BOARD_WS2812_SCK_PIN;
  NRF_SPIM2->PSEL.MOSI = BOARD_WS2812_MOSI_PIN;
  NRF_SPIM2->PSEL.MISO = 0xFFFFFFFFu;
  NRF_SPIM2->CONFIG = 0;
  NRF_SPIM2->FREQUENCY = 0x40000000u;         /* 4 Mbps */
  NRF_SPIM2->ENABLE = 7;
  ws_on = 1;
}
static void led_set(uint8_t r, uint8_t g, uint8_t b)
{
  static uint32_t last = 0xFFFFFFFFu;
  if (!ws_on) led_ws_init();
  /* Scale 0-255 down to 0-31 so a bare WS2812B isn't blinding. */
  const uint32_t grb = ((uint32_t)(g >> 3) << 16) | ((uint32_t)(r >> 3) << 8) | (uint32_t)(b >> 3);
  if (grb == last) return;
  last = grb;
  /* EasyDMA may still be reading ws_buf. Wait here in the main loop, after link_poll(), before
     reusing the buffer. A full 24-byte SPI transfer takes 48 us on the wire at 4 Mbps. */
  while (NRF_SPIM2->EVENTS_STARTED && !NRF_SPIM2->EVENTS_END) {}
  NRF_SPIM2->EVENTS_STARTED = 0;
  NRF_SPIM2->EVENTS_END = 0;
  for (int i = 0; i < 24; i++) ws_buf[i] = ((grb >> (23 - i)) & 1u) ? 0x70u : 0x40u;
  NRF_SPIM2->TXD.PTR = (uint32_t)ws_buf;
  NRF_SPIM2->TXD.MAXCNT = sizeof ws_buf;
  NRF_SPIM2->TASKS_START = 1;
}
#elif BOARD_HAS_LED
#if BOARD_HAS_RGB
static const uint8_t led_pins[3] = { BOARD_RGB_R_PIN, BOARD_RGB_G_PIN, BOARD_RGB_B_PIN };
#define LED_N 3
#else
static const uint8_t led_pins[1] = { BOARD_LED_PORT * 32 + BOARD_LED_PIN };
#define LED_N 1
#endif
#define LED_ACTIVE_LOW BOARD_LED_ACTIVE_LOW
#define RGB_TOP 1000u
static uint16_t led_seq[4];
static uint8_t led_pwm_on;
static void led_pwm_init(void)
{
#if BOARD_RGB_OUTPUTS
  /* The PWM drives only a pin the GPIO has as an output, and the Adafruit bootloader puts every pin back in its
     reset state (an input, disconnected) before it starts the app: only the plain LED's pin (LED_INIT) would be
     one. So each RGB pin: off first (the idle level), then an output, standard drive (the Doorman Dongle's red
     and blue are low-frequency pins; 1 kHz is well inside their 10 kHz). */
  for (int i = 0; i < LED_N; i++) {
    NRF_GPIO_Type *const g = led_pins[i] >= 32 ? NRF_P1 : NRF_P0;
    const uint32_t bit = 1u << (led_pins[i] & 31u);
    if (LED_ACTIVE_LOW) g->OUTSET = bit; else g->OUTCLR = bit;
    g->PIN_CNF[led_pins[i] & 31u] = (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
      (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos) | (GPIO_PIN_CNF_DRIVE_S0S1 << GPIO_PIN_CNF_DRIVE_Pos);
  }
#endif
  for (int i = 0; i < LED_N; i++) NRF_PWM0->PSEL.OUT[i] = led_pins[i];
  for (int i = LED_N; i < 4; i++) NRF_PWM0->PSEL.OUT[i] = 0xFFFFFFFFu;
  NRF_PWM0->MODE = 0; NRF_PWM0->PRESCALER = 4;              /* 1 MHz */
  NRF_PWM0->COUNTERTOP = RGB_TOP;
  NRF_PWM0->DECODER = 2;                                    /* individual: one value per channel */
  NRF_PWM0->LOOP = 0;
  NRF_PWM0->SEQ[0].PTR = (uint32_t)led_seq; NRF_PWM0->SEQ[0].CNT = 4;
  NRF_PWM0->SEQ[0].REFRESH = 0; NRF_PWM0->SEQ[0].ENDDELAY = 0;
  NRF_PWM0->ENABLE = 1;
  led_pwm_on = 1;
}
/* Brightness 0-255 per LED (r, g, b; a one-LED board takes r). Restarts the sequence so the values apply; after
   it the PWM keeps the last ones. */
static void led_set(uint8_t r, uint8_t g, uint8_t b)
{
  static uint8_t last[3] = { 1, 1, 1 };
  if (!led_pwm_on) led_pwm_init();
  const uint8_t v[3] = { r, g, b };
  if (!memcmp(v, last, LED_N)) return;
  memcpy(last, v, 3);
#ifdef BOARD_RGB_SCALE_R
  /* Colour balance (the board file's rgb_scale): one LED's red can be several times brighter than its green and
     blue at the same duty, so each channel's full brightness is scaled down to its percentage. */
  static const uint8_t scale[3] = { BOARD_RGB_SCALE_R, BOARD_RGB_SCALE_G, BOARD_RGB_SCALE_B };
#endif
  for (int i = 0; i < LED_N; i++) {
#ifdef BOARD_RGB_SCALE_R
    const uint16_t c = (uint16_t)(v[i] * scale[i] * RGB_TOP / (255u * 100u));
#else
    const uint16_t c = (uint16_t)(v[i] * RGB_TOP / 255u);
#endif
    led_seq[i] = LED_ACTIVE_LOW ? c : (uint16_t)(RGB_TOP - c);
  }
  NRF_PWM0->TASKS_SEQSTART[0] = 1;
}
#endif
/* A triangle 0-255-0 over period ms: the slow pulse. */
static uint8_t pulse(uint32_t now, uint32_t period) { const uint32_t t = now % period, h = period / 2; return (uint8_t)((t < h ? t : period - t) * 255u / h); }

/* ---------- crash record (survives soft resets; outside the linker's RAM region) ---------- */
typedef struct {
    uint32_t magic, type, pc, lr, psr, cfsr, hfsr, bfar, count, sum;
} crash_rec_t;
#define CRASH_MAGIC 0x43525348u   /* "CRSH" */
#define crash ((volatile crash_rec_t *)CRASH_ADDR)
#define QUICK_CRASH_LIMIT 3       /* this many crashes in a row (each < 10 s uptime) -> UF2 bootloader */

static uint32_t crash_sum(void) {
    uint32_t s = 0x5A5A5A5A;
    const volatile uint32_t *p = &crash->magic;
    for (int i = 0; i < 9; i++) s = (s << 5 | s >> 27) ^ p[i];
    return s;
}
static int crash_valid(void) { return crash->magic == CRASH_MAGIC && crash->sum == crash_sum(); }

/* Nordic DFU boards: GPREGRET 0xB1 asks the bootloader for DFU. Some SDK bootloaders are built without
   that (a Kuroshin dongle's: only pin reset or an invalid app enter DFU). There the app can't help: the
   bootloader ACL-locks the app's flash, and the reset pin (P0.18) can't be driven as a GPIO (bus
   fault). Such a dongle enters DFU only by shorting RESET to GND. */
static void enter_bootloader(uint8_t magic) {
    __disable_irq();
    NRF_POWER->GPREGRET = magic;
    NVIC_SystemReset();
}

/* used: only reached from the fault stubs' asm, which LTO can't see (it dropped them) */
__attribute__((used)) void crash_entry(uint32_t *frame, uint32_t type) {
    uint32_t n = crash_valid() ? crash->count : 0;
    crash->magic = CRASH_MAGIC; crash->type = type;
    crash->pc = frame ? frame[6] : 0; crash->lr = frame ? frame[5] : 0; crash->psr = frame ? frame[7] : 0;
    crash->cfsr = SCB->CFSR; crash->hfsr = SCB->HFSR; crash->bfar = SCB->BFAR;
    crash->count = n + 1;
    crash->sum = crash_sum();
    /* quick-crash counter lives in GPREGRET2 (retained across soft resets, cleared at power-on) */
    uint32_t q = (NRF_POWER->GPREGRET2 & 0xFF) + 1;
    NRF_POWER->GPREGRET2 = q;
    if (q >= QUICK_CRASH_LIMIT) { NRF_POWER->GPREGRET2 = 0; enter_bootloader(GPREGRET_UF2_DFU); }
    __disable_irq();
    NVIC_SystemReset();
}

#define FAULT_STUB(name, code) \
    __attribute__((naked)) void name(void) { \
        __asm volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n movs r1, %0\n b crash_entry" :: "i"(code)); }
FAULT_STUB(HardFault_Handler, 1)
FAULT_STUB(MemoryManagement_Handler, 2)
FAULT_STUB(BusFault_Handler, 3)
FAULT_STUB(UsageFault_Handler, 4)
void WDT_IRQHandler(void) { crash_entry(0, 5); }   /* runs just before a watchdog reset (~2 clocks of 32k) */

/* ---------- time, and the hang detector ---------- */
/* The main loop and usb_service() stamp hb_ms. SysTick runs at the highest priority, so it interrupts
   any code stuck with interrupts on (a radio wait, an ISR): stale for HANG_MS, it records the stuck
   code's pc/lr as a "hang" crash and resets. The boot after that runs in safe mode (no radio), so a
   dongle that hangs stays reachable over USB: its record can be read and it can still be updated. */
#define HANG_MS 2000u
volatile uint32_t ms_ticks;
static volatile uint32_t hb_ms;
static uint8_t safe_mode;
__attribute__((used)) void systick_c(uint32_t *frame)   /* used: called from SysTick_Handler's asm */
{
    ms_ticks++;
    if (ms_ticks - hb_ms > HANG_MS) { hb_ms = ms_ticks; crash_entry(frame, 6); }
}
__attribute__((naked)) void SysTick_Handler(void)
{
    __asm volatile("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n b systick_c");
}
uint32_t board_millis(void) { return ms_ticks; }

/* ---------- USB power events (no SoftDevice is ever enabled, in either variant) ---------- */
extern void tusb_hal_nrf_power_event(uint32_t event);
void POWER_CLOCK_IRQHandler(void) {
    if (NRF_POWER->EVENTS_USBDETECTED) { NRF_POWER->EVENTS_USBDETECTED = 0; tusb_hal_nrf_power_event(0); }
    if (NRF_POWER->EVENTS_USBREMOVED)  { NRF_POWER->EVENTS_USBREMOVED = 0;  tusb_hal_nrf_power_event(1); }
    if (NRF_POWER->EVENTS_USBPWRRDY)   { NRF_POWER->EVENTS_USBPWRRDY = 0;   tusb_hal_nrf_power_event(2); }
}
void USBD_IRQHandler(void) { tud_int_handler(0); }

#if BOARD_HAS_BUTTON
/* ---------- the board's button (the Doorman Dongle's SW1 on P1.04, to GND) ----------
   Polled from the main loop, once a cycle: a press only has to be seen, not timed to the microsecond, so no GPIOTE
   and no interrupt. Debounced: a level counts once it held for BTN_DEBOUNCE_MS. What a press does is decided when
   it ends, by how long it was held:
     short (< 3 s)    wakes the light (dark after a minute with nothing changing) for another minute;
     long (3-10 s)    opens pairing for BTN_PAIR_SECS, as the host's pair command does;
     very long (10 s+) nothing: clearing pairings stays a host action (dongle.py forget), never a held button.
   Held while plugging in is the bootloader's (Adafruit UF2: BUTTON_DFU enters DFU). One still held when the app
   starts (the bootloader didn't look, or the app came up through the stub after a reset) is ignored until released,
   so it doesn't open pairing behind the user's back. */
#define BTN_GPIO (BOARD_BUTTON_PORT ? NRF_P1 : NRF_P0)
#define BTN_DEBOUNCE_MS 20u
#define BTN_PAIR_MS     3000u
#define BTN_NOTHING_MS  10000u
#define BTN_PAIR_SECS   30          /* dongle.py pair's default */
/* Down: debounced state, starting "down" so a button held at boot first has to be seen up. Armed: seen up once. */
static uint8_t btn_down = 1, btn_raw = 1, btn_armed, btn_wake;
static uint32_t btn_raw_ms, btn_down_ms;
static void button_init(void)
{
    /* Input with the internal pull-up (no resistor on the board), standard drive: P1.04 is a low-frequency pin. */
    BTN_GPIO->PIN_CNF[BOARD_BUTTON_PIN] =
        (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) | (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
        (BOARD_BUTTON_PULL << GPIO_PIN_CNF_PULL_Pos) | (GPIO_PIN_CNF_DRIVE_S0S1 << GPIO_PIN_CNF_DRIVE_Pos);
}
/* Once a main-loop pass. Returns what a held button would do if let go now, for the light: 0 nothing yet (or not
   held), 1 open pairing (held 3 s), 2 nothing (held 10 s). */
static int button_poll(void)
{
    const uint8_t hi = (uint8_t)((BTN_GPIO->IN >> BOARD_BUTTON_PIN) & 1u);
    const uint8_t raw = BOARD_BUTTON_ACTIVE_LOW ? !hi : hi;
    if (raw != btn_raw) { btn_raw = raw; btn_raw_ms = ms_ticks; }
    else if (raw != btn_down && ms_ticks - btn_raw_ms >= BTN_DEBOUNCE_MS) {
        btn_down = raw;
        if (!btn_armed) { if (!raw) btn_armed = 1; return 0; }     /* held since boot: its release only arms it */
        btn_wake = 1;                                               /* either edge: the light shows the state */
        if (raw) btn_down_ms = ms_ticks;
        else {
            const uint32_t held = ms_ticks - btn_down_ms;
            if (held >= BTN_PAIR_MS && held < BTN_NOTHING_MS) link_pair_open(BTN_PAIR_SECS);
        }
    }
    if (!btn_down || !btn_armed) return 0;
    const uint32_t held = ms_ticks - btn_down_ms;
    return held >= BTN_NOTHING_MS ? 2 : held >= BTN_PAIR_MS ? 1 : 0;
}
#endif

/* ---------- command handling ---------- */
static uint32_t boot_resetreas, usb_rx, usb_tx;
enum { REPLY_SIZE = 64, REPLY_CAPACITY = 4 };
static uint8_t reply[REPLY_SIZE];                   /* latest USB command, for feature GET_REPORT */
static uint8_t pending_action, pending_arg;
static struct hid_reply {
    uint8_t data[REPLY_SIZE], scan_pending, scan_first;
} replies[REPLY_CAPACITY];
static uint8_t reply_head, reply_count;
static uint32_t replies_queued, reply_max_depth, reply_overflows;
/* USB health, in CMD_STATS (protocol.md). task_gap_max: a starved tud_task() fills its event queue. */
static uint32_t tu_asserts, tu_assert_line, usb_resets, usb_suspends, usb_defers, task_gap_max;
/* When the last USB command came, and the gap after it that sends the next unasked CMD_STATS (0: none since boot). */
static uint32_t cmd_ms, quiet_ms;
void dm_tu_assert(unsigned line) { __atomic_fetch_add(&tu_asserts, 1, __ATOMIC_RELAXED); tu_assert_line = line; }
void tud_event_hook_cb(uint8_t rhport, uint32_t id, bool in_isr) {
    uint32_t *c = id == DCD_EVENT_BUS_RESET ? &usb_resets : id == DCD_EVENT_SUSPEND ? &usb_suspends :
                  id == USBD_EVENT_FUNC_CALL ? &usb_defers : 0;
    if (c) __atomic_fetch_add(c, 1, __ATOMIC_RELAXED);
}
/* USB mode: all DONGLE_NIF interfaces, compatibility mode's COMPAT_NIF (stored, cmd 0x4E), or the fail-safe's one.
   The fail-safe comes on by itself when the host can't keep the dongle (failsafe_check). It lasts until a restart. */
enum { USB_FULL, USB_COMPAT, USB_FAILSAFE };
static uint8_t usb_mode, failsafe_why;
int usb_nif(void) { return usb_mode == USB_FAILSAFE ? 1 : usb_mode == USB_COMPAT ? COMPAT_NIF : DONGLE_NIF; }
/* The host's tries at the dongle: a bus reset after it was configured (the host gave up on it and starts over), or
   two in a row that never got it configured (an enumeration takes one or two; Windows retrying a device it has
   no bandwidth for, Code 10, never configures it). FS_TRIES of them within FS_WINDOW_MS make the fail-safe, but
   only while a host has sent a command within FS_HOST_MS: a repeater on a charger, or a dongle nothing opened,
   is left alone. All of it is in RAM, so a power cycle starts it over. */
#define FS_TRIES      3
#define FS_WINDOW_MS  120000u
#define FS_HOST_MS    300000u
#define FS_BACK_MS    10000u
static uint32_t fs_reconnect_ms;
static void failsafe_check(void)
{
    static uint32_t seen, tries[FS_TRIES];
    static uint8_t configured, unconf, n, kind;
    if (fs_reconnect_ms) {                  /* off the bus a moment so the host enumerates it again */
        if ((int32_t)(ms_ticks - fs_reconnect_ms) >= 0) { fs_reconnect_ms = 0; tud_connect(); }
        return;
    }
    if (tud_mounted()) { configured = 1; unconf = 0; }
    /* Unplugged (a receiver hub that keeps its own power stays on) or the PC asleep: the bus goes quiet, then the host
       sets the dongle up again with a few resets. Those aren't a failing port: the count starts over, and resets in
       the first FS_BACK_MS after it don't count. Replugging a receiver put it in the fail-safe each time. */
    static uint32_t quiet_since, back_ms;   /* a host retrying a failing setup leaves the bus idle only briefly */
    const int vbus = (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0;
    if (tud_suspended() || !vbus) { if (!quiet_since) quiet_since = ms_ticks | 1u; }
    else if (quiet_since) {
        if (ms_ticks - quiet_since >= 1000u) { n = 0; configured = 0; unconf = 0; back_ms = ms_ticks | 1u; }
        quiet_since = 0;
    }
    const uint32_t resets = usb_resets;
    if (resets == seen) return;
    const uint32_t fresh = resets - seen;
    seen = resets;
    if (back_ms && ms_ticks - back_ms < FS_BACK_MS) { configured = 0; unconf = 0; return; }
    if (usb_mode == USB_FAILSAFE || !cmd_ms || ms_ticks - cmd_ms > FS_HOST_MS) { configured = 0; unconf = 0; return; }
    for (uint32_t i = 0; i < fresh; i++) {
        int tried = 0;
        if (configured) { configured = 0; tried = 1; kind = 1; }
        else if (++unconf >= 2) { unconf = 0; tried = 1; kind = 2; }
        if (!tried) continue;
        for (int k = FS_TRIES - 1; k > 0; k--) tries[k] = tries[k - 1];
        tries[0] = ms_ticks | 1u;
        if (n < FS_TRIES) n++;
    }
    if (n < FS_TRIES || ms_ticks - tries[FS_TRIES - 1] > FS_WINDOW_MS) return;
    failsafe_why = kind;     /* 1: dropped after being configured, 2: never configured */
    usb_mode = USB_FAILSAFE;
    tud_disconnect();
    fs_reconnect_ms = (ms_ticks + 300u) | 1u;
}
volatile uint16_t stall_marks;
static uint16_t gap_marks;      /* the parts that ran in the longest gap */
static uint32_t long_gaps;      /* gaps of 5 ms or more */
static void usb_task(void) {
    static uint32_t done;
    const uint32_t gap = ms_ticks - done;
    if (gap > task_gap_max) { task_gap_max = gap; gap_marks = stall_marks; }
    if (gap >= 5 && done) long_gaps++;
    tud_task();
    done = ms_ticks;
    stall_marks = 0;
}

/* Command and completion callbacks run in tud_task(), like the main loop's send path.
   TinyUSB copies a submitted report into its own IN buffer before we reuse the slot. */
static unsigned reply_index(unsigned offset) { return (reply_head + offset) % REPLY_CAPACITY; }

static void reply_pop(void) {
    reply_head = (uint8_t)reply_index(1);
    reply_count--;
}

static void reply_queue(int scan, uint8_t first) {
    if (reply_count == REPLY_CAPACITY) {
        reply_pop();                                /* keep the newest replies on overflow */
        reply_overflows++;
    }
    struct hid_reply *entry = &replies[reply_index(reply_count++)];
    memcpy(entry->data, reply, sizeof entry->data);
    entry->scan_pending = scan != 0;
    entry->scan_first = first;
    replies_queued++;
    if (reply_count > reply_max_depth) reply_max_depth = reply_count;
}

/* Keep a scan's position and command header while its radio work waits for a cycle boundary.
   Run it even when interrupt IN is busy, so the feature-report path can read its result. */
static void reply_scan(void) {
    STALL_MARK(SM_SCAN);
    for (unsigned i = 0; i < reply_count; i++) {
        struct hid_reply *entry = &replies[reply_index(i)];
        if (!entry->scan_pending) continue;
        link_rssi_scan(entry->scan_first, entry->data + 3, 60);
        entry->scan_pending = 0;
        if (i + 1 == reply_count) memcpy(reply, entry->data, sizeof reply);
        return;
    }
}

static void put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
static void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

/* Self-update (banks.h): this image runs in one bank, updates go into the other. */
static uint32_t upd_size, upd_crc;
static uint8_t upd_open;
/* Over the air (a repeater's main relaying, remote_run) an update only goes in signed (ohsign.h); over USB anything
   does. cmd_remote: the command being handled came over the air; upd_remote: some part of this update did. */
static uint8_t cmd_remote, upd_remote;
#if OHSIGN_ENFORCE
static ohsign_budget_t ota_budget __attribute__((section(".noinit")));
static uint32_t ota_seen_ms;                        /* (0 at every boot: time before a reset doesn't count) */
#endif
static int bank_signed(uint32_t b)
{
#if OHSIGN_ENFORCE
    return ohsign_check((const uint8_t *)(b + BANK_IMAGE_OFS), upd_size, OHSIGN_KIND_DONGLE,
                        OHSIGN_DONGLE_TARGET(BOARD_ID, VARIANT_SD, b == BANK_B), DONGLE_FW_VERSION + 1u, ohsign_pub) == OHSIGN_OK;
#else
    (void)b;
    return 1;                                       /* a test build: nothing checked */
#endif
}
static uint32_t running_bank(void) { return (uint32_t)__isr_vector - BANK_IMAGE_OFS; }
static uint32_t other_bank(void) { return running_bank() == BANK_A ? BANK_B : BANK_A; }
static void nvmc_ready(void) { while (!NRF_NVMC->READY) {} }
/* Some Valve radios' stock firmware or bootloader starts the watchdog, and a soft reset doesn't stop it: unfed it
   resets our firmware every few seconds. */
static void wdt_feed_running(void)
{
#if BANK_LAYOUT_VALVE && !USE_WDT
    if (!NRF_WDT->RUNSTATUS) return;
    for (int i = 0; i < 8; i++) if (NRF_WDT->RREN & (1u << i)) NRF_WDT->RR[i] = WDT_RR_RR_Reload;
#endif
}
static void nvmc_erase(uint32_t addr, uint32_t len)
{
    for (uint32_t a = addr; a < addr + len; a += 0x1000) {
        NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Een; nvmc_ready();
        NRF_NVMC->ERASEPAGE = a; nvmc_ready();          /* ~85 ms each: the CPU waits */
        NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren; nvmc_ready();
        hb_ms = ms_ticks;                               /* not a hang */
        wdt_feed_running();
    }
}
static void nvmc_write(uint32_t addr, const uint8_t *src, uint32_t n)
{
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen; nvmc_ready();
    for (uint32_t i = 0; i < n; i += 4) {
        uint32_t w; memcpy(&w, src + i, 4);
        *(volatile uint32_t *)(addr + i) = w; nvmc_ready();
    }
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren; nvmc_ready();
}

__attribute__((noipa))   /* ohsign_pentest.py calls it */
static int handle(const uint8_t *in, uint16_t len, uint8_t *out, uint8_t *action) {
    STALL_MARK(SM_CMD);
    usb_rx++;
    if (len < 2) return 0;
    memset(out, 0, REPLY_SIZE);
    out[0] = in[0]; out[1] = in[1];
    uint8_t *d = out + 3, st = ST_OK;
    switch (in[0]) {
    case CMD_INFO:
        memcpy(d, "OHDG", 4);
        d[4] = DONGLE_FW_VERSION & 0xFF; d[5] = DONGLE_FW_VERSION >> 8;
        d[6] = VARIANT_SD; d[7] = USE_WDT;
        put32(d + 8, (uint32_t)__isr_vector);
        put32(d + 12, boot_resetreas);
        put32(d + 16, ms_ticks);
        put32(d + 20, NRF_FICR->DEVICEID[0]); put32(d + 24, NRF_FICR->DEVICEID[1]);
        if (crash_valid()) {
            put32(d + 28, crash->count); put32(d + 32, crash->type); put32(d + 36, crash->pc);
            put32(d + 40, crash->lr); put32(d + 44, crash->cfsr); put32(d + 48, crash->hfsr);
        }
        d[52] = NRF_POWER->GPREGRET2;
        put32(d + 53, *(volatile uint32_t *)0x3000 == 0x51B1E5DB);   /* SoftDevice magic still in flash? */
        d[57] = BOARD_ID;    /* 0 UF2 (Pro Micro style), 1 Holyiot 21017, 2 PCA10059, 3 Kuroshin (Nordic DFU) */
        d[58] = safe_mode;
        d[59] = running_bank() == BANK_A ? 1 : 2;  /* which bank runs (banks.h) */
        d[60] = SLOTS_ON;    /* slots it has (0 from firmware before 0x002A: 8) */
        break;
    case CMD_STATS:
        put32(d, usb_rx); put32(d + 4, usb_tx); put32(d + 8, ms_ticks);
        /* Cumulative enqueues (including replacements), high-water mark, oldest replies dropped. */
        put32(d + 12, replies_queued); put32(d + 16, reply_max_depth); put32(d + 20, reply_overflows);
        put16(d + 24, tu_asserts); put16(d + 26, tu_assert_line); put16(d + 28, usb_resets); put16(d + 30, usb_suspends);
        put32(d + 32, usb_defers); put16(d + 36, task_gap_max);   /* under HANG_MS, or an erase */
        put32(d + 38, ms_ticks - cmd_ms);
        put16(d + 42, gap_marks); put32(d + 44, long_gaps);   /* (0x005B) */
#if BOARD_HAS_BUTTON
        d[48] = (uint8_t)(2 | (btn_armed && btn_down));    /* bit 1: has a button; bit 0: pressed (debounced) */
#endif
        break;
    case CMD_BANK_BEGIN: {
        uint32_t size, crc; memcpy(&size, in + 2, 4); memcpy(&crc, in + 6, 4);
        if (!size || size > BANK_IMAGE_MAX || (size & 3)) { st = ST_BAD_ARG; break; }
#if OHSIGN_ENFORCE
        if (cmd_remote) {                           /* it erases: rationed over the air */
            const uint32_t now = ms_ticks;
            const int ok = ohsign_take(&ota_budget, now - ota_seen_ms);
            ota_seen_ms = now;
            if (!ok) { st = ST_LIMIT; break; }
        }
#endif
        const uint32_t b = other_bank();
        nvmc_erase(b, BANK_IMAGE_OFS + ((size + 0xFFFu) & ~0xFFFu));   /* header page first: invalid until commit */
        upd_size = size; upd_crc = crc; upd_open = 1; upd_remote = cmd_remote;
        put32(d, b);
        break;
    }
    case CMD_BANK_WRITE: {
        uint32_t off; memcpy(&off, in + 2, 4);
        const uint8_t n = in[6];
        /* (off > upd_size - n, not off + n > upd_size: a huge offset wrapped around and wrote below the image) */
        if (!upd_open || n > 56 || (n & 3) || (off & 3) || n > upd_size || off > upd_size - n || len < 7u + n) { st = ST_BAD_ARG; break; }
        const uint32_t a = other_bank() + BANK_IMAGE_OFS + off;
        upd_remote |= cmd_remote;
        nvmc_write(a, in + 7, n);
        if (memcmp((const void *)a, in + 7, n)) st = ST_TIMEOUT;   /* didn't stick */
        break;
    }
    case CMD_BANK_COMMIT: {
        const uint32_t b = other_bank();
        if (!upd_open || bank_crc32((const uint8_t *)(b + BANK_IMAGE_OFS), upd_size) != upd_crc) { st = ST_BAD_ARG; break; }
        if ((upd_remote || cmd_remote) && !bank_signed(b)) { upd_open = 0; st = ST_UNSIGNED; break; }   /* never bootable */
        const bank_header_t *cur = (const bank_header_t *)running_bank();
        const bank_header_t h = { BANK_MAGIC, cur->seq + 1, upd_size, upd_crc, cur->origin };   /* same stub payload chain */
        nvmc_write(b, (const uint8_t *)&h, sizeof h);
        if (!bank_valid(b)) { st = ST_TIMEOUT; break; }
        upd_open = 0;
        *action = CMD_RESET;                        /* the stub boots the newest valid bank */
        put32(d, h.seq);
        break;
    }
    case 0x7D: {                                /* read memory: [addr u32][n <= 56]; flash, UICR, FICR, RAM */
        uint32_t a; memcpy(&a, in + 2, 4);
        uint8_t n = in[6] > 56 ? 56 : in[6];
        const int ok = (a < CHIP_FLASH_END && a + n <= CHIP_FLASH_END) || (a >= 0x10000000u && a + n <= 0x10002000u) ||
                       (a >= RAM_BASE && a + n <= CHIP_RAM_END);
        if (!ok) { st = ST_BAD_ARG; break; }
        put32(d, a); d[4] = n; memcpy(d + 5, (const void *)a, n);
        break;
    }
    case 0x7E:                                  /* USB controller state, for boards whose endpoints stall */
        put32(d, usb_rx); put32(d + 4, usb_tx); put32(d + 8, ms_ticks);
        put32(d + 12, NRF_USBD->EPSTATUS); put32(d + 16, NRF_USBD->EPDATASTATUS);
        put32(d + 20, NRF_USBD->EPINEN); put32(d + 24, NRF_USBD->EPOUTEN);
        put32(d + 28, NRF_USBD->USBADDR); put32(d + 32, NRF_USBD->EVENTCAUSE);
        d[36] = (uint8_t)NRF_USBD->SIZE.EPOUT[1]; d[37] = (uint8_t)NRF_USBD->SIZE.EPOUT[2];
        d[38] = (uint8_t)NRF_USBD->SIZE.EPOUT[3]; d[39] = (uint8_t)NRF_USBD->SIZE.EPOUT[4];
        d[40] = tud_mounted(); d[41] = safe_mode;
        put32(d + 42, NRF_FICR->INFO.PART); put32(d + 46, NRF_FICR->INFO.VARIANT);
        d[50] = (uint8_t)*(volatile uint32_t *)0x10000130ul; d[51] = (uint8_t)*(volatile uint32_t *)0x10000134ul;
        put32(d + 52, NRF_CLOCK->HFCLKSTAT);
        break;
    case CMD_ECHO: memcpy(d, in + 2, len - 2 > 61 ? 61 : len - 2); break;
    case CMD_DFU_UF2: case CMD_DFU_SERIAL: case CMD_RESET: case CMD_CRASH_TEST:
        *action = in[0]; d[0] = len > 2 ? in[2] : 0; break;   /* after the reply has gone out */
    case CMD_CLEAR_CRASH: crash->magic = 0; NRF_POWER->GPREGRET2 = 0; break;
    case CMD_COMPAT:
        if (len < 3 || (in[2] > 1 && in[2] != 0xFF)) { st = ST_BAD_ARG; break; }
        if (in[2] != 0xFF && in[2] != link_compat()) { link_set_compat(in[2]); *action = CMD_RESET; }   /* a new descriptor */
        d[0] = (uint8_t)link_compat(); d[1] = usb_mode; d[2] = (uint8_t)link_slots_live(); d[3] = failsafe_why;
        break;
    case CMD_RADIO_RSSI_SCAN:                   /* [first][antenna]: absent (0) is the default one */
        if (len < 3) { st = ST_BAD_ARG; break; }
#if BOARD_HAS_ANTSW
        link_scan_antenna(len > 3 ? in[3] : 0);
#endif
        break;                                  /* runs between cycles */
    default: if (!link_cmd(in, d, &st)) st = ST_BAD_CMD;
    }
    out[2] = st;
    return 1;
}

/* A repeater: a command its main relayed over the air (link_remote_take). Only its info and self-update (banks.h)
   are taken; the reply goes back with the next SREPs. A commit's restart waits a moment, so that reply gets out. */
static uint32_t remote_reset_ms;
static void remote_run(void) {
    STALL_MARK(SM_REMOTE);
    if (reply_count || pending_action) return;      /* a USB command's reply still going out: next pass */
    uint8_t in[64];
    const int n = link_remote_take(in);
    if (n < 2) return;
    const uint8_t c = in[0];
    if (c != CMD_INFO && c != CMD_BANK_BEGIN && c != CMD_BANK_WRITE && c != CMD_BANK_COMMIT) {
        const uint8_t r[3] = { c, in[1], ST_BAD_CMD };
        link_remote_reply(r, 3);
        return;
    }
    uint8_t out[REPLY_SIZE], action = 0;
    cmd_remote = 1;
    handle(in, (uint16_t)n, out, &action);
    cmd_remote = 0;
    link_remote_reply(out, c == CMD_INFO ? REPLY_SIZE : 3 + 8);
    if (action == CMD_RESET) { remote_reset_ms = ms_ticks + 600; if (!remote_reset_ms) remote_reset_ms = 1; }
}

static void do_action(uint8_t a, uint8_t arg) {
    STALL_MARK(SM_ACTION);
    uint32_t t = ms_ticks; while (ms_ticks - t < 20) tud_task();   /* let the reply leave */
    switch (a) {
    case CMD_DFU_UF2:    link_flush(); enter_bootloader(GPREGRET_UF2_DFU); break;
    case CMD_DFU_SERIAL: link_flush(); enter_bootloader(GPREGRET_SERIAL_DFU); break;
    case CMD_RESET:      link_flush(); NVIC_SystemReset(); break;
    case CMD_CRASH_TEST:
        if (arg == 1) { void (*bad)(void) = (void (*)(void))0xFFFFFFF0; bad(); }  /* HardFault */
        if (arg == 2) { __disable_irq(); for (;;) {} }                            /* hang (needs WDT) */
        break;
    }
}

/* A feature GET_REPORT on interface 0 returns the last command's reply. With SET_REPORT (which already
   carries commands) that is a command path over the control endpoint alone: it still works when the
   HID data endpoints don't (seen on a Kuroshin board), so such a dongle can still be read and updated. */
uint16_t tud_hid_get_report_cb(uint8_t itf, uint8_t id, hid_report_type_t t, uint8_t *buf, uint16_t n) {
    (void)id;
    if (itf != 0 || t != HID_REPORT_TYPE_FEATURE || !n) return 0;
    const uint16_t k = n < sizeof reply ? n : (uint16_t)sizeof reply;
    memcpy(buf, reply, k);
    return k;
}
void tud_hid_set_report_cb(uint8_t itf, uint8_t id, hid_report_type_t t, const uint8_t *buf, uint16_t n) {
    (void)itf; (void)t;
    if (id != 0 || !n) return;
    uint8_t action = 0;
    const int replied = handle(buf, n, reply, &action);
    cmd_ms = ms_ticks; quiet_ms = 2000;         /* after handle(): a polled CMD_STATS tells the gap before it */
    if (!replied) return;
    const int scan = buf[0] == CMD_RADIO_RSSI_SCAN && reply[2] == ST_OK;
    reply_queue(scan, scan ? buf[2] : 0);
    if (action) { pending_action = action; pending_arg = reply[3]; }
}

/* The next report for an interface: on interface 0 a reply first; slot s's stream
   [0x80][slot][n][bytes] on interface s % DONGLE_NIF. */
static void usb_send_next(uint8_t itf)
{
    static uint8_t rep[DONGLE_NIF][64];
    if (itf >= usb_nif() || !tud_mounted() || !tud_hid_n_ready(itf)) return;
    if (itf == 0 && reply_count) {
        const struct hid_reply *entry = &replies[reply_head];
        /* A pending scan holds its place while interface 0 streams. */
        if (!entry->scan_pending) {
            if (tud_hid_n_report(0, 0, entry->data, REPLY_SIZE)) {
                usb_tx++;
                reply_pop();
            }
            return;
        }
    }
    if (link_stream_pop(rep[itf], itf)) tud_hid_n_report(itf, 0, rep[itf], 64);
}
/* A report went out: queue the next one right away. Queued only from the main loop, the endpoint sat
   empty when the host came back for it the next millisecond, and every interface topped out at one
   report per 2 ms (~30 kB/s): two busy devices on one filled the dongle's queue and lost data. */
void tud_hid_report_complete_cb(uint8_t itf, uint8_t const *report, uint16_t len)
{
    (void)report; (void)len;
    if (itf < usb_nif()) usb_send_next(itf);
}

static void usb_service(void)              /* also called while the link waits inside a cycle */
{
    hb_ms = ms_ticks;
    usb_task();
    for (uint8_t itf = 0; itf < usb_nif(); itf++) usb_send_next(itf);
}

int main(void) {
    SCB->VTOR = (uint32_t)__isr_vector;     /* our own table, whatever the bootloader/MBR set */
    NRF_NVMC->ICACHECNF = NVMC_ICACHECNF_CACHEEN_Msk;   /* off after reset: every fetch waited on flash (decoding ~3x slower) */
    __DSB(); __ISB();
#if BOARD_HAS_ANTSW
    /* An antenna switch: antenna A from the first instruction on. Its control pin is hi-Z through reset and the
       bootloader (a pull-up on the Doorman Dongle holds A); drive it so it never floats against leakage. Standard
       drive (S0S1): the Doorman Dongle's P1.02 is a low-frequency pin next to the radio. Level first, then the
       direction, so it never glitches to B. */
    if (BOARD_ANTSW_A_HIGH) (BOARD_ANTSW_PORT ? NRF_P1 : NRF_P0)->OUTSET = 1u << BOARD_ANTSW_PIN;
    else (BOARD_ANTSW_PORT ? NRF_P1 : NRF_P0)->OUTCLR = 1u << BOARD_ANTSW_PIN;
    (BOARD_ANTSW_PORT ? NRF_P1 : NRF_P0)->PIN_CNF[BOARD_ANTSW_PIN] =
        (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) | (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos) |
        (GPIO_PIN_CNF_DRIVE_S0S1 << GPIO_PIN_CNF_DRIVE_Pos);
#endif
#if BOARD_REGOUT0_3V0 || BOARD_REGOUT0_3V3
    /* The PCA10059 runs straight off USB (VDDH), and a blank chip sets its GPIO supply (REGOUT0) to
       1.8 V: too low to light the LEDs well. Like Nordic's board code: once, 3.0 V. Only clears bits
       of a UICR word still at its erased value, so no erase, and only when nothing set it yet. The
       Doorman Dongle wants 3.3 V (its blue and green LEDs, and its antenna switch's control level); a
       chip some other code already set (to 3.0 V, say) keeps that: raising it would need a UICR erase. */
    if ((NRF_POWER->MAINREGSTATUS & POWER_MAINREGSTATUS_MAINREGSTATUS_Msk) &&
        (NRF_UICR->REGOUT0 & UICR_REGOUT0_VOUT_Msk) == (UICR_REGOUT0_VOUT_DEFAULT << UICR_REGOUT0_VOUT_Pos)) {
        NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen; while (!NRF_NVMC->READY) {}
        NRF_UICR->REGOUT0 = (NRF_UICR->REGOUT0 & ~UICR_REGOUT0_VOUT_Msk) |
            ((BOARD_REGOUT0_3V3 ? UICR_REGOUT0_VOUT_3V3 : UICR_REGOUT0_VOUT_3V0) << UICR_REGOUT0_VOUT_Pos);
        while (!NRF_NVMC->READY) {}
        NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren; while (!NRF_NVMC->READY) {}
        NVIC_SystemReset();   /* takes effect at the next reset */
    }
#endif
    __enable_irq();                         /* don't rely on the bootloader leaving PRIMASK clear */
    LED_INIT(); LED_ON();                   /* LED on: main() reached */
#if BOARD_HAS_BUTTON
    button_init();                          /* early: the pull-up has settled long before the first look */
#endif
    boot_resetreas = NRF_POWER->RESETREAS;
    NRF_POWER->RESETREAS = 0xFFFFFFFF;
    if (boot_resetreas & (POWER_RESETREAS_RESETPIN_Msk) || boot_resetreas == 0) NRF_POWER->GPREGRET2 = 0;
    NRF_POWER->GPREGRET = 0;

    /* Safe mode: the last reset was a hang (crash type 6) right after boot. GPREGRET2 counts quick
       crashes and is cleared at power-on, so a replug leaves safe mode. */
    safe_mode = crash_valid() && crash->type == 6 && (NRF_POWER->GPREGRET2 & 0xFF) != 0;
    hb_ms = 0;
    SysTick_Config(SystemCoreClock / 1000);
    NVIC_SetPriority(SysTick_IRQn, 0);      /* above USB and everything else: the hang detector */
    LED_INIT();                             /* output */
    NVIC_SetPriority(USBD_IRQn, 2);
    NVIC_SetPriority(POWER_CLOCK_IRQn, 2);

#if USE_WDT
    NRF_WDT->CONFIG = WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos;  /* pause while debugging */
    NRF_WDT->CRV = 4 * 32768;
    NRF_WDT->RREN = 1;
    NRF_WDT->INTENSET = 1; NVIC_EnableIRQ(WDT_IRQn);
    NRF_WDT->TASKS_START = 1;
#endif

    link_init();
    link_set_idle_hook(usb_service);
    if (link_compat()) usb_mode = USB_COMPAT;

    tud_init(0);                            /* tusb_init() is a no-op without CFG_TUSB_RHPORT0_MODE */
    NRF_POWER->INTENSET = POWER_INTENSET_USBDETECTED_Msk | POWER_INTENSET_USBREMOVED_Msk | POWER_INTENSET_USBPWRRDY_Msk;
    NVIC_EnableIRQ(POWER_CLOCK_IRQn);
    uint32_t reg = NRF_POWER->USBREGSTATUS;  /* USB may already be up: no event for that */
    if (reg & POWER_USBREGSTATUS_VBUSDETECT_Msk) tusb_hal_nrf_power_event(0);
    if (reg & POWER_USBREGSTATUS_OUTPUTRDY_Msk) tusb_hal_nrf_power_event(2);

    for (;;) {
#if USE_WDT
        NRF_WDT->RR[0] = WDT_RR_RR_Reload;
#else
        wdt_feed_running();
#endif
        hb_ms = ms_ticks;
        usb_task();
        failsafe_check();
        if (ms_ticks > 10000 && NRF_POWER->GPREGRET2 && !safe_mode) NRF_POWER->GPREGRET2 = 0;   /* stable: not a quick crash */
        if (!safe_mode) link_poll();        /* one TDMA cycle; services USB through usb_service() */
        reply_scan();
        usb_service();
        remote_run();
        if (remote_reset_ms && (int32_t)(ms_ticks - remote_reset_ms) >= 0) { link_flush(); NVIC_SystemReset(); }   /* the stub boots the new bank */
        /* A new assert, or commands stopped coming (an open driver sends several a second): send CMD_STATS unasked
           (seq 0, which no host uses). Interrupt IN still works when OUT is stuck, so the driver logs it. Sent
           straight to an idle IN, never through replies[], so it can't evict a real reply or hold up remote_run();
           an unsent one is retried on a later pass. */
        static uint16_t asserts_told;
        static uint32_t told_ms;
        const int quiet = quiet_ms && ms_ticks - cmd_ms >= quiet_ms;
        if (((uint16_t)tu_asserts != asserts_told || quiet) && !reply_count && tud_hid_n_ready(0) &&
            ms_ticks - told_ms >= 1000) {
            const uint8_t q[2] = { CMD_STATS, 0 };
            uint8_t out[REPLY_SIZE], action = 0;
            const uint16_t asserts = (uint16_t)tu_asserts;
            handle(q, 2, out, &action);
            usb_rx--;                                   /* (not a host command) */
            if (tud_hid_n_report(0, 0, out, REPLY_SIZE)) {
                usb_tx++; asserts_told = asserts; told_ms = ms_ticks;
                if (quiet && quiet_ms < 0x80000000u) quiet_ms *= 2;
            }
        }
        if (pending_action && !reply_count) { uint8_t a = pending_action; pending_action = 0; do_action(a, pending_arg); }
        /* Repeater: relaying = solid yellow; standby = slow yellow fade (2 s); weak signal = fast red fade (0.5 s);
           searching = purple fade (1 s). Main: solid blue on USB, solid cyan when powered without USB data. */
        const int sat = link_led();
        uint32_t period = 1000, on = 1000;
        if (sat == 0) { period = 1000; on = 500; }
        else if (sat == 1) { period = 2000; on = 1000; }
        else if (sat == 2) { period = 1000; on = 1000; }
        else if (sat == 3) { period = 500; on = 250; }
        else { period = 1000; on = 1000; }
        const int lit = ms_ticks % period < on; (void)lit;   /* (no LED on some boards) */
#if BOARD_HAS_BUTTON
        const int btn = button_poll(); (void)btn;
#endif
#if BOARD_HAS_LED || BOARD_HAS_WS2812_SPI
        /* The light goes dark once nothing has changed for a minute, so a dongle doesn't light up a room
           all night (unless keep-LED-always-on is enabled via cmd 0x4D). On after power-up and while pairing. */
        static uint32_t shown = ~0u, changed_ms;
        const uint32_t state = link_led_state() | (tud_mounted() ? 0x80000000u : 0);
        if (state != shown) { shown = state; changed_ms = ms_ticks; }
#if BOARD_HAS_BUTTON
        if (btn_wake) { btn_wake = 0; changed_ms = ms_ticks; }  /* a press: another minute of light */
#endif
        const int awake = link_led_always() || link_pairing() || ms_ticks - changed_ms < 60000u;
        const uint8_t pl = pulse(ms_ticks, 2000);
        const uint8_t pl1 = pulse(ms_ticks, 1000);
        const uint8_t pl05 = pulse(ms_ticks, 500);
#if HAVE_RGB
        LED_OFF();                                              /* (its plain green LED: the RGB one shows it all) */
#if BOARD_HAS_BUTTON
        /* A board with a button opens pairing itself, so it shows it: cyan while held long enough to open it, red
           once held so long that letting go does nothing; while open, a quick cyan flash. */
        if (btn == 1) led_set(0, 255, 255);
        else if (btn == 2) led_set(255, 0, 0);
        else if (link_pairing()) led_set(0, ms_ticks % 400 < 200 ? 255 : 0, ms_ticks % 400 < 200 ? 255 : 0);
        else
#endif
        if (!awake) led_set(0, 0, 0);
        else if (sat == 2) led_set(255, 200, 0);                /* relaying: solid yellow */
        else if (sat == 1) led_set(pl, (uint8_t)(pl * 4 / 5), 0);   /* standby: slow yellow fade (2 s) */
        else if (sat == 3) led_set(pl05, 0, 0);                 /* weak signal: fast red fade (0.5 s) */
        else if (sat == 0) led_set((uint8_t)(pl1 * 180u / 255u), 0, pl1);  /* searching: purple fade (1 s) */
        else if (tud_mounted()) led_set(0, 120, 255);           /* main (USB): solid blue */
        else led_set(0, 255, 255);                              /* main (no USB): solid cyan */
#else
        led_set(!awake ? 0 : sat == 1 ? pl : sat == 0 ? pl1 : sat == 3 ? pl05 : lit ? 255 : 0, 0, 0);
#endif
#endif
    }
}
