#pragma once
#include <stdint.h>
void link_init(void);
void link_poll(void);
int  link_stream_pop(uint8_t *rep64, int itf);   /* the slots s with s % usb_nif() == itf */
int  link_compat(void);                          /* compatibility mode stored (cmd 0x4E) */
int  link_slots_live(void);                      /* slots taking devices now */
/* Where a main-loop stall happened (CMD_STATS): each part sets its bit; usb_task keeps the bits of the longest gap. */
extern volatile uint16_t stall_marks;
#define STALL_MARK(b) (stall_marks |= (uint16_t)(1u << (b)))
enum { SM_POLL, SM_ERASE, SM_WRITE, SM_AUTH, SM_CMD, SM_ACTION, SM_SCAN, SM_REMOTE, SM_GUEST, SM_LOAD, SM_SYNC, SM_LINKCMD, SM_STREAM };
void link_flush(void);                           /* a pairing-page save still running: finished now (before a reset) */
void link_set_compat(int on);                    /* stored; takes effect at the next start */
int  usb_nif(void);                              /* main.c: USB interfaces exposed now (5, 2 compatibility, 1 fail-safe) */
int  link_cmd(const uint8_t *in, uint8_t *d, uint8_t *st);
void link_rssi_scan(uint8_t first, uint8_t *out, int n);
#if BOARD_HAS_ANTSW
void link_scan_antenna(uint8_t a);               /* the next scan's antenna: cmd 0x22's second byte (0 default, 1 A, 2 B) */
#endif
void link_set_idle_hook(void (*f)(void));
int  link_led(void);                             /* -1: main role (main.c's pattern); repeater: 0 looking for a main, 1 attached, 2 relaying, 3 weak signal to the main */
uint32_t link_led_state(void);                   /* changes when what the light shows changes */
int  link_led_always(void);                      /* keep LED always on (cmd 0x4D): disables 60 s auto-dim */
int  link_pairing(void);                         /* pairing open */
#if BOARD_HAS_BUTTON
int  link_pair_open(uint8_t secs);               /* open pairing as cmd 0x24 [secs] does; 0: can't (a repeater) */
#endif
/* Repeater: a command its main relayed (DML_NEED_F_CMD), taken once: its length (0: none). main.c runs it as a USB
   command and hands the reply back with link_remote_reply, which goes to the main in a later SREP. */
int  link_remote_take(uint8_t *in64);
void link_remote_reply(const uint8_t *reply, int n);
