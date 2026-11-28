// GSM bridge remainder — 3310 v5.79 (§9 Phase A of).
//
// WHAT REMAINS (Phase 8.9a): the DSP-radio responder (short-MDI accept +
// type-51 boot block) and the owned MdiGsmState/reset. The SI/SCH/RSSI/
// measurement broadcast path (mdi_gsm_tick and the static pushers) is
// deleted: it had no production callers — DspOps tables point only at
// rom/bridge/c54x ticks — and was GC'd from final binaries. Its design
// record lives in and the Phase 8 ledger rows.
// The responder stays because dsp_mailbox_tick (live via the C54x
// pass-through) calls it; it is self-gated by GSMBRIDGE=1 (default OFF).

#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "dsp/host/dsp_driver.h"
#include "dsp/mdi/mdi_gsm.h"
#include <stdlib.h>   // getenv
#include <stdio.h>    // printf (GSMLOG)
#include <string.h>

// ── module state (slice 3.3: owned per-machine instance in Dct3Machine) ──────
// Reset to the unread/default state; called from machine_init (a whole-machine
// memset alone would leave the -1 unread sentinels as 0 = "off", silently
// disabling the bridge even with GSMBRIDGE=1).
void mdi_gsm_reset(MdiGsmState* gs) {
    if (!gs) return;
    memset(gs, 0, sizeof *gs);
    gs->en = -1;       // unread: first tick/next_wake lazily reads the env
    gs->rssi = -1;     // unread sub-feature cache
    gs->si_stov = -1;  // auto status
    gs->si = 1;        // SI broadcast defaults ON under the master knob
    gs->cnf = 1;       // (tick re-derives both from env on first run)
    gs->plmn[0] = 0x05; gs->plmn[1] = 0xF5; gs->plmn[2] = 0x10;
    gs->dsp_radio_en = -1;   // unread: first responder tick reads the env
    gs->dsp_radio_t51 = -1;
    gs->dsp_radio_t51_done = 0;
}

// SIM-lock acceptance belongs to the rom4/rom6 local-security handshake
// (0x70/0x13/0x16/0x17 -> 0x74/0x34/0x35/0x36), which lets the FIRMWARE's own decode write its
// live table. Nothing in this file may patch that table.

/* DSP-radio responder (refactor Phase 8.2: moved verbatim from
 * dsp_mailbox_tick — GSM radio behaviour belongs with the GSM
 * bridge, not generic DSP transport). See the original comment
 * trail below for the measured rationale. */
void mdi_gsm_dsp_radio_tick(struct Dct3Machine *mach, struct DspDriverState *drv)
{
// ── DSP-radio responder — folded under the master GSMBRIDGE (jmacato (github.com/jmacato) §9.1) ────────────────
// Part of the one-knob GSM bring-up: enabled whenever GSMBRIDGE=1 (opt out with
// GSMBRIDGE_DSPRADIO=0; type-51 sub-piece with GSMBRIDGE_T51=0). GSMLOG traces it.
//   (1) short-MDI accept: the MCU sends short DSP commands via HPI_CMD_SEND (0x2BAB46) — gate
//   [0x100DC]==0, write the cmd, trigger ([0x030000]=4, [0x020008]=2). Real silicon's DSP CLEARS
//   [0x100DC] on accept; our HLE DSP never did, so it sticks (measured 0x0008 @22.99M) and every
//   later non-blocking send fails the ==0 gate. Clear it so the command stream is never wedged.
//   (2) type-51 (0x33) DSP boot config block (Noks posts these at boot, group 0x22).
//
// Gate/one-shot state lives in the owned MdiGsmState (Phase 9.6a), not
// function statics: a second machine in the same process must post its
// own type-51 block. Env parsing stays read-once here; moving it to
// application RuntimeConfig is Phase 11.
{ MdiGsmState *gs;
  Mad2 *m;
  if (!mach) return;
  gs = &mach->mdi_gsm;
  m = &mach->mad2;
  if (gs->dsp_radio_en < 0) { int gsm = getenv("GSMBRIDGE") ? 1 : 0;
                gs->dsp_radio_en  = gsm && (getenv("GSMBRIDGE_DSPRADIO") ? atoi(getenv("GSMBRIDGE_DSPRADIO")) != 0 : 1);
                gs->dsp_radio_t51 = gsm && (getenv("GSMBRIDGE_T51")     ? atoi(getenv("GSMBRIDGE_T51"))     != 0 : 1); }
  if (gs->dsp_radio_en && m->mem) {
      uint32_t w = 0x000100DCu & m->mem_mask;
      uint16_t cmd = (uint16_t)((m->mem[w] << 8) | m->mem[w + 1]);
      if (cmd) {
          m->mem[w] = 0; m->mem[w + 1] = 0;   // DSP accepted the short command -> clear
          if (getenv("GSMLOG"))
              printf("[dspradio] short-MDI %04X accepted+cleared @mono=%llu\n",
                     cmd, (unsigned long long)m->rtc_mono);
      }
      if (gs->dsp_radio_t51 && !gs->dsp_radio_t51_done && drv->selftest_replied) {
          uint32_t hp = m->fw.mdircv_head & m->mem_mask, tp = m->fw.mdircv_tail & m->mem_mask;
          uint16_t head = (uint16_t)((m->mem[hp] << 8) | m->mem[hp + 1]);
          uint16_t tail = (uint16_t)((m->mem[tp] << 8) | m->mem[tp + 1]);
          if (head == tail && head >= 0x80 && head <= 0xC0) {
              static const uint8_t t51[28] = {
                  0x22,0x06,0x54,0x5E,0x7E,0x3E,0x61,0x19,0x49,0xA8,0xEC,0x14,0x16,0xC2,
                  0x59,0x9A,0x59,0x9A,0x00,0xA0,0xFC,0x01,0x03,0x32,0x32,0x32,0x22,0x1E };
              int len = (int)sizeof t51;
              uint16_t words = (uint16_t)(1 + (len + 1) / 2);
              uint16_t p = head;
              uint32_t q = (m->fw.mdircv_q + (uint32_t)(p - 0x80) * 2) & m->mem_mask;
              m->mem[q] = (uint8_t)len; m->mem[q + 1] = 0x33;          // word0 = {len, type 0x33}
              for (int i = 0; i < len; ++i) m->mem[(q + 2 + i) & m->mem_mask] = t51[i];
              uint16_t nt = (uint16_t)(p + words);
              m->mem[hp] = (uint8_t)(p >> 8);  m->mem[hp + 1] = (uint8_t)p;
              m->mem[tp] = (uint8_t)(nt >> 8); m->mem[tp + 1] = (uint8_t)nt;
              mad2_raise_fiq(m, 0);
              gs->dsp_radio_t51_done = 1;
              if (getenv("GSMLOG"))
                  printf("[dspradio] type-51 (0x33) config block posted @mono=%llu\n",
                         (unsigned long long)m->rtc_mono);
          }
      }
  }
}
}
