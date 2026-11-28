/* Nokia 5510 EXT-UI daughterboard — MBUS peer implementation.
 * See extui.h for the wire protocol, the proven firmware path, and the
 * documented [0]-media firmware gap (M1 wants 30, the wire carries 31).
 *
 * *** USER-AUTHORIZED, UNFAITHFUL DIAGNOSTIC SHIM — extui_shim_patch() below ***
 * The user explicitly authorized synthesizing the M1-satisfying RESP1/RESP2
 * bytes ([0]=30) as a labeled diagnostic shim, extended 2026-10-02 to cover
 * daughterboard key frames (DEBT D1 in extui.h). Firmware-side closure is
 * exhaustive — no legitimate [0]=30 source exists (no second RX engine, no
 * [0]-rewriting copy, no bit-banged path): tmp/build-tmp/extui/VERDICT.md,
 * tmp/build-tmp/extui/hunt30-, tmp/build-tmp/extui/hunt30b-.
 * DEBT: [0]=30 is UNPRODUCIBLE ON THE WIRE (RX state 0 rejects a 0x1E first
 * byte), so the shim manufactures it by patching the assembled frame copy —
 * it does NOT model peer wire bytes. RETIRE when a real-HW BtoB J301 wire
 * capture during boot (RESP) or a keypress (key frames) shows the UI board's
 * actual bytes (see extui.h).
 */

#include "hw/extui/extui.h"

#include <string.h>

#include "hw/mad2/mad2.h"
#include "hw/mad2/mmio.h"
#include "hw/mbus/mbus.h"
#include "models/model.h"   /* BusOps */

/* ExtUiState must fit the opaque MbusState.peer_priv (see mbus.h). */
_Static_assert(sizeof(ExtUiState) <= 64, "extui state overflow");

/* No env parsing or logging policy here (arch); diagnostics live at the app edge. */

/* --- Both-direction UART traffic ring (diagnostic seam, nav --traf) --------
 * Records every byte on the internal-MBUS UART while enabled: CMT->peer TX
 * (0x1A writes, tapped in extui_tx_byte) and peer->CMT RX (bytes the pump
 * pushes, tapped below). Static ring, NOT snapshotted (diagnostic only, like
 * the lcdlog ring); the app edge owns enable/reset/readout via the accessors
 * (wasm: dct3_web_extui_traf_*). Entry: bit15 = dir (1 = TX, 0 = RX),
 * bits[7:0] = byte. w is monotonic (never wraps in practice). */
#define EXTUI_TRAF_N 2048u
static uint16_t g_traf[EXTUI_TRAF_N];
static uint32_t g_traf_w = 0;
static int g_traf_on = 0;
static void traf_log(int tx, uint8_t b) {
    if (!g_traf_on) return;
    g_traf[g_traf_w % EXTUI_TRAF_N] = (uint16_t)(((tx ? 1u : 0u) << 15) | b);
    g_traf_w++;
}
void extui_traf_on(int en) {
    if (en) g_traf_w = 0;   /* starting (re)arms the window */
    g_traf_on = en ? 1 : 0;
}
uint32_t extui_traf_w(void) { return g_traf_w; }
uint16_t extui_traf_at(uint32_t i) { return g_traf[i % EXTUI_TRAF_N]; }

/* --- Wire frame templates (internal-MBUS 0x1F format) ----------------------
 * [1F][dst][src][type][LENH][LENL][payload...][seq][ck]; ck = XOR of all
 * preceding bytes (validator 0x38B1DC); seq feeds the dedup gate 0x38B442
 * ([0x120CEC+src] must differ). Payload bytes are the M1/RESP bytes verbatim
 * ([6]=210 mbox, [7]=66 marker, [9]=opcode). ck slot (last byte) is filled
 * at send time; templates carry 0 there.
 */
static const uint8_t kPowerUp[] = {
    0x1F, 0x00, 0x28, 0x00, 0x00, 0x05,   /* LEN=5 */
    0xD2, 0x42, 0x00, 0x06, 0x00,         /* [6..10]: mbox/marker/TRAN/op/-- */
    0x00,                                 /* [11] seq */
    0x00,                                 /* [12] ck */
};
static const uint8_t kSelfTestPass[] = {
    0x1F, 0x00, 0x28, 0x00, 0x00, 0x0B,   /* LEN=11 */
    0xD2, 0x42, 0x01, 0x6F, 0x01, 0x05,   /* [6..11]: mbox/marker/TRAN/6F/stat/n */
    0x03, 0x03, 0x03, 0x03, 0x03,         /* [12..16]: DSP NAND Radio AIC USB */
    0x01,                                 /* [17] seq (differs from POWER_UP) */
    0x00,                                 /* [18] ck */
};

/* CMT->UI SELFTEST forward, as it appears verbatim on MBUS TX: the TX builder
 * (0x2F52AA) copies the RTOS msg contiguously into the TX buffer, so the
 * 11-byte prefix [0..10] = 1E 28 00 00 00 05 42 D2 <seq> 47 02 is matched
 * sliding-window over TX bytes ([8]=TRAN-seq wildcard). REQ ([9]=0xFE) and
 * ACKs never match. */
static const uint8_t kSelfTestFwd[] = {
    0x1E, 0x28, 0x00, 0x00, 0x00, 0x05, 0x42, 0xD2, 0x00, 0x47, 0x02,
};

/* Authorized-shim address candidates: the DEFINITIONS live in the 5510 model
 * profile (src/models/5510/profile.c, the fwpurity-sanctioned home); this
 * file reaches them via the extui.h externs. Index 0 = v3.53. */

static uint8_t xor_ck(const uint8_t *b, int n) {
    uint8_t c = 0;
    for (int i = 0; i < n; i++) c ^= b[i];
    return c;
}

/* Build one daughterboard key frame into out (EXTUI_KEY_WIRELEN bytes);
 * returns the wire length. dir: 1=down, 0=up. DEBT D2/D3: [8]=TRAN 0 and
 * [11]=0 are assumed (RESP1 shape / unused by the [9]==1 path); DEBT D5:
 * the caller supplies seq (toggles per frame). ck is genuine (XOR). */
int extui_key_frame(uint8_t *out, uint8_t dir, uint8_t rawkey, uint8_t seq) {
    uint8_t f[EXTUI_KEY_WIRELEN] = {
        0x1F, 0x00, 0x28, 0x00, 0x00, EXTUI_KEY_PAYLEN,
        0xD2, 0x42, 0x00, EXTUI_KEY_OPCODE,
        0x00, 0x00, 0x00, 0x00, 0x00,
    };
    f[EXTUI_KEY_O_DIR] = dir ? 1 : 0;
    f[EXTUI_KEY_O_RAW] = rawkey;
    f[EXTUI_KEY_O_SEQ] = seq;
    f[EXTUI_KEY_WIRELEN - 1] = xor_ck(f, EXTUI_KEY_WIRELEN - 1);
    memcpy(out, f, sizeof(f));
    return (int)sizeof(f);
}

/* Key-frame image matcher for the [0] shim (DEBT D1): the assembled framebuf
 * copy of a wire key frame, [0] still 0x1F. dir must be 0/1, [11] must be 0
 * (DEBT D3: the bridge only emits 0), rawkey/seq are wildcards, ck genuine.
 * Non-static so the regression test pins the shimmed-vs-genuine boundary. */
int extui_shim_key_match(const uint8_t *mem, uint32_t mask, uint32_t fb) {
#define FB(i) (mem[((fb) + (uint32_t)(i)) & (mask)])
    static const uint8_t pre[10] =
        { 0x1F, 0x00, 0x28, 0x00, 0x00, EXTUI_KEY_PAYLEN,
          0xD2, 0x42, 0x00, EXTUI_KEY_OPCODE };
    for (uint32_t i = 0; i < (uint32_t)sizeof(pre); i++)
        if (FB(i) != pre[i]) return 0;
    if (FB(EXTUI_KEY_O_DIR) > 1) return 0;
    if (FB(11) != 0) return 0;
    {
        uint8_t body[EXTUI_KEY_WIRELEN - 1];
        for (uint32_t i = 0; i < (uint32_t)sizeof(body); i++) body[i] = FB(i);
        if (FB(EXTUI_KEY_WIRELEN - 1) != xor_ck(body, sizeof(body))) return 0;
    }
    return 1;
#undef FB
}

static ExtUiState *state(MbusState *mb) {
    return (ExtUiState *)mb->peer_priv;
}

/* Load a template frame into the pending buffer, computing its checksum.
 * Marks the frame outstanding (DEBT D6 pacing gate): the next frame loads
 * only after the CMT consumed this one (pump clears on FIFO-empty +
 * engine-rearmed, or on the write-count escape). */
static void load_frame(ExtUiState *s, const uint8_t *tpl, int len) {
    memcpy(s->pend, tpl, (size_t)len);
    s->pend[len - 1] = xor_ck(s->pend, len - 1);
    s->pend_len = (uint8_t)len;
    s->pend_idx = 0;
    s->out = 1;
    s->out_w = 0;
}

/* USER-AUTHORIZED DIAGNOSTIC SHIM: deliver the M1-satisfying RESP1/RESP2.
 *
 * The wire-faithful frames above assemble in the CMT framebuf with [0]=0x1F
 * and reach the waiter that way (M1 wants [0]=30; POKE2 proved a [0]=30
 * delivered copy hits M1, stops timer 295 and triggers the SELFTEST
 * forward). The RX engine stores bytes with no validation of its own; RX-post
 * then copies the framebuf into an RTOS msg and task 7 takes the [0]!=0x1F
 * path (no XOR re-check — the 0x38B488 validate/ACK/dedup cluster is
 * skipped), REGISTERs endpoint 0x28, and forwards to the waiter with [0]
 * preserved. So flipping framebuf[0] 0x1F->0x1E after assembly completes
 * but before RX-post copies yields exactly the POKE2-proven queue bytes
 * through the real RX->queue path (registration, media table, forward).
 *
 * Window: the engine's last-byte ISR executes bus writes (0x2000C/0x20018)
 * after storing count==0 and before RX-post, and this hook runs on every
 * bus write — so the patch lands inside the window. Triple gate, all
 * required: engine state==6 (payload stage) AND count==0 (last byte stored)
 * AND the framebuf holds one complete pushed frame with [0] still 0x1F
 * (template + computed ck). The state==6 arm excludes the RESP2-byte0
 * transient (next frame's first 0x1F over the previous image, state==1);
 * the count==0 arm excludes mid-assembly stale-byte aliasing; the [0]==0x1F
 * arm makes each patch one-shot (framebuf is TX-shared, so an unarmed
 * patch would corrupt later TX staging). Both firmware builds' buffers
 * are probed; only the live one can satisfy the gate. No new peer state:
 * stateless, deterministic, snapshot-transparent.
 *
 * DEBT (unproducible on wire — see file banner): a real peer cannot emit
 * a 0x1E first byte (RX state 0 rejects it), so no wire capture can show
 * this frame; the [0]=30 copy exists only via this patch. Retire on a
 * real-HW BtoB J301 capture (see extui.h).
 */
static int shim_image_match(const uint8_t *mem, uint32_t mask, uint32_t fb,
                            const uint8_t *tpl, int len) {
    for (int i = 0; i < len - 1; i++)
        if (mem[(fb + (uint32_t)i) & mask] != tpl[i]) return 0;
    return mem[(fb + (uint32_t)(len - 1)) & mask] == xor_ck(tpl, len - 1);
}

/* Build index for the single-bit stage-1 flag: the MCU version header
 * "V 03.5X" sits at extui_mcu_version_base (X=minor digit: '0' v3.50,
 * '3' v3.53). Unparseable header falls back to index 0 (v3.53). */
static uint32_t shim_build(const uint8_t *mem, uint32_t mask) {
    static const char want[7] = { 'V', ' ', '0', '3', '.', '5', '0' };
    for (uint32_t i = 0; i < 7; i++)
        if (mem[(extui_mcu_version_base + i) & mask] != (uint8_t)want[i])
            return 0;
    return 1;
}

static void extui_shim_patch(struct Mad2 *m) {
    ExtUiState *s = state(&m->mbus);
    if (s->phase < 1 || !m->mem) return;
    /* RESP2 arm on stage-1 completion: the SELFTEST-fwd builder ORs the
     * stage-1 flag with 0x04 right after posting the forward, so arming
     * here answers the forward itself — within 1129 ticks per VERDICT.
     * (The forward never reaches TX bytes: task 8 stages it but the
     * engine never kicks, so TX observation alone would never arm. The
     * TX matcher stays as the secondary trigger; first one wins.) */
    if (s->phase == 2 && !s->armed2) {
        uint32_t fl = extui_shim_st1flag[shim_build(m->mem, m->mem_mask)];
        if (m->mem[fl & m->mem_mask] & 0x04) s->armed2 = 1;
    }
    for (uint32_t c = 0; c < EXTUI_SHIM_NCAND; c++) {
        uint32_t st = extui_shim_state[c], fb = extui_shim_framebuf[c];
        if (m->mem[st & m->mem_mask] != 6) continue;
        if (m->mem[(st + 6) & m->mem_mask] != 0) continue;
        if (m->mem[(st + 7) & m->mem_mask] != 0) continue;
        if (shim_image_match(m->mem, m->mem_mask, fb,
                             kPowerUp, (int)sizeof(kPowerUp)) ||
            shim_image_match(m->mem, m->mem_mask, fb,
                             kSelfTestPass, (int)sizeof(kSelfTestPass))
#ifndef EXTUI_NO_KEYSHIM
            /* DEBT D1: same [0]=30 coverage for daughterboard key frames
             * (user-authorized 2026-10-02, like RESP1/RESP2). The build flag
             * EXTUI_NO_KEYSHIM compiles this arm out for the organic-vs-POKE
             * A/B proof only; it is never set in shipped builds. */
            || extui_shim_key_match(m->mem, m->mem_mask, fb)
#endif
            )
            m->mem[fb & m->mem_mask] = 0x1E;
    }
}

/* Queue one daughterboard key event (raw = [12] rawkey, down = [10] dir).
 * Bounded FIFO of 2 (one tap); overflow drops (deterministic). The pump
 * serves the queue once the boot frames are done (phase 4). */
void extui_key_event(struct Mad2 *m, uint8_t rawkey, int down) {
    ExtUiState *s = state(&m->mbus);
    if (s->keyq_n >= 2) return;
    s->keyq[s->keyq_n * 2] = rawkey;
    s->keyq[s->keyq_n * 2 + 1] = down ? 1 : 0;
    s->keyq_n++;
}

/* Forward: build index for the engine-state probe (defined with the shim). */
static uint32_t shim_build(const uint8_t *mem, uint32_t mask);

/* Pump: schedule unsolicited POWER_UP_IND, arm the SELFTEST reply, and push
 * pending bytes while the firmware has RX enabled and the FIFO has room.
 * Pacing (DEBT D6): a frame loads only when no frame is outstanding; the
 * outstanding mark clears once the CMT consumed the frame (RX FIFO drained
 * AND engine back at 0 = RX-post + rearm done) or on the write-count
 * escape. Back-to-back loads desync the engine (the rearm eats the next
 * frame's head), so the gate, not FIFO room, is the load condition.
 * Runs on every bus write (the read hook is fast-pathed past us by the core,
 * so reads cannot clock anything). */
static void extui_pump(struct Mad2 *m) {
    ExtUiState *s = state(&m->mbus);
    if (s->tx_quiet < EXTUI_TX_QUIET_WRITES) s->tx_quiet++;
    if (s->writes < EXTUI_MIN_WRITES + 1u) s->writes++;
    if (s->out) {
        /* Consumed ⟺ FIFO drained and engine rearmed (state 0). The state
         * probe follows the live build (same selector as the D1 flag). */
        int consumed = 0;
        if (m->mem) {
            uint32_t st = extui_shim_state[shim_build(m->mem, m->mem_mask)];
            consumed = mbus_rx_count(&m->mbus) == 0 &&
                m->mem[st & m->mem_mask] == 0;
        }
        if (s->out_w <= EXTUI_OUT_ESC_WRITES) s->out_w++;
        if (consumed || s->out_w > EXTUI_OUT_ESC_WRITES) {
            s->out = 0;
            s->out_w = 0;
        }
    }
    if (s->phase == 0 && !s->out && mbus_rx_enabled(&m->mbus) &&
        s->tx_quiet >= EXTUI_TX_QUIET_WRITES &&
        (s->tx_seen || s->writes >= EXTUI_MIN_WRITES)) {
        load_frame(s, kPowerUp, sizeof(kPowerUp));
        s->phase = 1;
    }
    if (s->armed2 && s->phase == 2 && !s->out) {
        load_frame(s, kSelfTestPass, sizeof(kSelfTestPass));
        s->armed2 = 0;
        s->phase = 3;
    }
    /* Key bridge: once the boot frames are done (phase 4), serve queued
     * daughterboard key events FIFO as wire key frames (DEBT D5: seq starts
     * at 2 — RESP1/RESP2 used 0/1 — and increments per frame). */
    if (s->phase == 4 && !s->out && s->keyq_n > 0) {
        uint8_t f[EXTUI_KEY_WIRELEN];
        extui_key_frame(f, s->keyq[1], s->keyq[0], (uint8_t)(s->keyq_seq + 2));
        s->keyq_seq++;
        load_frame(s, f, sizeof(f));
        s->phase = 5;
    }
    /* First byte of a frame needs a quiet line (half-duplex turn-around);
     * the rest of the frame follows back-to-back, atomically vs firmware. */
    if ((s->phase == 1 || s->phase == 3 || s->phase == 5) &&
        mbus_rx_enabled(&m->mbus) &&
        (s->pend_idx > 0 || s->tx_quiet >= EXTUI_TX_QUIET_WRITES)) {
        while (s->pend_idx < s->pend_len &&
               mbus_rx_push(&m->mbus, &m->fiq_pending, s->pend[s->pend_idx])) {
            traf_log(0, s->pend[s->pend_idx]);
            s->pend_idx++;
        }
        if (s->pend_idx == s->pend_len) {
            if (s->phase == 1) s->phase = 2;
            else if (s->phase == 3) s->phase = 4;
            else {
                if (s->keyq_n > 1) {
                    s->keyq[0] = s->keyq[2];
                    s->keyq[1] = s->keyq[3];
                }
                s->keyq_n--;
                s->phase = 4;
            }
        }
    }
}

/* Feed one CMT->UI TX byte to the SELFTEST-forward matcher. */
static void extui_tx_byte(ExtUiState *s, uint8_t b) {
    traf_log(1, b);   /* unconditional: the window wants every TX byte */
    s->tx_quiet = 0;
    s->tx_seen = 1;
    if (s->phase >= 4 || s->armed2) return;
    memmove(s->tx_win, s->tx_win + 1, sizeof(s->tx_win) - 1);
    s->tx_win[sizeof(s->tx_win) - 1] = b;
    if (s->tx_len < sizeof(s->tx_win)) s->tx_len++;
    if (s->tx_len < sizeof(s->tx_win)) return;
    for (size_t i = 0; i < sizeof(s->tx_win); i++) {
        if (i == 8) continue;   /* [8] = TRAN seq, wildcard */
        if (s->tx_win[i] != kSelfTestFwd[i]) return;
    }
    s->armed2 = 1;
}

/* BusOps read: owns ONLY the 5510 UIF interrupt-source byte (I/O 0x2B).
 * Everything else runs on writes (count + pump + snoop TX bytes); never owned.
 *
 * 0x2B bit1 = keypad source level, blended over the RAM-backed byte from the
 * KeypadState latch (set on column-1 matrix edges, press or release, by
 * mad2_keypad_irq; sticky — the firmware never writes 0x2B). The ISR
 * (0x3A73D8) dispatches msg 0x41 (PWR decode, keycode 60) only when bit1 is
 * set; without this the IRQ0 edge is serviced and dropped (proven by the
 * IOHIST 0x2B-read delta + POKE-bit1 runs). Bit3 (EXT-UI-detect doorbell) is
 * intentionally left at its RAM value: the peer is static, so no detect
 * edge ever fires; the timer-296/case2 path it arms is EXT-UI registration,
 * NOT keypad (digits do not arrive via the MAD2 matrix on this firmware —
 * see the profile keymap comment). */
static int extui_read(struct Mad2 *m, uint32_t addr, int size,
                      uint32_t ram_value, uint32_t *out) {
    (void)size;
    if (addr != MMIO_BASE + 0x2Bu) return 0;
    *out = (ram_value & ~0x02u) | ((uint32_t)m->keypad.src2b & 0x02u);
    return 1;
}

static int extui_write(struct Mad2 *m, uint32_t addr, int size, uint32_t value) {
    (void)size;
    if (addr == MMIO_BASE + EXTUI_MBUS_DATA)
        extui_tx_byte(state(&m->mbus), (uint8_t)value);
    extui_pump(m);
    extui_shim_patch(m);   /* authorized [0]=30 shim (no-op unless armed) */
    return 0;
}

const struct BusOps extui_bus_ops = {
    "5510-extui",
    extui_read,
    extui_write,
};
