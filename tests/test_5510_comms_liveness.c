// 5510 comms liveness — regression test (native, gcc).
//
// Pins the EXT-UI peer's liveness contract (src/hw/extui/extui.[ch]):
//   - the boot handshake progresses (POWER_UP_IND on RX-ready, SELFTEST
//     reply on the stage-1 flag) and never emits while the CMT transmits
//     (half-duplex discipline);
//   - the both-direction UART tap (extui_traf_*, the nav --traf seam)
//     records every TX and RX byte in order with direction bits;
//   - key frames flow once the boot handshake is done (pacing itself is
//     pinned by tests/test_5510_softkey_wedge.c).
//
// A peer that stops speaking (or speaks over the CMT) wedges the link:
// the CMT's REQ/RESP machinery and the firmware repeat gate both assume a
// live, paced peer. Links the REAL extui.c against stub mbus/host
// functions, like tests/test_5510_digit_bridge.c.

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "hw/extui/extui.h"
#include "hw/mad2/mad2.h"
#include "hw/mad2/mmio.h"

static int g_pass, g_fail;

#define CHECK(desc, cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s (line %d)\n", desc, __LINE__); } \
} while (0)

/* --- Stubs: mbus host feed (instant drain) + profile shim layout (local) --- */
static int g_rx_enabled = 0;
static uint8_t g_pushed[128];
static int g_pushed_n = 0;

int mbus_rx_enabled(const MbusState *st) { (void)st; return g_rx_enabled; }
int mbus_rx_push(MbusState *st, uint8_t *fiq_pending, uint8_t b) {
    (void)st; (void)fiq_pending;
    if (g_pushed_n < (int)sizeof(g_pushed)) g_pushed[g_pushed_n++] = b;
    return 1;
}
int mbus_rx_count(const MbusState *st) { (void)st; return 0; }

#define T_MEMSZ 0x4000u
#define T_STATE 0x1000u
#define T_FB 0x2000u
#define T_FLAG 0x3000u
const uint32_t extui_shim_state[EXTUI_SHIM_NCAND] = { T_STATE, T_STATE + 0x800u };
const uint32_t extui_shim_framebuf[EXTUI_SHIM_NCAND] = { T_FB, T_FB };
const uint32_t extui_shim_st1flag[EXTUI_SHIM_NCAND] = { T_FLAG, T_FLAG };
const uint32_t extui_mcu_version_base = 0x0000u;

static uint8_t t_mem[T_MEMSZ];
static struct Mad2 t_mach;

static void fresh_mach(void) {
    memset(&t_mach, 0, sizeof t_mach);
    memset(t_mem, 0, sizeof t_mem);
    t_mach.mem = t_mem;
    t_mach.mem_mask = T_MEMSZ - 1;
    g_pushed_n = 0;
    g_rx_enabled = 1;
}

static uint8_t xor_all(const uint8_t *b, int n) {
    uint8_t c = 0;
    for (int i = 0; i < n; i++) c ^= b[i];
    return c;
}

static bool fbus_key(void *ctx, const DspHostServices *svc, uint8_t raw, bool down) {
    (void)ctx;
    (void)svc;
    (void)raw;
    (void)down;
    return true;
}

int main(void) {
    ExtUiState *s;

    /* 1. POWER_UP liveness: scheduled once RX is enabled, the line is
     * quiet, and the CMT's serial-init burst is past (or seen). */
    {
        fresh_mach();
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        s->tx_quiet = EXTUI_TX_QUIET_WRITES;
        s->writes = EXTUI_MIN_WRITES;    /* init burst long past */
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        CHECK("powerup pushed (13B)", g_pushed_n == 13);
        CHECK("powerup head+op", g_pushed[0] == 0x1F && g_pushed[9] == 6);
        CHECK("powerup genuine ck",
              g_pushed[12] == xor_all(g_pushed, 12));
        CHECK("powerup phase", s->phase == 2);
    }

    /* 2. Half-duplex discipline: never announce mid-TX (a collision the
     * CMT's shared RX/TX engine would lose). */
    {
        fresh_mach();
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        s->writes = EXTUI_MIN_WRITES;
        s->tx_seen = 1;                  /* init burst seen... */
        s->tx_quiet = 0;                 /* ...and still on the air */
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        CHECK("silent mid-tx", g_pushed_n == 0 && s->phase == 0);
        s->tx_quiet = EXTUI_TX_QUIET_WRITES - 1;
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        CHECK("announces after quiet", g_pushed_n == 13);
    }

    /* 3. RESP2 liveness: the stage-1 flag (set by the SELFTEST-forward
     * builder right after posting) arms the reply within the window. */
    {
        fresh_mach();
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        s->phase = 2;
        s->tx_quiet = EXTUI_TX_QUIET_WRITES;
        t_mem[T_STATE] = 0;              /* engine rearmed (consumed) */
        t_mem[T_FLAG] = 0x04;            /* stage-1 done */
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        CHECK("resp2 arming write stages only", g_pushed_n == 0);
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        CHECK("resp2 pushed (19B)", g_pushed_n == 19);
        CHECK("resp2 head+op", g_pushed[0] == 0x1F && g_pushed[9] == 0x6F);
        CHECK("resp2 genuine ck",
              g_pushed[18] == xor_all(g_pushed, 18));
        CHECK("resp2 phase", s->phase == 4);
    }

    /* 4. Key frames flow after the handshake (pacing details live in the
     * wedge test; here: the peer keeps speaking once booted). */
    {
        uint8_t want[EXTUI_KEY_WIRELEN];
        fresh_mach();
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        s->phase = 4;
        s->tx_quiet = EXTUI_TX_QUIET_WRITES;
        t_mem[T_STATE] = 0;
        extui_key_event(&t_mach, 44, 1);
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        extui_key_frame(want, 1, 44, 2);
        CHECK("key frame flows", g_pushed_n == 15 &&
              memcmp(g_pushed, want, 15) == 0);
    }

    /* A live FBUS controller owns both startup and the keyboard. Even a
     * matching legacy MBUS frame in guest RAM must remain untouched. */
    {
        static const DspOps fbus = { .mu4_key = fbus_key };
        fresh_mach();
        t_mach.dsp_override = &fbus;
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        s->tx_quiet = EXTUI_TX_QUIET_WRITES;
        s->writes = EXTUI_MIN_WRITES;
        t_mem[T_FLAG] = 0x04;
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        CHECK("FBUS boot bypasses MBUS startup", !g_pushed_n && !s->phase);
        s->phase = 4;
        extui_key_event(&t_mach, 44, 1);
        extui_key_frame(t_mem + T_FB, 1, 44, 2);
        t_mem[T_STATE] = 6;
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        CHECK("FBUS has no second keyboard sender", !g_pushed_n);
        CHECK("FBUS bypasses MBUS media rewrite", t_mem[T_FB] == 0x1F);
    }

    /* 5. Traffic tap: every byte in both directions, in order, with the
     * direction bit (bit15: 1 = CMT->peer TX, 0 = peer->CMT RX). */
    {
        fresh_mach();
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        s->phase = 4;
        s->tx_quiet = EXTUI_TX_QUIET_WRITES;
        t_mem[T_STATE] = 0;
        extui_traf_on(1);                /* (re)arms the window */
        CHECK("traf rearms", extui_traf_w() == 0);
        /* RX first: a TX tap resets the quiet clock and would hold the
         * frame's first byte (authentic half-duplex discipline). */
        extui_key_event(&t_mach, 8, 1);
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        extui_bus_ops.write(&t_mach, MMIO_BASE + EXTUI_MBUS_DATA, 1, 0xA5);
        CHECK("traf counts all", extui_traf_w() == 16);
        CHECK("traf rx first",
              (extui_traf_at(0) & 0x8000u) == 0 &&
              (extui_traf_at(0) & 0xFFu) == 0x1F);
        CHECK("traf tx last",
              extui_traf_at(15) == (uint16_t)(0x8000u | 0xA5));
        extui_traf_on(0);
        extui_bus_ops.write(&t_mach, MMIO_BASE + EXTUI_MBUS_DATA, 1, 0x5A);
        CHECK("traf off stops", extui_traf_w() == 16);
    }

    printf("test_5510_comms_liveness: %d pass %d fail\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
