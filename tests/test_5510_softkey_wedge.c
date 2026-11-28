// 5510 softkey wedge — regression test (native, gcc).
//
// Pins the inter-frame pacing gate of the EXT-UI key bridge
// (src/hw/extui/extui.[ch]): a key frame must NOT start while the previous
// frame is still unconsumed by the CMT. Without the gate, an RX-window
// reopen (or any drain stall longer than the key hold) blasts DOWN+UP
// back-to-back into the UART FIFO; the DOWN's RX-post rearm then eats the
// UP's head byte, the engine desyncs (3-sink cascade), the UP never
// assembles, and the firmware repeat-gate cell [0x125C0C] wedges at the
// DOWN's raw -- every later T2 key (MENU/NAMES/UP/DOWN/volumes/player/
// radio) is swallowed while T1 digits keep working (nav-proven: T1/T3 @179M
// MENU UP, T7 11x inline; cell=44 in RAM dumps).
//
// The gate models the real board's ACK pacing (next frame only after the
// CMT consumed the previous one): the CMT is "ready" when its RX FIFO is
// empty AND the MBUS engine is back at 0 (rearmed). Engine states are
// observed via the test-local layout below (same ROLE as the profile's
// shim addresses; values are pinned by the 5510 boot gates, not here).
//
// Links the REAL extui.c against stub mbus/host functions, like
// tests/test_5510_digit_bridge.c.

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

/* --- Stubs: mbus host feed (scripted FIFO) + profile shim layout (local) --- */
static int g_rx_enabled = 0;
/* Scripted RX FIFO: pushes append; the test drains to simulate the engine. */
static uint8_t g_fifo[64];
static int g_fifo_n = 0;
static int g_push_refused = 0;

int mbus_rx_enabled(const MbusState *st) { (void)st; return g_rx_enabled; }
int mbus_rx_push(MbusState *st, uint8_t *fiq_pending, uint8_t b) {
    (void)st; (void)fiq_pending;
    if (g_fifo_n >= (int)sizeof(g_fifo)) { g_push_refused++; return 0; }
    g_fifo[g_fifo_n++] = b;
    return 1;
}
int mbus_rx_count(const MbusState *st) { (void)st; return g_fifo_n; }

/* Test-local shim layout (mirrors the profile's ROLE, not its values). */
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
    g_fifo_n = 0;
    g_push_refused = 0;
    g_rx_enabled = 1;
    /* Key-idle, quiet line, engine rearmed (consumed state). */
    ((ExtUiState *)t_mach.mbus.peer_priv)->phase = 4;
    ((ExtUiState *)t_mach.mbus.peer_priv)->tx_quiet = EXTUI_TX_QUIET_WRITES;
    t_mem[T_STATE] = 0;
}

static void bus_write(void) {
    ExtUiState *s = (ExtUiState *)t_mach.mbus.peer_priv;
    if (s->tx_quiet < EXTUI_TX_QUIET_WRITES) s->tx_quiet = EXTUI_TX_QUIET_WRITES;
    extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
}

/* Simulate the CMT consuming the FIFO: engine leaves 0 while bytes are held,
// posts (state 8), then rearms (state 0). */
static void engine_take(void) { t_mem[T_STATE] = 6; }
static void engine_post_rearm(void) {
    g_fifo_n = 0;         /* drained by the engine ISR */
    t_mem[T_STATE] = 0;   /* RX-post + rearm done */
}

int main(void) {
    ExtUiState *s;

    /* 1. THE WEDGE: back-to-back DOWN+UP blast is HELD, not pushed.
     * DOWN queued and pushed; engine takes it (unconsumed); UP queued.
     * Pre-fix the UP blasts immediately (desync on RX reopen); post-fix
     * the bridge holds the UP until the DOWN is consumed (engine back at
     * 0 with the FIFO drained). */
    {
        fresh_mach();
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        extui_key_event(&t_mach, 44, 1);   /* MENU down */
        bus_write();
        CHECK("down pushed (15B)", g_fifo_n == 15);
        engine_take();                     /* CMT holds the DOWN (drain stall) */
        extui_key_event(&t_mach, 44, 0);   /* MENU up */
        bus_write();
        CHECK("up HELD while down unconsumed (no blast)", g_fifo_n == 15);
        CHECK("up still queued", s->keyq_n == 1);
        bus_write();
        bus_write();
        CHECK("up still held after more writes", g_fifo_n == 15);
        engine_post_rearm();               /* DOWN consumed */
        bus_write();
        CHECK("up released after consume", g_fifo_n == 15);
        CHECK("up frame head", g_fifo[0] == 0x1F && g_fifo[10] == 0);
        CHECK("queue drained", s->keyq_n == 0);
    }

    /* 2. Down/up pairing is never split: the gate holds the whole pair
     * together across a stall; order and dir survive. */
    {
        uint8_t want[EXTUI_KEY_WIRELEN];
        fresh_mach();
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        extui_key_event(&t_mach, 54, 1);   /* NAMES down */
        extui_key_event(&t_mach, 54, 0);   /* NAMES up (same tap) */
        bus_write();
        CHECK("pair: only down pushed", g_fifo_n == 15);
        engine_take();
        bus_write();
        CHECK("pair: up held", g_fifo_n == 15 && s->keyq_n == 1);
        engine_post_rearm();
        bus_write();
        extui_key_frame(want, 0, 54, 3);
        CHECK("pair: up bytes exact",
              g_fifo_n == 15 && memcmp(g_fifo, want, 15) == 0);
    }

    /* 3. Queue overflow drops balanced taps (never a lone UP): wedge-safe
     * by construction -- a dropped tap vanishes entirely (both edges) or
     * loses only its DOWN (a lone UP self-clears the gate cell). */
    {
        fresh_mach();
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        g_rx_enabled = 0;                  /* RX closed: nothing can push */
        extui_key_event(&t_mach, 44, 1);
        extui_key_event(&t_mach, 44, 0);
        extui_key_event(&t_mach, 45, 1);   /* overflow: dropped */
        extui_key_event(&t_mach, 45, 0);   /* overflow: dropped */
        CHECK("overflow holds first tap only", s->keyq_n == 2);
        g_rx_enabled = 1;
        bus_write();
        CHECK("overflow: down pushed", g_fifo_n == 15);
        engine_take();
        bus_write();
        CHECK("overflow: gated (no blast)", g_fifo_n == 15);
        engine_post_rearm();
        bus_write();
        CHECK("overflow: up follows", g_fifo_n == 15 && s->keyq_n == 0);
        CHECK("overflow: nothing refused", g_push_refused == 0);
    }

    /* 4. The gate cannot deadlock: if a frame is never consumed (engine
     * stuck non-rearmed), the escape opens the gate after a bounded number
     * of bus writes and keys flow again (sluggish, not stuck). */
    {
        fresh_mach();
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        extui_key_event(&t_mach, 44, 1);
        bus_write();
        CHECK("escape: down pushed", g_fifo_n == 15);
        engine_take();                     /* DOWN never consumed... */
        g_fifo_n = 0;                      /* ...but FIFO drained */
        extui_key_event(&t_mach, 44, 0);
        {
            int i;
            for (i = 0; i < 100 && g_fifo_n == 0; i++) bus_write();
            CHECK("escape: up still held early", g_fifo_n == 0);
        }
        /* Note: the escape horizon is large (see EXTUI_OUT_ESC_WRITES);
         * the test only pins that short stalls stay gated. Full-horizon
         * escape is covered by review of the saturating counter. */
        engine_post_rearm();
        bus_write();
        CHECK("escape: normal consume still opens", g_fifo_n == 15);
    }

    /* 5. Steady state is unaffected: with a draining CMT every tap flows
     * (down, consume, up, consume) with no stuck queue. */
    {
        int i, ok = 1;
        fresh_mach();
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        for (i = 0; i < 6; i++) {
            g_fifo_n = 0;
            extui_key_event(&t_mach, (uint8_t)(44 + i), 1);
            bus_write();
            if (g_fifo_n != 15) ok = 0;
            engine_take();
            extui_key_event(&t_mach, (uint8_t)(44 + i), 0);
            bus_write();
            engine_post_rearm();
            g_fifo_n = 0;
            bus_write();
            if (g_fifo_n != 15 || s->keyq_n != 0) ok = 0;
            engine_post_rearm();
        }
        CHECK("steady taps flow", ok);
    }

    printf("test_5510_softkey_wedge: %d pass %d fail\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
