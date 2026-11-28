// 5510 digit bridge — regression test (native, gcc).
//
// Pins the shimmed-vs-genuine boundary of the EXT-UI daughterboard key
// bridge (src/hw/extui/extui.[ch], tables in src/models/5510/keymap.c):
//   - the builder emits GENUINE wire bytes ([0]=0x1F head, valid XOR ck);
//   - the shim matcher accepts exactly the labeled key-frame shape and the
//     patch flips ONLY [0] (0x1F->0x1E) inside the RX-post window;
//   - the key queue + pump serve queued events FIFO as wire frames.
// DEBT ledger: src/hw/extui/extui.h (D1 [0]-patch, D2 [8], D3 [11], D4 map,
// D5 seq). If this test fails after an extui/profile edit, the labeled shim
// bytes changed shape — update the ledger + the profile comment, not just
// the test.
//
// Links the REAL extui.c against stub mbus/host functions and test-local
// profile addresses (the SHAPE is pinned here; the profile's address values
// are pinned by the 5510/5510hold boot gates).

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "hw/extui/extui.h"
#include "hw/mad2/mad2.h"
#include "hw/mad2/mmio.h"
#include "models/5510/keymap.h"   /* REAL 5510 tables (keymap.c is linked in) */

static int g_pass, g_fail;

#define CHECK(desc, cond) do { \
    if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s (line %d)\n", desc, __LINE__); } \
} while (0)

/* --- Stubs: mbus host feed (scripted) + profile shim addresses (local) --- */
static int g_rx_enabled = 0;
static uint8_t g_pushed[64];
static int g_pushed_n = 0;

int mbus_rx_enabled(const MbusState *st) { (void)st; return g_rx_enabled; }
int mbus_rx_push(MbusState *st, uint8_t *fiq_pending, uint8_t b) {
    (void)st; (void)fiq_pending;
    if (g_pushed_n < (int)sizeof(g_pushed)) g_pushed[g_pushed_n++] = b;
    return 1;
}
/* The D6 pacing gate reads the RX FIFO level: this test's scripted host
 * drains instantly, so the level is always 0 (gate transparent here;
 * pacing itself is pinned by tests/test_5510_softkey_wedge.c). */
int mbus_rx_count(const MbusState *st) { (void)st; return 0; }

/* Test-local shim layout (mirrors the profile's ROLE, not its values):
 * engine state/count + framebuf + stage-1 flag inside a small fake mem. */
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

static uint8_t xor_all(const uint8_t *b, int n) {
    uint8_t c = 0;
    for (int i = 0; i < n; i++) c ^= b[i];
    return c;
}

static void fresh_mach(void) {
    memset(&t_mach, 0, sizeof t_mach);
    memset(t_mem, 0, sizeof t_mem);
    t_mach.mem = t_mem;
    t_mach.mem_mask = T_MEMSZ - 1;
    g_pushed_n = 0;
}

int main(void) {
    /* 1. Builder: genuine wire bytes, exact labeled shape. */
    {
        uint8_t f[EXTUI_KEY_WIRELEN];
        int n = extui_key_frame(f, 1, 8, 2);
        CHECK("wire len", n == 15);
        CHECK("genuine head (D1 boundary)", f[0] == 0x1F);
        CHECK("dst/src/type", f[1] == 0x00 && f[2] == 0x28 && f[3] == 0x00);
        CHECK("len", f[4] == 0x00 && f[5] == EXTUI_KEY_PAYLEN);
        CHECK("mbox/marker", f[6] == 0xD2 && f[7] == 0x42);
        CHECK("tran0 (D2)", f[8] == 0x00);
        CHECK("opcode", f[9] == EXTUI_KEY_OPCODE);
        CHECK("dir", f[EXTUI_KEY_O_DIR] == 1);
        CHECK("pad0 (D3)", f[11] == 0x00);
        CHECK("rawkey", f[EXTUI_KEY_O_RAW] == 8);
        CHECK("seq (D5)", f[EXTUI_KEY_O_SEQ] == 2);
        CHECK("genuine ck", f[14] == xor_all(f, 14));
        /* Up encoding + extended rawkey (>=0x80) shapes. */
        extui_key_frame(f, 0, 0x83, 9);
        CHECK("up dir", f[EXTUI_KEY_O_DIR] == 0);
        CHECK("ext raw", f[EXTUI_KEY_O_RAW] == 0x83 && f[14] == xor_all(f, 14));
    }

    /* 2. Matcher: accepts builder images, rejects every mutation. */
    {
        uint8_t f[EXTUI_KEY_WIRELEN], img[EXTUI_KEY_WIRELEN];
        memset(t_mem, 0, sizeof t_mem);
        extui_key_frame(f, 1, 44, 3);
        memcpy(img, f, sizeof img);
        memcpy(&t_mem[T_FB], img, sizeof img);
        CHECK("match down", extui_shim_key_match(t_mem, T_MEMSZ - 1, T_FB) == 1);
        extui_key_frame(f, 0, 0x83, 4);
        memcpy(&t_mem[T_FB], f, sizeof f);
        CHECK("match up/ext", extui_shim_key_match(t_mem, T_MEMSZ - 1, T_FB) == 1);
        /* Mutations (each must reject). */
        memcpy(&t_mem[T_FB], img, sizeof img);
        t_mem[T_FB + 14] ^= 0xFF;
        CHECK("reject bad ck", extui_shim_key_match(t_mem, T_MEMSZ - 1, T_FB) == 0);
        memcpy(&t_mem[T_FB], img, sizeof img);
        t_mem[T_FB + EXTUI_KEY_O_DIR] = 2;
        CHECK("reject dir2", extui_shim_key_match(t_mem, T_MEMSZ - 1, T_FB) == 0);
        memcpy(&t_mem[T_FB], img, sizeof img);
        t_mem[T_FB + 11] = 1;
        CHECK("reject pad1", extui_shim_key_match(t_mem, T_MEMSZ - 1, T_FB) == 0);
        memcpy(&t_mem[T_FB], img, sizeof img);
        t_mem[T_FB + 9] = 6;
        CHECK("reject op6", extui_shim_key_match(t_mem, T_MEMSZ - 1, T_FB) == 0);
        memcpy(&t_mem[T_FB], img, sizeof img);
        t_mem[T_FB + 5] = 5;
        CHECK("reject len5", extui_shim_key_match(t_mem, T_MEMSZ - 1, T_FB) == 0);
        memcpy(&t_mem[T_FB], img, sizeof img);
        t_mem[T_FB] = 0x1E;
        CHECK("reject already-patched (one-shot)",
              extui_shim_key_match(t_mem, T_MEMSZ - 1, T_FB) == 0);
    }

    /* 3. Shim patch via the bus write hook: flips ONLY [0], only in-window. */
    {
        uint8_t f[EXTUI_KEY_WIRELEN];
        fresh_mach();
        /* phase>=1 + armed path: force phase 4 (key-idle), RX on. */
        ((ExtUiState *)t_mach.mbus.peer_priv)->phase = 4;
        g_rx_enabled = 1;
        extui_key_frame(f, 1, 8, 2);
        memcpy(&t_mem[T_FB], f, sizeof f);
        t_mem[T_STATE] = 6;         /* engine payload stage */
        t_mem[T_STATE + 6] = 0;     /* remaining-count == 0 */
        t_mem[T_STATE + 7] = 0;
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        CHECK("patch flips [0]", t_mem[T_FB] == 0x1E);
        CHECK("patch spares [1]", t_mem[T_FB + 1] == f[1]);
        CHECK("patch spares raw", t_mem[T_FB + EXTUI_KEY_O_RAW] == 8);
        CHECK("patch spares ck", t_mem[T_FB + 14] == f[14]);
        /* Out-of-window: mid-assembly (count!=0) must not patch. */
        fresh_mach();
        ((ExtUiState *)t_mach.mbus.peer_priv)->phase = 4;
        g_rx_enabled = 1;
        memcpy(&t_mem[T_FB], f, sizeof f);
        t_mem[T_STATE] = 6;
        t_mem[T_STATE + 6] = 3;
        t_mem[T_STATE + 7] = 0;
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        CHECK("no patch mid-assembly", t_mem[T_FB] == 0x1F);
    }

    /* 4. Queue + pump: FIFO key events become wire frames (seq 2,3,...). */
    {
        uint8_t want[EXTUI_KEY_WIRELEN];
        ExtUiState *s;
        fresh_mach();
        s = (ExtUiState *)t_mach.mbus.peer_priv;
        s->phase = 4;
        s->tx_quiet = EXTUI_TX_QUIET_WRITES;   /* quiet line */
        g_rx_enabled = 1;
        extui_key_event(&t_mach, 8, 1);
        extui_key_event(&t_mach, 8, 0);
        extui_key_event(&t_mach, 9, 1);        /* overflow: dropped */
        CHECK("queue depth 2", s->keyq_n == 2);
        extui_key_frame(want, 1, 8, 2);
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        CHECK("frame0 pushed", g_pushed_n == 15);
        CHECK("frame0 bytes", memcmp(g_pushed, want, 15) == 0);
        CHECK("queue drains", s->keyq_n == 1);
        g_pushed_n = 0;
        s->tx_quiet = EXTUI_TX_QUIET_WRITES;
        extui_key_frame(want, 0, 8, 3);
        extui_bus_ops.write(&t_mach, MMIO_BASE + 0x2Cu, 1, 0);
        CHECK("frame1 pushed", g_pushed_n == 15);
        CHECK("frame1 bytes+seq", memcmp(g_pushed, want, 15) == 0);
        CHECK("queue empty", s->keyq_n == 0);
    }

    /* 5. Full-QWERTY KeyId->raw table (REAL keymap.c values, DEBT D4).
     * Every entry is a firmware mov r4,#K in the DOWN/UP dispatchers
     * (0x313D84/0x313B2C, both fully enumerated) or an EXT default posting
     * (43,raw); see the table comment in src/models/5510/keymap.c. */
    {
        static const struct { int id, raw; } kv[] = {
            {KK_1,11},{KK_2,8},{KK_3,9},{KK_4,13},{KK_5,17},
            {KK_6,21},{KK_7,18},{KK_8,20},{KK_9,16},{KK_0,15},
            {KK_STAR,37},                       /* EKEY_ASTERISK, NOT 56 (CHR) */
            {KK_SOFT1,44},{KK_SOFT2,54},{KK_UP,46},{KK_DOWN,45},
            {KK_VOLUP,52},{KK_VOLDOWN,51},      /* NOTE: 51=DOWN, 52=UP */
            {KK_SPACE,43},{KK_SHIFT,49},{KK_CHR,56},
            {KK_RADIO,53},{KK_PLAYER,50},
            {KK_PLUS,36},{KK_COMMA,31},{KK_DOT,34},
            {KK_COLON,29},{KK_QUESTION,32},
            {KK_A,7},{KK_B,38},{KK_C,41},{KK_D,2},{KK_E,6},
            {KK_F,5},{KK_G,3},{KK_H,28},{KK_I,27},{KK_J,25},
            {KK_K,33},{KK_L,30},{KK_M,35},{KK_N,24},{KK_O,23},
            {KK_P,22},{KK_Q,14},{KK_R,12},{KK_S,1},{KK_T,10},
            {KK_U,26},{KK_V,40},{KK_W,4},{KK_X,39},{KK_Y,19},
            {KK_Z,42},
        };
        int all_ok = 1, i, j;
        for (i = 0; i < (int)(sizeof(kv)/sizeof(kv[0])); i++)
            if (extui_5510_rawkey(kv[i].id) != kv[i].raw) all_ok = 0;
        CHECK("all 53 mapped KeyIds hit firmware raw", all_ok);
        CHECK("HASH unmapped (no # producer)", extui_5510_rawkey(KK_HASH) < 0);
        /* Bottom-row truth: */ CHECK("SLASH dead (no / producer)",
              extui_5510_rawkey(KK_SLASH) < 0 &&
              extui_5510_rawkey_by_line(3, 7) < 0);
        /* */ CHECK("*/# seat: 37 bare, 36 shift-held",
              keymap_5510_star_raw(0) == 37 && keymap_5510_star_raw(1) == 36 &&
              keymap_5510_star_raw(42) == 36);
        CHECK("SEND unmapped (no call keys)", extui_5510_rawkey(KK_SEND) < 0);
        CHECK("END unmapped (no call keys)", extui_5510_rawkey(KK_END) < 0);
        CHECK("PWR matrix-only", extui_5510_rawkey(KK_PWR) < 0);
        CHECK("wheel unmapped",
              extui_5510_rawkey(KK_WHEEL_UP) < 0 &&
              extui_5510_rawkey(KK_WHEEL_DOWN) < 0 &&
              extui_5510_rawkey(KK_WHEEL_PRESS) < 0);
        CHECK("id bounds rejected",
              extui_5510_rawkey(KK_NONE) < 0 &&
              extui_5510_rawkey(KK_COUNT) < 0 &&
              extui_5510_rawkey(999) < 0);
        /* Shape: 55 lines, unique (row,col), by_line round-trips. */
        CHECK("line count", keylines_5510_n == KEYLINES_5510_N &&
              KEYLINES_5510_N == 55);
        {
            int seen[8][8], dup = 0, rt = 1;
            memset(seen, 0, sizeof seen);
            for (i = 0; i < keylines_5510_n; i++) {
                int r = keylines_5510[i].row & 7, c = keylines_5510[i].col & 7;
                if (seen[r][c]) dup = 1;
                seen[r][c] = 1;
                if (extui_5510_rawkey_by_line(r, c) !=
                    extui_5510_rawkey(keylines_5510[i].id)) rt = 0;
            }
            CHECK("lines unique per (row,col)", !dup);
            CHECK("by_line round-trips every line", rt);
            CHECK("spare seats unmapped",
                  extui_5510_rawkey_by_line(4, 2) < 0 &&  /* freed by # removal */
                  extui_5510_rawkey_by_line(4, 6) < 0 &&
                  extui_5510_rawkey_by_line(4, 7) < 0);
            /* Column 1 (the PWR line) seats only PWR + the legacy DOWN seat:
             * a stuck matrix bit elsewhere can never ghost PWR. */
            {
                int col1_ok = 1;
                for (i = 0; i < keylines_5510_n; i++)
                    if ((keylines_5510[i].col & 7) == 1 &&
                        keylines_5510[i].id != KK_PWR &&
                        keylines_5510[i].id != KK_DOWN) col1_ok = 0;
                CHECK("col 1 holds only PWR+DOWN", col1_ok);
            }
            /* Every mapped id has a line (emu_keyline must find it) and no
             * line id is out of range. */
            {
                int cov = 1;
                for (i = 0; i < (int)(sizeof(kv)/sizeof(kv[0])); i++) {
                    int found = 0;
                    for (j = 0; j < keylines_5510_n; j++)
                        if (keylines_5510[j].id == kv[i].id) found = 1;
                    if (!found) cov = 0;
                }
                for (j = 0; j < keylines_5510_n; j++)
                    if (keylines_5510[j].id <= KK_NONE ||
                        keylines_5510[j].id >= KK_COUNT) cov = 0;
                CHECK("mapped ids all have lines; ids in range", cov);
            }
        }
    }

    printf("test_5510_digit_bridge: %d pass %d fail\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
