// Opt-in, read-only watch tooling used by tools/nav.mjs.
#include <emscripten.h>

#include <stddef.h>
#include <stdint.h>

#include "web/diagnostics.h"

#define SNAP_WATCH_N 6
#define SNAP_RANGE_N 4
#define SNAP_RANGE_MAX 64
#define SNAP_STRING_MAX 96
#define SNAP_RING_N 32
#define WRRANGE_MAX 64u
#define WRRING_N 4096u

typedef struct {
    uint32_t pc, regs[16], cpsr, string_addr;
    uint8_t string[SNAP_STRING_MAX];
    uint32_t range_addr[SNAP_RANGE_N];
    uint8_t range_len[SNAP_RANGE_N];
    uint8_t range[SNAP_RANGE_N][SNAP_RANGE_MAX];
    double step;
} WebWatchSnapshot;

typedef struct {
    uint32_t addr, pc, step, oldv, newv;
    uint8_t size;
} WebWriteEvent;

typedef struct {
    DCT3Core* core;
    uint32_t snap_pc[SNAP_WATCH_N];
    int snap_any;
    uint32_t snap_range_addr[SNAP_RANGE_N];
    uint8_t snap_range_len[SNAP_RANGE_N];
    WebWatchSnapshot snap_ring[SNAP_RING_N];
    uint32_t snap_w;
    WebWriteEvent wr_events[WRRING_N];
    uint32_t wr_addr, wr_len, wr_head, wr_count, wr_dropped, step;
    int wr_attach_pending;
} WebDiagnostics;

static WebDiagnostics g_diag;

static void web_write_range_trace(void* ctx, uint32_t pc, uint32_t addr, int size,
                                  uint32_t oldv, uint32_t newv, int is_write) {
    WebDiagnostics* diag = (WebDiagnostics*)ctx;
    if (!is_write || size <= 0 || !diag->wr_len) return;
    uint64_t lo = addr, hi = lo + (uint32_t)size;
    uint64_t watch_lo = diag->wr_addr, watch_hi = watch_lo + diag->wr_len;
    if (lo >= watch_hi || hi <= watch_lo) return;

    WebWriteEvent* e = &diag->wr_events[diag->wr_head];
    e->addr = addr; e->size = (uint8_t)size; e->pc = pc;
    e->step = diag->step; e->oldv = oldv; e->newv = newv;
    diag->wr_head = (diag->wr_head + 1u) % WRRING_N;
    if (diag->wr_count < WRRING_N) diag->wr_count++;
    else diag->wr_dropped++;
}

static void web_diag_attach(DCT3Core* core) {
    if (!core) return;
    g_diag.core = core;
    dct3_set_mem_trace(core, &g_diag, g_diag.wr_len ? web_write_range_trace : NULL, 0);
}

static void web_diag_wrrange_on(uint32_t addr, uint32_t len) {
    g_diag.wr_addr = addr; g_diag.wr_len = 0;
    if (len > 0 && len <= WRRANGE_MAX && addr < DCT3_RAM_SIZE &&
        (uint64_t)addr + len <= DCT3_RAM_SIZE) g_diag.wr_len = len;
    g_diag.wr_head = g_diag.wr_count = g_diag.wr_dropped = 0;
    g_diag.wr_attach_pending = 1;
}

void web_diag_step(DCT3Core* core, struct ARMCore* cpu, uint8_t* mem,
                   uint32_t mem_mask, double step) {
    if (g_diag.core != core || g_diag.wr_attach_pending) {
        web_diag_attach(core);
        g_diag.wr_attach_pending = 0;
    }
    g_diag.step = (uint32_t)step;
    if (!g_diag.snap_any) return;

    uint32_t pc = (uint32_t)cpu->gprs[15] - (cpu->cpsr.t ? 4u : 8u);
    int matched = 0;
    for (int k = 0; k < SNAP_WATCH_N; ++k) {
        if (g_diag.snap_pc[k] && pc == g_diag.snap_pc[k]) { matched = 1; break; }
    }
    if (!matched || g_diag.snap_w >= SNAP_RING_N) return;

    WebWatchSnapshot* s = &g_diag.snap_ring[g_diag.snap_w++];
    s->pc = pc; s->step = step;
    for (int k = 0; k < 16; ++k) s->regs[k] = (uint32_t)cpu->gprs[k];
    s->cpsr = cpu->cpsr.packed; s->string_addr = (uint32_t)cpu->gprs[0];
    for (int k = 0; k < SNAP_STRING_MAX - 1; ++k) {
        uint8_t b = mem[(s->string_addr + (uint32_t)k) & mem_mask];
        s->string[k] = b;
        if (!b) break;
    }
    s->string[SNAP_STRING_MAX - 1] = 0;
    for (int r = 0; r < SNAP_RANGE_N; ++r) {
        uint32_t a = g_diag.snap_range_addr[r];
        if (a & 0x80000000u) a = (uint32_t)cpu->gprs[13] + (a & 0x7FFFFFFFu);
        s->range_addr[r] = a; s->range_len[r] = g_diag.snap_range_len[r];
        for (int k = 0; k < s->range_len[r]; ++k)
            s->range[r][k] = mem[(a + (uint32_t)k) & mem_mask];
    }
}

EMSCRIPTEN_KEEPALIVE
void dct3_web_snap_clear(void) {
    for (int i = 0; i < SNAP_WATCH_N; ++i) g_diag.snap_pc[i] = 0;
    for (int i = 0; i < SNAP_RANGE_N; ++i) {
        g_diag.snap_range_addr[i] = 0; g_diag.snap_range_len[i] = 0;
    }
    g_diag.snap_w = 0; g_diag.snap_any = 0;
}

EMSCRIPTEN_KEEPALIVE
void dct3_web_snap_watch(int slot, uint32_t pc) {
    if (slot < 0 || slot >= SNAP_WATCH_N) return;
    g_diag.snap_pc[slot] = pc & ~1u;
    if (pc) g_diag.snap_any = 1;
}

EMSCRIPTEN_KEEPALIVE
void dct3_web_snap_range(int slot, uint32_t addr, int len) {
    if (slot < 0 || slot >= SNAP_RANGE_N) return;
    if (len < 0) len = 0;
    if (len > SNAP_RANGE_MAX) len = SNAP_RANGE_MAX;
    g_diag.snap_range_addr[slot] = addr;
    g_diag.snap_range_len[slot] = (uint8_t)len;
}

static WebWatchSnapshot* snap_at(int i) {
    return i >= 0 && (uint32_t)i < g_diag.snap_w && i < SNAP_RING_N
        ? &g_diag.snap_ring[i] : NULL;
}

EMSCRIPTEN_KEEPALIVE double dct3_web_snap_count(void) { return (double)g_diag.snap_w; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_snap_pc(int i) { WebWatchSnapshot* s = snap_at(i); return s ? s->pc : 0; }
EMSCRIPTEN_KEEPALIVE double dct3_web_snap_step(int i) { WebWatchSnapshot* s = snap_at(i); return s ? s->step : 0; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_snap_reg(int i, int r) { WebWatchSnapshot* s = snap_at(i); return s && r >= 0 && r < 16 ? s->regs[r] : 0; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_snap_cpsr(int i) { WebWatchSnapshot* s = snap_at(i); return s ? s->cpsr : 0; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_snap_string_addr(int i) { WebWatchSnapshot* s = snap_at(i); return s ? s->string_addr : 0; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_snap_string_byte(int i, int b) { WebWatchSnapshot* s = snap_at(i); return s && b >= 0 && b < SNAP_STRING_MAX ? s->string[b] : 0; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_snap_range_addr(int i, int r) { WebWatchSnapshot* s = snap_at(i); return s && r >= 0 && r < SNAP_RANGE_N ? s->range_addr[r] : 0; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_snap_range_len(int i, int r) { WebWatchSnapshot* s = snap_at(i); return s && r >= 0 && r < SNAP_RANGE_N ? s->range_len[r] : 0; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_snap_range_byte(int i, int r, int b) { WebWatchSnapshot* s = snap_at(i); return s && r >= 0 && r < SNAP_RANGE_N && b >= 0 && b < SNAP_RANGE_MAX ? s->range[r][b] : 0; }

EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_wrrange_count(void) { return g_diag.wr_count; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_wrrange_dropped(void) { return g_diag.wr_dropped; }
static WebWriteEvent* web_write_event_at(int i) {
    if (i < 0 || (uint32_t)i >= g_diag.wr_count) return NULL;
    uint32_t first = (g_diag.wr_head + WRRING_N - g_diag.wr_count) % WRRING_N;
    return &g_diag.wr_events[(first + (uint32_t)i) % WRRING_N];
}
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_wrrange_addr(int i) { WebWriteEvent* e = web_write_event_at(i); return e ? e->addr : 0u; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_wrrange_size(int i) { WebWriteEvent* e = web_write_event_at(i); return e ? e->size : 0u; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_wrrange_pc(int i) { WebWriteEvent* e = web_write_event_at(i); return e ? e->pc : 0u; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_wrrange_step(int i) { WebWriteEvent* e = web_write_event_at(i); return e ? e->step : 0u; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_wrrange_old(int i) { WebWriteEvent* e = web_write_event_at(i); return e ? e->oldv : 0u; }
EMSCRIPTEN_KEEPALIVE uint32_t dct3_web_wrrange_new(int i) { WebWriteEvent* e = web_write_event_at(i); return e ? e->newv : 0u; }

EMSCRIPTEN_KEEPALIVE
void dct3_web_wrrange_on(uint32_t addr, uint32_t len) {
    web_diag_wrrange_on(addr, len);
}
