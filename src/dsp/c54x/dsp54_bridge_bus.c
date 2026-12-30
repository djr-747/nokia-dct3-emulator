/* Observe only normalized, accepted host transfers. These callbacks
 * receive the data port and current clocks, with no bridge layout. */
#include "dsp54_bridge_bus.h"
#include "dsp54_bridge_diag.h"
#include "dct3_dsp54.h"
#include "dsp/host/dsp_comm_trace.h"
#include "dsp/host/dsp_hpi.h"
#include "dsp/host/dsp_hpi_trace.h"

/* ---- COMMLOG: unified MCU<->DSP comms trace (DSP54_COMMLOG) ---- */
static uint16_t g_rd_last[0x100];
static uint8_t  g_rd_seen[0x100];

int dsp54_diag_commlog_level(void)
{
    return dsp54_comm_trace_level();
}

static int cl_is_signal(uint32_t k) {
    // MBOX0/MBOX1 (0x7F/0x80) are the per-block upload ping-pong (~4 writes/block) — level 2 only.
    // 0x54/0x55 = the host-command API channel (request word [0x100A8]=port1-read / accept mask
    // [0x100AA]=port2 — the settled mapping, what CMDLEVEL watches); 0x70 = the [0x870] API
    // mailbox (vec25 doorbell command cell); 0x5D = the [0x85D] audio/tone command.
    return k==0x02 || k==0x03 || k==0x52 || k==0x53 || k==0x54 || k==0x55 || k==0x5D ||
           k==0x70 || k==0x71 || k==0x72 ||
           (k>=0x7B && k<=0x7E) || k==0x81 || k==0xE4 || k==0xE5;
}

static void log_read(int lvl, struct Dsp54* dsp, uint64_t dsp_steps,
                     uint32_t mcu_pc, uint32_t addr)
{
    if (!dsp || !dsp_hpi_host_contains(addr)) return;
    uint32_t k = dsp_hpi_host_index(addr);
    int interesting = (k==0x02||k==0x03||k==0x71||k==0x72||k==0xE4||k==0xE5
                       || (lvl>=2 && (k==0x7F||k==0x80||k==0x81)));
    if (!(interesting && k < 0x100)) return;
    uint16_t cur = dsp54_diag_data_peek(dsp, (uint16_t)(0x800u + k));
    if (!g_rd_seen[k] || g_rd_last[k] != cur) {
        Dsp54CommTraceEvent event = {0};

        g_rd_seen[k] = 1; g_rd_last[k] = cur;
        event.kind = DSP54_COMM_TRACE_READ;
        event.dsp_steps = dsp_steps;
        event.addr = addr;
        event.word_index = k;
        event.value = cur;
        event.mcu_pc = mcu_pc;
        dsp54_comm_trace_emit(&event);
    }
}

static void log_write(int lvl, uint64_t dsp_steps, uint32_t mcu_pc,
                      uint32_t addr, int size, uint32_t value)
{
    int emit = 0;
    uint16_t v16 = (size >= 2) ? (uint16_t)value : (uint16_t)(value & 0xFF);
    Dsp54CommTraceEvent event = {0};

    event.dsp_steps = dsp_steps;
    event.addr = addr;
    event.value = v16;
    event.mcu_pc = mcu_pc;
    if (addr == 0x00020002u) {
        event.kind = DSP54_COMM_TRACE_RESET_CTRL;
        emit = 1;
    } else if (addr == 0x00020003u) {
        event.kind = DSP54_COMM_TRACE_CTSI_WDT;
        emit = 1;
    } else if (addr == 0x00030000u || addr == 0x00030001u) {
        /* DSPIF HPIC access; the separate MCU ARM FIQ block is at 0x20008..0x2000B. */
        event.kind = DSP54_COMM_TRACE_DSPINT;
        emit = 1;
    } else if (dsp_hpi_host_contains(addr)) {
        uint32_t k = dsp_hpi_host_index(addr);
        if (lvl >= 2 || cl_is_signal(k)) {
            event.kind = DSP54_COMM_TRACE_HPI_WRITE;
            event.word_index = k;
            emit = 1;
        } else {
            return;
        }
    }
    if (emit)
        dsp54_comm_trace_emit(&event);
}

void dsp54_diag_commlog_portr(uint64_t dsp_steps, unsigned pa, uint16_t rv)
{
    if (!dsp54_diag_commlog_level()) return;
    static unsigned nrd; if (++nrd <= 256)
    {
        Dsp54CommTraceEvent event = {
            .kind = DSP54_COMM_TRACE_PORTR,
            .dsp_steps = dsp_steps,
            .value = rv,
            .dsp_pc = dsp54_diag_pc(),
            .pa = (uint16_t)pa,
        };
        dsp54_comm_trace_emit(&event);
    }
}

void dsp54_diag_commlog_portw(uint64_t dsp_steps, unsigned pa, uint16_t val)
{
    if (!dsp54_diag_commlog_level()) return;
    Dsp54CommTraceEvent event = {
        .kind = DSP54_COMM_TRACE_PORTW,
        .dsp_steps = dsp_steps,
        .value = val,
        .dsp_pc = dsp54_diag_pc(),
        .pa = (uint16_t)pa,
    };
    dsp54_comm_trace_emit(&event);
}

void dsp54_diag_hint(const Dsp54 *dsp, uint64_t dsp_steps, uint64_t edge, int log)
{
    if (log) dsp54_dspif_hint_emit(dsp_steps, edge);
    if (!dsp54_diag_commlog_level())
        return;
    Dsp54Status status;
    dsp54_diag_status(dsp, &status);
    Dsp54CommTraceEvent event = {
        .kind = DSP54_COMM_TRACE_HINT,
        .dsp_steps = dsp_steps,
        .edge = edge,
        .dsp_pc = status.pc,
    };
    dsp54_comm_trace_emit(&event);
}

void dsp54_diag_commlog_ringtick(struct Dsp54* dsp, uint64_t dsp_steps)
{
    if (!dsp54_diag_commlog_level() || !dsp) return;
    static const uint16_t W[] = { 0xE4, 0xE5, 0x02, 0x03, 0x71 };
    static uint16_t last[5]; static uint8_t seen[5];
    for (int i = 0; i < 5; i++) {
        uint16_t cur = dsp54_diag_data_peek(dsp, (uint16_t)(0x800u + W[i]));
        if (!seen[i] || last[i] != cur) {
            if (seen[i]) {
                Dsp54CommTraceEvent event = {
                    .kind = DSP54_COMM_TRACE_RINGTICK,
                    .dsp_steps = dsp_steps,
                    .word_index = W[i],
                    .value = cur,
                    .old_value = last[i],
                    .dsp_pc = dsp54_diag_pc(),
                };
                dsp54_comm_trace_emit(&event);
            }
            seen[i] = 1; last[i] = cur;
        }
    }
}

/* Observers run after address normalization and before device side effects. */
static void audit(Dsp54 *dsp, const DspHostServices *svc, int level,
                  bool write, uint32_t addr, int size, uint32_t value)
{
    (void)dsp; (void)level;
    dsp54_dspif_audit_emit(svc->clock.dsp_steps, svc->observer.mcu_pc,
                           write ? "WR" : "RD", addr, size, value);
}

static void comm(Dsp54 *dsp, const DspHostServices *svc, int level,
                 bool write, uint32_t addr, int size, uint32_t value)
{
    if (write)
        log_write(level, svc->clock.dsp_steps, svc->observer.mcu_pc,
                  addr, size, value);
    else
        log_read(level, dsp, svc->clock.dsp_steps, svc->observer.mcu_pc, addr);
}

void dsp54_bus_trace_bind(Dsp54BridgeBus *bus)
{
    bus->comm_level = dsp54_comm_trace_level();
    if (dsp54_dspif_audit_requested()) bus->taps[bus->count++] = audit;
    if (bus->comm_level) bus->taps[bus->count++] = comm;
}

void dsp54_bus_trace_tail(Dsp54 *dsp, uint64_t cycle, uint64_t start,
                         uint32_t addr, uint16_t value)
{
    static unsigned tc_n;
    if (tc_n >= 16384u || addr != 0x000100A4u || cycle < start) return;
    uint16_t tc_old = 0, tc_w0 = 0;
    unsigned tc_o, tc_w, tc_delta, tc_i;
    (void)dsp54_hpi_shared_read(dsp, 0x0852u, &tc_old);
    tc_o = ((unsigned)tc_old & 0xFFu) % 82u;
    tc_w = ((unsigned)value & 0xFFu) % 82u;
    tc_delta = (tc_w + 82u - tc_o) % 82u;
    DspHpiTraceEvent event = {0};
    event.kind = DSP_HPI_TRACE_MOTCH_HPI;
    event.host_cycle = cycle;
    event.tail_old = (uint16_t)tc_o;
    event.tail_new = (uint16_t)tc_w;
    event.delta = (uint16_t)tc_delta;
    event.word_count = (uint16_t)(tc_delta > 12u ? 12u : tc_delta);
    event.truncated = tc_delta > 12u;
    for (tc_i = 0; tc_i < tc_delta && tc_i < 12u; ++tc_i) {
        uint16_t tc_v = 0;
        (void)dsp54_hpi_shared_read(
            dsp, (uint16_t)(0x0800u + (tc_o + tc_i) % 82u),
            &tc_v);
        if (!tc_i) tc_w0 = tc_v;
        event.words[tc_i] = tc_v;
    }
    event.first_word = tc_w0;
    event.op = (uint8_t)(tc_w0 & 0xFFu);
    event.length = (uint8_t)((tc_w0 >> 8) & 0xFFu);
    dsp_hpi_trace_emit(&event);
    ++tc_n;
}
