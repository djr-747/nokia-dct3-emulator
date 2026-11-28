#include "dsp54_bridge_hpi.h"
#include "hw/mad2/mad2.h"
#include "dsp54_bridge_internal.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_prelude.h"
#include "dsp/host/dsp_hpi_trace.h"

static Dsp54BridgeRfCounterStamp hpi_counter_stamp(
    const Dsp54BridgeCtx *bridge)
{
    Dsp54BridgeRfCounterStamp stamp = { 0 };
    DspClock clock;

    if (!bridge)
        return stamp;
    /* HPI stores run between native DSP ticks; the scheduler refreshed this
     * value-only clock immediately before the current MCU instruction. */
    clock = bridge->tick_svc.clock;
    stamp.selected_protocol = bridge->selected_image_protocol;
    stamp.selected_protocol_valid = bridge->selected_image_protocol_valid;
    stamp.timer_enabled = (uint8_t)(bridge->slottimer_knob > 0);
    stamp.active_armed = bridge->rf_frame_counter.compare_armed;
    stamp.rtc_mono = clock.rtc_mono;
    stamp.host_cycle = bridge->sem.host_cycle;
    stamp.dsp_steps = clock.dsp_steps;
    stamp.active_deadline = bridge->slottimer_deadline;
    return stamp;
}

void dsp54_mcu_hpi_write(uint32_t a, uint16_t value)
{
    /* MO_TCH_DIAG: m2d MDISND-tail payload capture for the 6150 call-2 TCH
     * stall. The harness owns the cached numeric start-cycle policy. */
    {
        static uint64_t tc_start = 0;
        static unsigned long long tc_n = 0;
        const int tc_on = dsp_hpi_trace_motch_start(&tc_start);
        if (tc_on && tc_n < 16384u && a == 0x000100A4u) {
            unsigned long long hc = (unsigned long long)g_host_cycle;
            if (hc >= tc_start) {
                uint16_t tc_old = 0, tc_w0 = 0;
                unsigned tc_o, tc_w, tc_delta, tc_i;
                (void)dsp54_hpi_shared_read(g_dsp, 0x0852u, &tc_old);
                tc_o = ((unsigned)tc_old & 0xFFu) % 82u;
                tc_w = ((unsigned)value & 0xFFu) % 82u;
                tc_delta = (tc_w + 82u - tc_o) % 82u;
                DspHpiTraceEvent event = {0};
                event.kind = DSP_HPI_TRACE_MOTCH_HPI;
                event.host_cycle = hc;
                event.tail_old = (uint16_t)tc_o;
                event.tail_new = (uint16_t)tc_w;
                event.delta = (uint16_t)tc_delta;
                event.word_count = (uint16_t)(tc_delta > 12u ? 12u : tc_delta);
                event.truncated = tc_delta > 12u;
                for (tc_i = 0; tc_i < tc_delta && tc_i < 12u; ++tc_i) {
                    uint16_t tc_v = 0;
                    (void)dsp54_hpi_shared_read(
                        g_dsp, (uint16_t)(0x0800u + (tc_o + tc_i) % 82u),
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
        }
    }
    /* The independently latched timer request survives MCU stores; its DSP
     * acknowledgement is the path that clears it. */
    if (a == g_port1_addr) {
        uint16_t old_value = dsp54_hpi_read(g_dsp, g_port1_addr);
        uint16_t input_value = value;
        int independent_requests = dsp54_bridge_request_ports_independent(g_bc);

        if (!independent_requests) {
            slottimer_lazy();
            if (g_slottimer && (old_value & 0x0008u))
                value |= 0x0008u;
        }
        /* This row describes the shared API HPI payload cell only. On the
         * validated ROM6 path the write is stored unchanged and does not
         * assert the independent PA1 request state. */
        if (g_bc &&
            dsp54_bridge_rf_counter_selected(
                g_bc->selected_image_protocol,
                g_bc->selected_image_protocol_valid) &&
            ((old_value | input_value | value) & 0x0008u)) {
            dsp54_bridge_rf_counter_trace_p01(
                &g_bc->rf_frame_counter, hpi_counter_stamp(g_bc),
                DSP54_RF_COUNTER_P01_CAUSE_API_PAYLOAD_WRITE, a,
                old_value, input_value, value, 1, NULL);
        }
    }
    dsp54_hpi_write(g_dsp, a, value);
}

uint32_t dsp54_hpi_norm(struct Mad2* m, uint32_t addr)
{
    uint32_t alias = (m && m->model) ? m->model->dsp_hpi_alias_base : 0;
    if (alias && addr >= alias && addr < alias + 0x1000u)
        addr -= (alias - DSP54_HPI_LO);
    return addr;
}

int dsp54_hpi_in_window(uint32_t addr)
{
    return addr >= DSP54_HPI_LO && addr <= DSP54_HPI_HI;
}

uint32_t dsp54_hpi_word_index(uint32_t addr)
{
    return (addr - DSP54_HPI_LO) >> 1;
}


/* ---- DSPIF control space ([0x30000]): APIMODE / DSPINT doorbell ------- */

void dsp54_hpi_dspif_doorbell(struct Dsp54BridgeCtx* c,
                              uint32_t addr, int size, uint32_t value,
                              int hpivec, int gate_run)
{
    uint16_t v16;

    if (c->state != 1 || !c->cosim_active)
        return;
    // MCU->DSP doorbell: DSPIF reg [0x30000] (16-bit BE), bit2 = DSPINT. The firmware
    // strobes it via io_set_bit(0x30000, 0x04) after staging a mailbox command. Pulse
    // the DSP's host-command interrupt. Side-effect only: the caller lets the normal
    // MMIO write proceed afterwards (APIMODE etc.).
    if (!(addr == 0x00030000u || addr == 0x00030001u))
        return;
    v16 = (size >= 2) ? (uint16_t)value
        : (addr == 0x00030001u) ? (uint16_t)(value & 0xFF)
        : (uint16_t)((value & 0xFF) << 8);
    // 0x30000 bit2 = HPIC DSPINT -> the DSP's HPINT = vec 25 (-> 0x3772, which sets the
    // idle work-bit [0x866]|=2 the dispatcher gates on, and services the [0x870] mailbox
    // via 0xA51B). TI HPI semantic: host writes HPIC.DSPINT -> DSP HPINT.
    if ((v16 & 0x0004u) && gate_run) {   // bit2 = DSPINT (held DSP ignores)
        if (c->dsp)
            dsp54_bridge_interrupt(c, hpivec);
        c->dspint_edges++;
    }
}
