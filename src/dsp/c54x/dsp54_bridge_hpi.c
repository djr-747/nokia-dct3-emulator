#include "dsp54_bridge_hpi.h"
#include "hw/mad2/mad2.h"
#include "dsp54_bridge_internal.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_prelude.h"
#include "dsp/host/dsp_hpi_trace.h"
#include "dsp/host/dsp_comm_trace.h"
#include "dsp54_bridge_tick.h"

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
    return dsp_hpi_host_address(addr, alias);
}


/* ---- DSPIF control space ([0x30000]): APIMODE / DSPINT doorbell ------- */

void dsp54_hpi_dspif_doorbell(struct Dsp54BridgeCtx* c,
                              uint32_t addr, int size, uint32_t value,
                              int hpivec, int gate_run)
{
    if (c->state != 1 || !c->cosim_active)
        return;
    // MCU->DSP doorbell: DSPIF reg [0x30000] (16-bit BE), bit2 = DSPINT. The firmware
    // strobes it via io_set_bit(0x30000, 0x04) after staging a mailbox command. Pulse
    // the DSP's host-command interrupt. Side-effect only: the caller lets the normal
    // MMIO write proceed afterwards (APIMODE etc.).
    // 0x30000 bit2 = HPIC DSPINT -> the DSP's HPINT = vec 25 (-> 0x3772, which sets the
    // idle work-bit [0x866]|=2 the dispatcher gates on, and services the [0x870] mailbox
    // via 0xA51B). TI HPI semantic: host writes HPIC.DSPINT -> DSP HPINT.
    if (gate_run && dsp_hpi_dspint_asserted(addr, size, value)) {
        if (c->dsp)
            dsp54_bridge_interrupt(c, hpivec);
        c->dspint_edges++;
    }
}

/* The pinned first-release loader hands off consecutive 512-word
 * banks starting at API offsets 0x100 and 0x300. Short words and MDI
 * cursors occupy lower offsets and retain their full bus hooks. */
static unsigned cold_bank_payload(uint32_t address, int size)
{
    const uint32_t offset = address - (DSP_HPI_HOST_BASE + 0x200u);
    if ((size != 2 && size != 4) || (address & 1u) ||
        offset >= 0x800u || (offset & 0x3ffu) + (unsigned)size > 0x400u)
        return 0u;
    return 1u << (offset >> 10);
}

int c54x_cold_upload_payload(void *ctx, uint32_t address, int size)
{
    Dsp54BridgeCtx *bridge = ctx;
    return bridge && bridge->cold_upload_payload &&
           (bridge->cold_upload_mcu_banks & cold_bank_payload(address, size));
}

void c54x_apply_upload_payload(void *ctx, uint32_t address, int size,
                               uint32_t value)
{
    Dsp54BridgeCtx *bridge = ctx;
    const DspHpiWrite write = dsp_hpi_decode_write(size, value);
    for (unsigned word = 0; word < write.count; ++word)
        dsp54_hpi_write(bridge->dsp, address + 2u * word, write.words[word]);
}

int dsp54_cold_upload_batch_supported(Dsp54BridgeCtx *bridge,
                                       const DspHostServices *svc)
{
    return dsp54_cold_upload_trial_enabled() && svc->fw.mdisnd_tail < 0x10200u &&
           svc->fw.dsp_mbox0 == COLD_UPLOAD_BANK0_MAILBOX &&
           svc->fw.dsp_mbox1 == COLD_UPLOAD_BANK1_MAILBOX &&
           !cold_bank_payload(bridge->sem.port1_addr, 2) &&
           dsp54_hpi_read(bridge->dsp, COLD_UPLOAD_HEADER_FIRST) == 0x0100u &&
           dsp54_hpi_read(bridge->dsp, 0x100f8u) == 0x0300u &&
           dsp54_hpi_read(bridge->dsp, COLD_UPLOAD_HEADER_LAST) == 0x0200u &&
           dsp54_hpi_read(bridge->dsp, COLD_UPLOAD_BANK0_MAILBOX) == 1u &&
           dsp54_hpi_read(bridge->dsp, COLD_UPLOAD_BANK1_MAILBOX) == 1u;
}

enum {
    HPI_SEND_TAIL = 0x100a4u,
    HPI_SEND_HEAD = 0x100a6u,
    HPI_RECEIVE_FIRST = 0x10100u,
    HPI_RECEIVE_TAIL = 0x101c8u,
    HPI_RECEIVE_HEAD = 0x101cau,
    HPI_SEND_WORDS = (HPI_SEND_TAIL - DSP_HPI_HOST_BASE) / 2u,
};

static void hpi_refresh_send(Dsp54BridgeCtx *bridge)
{
    bridge->resident_hpi.send_head = dsp54_hpi_read(bridge->dsp, HPI_SEND_HEAD);
    bridge->resident_hpi.send_tail = dsp54_hpi_read(bridge->dsp, HPI_SEND_TAIL);
}

void dsp54_hpi_resident_reset(Dsp54BridgeCtx *bridge)
{
    if (!bridge)
        return;
    bridge->resident_hpi.active = 0u;
    bridge->resident_hpi.receive_head = bridge->resident_hpi.receive_tail = 0u;
}

void dsp54_hpi_resident_read(Dsp54BridgeCtx *bridge, const DspHostServices *svc,
                             uint32_t address, int size)
{
    const uint32_t first = size == 4 ? address & ~3u : address & ~1u;
    const uint32_t last = first + (size == 4 ? 2u : 0u);
    if (bridge->release_count < 2 || !dsp54_resident_hpi_trial_enabled() ||
        svc->fw.mdisnd_q != DSP_HPI_HOST_BASE || svc->fw.mdisnd_tail != HPI_SEND_TAIL ||
        svc->fw.mdircv_q != HPI_RECEIVE_FIRST || svc->fw.mdircv_tail != HPI_RECEIVE_TAIL ||
        svc->fw.mdircv_head != HPI_RECEIVE_HEAD)
        return;
    Dsp54HpiResident *cache = &bridge->resident_hpi;
    if (first <= HPI_RECEIVE_TAIL && last >= HPI_RECEIVE_TAIL) {
        const uint16_t head = dsp54_hpi_read(bridge->dsp, HPI_RECEIVE_HEAD);
        const uint16_t tail = dsp54_hpi_read(bridge->dsp, HPI_RECEIVE_TAIL);
        cache->receive_head = head;
        cache->receive_tail = tail;
        if (!dsp_hpi_ring_readable(head, 1, MDI_D2M_FIRST_IDX, MDI_RING_SLOTS, head, tail))
            return;
        if (!cache->active) {
            const uint16_t frame = dsp54_hpi_read(bridge->dsp, DSP_HPI_HOST_BASE + 2u * head);
            if (!mdi_frame_opcode(frame) ||
                1u + (mdi_frame_len(frame) + 1u) / 2u > mdi_ring_avail(tail, head, MDI_RING_SLOTS))
                return;
        }
        /* Observe a published resident record after warm release. Copy
         * only its owned span while the worker is already joined. */
        for (uint16_t word = head; word != tail; word = mdi_d2m_index_next(word))
            cache->receive[word - MDI_D2M_FIRST_IDX] =
                dsp54_hpi_read(bridge->dsp, DSP_HPI_HOST_BASE + 2u * word);
        cache->active = 1u;
        hpi_refresh_send(bridge);
    } else if (cache->active && first <= HPI_SEND_HEAD && last >= HPI_SEND_TAIL) {
        hpi_refresh_send(bridge);
    }
}

void dsp54_hpi_resident_write(Dsp54BridgeCtx *bridge, uint32_t address, int size)
{
    Dsp54HpiResident *cache = &bridge->resident_hpi;
    if (!cache->active)
        return;
    const uint32_t first = address & ~1u;
    const uint32_t last = first + (size == 4 ? 2u : 0u);
    if (first <= HPI_SEND_HEAD && last >= HPI_SEND_TAIL)
        hpi_refresh_send(bridge);
    if (first <= HPI_RECEIVE_HEAD && last >= HPI_RECEIVE_FIRST) {
        if (first == HPI_RECEIVE_HEAD && size == 2) {
            const uint16_t head = dsp54_hpi_read(bridge->dsp, HPI_RECEIVE_HEAD);
            if (head == cache->receive_tail ||
                dsp_hpi_ring_readable(head, 1, MDI_D2M_FIRST_IDX, MDI_RING_SLOTS,
                                      cache->receive_head, cache->receive_tail)) {
                cache->receive_head = head;
                return;
            }
        }
        cache->receive_head = cache->receive_tail = 0u;
    }
}

int c54x_resident_send_payload(void *ctx, uint32_t address, int size)
{
    const Dsp54BridgeCtx *bridge = ctx;
    if (!bridge || !bridge->resident_hpi.active || !(dsp54_resident_hpi_trial_enabled() & 1) ||
        (size != 2 && size != 4) ||
        !dsp_hpi_host_contains(address) || (address & 1u) ||
        address == bridge->sem.port1_addr ||
        (size == 4 && address + 2u == bridge->sem.port1_addr))
        return 0;
    return dsp_hpi_ring_writable(dsp_hpi_host_index(address), size / 2u, 0,
                                 HPI_SEND_WORDS, bridge->resident_hpi.send_head,
                                 bridge->resident_hpi.send_tail);
}

int c54x_resident_receive_payload(void *ctx, uint32_t address, int size, uint32_t *out)
{
    const Dsp54BridgeCtx *bridge = ctx;
    if (!bridge || !bridge->resident_hpi.active || !(dsp54_resident_hpi_trial_enabled() & 2) ||
        !dsp_hpi_host_contains(address))
        return 0;
    const Dsp54HpiResident *cache = &bridge->resident_hpi;
    const unsigned first = dsp_hpi_host_index(size == 4 ? address & ~3u : address);
    if (!dsp_hpi_ring_readable(first, size == 4 ? 2u : 1u, MDI_D2M_FIRST_IDX,
                               MDI_RING_SLOTS, cache->receive_head, cache->receive_tail))
        return 0;
    const unsigned offset = first - MDI_D2M_FIRST_IDX;
    *out = size == 4 ? dsp_hpi_join_read32(address, cache->receive[offset],
                                          cache->receive[offset + 1u])
                     : cache->receive[offset];
    return 1;
}
