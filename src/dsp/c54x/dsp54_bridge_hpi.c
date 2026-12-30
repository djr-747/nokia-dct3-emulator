#include "dsp54_bridge_hpi.h"
#include "dsp54_bridge_bus.h"
#include "dsp/host/dsp54_upload_trace.h"
#include "machine/dsp_domain.h"
#include "hw/mad2/mad2.h"
#include "dsp54_bridge_diag.h"
#include "dct3_dsp54.h"
#include "dsp54_bridge_prelude.h"
#include "dsp/host/dsp_hpi_trace.h"
#include "dsp/host/dsp_comm_trace.h"
#include "dsp54_bridge_tick.h"
#include "dsp54_device_internal.h"
#include "dsp54_mdi_diag.h"
#include "dsp/mdi/mdi_trace.h"

enum {
    HPI_SEND_TAIL = DSP_HPI_HOST_BASE + 2u * (DSP_HPI_MDISND_TAIL - DSP_HPI_DATA_BASE),
    HPI_SEND_HEAD = HPI_SEND_TAIL + 2u,
    HPI_RECEIVE_FIRST = 0x10100u,
    HPI_RECEIVE_TAIL = DSP_HPI_HOST_BASE + 2u * (DSP_HPI_MDIRCV_TAIL - DSP_HPI_DATA_BASE),
    HPI_RECEIVE_HEAD = HPI_RECEIVE_TAIL + 2u,
    HPI_SEND_WORDS = (HPI_SEND_TAIL - DSP_HPI_HOST_BASE) / 2u,
};

const MdiCursorSnapshot *dsp54_ring_snapshot_current(const Dsp54BridgeCtx *bridge)
{
    const Dsp54 *dsp = bridge ? bridge->dsp : NULL;
    if (!dsp || !bridge->dsp_run || !dsp->ring_sample.valid ||
        dsp->ring_sample_cycle != bridge->sem.host_cycle)
        return NULL;
    return &dsp->ring_sample;
}

static Dct3Machine *hpi_machine(Dsp54BridgeCtx *bridge)
{
    return machine_from_mad2(bridge->owner);
}

/* The legacy scheduler and the D2M observer share one post-grant read.
 * A skipped grant retires the separately supplied observer copy as well. */
bool dsp54_hpi_sample_rings(Dsp54BridgeCtx *bridge, bool required)
{
    Dsp54 *dsp = bridge ? bridge->dsp : NULL;
    if (!dsp || !bridge->owner || !bridge->dsp_run)
        return false;
    dsp->ring_sample.valid = 0;
    if (!required && !native_d2m_observer_poll_enabled(hpi_machine(bridge))) {
        native_d2m_observer_invalidate_snapshot(hpi_machine(bridge));
        return false;
    }
    dsp->ring_sample = dsp54_hpi_mdi_cursors(dsp);
    dsp->ring_sample_cycle = bridge->sem.host_cycle;
    dsp->quiet_full_sample_current = true;
    native_d2m_observer_supply_snapshot(hpi_machine(bridge), &dsp->ring_sample);
    return true;
}

void dsp54_hpi_after_grant(Dsp54BridgeCtx *bridge)
{
    if (!bridge || !bridge->dsp)
        return;
    bool required = !dsp54_bridge_requests_selected(bridge);
#if C54X_DIAGNOSTIC_BUILD
    if (dsp54_mdircv_replace_enabled()) {
        required = true;
        bridge->dsp->mdi_pending = true;
    }
#endif
    (void)dsp54_hpi_sample_rings(bridge, required);
}

/* The MDI callback reads ring bytes from the DSP's HPI window. */
static uint8_t c54x_mdi_peek(const struct Mad2 *m, void *ctx, uint32_t mcu_addr) {
    (void)m;
    uint16_t w = dsp54_hpi_read((Dsp54 *)ctx, mcu_addr & ~1u);
    return (mcu_addr & 1u) ? (uint8_t)(w & 0xFFu) : (uint8_t)(w >> 8);
}

/* A cursor write schedules one read at the original end-of-tick
 * boundary. Quiet grants only idle or poll and cannot publish a record.
 * Use the live HPI view during CPU hold as well as during execution. */
void dsp54_hpi_trace(Dsp54BridgeCtx *bridge)
{
    Dsp54 *dsp = bridge->dsp;
    Mad2 *m = bridge->owner;
    dsp->mdi_pending = false;
    if (!m || !mdi_trace_level())
        return;
    const MdiTraceView view = {
        MDI_VIEW_C54X_HPI, dsp_domain_grant_mcu_step(hpi_machine(bridge)),
    };
    if (m->fw.mdisnd_tail != HPI_SEND_TAIL || m->fw.mdircv_tail != HPI_RECEIVE_TAIL) {
        /* A nonstandard layout cannot rely on the fixed word filter. */
        dsp->mdi_pending = true;
        mdi_trace_poll_snapshot(m, &dsp->mdi_trace, view,
                                c54x_mdi_peek, dsp, NULL);
        return;
    }
    const MdiCursorSnapshot *current = dsp54_ring_snapshot_current(bridge);
    MdiCursorSnapshot sample = current ? *current : dsp54_hpi_mdi_cursors(dsp);
#if C54X_DIAGNOSTIC_BUILD
    if (current)
        dsp54_mdircv_replace(dsp, m->fw.mdircv_q, m->fw.mdircv_tail, sample.rcv_tail);
#endif
    mdi_trace_poll_snapshot(m, &dsp->mdi_trace, view,
                            c54x_mdi_peek, dsp, &sample);
}

uint32_t dsp54_hpi_norm(struct Mad2* m, uint32_t addr)
{
    uint32_t alias = (m && m->model) ? m->model->dsp_hpi_alias_base : 0;
    return dsp_hpi_host_address(addr, alias);
}


/* BSCR.HINT can rise and fall within a single grant. IRQ4 latches the
 * request once for that grant. Rebase a replaced core without replaying
 * old edges, and publish the baseline before entering the host callback. */
void dsp54_hpi_service_hint(Dsp54BridgeCtx *bridge, const DspIrq *irq, uint64_t dsp_steps)
{
    const uint64_t seen = bridge->sem.hint_irq_seen;
    const uint64_t edges = dsp54_hint_edges(bridge->dsp);
    if (edges == seen)
        return;
    bridge->sem.hint_irq_seen = edges;
    if (edges > seen) {
        irq->raise_irq(irq->ctx, 4u);
        dsp54_diag_hint(bridge->dsp, dsp_steps, edges, bridge->trace.policy.ports.log);
    }
}

void dsp54_hpi_dspif_doorbell(struct Dsp54BridgeCtx* c,
                              uint32_t addr, int size, uint32_t value)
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
    if (c->dsp_run && dsp_hpi_dspint_asserted(addr, size, value)) {
        if (c->dsp)
            dsp54_bridge_interrupt(c, 25);
        c->trace.dspint_edges++;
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
           !cold_bank_payload(DSP54_HPI_PA1, 2) &&
           dsp54_hpi_read(bridge->dsp, COLD_UPLOAD_HEADER_FIRST) == 0x0100u &&
           dsp54_hpi_read(bridge->dsp, 0x100f8u) == 0x0300u &&
           dsp54_hpi_read(bridge->dsp, COLD_UPLOAD_HEADER_LAST) == 0x0200u &&
           dsp54_hpi_read(bridge->dsp, COLD_UPLOAD_BANK0_MAILBOX) == 1u &&
           dsp54_hpi_read(bridge->dsp, COLD_UPLOAD_BANK1_MAILBOX) == 1u;
}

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
        address == DSP54_HPI_PA1 ||
        (size == 4 && address + 2u == DSP54_HPI_PA1))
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
                     : dsp_hpi_read_lane(address, size, cache->receive[offset]);
    return 1;
}

/* Pure crossing classification mirrors the address
 * sets c54x_read/c54x_write interact with (HPI window after alias
 * normalization, reset-control and DSPIF doorbell writes, and the
 * mailbox/boot-status words), including value-conditional cases
 * (classified as crossings; the sync decision may over-approximate,
 * never under-approximate). Reads only lifecycle-stable profile
 * fields: no lazy init, no service projection, no diagnostics. */
int c54x_crossing(void* ctx, uint32_t addr, int is_write) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    Mad2* m;
    if (!bc || !(m = bc->owner)) return 1;   /* unknown: may cross */
    /* Until the backend is bound, any dispatch may perform the lazy
     * bind (a tested contract: the first real bus write creates the
     * core), so nothing is classified as declined yet. */
    if (bc->state != 1) return 1;
    addr = dsp54_hpi_norm(m, addr);
    if (is_write) {
        if (dsp_hpi_host_contains(addr)) return 1;
        if (addr == 0x00020002u || addr == 0x00020003u) return 1;
        if (addr == 0x00030000u || addr == 0x00030001u) return 1;
        if (addr == m->fw.dsp_mbox0 || addr == m->fw.dsp_mbox1) return 1;
        if (addr == m->fw.dsp_cb_reply) return 1;
        if (addr == m->fw.mdisnd_tail) return 1;
        return 0;
    }
    if (bc->cosim_active && (dsp_hpi_host_contains(addr) ||
                             addr == 0x00030000u || addr == 0x00030001u))
        return 1;
    if (addr == m->fw.dsp_mbox0 || addr == m->fw.dsp_mbox1) return 1;
    if (addr == 0x00010002u) return 1;
    if (m->fw.dsp_boot_status && addr == m->fw.dsp_boot_status) return 1;
    if (m->fw.dsp_boot_status2 && addr == m->fw.dsp_boot_status2) return 1;
    return 0;
}

int c54x_read(void *ctx, const DspHostServices *svc, uint32_t addr,
              int size, uint32_t ram_value, uint32_t *out)
{
    Dsp54BridgeCtx *bc = ctx;
    if (!bc || !svc || !c54x_crossing(ctx, addr, 0)) return 0;
    c54x_project_tick_services(ctx, svc);
    c54x_lazy_init(bc->owner);
    addr = dsp54_hpi_norm(bc->owner, addr);
    return bc->trace.policy.bus.read(bc, svc, addr, size, ram_value, out);
}

int c54x_write(void *ctx, const DspHostServices *svc, uint32_t addr,
               int size, uint32_t value)
{
    Dsp54BridgeCtx *bc = ctx;
    if (!bc || !svc || !c54x_crossing(ctx, addr, 1)) return 0;
    c54x_project_tick_services(ctx, svc);
    c54x_lazy_init(bc->owner);
    addr = dsp54_hpi_norm(bc->owner, addr);
    return bc->trace.policy.bus.write(bc, svc, addr, size, value);
}

static int hpi_read_register(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                         uint32_t addr, int size, uint32_t ram_value, uint32_t *out)
{
    if (bc->state == 1 && bc->cosim_active &&
        ((addr == 0x00030000u && size == 2) || (addr == 0x00030001u && size == 1))) {
        /* DSPINT is a strobe. IRQ4 is latched independently, so clearing
         * IRQ4 or writing bit 3 here cannot change the HINT readback. */
        *out = (ram_value & ~0x0Cu) | (dsp54_hint_asserted(bc->dsp) ? 8u : 0u);
        return 1;
    }
    if (bc->state == 1 && bc->cosim_active && dsp_hpi_host_contains(addr)) {
        /* Observed MCU traffic addresses these correlated cells throughout
         * reset and upload. Visibility in the model therefore cannot depend
         * on MCU-private `dsp_uploaded` or on a DSP PC/state milestone. This
         * does not claim undocumented MAD2 aperture semantics. */
        if (size == 4) {
            const uint32_t aligned = addr & ~3u;
            const uint16_t high = dsp54_hpi_read(bc->dsp, aligned);
            *out = dsp_hpi_join_read32(addr, high, dsp54_hpi_read(bc->dsp, aligned + 2u));
        } else {
            *out = dsp_hpi_read_lane(addr, size, dsp54_hpi_read(bc->dsp, addr));
            if (bc->cold_upload_payload && size == 2) {
                const unsigned bank = cold_upload_mailbox_bit(addr);
                if (*out == 1u)
                    bc->cold_upload_mcu_banks |= bank;
                else
                    bc->cold_upload_mcu_banks &= ~bank;
            }
        }
        dsp54_hpi_resident_read(bc, svc, addr, size);
        return 1;
    }
    return dsp_mailbox_read(bc->owner, addr, size, ram_value, out, &bc->drv);
}

/* A deferred DSPIF doorbell reaches the worker at the next tick. */
static void bridge_input_replay(void *opaque, uint32_t addr, int size,
                                uint32_t value) {
    Dsp54BridgeCtx *bridge = opaque;
    dsp54_hpi_dspif_doorbell(bridge, addr, size, value);
}

/* A 32-bit store consists of two ordered transfers. Each entry point
 * supplies a fixed halfword operation, including in the diagnostic build. */
static void store_word(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                       uint32_t addr, uint16_t value)
{
    (void)svc;
    dsp54_hpi_write(bc->dsp, addr, value);
}

static inline __attribute__((always_inline))
int hpi_transfer(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                 uint32_t addr, int size, uint32_t value, Dsp54WordTap store)
{
    if (bc->cosim_active && (addr == 0x00020002u || addr == 0x00020003u))
        c54x_write_reset_control(bc, svc, addr, size, value);
    if (bc->state == 1 && bc->cosim_active) {
        /* T5d-1: the DSPIF doorbell strobe is a pure publication edge
         * (its register write proceeds below regardless). In threaded
         * mode, defer the pulse to the worker's next tick start. */
        int deferred = 0;
        if (addr == 0x00030000u || addr == 0x00030001u) {
            dsp_domain_set_input_replay(hpi_machine(bc), bridge_input_replay, bc);
            deferred = dsp_domain_defer_input(hpi_machine(bc), addr, size, value);
        }
        if (!deferred)
            dsp54_hpi_dspif_doorbell(bc, addr, size, value);
        if (dsp_hpi_host_contains(addr)) {
#if C54X_DIAGNOSTIC_BUILD
            dsp54_mdisnd_inject_hpi_write(bc->dsp, bc->sem.host_cycle, bc->dsp_run,
                                          bc, svc, addr, size, c54x_write);
#endif
            /* The big-endian MCU sends the high word first for STM. */
            DspHpiWrite write = dsp_hpi_decode_write(size, value);
            for (unsigned w = 0; w < write.count; ++w) {
                uint32_t a = addr + 2u * w;
                uint16_t hv = write.words[w];
                const uint32_t halfword = a & ~1u;
                if (bc->cold_upload_payload &&
                    halfword >= COLD_UPLOAD_HEADER_FIRST &&
                    halfword <= COLD_UPLOAD_HEADER_LAST) {
                    const unsigned bank = cold_upload_mailbox_bit(halfword);
                    if (!bank || hv != 0u) {
                        bc->cold_upload_payload = 0;
                        bc->cold_upload_mcu_banks = 0u;
                    } else {
                        bc->cold_upload_mcu_banks &= ~bank;
                    }
                }
#if C54X_DIAGNOSTIC_BUILD
                dsp54_mdisnd_inject_native_write(svc, a);
#endif
                store(bc, svc, a, hv);
            }
            dsp54_hpi_resident_write(bc, addr, size);
            /* Native co-sim owns this transaction completely.  Passing the
             * same HPI write into dsp_mailbox_write() would let the legacy
             * HLE infer self-test/upload behavior from a native transaction. */
            return 1;
        }
    }
    return dsp_mailbox_write(bc->owner, addr, size, value, &bc->drv);
}

static int hpi_write_register(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                          uint32_t addr, int size, uint32_t value)
{
    return hpi_transfer(bc, svc, addr, size, value, store_word);
}

static void observe(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                    bool write, uint32_t addr, int size, uint32_t value)
{
    const Dsp54BridgeBus *bus = &bc->trace.policy.bus;
    for (unsigned i = 0; i < bus->count; ++i)
        bus->taps[i](bc->dsp, svc, bus->comm_level, write, addr, size, value);
}

static int hpi_observed_read(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                         uint32_t addr, int size, uint32_t ram, uint32_t *out)
{
    observe(bc, svc, false, addr, size, ram);
    return hpi_read_register(bc, svc, addr, size, ram, out);
}

static void watched_word(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                         uint32_t addr, uint16_t value)
{
    const uint32_t word = DSP_HPI_DATA_BASE + dsp_hpi_host_index(addr);
    if (dsp54_upload_trace_take(word)) {
        const Dsp54UploadTraceEvent event = {
            .dsp_steps = svc->clock.dsp_steps,
            .word_index = word,
            .mcu_pc = dsp54_diag_mcu_pc(bc->owner),
            .value = value,
        };
        dsp54_upload_trace_emit(&event);
    }
}

static void trace_pa1(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                      uint32_t a, uint16_t value)
{
    (void)svc;
    /* The API payload and PA1 are independent on every measured DSP. */
    if (a == DSP54_HPI_PA1 &&
        dsp54_bridge_request_ports_independent(bc)) {
        const uint16_t old_value = dsp54_hpi_read(bc->dsp, a);
        if ((old_value | value) & DSP54_REQUEST_TIMER) {
            dsp54_bridge_rf_counter_trace_p01(
                &bc->rf_frame_counter, dsp54_bridge_counter_stamp(bc, (Dsp54MachineStamp){
                    bc->tick_svc.clock.rtc_mono, bc->tick_svc.clock.dsp_steps}),
                DSP54_RF_COUNTER_P01_CAUSE_API_PAYLOAD_WRITE, a,
                old_value, value, value, 1, NULL);
        }
    }
}

static void trace_tail(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                       uint32_t addr, uint16_t value)
{
    (void)svc;
    dsp54_bus_trace_tail(bc->dsp, bc->sem.host_cycle, bc->trace.policy.bus.call_start,
                         addr, value);
}

static void observed_word(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                          uint32_t addr, uint16_t value)
{
    const Dsp54BridgeBus *bus = &bc->trace.policy.bus;
    for (unsigned i = 0; i < bus->word_count; ++i)
        bus->words[i](bc, svc, addr, value);
    store_word(bc, svc, addr, value);
}

static int hpi_observed_write(Dsp54BridgeCtx *bc, const DspHostServices *svc,
                          uint32_t addr, int size, uint32_t value)
{
    observe(bc, svc, true, addr, size, value);
    return hpi_transfer(bc, svc, addr, size, value, observed_word);
}

void dsp54_bridge_bus_bind(Dsp54BridgeBus *bus)
{
    hot_env_lazy();
    *bus = (Dsp54BridgeBus){ .read = hpi_read_register, .write = hpi_write_register };
    dsp54_bus_trace_bind(bus);
    if (dsp54_upload_trace_requested()) bus->words[bus->word_count++] = watched_word;
    if (dsp_hpi_trace_motch_start(&bus->call_start)) bus->words[bus->word_count++] = trace_tail;
    if (g_hot_env.ctsi_port0f_trace) bus->words[bus->word_count++] = trace_pa1;
    if (bus->count) bus->read = hpi_observed_read;
    if (bus->count || bus->word_count) bus->write = hpi_observed_write;
}

#ifdef DSP54_TEST_HOOKS
/* Raw writes exercised by the bridge contract tests. */
void dsp54_mcu_hpi_write(uint32_t addr, uint16_t value)
{
    DspHostServices svc = { .clock = g_bc->tick_svc.clock };
    observed_word(g_bc, &svc, addr, value);
}
#endif
