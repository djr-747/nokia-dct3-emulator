/* C54x backend attachment, machine time and radio services.
 * The selected image defines the DSP program and the transmit mailbox.
 * Host register transfers and DSP stores have separate bus bindings. */
#include "hw/mad2/mad2.h"
#include "mad2/cobba.h"
#include "dsp54_bridge_xcch.h"
#include "dct3_dsp54.h"
#include "mad2_dsp_c54x.h"
#include "machine/machine.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_stores.h"
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_bridge_hpi.h"
#include "dsp54_device_internal.h"
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_txlanes.h"
#include <stdlib.h>
#include <string.h>

void mad2_dsp_data_write_observers_init(Dsp54 *dsp, Dsp54RfRuntime *runtime)
{
    dsp54_store_filter_init();
    dsp54_store_map_bind(dsp, runtime ? runtime->data_write_interest : NULL,
                         runtime && runtime->tx_lane_base ? runtime->tx_lane_base : 0x0284u,
                         runtime && runtime->coded_xcch_tx.enabled);
}

uint16_t dsp54_diag_pc(void)
{
    Dsp54Status st;
    dsp54_diag_status(g_dsp, &st);
    return st.pc;
}

static void radio_store(void *opaque, uint16_t addr, uint16_t old_val, uint16_t new_val)
{
    Dsp54BridgeCtx *bc = opaque;
    if (!bc) return;
    Dsp54RfRuntime *rf_runtime = bc->sem.rf_runtime;
    Dsp54CodedXcchTxState *coded_tx = rf_runtime &&
        addr >= DSP54_CODED_XCCH_TX_LAST_ADDR && addr <= DSP54_CODED_XCCH_TX_FIRST_ADDR
        ? &rf_runtime->coded_xcch_tx : NULL;
    uint16_t tx_lane_base = rf_runtime && rf_runtime->tx_lane_base
                                ? rf_runtime->tx_lane_base : 0x0284u;
    int tx_lane_write = addr >= tx_lane_base &&
                        addr <= (uint16_t)(tx_lane_base + 7u);
    if (!tx_lane_write && !coded_tx) return;
    int recent_cipher_read = bc->p39.cipher_read_cycle &&
        bc->sem.host_cycle - bc->p39.cipher_read_cycle <
            GSM_QS_PER_FRAME * GSM_QS_PER_MCU_CYCLE;
    int shared_tx_aperture = tx_lane_base == 0x2A84u;
    CobbaRfOwner scratch;
    CobbaRfOwner *owner = dsp54_port_radio_owner(bc, &scratch);
    if (coded_tx)
        dsp54_xcch_store(coded_tx, owner, addr, new_val,
                         shared_tx_aperture && recent_cipher_read);
    /* The native DSP publishes one eight-word TX mailbox transaction: ROM4 at
     * 0x0284 and ROM5/6 at 0x2A84. ROM6 shares that aperture with an ascending
     * receive-sample sweep; the radio collector distinguishes that physical
     * shape from the descending TX ritual.  Low 0x0284 is ordinary ROM6 stack
     * and must never enter the collector.  Normalize only after selecting the
     * aperture from the immutable image protocol. */
    if (tx_lane_write && owner->radio) {
        uint16_t normalized = (uint16_t)(0x0284u +
                                         (addr - tx_lane_base));
        if (recent_cipher_read)
            cobba_rf_tx_lanes_cipher_data_write(
                owner->bts, owner->radio, owner->observer, normalized,
                old_val, new_val, shared_tx_aperture);
        else if (shared_tx_aperture)
            cobba_rf_tx_lanes_shared_data_write(
                owner->bts, owner->radio, owner->observer, normalized,
                old_val, new_val);
        else
            cobba_rf_tx_lanes_data_write(
                owner->bts, owner->radio, owner->observer, normalized,
                old_val, new_val);
    }
}

/* This wrapper is absent from physical-only maps. The hardware collector
 * owns the actual TX transaction even during a diagnostic capture. */
static void observed_store(void *opaque, uint16_t addr, uint16_t old_val, uint16_t new_val)
{
    Dsp54BridgeCtx *bc = opaque;
    radio_store(opaque, addr, old_val, new_val);
    if (bc && bc->dsp)
        dsp54_store_trace_write(bc->dsp, bc->sem.host_cycle, addr, old_val, new_val);
}

void dsp54_bridge_bind_writer(Dsp54 *dsp, void *opaque)
{
    dsp54_set_data_write_cb(dsp, dsp54_store_trace_active() ? observed_store : radio_store,
                            opaque);
}

/* Install the machine-composed hot view before direct HPI/snapshot callers can
 * reach lazy init.  This is a value-only handoff: no machine pointer or
 * second image-selection state is retained by the bridge. */
void dsp54_install_tick_services(void *ctx, const DspTickServices *svc)
{
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    if (!bc || !svc)
        return;
    if (g_bc != bc)
        dsp54_bridge_activate_ctx(bc);
    bc->tick_svc = *svc;
}

void c54x_project_tick_services(void *ctx, const DspHostServices *svc)
{
    DspTickServices tick = {0};
    if (!ctx || !svc)
        return;
    tick.clock = svc->clock;
    tick.irq = svc->irq;
    tick.radio = svc->radio;
    dsp54_install_tick_services(ctx, &tick);
}

static void c54x_fiq_ack(void *ctx, const DspHostServices *svc,
                         const DspFiqAckEvent *event)
{
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    Dsp54MachineStamp now;

    if (!bc || !svc || !event)
        return;
    c54x_project_tick_services(ctx, svc);
    /* mad2_write invokes the selected backend's generic write hook before
     * this IO_FIQ_ACT notification. That hook projects services and performs
     * the established lazy image bind; machine attach/restore activates the
     * owner. This callback is not an independent startup or bind API. */
    now.mono_cycles = svc->clock.rtc_mono;
    now.dsp_steps = svc->clock.dsp_steps;
    dsp54_bridge_requests_mcu_fiq_ack(bc, now, event);
}

// Direct HPI/data-store callers still need to refresh the core-port view without
// running a scheduler tick. Keep that compatibility seam on the full services
// contract, retaining the radio aggregate by value so the already-composed
// image protocol/error and board topology reach synth/lifecycle before lazy init.
static void c54x_sync_cycle(void* ctx, const DspHostServices* svc,
                             uint64_t cycles) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    if (!bc || !svc) return;
    c54x_project_tick_services(ctx, svc);
    g_host_cycle = cycles;
}

uint32_t dsp54_bridge_accif_baud(const Dsp54BridgeCtx *bridge)
{
    return dsp54_bridge_requests_selected(bridge) &&
           bridge->owner && bridge->owner->model
        ? bridge->owner->model->asic.dsp_accif_baud : 0u;
}

void c54x_hub_lazy_init(void *ctx) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    if (!bc || !bc->owner) return;
    if (g_bc != bc)
        dsp54_bridge_activate_ctx(bc);
    c54x_lazy_init(bc->owner);
}

void c54x_hub_mailbox_tick(void *ctx) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    if (!bc || !bc->owner) return;
    dsp_mailbox_tick(bc->owner, &bc->drv);
}

void c54x_snapshot_rebind(Dsp54BridgeCtx *bc, const DspHostServices *svc)
{
    /* Refresh the receiving machine's ports before the next tick or HPI access. */
    dsp54_hpi_resident_reset(bc);
    bc->cold_upload_payload = 0;
    bc->cold_upload_mcu_banks = 0u;
    c54x_project_tick_services(bc, svc);
}

static int c54x_snapshot_load_ctx(void* ctx, const void* buf, size_t len,
                                  const DspHostServices* svc) {
    return dsp_snapshot_load_now(c54x_snapshot_prepare, ctx, buf, len, svc);
}

/* Allocate before attachment. No services are live until the machine
 * installs its first tick view. */
static int c54x_init_ctx(void** ctx_out) {
    if (!ctx_out) return -1;
    Dsp54BridgeCtx *c = calloc(1, sizeof *c);
    if (!c) return -1;
    c->sem.ratio_num = 7;
    c->sem.ratio_den = 2;
    dsp54_bridge_bus_bind(&c->trace.policy.bus);
    c->trace.policy.ports = dsp54_port_log_settings();
    c->sem.ring_fiq_rcv = 0xffffu;
    c->sem.ring_fiq_snd = 0xffffu;
    c->p39.block_commit_cb = cobba_p39_block_commit;
    c->p39.block_commit_opaque = &c->tick_svc.radio;
    *ctx_out = c;
    return 0;
}

void mad2_dsp_c54x_bind_owner(void* ctx, struct Mad2* m) {
    Dsp54BridgeCtx* bc = (Dsp54BridgeCtx*)ctx;
    if (!bc) return;
    bc->owner = m;
    if (m)
        dsp54_bridge_cobba_start(bc);
    else
        bc->tick_svc = (DspTickServices){0};
    dsp54_bridge_activate_ctx(bc);
}

void c54x_reset_radio_interface(Dsp54BridgeCtx *bc)
{
    CobbaRfOwner scratch;
    CobbaRfOwner *owner = dsp54_port_radio_owner(bc, &scratch);
    cobba_rf_latched_capture_setup_invalidate(owner);
    cobba_p39_reset_state(&bc->p39);
    if (owner->radio)
        cobba_rf_tx_lanes_reset(owner->bts, owner->radio, owner->observer);
}

int mad2_dsp_c54x_can_warm_reset(const void *ctx) {
    return c54x_backend_can_warm_reset((const Dsp54BridgeCtx *)ctx);
}

void mad2_dsp_c54x_warm_reset(void *ctx,
                              const DspTickServices *tick_services,
                              Dsp54MachineStamp stamp, uint16_t pc) {
    Dsp54BridgeCtx *bc = (Dsp54BridgeCtx *)ctx;
    dsp54_hpi_resident_reset(bc);
    c54x_backend_warm_reset(bc, tick_services, stamp, pc);
}

const DspOps mad2_dsp_c54x = {
    .name = "c54x",
    .read = c54x_read,
    .write = c54x_write,
    .sync_cycle = c54x_sync_cycle,
    .init = c54x_init_ctx,
    .reset = c54x_reset_ctx,
    .destroy = c54x_backend_destroy,
    .snapshot_size = c54x_snapshot_size,
    .snapshot_accepts_size = c54x_snapshot_accepts_size,
    .snapshot_save = c54x_snapshot_save,
    .snapshot_prepare = c54x_snapshot_prepare,
    .snapshot_load = c54x_snapshot_load_ctx,
    .fiq_ack = c54x_fiq_ack,
    .crossing = c54x_crossing,
    .cobba_pdata = c54x_cobba_pdata,
    .cobba_audio_control = c54x_cobba_audio_control,
    .mu4_attach = mad2_dsp_c54x_bind_mu4,
    .fbus_attach = dsp54_bridge_fbus_attach,
    .irda_attach = dsp54_bridge_irda_attach,
    .irda_power = dsp54_bridge_irda_power,
    .mu4_key = dsp54_bridge_mu4_key,
    .mu4_jack = dsp54_bridge_mu4_jack,
    .mu4_set_jack = dsp54_bridge_mu4_set_jack,
};
