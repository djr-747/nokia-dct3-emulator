/* DSP-facing COBBA registers, measurement timing and codec adapters.
 * The radio port supplies the tuned channel and signal margin. */
#include "dsp54_bridge_prelude.h"
#include "dsp54_bridge_diag.h"
#include "hw/mad2/mad2.h"
#include "hw/cobba/cobba_audio.h"
#include "dct3_dsp54.h"
#include "mad2_dsp_c54x.h"
#include "dsp54_bridge_irq.h"
#include "dsp/host/dsp54_port_trace.h"

void dsp54_bridge_cobba_start(Dsp54BridgeCtx *ctx)
{
    /* A snapshot written before eager startup may contain one untouched
     * bank. Complete that bank without reapplying options to the other. */
    if (ctx->cobba_regs.init && ctx->cobba_par.init)
        return;
    const Dsp54CobbaInputs inputs = dsp54_cobba_inputs(g_hot_env.cobba);
    const uint8_t *board_msid = model_board_cobba_msid(ctx->owner ? ctx->owner->model : NULL);
    dsp54_cobba_registers_start(&ctx->cobba_regs, &ctx->cobba_par, &inputs, board_msid);
}

void mad2_dsp_c54x_bind_cobba_serial(void *ctx, const uint8_t *serial)
{
    Dsp54BridgeCtx *bridge = ctx;
    if (!bridge || !bridge->owner)
        return;
    const Dsp54CobbaInputs inputs = dsp54_cobba_inputs(g_hot_env.cobba);
    dsp54_cobba_bind_pins(&bridge->cobba_regs, &inputs,
                          model_board_cobba_msid(bridge->owner->model), serial);
}

static void serial_select(Dsp54BridgeCtx *ctx, uint16_t select)
{
    Dsp54CobbaRegs *regs = &ctx->cobba_regs;
    const uint16_t data = ctx->sem.cobba_p2d_last;
    const bool bias_edge = (select & 0x1fu) == 8u &&
        cobba_audio_auxout_on(regs->reg[8]) != cobba_audio_auxout_on(data);
    cobba_serial_select(regs, select, data);
    /* The MA4 HookDet comparator follows AUXOUT while the button is held.
     * Host plug and button changes join the DSP domain before updating it. */
    if (bias_edge && ctx->tick_svc.irq.raise_irq && ctx->owner && ctx->owner->model &&
        ctx->owner->model->audio_connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET &&
        (ctx->owner->audio_accessory & MAD2_ACCESSORY_HOOK_PRESSED))
        ctx->tick_svc.irq.raise_irq(ctx->tick_svc.irq.ctx, 5);
}

void cobba_meas_join_update(Dsp54BridgeCtx *ctx, uint16_t channel)
{
    DspRadioCarrier carrier;
    if (ctx && dsp_radio_read_carrier(&ctx->tick_svc.radio, &carrier))
        dsp54_cobba_measure(&ctx->cobba_par, &ctx->cobba_regs,
                            channel == carrier.arfcn, carrier.margin_db);
}

void cobba_meas_engine_drain(Dsp54BridgeCtx *ctx, uint32_t clock)
{
    if (!ctx || !cobba_meas_take_completion(&ctx->meas_engine, clock))
        return;
    /* Completion is independent of signal strength. The RAM flag shares
     * the word with ROM-owned state and the radio supplies floor data
     * when no carrier is present. */
    DspRadioCarrier carrier;
    if (ctx->dsp && dsp_radio_read_carrier(&ctx->tick_svc.radio, &carrier)) {
        dsp54_daram_set_bits(ctx->dsp, 0x195Du, COBBA_MEAS_ENGINE_DONE_BITS);
        if (!carrier.margin_db)
            dsp54_cobba_present_floor(&ctx->cobba_par, &ctx->cobba_regs);
    }
}

/* p3C phases used by the resident block transfer:
 *   3 -> 5, twelve p39 writes, FFFC -> 2     (write/check)
 *   3 -> 7, three p39 reads, 2                (readback)
 * The same ports carry the six-word A5 request and its 15-word result. */
static void p39trace_emit(const Dsp54BridgeCtx *ctx, const char *kind, uint16_t val)
{
    uint16_t local[4];
    uint16_t pc;
    Mad2 *m;

    if (!g_hot_env.p39trace_on || !g_hot_env.p39trace_left || !ctx->dsp)
        return;
    if (!dsp54_diag_p39_local_observe(ctx->dsp, local, &pc))
        return;
    if (local[0] < g_hot_env.p39trace_lo ||
        local[0] > g_hot_env.p39trace_hi)
        return;
    if (g_hot_env.p39trace_host_on &&
        (ctx->sem.host_cycle < g_hot_env.p39trace_host_lo ||
         ctx->sem.host_cycle > g_hot_env.p39trace_host_hi))
        return;
    m = ctx->owner;
    --g_hot_env.p39trace_left;
    dsp54_trace_cobba_transfer(kind, val, ctx->p39.phase, ctx->p39.write_count,
        ctx->p39.result_words != 0, local, ctx->sem.host_cycle, m ? m->dsp_steps : 0u, pc);
}

static int cobba_p39_read(Dsp54BridgeCtx *ctx, uint16_t *value)
{
    CobbaP39State *p39 = &ctx->p39;
    unsigned words = p39->result_words;
    int handled = cobba_p39_read_core(p39, value);
    if (handled && words == 15u && p39->result_words == 0u)
        p39->cipher_read_cycle = ctx->sem.host_cycle;
    return handled;
}

uint16_t dsp54_bridge_cobba_read(Dsp54BridgeCtx *ctx, uint16_t port)
{
    const Dsp54CobbaPar *par = &ctx->cobba_par;
    const CobbaP39State *block = &ctx->p39;
    if (port == 0x2Du)
        return g_hot_env.cobba ? cobba_serial_read_value(&ctx->cobba_regs) : 0;
    /* The status/path latch remains readable when the data path is off. */
    if (port == 0x38u) {
        uint16_t status = par->status | (par->latch[8] & 0x0010u);
        if (block->fire_result && !par->pin_status)
            status = (uint16_t)((status & ~COBBA_P39_FIRE_STATUS_MASK) |
                                (block->fire_result & COBBA_P39_FIRE_STATUS_MASK));
        return status;
    }
    if (!par->on)
        return 0;
    if (port == 0x39u) {
        uint16_t word = 0;
        return cobba_p39_read(ctx, &word) ? word : par->iq;
    }
    if (port == 0x3Au || port == 0x3Bu) {
        bool position = port == 0x3Au;
        bool pinned = position ? par->pin_meas_a : par->pin_meas_b;
        if (block->fire_result == COBBA_P39_FIRE_CORRECTABLE && !pinned)
            return position ? block->fire_error_position : block->fire_error_mask;
        return (position ? par->meas_a : par->meas_b) & 0x0fffu;
    }
    return 0;
}

/* Report whether the selected bank accepted this word. Trace policy
 * is supplied only by the observed port adapter. */
static bool write_register(Dsp54BridgeCtx *ctx, uint16_t port, uint16_t value,
                           bool log_result)
{
    if (port == 0x2Cu || port == 0x2Du) {
        if (!g_hot_env.cobba)
            return false;
        if (port == 0x2Du)
            ctx->sem.cobba_p2d_last = value;
        else
            serial_select(ctx, value);
        return true;
    }
    if (!ctx->cobba_par.on)
        return false;
    if (port == 0x3Cu)
        cobba_p39_control_core(&ctx->p39, value, log_result);
    else if (port == 0x39u)
        cobba_p39_write_core(&ctx->p39, value);
    cobba_parallel_latch_write(&ctx->cobba_par, port, value);
    return true;
}

void dsp54_bridge_cobba_write(Dsp54BridgeCtx *ctx, uint16_t port, uint16_t value)
{
    write_register(ctx, port, value, false);
}

void dsp54_observed_cobba_write(Dsp54BridgeCtx *ctx, uint16_t port, uint16_t value)
{
    bool log = ctx->trace.policy.ports.cobbalog;
    if (!write_register(ctx, port, value, log))
        return;
    if (port == 0x3Cu)
        p39trace_emit(ctx, "ctrl", value);
    else if (port == 0x39u)
        p39trace_emit(ctx, "data", value);
    if (!log)
        return;
    if (port == 0x2Cu)
        dsp54_trace_cobba_select(ctx->cobba_regs.rw, value,
                                 ctx->cobba_regs.addr, dsp54_diag_pc());
    else if (port >= 0x30u && ctx->cobba_par.nwr_port <= 64u)
        dsp54_trace_cobba_parallel(port, value, dsp54_diag_pc(), ctx->cobba_par.nwr_port);
}

uint8_t c54x_cobba_pdata(const void *ctx)
{
    const Dsp54BridgeCtx *bridge = ctx;
    return (uint8_t)__atomic_load_n(&bridge->cobba_regs.reg[7], __ATOMIC_RELAXED);
}

uint16_t c54x_cobba_audio_control(const void *ctx)
{
    const Dsp54BridgeCtx *bridge = ctx;
    return __atomic_load_n(&bridge->cobba_regs.reg[8], __ATOMIC_RELAXED);
}

Dsp54CodecPort dsp54_bridge_codec_port(Dsp54BridgeCtx *bridge)
{
    return (Dsp54CodecPort){
        .core = bridge->dsp,
        .handset = bridge->owner,
        .mu4 = bridge->accessory.controller.board,
        .regs = &bridge->cobba_regs,
        .rom56 = dsp54_bridge_requests_selected(bridge),
    };
}

void dsp54_bridge_codec_service(Dsp54BridgeCtx *bridge, Dsp54MachineStamp now,
                                struct CobbaRfOwner *owner)
{
    _Static_assert(GSM_MCU_HZ % DCT3_CODEC_HZ == 0, "codec requires whole MCU cycles");
    const uint64_t period = GSM_MCU_HZ / DCT3_CODEC_HZ;

    Dsp54Sem *state = &bridge->sem;
    bool enabled = dsp54_serial_rx_enabled(bridge->dsp, 0u);
    Dsp54CodecEvent event = dsp54_codec_schedule(enabled, state->cobba_cb_next,
                                                 now.mono_cycles, period);
    if (event.due) {
        uint16_t output = dsp54_codec_transfer(dsp54_bridge_codec_port(bridge), event.due);
        cobba_rf_codec_frame_note(owner, event.due);
        dsp54_diag_voice_frame(bridge->dsp, now.mono_cycles, now.dsp_steps, event.due, output);
        dsp54_bridge_interrupt(bridge, 20);
    }
    state->cobba_cb_next = event.next;
    if (!state->cobba_loopback_done)
        state->cobba_loopback_done = dsp54_codec_boot_echo(
            bridge->dsp, state->host_cycle, &state->cobba_loopback_echo_cycle);
}
