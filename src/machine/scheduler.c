// Machine step driver (refactor Phase 10: src/machine/scheduler.c): the
// per-step tick (rtc_mono advance, peripheral edge services, DSP pump,
// Timer0 counter), the next-event deadline computation, and the env-facing
// power setters. Moved verbatim from src/mad2/mad2_timers.c; entry points
// stay Mad2-based. The hot-path body-skip below must stay byte-identical
// (proven by the 3310/5110 LCD gates).

#include "hw/mad2/mad2.h"
#include "hw/mad2/mmio.h"
#include "hw/cobba/cobba_audio.h"
#include "hw/sim/sim.h"
#include "dsp/mdi/mdi_trace.h"
#include "harness/d2m_observe.h"
#include "machine/machine.h"
#include "services/identity_provision.h"
#include "machine/dsp_domain.h"

static int observe_dsp_ring_at_bus(Dct3Machine *mach)
{
    return mach->dsp_composition == DSP_COMPOSITION_C54X &&
           dsp_domain_sched_mode() == 1 && dsp_domain_threaded(mach);
}

void machine_observe_joined_dsp_ring(Dct3Machine *mach)
{
    if (!observe_dsp_ring_at_bus(mach)) return;
    /* Every MCU ring transaction joins before it changes the consumer head.
     * A snapshot from the last DSP slice may predate the last MCU write. */
    native_d2m_observer_invalidate_snapshot(mach);
    native_d2m_observer_poll(mach);
}

void machine_write_fiq_mask(Dct3Machine *mach, uint8_t value)
{
    MbusState *mbus = &mach->mad2.mbus;
    const ModelProfile *model = mach->mad2.model;
    /* The stock 3310 unmask kicks off MBUS TX while the transmitter is idle.
     * Per-byte unmasking must not resend byte zero. MBUS RX uses FIQ2, and
     * HFU-2 receive keeps the longer timeout until the peer frame finishes. */
    if ((mach->mad2.fiq_mask & 0x08u) && !(value & 0x08u) && !mbus_tx_enabled(mbus)) {
        const bool receiving = model &&
            model->audio_connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM &&
            mbus_hfu2_receiving(mbus);
        mach->mad2.fiq3_deadline_cyc = mach->mad2.rtc_mono + (receiving ? MBUS_TIMER_RTC : 64u);
    }
    mach->mad2.fiq_mask = value;
}

enum {
    ACCESSORY_GENIO_HOOK_LOW = 0x40,
    JANETTE_HOOKDET = 1u << 1,
    JANETTE_HEADDET = 1u << 2,
    NHM5_BUTTON_CTRL = 1u << 5,
    JANETTE_BUTTON_CTRL_2 = 1u << 2,
};

Dct3AudioConnector machine_audio_connector(const Dct3Machine *mach)
{
    return mach && mach->mad2.model ? mach->mad2.model->audio_connector
                                   : DCT3_AUDIO_CONNECTOR_UNMODELED;
}

static Dct3AudioAccessory audio_accessory_kind(uint8_t state)
{
    return (Dct3AudioAccessory)(state & ~(MAD2_ACCESSORY_HOOK_PRESSED | ACCESSORY_GENIO_HOOK_LOW));
}

bool mad2_accessory_is_handsfree(uint8_t state)
{
    return dct3_audio_accessory_is_handsfree(audio_accessory_kind(state));
}

Dct3AudioAccessory machine_audio_accessory(const Dct3Machine *mach)
{
    return mach ? audio_accessory_kind(mach->mad2.audio_accessory) : DCT3_ACCESSORY_NONE;
}

/* Nokia NSE-1 System Module, p. 3-31, table 23. XEAR pulls HookDet low
 * for handsfree and while the HDC-9 switch is down. XMIC pulls HeadDet
 * low with a headset. During calls the guest can poll EAD (CCONT ch0). */
bool mad2_accessory_hookdet_high(uint8_t state)
{
    return audio_accessory_kind(state) != DCT3_ACCESSORY_HANDSFREE &&
           !(state & MAD2_ACCESSORY_HOOK_PRESSED);
}

static unsigned cobba_auxout_mv(uint16_t control)
{
    if (control & COBBA_AUDIO_AUX_2V1)
        return 2100u;
    return (control & COBBA_AUDIO_AUX_1V5) ? 1500u : 0u;
}

static unsigned npm5_auxout_mv(Dct3Machine *mach)
{
    const DspOps *dsp = machine_active_dsp(mach);
    const void *ctx = dsp ? machine_dsp_ctx(&mach->mad2, dsp) : NULL;
    return ctx && dsp->cobba_audio_control
        ? cobba_auxout_mv(dsp->cobba_audio_control(ctx)) : 0;
}

unsigned machine_nhm5_headset_bias_mv(const Dct3Machine *mach, uint16_t control, uint16_t pdata)
{
    // UB4 sheet 3: EEPROMSelX provides a second bias source through
    // R104 and V103, independent of the COBBA AUXOUT output.
    const uint8_t *mem = mach->mad2.mem;
    if (mem && (mem[(MMIO_BASE + 0x33u) & mach->mad2.mem_mask] & NHM5_BUTTON_CTRL))
        return 2100u;
    if (pdata & NHM5_AUXOUT_PULLDOWN)
        return 0;
    return cobba_auxout_mv(control);
}

static unsigned nhm5_headset_bias_mv(Dct3Machine *mach)
{
    const DspOps *dsp = machine_active_dsp(mach);
    const void *ctx = dsp ? machine_dsp_ctx(&mach->mad2, dsp) : NULL;
    const uint16_t control = ctx && dsp->cobba_audio_control ? dsp->cobba_audio_control(ctx) : 0;
    const uint16_t pdata = ctx && dsp->cobba_pdata ? dsp->cobba_pdata(ctx) : 0;
    return machine_nhm5_headset_bias_mv(mach, control, pdata);
}

bool machine_genio_janette_button_bias(const Dct3Machine *mach)
{
    // RM7L layout 11 has no feed. Layout 19 leaves V278/R278 unpopulated.
    if (!dct3_audio_connector_has_button_ctrl_2(machine_audio_connector(mach)))
        return false;
    const uint8_t *mem = mach->mad2.mem;
    const uint32_t mem_mask = mach->mad2.mem_mask;
    return mem && (mem[(MMIO_BASE + 0x20u) & mem_mask] &
                   mem[(MMIO_BASE + 0x24u) & mem_mask] & JANETTE_BUTTON_CTRL_2);
}

static unsigned rm7_janette_xmic_mv(Dct3Machine *mach, bool headset, bool shorted)
{
    const DspOps *dsp = machine_active_dsp(mach);
    const void *ctx = dsp ? machine_dsp_ctx(&mach->mad2, dsp) : NULL;
    const uint16_t pdata = ctx && dsp->cobba_pdata ? dsp->cobba_pdata(ctx) : 0;
    const bool clamped = (pdata & GENIO_JANETTE_AUXOUT_PULLDOWN) != 0;
    const uint16_t control = ctx && dsp->cobba_audio_control ? dsp->cobba_audio_control(ctx) : 0;
    const unsigned aux_mv = clamped ? 0u : cobba_auxout_mv(control);
    // RM7L A-6 / NAM-2 sheet 3 / NSM-3D sheet 6.
    // AUXOUT goes through R261, R260 and R258 (1040 Ω). V252 grounds
    // HS_MICBIAS between R261 and R260, leaving 570 Ω to XMIC+.
    // Where fitted, BUTTON_CTRL_2 feeds through 2.2 kΩ and a 0.6 V diode.
    // RB9 (8290) uses 1030 Ω total and a 1.8 kΩ R254 on BUTTON_CTRL_2.
    const bool rb9 = machine_audio_connector(mach) == DCT3_AUDIO_CONNECTOR_RB9_JANETTE;
    const unsigned aux = aux_mv ? (rb9 ? 971u : 962u) : 0u;
    const unsigned sink = clamped ? 1754u : 0u;
    const unsigned gpio = machine_genio_janette_button_bias(mach) ? (rb9 ? 556u : 455u) : 0u;
    // Conductances are in microsiemens. The EAD divider draws through
    // 200 kΩ. The plug adds both 100 Ω legs, the 1 kΩ return and a
    // nominal 1.8 kΩ released electret.
    const unsigned load = headset ? (shorted ? 833u : 333u) : 0u;
    return (aux_mv * aux + 2200u * gpio) / (aux + sink + gpio + 5u + load);
}

uint32_t machine_audio_accessory_input(Dct3Machine *mach, uint32_t value)
{
    const uint8_t state = mach->mad2.audio_accessory;
    const Dct3AudioConnector connector = machine_audio_connector(mach);
    if (dct3_audio_connector_is_janette(connector) || connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET) {
        const Dct3AudioAccessory accessory = audio_accessory_kind(state);
        const unsigned head = accessory == DCT3_ACCESSORY_NONE
            ? 0u : JANETTE_HEADDET;
        bool hook_low = state & MAD2_ACCESSORY_HOOK_PRESSED;
        if (hook_low && connector == DCT3_AUDIO_CONNECTOR_NHM5_JANETTE)
            hook_low = nhm5_headset_bias_mv(mach) != 0;
        if (hook_low && dct3_audio_connector_is_rm7_janette(connector))
            // With the plug shorted, the 1 kΩ return carries 5/6 of the
            // XMIC+ voltage to V251. Approximate its switching point at 600 mV.
            hook_low = rm7_janette_xmic_mv(mach, true, true) >= 720u;
        if (connector == DCT3_AUDIO_CONNECTOR_RM7L_JANETTE && dct3_audio_accessory_is_handsfree(accessory))
            hook_low = mach->mad2.ccont.charger_present;
        if (hook_low && connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET)
            hook_low = npm5_auxout_mv(mach) != 0;
        return (value & ~(JANETTE_HEADDET | JANETTE_HOOKDET)) |
            head | (hook_low ? 0u : JANETTE_HOOKDET);
    }
    const uint32_t hook = mach->mad2.model->asic.hookdet_mask;
    const uint32_t head = mach->mad2.model->asic.headdet_mask;
    return (value & ~(hook | head)) |
           (mad2_accessory_hookdet_high(state) ? hook : 0u) |
           (audio_accessory_kind(state) == DCT3_ACCESSORY_HEADSET ? 0u : head);
}

void machine_audio_accessory_gpio_changed(Dct3Machine *mach)
{
    const uint8_t state = mach->mad2.audio_accessory;
    if (!(state & MAD2_ACCESSORY_HOOK_PRESSED) ||
        !dct3_audio_connector_has_button_ctrl_2(machine_audio_connector(mach)))
        return;

    const bool low = !(machine_audio_accessory_input(mach, 0) & JANETTE_HOOKDET);
    if (low == ((state & ACCESSORY_GENIO_HOOK_LOW) != 0))
        return;
    mach->mad2.audio_accessory = state ^ ACCESSORY_GENIO_HOOK_LOW;
    mad2_raise_irq(&mach->mad2, 5);
}

static uint16_t system_xmic_adc(Dct3Machine *mach, Dct3AudioConnector connector)
{
    // NSE-5 A-7, NPE-3 sheet 3 and NHM-3 A-6 share the 47 kΩ bias,
    // 2.2 kΩ feed and nominal 330 Ω SGND return. The newer boards route
    // the transistor's PD2 to MAD2 RxPwr. NSE-5 uses COBBA PData2.
    const DspOps *dsp = machine_active_dsp(mach);
    const void *ctx = dsp ? machine_dsp_ctx(&mach->mad2, dsp) : NULL;
    const bool mad2wd1 = connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM;
    const bool clamped = mad2wd1
        ? !mad2wd1_pd2_high(mach->mad2.mem, mach->mad2.mem_mask)
        : ctx && dsp->cobba_pdata && !(dsp->cobba_pdata(ctx) & NSE5_HFU1_UNMUTE);
    unsigned xmic_mv = clamped ? 650u : 2800u;

    if (machine_audio_accessory(mach) == DCT3_ACCESSORY_HEADSET) {
        // Nominal effective DC loads, including the handset's SGND return.
        const unsigned load_ohms = (mad2wd1 ? 2000u : 2500u) + 330u;
        const unsigned feed_ohms = 2200u + (clamped ? 0u : 47000u);
        xmic_mv = xmic_mv * load_ohms / (feed_ohms + load_ohms);
        if (!clamped && ctx && dsp->cobba_audio_control) {
            const uint16_t control = dsp->cobba_audio_control(ctx);
            const unsigned aux_mv = cobba_auxout_mv(control);
            // V110 can source current when AUXOUT raises its base above the
            // pull-up's loaded emitter voltage. The transistor cannot sink.
            // On MAD2WD1 the 100 kΩ R203 contributes about 200 Ω at the
            // emitter with nominal gain 500 for V202.
            const unsigned base_feed_ohms = mad2wd1 ? 200u : 0u;
            const unsigned driven_mv = aux_mv > 650u
                ? (aux_mv - 650u) * load_ohms / (2200u + load_ohms + base_feed_ohms) : 0u;
            if (driven_mv > xmic_mv)
                xmic_mv = driven_mv;
        }
    }

    // EAD reads XMIC through the HeadDet filter. It saturates at VREF.
    if (xmic_mv >= 1500u)
        return 0x03FFu;
    return (uint16_t)((xmic_mv * 1023u + 750u) / 1500u);
}

static uint16_t nse6_headset_adc(Dct3Machine *mach)
{
    // US8 sheet A3-8. An open AUXOUT leaves the R257 (47 kΩ) pull-up
    // feeding XMIC through R256 (2.2 kΩ). A driven AUXOUT sets their junction.
    const DspOps *dsp = machine_active_dsp(mach);
    const void *ctx = dsp ? machine_dsp_ctx(&mach->mad2, dsp) : NULL;
    const unsigned aux_mv = ctx && dsp->cobba_audio_control
        ? cobba_auxout_mv(dsp->cobba_audio_control(ctx)) : 0;
    const unsigned supply_mv = aux_mv ? aux_mv : 2800u;
    const unsigned feed_ohms = aux_mv ? 2200u : 49200u;

    // Use a nominal 2.5 kΩ headset load with the grounded US8 SGND.
    // EAD reads through R261 (22 kΩ) and R140/R141 (1 MΩ each).
    const unsigned ead_load_ohms = 2022000u;
    const unsigned xmic_load_ohms = machine_audio_accessory(mach) == DCT3_ACCESSORY_HEADSET
        ? (unsigned)((uint64_t)ead_load_ohms * 2500u / (ead_load_ohms + 2500u)) : ead_load_ohms;
    const unsigned xmic_mv = (unsigned)((uint64_t)supply_mv * xmic_load_ohms /
                                        (feed_ohms + xmic_load_ohms));
    const unsigned ead_mv = xmic_mv * 1000u / 2022u;
    return (uint16_t)((ead_mv * 1023u + 750u) / 1500u);
}

static unsigned chaps_pph_xmic_mv(Dct3AudioAccessory accessory, unsigned current_adc)
{
    // NHM-5NX System Module Table 24 gives the two PPH-1 ID levels.
    // Approximate the shared return at 0.3 ohm with 1.893 mA per ICHAR code.
    const unsigned id_mv = accessory == DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC ? 2182u : 2603u;
    return id_mv - current_adc * 568u / 1000u;
}

void machine_sample_accessory_adc(Dct3Machine *mach)
{
    const Dct3AudioConnector connector = machine_audio_connector(mach);
    if (connector == DCT3_AUDIO_CONNECTOR_NSE5_SYSTEM ||
        connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM) {
        mach->mad2.ccont.adc[0] = system_xmic_adc(mach, connector);
        return;
    }
    if (connector == DCT3_AUDIO_CONNECTOR_NSE6_HEADSET) {
        mach->mad2.ccont.adc[0] = nse6_headset_adc(mach);
        return;
    }
    if (connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET) {
        // MA4 System Module Table 19 gives nominal EAD ranges with 2.1 V
        // AUXOUT. Scale their midpoints with bias. Use half AUXOUT at EAD
        // with the load removed until the unloaded divider is measured.
        unsigned ead_at_2v1 = 1050u;
        if (machine_audio_accessory(mach) == DCT3_ACCESSORY_HEADSET)
            ead_at_2v1 = mach->mad2.audio_accessory & MAD2_ACCESSORY_HOOK_PRESSED ? 850u : 1000u;
        const unsigned ead_mv = npm5_auxout_mv(mach) * ead_at_2v1 / 2100u;
        mach->mad2.ccont.adc[0] = (uint16_t)((ead_mv * 1023u + 750u) / 1500u);
        return;
    }
    if (!dct3_audio_connector_is_janette(connector))
        return;

    CcontState *cc = &mach->mad2.ccont;
    const Dct3AudioAccessory accessory = machine_audio_accessory(mach);
    if (accessory == DCT3_ACCESSORY_NONE && connector == DCT3_AUDIO_CONNECTOR_NSE8_JANETTE) {
        cc->adc[0] = 0x03FFu;
        return;
    }

    const DspOps *dsp = machine_active_dsp(mach);
    const void *ctx = dsp ? machine_dsp_ctx(&mach->mad2, dsp) : NULL;
    unsigned xmic_mv = 0;
    if (connector == DCT3_AUDIO_CONNECTOR_NHM5_JANETTE) {
        if (accessory == DCT3_ACCESSORY_NONE) {
            // UB4 sheet 2: R103 divides XMIC+ to ground even with the jack open.
            // Use the nominal bias level across the unloaded divider.
            xmic_mv = nhm5_headset_bias_mv(mach);
        } else if (accessory == DCT3_ACCESSORY_HEADSET) {
            // Nominal loads from NHM-5NX System Module, p. 63.
            const bool pressed = mach->mad2.audio_accessory & MAD2_ACCESSORY_HOOK_PRESSED;
            xmic_mv = nhm5_headset_bias_mv(mach) * (pressed ? 1300u : 1800u) / 2100u;
        } else if (ctx && cc->charger_present && dsp->cobba_pdata &&
                   !(dsp->cobba_pdata(ctx) & NHM5_AUXOUT_PULLDOWN)) {
            xmic_mv = chaps_pph_xmic_mv(accessory, cc->adc[7]);
        }
    } else if (dct3_audio_connector_is_rm7_janette(connector)) {
        xmic_mv = rm7_janette_xmic_mv(mach, accessory == DCT3_ACCESSORY_HEADSET,
                                     (mach->mad2.audio_accessory & MAD2_ACCESSORY_HOOK_PRESSED) != 0);
        if (ctx && dct3_audio_accessory_is_handsfree(accessory) && cc->charger_present &&
            dsp->cobba_pdata && !(dsp->cobba_pdata(ctx) & GENIO_JANETTE_AUXOUT_PULLDOWN)) {
            xmic_mv = chaps_pph_xmic_mv(accessory, cc->adc[7]);
        }
    } else if (ctx && accessory == DCT3_ACCESSORY_HEADSET && dsp->cobba_audio_control) {
        /* NSE-8 drives 2.1 V for the passive HDC-5 identification pass. */
        if (dsp->cobba_audio_control(ctx) & COBBA_AUDIO_AUX_2V1)
            xmic_mv = (mach->mad2.audio_accessory & MAD2_ACCESSORY_HOOK_PRESSED) ? 1300u : 1800u;
    } else if (ctx && accessory == DCT3_ACCESSORY_HANDSFREE &&
               cc->charger_present && dsp->cobba_pdata &&
               !(dsp->cobba_pdata(ctx) & NSE8_PPH1_UNMUTE)) {
        /* PPH-1 without HFM-8 generates its ID voltage with V202 off.
         * Approximate the return with 0.3 ohm and 21.4 mA/PSCC ADC code. */
        const unsigned sense = cc->adc[3] > cc->adc[2] ? (unsigned)cc->adc[3] - cc->adc[2] : 0u;
        xmic_mv = 2600u - sense * 642u / 100u;
    }

    // XMIC+ is divided by two and measured against a 1.5 V reference.
    cc->adc[0] = (uint16_t)((xmic_mv * 1023u + 1500u) / 3000u);
}

static void machine_update_audio_connector(Dct3Machine *mach, uint8_t state)
{
    const uint8_t previous = mach->mad2.audio_accessory;
    const Dct3AudioConnector connector = machine_audio_connector(mach);
    if (dct3_audio_connector_is_janette(connector) || connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET) {
        const uint32_t before = machine_audio_accessory_input(mach, 0);
        mach->mad2.audio_accessory = state;
        const uint32_t after = machine_audio_accessory_input(mach, 0);
        if (dct3_audio_connector_has_button_ctrl_2(connector) && !(after & JANETTE_HOOKDET))
            mach->mad2.audio_accessory |= ACCESSORY_GENIO_HOOK_LOW;
        const uint32_t edges = before ^ after;
        if (edges & JANETTE_HOOKDET) mad2_raise_irq(&mach->mad2, 5);
        if (edges & JANETTE_HEADDET) mad2_raise_irq(&mach->mad2, 6);
        return;
    }
    const bool had_headset = audio_accessory_kind(previous) == DCT3_ACCESSORY_HEADSET;
    const bool headset = audio_accessory_kind(state) == DCT3_ACCESSORY_HEADSET;
    mach->mad2.audio_accessory = state;
    if (connector != DCT3_AUDIO_CONNECTOR_NSE5_SYSTEM &&
        connector != DCT3_AUDIO_CONNECTOR_NSE6_HEADSET &&
        connector != DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM)
        mad2_set_headset(&mach->mad2, headset);
    if (mad2_accessory_hookdet_high(previous) != mad2_accessory_hookdet_high(state))
        mad2_raise_irq(&mach->mad2, 5);
    if (had_headset != headset)
        mad2_raise_irq(&mach->mad2, 6);
}

bool machine_audio_accessory_supported(const Dct3Machine *mach, Dct3AudioAccessory accessory)
{
    const Dct3AudioConnector connector = machine_audio_connector(mach);
    if (connector == DCT3_AUDIO_CONNECTOR_NSE6_HEADSET || connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET)
        return accessory == DCT3_ACCESSORY_NONE || accessory == DCT3_ACCESSORY_HEADSET;
    if (accessory == DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC)
        return connector == DCT3_AUDIO_CONNECTOR_NHM5_JANETTE ||
               dct3_audio_connector_is_rm7_janette(connector);
    return connector != DCT3_AUDIO_CONNECTOR_UNMODELED &&
           (accessory == DCT3_ACCESSORY_NONE || accessory == DCT3_ACCESSORY_HEADSET ||
            accessory == DCT3_ACCESSORY_HANDSFREE);
}

bool machine_attach_audio_accessory(Dct3Machine *mach, Dct3AudioAccessory accessory)
{
    if (!machine_audio_accessory_supported(mach, accessory))
        return false;
    if (machine_audio_accessory(mach) != accessory) {
        const Dct3AudioConnector connector = machine_audio_connector(mach);
        const DspOps *dsp = machine_active_dsp(mach);
        if (connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET && dsp && dsp->mu4_set_mono) {
            if (dsp_domain_sync(mach) != 0)
                return false;
            dsp->mu4_set_mono(machine_dsp_ctx(&mach->mad2, dsp), accessory == DCT3_ACCESSORY_HEADSET);
        }
        machine_update_audio_connector(mach, (uint8_t)accessory);
        if (connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM)
            mbus_hfu2_connect(&mach->mad2.mbus, accessory == DCT3_ACCESSORY_HANDSFREE,
                              mach->mad2.rtc_mono);
    }
    return true;
}

bool machine_set_headset_hook(Dct3Machine *mach, bool pressed)
{
    if (!machine_audio_accessory_supported(mach, DCT3_ACCESSORY_HEADSET) ||
        machine_audio_accessory(mach) != DCT3_ACCESSORY_HEADSET)
        return false;
    if (machine_audio_connector(mach) == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET &&
        dsp_domain_sync(mach) != 0)
        return false;
    machine_update_audio_connector(mach, DCT3_ACCESSORY_HEADSET |
                                   (pressed ? MAD2_ACCESSORY_HOOK_PRESSED : 0));
    return true;
}

bool machine_toggle_hfu2_input(Dct3Machine *mach, MbusHfu2Input input)
{
    if (machine_audio_connector(mach) != DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM ||
        machine_audio_accessory(mach) != DCT3_ACCESSORY_HANDSFREE)
        return false;
    MbusState *bus = &mach->mad2.mbus;
    mbus_hfu2_set_inputs(bus, mbus_hfu2_inputs(bus) ^ input, mach->mad2.rtc_mono);
    return true;
}

void mad2_set_headset(Mad2* m, int connected)
{
    if (m)
        m->ccont.adc[0] = connected ? 0x000u : 0x03FFu;
}

static uint64_t mad2_timer0_next_match(const Mad2* m) {
    uint64_t den = DCT3_ARM_HZ * ((uint64_t)m->t0_div + 1u);
    uint64_t raw = (m->rtc_mono * DCT3_T0_HZ) / den;
    uint16_t current = (uint16_t)(raw + m->t0_offset);
    uint32_t delta = (uint16_t)(m->t0_dest - current);
    if (!delta) delta = 65536u;
    uint64_t target = raw + delta;
    return (target * den + DCT3_T0_HZ - 1u) / DCT3_T0_HZ;
}

static void deadline_min(uint64_t* next, uint64_t candidate) {
    if (candidate && candidate < *next) *next = candidate;
}

#if DCT3_HAS_C54X
static bool machine_schedules_rf(const Dct3Machine *mach)
{
    return mach->dsp_composition == DSP_COMPOSITION_EVENT && !mach->dsp_event_halted;
}
#endif

uint64_t mad2_next_event_cycle(Mad2* m, const DspOps *dsp) {
    if (!m) return UINT64_MAX;
    uint64_t next = UINT64_MAX;
    deadline_min(&next, sim_next_wake(m));
    deadline_min(&next, m->rtc.min_next);
    deadline_min(&next, m->rtc_sec_next);
    deadline_min(&next, m->t1_wrap_next);
    deadline_min(&next, m->fiq8_next_cyc);
    deadline_min(&next, m->fiq3_deadline_cyc);
    deadline_min(&next, mbus_next_wake(&m->mbus));
    deadline_min(&next, m->wdt.deadline_cyc);
    deadline_min(&next, m->battery_deadline);
    deadline_min(&next, m->flash.deadline);
    deadline_min(&next, mad2_timer0_next_match(m));
    const DspOps* d = dsp;
    if (d && d->next_wake) {
      void *ctx = machine_dsp_ctx(m, d);
      Dct3Machine *mach = machine_from_mad2(m);
#if DCT3_HAS_C54X
      if (machine_schedules_rf(mach))
          deadline_min(&next, cobba_rf_next_wake(&mach->cobba_rf));
#endif
      DspHostServices svc = machine_dsp_services(mach);
      deadline_min(&next, d->next_wake(ctx, &svc));
    }
    return next;
}

// Advance Timer0 from the CPU cycle count; latch IRQ4 when it crosses dest.
// Use the real Timer0 frequency relative to the ARM clock so the firmware's
// programmed intervals map to a faithful number of CPU cycles: Timer0 ticks at
// 33055/(div+1) Hz, the MAD ARM at ~13 MHz. This keeps the scheduler tick and
// timed checks consistent and avoids both the ISR-overshoot storm and timeouts.
// (DCT3_ARM_HZ / DCT3_T0_HZ defined near the top with the IO offsets.)
void mad2_timers_tick(Mad2* m, const DspOps *dsp, uint32_t cycles) {
    // Monotonic time base for the CCONT RTC. cpu->cycles is periodically rebased down
    // by 0x20000000 (DCT3_EVENT_SLICE) to avoid int32 overflow; undo that here so the
    // accumulator only ever increases (1 RTC second = 13e6 cycles at the ARM clock).
    { int64_t d = (int64_t)cycles - (int64_t)m->rtc_last_cyc;
      if (d < 0) d += 0x20000000;
      m->rtc_mono += (uint64_t)d; m->rtc_last_cyc = cycles; }
    if (m->flash.deadline && m->rtc_mono >= m->flash.deadline)
        flash_advance_to(&m->flash, m->mem, m->mem_mask, m->rtc_mono);
    if (sim_next_wake(m) <= m->rtc_mono)
        sim_advance_to(m, m->rtc_mono);
    if ((m->ccont.adc[5] >= CCONT_CHARGER_PRESENT_ADC) != m->ccont.charger_present ||
        (m->battery_deadline && m->rtc_mono >= m->battery_deadline))
        mad2_service_charger(m);
    // ===== PERF: nextEvent body-skip (the hot-path win) =======================================
    // Profiling: the timer-edge body below (RTC-MIN..FIQ4) is ~73% of the 3310's runtime — NOT
    // the arithmetic (removing individual timer divides changed nothing; skipping the whole body
    // was 3.5x) but the cache pressure of touching ~20 scattered Mad2 fields + a per-tick FIQ2
    // ack call EVERY instruction. When every edge source is quiescent the body is a no-op, so
    // bypass it straight to the (free) DSP pump + Timer0. The guard covers EVERY source that can
    // fire or needs per-tick servicing. Timer0 continues after the skipped block.
    if (m->rtc_mono < m->rtc.min_next                 // RTC-MIN (INT5) not due
        && m->rtc_mono < m->t1_wrap_next                 // Timer1 16-bit wrap not due
        && !m->rtc.alr_enabled                           // RTC-alarm subsystem not armed (block 1)
        && !(m->ccont.int_lines & 0x80)                     // no un-acked RTC-alarm line (block 2)
        && (!m->fiq8_next_cyc || m->rtc_mono < m->fiq8_next_cyc)
        && !m->power_off                                 // not in the power-off latch
        && (!m->fiq3_deadline_cyc || m->rtc_mono < m->fiq3_deadline_cyc)
        && (!mbus_next_wake(&m->mbus) || m->rtc_mono < mbus_next_wake(&m->mbus))
        && !m->mbus.txe && !m->mbus.rxdrdy               // no MBUS FIQ2 source
        && !(m->fiq_pending & (1u << 2))                 // FIQ2 not pending (still needs deassert)
        && (!m->wdt.deadline_cyc || m->rtc_mono < m->wdt.deadline_cyc))
        goto edge_skip;
    // CCONT RTC-MIN interrupt (CContINT5): fires once per real minute. The 3310 idle
    // clock shows HH:MM, so the firmware drives its per-minute clock tick/redraw from
    // INT5 (it unmasks INT5 in reg 0x0F only once the user sets the time; RTC-SEC/INT4
    // stays masked). RTC-MIN is the seconds-counter carry, so setting RTC seconds
    // re-phases rtc_min_next to that counter's next 59->0 rollover. Writes to the
    // independent minute/hour/day counters leave it alone. 1 minute = 13e6 cycles/s * 60.
    // PERF: cached next-minute target — the per-instruction hot path is a single compare.
    // Advance from the previous deadline (rather than rounding rtc_mono to a power-on
    // boundary) so the seconds-counter phase remains stable across every later minute.
    if (m->rtc_mono >= m->rtc.min_next) {
        const uint64_t period = DCT3_ARM_HZ * 60ull;
        uint64_t due = 1u + (m->rtc_mono - m->rtc.min_next) / period;
        m->rtc.min_next += due * period;
        m->rtc_last_min += (uint32_t)due;
        m->ccont.int_lines |= 0x20;   // INT5 RTC-MIN pending
        m->rtc_min_edges++;
        cc_int_update(&m->ccont, &m->irq_pending);
    }
    // Latch CCONT RTC-SECOND (INT4). The firmware's mask gates delivery onto IRQ2.
    if (m->rtc_sec_next == 0) m->rtc_sec_next = ((m->rtc_mono / 13000000ull) + 1u) * 13000000ull;
    if (m->rtc_mono >= m->rtc_sec_next) {
        m->rtc_sec_next = ((m->rtc_mono / 13000000ull) + 1u) * 13000000ull;
        m->ccont.int_lines |= 0x10;
        cc_int_update(&m->ccont, &m->irq_pending);
    }
    // CCONT RTC-ALARM interrupt (CContINT7 / RTC-ALR, cascade bit7). When an alarm
    // time is armed (regs 0x0B/0x0C written) and the running RTC hour:minute matches
    // the programmed wakeup, the CCONT raises INT7 -> IRQ2 (one-shot per armed window).
    //
    // DELIBERATELY PASSIVE BY DEFAULT (RTCALARM env to arm). Asserting INT7 wedges the
    // CPU in our current OS bring-up: the firmware's IRQ2 cascade handler reads CCONT
    // reg 0x0E, but there is no scheduled RTC-alarm task to ACK bit7 (that task lives
    // behind the manager-scheduling wall, see project-state). cc_int_update is level-
    // driven, so an un-acked INT7 re-asserts IRQ2 every return-from-handler -> infinite
    // IRQ2 ISR (verified: 90k+ IRQs, CPU pinned in IRQ mode at 0x002997B6). This is the
    // same "destructive action gated OFF by default" rule the watchdog/power-off follow:
    // we keep the register state (0x0B/0x0C arm + the wakeup match) faithful, but only
    // pulse INT7 when explicitly enabled. SAFETY: even when enabled, auto-release the
    // line if the firmware hasn't acked it within a bounded window, so it can NEVER
    // infinite-loop the CPU. On real HW (or once the alarm task is scheduled) the
    // firmware acks bit7 and the line drops normally; this only catches the un-serviced
    // case our incomplete OS state produces.
    if (m->rtc.alr_enabled && m->rtc.alr_armed && !m->rtc.alr_fired) {
        uint32_t now = m->rtc.base_sec + (uint32_t)((m->rtc_mono - m->rtc.base_cyc) / 13000000u);
        uint8_t cur_min = (uint8_t)((now / 60) % 60);
        uint8_t cur_hr  = (uint8_t)((now / 3600) % 24);
        if (cur_min == m->rtc.alr_min && cur_hr == m->rtc.alr_hr) {
            m->rtc.alr_fired = 1;        // one-shot until re-armed
            m->ccont.int_lines |= 0x80;     // INT7 RTC-ALR pending
            m->rtc.alr_edges++;
            m->rtc.alr_assert_cyc = m->rtc_mono;   // start the un-ack watchdog window
            cc_int_update(&m->ccont, &m->irq_pending);
        }
    }
    // Auto-release safety: if INT7 stays asserted (firmware never wrote reg 0x0E bit7
    // to clear it) for longer than a short window, force-release it so a never-serviced
    // alarm cannot pin the CPU in the IRQ2 ISR. ~0.25 s at the ARM clock is far longer
    // than any real IRQ2 service path but short enough to break a runaway.
    if ((m->ccont.int_lines & 0x80) && m->rtc.alr_assert_cyc &&
        (m->rtc_mono - m->rtc.alr_assert_cyc) > (13000000ull / 4)) {
        m->ccont.int_lines &= (uint8_t)~0x80u;   // drop the un-acked INT7 line
        m->rtc.alr_assert_cyc = 0;
        cc_int_update(&m->ccont, &m->irq_pending);
    }
    // Timer1: a 16-bit free-running time base (IO_CTSI_TMR1 0x20004) and an optional
    // FIQ5 overflow interrupt. Two separate things, gated separately:
    //
    //  - The COUNTER free-runs continuously (33055 Hz CTSI timebase). It is a pure time
    //    base read by timer_get_raw_time and by the boot sleep-finalize gate (0x2E4278
    //    needs [0x20006]-[0x20004] >= 30), so it ALWAYS advances — independent of the
    //    FIQ8 enable. Sampled from CPU cycles so it stays monotonic with the timebase.
    //
    //  - The FIQ5 OVERFLOW INTERRUPT fires on each 16-bit wrap, but ONLY while the
    //    Timer1/FIQ8 overflow interrupt is enabled in IO_PUP_FIQ8 (0x20016 bit0 EN set,
    //    bit2 MSK clear). The 3310 ROM NEVER writes 0x20016 — it relies on the reset
    //    default having it ENABLED (see mad2_init). So fiq8_ctrl powers up ENABLED and
    //    FIQ5 fires on every Timer1 wrap, matching real HW.
    //
    //    Why this matters: the firmware's FIQ5 handler 0x2E4418 -> 0x298F68 walks the
    //    soft-timer list (its time base is the Timer0 counter), ages the timeout timers,
    //    and turns the backlight LEDs off after the inactivity window. NOTHING else drives
    //    that walk (the FIQ4/Timer0 handler 0x2E4426 runs a different worker, 0x298B20),
    //    so FIQ5 is required for the LED timeout. The counter + wrap are derived from the
    //    MONOTONIC rtc_mono accumulator (NOT the raw `cycles` arg — the web caller passes
    //    cpu->cycles, which the core periodically rebases down by 0x20000000; using it
    //    directly made Timer0/Timer1 jump backwards every ~41s, glitching anything that
    //    reads them as an elapsed-time base, e.g. the stopwatch and the LED-timeout walk).
    // PERF: cached 16-bit-wrap TARGET — per-tick is a single compare (no per-instruction
    // mul+div). The Timer1 counter is computed lazily on READ (mad2_t1_value, IO_SLEEP_CTR);
    // the next wrap boundary is recomputed (ceil) only AT the edge. Byte-identical: the wrap
    // fires at the first instruction boundary where floor(rtc_mono*t1_hz/ARM_HZ) crosses the
    // next 65536 multiple — exactly the old `c1 < prev1` crossing. ovf_en gates the FIQ, but
    // the deadline always advances (ovf_en-independent), so toggling it behaves as before.
    if (m->rtc_mono >= m->t1_wrap_next) {
        if (m->t1_ovf_en) { m->t1_overflows++; mad2_raise_fiq(m, 5); }   // FIQ5 (0x2E4418)
        uint64_t counts = (m->rtc_mono * (uint64_t)m->t1_hz) / DCT3_ARM_HZ;
        uint64_t next_boundary = ((counts >> 16) + 1u) << 16;            // next 65536-count wrap
        m->t1_wrap_next = (next_boundary * DCT3_ARM_HZ + m->t1_hz - 1u) / m->t1_hz;  // ceil -> rtc_mono
    }
    // FIQ8 ct_timer: a 100 Hz periodic the firmware enables on demand (0x2E6D8C: 0x20016
    // EN=1, MSK=0) to drive the centisecond soft-timers — the stopwatch up-counter
    // [0x11139C] and countdown [0x111398], serviced by handler 0x2E6DD4. While enabled,
    // set the hardware ACT bit (bit1) on each centisecond boundary so the FIQ dispatch
    // loop 0x2E6FBE runs the handler; the handler acks ACT (write-1-to-clear) and
    // mad2_fiq_poll asserts the FIQ until then. 1 centisecond = 13e6/100 cycles, derived
    // from the MONOTONIC rtc_mono accumulator (not the rebased `cycles`). Disabled at
    // boot (MSK set), so this is dormant until the firmware starts a stopwatch/countdown.
    if (m->fiq8_next_cyc && m->rtc_mono >= m->fiq8_next_cyc &&
        (m->fiq8_ctrl & 0x01) && !(m->fiq8_ctrl & 0x04)) {
        uint64_t period = DCT3_ARM_HZ / (m->fiq8_hz ? m->fiq8_hz : 100u);
        if (!period) period = 1;
        uint64_t elapsed = m->rtc_mono - m->fiq8_next_cyc;
        uint64_t events = 1u + elapsed / period;
        m->fiq8_next_cyc += events * period;
        m->fiq8_ctrl |= 0x02;         // ct_timer fired -> ACT pending (FIQ8)
        m->fiq8_ticks += events;
    }
    // Watchdog starvation diagnostic + (optional, armed-only) time-out reset. The
    // firmware kicks the dog regularly; if no kick arrives within the time-out window
    // (the real CCONT WDT is 49 s at the RE-confirmed reload value 0x31), record a
    // starvation. We do
    // NOT reset the CPU by default (our pacing can starve it): WDTRESET=1 latches a
    // trip. A power-off (WDT=0) deliberately stops feeding, so don't count that.
    if (m->wdt.deadline_cyc && m->rtc_mono >= m->wdt.deadline_cyc &&
        m->wdt.reg != 0x00 && m->wdt.cc != 0x00 && !m->power_off && !m->wdt.disabled) {
        // 49 s window on rtc_mono — the RE-confirmed real-HW CCONT WDT timeout
        // (D-09): CCONT_RESET_WDT 0x2EEB94 reloads WDReg with 49 (0x31) every kick,
        // WDReg is denominated in seconds (0x20=32 s default). Was a 6 s placeholder
        // (~8x too short); the firmware kicks ~every 1.49 s so 49 s leaves ~47 s of
        // margin. Measured on rtc_mono (NOT cpu->cycles, which rebases every ~40 s).
        uint64_t window = m->wdt.window_cyc ? m->wdt.window_cyc : 1u;
        uint64_t events = 1u + (m->rtc_mono - m->wdt.deadline_cyc) / window;
        m->wdt.starved += events;
        m->wdt.deadline_cyc += events * window;
        if (m->wdt.reset_armed) m->wdt.tripped = 1;  // armed only; no actual halt here
    }
    // Clean power-off (ccont_poweroff wrote WDT/reg05 = 0x00). Surface it as state and
    // treat it as the faithful NVRAM-flush point. We do NOT halt during normal boot:
    // POWEROFF=1 lets a genuine power-off latch the commit (still no CPU stop here, to
    // never risk a boot regression). The web/host can poll power_off to show "off".
    if (m->power_off && !m->power_off_commit) {
        if (m->power_off_armed) m->power_off_commit = 1;  // flush committed (diagnostic)
    }
    if (m->fiq3_deadline_cyc && m->rtc_mono >= m->fiq3_deadline_cyc) {
        m->fiq3_deadline_cyc = 0;
        mad2_raise_fiq(m, 3);                         // MBUS timer event (FIQ3)
    }
    // MBUS transmit engine: when the loaded byte finishes shifting, the TX register
    // goes empty; while the transmitter is enabled this raises FIQ2 (the MBUS event
    // ISR), which loads the next byte. FIQ2 de-asserts when the firmware writes the
    // next byte (clears mbus_txe) or disables TX (clears control bit5), so it fires
    // exactly once per byte and not after the final byte (no storm).
    if (mbus_next_wake(&m->mbus) && m->rtc_mono >= mbus_next_wake(&m->mbus)) {
        const bool hfu2_connector = m->model &&
            m->model->audio_connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM;
        if (mbus_tick(&m->mbus, m->rtc_mono, &m->fiq_pending, hfu2_connector) && m->fiq3_deadline_cyc)
            m->fiq3_deadline_cyc = m->rtc_mono + MBUS_TIMER_RTC;
    }
    // Body-skip rejoin: a quiescent tick jumps here, bypassing the edge body above.
  edge_skip:
    // RF-calibration checksum repair — shared, model-agnostic, SELF-HEALING. A library-extract image
    // can ship an RF-calib checksum inconsistent with its own calibration data, so the boot self-
    // test recomputes the sum, finds it != stored, and fails -> CONTACT SERVICE. Any model that hits
    // this sets profile .calib_cksum_off/val; we write the correct checksum before the self-test
    // reads it. calib_cksum_i2c picks the store: the IN-FLASH EEPROM (m->mem, off = flash device
    // addr — e.g. the 6250) or the EXTERNAL I2C EEPROM (m->i2c_eeprom, off = chip offset — the
    // serial-bus reprint/repair-blob variants). Both stores are ready by the first tick (m->mem is
    // assigned post-init; m->i2c_eeprom is loaded in mad2_init). The in-flash analog of the 5110's
    // external tune-checksum fix (ext_eeprom.c). 0 off = no repair (byte-identical for every other
    // model). See models/model.h calib_cksum_* + src/models/6250 (NHM-3 v5.00).
    // NOT a one-shot: a WARM REBOOT re-inits mad2 and RELOADS the i2c blob / may reload flash,
    // restoring the inconsistent stored value — so re-write it whenever it drifts (a cheap 2-byte
    // compare, gated on calib_cksum_off). This is why a rebooted 6250 no longer falls to CS.
    if (m->model && m->model->calib_cksum_off) {
        uint16_t v = m->model->calib_cksum_val;
        uint8_t hi = (uint8_t)(v >> 8), lo = (uint8_t)(v & 0xFF);
        if (m->model->calib_cksum_i2c) {
            uint32_t off = m->model->calib_cksum_off;
            if (m->i2c_loaded && off + 1 < sizeof m->i2c_eeprom && off + 1 < m->model->i2c_eeprom_size
                && (m->i2c_eeprom[off] != hi || m->i2c_eeprom[off + 1] != lo)) {
                m->i2c_eeprom[off] = hi; m->i2c_eeprom[off + 1] = lo;
            }
        } else if (m->mem) {
            uint32_t off = m->model->calib_cksum_off & (m->mem_mask ? m->mem_mask : 0x00FFFFFFu);
            if (m->mem[off] != hi || m->mem[off + 1] != lo) { m->mem[off] = hi; m->mem[off + 1] = lo; }
        }
    }
    // DSP pump (mailbox acks, IRQ4 generation, self-test + boot-msg injection) is
    // per-model behaviour (DspOps; see models/model.h and src/mad2/dsp/dsp_rom4.c / dsp_rom6.c).
    // Runtime RF/GSM work is deadline-driven: a backend that supplies next_wake /
    // advance_to is serviced only when its monotonic event deadline has arrived.
    MdiCursorSnapshot mcu_ring_sample;
    int have_mcu_ring_sample = 0;
    { const DspOps* d = dsp;
      if (d) {
          void *ctx = machine_dsp_ctx(m, d);
          Dct3Machine *mach = machine_from_mad2(m);
          /* The native C54x core has an explicitly audited hot input set. Its
           * cold firmware/config/SIM projection remains fresh for bus and
           * lifecycle hooks, but is not rebuilt 65M times per run. This
           * native-only composition-edge dispatch leaves profile DspOps
           * facts-only. */
#if DCT3_HAS_C54X
          if (d == &mad2_dsp_c54x) {
              /* T1: one reference grant through the domain seam. The
               * scheduler no longer knows the backend tick entry. */
              DspDomain dom;
              dsp_domain_init(&dom, mach, ctx);
              dsp_domain_tick(&dom);
          } else {
#else
          {
#endif
#if DCT3_HAS_C54X
              /* RF publishes due air events before any DSP work at this time. */
              if (machine_schedules_rf(mach) &&
                  cobba_rf_next_wake(&mach->cobba_rf) <= m->rtc_mono)
                  cobba_rf_service_wake(&mach->cobba_rf, m->rtc_mono,
                      d->rf_tx_iq_observer ? d->rf_tx_iq_observer(ctx) : NULL);
#endif
              /* P69-for-HLE: the fw/cfg/sim projection is boot-stable, so
               * the per-step dispatch refreshes only the clock in place
               * instead of copying the full 248-byte view every ARM step. */
              DspHostServices *svc = machine_dsp_services_ref(mach);
              if (d->sync_cycle) d->sync_cycle(ctx, svc, m->rtc_mono);
              if (d->advance_to &&
                  (!d->next_wake || d->next_wake(ctx, svc) <= m->rtc_mono))
                  d->advance_to(ctx, svc, m->rtc_mono);
              // The Mad2 clock root lives in dispatch now: backends only read
              // svc.clock.dsp_steps, so advance the free-running counter here.
              if (d->tick) { m->dsp_steps++; d->tick(ctx, svc); }
          }
          // MDILOG: one ring trace for every engine (see dsp/mdi/mdi_trace.h). This is the MCU-RAM
          // viewpoint, so it covers rom4/rom6 and the MCU's own side under co-sim.  The
          // co-sim HPI observer is canonical for M2D producer records because it carries the
          // DSP execution clock; the MCU copy still samples and advances its cursor, but masks
          // that duplicate payload direction only.
          { static MdiTrace mcu_view;
            if (mdi_trace_level() &&
                mdi_trace_sample(m, &mcu_ring_sample, mdi_trace_peek_mem, 0)) {
                have_mcu_ring_sample = 1;
                MdiTraceProducerMask producer_mask = MDI_TRACE_PRODUCER_ALL;
#if DCT3_HAS_C54X
                if (d == &mad2_dsp_c54x)
                    producer_mask = MDI_TRACE_PRODUCER_D2M;
#endif
                mdi_trace_poll_snapshot_producer_mask(
                    m, &mcu_view, "mcu", mdi_trace_peek_mem, 0,
                    &mcu_ring_sample, producer_mask);
            } }
      } }
    /* The DSP/RF boundary is the only point at which native D2M records are
     * sampled.  The observer snapshots producer-tail records here and exposes
     * them only after a later firmware consumer-head advance. */
    /* A co-sim backend supplies its live HPI sample; HLE engines can share the
     * MCU-RAM sample acquired for MDILOG instead of rereading the two D2M
     * cursors.  The observer entry point gives a supplied co-sim sample
     * precedence over this optional MCU sample and consumes it once. */
    /* Lean normal (W3): without a NATIVE_JOIN subscriber the whole per-step
     * collection (view init, cursor reads, ring walk, enqueue) is absent.
     * The flag is composition-set once and defaults to poll. */
    Dct3Machine *dm = machine_from_mad2(m);
    if (dm->native_d2m.poll_enabled && !observe_dsp_ring_at_bus(dm))
        native_d2m_observer_poll_snapshot(dm,
                                          have_mcu_ring_sample
                                              ? &mcu_ring_sample : NULL);
    uint16_t c = mad2_t0_value(m);
    uint16_t prev = m->t0_last;
    m->t0_last = c;
    m->t0_counter = c;
    uint16_t span = (uint16_t)(c - prev);
    if (span) {
        uint16_t to_dest = (uint16_t)(m->t0_dest - prev);
        if (to_dest != 0 && to_dest <= span) {
            // Timer0's destination match raises the MCU scheduler's FIQ4.
            ++m->timer0_matches;
            mad2_raise_fiq(m, 4);
        }
    }

    // EEPROM re-provisioning service (services/identity_provision.c). Idle unless a run was
    // explicitly started, and then it only feeds MBUS frames the firmware's own service
    // handlers answer — so it is inert on every boot that never asks for it. It lives on the
    // shared platform tick because it needs a PER-STEP feed window (the firmware's MBUS
    // RX-enable opens only briefly between bytes) and must work identically in the web and
    // native builds.
    identity_provision_tick(m);
}

uint64_t machine_wait_deadline(Dct3Machine *mach)
{
    uint64_t now = mach->mad2.rtc_mono;
    uint64_t next = sim_clock_only_deadline(&mach->mad2.sim);
    const CcontState *cc = &mach->mad2.ccont;
    if (mach->dsp_composition != DSP_COMPOSITION_C54X ||
        next <= now ||
        mach->mad2.reset_request || mach->mad2.power_off || mach->mad2.rtc.alr_enabled ||
        (cc->int_lines & 0x80u) ||
        ((cc->adc[5] >= CCONT_CHARGER_PRESENT_ADC) != cc->charger_present) ||
        mach->mad2.rtc.min_next <= now ||
        mach->mad2.t1_wrap_next <= now ||
        (mach->mad2.model && mach->mad2.model->calib_cksum_off) ||
        (mach->native_d2m.poll_enabled && !observe_dsp_ring_at_bus(mach)) ||
        mdi_trace_level() ||
        identity_provision_state() == IDPROV_RUNNING ||
        mach->mad2.t0_last != mad2_t0_value(&mach->mad2))
        return 0;

    /* RTC-SEC is serviced only when the slow edge body runs. It
     * cannot trigger that body by itself. */
    deadline_min(&next, mach->mad2.rtc.min_next);
    deadline_min(&next, mach->mad2.t1_wrap_next);
    deadline_min(&next, mach->mad2.fiq8_next_cyc);
    deadline_min(&next, mach->mad2.fiq3_deadline_cyc);
    deadline_min(&next, mbus_next_wake(&mach->mad2.mbus));
    deadline_min(&next, mach->mad2.wdt.deadline_cyc);
    // Stable charger inputs only need a tick when the next battery step is due.
    deadline_min(&next, mach->mad2.battery_deadline);
    if (mach->mad2.mbus.txe || mach->mad2.mbus.rxdrdy || (mach->mad2.fiq_pending & (1u << 2))) {
        /* The ordinary scheduler stays in its slow body with these levels
         * set. A stationary level still has no per-step MBUS mutation,
         * but RTC seconds now run on their own deadline. */
        if (mach->mad2.rtc_sec_next <= now)
            return 0;
        deadline_min(&next, mach->mad2.rtc_sec_next);
    }
    deadline_min(&next, mach->mad2.flash.deadline);
    deadline_min(&next, mad2_timer0_next_match(&mach->mad2));
    return next > now ? next : 0;
}

void machine_wait_close(Dct3Machine *mach)
{
    mach->mad2.t0_last = mach->mad2.t0_counter = mad2_t0_value(&mach->mad2);
}
