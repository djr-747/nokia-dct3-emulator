/* Handset audio connectors, accessory detection and microphone bias.
 * Board wiring selects the circuit. Sample the contacts and bias network
 * when the host changes a switch or firmware requests an ADC value. */
#include "machine/machine.h"
#include "machine/dsp_domain.h"
#include "hw/cobba/cobba_audio.h"
#include "hw/mad2/mmio.h"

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
    if (connector == DCT3_AUDIO_CONNECTOR_GM8B)
        return accessory == DCT3_ACCESSORY_NONE; /* Fixed radio and handset audio. */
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
        if (connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET && dsp && dsp->mu4_set_jack) {
            if (dsp_domain_sync(mach) != 0)
                return false;
            /* The MA4 plug remains usable even when MU4 is absent. */
            dsp->mu4_set_jack(machine_dsp_ctx(&mach->mad2, dsp), MU4_JACK_MONO,
                              accessory == DCT3_ACCESSORY_HEADSET);
        }
        machine_update_audio_connector(mach, (uint8_t)accessory);
        if (connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM) {
            mbus_hfu2_connect(&mach->mad2.mbus, accessory == DCT3_ACCESSORY_HANDSFREE,
                              mach->mad2.rtc_mono);
            peripheral_schedule(&mach->mad2.peripherals, mbus_next_wake(&mach->mad2.mbus));
        }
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
    peripheral_schedule(&mach->mad2.peripherals, mbus_next_wake(bus));
    return true;
}

void mad2_set_headset(Mad2* m, int connected)
{
    if (m)
        m->ccont.adc[0] = connected ? 0x000u : 0x03FFu;
}
