// The board wiring converts CCONT PWM and MAD2 GPIO into battery current.
// Only changes to the inputs and the next voltage step need service.
#include "machine/machine.h"
#include "hw/mad2/mmio.h"

#define VBATT_FULL 0x02C0u

static bool charger_is_chaps(Dct3ChargerCircuit circuit)
{
    return circuit == DCT3_CHARGER_CHAPS_NHM5 ||
           circuit == DCT3_CHARGER_CHAPS_GENIO ||
           circuit == DCT3_CHARGER_CHAPS_GENOUT ||
           circuit == DCT3_CHARGER_CHAPS_GENIO2 ||
           circuit == DCT3_CHARGER_CHAPS_PCMIO;
}

static uint64_t battery_rise_period(Dct3ChargerCircuit circuit, unsigned current,
                                    const Dct3BatteryPack *pack)
{
    // Approximate a 1 V rise across the pack's nominal capacity.
    // CHAPS uses 1.893 mA per ICHAR code and 6.25 mV per VBATT code.
    if (charger_is_chaps(circuit)) {
        const unsigned capacity = pack ? pack->capacity_mah : 900u;
        return DCT3_ARM_HZ * 10697ull * capacity / (900u * current);
    }
    // PSCC uses 4.7 mV per VBATT code and 21.4 mA per sense-drop code.
    const unsigned capacity = pack ? pack->capacity_mah : 1250u;
    return DCT3_ARM_HZ * 991ull * capacity / (1250u * current);
}

static unsigned battery_sense(const CcontState *cc, bool pscc)
{
    if (!pscc) return cc->adc[7];
    return cc->adc[3] > cc->adc[2] ? (unsigned)cc->adc[3] - cc->adc[2] : 0u;
}

// Store the remaining charge in units of eight cycles per PSCC sense code
// or 64 per CHAPS ICHAR code. A step on a 1250 mAh pack fits in 32 bits.
static unsigned charge_quantum(bool pscc) { return pscc ? 8u : 64u; }

static uint32_t charge_left(bool pscc, unsigned current, uint64_t deadline,
                            uint64_t now, uint32_t paused)
{
    if (!current || deadline <= now) return paused;
    const uint64_t cycles = deadline - now;
    const unsigned quantum = charge_quantum(pscc);
    return (uint32_t)((cycles * current + quantum - 1u) / quantum);
}

void mad2_service_charger(Mad2 *m)
{
    CcontState *cc = &m->ccont;
    const ModelProfile *model = m->model;
    const Dct3ChargerCircuit circuit = model ? model->battery.charger_circuit : DCT3_CHARGER_NONE;
    const Dct3BatteryPack *pack = model ? model_battery_pack(model->battery.pack) : NULL;
    const bool pscc = circuit == DCT3_CHARGER_PSCC_NSE8;
    const uint64_t now = m->rtc_mono;
    const unsigned previous = battery_sense(cc, pscc);
    const unsigned full = pscc ? PSCC_VBATT_CUTOFF : VBATT_FULL;
    uint64_t *rise = &m->battery_deadline;

    // Close the previous interval before applying a change to the current.
    if (!cc->battery_removed && *rise && previous && now >= *rise &&
        cc->adc[2] < full && circuit != DCT3_CHARGER_NONE) {
        const uint64_t period = battery_rise_period(circuit, previous, pack);
        const uint64_t due = 1u + (now - *rise) / period;
        const unsigned room = full - cc->adc[2];
        cc->adc[2] += (uint16_t)(due < room ? due : room);
        *rise = now + period - (now - *rise) % period;
    }

    const bool present = cc->adc[5] >= CCONT_CHARGER_PRESENT_ADC;
    if (present != cc->charger_present) {
        cc->charger_present = present;
        cc->int_lines |= 0x08u;
        cc_int_update(cc, &m->irq_pending);
        if (model && model->audio_connector == DCT3_AUDIO_CONNECTOR_RM7L_JANETTE &&
            mad2_accessory_is_handsfree(m->audio_accessory))
            mad2_raise_irq(m, 5);
    }

    if (charger_is_chaps(circuit)) {
        // These outputs use the MAD2's RAM-backed GPIO latches, which also
        // retain their levels in machine snapshots.
        const uint8_t *mem = m->mem;
        const unsigned mask = m->mem_mask;
        const bool genout = circuit == DCT3_CHARGER_CHAPS_GENOUT;
        const bool pcmio = circuit == DCT3_CHARGER_CHAPS_PCMIO;
        const bool genio2 = circuit == DCT3_CHARGER_CHAPS_GENIO2;
        const unsigned port = genout ? IO_PUP_GENOUT : 0x20u;
        unsigned genio = mem ? mem[(MMIO_BASE + port) & mask] : 0;
        if ((circuit == DCT3_CHARGER_CHAPS_GENIO || genio2) && mem)
            genio &= mem[(MMIO_BASE + 0x24u) & mask];
        const bool cut = (circuit == DCT3_CHARGER_CHAPS_NHM5 ||
                          circuit == DCT3_CHARGER_CHAPS_GENIO) && (genio & 0x01u);
        const bool high_limit = pcmio
            ? mem && (mem[(MMIO_BASE + IO_PUP_PCMIO) & mask] & PUP_PCMIO_MASK)
            : (genio & (genio2 ? 0x04u : 0x10u)) != 0;
        const bool sense_divider = circuit == DCT3_CHARGER_CHAPS_NHM5 &&
                                   mem && (mem[(MMIO_BASE + 0x33u) & mask] & 0x40u);
        cc->adc[7] = ccont_chaps_current(cc, cut, high_limit, sense_divider, genout, pcmio || genio2);
    } else if (!pscc) {
        cc->adc[7] = 0;
    }

    const unsigned current = pscc ? ccont_pscc_sense_drop(cc) : cc->adc[7];
    if (pscc)
        cc->adc[3] = (uint16_t)(cc->adc[2] + current);

    if (cc->battery_removed) {
        if (*rise && now >= *rise) {
            *rise = 0;
            cc->adc[2] = 0;
            if (pscc)
                cc->adc[3] = 0;
            m->power_off = 1;
        }
    } else if (cc->adc[2] >= full) {
        m->battery_rise_remaining = 0;
        *rise = 0;
    } else if (!current) {
        // Keep the remaining charge while CCUT or a PWM pause lets the handset sample VBATT.
        m->battery_rise_remaining = charge_left(pscc, previous, *rise, now, m->battery_rise_remaining);
        *rise = 0;
    } else if (m->battery_rise_remaining) {
        const uint64_t left = (uint64_t)charge_quantum(pscc) * m->battery_rise_remaining;
        *rise = now + (left + current - 1u) / current;
        m->battery_rise_remaining = 0;
    } else if (!*rise || !previous) {
        *rise = now + battery_rise_period(circuit, current, pack);
    } else if (previous != current) {
        *rise = now + ((*rise - now) * previous + current - 1u) / current;
    }
    peripheral_schedule(&m->peripherals, *rise);
}

void mad2_set_battery_adc(Mad2 *m, uint16_t adc)
{
    if (!m || m->ccont.battery_removed) return;
    m->ccont.adc[2] = adc & 0x03FFu;
    m->battery_deadline = 0;
    m->battery_rise_remaining = 0;
    mad2_service_charger(m);
}

void machine_set_charger_adc(Dct3Machine *mach, uint16_t adc)
{
    if (!mach) return;
    mach->mad2.ccont.adc[5] = adc & 0x03FFu;
    mad2_service_charger(&mach->mad2);
}

void machine_set_charger_connected(Dct3Machine *mach, bool connected)
{
    // Early GenOut boards use a two-wire ACP-7 with 7.6 V nominal unloaded. The other
    // modelled circuits use an ACP-8, at 5.95 V for the NSE-8 fixture.
    const ModelProfile *model = mach->mad2.model;
    const Dct3ChargerCircuit circuit = model ? model->battery.charger_circuit : DCT3_CHARGER_NONE;
    uint16_t voltage = 0;
    if (circuit == DCT3_CHARGER_CHAPS_GENOUT || circuit == DCT3_CHARGER_PSCC_NSE8)
        ccont_charger_select_acp9(&mach->mad2.ccont, false);
    if (circuit == DCT3_CHARGER_CHAPS_GENOUT)
        voltage = 0x1D7u;
    else if (charger_is_chaps(circuit))
        voltage = 0x174u;
    else if (circuit == DCT3_CHARGER_PSCC_NSE8)
        voltage = 0x171u;
    machine_set_charger_adc(mach, connected ? voltage : 0);
}

void machine_start_on_charger(Dct3Machine *mach)
{
    // CCONT records why it released PURX separately from the INT3
    // insertion edge. The stock power-up code samples bit 2 while the
    // interrupt cascade is still masked. Keep the RTC and ready bits.
    CcontState *cc = &mach->mad2.ccont;
    mach->mad2.keypad.boot_power_hold = 0;
    cc->int_lines &= (uint8_t)~CCONT_BOOT_PWRONX;
    if (!cc->charger_present)
        machine_set_charger_connected(mach, true);
    if (cc->charger_present)
        cc->int_lines |= 0x04u;
}

void machine_remove_battery(Dct3Machine *mach)
{
    CcontState *cc = &mach->mad2.ccont;
    if (cc->battery_removed)
        return;

    mad2_service_charger(&mach->mad2);
    cc->battery_removed = 1;
    // The short BSI contact opens first. On NSE-8/9 V109a drives
    // SIMCardDetX instead and the ADC still monitors VCHOUT.
    if (!mach->mad2.model || mach->mad2.model->battery.charger_circuit != DCT3_CHARGER_PSCC_NSE8)
        cc->adc[3] = 0x03ffu;
    mad2_raise_fiq(&mach->mad2, 7);
    // NSE-8/9 specifies about 4 ms of Vbb hold-up. Use that interval
    // as an estimate on boards where it depends on extraction speed.
    mach->mad2.battery_rise_remaining = 0;
    mach->mad2.battery_deadline = mach->mad2.rtc_mono + DCT3_ARM_HZ / 250u;
    mad2_service_charger(&mach->mad2);
}

bool machine_connect_acp9(Dct3Machine *mach)
{
    const ModelProfile *model = mach->mad2.model;
    CcontState *cc = &mach->mad2.ccont;
    if (!model || cc->charger_present ||
        dct3_audio_accessory_is_handsfree(machine_audio_accessory(mach)))
        return false;
    const Dct3ChargerCircuit circuit = model->battery.charger_circuit;
    if (circuit != DCT3_CHARGER_PSCC_NSE8 && circuit != DCT3_CHARGER_CHAPS_GENOUT)
        return false;

    ccont_charger_select_acp9(cc, true);
    machine_set_charger_adc(mach, 0x209u); // 8.4 V open, before CHARG_CTRL
    return true;
}

// The RTC divider runs on battery. Move its time origin without charging
// elapsed power-off time to the ARM, DSP or any other stopped device.
static RtcState rtc_at_epoch(RtcState rtc, uint64_t from, uint64_t to)
{
    const uint64_t elapsed = from - rtc.base_cyc;
    const uint64_t phase = elapsed % DCT3_ARM_HZ;
    rtc.base_sec = (rtc.base_sec + elapsed / DCT3_ARM_HZ) % (256u * 86400u);
    // Unsigned subtraction also preserves a partial second across cycle zero.
    rtc.base_cyc = to - phase;
    rtc.min_next = to + (60u - rtc.base_sec % 60u) * (uint64_t)DCT3_ARM_HZ - phase;
    rtc.alr_assert_cyc = 0;  // The old CPU timestamp has no meaning in the new epoch.
    return rtc;
}

static bool rtc_requests_power(const CcontState *cc)
{
    return !cc->battery_removed && (cc->int_lines & ~cc->int_mask & CCONT_INT_ALARM);
}

bool machine_advance_power_off(Dct3Machine *mach, uint64_t elapsed_cycles)
{
    CcontState *cc = &mach->mad2.ccont;
    RtcState *rtc = &mach->mad2.rtc;
    if (!mach->mad2.power_off || cc->battery_removed) return false;
    if (rtc_requests_power(cc)) return true;
    if (!elapsed_cycles) return false;

    // A late host poll stops at the first unmasked match, even when the
    // entire alarm minute elapsed between polls.
    const uint64_t now = mach->mad2.rtc_mono;
    const uint64_t alarm = ccont_rtc_alarm_cycle(rtc);
    if (!(cc->int_mask & CCONT_INT_ALARM) && alarm != UINT64_MAX &&
        alarm - now < elapsed_cycles)
        elapsed_cycles = alarm - now;
    const uint64_t end = now + elapsed_cycles;
    if (elapsed_cycles >= ccont_rtc_next_second(rtc, now) - now)
        cc->int_lines |= CCONT_INT_SECOND;
    mach->mad2.rtc_min_edges += ccont_rtc_advance(cc, rtc, end, &mach->mad2.irq_pending);
    *rtc = rtc_at_epoch(*rtc, end, now);
    mach->mad2.rtc_sec_next = ccont_rtc_next_second(rtc, now);
    mach->mad2.peripherals.next = 0;
    return rtc_requests_power(cc);
}

#ifdef DCT3_NME3
/* GM8B_07 A-34. V704 inverts the vehicle BACKL input. D700 drives
 * two equal 200k arms of R711. Model the settled voltage across C729
 * at EAD, with VBB = 2.8 V and CCONT VREF = 1.5 V. */
enum { EAD_SPAN = (1400 * 1023 + 750) / 1500 };

static bool vehicle_fitted(const Dct3Machine *mach)
{
    return mach->mad2.model && mach->mad2.model->asic.ignition_mask;
}

bool machine_set_dimmer(Dct3Machine *mach, unsigned duty)
{
    if (!vehicle_fitted(mach) || duty > 100)
        return false;
    mach->mad2.ccont.adc[0] = (uint16_t)(((100 - duty) * EAD_SPAN + 50) / 100);
    return true;
}

unsigned machine_dimmer(const Dct3Machine *mach)
{
    const unsigned ad = mach->mad2.ccont.adc[0];
    return ad >= EAD_SPAN ? 0 : 100 - (ad * 100 + EAD_SPAN / 2) / EAD_SPAN;
}

MachineVehicleOutputs machine_vehicle_outputs(const Dct3Machine *mach)
{
    const uint8_t *mem = mach->mad2.mem;
    if (!vehicle_fitted(mach) || !mem || mach->mad2.power_off)
        return (MachineVehicleOutputs){0};

    /* GM8B_07 A-30 and A-32. GENOUT5 drives the antenna motor relay
     * supply via V455/V454. GENOUT3 makes V451 pull radio mute low. */
    const uint8_t pins = mem[(MMIO_BASE + IO_PUP_GENOUT) & mach->mad2.mem_mask];
    return (MachineVehicleOutputs){
        .antenna = (pins & 0x20u) != 0,
        .stereo_mute = (pins & 0x08u) != 0,
    };
}

bool machine_set_ignition(Dct3Machine *mach, bool on)
{
    if (!vehicle_fitted(mach))
        return false;
    mach->mad2.ignition_off = !on;
    return true;
}
#endif

MachinePowerInputs machine_save_power_inputs(const Dct3Machine *mach)
{
    const CcontState *cc = &mach->mad2.ccont;
    const ModelProfile *model = mach->mad2.model;
    const bool pscc = model && model->battery.charger_circuit == DCT3_CHARGER_PSCC_NSE8;
    const bool hfu2 = machine_audio_connector(mach) == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM &&
                      machine_audio_accessory(mach) == DCT3_ACCESSORY_HANDSFREE;
    return (MachinePowerInputs){
        .rtc = rtc_at_epoch(mach->mad2.rtc, mach->mad2.rtc_mono, 0),
        .rtc_lines = cc->int_lines & 0xF0u, .rtc_mask = cc->int_mask & 0xF0u,
        .rtc_calibration = cc->regs[0x0D],
        .wake_minute = cc->regs[0x0B], .wake_hour = cc->regs[0x0C],
        .rtc_wake = mach->mad2.power_off && rtc_requests_power(cc),
        .vbatt = cc->adc[2], .bsi = cc->adc[3], .btemp = cc->adc[4],
        .charger_adc = cc->adc[5], .acp9 = ccont_charger_acp9_selected(cc),
        .accessory_adc = cc->adc[0], .audio_accessory = mach->mad2.audio_accessory,
        .battery_rise_remaining = cc->battery_removed ? 0 :
            charge_left(pscc, battery_sense(cc, pscc), mach->mad2.battery_deadline,
                        mach->mad2.rtc_mono, mach->mad2.battery_rise_remaining),
#ifdef DCT3_NME3
        .ignition_off = mach->mad2.ignition_off,
#endif
        .battery_removed = cc->battery_removed,
        .supply_hold = cc->battery_removed && mach->mad2.battery_deadline > mach->mad2.rtc_mono
            ? mach->mad2.battery_deadline - mach->mad2.rtc_mono : 0,
        .hfu2 = hfu2, .hfu2_inputs = hfu2 ? mbus_hfu2_inputs(&mach->mad2.mbus) : 0,
    };
}

void machine_restore_power_inputs(Dct3Machine *mach, MachinePowerInputs inputs)
{
    mach->mad2.peripherals.next = 0;
    CcontState *cc = &mach->mad2.ccont;
    if (!inputs.battery_removed) {
        mach->mad2.rtc = rtc_at_epoch(inputs.rtc, 0, mach->mad2.rtc_mono);
        mach->mad2.rtc_sec_next = ccont_rtc_next_second(&mach->mad2.rtc, mach->mad2.rtc_mono);
        cc->regs[0x0B] = inputs.wake_minute;
        cc->regs[0x0C] = inputs.wake_hour;
        // Firmware checks the calibration byte and the RTC mask
        // nibble against the saved clock record before accepting a wake.
        cc->regs[0x0D] = inputs.rtc_calibration;
        cc->int_mask = (cc->int_mask & 0x0Fu) | inputs.rtc_mask;
        cc->int_lines |= inputs.rtc_lines;
        cc_int_update(cc, &mach->mad2.irq_pending);
        if (inputs.rtc_wake) {
            // PURX came from the comparator. No PWRONX or keypad transition.
            mach->mad2.keypad.boot_power_hold = 0;
            cc->int_lines &= (uint8_t)~CCONT_BOOT_PWRONX;
        }
    }
#ifdef DCT3_NME3
    mach->mad2.ignition_off = inputs.ignition_off;
#endif
    mach->mad2.audio_accessory = inputs.audio_accessory;
    mach->mad2.battery_rise_remaining = inputs.battery_rise_remaining;
    cc->adc[0] = inputs.accessory_adc;
    cc->adc[2] = inputs.vbatt;
    cc->adc[3] = inputs.bsi;
    cc->adc[4] = inputs.btemp;
    if (inputs.hfu2) {
        mbus_hfu2_connect(&mach->mad2.mbus, true, mach->mad2.rtc_mono);
        mbus_hfu2_set_inputs(&mach->mad2.mbus, inputs.hfu2_inputs, mach->mad2.rtc_mono);
    }
    if (inputs.battery_removed) {
        cc->battery_removed = 1;
        if (inputs.supply_hold)
            mach->mad2.battery_deadline = mach->mad2.rtc_mono + inputs.supply_hold;
        else
            mach->mad2.power_off = 1;
    }
    ccont_charger_select_acp9(cc, inputs.acp9);
    machine_set_charger_adc(mach, inputs.charger_adc);
}

void machine_charger_control_changed(Dct3Machine *mach)
{
    if (mach->mad2.ccont.adc[5] >= CCONT_CHARGER_PRESENT_ADC &&
        mach->mad2.model && (charger_is_chaps(mach->mad2.model->battery.charger_circuit) ||
                             ccont_charger_acp9_selected(&mach->mad2.ccont)))
        mad2_service_charger(&mach->mad2);
}

void machine_pscc_control_changed(Dct3Machine *mach, bool cut_pin, bool high)
{
    if (ccont_pscc_control(&mach->mad2.ccont, cut_pin, high) && mach->mad2.ccont.adc[5])
        mad2_service_charger(&mach->mad2);
}

void machine_write_charger_control(Dct3Machine *mach, unsigned port, uint32_t value)
{
    const Dct3ChargerCircuit circuit = mach->mad2.model->battery.charger_circuit;
    if (circuit == DCT3_CHARGER_PSCC_NSE8) {
        const bool cut_pin = port == 0x32u; // NSE-8 SynthPwr / CHARG_OFF
        const unsigned mask = cut_pin ? 0x80u : PUP_PCMIO_MASK;
        machine_pscc_control_changed(mach, cut_pin, (value & mask) != 0);
    } else if (port == IO_PUP_PCMIO && circuit == DCT3_CHARGER_CHAPS_PCMIO &&
               mach->mad2.ccont.charger_present) {
        machine_charger_control_changed(mach);
    }
}
