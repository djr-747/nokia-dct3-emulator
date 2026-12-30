// CCONT (power/RTC/ADC controller on the GENSIO bus) + watchdog (Phase 10):
// opaque chip state; machine edges arrive as explicit ports.

#include "hw/ccont/ccont.h"
#include "hw/mad2/irq.h"
#include "hw/mad2/mmio.h"   // DCT3_ARM_HZ (canonical home; was a guarded fallback here)

#include <math.h>
#include <stdbool.h>
#include <string.h>

enum {
    CHAPS_STARTUP = 1, CHARGER_OVERVOLTAGE = 2, PSCC_CLOSED = 4, PSCC_CUT = 8,
    PSCC_PRESENT = 16, CHAPS_ACP7 = 32, CHARGER_ACP9 = 64, CHAPS_ACP8_LOAD = 128
};
enum {
    ACP8_MA = 620, ACP9_MA = 800,
    ACP7_RECTIFIER_PERIOD = DCT3_ARM_HZ / 100u,
    ACP7_PASS_MV = 500,
    US8_CHAPS_PATH_MILLIOHM = 440 // R131 is 220 mOhm; estimate the switch and contacts
};
static const double acp7_pi = 3.14159265358979323846;

void ccont_init(CcontState *st, uint16_t vbatt, uint16_t bsi, uint16_t temp,
                uint16_t charger, uint8_t poweron_int) {
    st->have_addr = 0;
    st->addr = 0;
    st->battery_removed = 0;
    memset(st->regs, 0, sizeof st->regs);
    memset(st->reserved_ccw, 0, sizeof st->reserved_ccw);
    for (int c = 0; c < 8; ++c) st->adc[c] = 0;
    st->regs[5] = CCONT_WDT_POWER_UP;
    st->adc[2] = vbatt;      // battery voltage: good (~3.7 V)
    st->adc[3] = bsi;        // battery type (BSI): genuine pack -> normal path
    st->adc[4] = temp;       // battery temperature: nominal (in the charge window)
    st->adc[5] = charger;    // charger voltage: none connected
    st->adc_result = 0;
    st->adc_channel = 0;
    st->int_mask = 0xFF;     // cascade powers up all-masked; fw writes 0xF0 (CHARGER/INT3)
    st->int_lines = poweron_int;   // Board supplies status and the startup cause separately.
    st->charger_present = 0;
    st->charger_flags = CHAPS_STARTUP;
    st->reads = 0;
    st->writes = 0;
}

// --- CCONT (power/RTC controller on the GENSIO bus) --------------------------

// Re-evaluate the CCONT interrupt cascade onto MAD IRQ2 (level-driven). IRQ2 is
// asserted whenever any cascade line (bits 3-7: CHARGER + the RTC ints) is pending
// AND unmasked. The firmware acks by clearing the CCONT source (reg 0x0E write-1)
// and the ASIC latch (I/O 0x09 bit2); we re-run this on both so a still-pending
// source re-asserts, and a fully-serviced one drops the line. (bit0 RTC-battery is
// a status flag, not a cascade source, so it never raises IRQ2.)
#define CC_CASCADE_MASK 0xF8u   // INT3 (charger) + INT4-7 (RTC)
void cc_int_update(CcontState *st, uint8_t *irq_pending) {
    if (st->int_lines & ~st->int_mask & CC_CASCADE_MASK) hw_raise_irq(irq_pending, 2);
    else                                                hw_ack_irq(irq_pending, 2);
}

static unsigned acp7_closed_current_ma(unsigned input_mv, unsigned battery_mv)
{
    // ACP-7: full-wave rectified mains, 11.1 ohm source impedance. Integrate
    // the portion of a sine half-wave that exceeds the pack and pass drop.
    const double peak_mv = input_mv * acp7_pi / 2.0;
    const double threshold_mv = battery_mv + ACP7_PASS_MV;
    if (peak_mv <= threshold_mv)
        return 0;
    const double angle = acos(threshold_mv / peak_mv);
    const double avg_mv = 2.0 * (peak_mv * sin(angle) - threshold_mv * angle) / acp7_pi;
    return (unsigned)(avg_mv / 11.1 + 0.5);
}

static unsigned acp9_output_adc(const CcontState *st)
{
    if (st->regs[0] & 0x80u)
        return st->adc[5];

    // NSE-8/9 Table 10: ACP-9 unloaded at 8.4 V with 0% high, and 7.1 V
    // at 25% high. Approximate the 32 Hz regulator with a linear setpoint.
    const unsigned drop = (81u * st->regs[1] + 32u) / 64u;
    return st->adc[5] > drop ? st->adc[5] - drop : 0;
}

static unsigned acp9_chaps_closed_ma(unsigned source_uv, unsigned battery_uv)
{
    const unsigned compliance_ma = source_uv > battery_uv
        ? (source_uv - battery_uv) / US8_CHAPS_PATH_MILLIOHM : 0u;
    return compliance_ma < ACP9_MA ? compliance_ma : ACP9_MA;
}

uint16_t ccont_chaps_current(CcontState *st, int cut, int high_limit, int sense_divider,
                            int direct_us8, int measure_acp8_load)
{
    enum { STARTUP_MA = 165 };
    const bool acp9 = ccont_charger_acp9_selected(st);
    const bool acp7 = direct_us8 && !acp9;
    // Nominal CCONT conversion factors from MADos, in microvolts per code.
    const unsigned input_mv = st->adc[5] * 16131u / 1000u;
    const unsigned battery_uv = (st->adc[2] + 22u) * 6250u;
    const unsigned battery_mv = battery_uv / 1000u;
    if (input_mv < 3000u) {
        st->charger_flags = CHAPS_STARTUP | (acp7 ? CHAPS_ACP7 : 0) |
                            (acp9 ? CHARGER_ACP9 : 0) | (measure_acp8_load ? CHAPS_ACP8_LOAD : 0);
        return 0;
    }

    // NHM-5 system module, startup and VLIM tables. Asserting CHAR_CTRL
    // lowers the voltage seen at the CHAPS sense pin by about 175 mV.
    const unsigned cutoff_mv = (high_limit ? 5000u : 4600u) + (sense_divider ? 175u : 0u);
    const unsigned pwm = st->regs[1];
    // A running 32 Hz carrier holds the CHAPS switch continuously closed.
    const bool fast = (direct_us8 || measure_acp8_load) && !(st->regs[0] & 0x80u) && pwm && pwm < 255u;
    const unsigned duty = st->regs[0] & 0x80u ? pwm : (fast ? 255u : 0u);
    if (acp7)
        st->charger_flags |= CHAPS_ACP7;
    else
        st->charger_flags &= (uint8_t)~CHAPS_ACP7;
    if (measure_acp8_load)
        st->charger_flags |= CHAPS_ACP8_LOAD;
    // With no battery to clamp the output, a connected adapter can
    // trip VLIM. The switch stays open until the input drops below POR.
    if (battery_mv > cutoff_mv || (st->battery_removed && input_mv > cutoff_mv))
        st->charger_flags |= CHARGER_OVERVOLTAGE;
    else if (!st->battery_removed && direct_us8 && battery_mv < cutoff_mv && !duty)
        st->charger_flags &= (uint8_t)~CHARGER_OVERVOLTAGE;
    if (battery_mv >= 3550u)
        st->charger_flags &= (uint8_t)~CHAPS_STARTUP;
    else if (battery_mv < 3450u)
        st->charger_flags |= CHAPS_STARTUP;
    if (st->battery_removed || cut || (st->charger_flags & CHARGER_OVERVOLTAGE) ||
        (!direct_us8 && input_mv <= battery_mv))
        return 0;

    unsigned current_ma = st->charger_flags & CHAPS_STARTUP ? STARTUP_MA : 0u;
    if (battery_mv >= 3000u && duty) {
        unsigned adapter_ma = ACP8_MA;
        if (acp7)
            adapter_ma = acp7_closed_current_ma(input_mv, battery_mv);
        else if (acp9)
            adapter_ma = acp9_chaps_closed_ma(acp9_output_adc(st) * 16131u, battery_uv);
        current_ma = (adapter_ma * duty + 127u) / 255u;
    }
    // ICHAR is read via CCONT channel 7, nominally 1.893 mA per code.
    return (uint16_t)((current_ma * 1000u + 946u) / 1893u);
}

void ccont_pscc_init(CcontState *st)
{
    st->charger_flags = PSCC_PRESENT;
    st->adc[3] = st->adc[2];
}

void ccont_charger_select_acp9(CcontState *st, bool selected)
{
    if (selected)
        st->charger_flags |= CHARGER_ACP9;
    else
        st->charger_flags &= (uint8_t)~CHARGER_ACP9;
}

bool ccont_charger_acp9_selected(const CcontState *st)
{
    return (st->charger_flags & CHARGER_ACP9) != 0;
}

int ccont_pscc_control(CcontState *st, int cut_pin, int high)
{
    const uint8_t pin = cut_pin ? PSCC_CUT : PSCC_CLOSED;
    const uint8_t level = (cut_pin ? high != 0 : high == 0) ? pin : 0;
    if ((st->charger_flags & pin) == level)
        return 0;
    st->charger_flags = (uint8_t)((st->charger_flags & ~pin) | level);
    return 1;
}

static unsigned pscc_input_adc(const CcontState *st)
{
    return ccont_charger_acp9_selected(st) ? acp9_output_adc(st) : st->adc[5];
}

uint16_t ccont_pscc_sense_drop(CcontState *st)
{
    // NSE-8/9 system module, tables 10 and 22. The adapter supplies up to
    // its rated current while the PSCC switch is closed.
    const unsigned input_uv = pscc_input_adc(st) * 16131u;
    const unsigned battery_uv = st->adc[2] * 4700u;
    if (!st->adc[5]) {
        st->charger_flags &= (uint8_t)~CHARGER_OVERVOLTAGE;
        return 0;
    }
    if (st->battery_removed || st->adc[2] >= PSCC_VBATT_CUTOFF)
        st->charger_flags |= CHARGER_OVERVOLTAGE;
    if (input_uv <= battery_uv || input_uv > 18000000u ||
        (st->charger_flags & (PSCC_CUT | CHARGER_OVERVOLTAGE)))
        return 0;

    const unsigned adapter_ma = ccont_charger_acp9_selected(st) ? ACP9_MA : ACP8_MA;
    unsigned current_ma = (st->charger_flags & PSCC_CLOSED) && battery_uv >= 2000000u
        ? adapter_ma : (battery_uv < 2430000u ? 180u : 0u);
    const unsigned compliance_ma = (input_uv - battery_uv) / 220u;
    if (current_ma > compliance_ma)
        current_ma = compliance_ma;
    // R137 is 0.22 ohms, so each mA adds 220 uV to Vchout.
    return (uint16_t)((current_ma * 220u + 2350u) / 4700u);
}

static uint16_t acp7_unloaded_vchar(unsigned mean, uint64_t mono)
{
    if (!mean)
        return 0;

    // The unsmoothed adapter feeds C103 (1 uF). With the pass switch open
    // the VCHAR divider (47 kOhm + 4.7 kOhm) discharges it between crests.
    // The transformer charges it much faster, so treat diode conduction
    // as instantaneous and neglect the CHAPS quiescent load.
    const double phase = (double)(mono % ACP7_RECTIFIER_PERIOD) / ACP7_RECTIFIER_PERIOD;
    const double since_crest = phase < 0.5 ? phase + 0.5 : phase - 0.5;
    const double source = sin(acp7_pi * phase);
    const double held = exp(-since_crest * (10.0 / 51.7));
    const double crest = mean * acp7_pi / 2.0;
    const unsigned sample = (unsigned)(crest * (source > held ? source : held) + 0.5);
    return sample < 1023u ? (uint16_t)sample : 1023u;
}

static bool chaps_sample_vchar(const CcontState *st)
{
    return !(st->charger_flags & PSCC_PRESENT) &&
           (st->charger_flags & (CHAPS_ACP7 | CHARGER_ACP9 | CHAPS_ACP8_LOAD));
}

static uint16_t ccont_chaps_vchar(const CcontState *st, uint64_t mono)
{
    const bool slow = (st->regs[0] & 0x80u) != 0;
    const unsigned pwm = st->regs[1];
    const bool loaded = st->adc[7] &&
        !(slow && pwm && mono % DCT3_ARM_HZ >= DCT3_ARM_HZ * pwm / 255u);
    const unsigned battery_uv = (st->adc[2] + 22u) * 6250u;
    if (ccont_charger_acp9_selected(st)) {
        const unsigned open = acp9_output_adc(st);
        if (!loaded)
            return (uint16_t)open;
        unsigned current_ma = (st->adc[7] * 1893u + 500u) / 1000u;
        if (slow && pwm)
            current_ma = (current_ma * 255u + pwm / 2u) / pwm;
        const unsigned sample = (battery_uv + current_ma * US8_CHAPS_PATH_MILLIOHM + 8065u) / 16131u;
        return (uint16_t)(sample < open ? sample : open);
    }
    if (!loaded)
        return st->charger_flags & CHAPS_ACP7
            ? acp7_unloaded_vchar(st->adc[5], mono) : st->adc[5];

    // Approximate the loaded envelope by the pack voltage plus the drop
    // in the pass switch and sense shunt.
    const unsigned clamped = (battery_uv + ACP7_PASS_MV * 1000u + 8065u) / 16131u;
    return clamped < st->adc[5] ? (uint16_t)clamped : st->adc[5];
}

static uint16_t ccont_adc_sample(const CcontState *st, uint8_t channel, uint64_t mono)
{
    // With the PSCC switch closed, the adapter current-limits into the pack.
    // VCHAR then follows Vchout. Approximate the switch itself as lossless.
    if (channel == 5 && (st->charger_flags & PSCC_PRESENT)) {
        const unsigned input = pscc_input_adc(st);
        if ((st->charger_flags & PSCC_CLOSED) && st->adc[3] > st->adc[2]) {
            const unsigned loaded = (st->adc[3] * 4700u + 8065u) / 16131u;
            if (loaded < input)
                return (uint16_t)loaded;
        }
        return (uint16_t)input;
    }
    if (channel == 5 && chaps_sample_vchar(st))
        return ccont_chaps_vchar(st, mono);
    return st->adc[channel];
}

uint32_t ccont_rtc_seconds(const RtcState *rtc, uint64_t mono)
{
    return rtc->base_sec + (uint32_t)((mono - rtc->base_cyc) / DCT3_ARM_HZ);
}

uint64_t ccont_rtc_next_second(const RtcState *rtc, uint64_t mono)
{
    return mono + DCT3_ARM_HZ - (mono - rtc->base_cyc) % DCT3_ARM_HZ;
}

// Compare on the seconds counter's 59 -> 0 carry. Programming the current
// minute waits until tomorrow. A large time step can cross the whole match.
uint64_t ccont_rtc_alarm_cycle(const RtcState *rtc)
{
    if (!rtc->alr_armed || rtc->alr_fired || rtc->alr_hr >= 24 || rtc->alr_min >= 60)
        return UINT64_MAX;
    const uint32_t next = ccont_rtc_seconds(rtc, rtc->min_next) / 60u % 1440u;
    const uint32_t target = rtc->alr_hr * 60u + rtc->alr_min;
    return rtc->min_next + (target + 1440u - next) % 1440u * (60ull * DCT3_ARM_HZ);
}

uint64_t ccont_rtc_advance(CcontState *st, RtcState *rtc, uint64_t mono,
                           uint8_t *irq_pending)
{
    if (mono < rtc->min_next) return 0;
    const uint64_t match = ccont_rtc_alarm_cycle(rtc);
    const uint64_t period = 60ull * DCT3_ARM_HZ;
    const uint64_t due = 1u + (mono - rtc->min_next) / period;
    rtc->min_next += due * period;
    st->int_lines |= CCONT_INT_MINUTE;
    if (match != UINT64_MAX && mono >= match) {
        rtc->alr_fired = 1;
        rtc->alr_edges++;
        rtc->alr_assert_cyc = match;
        st->int_lines |= CCONT_INT_ALARM;
    }
    cc_int_update(st, irq_pending);
    return due;
}

uint8_t ccont_read(CcontState *st, const RtcState *rtc, uint64_t mono) {
    uint8_t reg = st->addr & 0x0F;
    uint8_t v;
    // Both registers belong to one conversion, even if the voltage
    // changes between reads. The upper six bits of reg 3 identify CCONT.
    if (reg == 0x02)      v = (uint8_t)st->adc_result;
    else if (reg == 0x03) v = (uint8_t)(0xb0u | (st->adc_result >> 8));
    else if (reg >= 0x07 && reg <= 0x0A) {   // RTC: base time + elapsed seconds (13 MHz clock)
        uint32_t now = ccont_rtc_seconds(rtc, mono);
        switch (reg) {
            // Bit 7 is RTC-ready. SET_TIMESTAMP's hardware setter (v5.79
            // 0x2E9B10) explicitly requires it before programming hour/minute;
            // ordinary seconds readers mask the value with 0x3F.
            case 0x07: v = (uint8_t)((now % 60) | 0x80u); break; // ready | second
            case 0x08: v = (uint8_t)((now / 60) % 60);   break;  // minute
            case 0x09: v = (uint8_t)((now / 3600) % 24); break;  // hour
            default:   v = (uint8_t)((now / 86400) % 256); break; // 0x0A day counter
        }
    }
    else if (reg == 0x0E) v = st->int_lines;   // pending interrupt lines (cascade source)
    else if (reg == 0x0F) v = st->int_mask;    // interrupt mask
    else                  v = st->regs[reg];
    st->reads++;
    st->have_addr = 0;   // read completes the transaction
    return v;
}

// The serial address selects different functions on read and write.
// Firmware reads seconds, minutes and hours at 07..09. The ADC driver
// writes 07 for TX-triggered conversions. None of these writes sets time.
// Day and hour/minute loads preserve the running seconds divider, so the
// next minute interrupt remains on the same cycle.
static void rtc_load(CcontState *st, RtcState *rtc, uint64_t mono, uint32_t pc)
{
    const uint32_t now = ccont_rtc_seconds(rtc, mono);
    if (st->addr == 0x0A) {
        rtc->base_sec = st->regs[0x0A] * 86400u + now % 86400u;
    } else {
        // Bit 7 commits the staged minute and hour, then self-clears.
        const uint32_t minute = st->regs[0x0B] & 0x3Fu;
        const uint32_t hour = st->regs[0x0C] & 0x1Fu;
        st->regs[0x0C] = (uint8_t)hour;
        rtc->base_sec = now / 86400u * 86400u + hour * 3600u + minute * 60u + now % 60u;
    }
    rtc->base_cyc = mono - (mono - rtc->base_cyc) % DCT3_ARM_HZ;
    rtc->writes++;
    rtc->wr_pc = pc;
}

void ccont_byte(CcontState *st, RtcState *rtc, WdtState *wdt, uint64_t mono,
                const CcontPorts *ports, uint8_t b) {
    if (!st->have_addr) {
        st->addr = (b >> 3) & 0x0F;  // register# is in the upper bits of the addr byte
        st->have_addr = 1;
    } else {
        uint8_t reg = st->addr & 0x0F;
        if (reg == 0x00 && (b & 0x08)) {
            st->adc_channel = (b >> 4) & 0x07;
            const uint8_t route = ports->adc_route[st->adc_channel];
            const uint8_t input = route ? route & 7u : st->adc_channel;
            st->adc_result = ccont_adc_sample(st, input, mono) & 0x3ffu;
        }
        // Write one to release each cause. Status bit 0 stays visible
        // when firmware checks the clock after acknowledging the source.
        if (reg == 0x0E) {
            st->int_lines &= (uint8_t)~(b & 0xFEu);
            if (b & CCONT_INT_ALARM) rtc->alr_assert_cyc = 0;
            cc_int_update(st, ports->irq_pending);
        }
        else if (reg == 0x0F) { st->int_mask = b; cc_int_update(st, ports->irq_pending); }         // interrupt mask
        else st->regs[reg] = b;   // second byte = value
        if (reg == 0x05 && wdt_write_ccont(wdt, mono, b))
            *ports->power_off = 1;
        if (reg == 0x0A || (reg == 0x0C && (b & 0x80u))) {
            rtc_load(st, rtc, mono, ports->io_pc);
        } else if (reg == 0x0C) {
            // The ordinary hour write commits the wake pair. The 3310
            // parks it at 30:00 when cancelling or servicing an alarm.
            rtc->alr_min = st->regs[0x0B] & 0x3F;
            rtc->alr_hr = b & 0x1F;
            rtc->alr_armed = rtc->alr_hr < 24 && rtc->alr_min < 60;
            rtc->alr_fired = 0;
        }
        st->have_addr = 0;
        st->writes++;
    }
}
