// CCONT (power/RTC/ADC controller on the GENSIO bus) + watchdog (Phase 10):
// opaque chip state; machine edges arrive as explicit ports.

#include "hw/ccont/ccont.h"
#include "hw/mad2/irq.h"
#include "hw/mad2/mmio.h"   // DCT3_ARM_HZ (canonical home; was a guarded fallback here)

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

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
    for (int r = 0; r < 16; ++r) { st->regs[r] = 0; st->ccw_count[r] = 0; st->ccw_last[r] = 0; }
    for (int c = 0; c < 8; ++c) st->adc[c] = 0;
    st->adc[2] = vbatt;      // battery voltage: good (~3.7 V)
    st->adc[3] = bsi;        // battery type (BSI): genuine pack -> normal path
    st->adc[4] = temp;       // battery temperature: nominal (in the charge window)
    st->adc[5] = charger;    // charger voltage: none connected
    st->chaps_vchar_adc = 0;
    st->adc_channel = 0;
    st->int_mask = 0xFF;     // cascade powers up all-masked; fw writes 0xF0 (CHARGER/INT3)
    st->int_lines = poweron_int;   // cold power-on cause (PWR held); 0 for keypad models
    st->charger_present = 0;
    st->charger_flags = CHAPS_STARTUP;
    st->reads = 0;
    st->writes = 0;
}

void wdt_init(WdtState *st, int service_mode, int reset_armed) {
    st->service_mode = (uint8_t)(service_mode ? 1 : 0);
    st->reset_armed = (uint8_t)(reset_armed ? 1 : 0);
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

static uint16_t ccont_adc_sample(const CcontState *st, uint8_t channel)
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
        return st->chaps_vchar_adc;
    return st->adc[channel];
}

// --- Watchdog (CCONT WDT) ----------------------------------------------------
// The firmware kicks the watchdog regularly (ccont_reset_wdt writes a non-zero value
// to BOTH IO_CTSI_WDT(0x20003) and CCONT reg 0x05). A value of 0x00 = power-off, not
// a kick. We model the register state + a kick timestamp; the real time-out reset is
// gated OFF by default (see mad2_init / WDTRESET). `cc` distinguishes the CCONT-reg
// path (reg 0x05) from the CTSI shadow (I/O 0x03) for accurate register readback.
void wdt_kick(WdtState *wdt, uint64_t mono, uint8_t value, int cc) {
    if (cc) wdt->cc = value; else wdt->reg = value;
    // CCONT reg-0x05 / CTSI watchdog value table (MAME-confirmed; RE shows v5.79 writes 0x20
    // then 0x31): 0x20 = arm/enable, 0x31 = load/kick, 0x3F = DISABLE (dog off), 0x00 = power-off.
    // 0x3F is how the firmware legitimately stops the dog (e.g. before a path that can't kick /
    // deep sleep) — it must PAUSE the starvation timer, not read as a feed, or we'd false-trip.
    if (value == 0x3F) {                        // disable: pause the starvation window
        wdt->disabled = 1;
        wdt->deadline_cyc = 0;
    } else if (value != 0x00) {                 // arm (0x20=32s) / kick (0x31=49s) / any other feed
        wdt->disabled = 0;
        wdt->kicks++;
        wdt->last_kick_cyc = mono;     // reset the starvation window
        // Value-driven window: WDReg is denominated in seconds (RE: 0x20=32s arm, 0x31=49s kick),
        // so the timeout is the written byte x the ARM clock — honor whatever value is loaded
        // instead of a hardcoded constant (matches the real reload-from-register behaviour).
        wdt->window_cyc = (uint64_t)value * DCT3_ARM_HZ;
        wdt->deadline_cyc = mono + wdt->window_cyc;
    } else {
        wdt->deadline_cyc = 0;
    }
    // value == 0x00 falls through: power-off, latched by the power_off path elsewhere.
}

uint8_t ccont_read(CcontState *st, const RtcState *rtc, uint64_t mono,
                   const uint8_t adc_route[8], uint32_t io_pc, int *verbose) {
    uint8_t reg = st->addr & 0x0F;
    uint8_t v;
    // CCONT A/D MUX routing: the firmware-selected channel may map to a different
    // st->adc[] quantity index on boards such as the 3210, which wires VBATT to ch1.
    // adc_route[ch]==0 = identity (standard wiring); see ModelProfile.adc_route.
    uint8_t _ch = st->adc_channel & 7;
    if (adc_route[_ch]) _ch = adc_route[_ch] & 7;
    if (reg == 0x02)      v = (uint8_t)(ccont_adc_sample(st, _ch) & 0xFF); // A/D value bits 7:0
    // Reg 3 packs two things: bits[1:0] = A/D value bits 9:8 (the ADC routine at
    // 0x2EF462 masks to these), bits[7:2] = CCONT chip-ID/revision. The boot
    // self-test (test #7, 0x2D2318 via reader 0x2E99A4) reads reg 3 and requires
    // (v & 0xFC) == 0xB0 — else it writes fail code 0xFD to the self-test table and
    // the MMI shows CONTACT SERVICE. Return the ID in the high bits so both readers
    // are satisfied.
    else if (reg == 0x03) v = (uint8_t)(0xB0u | ((ccont_adc_sample(st, _ch) >> 8) & 0x03)); // chip-ID | A/D[9:8]
    else if (reg >= 0x07 && reg <= 0x0A) {   // RTC: base time + elapsed seconds (13 MHz clock)
        uint32_t now = rtc->base_sec + (uint32_t)((mono - rtc->base_cyc) / 13000000u);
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
    // log who reads the CCONT pending-int register (reg 0x0E) — that's
    // the IRQ2 CCONT-cascade ISR sampling which INT fired.
    {
        static int cclog = -1;
        if (cclog < 0) cclog = getenv("CCLOG") ? 1 : 0;
        if (cclog && reg == 0x0E)
            printf("[cclog] RD  reg0E -> %02X  pc=%06X mono=%llu\n",
                   v, io_pc & 0xFFFFFFu, (unsigned long long)mono);
    }
    st->reads++;
    st->have_addr = 0;   // read completes the transaction
    if (*verbose > 0) { (*verbose)--; printf("    [ccont] rd  reg %02X -> %02X\n", reg, v); }
    return v;
}

void ccont_byte(CcontState *st, RtcState *rtc, WdtState *wdt, uint64_t mono,
                const CcontPorts *ports, uint8_t b) {
    if (!st->have_addr) {
        st->addr = (b >> 3) & 0x0F;  // register# is in the upper bits of the addr byte
        st->have_addr = 1;
    } else {
        uint8_t reg = st->addr & 0x0F;
        st->ccw_count[reg]++; st->ccw_last[reg] = b;   // per-reg write tracker
        if (reg == 0x00 && (b & 0x08)) {
            st->adc_channel = (b >> 4) & 0x07;
            if (st->adc_channel == 5 && chaps_sample_vchar(st))
                st->chaps_vchar_adc = ccont_chaps_vchar(st, mono);
        }
        // Reg 0x0E ack: write-1-to-release, EXCEPT bit0 — that is the persistent
        // CCONT-ready device status (not a latched cause), so an ack-all write must
        // not drop it; the 3210 startup readiness check re-reads it after the boot
        // code has already acked the power-on cause bits.
        if (reg == 0x0E) { st->int_lines &= (uint8_t)~(b & 0xFEu); if (b & 0x80) rtc->alr_assert_cyc = 0; cc_int_update(st, ports->irq_pending);
            // log the ISR's INT ack (which line it cleared).
            static int cclogw = -1;
            if (cclogw < 0) cclogw = getenv("CCLOG") ? 1 : 0;
            if (cclogw) printf("[cclog] ACK reg0E &= ~%02X  pc=%06X mono=%llu\n",
                               b, ports->io_pc & 0xFFFFFFu, (unsigned long long)mono);
        }
        else if (reg == 0x0F) { st->int_mask = b; cc_int_update(st, ports->irq_pending); }         // interrupt mask
        else st->regs[reg] = b;   // second byte = value
        if (reg >= 0x07 && reg <= 0x0A) {    // RTC counter write (sec/min/hr/day)
            // The CCONT RTC is four INDEPENDENT free-running counters (sec 0x07, min 0x08,
            // hr 0x09, day 0x0A) that cascade. Writing ONE counter sets only that counter;
            // the others keep running. Minute/hour/day preserve the sub-second phase, while
            // a seconds load restarts its divider. The firmware
            // relies on this: it keeps wall-time in a software base and uses the CCONT RTC as
            // an elapsed counter, periodically resetting just the DAY counter (reg 0x0A=0)
            // after folding whole days into the base — WITHOUT ever writing min/hr. A naive
            // "rebase rtc_base_sec from all four ccont[] shadows + rtc_base_cyc=now" zeroes the
            // never-written min/hr (stale 0 shadows) AND discards the sub-second phase, so a
            // periodic day-reset (~2/s) pins the whole clock at 0 → the on-screen clock freezes.
            // Fix: read-modify-write — capture the current running time and replace only the
            // written counter, preserving phase except where the seconds load resets it.
            uint64_t el_cyc  = mono - rtc->base_cyc;
            uint32_t el_sec  = (uint32_t)(el_cyc / 13000000u);
            uint64_t sub_cyc = el_cyc - (uint64_t)el_sec * 13000000u;   // sub-second remainder
            uint32_t cur = rtc->base_sec + el_sec;
            uint32_t s = cur % 60u, mi = (cur / 60u) % 60u, h = (cur / 3600u) % 24u, d = cur / 86400u;
            if      (reg == 0x07) s  = b;
            else if (reg == 0x08) mi = b;
            else if (reg == 0x09) h  = b;
            else /* 0x0A */       d  = b;
            rtc->base_sec = d * 86400u + h * 3600u + mi * 60u + s;
            // Loading the seconds counter also clears/restarts its divider. This matters
            // to SET_TIMESTAMP: task 1 polls once per second until HW elapsed-seconds % 60
            // is zero, then leaves cached-time mode. Keeping the pre-load divider phase can
            // put that poll permanently just outside the zero-second window.
            rtc->base_cyc = reg == 0x07 ? mono : mono - sub_cyc;
            // RTC-MIN is a counter-cascade event: it occurs when the seconds counter
            // rolls 59 -> 0, not at an arbitrary minute boundary measured from power-on.
            // Setting the seconds counter therefore re-phases the next INT5 deadline.
            // (Minute/hour/day writes do not affect the seconds-counter phase.)
            if (reg == 0x07) {
                uint64_t to_rollover = (uint64_t)(60u - (s % 60u)) * DCT3_ARM_HZ;
                rtc->min_next = mono + to_rollover;
            }
            rtc->writes++;
            rtc->wr_pc = ports->io_pc;
        }
        // CCONT reg 0x05 = watchdog (CCONT side of ccont_reset_wdt). 0x00 = power-off
        // request (ccont_poweroff), non-zero = a kick. Mirror it through wdt_kick so a
        // CCONT-only kick (without the I/O-0x03 shadow) still feeds the dog.
        if (reg == 0x05) {
            wdt_kick(wdt, mono, b, /*cc=*/1);
            if (b == 0x00) {
                if (wdt->service_mode) {
                    wdt->inhibited_count++;    // service mode: ignore the shutdown request
                    if ((*ports->verbose) > 0) { ((*ports->verbose))--; printf("    [wdt] CCONT WDT=0 inhibited by service mode (#%llu)\n", (unsigned long long)wdt->inhibited_count); }
                } else {
                    (*ports->power_off) = 1;            // ccont_poweroff cleared the WDT -> clean shutdown
                }
            }
        }
        // Minute/hour load pair. Firmware writes minute to 0x0B and then
        // hour|0x80 to 0x0C; bit 7 commits the pair and self-clears. Preserve
        // seconds/day and the seconds-divider phase.
        if (reg == 0x0B) rtc->alr_min = b & 0x3F;
        if (reg == 0x0C && (b & 0x80u)) {
            uint64_t el_cyc = mono - rtc->base_cyc;
            uint32_t el_sec = (uint32_t)(el_cyc / DCT3_ARM_HZ);
            uint64_t sub_cyc = el_cyc - (uint64_t)el_sec * DCT3_ARM_HZ;
            uint32_t cur = rtc->base_sec + el_sec;
            uint32_t s = cur % 60u, d = cur / 86400u;
            uint32_t mi = st->regs[0x0B] & 0x3Fu, h = b & 0x1Fu;
            rtc->base_sec = d * 86400u + h * 3600u + mi * 60u + s;
            rtc->base_cyc = mono - sub_cyc;
            st->regs[0x0C] = (uint8_t)h;
        } else if (reg == 0x0C) {
            rtc->alr_hr = b & 0x1F;
            rtc->alr_armed = 1;
            rtc->alr_fired = 0;
        }
        // CCONT reg 0x0D = clock gates (sleep / peripheral-clock control). Shadow only.
        if (reg == 0x0D) (*ports->clk_gates) = b;
        st->have_addr = 0;
        st->writes++;
        if ((*ports->verbose) > 0) { ((*ports->verbose))--; printf("    [ccont] wr  reg %02X = %02X\n", st->addr & 0x0F, b); }
        // CCLOG=1: every CCONT write with the MCU PC + step, so a register change can be
        // correlated against DSP/run-mode events (e.g. "which write turns the frame clock on").
        { static int cw = -1; if (cw < 0) cw = getenv("CCLOG") ? 1 : 0;
          if (cw) printf("[cclog] WR  reg%02X = %02X  pc=%06X step=%llu\n",
                         st->addr & 0x0F, b, ports->io_pc,
                         (unsigned long long)ports->dsp_steps); }
    }
}
