// CCONT (power/RTC/ADC controller on the GENSIO bus) + watchdog (Phase 10):
// opaque chip state; machine edges arrive as explicit ports.

#include "hw/ccont/ccont.h"
#include "hw/mad2/irq.h"
#include "hw/mad2/mmio.h"   // DCT3_ARM_HZ (canonical home; was a guarded fallback here)

#include <stdio.h>
#include <stdlib.h>

void ccont_init(CcontState *st, uint16_t vbatt, uint16_t bsi, uint16_t temp,
                uint16_t charger, uint8_t poweron_int) {
    st->have_addr = 0;
    st->addr = 0;
    for (int r = 0; r < 16; ++r) { st->regs[r] = 0; st->ccw_count[r] = 0; st->ccw_last[r] = 0; }
    for (int c = 0; c < 8; ++c) st->adc[c] = 0;
    st->adc[2] = vbatt;      // battery voltage: good (~3.7 V)
    st->adc[3] = bsi;        // battery type (BSI): genuine pack -> normal path
    st->adc[4] = temp;       // battery temperature: nominal (in the charge window)
    st->adc[5] = charger;    // charger voltage: none connected
    st->adc_channel = 0;
    st->int_mask = 0xFF;     // cascade powers up all-masked; fw writes 0xF0 (CHARGER/INT3)
    st->int_lines = poweron_int;   // cold power-on cause (PWR held); 0 for keypad models
    st->charger_present = 0;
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
    // st->adc[] quantity index on oddball models (e.g. the 3210 wires VBATT to ch0).
    // adc_route[ch]==0 = identity (standard wiring); see ModelProfile.adc_route.
    uint8_t _ch = st->adc_channel & 7;
    if (adc_route[_ch]) _ch = adc_route[_ch] & 7;
    if (reg == 0x02)      v = (uint8_t)(st->adc[_ch] & 0xFF);        // A/D value bits 7:0
    // Reg 3 packs two things: bits[1:0] = A/D value bits 9:8 (the ADC routine at
    // 0x2EF462 masks to these), bits[7:2] = CCONT chip-ID/revision. The boot
    // self-test (test #7, 0x2D2318 via reader 0x2E99A4) reads reg 3 and requires
    // (v & 0xFC) == 0xB0 — else it writes fail code 0xFD to the self-test table and
    // the MMI shows CONTACT SERVICE. Return the ID in the high bits so both readers
    // are satisfied.
    else if (reg == 0x03) v = (uint8_t)(0xB0u | ((st->adc[_ch] >> 8) & 0x03)); // chip-ID | A/D[9:8]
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
        if (reg == 0x00 && (b & 0x08)) st->adc_channel = (b >> 4) & 0x07;  // reg0: enable A/D + select channel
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
