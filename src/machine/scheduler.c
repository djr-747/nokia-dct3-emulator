// Machine step driver (refactor Phase 10: src/machine/scheduler.c): the
// per-step tick (rtc_mono advance, peripheral edge services, DSP pump,
// Timer0 counter), the next-event deadline computation, and the env-facing
// power setters. Moved verbatim from src/mad2/mad2_timers.c; entry points
// stay Mad2-based. The hot-path body-skip below must stay byte-identical
// (proven by the 3310/5110 LCD gates).

#include "hw/mad2/mad2.h"
#include "hw/mad2/mmio.h"
#include "hw/sim/sim.h"
#include "dsp/mdi/mdi_trace.h"
#include "harness/d2m_observe.h"
#include "machine/machine.h"
#include "services/identity_provision.h"
#include "machine/dsp_domain.h"

#define VBATT_FULL          0x02C0u
#define VBATT_RISE_PERIOD   5000000ull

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

static void mad2_update_charge_current(Mad2* m) {
    if (!m->ccont.charger_present)          m->ccont.adc[7] = 0x000;
    else if (m->ccont.adc[2] < 0x02B0u)     m->ccont.adc[7] = 0x0180;
    else                              m->ccont.adc[7] = 0x0020;
}

void mad2_set_battery_adc(Mad2* m, uint16_t adc) {
    if (!m) return;
    m->ccont.adc[2] = adc & 0x03FFu;
    mad2_update_charge_current(m);
    m->vbatt_rise_next_cyc =
        m->ccont.charger_present && m->ccont.adc[2] < VBATT_FULL
        ? m->rtc_mono + VBATT_RISE_PERIOD : 0;
}

void mad2_set_charger_adc(Mad2* m, uint16_t adc) {
    if (!m) return;
    m->ccont.adc[5] = adc & 0x03FFu;
    uint8_t present = m->ccont.adc[5] >= 0x0100u;
    if (present != m->ccont.charger_present) {
        m->ccont.charger_present = present;
        m->ccont.int_lines |= 0x08u;
        cc_int_update(&m->ccont, &m->irq_pending);
    }
    mad2_update_charge_current(m);
    m->vbatt_rise_next_cyc =
        present && m->ccont.adc[2] < VBATT_FULL
        ? m->rtc_mono + VBATT_RISE_PERIOD : 0;
}

void mad2_set_headset(Mad2* m, int connected) {
    if (!m) return;
    // CCONT A/D channel 0 is the wired-accessory resistor-divider input on the
    // accessory-aware MAD2 phones.  Open circuit is full scale; a headset pulls
    // the input low.  The firmware samples this channel and owns the resulting
    // profile/UI transition, so no guest state is patched here.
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

uint64_t mad2_next_event_cycle(Mad2* m, const DspOps *dsp) {
    if (!m) return UINT64_MAX;
    uint64_t next = UINT64_MAX;
    deadline_min(&next, sim_next_wake(m));
    deadline_min(&next, m->rtc.min_next);
    deadline_min(&next, m->rtc_sec_next);
    deadline_min(&next, m->t1_wrap_next);
    deadline_min(&next, m->fiq8_next_cyc);
    deadline_min(&next, m->fiq3_deadline_cyc);
    deadline_min(&next, mbus_tx_deadline(&m->mbus));
    deadline_min(&next, m->wdt.deadline_cyc);
    deadline_min(&next, m->vbatt_rise_next_cyc);
    deadline_min(&next, m->flash.deadline);
    deadline_min(&next, mad2_timer0_next_match(m));
    const DspOps* d = dsp;
    if (d && d->next_wake) {
      void *ctx = machine_dsp_ctx(m, d);
      DspHostServices svc = machine_dsp_services(machine_from_mad2(m));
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
    // CCONT charger-detect (CContINT3): the CCONT raises INT3 on a charger plug/unplug
    // edge; the firmware's IRQ2 handler then re-reads the charger ADC (ch5) and starts/
    // stops the charging UI. Edge-detect the modelled charger voltage (set by the web UI)
    // and pulse INT3 -> IRQ2. (Charger present ~ adc[5] above a small threshold.)
    { uint8_t present = (m->ccont.adc[5] >= 0x100) ? 1u : 0u;
      if (present != m->ccont.charger_present) {
          m->ccont.charger_present = present;
          m->ccont.int_lines |= 0x08;   // INT3 pending
          cc_int_update(&m->ccont, &m->irq_pending);
      }
      // Charging-current ADC (ch7): a real charger pushes current while charging, and the
      // firmware reads ch7 to decide "charging" vs "not charging" (display_msg DMI_WARNING).
      // Model current flowing while the charger is connected and the battery isn't full;
      // at/near full it tapers to ~0 (which legitimately reads "not charging / full").
      mad2_update_charge_current(m);

      // Battery-voltage dynamics while charging. The firmware's charge state machine
      // (TASK_17_CHARGE @ 0x0022A578, state 65/0x41) asserts 0x5C0A and bails to
      // state 5 when scaled VBATT >= 0x22C (~3.6 V) AND its phase flag is set —
      // i.e. it concludes "battery is already full, no need to charge". With a
      // statically-modeled adc[2], plugging the charger into a not-quite-full
      // battery shows "Not charging" almost instantly. A real NiMH cell rises
      // slowly toward ~4.2 V while charging. We ramp adc[2] by 1 raw step every
      // VBATT_RISE_PERIOD cycles, capped at VBATT_FULL — fast enough to animate
      // bars in an emulator session (full charge from a low pack ~minutes of
      // emulated time), slow enough that the firmware's charge logic still sees
      // a level it'll act on. Charger unplug freezes the level — discharge isn't
      // modeled (idle wall-clock is short on the emu; no UX value yet).
      if (present && m->ccont.adc[2] < VBATT_FULL) {
          if (!m->vbatt_rise_next_cyc)
              m->vbatt_rise_next_cyc = m->rtc_mono + VBATT_RISE_PERIOD;
          if (m->rtc_mono >= m->vbatt_rise_next_cyc) {
              uint64_t due = 1u + (m->rtc_mono - m->vbatt_rise_next_cyc) / VBATT_RISE_PERIOD;
              uint64_t room = VBATT_FULL - m->ccont.adc[2];
              if (due > room) due = room;
              m->ccont.adc[2] = (uint16_t)(m->ccont.adc[2] + due);
              m->vbatt_rise_next_cyc += due * VBATT_RISE_PERIOD;
              if (m->ccont.adc[2] >= VBATT_FULL) m->vbatt_rise_next_cyc = 0;
          }
      } else {
          m->vbatt_rise_next_cyc = 0;
      }
    }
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
        && (!mbus_tx_deadline(&m->mbus) || m->rtc_mono < mbus_tx_deadline(&m->mbus))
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
    mbus_tx_tick(&m->mbus, m->rtc_mono, &m->fiq_pending);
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
    uint64_t d = (uint64_t)m->t0_div + 1;
    /* PERF: with the default divider (t0_div == 0) the divisor is the
     * compile-time constant DCT3_ARM_HZ, so the compiler lowers the 64-bit
     * divide to an exact magic-multiply+shift (~6 instr) instead of the
     * runtime-divisor hardware division (~60-120 instr) executed every ARM
     * step.  Identical arithmetic in both arms — the generic form stays for
     * non-default dividers. */
    uint64_t tv = (d == 1u)
        ? (m->rtc_mono * DCT3_T0_HZ) / DCT3_ARM_HZ
        : (m->rtc_mono * DCT3_T0_HZ) / (DCT3_ARM_HZ * d);
    uint16_t c = (uint16_t)(tv + m->t0_offset);   // monotonic base + divider-continuity offset (see Timer1 note)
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
