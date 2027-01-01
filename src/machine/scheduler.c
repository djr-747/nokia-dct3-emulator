/* The MCU clock orders device edges before DSP execution. The same
 * deadlines bound ordinary instruction steps and batched wait loops. */
#include "hw/mad2/mad2.h"
#include "hw/mad2/mmio.h"
#include "hw/sim/sim.h"
#include "dsp/mdi/mdi_trace.h"
#include "harness/d2m_observe.h"
#include "machine/machine.h"
#include "services/identity_provision.h"
#include "machine/dsp_domain.h"
#include "machine/peripheral_events.h"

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
    const uint8_t timer = 1u << 3;
    /* FIQ3 controls MBUS turnaround. The byte interrupts unmask it
     * briefly with TX active, when FIQ2 still owns the transfer. */
    if (value & timer) {
        mach->mad2.fiq3_deadline_cyc = 0;
    } else if ((mach->mad2.fiq_mask & timer) && !mbus_tx_enabled(mbus)) {
        const ModelProfile *model = mach->mad2.model;
        const bool receiving = model &&
            ((model->audio_connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM &&
              mbus_hfu2_receiving(mbus)) ||
             (model->lcd.controller == LCD_RTE2HJ && mbus_rx_enabled(mbus)));
        /* Preserve the existing idle first edge. Its phase relative to
         * the UART divider has not been measured. */
        mach->mad2.fiq3_deadline_cyc = mach->mad2.rtc_mono + (receiving ? MBUS_TIMER_RTC : 64u);
        peripheral_schedule(&mach->mad2.peripherals, mach->mad2.fiq3_deadline_cyc);
    }
    mach->mad2.fiq_mask = value;
}

#if DCT3_HAS_C54X
static bool machine_schedules_rf(const Dct3Machine *mach)
{
    return mach->dsp_composition == DSP_COMPOSITION_EVENT && !mach->dsp_event_halted;
}
#endif

uint64_t mad2_next_event_cycle(Mad2 *m, const DspOps *dsp)
{
    if (!m) return UINT64_MAX;
    Dct3Machine *mach = machine_from_mad2(m);
    PeripheralClock wake = { .next = machine_peripheral_deadline(mach) };
    peripheral_schedule(&wake, sim_next_wake(m));
    if (dsp && dsp->next_wake) {
        void *ctx = machine_dsp_ctx(m, dsp);
#if DCT3_HAS_C54X
        if (machine_schedules_rf(mach))
            peripheral_schedule(&wake, cobba_rf_next_wake(&mach->cobba_rf));
#endif
        DspHostServices svc = machine_dsp_services(mach);
        peripheral_schedule(&wake, dsp->next_wake(ctx, &svc));
    }
    return wake.next;
}

void mad2_timers_tick(Mad2* m, const DspOps *dsp, uint32_t cycles) {
    if (m->fiq_enable_steps && cycles != m->rtc_last_cyc)
        --m->fiq_enable_steps;
    mad2_advance_clock(m, cycles);
    Dct3Machine *mach = machine_from_mad2(m);
    /* Optional SIM waiting-time accounting stamps the last active
     * instruction. Ordinary character pacing uses absolute device time. */
    const bool wwt_due = m->sim.wwt_threshold_cyc && sim_next_wake(m) <= m->rtc_mono;
    const bool charger_edge =
        (m->ccont.adc[5] >= CCONT_CHARGER_PRESENT_ADC) != m->ccont.charger_present;
    if (m->rtc_mono >= m->peripherals.next || wwt_due || charger_edge || m->power_off) {
        machine_service_peripherals(mach, wwt_due, charger_edge);
    }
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
    const MdiCursorSnapshot *mcu_ring_sample = NULL;
    { const DspOps* d = dsp;
      if (d) {
          void *ctx = machine_dsp_ctx(m, d);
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
          /* HPI owns cosim send records and their DSP execution clock. */
          if (mdi_trace_level()) {
              const MdiTraceView view = {
                  mach->dsp_composition == DSP_COMPOSITION_C54X ? MDI_VIEW_C54X_RAM : MDI_VIEW_HLE_RAM,
                  dsp_domain_issued_step(mach),
              };
              mcu_ring_sample = mdi_trace_poll_mcu(m, &mach->mcu_mdi_trace, view);
          }
      } }
    /* The native observer prefers its HPI handoff. HLE can reuse the
     * MCU cursors without issuing a second read. */
    if (mach->native_d2m.poll_enabled && !observe_dsp_ring_at_bus(mach))
        native_d2m_observer_poll_snapshot(mach, mcu_ring_sample);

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
    PeripheralClock wake = { .next = sim_clock_only_deadline(&mach->mad2.sim) };
    const CcontState *cc = &mach->mad2.ccont;
    if (mach->dsp_composition != DSP_COMPOSITION_C54X ||
        wake.next <= now ||
        mach->mad2.reset_request || mach->mad2.power_off ||
        ((cc->adc[5] >= CCONT_CHARGER_PRESENT_ADC) != cc->charger_present) ||
        mach->mad2.rtc.min_next <= now ||
        (mach->mad2.model && mach->mad2.model->calib_cksum_off) ||
        (mach->native_d2m.poll_enabled && !observe_dsp_ring_at_bus(mach)) ||
        identity_provision_state() == IDPROV_RUNNING)
        return 0;

    /* A pending store at cycle zero is due now. Optional clocks use
     * zero for idle, so handle this absolute boundary separately. */
    peripheral_limit(&wake, machine_peripheral_deadline(mach));
    return wake.next > now ? wake.next : 0;
}
