/* Each write enters through the same router as the guest. A second tick
 * with the cache invalidated checks publication independently of timing. */
static void deadline_ccont(uint8_t reg, uint8_t value)
{
    machine_write_ccont_serial(&g_tm, (uint8_t)(reg << 3));
    machine_write_ccont_serial(&g_tm, value);
}

static void test_deadline_replay(void)
{
    fixture();
    Dct3Machine *reference = calloc(1, sizeof *reference);
    CHECK("allocate full-scan reference", reference != NULL);
    if (!reference) return;
    uint32_t sequence = 0x3310u;
    uint32_t cycles = 0;
    unsigned i;
    for (i = 0; i < 2048; ++i) {
        sequence = sequence * 1664525u + 1013904223u;
        uint8_t value = (uint8_t)(sequence >> 16);
        switch (sequence >> 28) {
        case 0: mad2_write(&g_tm, 0, MMIO_BASE + IO_PUP_FIQ8, 1, value & 7); break;
        case 1: mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_MASK, 1, value | 0xf7); break;
        case 2: mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_ACT, 1, 8); break;
        case 3: mad2_write(&g_tm, 0, MMIO_BASE + 0x18, 1, value & 0x60); break;
        case 4: mad2_write(&g_tm, 0, MMIO_BASE + 0x1a, 1, value); break;
        case 5: mad2_write(&g_tm, 0, MMIO_BASE + IO_CTSI_WDT, 1, value | 1); break;
        case 6: deadline_ccont(5, (value & 63) | 1); break;
        case 7: deadline_ccont(7, value & 3); break;
        case 8: deadline_ccont(0x0e, value & 0x30); break;
        case 9: mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DIV, 1, value); break;
        case 10:
            mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2,
                       (uint16_t)(ctsi_t0_value(&g_m.t0, g_m.rtc_mono) + (value & 3)));
            break;
        case 11: mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_ACT, 1, 16); break;
        case 12: mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST + 1, 1, value); break;
        }
        /* Include repeat stamps, close calls either side of a 64-cycle
         * byte, and long steps that coalesce multiple activity ticks. */
        const unsigned gaps[] = { 0, 1, 63, 64, 65, 999, 130000, 519999 };
        cycles += gaps[(sequence >> 9) & 7u];
        memcpy(&reference->mad2, &g_m, sizeof g_m);
        reference->mad2.peripherals.next = 0;
        mad2_timers_tick(&reference->mad2, NULL, cycles);
        mad2_timers_tick(&g_m, NULL, cycles);
        if (g_m.peripherals.next > reference->mad2.peripherals.next)
            break;
        // An earlier stale wake is harmless. Every hardware field must match.
        reference->mad2.peripherals = g_m.peripherals;
        if (memcmp(&reference->mad2, &g_m, sizeof g_m)) break;
    }
    CHECK_EQ("cached ticks agree with a fresh deadline scan", i, 2048);
    free(reference);
}

static void test_transport_deadlines(void)
{
    const uint32_t ctrl = MMIO_BASE + IO_SIM_CTRL;
    const uint32_t rx = MMIO_BASE + IO_SIM_RXD;
    fixture();
    mad2_timers_tick(&g_m, NULL, 0);
    CHECK("initial SIM edge drained", g_m.peripherals.next > 0);
    mad2_write(&g_tm, 0, ctrl, 1, 1);
    mad2_write(&g_tm, 0, ctrl, 1, 0x81);
    CHECK("ATR requests immediate service", !g_m.peripherals.next && g_m.sim.atr_pending);
    mad2_timers_tick(&g_m, NULL, 0);
    CHECK_EQ("first character at cycle zero", mad2_read(&g_tm, 0, rx, 1, 0), 0x3b);
    const uint32_t spacing = (uint32_t)g_m.sim.rx_pace_cyc;
    mad2_timers_tick(&g_m, NULL, spacing - 1);
    CHECK_EQ("character not early", sim_read(&g_m, IO_SIM_RXD_QUE), 0);
    CHECK_EQ("RX drain advances wake", g_m.peripherals.next, spacing);
    mad2_timers_tick(&g_m, NULL, spacing);
    mad2_timers_tick(&g_m, NULL, 3 * spacing);
    CHECK_EQ("full register holds the staged response", sim_read(&g_m, IO_SIM_RXD_QUE), 1);
    CHECK_EQ("second character retained", mad2_read(&g_tm, 0, rx, 1, 0), 0x60);
    CHECK("late read releases an overdue character", g_m.peripherals.next <= g_m.rtc_mono);
    mad2_timers_tick(&g_m, NULL, 3 * spacing + 1);
    CHECK_EQ("next boundary releases one byte", sim_read(&g_m, IO_SIM_RXD_QUE), 1);
    CHECK_EQ("third character", mad2_read(&g_tm, 0, rx, 1, 0), 0);
    CHECK_EQ("spacing starts at the actual release", g_m.peripherals.next, 4 * spacing + 1);
    mad2_sim_set_present(&g_m, 0);
    mad2_timers_tick(&g_m, NULL, 4 * spacing + 1);
    CHECK("removal cancels the last byte", !g_m.sim.present && !sim_read(&g_m, IO_SIM_RXD_QUE));

    fixture();
    mad2_timers_tick(&g_m, NULL, 10);
    SimCard replacement = g_m.sim.card;
    CHECK("begin a live tray exchange", simi_mount(&g_m, &replacement, 1));
    const uint32_t insert = (uint32_t)g_m.sim.insert_cyc;
    CHECK_EQ("insertion scheduled", g_m.peripherals.next, insert);
    mad2_timers_tick(&g_m, NULL, insert - 1);
    CHECK("tray empty before edge", !g_m.sim.present);
    mad2_timers_tick(&g_m, NULL, insert);
    CHECK("insertion on edge", g_m.sim.present && (g_m.fiq_pending & 0x80));

    fixture();
    g_m.sim.wwt_threshold_cyc = 125000;
    mad2_timers_tick(&g_m, NULL, 5);
    mad2_timers_tick(&g_m, NULL, 37);
    CHECK_EQ("waiting time keeps the last active stamp", g_m.sim.wwt_last_active_cyc, 37);

    fixture();
    mad2_timers_tick(&g_m, NULL, 100);
    machine_remove_battery(&g_tm);
    const uint32_t fall = (uint32_t)g_m.battery_deadline;
    CHECK_EQ("power hold-up advances the wake", g_m.peripherals.next, fall);
    mad2_timers_tick(&g_m, NULL, fall - 1);
    CHECK("supply holds until final cycle", !g_m.power_off);
    mad2_timers_tick(&g_m, NULL, fall);
    CHECK("supply off at expiry", g_m.power_off && !g_m.battery_deadline);
}

static void test_rtc_second_deadline(void)
{
    fixture();
    deadline_ccont(0x0f, 0xff);
    mad2_timers_tick(&g_m, NULL, 0);
    CHECK("no MBUS activity", !(g_m.mbus.txe || g_m.mbus.rxdrdy || (g_m.fiq_pending & 4)));
    CHECK_EQ("second wakes the idle board", mad2_next_event_cycle(&g_m, NULL), DCT3_ARM_HZ);
    mad2_timers_tick(&g_m, NULL, DCT3_ARM_HZ - 1);
    CHECK("no early INT4", !(g_m.ccont.int_lines & 0x10));
    mad2_timers_tick(&g_m, NULL, DCT3_ARM_HZ);
    CHECK("masked INT4 latches on its own", (g_m.ccont.int_lines & 0x10) && !(g_m.irq_pending & 4));
    deadline_ccont(0x0f, 0xef);
    CHECK("unmask exposes INT4 on IRQ2", g_m.irq_pending & 4);
    deadline_ccont(0x0e, 0x10);
    CHECK("acknowledged INT4 releases IRQ2", !(g_m.irq_pending & 4));
    mad2_timers_tick(&g_m, NULL, 4u * DCT3_ARM_HZ + 29);
    CHECK("late INT4 is coalesced", (g_m.ccont.int_lines & 0x10) && (g_m.irq_pending & 4));
    CHECK_EQ("late service keeps divider phase", g_m.rtc_sec_next, 5u * DCT3_ARM_HZ);
    deadline_ccont(0x0e, 0x10);
    mad2_timers_tick(&g_m, NULL, 5u * DCT3_ARM_HZ - 1);
    CHECK("no catch-up pulses", !(g_m.ccont.int_lines & 0x10));

    fixture();
    const uint32_t quarter = DCT3_ARM_HZ / 4u;
    mad2_timers_tick(&g_m, NULL, quarter);
    const MachinePowerInputs saved = machine_save_power_inputs(&g_tm);
    fixture();
    machine_restore_power_inputs(&g_tm, saved);
    deadline_ccont(0x0f, 0xef);
    mad2_timers_tick(&g_m, NULL, 1);
    CHECK_EQ("restored divider limits waits", mad2_next_event_cycle(&g_m, NULL), 3u * quarter);
    mad2_timers_tick(&g_m, NULL, 3u * quarter - 1);
    CHECK("restored INT4 is not early", !(g_m.irq_pending & 4));
    mad2_timers_tick(&g_m, NULL, 3u * quarter);
    CHECK("restored INT4 coincides with second carry", (g_m.irq_pending & 4) &&
          ccont_rtc_seconds(&g_m.rtc, g_m.rtc_mono) == saved.rtc.base_sec + 1);
    CHECK_EQ("second carry keeps restored phase", g_m.rtc_sec_next, 7u * quarter);
}

static void test_deadlines(void)
{
    printf("[scheduler] earlier wake, cancellation, tied events and cached replay\n");
    const uint32_t act = MMIO_BASE + IO_PUP_FIQ8;
    const uint32_t start = 7;
    fixture();
    mad2_timers_tick(&g_m, NULL, start);
    const uint64_t quiet = g_m.peripherals.next;
    CHECK_EQ("first quiet wake is the divider carry", quiet, DCT3_ARM_HZ);
    mad2_write(&g_tm, 0, act, 1, 1);
    const uint32_t early = start + MAD2_ACTIVITY_PERIOD;
    CHECK_EQ("earlier activity wake", g_m.peripherals.next, early);
    mad2_write(&g_tm, 0, act, 1, 0);
    const uint64_t exact = mad2_next_event_cycle(&g_m, NULL);
    CHECK("cancelled compare absent from wait", exact != early);
    mad2_timers_tick(&g_m, NULL, early);
    CHECK("cancelled wake has no activity or seconds edge", !g_m.fiq8_ticks && !(g_m.ccont.int_lines & 0x10));
    CHECK_EQ("early wake refreshes the minimum", g_m.peripherals.next, quiet);

    mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_MASK, 1, 0xff);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_MASK, 1, 0xf7);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x1a, 1, 0x5a);
    CHECK_EQ("MBUS timer and TX share a wake", g_m.peripherals.next, early + 64);
    mad2_timers_tick(&g_m, NULL, early + 63);
    CHECK("neither early", !(g_m.fiq_pending & 8) && !g_m.mbus.txe);
    mad2_timers_tick(&g_m, NULL, early + 64);
    CHECK("both latched", (g_m.fiq_pending & 8) && g_m.mbus.txe && g_m.mbus.tx_bytes == 1);
    CHECK_EQ("timer rearmed at previous phase", g_m.peripherals.next, early + 64 + MBUS_TIMER_RTC);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_MASK, 1, 0xff);
    mad2_timers_tick(&g_m, NULL, DCT3_ARM_HZ - 1);
    CHECK("INT4 still clear", !(g_m.ccont.int_lines & 0x10));
    mad2_timers_tick(&g_m, NULL, DCT3_ARM_HZ);
    CHECK("INT4 fires with stationary MBUS level", g_m.ccont.int_lines & 0x10);
    CHECK_EQ("stationary level does not duplicate TX", g_m.mbus.tx_bytes, 1);

    fixture();
    machine_seed_rtc(&g_m.rtc, 59);
    mad2_timers_tick(&g_m, NULL, 0);
    deadline_ccont(7, 3);
    CHECK_EQ("ADC control preserves next rollover", g_m.peripherals.next, DCT3_ARM_HZ);
    deadline_ccont(5, 1);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_CTSI_WDT, 1, 1);
    mad2_timers_tick(&g_m, NULL, DCT3_ARM_HZ - 1);
    CHECK("no early interrupt or reset", !g_m.rtc_min_edges && !g_m.reset_request);
    mad2_timers_tick(&g_m, NULL, DCT3_ARM_HZ);
    CHECK("RTC and both watchdogs coincide", g_m.rtc_min_edges == 1 &&
          (g_m.ccont.int_lines & 0x30) == 0x30 && g_m.reset_request && g_m.wdt.tripped == WDT_CCONT);

    fixture();
    mad2_timers_tick(&g_m, NULL, start);
    deadline_ccont(5, 1);
    CHECK_EQ("watchdog follows the first divider carry", g_m.wdt.deadline_cyc, start + DCT3_ARM_HZ);
    mad2_timers_tick(&g_m, NULL, DCT3_ARM_HZ);
    CHECK_EQ("serial watchdog advances wake", g_m.peripherals.next, start + DCT3_ARM_HZ);
    deadline_ccont(0x0e, 0x10);
    deadline_ccont(5, CCONT_WDT_OFF);
    mad2_timers_tick(&g_m, NULL, start + DCT3_ARM_HZ);
    CHECK("stale expiry cannot reset the board", !g_m.reset_request && !(g_m.ccont.int_lines & 0x10));
    test_rtc_second_deadline();
    test_deadline_replay();
    test_transport_deadlines();
}
