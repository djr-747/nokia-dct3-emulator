// CCONT is a two-byte transaction: an address byte (reg# in bits 7:3) then a value.
static CcontPorts test_ports(void) {
    return (CcontPorts){
        .irq_pending = &g_m.irq_pending, .power_off = &g_m.power_off,
        .io_pc = g_m.cur_io_pc, .adc_route = g_m.model->adc_route,
    };
}
static void ccont_sel(uint8_t reg) {
    CcontPorts p = test_ports();
    ccont_byte(&g_m.ccont, &g_m.rtc, &g_m.wdt, g_m.rtc_mono, &p, (uint8_t)(reg << 3));
}
static void ccont_write_reg(uint8_t reg, uint8_t v) {
    ccont_sel(reg);
    CcontPorts p = test_ports();
    ccont_byte(&g_m.ccont, &g_m.rtc, &g_m.wdt, g_m.rtc_mono, &p, v);
    // Chip-only fixture bypasses board sampling and the serial port's wake publication.
    g_m.peripherals.next = 0;
}
static uint8_t ccont_read_reg(uint8_t reg)    { ccont_sel(reg); return ccont_read(&g_m.ccont, &g_m.rtc, g_m.rtc_mono); }

// --- CCONT: power/RTC/ADC controller ----------------------------------------
static void test_rtc_alarm(void) {
    printf("[ccont] RTC minute compare, masked latch and acknowledgement\n");
    fixture();
    // Set 23:59 during the last second. The divider keeps its phase.
    machine_seed_rtc(&g_m.rtc, 59);
    const uint32_t midnight = DCT3_ARM_HZ;
    mad2_timers_tick(&g_m, NULL, DCT3_ARM_HZ / 3u);
    ccont_write_reg(0x07, 0);
    ccont_write_reg(0x0B, 59);
    ccont_write_reg(0x0C, 0x80 | 23);
    CHECK_EQ("clock load alone leaves alarm idle", ccont_rtc_alarm_cycle(&g_m.rtc), UINT64_MAX);
    ccont_write_reg(0x0B, 0);
    ccont_write_reg(0x0C, 0);
    CHECK_EQ("midnight alarm follows divider phase", ccont_rtc_alarm_cycle(&g_m.rtc), midnight);
    mad2_timers_tick(&g_m, NULL, midnight - 1);
    CHECK_EQ("no early match", ccont_read_reg(0x0E) & 0xA0, 0);
    mad2_timers_tick(&g_m, NULL, midnight);
    CHECK_EQ("alarm and minute latch together", ccont_read_reg(0x0E) & 0xA0, 0xA0);
    CHECK_EQ("mask gates cascade only", g_m.irq_pending & 4, 0);
    CHECK_EQ("alarm matches once", g_m.rtc.alr_edges, 1);
    ccont_write_reg(0x0F, 0x57);
    CHECK("unmask latched INT7", g_m.irq_pending & 4);
    ccont_write_reg(0x0E, 0x20);
    mad2_timers_tick(&g_m, NULL, midnight + DCT3_ARM_HZ);
    CHECK_EQ("INT7 stays high until its own ACK", ccont_read_reg(0x0E) & 0xA0, 0x80);
    CHECK("pending alarm keeps cascade high", g_m.irq_pending & 4);
    ccont_write_reg(0x0E, 0x80);
    CHECK_EQ("IRQ2 released", g_m.irq_pending & 4, 0);
    CHECK_EQ("ack does not rearm", ccont_rtc_alarm_cycle(&g_m.rtc), UINT64_MAX);

    ccont_write_reg(0x0B, 0);
    ccont_write_reg(0x0C, 0);
    CHECK_EQ("setting current minute waits for next day", ccont_rtc_alarm_cycle(&g_m.rtc),
             midnight + 86400ull * DCT3_ARM_HZ);
    ccont_write_reg(0x0C, 0x1E);
    CHECK_EQ("firmware cancel disables match", ccont_rtc_alarm_cycle(&g_m.rtc), UINT64_MAX);
    ccont_write_reg(0x0B, 60);
    ccont_write_reg(0x0C, 0);
    CHECK_EQ("invalid minute cannot match", ccont_rtc_alarm_cycle(&g_m.rtc), UINT64_MAX);
    ccont_write_reg(0x0B, 1);
    ccont_write_reg(0x0C, 0);
    mad2_timers_tick(&g_m, NULL, midnight + 121u * DCT3_ARM_HZ);
    CHECK_EQ("late tick crosses whole alarm minute", g_m.rtc.alr_edges, 2);
    CHECK_EQ("latch time is the crossed edge", g_m.rtc.alr_assert_cyc, midnight + 60u * DCT3_ARM_HZ);
    ccont_write_reg(0x0E, 0xA0);
    CHECK_EQ("3310 combined ACK clears both", ccont_read_reg(0x0E) & 0xA0, 0);
    CHECK_EQ("combined ACK drops IRQ2", g_m.irq_pending & 4, 0);
}

static void test_rtc_off(void) {
    printf("[ccont] Battery clock across shutdown and reset\n");
    fixture();
    ccont_write_reg(0x0F, 0x57);
    machine_seed_rtc(&g_m.rtc, 59);
    ccont_write_reg(0x0B, 1);
    ccont_write_reg(0x0C, 0);
    const uint64_t day = DCT3_ARM_HZ * 86400ull;
    // A legacy image can carry a different byte in the old MCORE slot.
    g_m.reserved_power = 0x55;
    uint8_t old_counts[80];
    memset(old_counts, 0x55, sizeof old_counts);
    memcpy(g_m.ccont.reserved_ccw, old_counts, sizeof old_counts);
    for (unsigned value = 0; value < 256; ++value) {
        ccont_write_reg(0x0D, (uint8_t)value);
        CHECK_EQ("RTC calibration readback", ccont_read_reg(0x0D), value);
    }
    ccont_write_reg(0x0D, 0x18);
    CHECK("serial writes leave the old clock counters untouched",
          !memcmp(g_m.ccont.reserved_ccw, old_counts, sizeof old_counts));
    CHECK_EQ("calibration leaves MCORE slot alone", g_m.reserved_power, 0x55);
    CHECK_EQ("calibration keeps the alarm deadline", ccont_rtc_alarm_cycle(&g_m.rtc), DCT3_ARM_HZ);
    CHECK("off-time ignored while running", !machine_advance_power_off(&g_tm, day));
    CHECK_EQ("running clock unchanged", ccont_read_reg(7) & 63, 59);

    // Stop one third of the way through a second.
    const uint32_t phase = DCT3_ARM_HZ / 3u;
    mad2_timers_tick(&g_m, NULL, phase);
    ccont_write_reg(5, 0);
    CHECK("no wake before carry", !machine_advance_power_off(&g_tm, DCT3_ARM_HZ - phase - 1u));
    CHECK_EQ("CPU clock parked", g_m.rtc_mono, phase);
    CHECK_EQ("one cycle left", g_m.rtc.min_next - g_m.rtc_mono, 1);
    CHECK("late poll catches alarm", machine_advance_power_off(&g_tm, day));
    CHECK_EQ("stop at first match", ccont_rtc_seconds(&g_m.rtc, g_m.rtc_mono), 60);
    CHECK_EQ("CPU stays off up to reset", g_m.power_off, 1);
    CHECK("alarm stays latched", machine_advance_power_off(&g_tm, day));
    CHECK_EQ("only one alarm edge", g_m.rtc.alr_edges, 1);
    CHECK_EQ("CPU time still parked", g_m.rtc_mono, phase);

    MachinePowerInputs saved = machine_save_power_inputs(&g_tm);
    fixture();
    machine_restore_power_inputs(&g_tm, saved);
    CHECK_EQ("new boot has no power key", g_m.keypad.boot_power_hold | g_m.keypad.special_cols, 0);
    CHECK_EQ("no keypad IRQ", g_m.irq_pending & 1, 0);
    CHECK_EQ("wake cause, no PWRONX", ccont_read_reg(0x0E) & 0x82, 0x80);
    CHECK_EQ("wake registers retained", ccont_read_reg(0x0B), 1);
    CHECK_EQ("calibration retained", ccont_read_reg(0x0D), 0x18);
    CHECK_EQ("wake leaves MCORE slot clear", g_m.reserved_power, 0);
    CHECK_EQ("minute retained", ccont_read_reg(8), 1);
    ccont_write_reg(0x0E, 0xA0);
    ccont_write_reg(0x0F, 0x57);
    ccont_write_reg(5, 0);
    CHECK("acknowledged alarm cannot restart twice", !machine_advance_power_off(&g_tm, day));
    CHECK_EQ("RTC day advances on battery", ccont_read_reg(0x0A), 1);

    fixture();
    ccont_write_reg(0x0B, 1);
    ccont_write_reg(0x0C, 0);
    ccont_write_reg(5, 0);
    CHECK("mask inhibits wake", !machine_advance_power_off(&g_tm, day));
    CHECK("masked alarm was pending", ccont_read_reg(0x0E) & 0x80);
    fixture();
    ccont_write_reg(0x0F, 0x57);
    ccont_write_reg(0x0B, 1);
    ccont_write_reg(0x0C, 0);
    ccont_write_reg(0x0C, 0x1E);
    ccont_write_reg(5, 0);
    CHECK("cancelled alarm stays off for a full day", !machine_advance_power_off(&g_tm, day));
    CHECK_EQ("cancelled alarm has no pending INT7", ccont_read_reg(0x0E) & 0x80, 0);
    ccont_write_reg(0x0C, 0);
    machine_remove_battery(&g_tm);
    CHECK("no supply, no wake", !machine_advance_power_off(&g_tm, day));
    CHECK_EQ("no match without a battery", g_m.rtc.alr_edges, 0);
}

static void test_ccont(void) {
    printf("[ccont] power/RTC/ADC + watchdog\n");
    unsetenv("RTC_SYSTEM_TIME");
    unsetenv("RTC_SYSTEM_TIME_SECONDS");
    fixture();
    CHECK_EQ("RTC host-time init defaults off", g_m.rtc.base_sec, 0);

    setenv("RTC_SYSTEM_TIME", "1", 1);
    setenv("RTC_SYSTEM_TIME_SECONDS", "45296", 1); // 12:34:56, deterministic host-time fixture
    fixture();
    CHECK_EQ("RTC host-time opt-in sets local time", g_m.rtc.base_sec, 45296);
    CHECK_EQ("host RTC phases next minute carry", g_m.rtc.min_next, 4ull * DCT3_ARM_HZ);
    unsetenv("RTC_SYSTEM_TIME");
    unsetenv("RTC_SYSTEM_TIME_SECONDS");
    fixture();

    CHECK_EQ("open accessory input", g_m.ccont.adc[0], 0x3ff);
    CHECK_EQ("cold CCONT chip ID and ADC high bits", ccont_read_reg(3), 0xb0);
    CHECK_EQ("cold ADC result low byte", ccont_read_reg(2), 0);

    ccont_write_reg(0, 0x28);
    CHECK_EQ("ADC ch2 low byte matches the pack voltage",
             ccont_read_reg(2), g_m.model->battery.vbatt & 0xffu);
    ccont_write_reg(0, 0x08);
    CHECK_EQ("ADC ch0 sampled the open input", ccont_read_reg(2), 0xff);
    mad2_set_headset(&g_m, 1);
    CHECK_EQ("headset connected pulls accessory ADC low", g_m.ccont.adc[0], 0);
    CHECK_EQ("high bits belong to the same conversion", ccont_read_reg(3), 0xb3);
    ccont_write_reg(0, 0x10);
    CHECK_EQ("no new sample without start", ccont_read_reg(2), 0xff);
    ccont_write_reg(0, 0x08);
    mad2_set_headset(&g_m, 0);
    CHECK_EQ("headset disconnect restores open-circuit ADC", g_m.ccont.adc[0], 0x3ff);
    CHECK_EQ("new conversion held high byte", ccont_read_reg(3), 0xb0);
    CHECK_EQ("new conversion held low byte", ccont_read_reg(2), 0);

    machine_seed_rtc(&g_m.rtc, 30);
    ccont_write_reg(0x0B, 45);
    ccont_write_reg(0x0C, 0x80 | 11);
    ccont_write_reg(0x0A, 1);
    CHECK_EQ("day load", ccont_read_reg(0x0A), 1);
    ccont_write_reg(0x0A, 0);
    CHECK_EQ("minute survives day-reset", ccont_read_reg(0x08), 45);
    CHECK_EQ("hour survives day-reset", ccont_read_reg(0x09), 11);
    CHECK_EQ("RTC-MIN aligns to seconds rollover", g_m.rtc.min_next,
             30ull * DCT3_ARM_HZ);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), DCT3_ARM_HZ);            // one second elapsed
    CHECK_EQ("RTC seconds advance", ccont_read_reg(0x07) & 0x3F, 31);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), 30u * DCT3_ARM_HZ - 1u);
    CHECK("RTC-MIN not early", (g_m.ccont.int_lines & 0x20u) == 0);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), 30u * DCT3_ARM_HZ);
    CHECK("RTC-MIN fires on seconds rollover", (g_m.ccont.int_lines & 0x20u) != 0);
    ccont_write_reg(0x0E, 0x20);                   // acknowledge the first carry
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), 90u * DCT3_ARM_HZ - 1u);
    CHECK("next RTC-MIN retains phase", (g_m.ccont.int_lines & 0x20u) == 0);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), 90u * DCT3_ARM_HZ);
    CHECK("next RTC-MIN fires one minute later", (g_m.ccont.int_lines & 0x20u) != 0);

    // Start and stop TX-triggered ADC work across a second boundary.
    // Writes to the three time read addresses must leave the RTC alone.
    const uint32_t boundary = 91u * DCT3_ARM_HZ;
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), boundary - DCT3_ARM_HZ / 2u);
    ccont_write_reg(0x0A, 0);
    const RtcState before = g_m.rtc;
    ccont_write_reg(0x07, 3);
    ccont_write_reg(0x08, 55);
    ccont_write_reg(0x09, 23);
    CHECK_EQ("ADC control latched", g_m.ccont.regs[7], 3);
    CHECK_EQ("minute read only", ccont_read_reg(0x08), 47);
    CHECK_EQ("hour read only", ccont_read_reg(0x09), 11);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), boundary - 1u);
    ccont_write_reg(0x07, 0);
    CHECK_EQ("seconds unchanged one cycle before tick", ccont_read_reg(0x07), 0x80);
    CHECK_EQ("clock loads unchanged", g_m.rtc.writes, before.writes);
    CHECK_EQ("divider unchanged", g_m.rtc.base_cyc, before.base_cyc);
    CHECK_EQ("minute deadline unchanged", g_m.rtc.min_next, before.min_next);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), boundary);
    CHECK_EQ("seconds turn on time", ccont_read_reg(0x07), 0x81);

    // RTC-ready is a read status bit; the wall-clock setter refuses to program
    // minute/hour unless it is present. Hour bit7 is the self-clearing load strobe.
    CHECK("RTC seconds reports ready", (ccont_read_reg(0x07) & 0x80u) != 0);
    ccont_write_reg(0x0B, 0);
    ccont_write_reg(0x0C, 0x80u | 22u);
    CHECK_EQ("RTC load pair sets hour", ccont_read_reg(0x09), 22);
    CHECK_EQ("RTC load pair sets minute", ccont_read_reg(0x08), 0);
    CHECK_EQ("RTC hour load strobe self-clears", ccont_read_reg(0x0C), 22);

    // reg5 = 0x00 is ccont_poweroff (clean shutdown), not a kick.
    ccont_write_reg(0x05, 0x00);
    CHECK("reg5=0 -> power_off", g_m.power_off == 1);
}

static void test_watchdogs(void) {
    const uint32_t second = DCT3_ARM_HZ;
    const uint32_t mad = MMIO_BASE + IO_CTSI_WDT;
    printf("[wdt] independent CCONT and MAD watchdogs\n");
    fixture();
    CHECK_EQ("cold CCONT register", g_m.ccont.regs[5], 32u);
    CHECK_EQ("initial deadline before any kick", g_m.wdt.deadline_cyc, 32ull * second);
    CHECK_EQ("MAD disabled on cold boot", mad2_read(&g_tm, 0, mad, 1, 0), 0xff);
    mad2_timers_tick(&g_m, NULL, 32 * second - 1);
    CHECK("still running before the first expiry", !g_m.reset_request);
    mad2_timers_tick(&g_m, NULL, 32 * second);
    CHECK("unfed from power up", g_m.reset_request && g_m.wdt.tripped == WDT_CCONT);
    CHECK("expiry keeps power available", !g_m.power_off);
    fixture();
    mad2_write(&g_tm, 0, mad, 1, 3);
    mad2_timers_tick(&g_m, NULL, second - 1);
    CHECK_EQ("MAD partial second", mad2_read(&g_tm, 0, mad, 1, 0), 3);
    mad2_timers_tick(&g_m, NULL, second);
    CHECK_EQ("MAD elapsed second", mad2_read(&g_tm, 0, mad, 1, 0), 2);
    ccont_write_reg(5, 0x31);
    CHECK_EQ("CCONT feed leaves MAD first", g_m.wdt.deadline_cyc, 3ull * second);
    ccont_write_reg(5, 0x3f);
    mad2_timers_tick(&g_m, NULL, 3 * second);
    CHECK("CCONT disable leaves MAD running", g_m.reset_request && g_m.wdt.tripped == WDT_MAD);

    fixture();
    ccont_write_reg(5, 2);
    mad2_write(&g_tm, 0, mad, 1, 1);
    mad2_timers_tick(&g_m, NULL, second - 1);
    mad2_write(&g_tm, 0, mad, 1, 0x3f);
    CHECK_EQ("MAD 3f is 63 seconds", g_m.wdt.mad_due, 64ull * second - 1);
    CHECK_EQ("moving the first edge later exposes CCONT", g_m.wdt.deadline_cyc, 2ull * second);
    mad2_write(&g_tm, 0, mad, 1, 0xff);
    mad2_timers_tick(&g_m, NULL, 2 * second + 10);
    CHECK("MAD disable leaves CCONT running", g_m.reset_request && g_m.wdt.tripped == WDT_CCONT);
    fixture();
    ccont_write_reg(5, 0x3f);
    CHECK_EQ("no active watchdogs", g_m.wdt.deadline_cyc, 0);
    mad2_timers_tick(&g_m, NULL, 36 * second);
    CHECK("disabled watchdog stays quiet", !g_m.reset_request);
    ccont_write_reg(5, 0x31);
    CHECK_EQ("rearmed in monotonic time", g_m.wdt.deadline_cyc, 85ull * second);
    mad2_timers_tick(&g_m, NULL, 70 * second - DCT3_EVENT_SLICE);
    ccont_write_reg(5, 0x31);
    mad2_timers_tick(&g_m, NULL, 85 * second - 2 * DCT3_EVENT_SLICE);
    CHECK("reload cancels the previous expiry across rebases", !g_m.reset_request);
    mad2_timers_tick(&g_m, NULL, 119 * second - 2 * DCT3_EVENT_SLICE);
    CHECK("49s reload expires after another rebase", g_m.reset_request && g_m.wdt.tripped == WDT_CCONT);

    fixture();
    ccont_write_reg(5, 1);
    mad2_write(&g_tm, 0, mad, 1, 1);
    mad2_timers_tick(&g_m, NULL, second);
    CHECK_EQ("simultaneous edges reset the supply once", g_m.wdt.tripped, WDT_CCONT);
    fixture();
    mad2_write(&g_tm, 0, mad, 1, 0);
    CHECK("MAD zero requests a reset", !g_m.power_off && g_m.reset_request &&
          g_m.wdt.tripped == WDT_MAD);
    fixture();
    mad2_write(&g_tm, 0, mad, 1, 1);
    ccont_write_reg(5, 0);
    mad2_timers_tick(&g_m, NULL, 2 * second);
    CHECK("clean power-off wins over watchdog", g_m.power_off && !g_m.reset_request);
    fixture();
    g_m.wdt.service_mode = true;
    ccont_write_reg(5, 1);
    ccont_write_reg(5, 0);
    CHECK("explicit service mode inhibits shutdown", !g_m.power_off && g_m.wdt.inhibited_count == 1);
    mad2_timers_tick(&g_m, NULL, second);
    CHECK("service mode leaves watchdog running", g_m.reset_request && g_m.wdt.tripped == WDT_CCONT);
}
