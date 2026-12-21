/* Register-level timer tests. The fixture's only clock source is the
 * ARM cycle argument. Drive edges individually and in long jumps. */
static uint16_t timer_half(unsigned off) {
    return (uint16_t)mad2_read(&g_tm, 0, MMIO_BASE + off, 2, 0);
}

static uint8_t timer_byte(unsigned off) {
    return (uint8_t)mad2_read(&g_tm, 0, MMIO_BASE + off, 1, 0);
}

static void timer_pulse(unsigned index) {
    mad2_timers_tick(&g_m, NULL, index * 384u);
}

static void test_divider_transfer(unsigned divider, unsigned interval) {
    fixture();
    timer_pulse(128);
    CHECK_EQ("terminal setup", timer_byte(IO_T0_DIV), 2);
    uint16_t count = timer_half(IO_T0_VAL);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DIV, 1, divider);
    CHECK_EQ("old phase still readable", timer_byte(IO_T0_DIV), 2);
    timer_pulse(129);
    CHECK_EQ("first pulse uses old phase", timer_byte(IO_T0_DIV), 1);
    timer_pulse(130);
    CHECK_EQ("second pulse uses old phase", timer_byte(IO_T0_DIV), 0);
    CHECK_EQ("no early tick", timer_half(IO_T0_VAL), count);
    timer_pulse(131);
    CHECK_EQ("third pulse transfers divider", timer_byte(IO_T0_DIV), divider);
    CHECK_EQ("coincident old tick retained", timer_half(IO_T0_VAL), count + 1u);
    timer_pulse(130 + interval);
    CHECK_EQ("new period still in progress", timer_half(IO_T0_VAL), count + 1u);
    timer_pulse(131 + interval);
    CHECK_EQ("new period expires", timer_half(IO_T0_VAL), count + 2u);
}

static void test_mad2_timer0(void) {
    printf("[timer] Timer0 prescaler, divider transfer and FIQ4 rearm\n");
    fixture();
    CHECK_EQ("cold countdown", timer_byte(IO_T0_DIV), 31);
    CHECK_EQ("cold T0", timer_half(IO_T0_VAL), 0);
    CHECK_EQ("cold destination", timer_half(IO_T0_DEST), 0xffff);
    mad2_timers_tick(&g_m, NULL, 31);
    mad2_timers_tick(&g_m, NULL, 383);
    CHECK_EQ("preserve sub-pulse phase", timer_byte(IO_T0_DIV), 31);
    timer_pulse(1);
    CHECK_EQ("first pulse decrements", timer_byte(IO_T0_DIV), 30);
    for (unsigned i = 1; i <= 4; ++i) {
        timer_pulse(i * 32 - 1);
        unsigned phase = timer_byte(IO_T0_DIV);
        timer_pulse(i * 32);
        CHECK_EQ("sleep count", timer_half(IO_SLEEP_CTR), i);
        CHECK_EQ("skip sleep pulses 1,2,3 only", timer_byte(IO_T0_DIV),
                 phase - (i == 4));
    }
    CHECK_EQ("125 usable pulses", timer_half(IO_T0_VAL), 3);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, 0x1234);
    CHECK_EQ("DEST high byte", timer_byte(IO_T0_DEST), 0x12);
    CHECK_EQ("DEST low byte", timer_byte(IO_T0_DEST + 1), 0x34);
    mad2_timers_tick(&g_m, NULL, 13000000u);
    CHECK_EQ("sleep rate after one second", timer_half(IO_SLEEP_CTR), 1057);
    CHECK_EQ("T0 rate after one second", timer_half(IO_T0_VAL), 1033);
    CHECK_EQ("T0 high byte", timer_byte(IO_T0_VAL), 4);
    CHECK_EQ("T0 low byte", timer_byte(IO_T0_VAL + 1), 9);

    test_divider_transfer(0, 1);
    test_divider_transfer(1, 2);
    test_divider_transfer(7, 8);
    test_divider_transfer(31, 33);   // sleep transition into 5
    test_divider_transfer(255, 262); // six suppressed pulses

    fixture();
    g_m.int_ctrl = 0;
    mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_MASK, 1, 0xff);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, 1);
    timer_pulse(33);
    CHECK_EQ("count reached target", timer_half(IO_T0_VAL), 1);
    CHECK_EQ("compare precedes FIQ4", timer_byte(IO_FIQ_ACT) & 16, 0);
    timer_pulse(34);
    CHECK_EQ("real pending FIQ4 while masked", timer_byte(IO_FIQ_ACT) & 16, 16);
    CHECK_EQ("mask gates delivery", mad2_fiq_poll(&g_m), -1);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_MASK, 1, 0xef);
    CHECK_EQ("unmask exposes pending FIQ4", mad2_fiq_poll(&g_m), 4);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, 1);
    CHECK_EQ("same DEST clears FIQ4", timer_byte(IO_FIQ_ACT) & 16, 0);
    timer_pulse(40);
    CHECK_EQ("continuous equality stays quiet", timer_byte(IO_FIQ_ACT) & 16, 0);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, 0);
    timer_pulse(41);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, 1);
    timer_pulse(42);
    CHECK_EQ("low sample rearms equality", mad2_fiq_poll(&g_m), 4);
    timer_pulse(67);
    CHECK_EQ("FIQ4 retained after passing target", mad2_fiq_poll(&g_m), 4);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_ACT, 1, 16);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, 2);
    timer_pulse(70);
    CHECK_EQ("real W1C and same-pulse equality miss", mad2_fiq_poll(&g_m), -1);
    timer_pulse(100);
    CHECK_EQ("T0 advanced after missed equality", timer_half(IO_T0_VAL), 3);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_ACT, 1, 16);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, 3);
    timer_pulse(101);
    CHECK_EQ("redundant W1C does not block", mad2_fiq_poll(&g_m), 4);
}

// IRQ4 is the DSP mailbox doorbell (handler 0x2BCEF0), NOT Timer0 — Timer0
// expiry drives the OS scheduler tick on FIQ4 (Blacksphere section 8). A Timer0
// reprogram must therefore not wipe a pending doorbell: the 6110 stall lost
// HINT edges 25/26 exactly this way (T0_DEST writes at rtc ~79.848M cleared
// bit4 with no handler run, mailbox never cleared, MDI parked after #26).
static void test_t0_reprogram_preserves_irq4(void) {
    printf("[irq] Timer0 reprogram preserves pending DSP doorbell IRQ4\n");
    fixture();
    g_m.irq_pending = 0;
    mad2_raise_irq(&g_m, 4);   // simulated DSP HINT doorbell
    CHECK("doorbell pending", (g_m.irq_pending & 0x10u) != 0);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x12, 2, 0x1234);   // T0_DEST reprogram
    CHECK("T0_DEST write keeps pending doorbell", (g_m.irq_pending & 0x10u) != 0);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x12 + 1, 1, 0x56); // low-byte write too
    CHECK("T0_DEST+1 write keeps pending doorbell", (g_m.irq_pending & 0x10u) != 0);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x09, 1, 0x10);     // handler ack clears it
    CHECK("IRQ_ACT handler ack clears doorbell", (g_m.irq_pending & 0x10u) == 0);
}

static void test_t0_destination_match(void) {
    printf("[fiq] Timer0 records only real destination matches\n");
    fixture();
    const uint32_t dest = 100;
    /* 25 groups of 125 usable pulses plus 75. The last 75 span
     * 77 raw pulses. FIQL.4 is sampled one pulse after the match. */
    const uint32_t due = (25u * 128u + 77u + 1u) * 384u;
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, dest);
    mad2_timers_tick(&g_m, NULL, due - 1u);
    CHECK_EQ("no match before compare", g_m.timer0_matches, 0);
    CHECK_EQ("no FIQ4 before compare", g_m.fiq_pending & 0x10u, 0);
    mad2_timers_tick(&g_m, NULL, due);
    CHECK_EQ("one match at compare", g_m.timer0_matches, 1);
    CHECK_EQ("compare raises FIQ4", g_m.fiq_pending & 0x10u, 0x10u);
    mad2_timers_tick(&g_m, NULL, due + 1u);
    CHECK_EQ("no duplicate match on next cycle", g_m.timer0_matches, 1);
}
