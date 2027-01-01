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

/* M3.carry and M3.sleepedge. The caller presents a timestamp at
 * the first byte. Observe both sides of the boundary without ticking
 * the rest of the machine as a side effect of the read. */
static void counter_edge(unsigned port, unsigned edge, uint16_t before, uint16_t after)
{
    mad2_timers_tick(&g_m, NULL, edge - 3);
    CHECK_EQ("both bytes before transition", timer_half(port), before);
    for (unsigned gap = 2; gap; --gap) {
        mad2_timers_tick(&g_m, NULL, edge - gap);
        CHECK_EQ("old high and new low", timer_half(port),
                 (before & 0xff00u) | (after & 0xffu));
        CHECK_EQ("byte load remains at current time", timer_byte(port + 1), before & 0xffu);
        CHECK_EQ("no speculative clock advance", g_m.rtc_mono, edge - gap);
        if (before == 0xffff)
            CHECK_EQ("read crossing wrap cannot raise FIQ4", g_m.fiq_pending & 16, 0);
        g_mem[DCT3_BUSC + 2] ^= 1;
        CHECK_EQ("other BusC has no split sample", timer_half(port), before);
        g_mem[DCT3_BUSC + 2] ^= 1;
    }
    for (unsigned i = 0; i < 4; ++i) {
        mad2_timers_tick(&g_m, NULL, edge + 9 * i);
        CHECK_EQ("following reads agree", timer_half(port), after);
    }
}

static void test_master_delivery(void)
{
    const uint32_t ctrl = MMIO_BASE + IO_INT_CTRL;
    uint32_t now = g_m.rtc_last_cyc;
    g_m.fiq_mask = 0xef;
    mad2_write(&g_tm, 0, ctrl, 1, 0x4a);
    mad2_raise_fiq(&g_m, 4);
    mad2_write(&g_tm, 0, ctrl, 1, 0x49);
    mad2_timers_tick(&g_m, NULL, now += 4);
    CHECK_EQ("master reads open before FIQ delivery", timer_byte(IO_INT_CTRL), 0x49);
    CHECK_EQ("no FIQ at end of master store", mad2_fiq_poll(&g_m), -1);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_ACT, 1, 16);
    mad2_timers_tick(&g_m, NULL, now += 4);
    CHECK_EQ("W1C during propagation", mad2_fiq_poll(&g_m), -1);
    mad2_raise_fiq(&g_m, 4);
    CHECK_EQ("open gate passes new source", mad2_fiq_poll(&g_m), 4);
    mad2_write(&g_tm, 0, ctrl, 1, 0x4a);
    mad2_write(&g_tm, 0, ctrl, 1, 0x49);
    mad2_timers_tick(&g_m, NULL, now += 4);
    mad2_write(&g_tm, 0, ctrl, 1, 0x4a);
    mad2_timers_tick(&g_m, NULL, now += 4);
    CHECK_EQ("a new disable cancels enable", g_m.fiq_enable_steps, 0);
    CHECK_EQ("pending FIQ stays blocked", mad2_fiq_poll(&g_m), -1);
    g_mem[DCT3_BUSC + 2] ^= 1;
    mad2_write(&g_tm, 0, ctrl, 1, 0x49);
    CHECK_EQ("unchanged timing at other BusC", mad2_fiq_poll(&g_m), 4);
    g_mem[DCT3_BUSC + 2] ^= 1;
    mad2_write(&g_tm, 0, ctrl, 1, 0x49);
    CHECK_EQ("no extra delay on redundant enable", mad2_fiq_poll(&g_m), 4);
}

static void test_counter_port(void)
{
    const char *names[] = {"8210-r6-intel", "8210-r5-sharp", "6110-r4-intel"};
    for (unsigned b = 0; b < sizeof names / sizeof names[0]; ++b) {
        fixture();
        const Dct3BoardRequest request = {.id = names[b]};
        ModelProfile fit;
        const char *err = dct3_board_resolve(dct3_board_model(request.id), &request, &fit);
        CHECK("timer board", !err && fit.board.timing);
        if (err || !fit.board.timing) continue;
        mad2_init(&g_m, &fit);
        g_tm.dsp_selected = machine_select_dsp(&fit);
        g_m.mem = g_mem;
        g_m.mem_mask = TEST_RAM_SIZE - 1u;
        for (unsigned i = 0; i < 4; ++i)
            g_mem[DCT3_BUSC + i] = (uint8_t)(fit.board.product->busc >> (24 - 8*i));
        mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DIV, 1, 0);
        /* Third pulse loads DIV=0. Thereafter each 128 raw pulses
         * deliver 125 divider clocks. Check an ordinary low-byte
         * increment and two carries, including a nonzero high byte. */
        counter_edge(IO_T0_VAL, 134 * 384, 0x007f, 0x0080);
        counter_edge(IO_T0_VAL, 265 * 384, 0x00ff, 0x0100);
        counter_edge(IO_T0_VAL, 527 * 384, 0x01ff, 0x0200);
        counter_edge(IO_SLEEP_CTR, 256 * 12288, 0x00ff, 0x0100);
        /* At the full wrap the preceding ffff is also DEST.
         * Pulse 67112 is usable pulse 65539, three after a full count. */
        counter_edge(IO_T0_VAL, 67112 * 384, 0xffff, 0);
        CHECK_EQ("FIQ4 latched at rollover", g_m.fiq_pending & 16, 16);
        counter_edge(IO_SLEEP_CTR, 32768u * 12288, 0x7fff, 0);
        CHECK_EQ("destination is static", timer_half(IO_T0_DEST), 0xffff);
        CHECK_EQ("sleep companion is static", timer_half(IO_SLEEP_CTR + 2), 0x7fff);

        /* M3.rearm2. A compare edge five clocks after dispatch
         * falls inside the store. The following pulse can match. */
        mad2_init(&g_m, &fit);
        g_m.mem = g_mem;
        g_m.mem_mask = TEST_RAM_SIZE - 1u;
        mad2_timers_tick(&g_m, NULL, 379);
        mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, 0);
        CHECK_EQ("no skip over pending write", mad2_next_event_cycle(&g_m, NULL), 379);
        CHECK_EQ("store completion forces a peripheral pass", g_m.peripherals.next, 379);
        CHECK_EQ("previous comparator still active", g_m.t0.dest, 0xffff);
        mad2_timers_tick(&g_m, NULL, 385);
        CHECK_EQ("new comparator latched", timer_half(IO_T0_DEST), 0);
        CHECK_EQ("no early match", g_m.t0.matches, 0);
        CHECK_EQ("no immediate FIQ4", g_m.fiq_pending & 16, 0);
        timer_pulse(2);
        CHECK_EQ("match on next pulse", g_m.fiq_pending & 16, 16);
        mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, 0);
        CHECK_EQ("ack waits for store", g_m.fiq_pending & 16, 16);
        mad2_timers_tick(&g_m, NULL, 774);
        CHECK_EQ("store acknowledges", g_m.fiq_pending & 16, 0);
        timer_pulse(3);
        CHECK_EQ("ack requires low sample", g_m.t0.matches, 1);
        mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST + 1, 1, 42);
        CHECK_EQ("direct byte write", timer_half(IO_T0_DEST), 42);
        /* This time the old value matches inside STRH. Count the
         * match before the completed store acknowledges FIQ4. */
        mad2_init(&g_m, &fit);
        g_m.mem = g_mem;
        g_m.mem_mask = TEST_RAM_SIZE - 1u;
        mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, 0);
        mad2_timers_tick(&g_m, NULL, 6);
        CHECK_EQ("first sample published on commit", g_m.peripherals.next, MAD2_PULSE);
        mad2_timers_tick(&g_m, NULL, 379);
        mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 2, 9);
        mad2_timers_tick(&g_m, NULL, 385);
        CHECK_EQ("old comparator sampled during STRH", g_m.t0.matches, 1);
        CHECK_EQ("destination transferred after match", g_m.t0.dest, 9);
        CHECK("completion acknowledges old match", !(g_m.fiq_pending & 16) && g_m.t0.wait_low);
        CHECK_EQ("low sample published after store", g_m.peripherals.next, 2u * MAD2_PULSE);
        timer_pulse(2);
        CHECK("low sample rearms new value", !g_m.t0.wait_low && g_m.t0.matches == 1);
        CHECK_EQ("next compare follows low sample", g_m.peripherals.next, g_m.t0.sample);
        test_master_delivery();
        fixture();
    }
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

static void test_timer0_wakes(void)
{
    fixture();
    mad2_timers_tick(&g_m, NULL, 7);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DIV, 1, 0);
    CHECK_EQ("divider write publishes transfer", g_m.peripherals.next, 3u * MAD2_PULSE);
    timer_pulse(2);
    CHECK_EQ("no early divider transfer", g_m.t0.divider, 31);
    timer_pulse(3);
    CHECK_EQ("divider at transfer", g_m.t0.divider, 0);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST, 1, 0);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_T0_DEST + 1, 1, 0);
    CHECK_EQ("direct byte publishes compare", g_m.peripherals.next, 4u * MAD2_PULSE);
    timer_pulse(4);
    CHECK_EQ("compare disarmed after match", g_m.t0.sample, UINT64_MAX);
    CHECK_EQ("latched compare no longer limits wait", g_m.peripherals.next, DCT3_ARM_HZ);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_ACT, 1, 16);
    CHECK_EQ("W1C publishes low sample", g_m.peripherals.next, 5u * MAD2_PULSE);
    timer_pulse(5);
    CHECK_EQ("low sample retires", g_m.t0.wait_low, 0);
    CHECK_EQ("next equality is beyond one second", g_m.peripherals.next, DCT3_ARM_HZ);
}

/* The board limit must drive the register pair, wake and diagnostic,
 * including a resume which spans more than one comparison. */
static void test_sleep_limit(void)
{
    ModelProfile board = *fixture();
    board.asic.sleep_top = 2047;
    mad2_init(&g_m, &board);
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;
    const uint64_t tick = 12288u, wrap = 2048u * tick;
    CHECK_EQ("configured sleep wake", g_m.sleep_next, wrap + tick);
    mad2_timers_tick(&g_m, NULL, wrap - 1u);
    CHECK_EQ("configured top", timer_half(IO_SLEEP_CTR + 2), 2047);
    CHECK_EQ("configured last count", timer_half(IO_SLEEP_CTR), 2047);
    mad2_timers_tick(&g_m, NULL, wrap);
    CHECK_EQ("short wrap", timer_half(IO_SLEEP_CTR), 0);
    CHECK_EQ("no early FIQ5", timer_byte(IO_FIQ_ACT) & 32u, 0);
    mad2_timers_tick(&g_m, NULL, wrap + tick);
    CHECK_EQ("FIQ5 at count one", timer_byte(IO_FIQ_ACT) & 32u, 32u);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_ACT, 1, 32u);
    CHECK_EQ("clear FIQ5", timer_byte(IO_FIQ_ACT) & 32u, 0);
    mad2_timers_tick(&g_m, NULL, 7 * wrap + 3 * tick);
    CHECK_EQ("late count", timer_half(IO_SLEEP_CTR), 3);
    CHECK_EQ("late FIQ5", timer_byte(IO_FIQ_ACT) & 32u, 32u);
    CHECK_EQ("next boundary", g_m.sleep_next, 8 * wrap + tick);
    CHECK_EQ("reported wakes", mad2_sleep_events(&board, g_m.rtc_mono), 7);
    fixture();
}

static void test_mad2_timer0(void) {
    test_sleep_limit();
    test_timer0_wakes();
    test_counter_port();
    /* Even at time zero a pending store restored from a snapshot
     * is a deadline. Use the same quiet clock state as the wait tests. */
    machine_init(&g_tm, model_by_name("3210"));
    g_tm.dsp_composition = DSP_COMPOSITION_C54X;
    g_tm.native_d2m.poll_enabled = 0;
    g_m.sim.present_seen = g_m.sim.present;
    (void)sim_next_wake(&g_m);
    CHECK("idle can batch", machine_wait_deadline(&g_tm) > 0);
    g_m.t0.dest_pending = 1;
    g_m.t0.next_dest = 7;
    CHECK_EQ("in-flight store cannot batch at cycle zero", machine_wait_deadline(&g_tm), 0);
    mad2_timers_tick(&g_m, NULL, 6);
    CHECK_EQ("commit restored store", g_m.t0.dest, 7);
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
    CHECK_EQ("no match before compare", g_m.t0.matches, 0);
    CHECK_EQ("no FIQ4 before compare", g_m.fiq_pending & 0x10u, 0);
    mad2_timers_tick(&g_m, NULL, due);
    CHECK_EQ("one match at compare", g_m.t0.matches, 1);
    CHECK_EQ("compare raises FIQ4", g_m.fiq_pending & 0x10u, 0x10u);
    mad2_timers_tick(&g_m, NULL, due + 1u);
    CHECK_EQ("no duplicate match on next cycle", g_m.t0.matches, 1);
}
