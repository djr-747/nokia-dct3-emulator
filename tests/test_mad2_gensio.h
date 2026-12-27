/* M7.read. Timestamps come from the Thumb replay of the recorded
 * programs. Do not make a status load itself move the serial clock. */
static void test_gensio(void)
{
    const char *ids[] = {"8210-r5-sharp", "8210-r6-intel", "6110-r4-intel"};
    for (unsigned i = 0; i < 3; ++i) {
        const bool early = i == 2;
        const unsigned cfg = MMIO_BASE + (early ? 0x28 : 0x2d);
        const unsigned tx = MMIO_BASE + (early ? 0x2a : 0x2c);
        const unsigned rx = MMIO_BASE + (early ? 0x2d : 0x6c);
        const unsigned sr = MMIO_BASE + (early ? 0x29 : 0x6d);
        const Dct3BoardRequest request = { .id = ids[i] };
        ModelProfile fit;
        const char *error = dct3_board_resolve(model_by_name(early ? "6110" : "8210"),
                                                &request, &fit);
        CHECK("resolve M7 handset", !error);
        if (error) continue;
        fixture();
        mad2_init(&g_m, &fit);
        g_tm.dsp_selected = machine_select_dsp(&fit);
        g_m.mem = g_mem;
        g_m.mem_mask = TEST_RAM_SIZE - 1u;
        for (unsigned n = 0; n < 4; ++n)
            g_mem[DCT3_BUSC + n] = (uint8_t)(fit.board.product->busc >> (24 - n * 8));
        CHECK_EQ("idle flags", mad2_read(&g_tm, 0, sr, 1, 0xff), 3);
        mad2_write(&g_tm, 0, cfg, 1, 0x25);
        CHECK_EQ("idle after config", mad2_read(&g_tm, 0, sr, 1, 0), 3);
        mad2_write(&g_tm, 0x2240, tx, 1, 0x1c);
        for (unsigned j = 0; j < 20; ++j)
            CHECK_EQ("polls without a clock", mad2_read(&g_tm, 0, sr, 1, 0), 0x11);
        CHECK_EQ("no stale ready bit", mad2_read(&g_tm, 0, rx, 1, 0xcc), 0);
        CHECK_EQ("no early chip read", g_m.ccont.reads, 0);
        const uint32_t clocks[] = {4, 9, 14, 58, 85, 112, 139, 166, 193, 220};
        const uint32_t slow[] = {8, 17, 26, 147, 219};
        for (unsigned j = 0; j < (early ? 5u : 10u); ++j) {
            mad2_timers_tick(&g_m, NULL, early ? slow[j] : clocks[j]);
            unsigned expected = early ? (j < 3 ? 0x11 : j == 3 ? 0x21 : 0x35)
                                      : (j < 5 ? 0x11 : j < 9 ? 0x21 : 0x07);
            CHECK_EQ("recorded serial phase", mad2_read(&g_tm, 0, sr, 1, 0), expected);
        }
        CHECK_EQ("byte completed without RX access", g_m.ccont.reads, 1);
        CHECK_EQ("request retained its issuing PC", g_m.gensio.command_pc, 0x2240);
        mad2_timers_tick(&g_m, NULL, 60000);
        CHECK_EQ("RX holds until read", mad2_read(&g_tm, 0, sr, 1, 0), early ? 0x35 : 7);
        CHECK_EQ("cold CCONT register 3", mad2_read(&g_tm, 0, rx, 1, 0), 0xb0);
        mad2_timers_tick(&g_m, NULL, 60000 + (early ? 9 : 5));
        CHECK_EQ("first status after read", mad2_read(&g_tm, 0, sr, 1, 0), early ? 0x31 : 3);
        mad2_timers_tick(&g_m, NULL, 60000 + (early ? 18 : 10));
        CHECK_EQ("second status after read", mad2_read(&g_tm, 0, sr, 1, 0), 3);
        (void)mad2_read(&g_tm, 0, rx, 1, 0);
        CHECK_EQ("consumed once", g_m.ccont.reads, 1);

        /* An entire transaction can pass between polls. The latch
         * must hold the byte captured when the transfer ended. */
        g_m.ccont.regs[4] = 0xa5;
        mad2_write(&g_tm, 0, tx, 1, 0x24);
        mad2_timers_tick(&g_m, NULL, 70000);
        g_m.ccont.regs[4] = 0x96;
        CHECK_EQ("unpolled response", mad2_read(&g_tm, 0, rx, 1, 0), 0xa5);
        CHECK_EQ("two completed reads", g_m.ccont.reads, 2);
        mad2_timers_tick(&g_m, NULL, 71000);
        mad2_write(&g_tm, 0, tx, 1, 8);
        mad2_write(&g_tm, 0, tx, 1, 0x04);
        CHECK_EQ("write data is not a read command", mad2_read(&g_tm, 0, sr, 1, 0), 3);
        CHECK_EQ("write reached register", g_m.ccont.regs[1], 4);

        mad2_write(&g_tm, 0, tx, 1, 0x1c);
        mad2_write(&g_tm, 0, cfg, 1, 0x22);
        mad2_timers_tick(&g_m, NULL, 73000);
        CHECK_EQ("reconfigured port is idle", mad2_read(&g_tm, 0, sr, 1, 0), 3);
        CHECK_EQ("cancelled byte did not complete", g_m.ccont.reads, 2);
        mad2_write(&g_tm, 0, tx, 1, 0x24);
        CHECK("22h read ready", mad2_read(&g_tm, 0, sr, 1, 0) & 4);
        CHECK_EQ("22h still reads data", mad2_read(&g_tm, 0, rx, 1, 0), 0x96);
        CHECK_EQ("22h receive consumed", mad2_read(&g_tm, 0, sr, 1, 0) & 4, 0);
        /* The converter and the serial receiver are separate latches.
         * Change the input during the first of two timed transfers. */
        mad2_set_battery_adc(&g_m, 0x25a);
        mad2_write(&g_tm, 0, cfg, 1, 0x25);
        mad2_write(&g_tm, 0, tx, 1, 0);
        mad2_write(&g_tm, 0, tx, 1, 0x28);
        mad2_write(&g_tm, 0, tx, 1, 0x14);
        mad2_timers_tick(&g_m, NULL, 73150);
        CHECK_EQ("ADC byte still on the wire", g_m.gensio.status, GENSIO_RX);
        mad2_set_battery_adc(&g_m, 0x19b);
        mad2_timers_tick(&g_m, NULL, 73250);
        CHECK_EQ("sampled low byte", mad2_read(&g_tm, 0, rx, 1, 0), 0x5a);
        mad2_timers_tick(&g_m, NULL, 73270);
        mad2_write(&g_tm, 0, tx, 1, 0x1c);
        mad2_timers_tick(&g_m, NULL, 73500);
        CHECK_EQ("sampled high bits and revision", mad2_read(&g_tm, 0, rx, 1, 0), 0xb2);

        g_mem[DCT3_BUSC] ^= 1;
        mad2_write(&g_tm, 0, cfg, 1, 0x25);
        mad2_write(&g_tm, 0, tx, 1, 0x24);
        CHECK("unmeasured BusC has no timed wait", mad2_read(&g_tm, 0, sr, 1, 0) & 4);
        CHECK_EQ("no unmeasured deadline", g_m.gensio.deadline, 0);
        g_mem[DCT3_BUSC] ^= 1;
        Dct3BusTiming bus = *fit.board.timing;
        bus.gensio25 = 0;
        fit.board.timing = &bus;
        mad2_write(&g_tm, 0, cfg, 1, 0x25);
        mad2_write(&g_tm, 0, tx, 1, 0x24);
        CHECK_EQ("memory calibration alone gives no serial delay", g_m.gensio.deadline, 0);
        fixture();
    }

    /* The EEPROM pins do not select the earlier GENSIO. */
    const ModelProfile *hybrid = model_by_name("3210");
    mad2_init(&g_m, hybrid);
    g_tm.dsp_selected = machine_select_dsp(hybrid);
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;
    CHECK_EQ("3210 29h is not serial status",
             mad2_read(&g_tm, 0, MMIO_BASE + 0x29, 1, 0xa0), 0xa0);
    CHECK_EQ("3210 idle status at 6Dh",
             mad2_read(&g_tm, 0, MMIO_BASE + 0x6d, 1, 0), 3);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x2d, 1, 0x25);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x2c, 1, 0x1c);
    CHECK_EQ("uncalibrated 25h still fills latch",
             mad2_read(&g_tm, 0, MMIO_BASE + 0x6d, 1, 0), 7);
    fixture();
}
