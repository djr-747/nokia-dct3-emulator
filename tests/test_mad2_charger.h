/* Charger circuits and their scheduler deadlines use the shared MAD2 device fixture. */

static void test_nhm5_charger(void)
{
    printf("[charger] NHM-5 PWM, current and protection\n");
    fixture();
    const uint32_t gensio = MMIO_BASE + IO_GENSIO_CCONT_W;
    const uint32_t genio = MMIO_BASE + 0x20;
    mad2_set_battery_adc(&g_m, 0x240);
    ccont_write_reg(0x0F, 0xF7);
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("ACP-8 adapter presents a nominal 6 V", g_m.ccont.adc[5], 0x174);
    CHECK_EQ("insertion asserts the charger interrupt", g_m.irq_pending & 4, 4);
    CHECK_EQ("connected charger above startup voltage waits for PWM", g_m.ccont.adc[7], 0);
    ccont_write_reg(0x0E, 8);

    mad2_write(&g_tm, 0, gensio, 1, 0);
    mad2_write(&g_tm, 0, gensio, 1, 0x80);
    mad2_write(&g_tm, 0, gensio, 1, 8);
    mad2_write(&g_tm, 0, gensio, 1, 0xFF);
    CHECK_EQ("full PWM closes CHAPS and feeds the current ADC", g_m.ccont.adc[7], 328);
    CHECK("current schedules a battery voltage rise", g_m.battery_deadline > g_m.rtc_mono);
    mad2_write(&g_tm, 0, gensio, 1, 0);
    mad2_write(&g_tm, 0, gensio, 1, 0xF8);
    CHECK_EQ("current ADC selector preserves PWM enable",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 328);
    mad2_write(&g_tm, 0, gensio, 1, 8);
    mad2_write(&g_tm, 0, gensio, 1, 0x7F);
    CHECK_EQ("half PWM supplies half the nominal current", g_m.ccont.adc[7], 163);

    g_mem[genio] = 1;
    mad2_write(&g_tm, 0, genio, 1, 1);
    CHECK_EQ("CCUT interrupts charging without unplugging", g_m.ccont.adc[7], 0);
    CHECK_EQ("CCUT disarms battery voltage rise", g_m.battery_deadline, 0);
    CHECK_EQ("CCUT leaves charger voltage measurable", g_m.ccont.adc[5], 0x174);
    g_mem[genio] = 0;
    mad2_write(&g_tm, 0, genio, 1, 0);
    CHECK_EQ("clearing CCUT resumes charging", g_m.ccont.adc[7], 163);

    mad2_set_battery_adc(&g_m, 0x2D0);
    CHECK_EQ("4.64 V trips the low limit", g_m.ccont.adc[7], 0);
    g_mem[genio] = 0x10;
    mad2_write(&g_tm, 0, genio, 1, 0x10);
    CHECK_EQ("raising CHARLIM leaves the protection latched", g_m.ccont.adc[7], 0);
    machine_set_charger_connected(&g_tm, false);
    CHECK_EQ("removal asserts the charger interrupt", g_m.irq_pending & 4, 4);
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("reconnect rearms CHAPS at the new voltage limit", g_m.ccont.adc[7], 163);
}

static void test_charger_pack_capacity(void)
{
    printf("[charger] pack capacity and board ADC calibration\n");
    fixture();
    ccont_write_reg(0, 0x80);
    ccont_write_reg(1, 0xFF);
    machine_set_charger_connected(&g_tm, true);
    const uint64_t bmc_interval = g_m.battery_deadline - g_m.rtc_mono;
    const uint16_t bmc_current = g_m.ccont.adc[7];

    machine_init(&g_tm, model_by_name("3610"));
    CHECK_EQ("3610 uses its calibrated BLB-2 BSI", g_m.ccont.adc[3], 0x2F9);
    CHECK_EQ("3610 latches the power-key cause", g_m.ccont.int_lines & 2u, 2u);
    ccont_write_reg(0, 0x80);
    ccont_write_reg(1, 0xFF);
    machine_set_charger_connected(&g_tm, true);
    const uint64_t blb_interval = g_m.battery_deadline - g_m.rtc_mono;
    CHECK_EQ("both packs receive the same current from the ACP-8", g_m.ccont.adc[7], bmc_current);
    CHECK("the 650 mAh pack reaches the next step in 650/900 of the time",
          blb_interval && blb_interval * 900u <= bmc_interval * 650u + 900u &&
          bmc_interval * 650u <= blb_interval * 900u + 900u);

    // NPM-5 pauses CHAPS with CCUT, then switches PWM off briefly later.
    // Neither pause should discard charge already delivered to the BLC-2.
    machine_init(&g_tm, model_by_name("5510"));
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;
    const uint32_t genio = MMIO_BASE + 0x20u;
    g_mem[genio] = 0x10;
    ccont_write_reg(0, 0x80);
    ccont_write_reg(1, 0xFF);
    machine_set_charger_connected(&g_tm, true);
    const uint16_t battery = g_m.ccont.adc[2];
    const uint64_t deadline = g_m.battery_deadline;
    const uint64_t interval = deadline - g_m.rtc_mono;
    CHECK("5510 charge schedules a voltage step", interval && g_m.ccont.adc[7] == 328);
    g_m.rtc_mono += interval / 4;
    g_mem[genio] = 0x11;
    mad2_write(&g_tm, 0, genio, 1, 0x11);
    CHECK_EQ("5510 CCUT pauses current", g_m.ccont.adc[7], 0);
    g_m.rtc_mono += interval;
    g_mem[genio] = 0x10;
    mad2_write(&g_tm, 0, genio, 1, 0x10);
    CHECK("5510 CCUT keeps the first quarter step", g_m.battery_deadline >= deadline + interval &&
          g_m.battery_deadline <= deadline + interval + 1);
    g_m.rtc_mono += interval / 4;
    ccont_write_reg(1, 0);
    mad2_service_charger(&g_m);
    g_m.rtc_mono += interval;
    ccont_write_reg(1, 0xFF);
    mad2_service_charger(&g_m);
    const uint64_t due = deadline + 2 * interval;
    CHECK("5510 PWM keeps both quarters", g_m.battery_deadline >= due && g_m.battery_deadline <= due + 2);
    g_m.rtc_mono = due - 1;
    mad2_service_charger(&g_m);
    CHECK_EQ("neither pause supplies current", g_m.ccont.adc[2], battery);
    g_m.rtc_mono = due + 2;
    mad2_service_charger(&g_m);
    CHECK_EQ("interrupted charge raises VBATT once", g_m.ccont.adc[2], battery + 1u);
}

static void test_genio_chaps_charger(void)
{
    printf("[charger] GenIO CHAPS with the NAM-2 BLD-3 pack\n");
    fixture();
    const ModelProfile *model = model_by_name("2100");
    machine_init(&g_tm, model);
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;
    const uint32_t genio = MMIO_BASE + 0x20u;
    const uint32_t direction = MMIO_BASE + 0x24u;
    const Dct3BatteryPack *pack = model_battery_pack(model->battery.pack);
    CHECK("2100 fits the 720 mAh BLD-3", pack && pack->capacity_mah == 720);
    CHECK_EQ("2100 cold start signals PWRONX", g_m.ccont.int_lines & 2u, 2u);

    ccont_write_reg(0, 0x80);
    ccont_write_reg(1, 0xFF);
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("direct CHAPS delivers full PWM current", g_m.ccont.adc[7], 328);

    g_mem[genio] = 0x11;
    mad2_write(&g_tm, 0, genio, 1, 0x11);
    CHECK_EQ("input pins leave CCUT and CHARLIM undriven", g_m.ccont.adc[7], 328);
    g_mem[direction] = 0x11;
    mad2_write(&g_tm, 0, direction, 1, 0x11);
    CHECK_EQ("direction change drives the latched CCUT level", g_m.ccont.adc[7], 0);
    CHECK_EQ("CCUT leaves the adapter voltage present", g_m.ccont.adc[5], 0x174);

    g_mem[genio] = 0x10;
    mad2_write(&g_tm, 0, genio, 1, 0x10);
    CHECK_EQ("releasing CCUT resumes current", g_m.ccont.adc[7], 328);
    mad2_set_battery_adc(&g_m, 0x2D0);
    CHECK_EQ("driven CHARLIM permits the higher voltage", g_m.ccont.adc[7], 328);
    g_mem[direction] = 0x01;
    mad2_write(&g_tm, 0, direction, 1, 0x01);
    CHECK_EQ("releasing CHARLIM trips the lower cutoff", g_m.ccont.adc[7], 0);
}

static void test_pcmio_chaps_charger(void)
{
    fixture();
    machine_init(&g_tm, model_by_name("6250"));
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;
    const uint32_t pcmio = MMIO_BASE + IO_PUP_PCMIO;
    g_mem[pcmio] = PUP_PCMIO_MASK;
    g_mem[MMIO_BASE + 0x20u] = 1; // Unrelated LCD/GenIO latch.
    machine_set_charger_connected(&g_tm, true);
    ccont_write_reg(0, 0x58);
    CHECK_EQ("unloaded ACP-8 voltage is visible to CCONT", ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 372);
    ccont_write_reg(1, 1);
    machine_charger_control_changed(&g_tm);
    ccont_write_reg(0, 0x58);
    CHECK_EQ("the 32 Hz carrier closes the switch", g_m.ccont.adc[7], 328);
    CHECK_EQ("loaded ACP-8 voltage follows the pack", ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 275);
    ccont_write_reg(0, 0x80);
    ccont_write_reg(1, 0xFF);
    machine_charger_control_changed(&g_tm);
    CHECK_EQ("MAD2WD1 uses CCONT PWM to charge", g_m.ccont.adc[7], 328);
    mad2_set_battery_adc(&g_m, 0x2D0);
    CHECK_EQ("PCMIO high permits the high limit", g_m.ccont.adc[7], 328);
    g_mem[pcmio] = 0;
    mad2_write(&g_tm, 0, pcmio, 1, 0);
    CHECK_EQ("PCMIO low trips the low voltage limit", g_m.ccont.adc[7], 0);
    CHECK_EQ("CHAPS cutoff retains the VCHAR reading", g_m.ccont.adc[5], 0x174);
    machine_set_charger_connected(&g_tm, false);
    mad2_set_battery_adc(&g_m, 0x260);
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("new insertion rearms CHAPS at normal voltage", g_m.ccont.adc[7], 328);
}

static void test_nse6_charger(void)
{
    printf("[charger] US8 direct PWM, CHARLIM and EEPROM isolation\n");
    fixture();
    machine_init(&g_tm, model_by_name("8810"));
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;

    const uint32_t genio = MMIO_BASE + 0x20;
    const uint32_t genout = MMIO_BASE + IO_PUP_GENOUT;
    const uint32_t gensio = MMIO_BASE + g_m.model->gensio.ccont_w;
    CHECK_EQ("US8 latches the PWRONX boot cause", g_m.ccont.int_lines & 2, 2);
    ccont_write_reg(0x0F, 0xF7);
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("US8 insertion raises CCONT INT3", g_m.irq_pending & 4, 4);
    CHECK_EQ("the BMP-1 waits for PWM at normal battery voltage", g_m.ccont.adc[7], 0);
    CHECK_EQ("ACP-7 nominal mean source voltage", g_m.ccont.adc[5], 0x1D7);
    ccont_write_reg(0, 0x58);
    CHECK_EQ("C103 holds unloaded VCHAR between rectified crests",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 672);
    g_m.rtc_mono = DCT3_ARM_HZ / 200u;
    ccont_write_reg(0, 0x58);
    CHECK_EQ("ACP-7 unloaded rectified crest",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 740);
    ccont_write_reg(0x0E, 8);

    mad2_write(&g_tm, 0, gensio, 1, 8);
    mad2_write(&g_tm, 0, gensio, 1, 0x41);
    CHECK_EQ("32 Hz PWM holds CHAPS loaded", g_m.ccont.adc[7], 182);
    ccont_write_reg(0, 0x58);
    mad2_write(&g_tm, 0, gensio, 1, 0);
    mad2_write(&g_tm, 0, gensio, 1, 0x80);
    mad2_write(&g_tm, 0, gensio, 1, 8);
    mad2_write(&g_tm, 0, gensio, 1, 0x80);
    CHECK_EQ("US8's 1 Hz PWM supplies half the current", g_m.ccont.adc[7], 91);
    g_m.rtc_mono = 9u * DCT3_ARM_HZ / 10u;
    CHECK_EQ("ACP-7 VCHAR conversion holds the loaded voltage across reads",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 0x108);
    ccont_write_reg(0, 0xD8);
    CHECK_EQ("VCHAR recovers to the charger envelope in the 1 Hz off interval",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 672);

    g_mem[genio] = 0x11;
    mad2_write(&g_tm, 0, genio, 1, 0x11);
    CHECK_EQ("EEPROM SDA high leaves CHAPS charging", g_m.ccont.adc[7], 91);

    mad2_set_battery_adc(&g_m, 0x2D0);
    CHECK_EQ("4.64 V trips US8's low limit with GENIO4 high", g_m.ccont.adc[7], 0);
    g_mem[genout] = 0x10;
    mad2_write(&g_tm, 0, genout, 1, 0x10);
    CHECK_EQ("raising CHARLIM while PWM stays high holds cutoff", g_m.ccont.adc[7], 0);
    mad2_write(&g_tm, 0, gensio, 1, 8);
    mad2_write(&g_tm, 0, gensio, 1, 0);
    CHECK_EQ("PWM low pauses charging with the adapter attached", g_m.ccont.adc[7], 0);
    mad2_write(&g_tm, 0, gensio, 1, 8);
    mad2_write(&g_tm, 0, gensio, 1, 0x80);
    CHECK_EQ("PWM can restart below the new US8 voltage limit", g_m.ccont.adc[7], 76);
    g_mem[genout] = 0;
    mad2_write(&g_tm, 0, genout, 1, 0);
    CHECK_EQ("lowering CHARLIM at the output latch trips cutoff", g_m.ccont.adc[7], 0);
    machine_set_charger_connected(&g_tm, false);
    CHECK_EQ("US8 removal raises CCONT INT3", g_m.irq_pending & 4, 4);
}

static void test_nse6_acp9(void)
{
    printf("[charger] US8 shared CHAPS and external ACP-9 PWM\n");
    fixture();
    machine_init(&g_tm, model_by_name("8810"));
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;

    const uint32_t gensio = MMIO_BASE + g_m.model->gensio.ccont_w;
    ccont_write_reg(0x0F, 0xF7);
    CHECK("ACP-9 attaches on the three-pole US8 jack", machine_connect_acp9(&g_tm));
    CHECK_EQ("ACP-9 insertion raises CCONT INT3 on US8", g_m.irq_pending & 4u, 4u);
    ccont_write_reg(0, 0x58);
    CHECK_EQ("idle US8 VCHAR sees the open-circuit ACP-9 output",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 521);

    mad2_write(&g_tm, 0, gensio, 1, 8);
    mad2_write(&g_tm, 0, gensio, 1, 65);
    CHECK_EQ("32 Hz holds CHAPS closed while the ACP-9 current-limits", g_m.ccont.adc[7], 423);
    ccont_write_reg(0, 0x58);
    CHECK_EQ("loaded US8 VCHAR follows the pack and the pass path drop",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 255);

    mad2_write(&g_tm, 0, gensio, 1, 8);
    mad2_write(&g_tm, 0, gensio, 1, 220);
    CHECK_EQ("external control reduces charge current with CHAPS still on", g_m.ccont.adc[7], 189);
    mad2_write(&g_tm, 0, gensio, 1, 8);
    mad2_write(&g_tm, 0, gensio, 1, 254);
    CHECK_EQ("external output below VBATT supplies no current", g_m.ccont.adc[7], 0);
    ccont_write_reg(0, 0x58);
    CHECK_EQ("the adapter remains connected at its low setpoint",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 200);
    CHECK("a low setpoint does not unplug the charger", g_m.ccont.charger_present);

    machine_set_charger_connected(&g_tm, false);
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("the standard shortcut restores the US8 ACP-7 supply", g_m.ccont.adc[5], 0x1D7);
    mad2_write(&g_tm, 0, gensio, 1, 8);
    mad2_write(&g_tm, 0, gensio, 1, 65);
    CHECK_EQ("the ACP-7 still delivers its rectified current", g_m.ccont.adc[7], 182);
}

static void test_nse8_charger(void)
{
    printf("[charger] NSE-8 switch, differential sense and cutoff\n");
    machine_init(&g_tm, model_by_name("3210"));
    const uint32_t pwm = MMIO_BASE + 0x31;
    const uint32_t cut = MMIO_BASE + 0x32;
    const uint16_t battery = g_m.ccont.adc[2];
    ccont_write_reg(0x0F, 0xF7);
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("PSCC detects the regulated adapter", g_m.ccont.adc[5], 0x171);
    CHECK_EQ("PSCC insertion asserts charger interrupt", g_m.irq_pending & 4, 4);
    CHECK_EQ("PSCC switch powers up open", g_m.ccont.adc[3], battery);

    mad2_write(&g_tm, 0, pwm, 1, 0);
    CHECK_EQ("closed PSCC develops 29 codes across R137", g_m.ccont.adc[3], battery + 29);
    ccont_write_reg(0, 0x18);
    CHECK_EQ("3210 channel one samples the routed battery input",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), battery);
    ccont_write_reg(0, 0x38);
    CHECK_EQ("BSI channel reads PSCC output", ccont_read_reg(2), (battery + 29) & 0xFFu);
    ccont_write_reg(0, 0x58);
    CHECK_EQ("VCHAR senses the loaded adapter voltage", ccont_read_reg(2), 176);
    ccont_write_reg(0, 0x08);
    CHECK_EQ("EAD remains independent of the battery", ccont_read_reg(2), 0xFF);

    const uint64_t deadline = g_m.battery_deadline;
    g_m.rtc_mono = deadline / 2;
    mad2_write(&g_tm, 0, pwm, 1, 2);
    CHECK_EQ("opening PWM removes the sense drop", g_m.ccont.adc[3], battery);
    CHECK_EQ("PWM off time accrues no charge", g_m.battery_deadline, 0);
    g_m.rtc_mono += 10000;
    mad2_write(&g_tm, 0, pwm, 1, 0);
    CHECK("PWM retains battery progress through off time",
          g_m.battery_deadline >= deadline + 10000 &&
          g_m.battery_deadline <= deadline + 10001);

    mad2_set_battery_adc(&g_m, 0x1F4);
    mad2_write(&g_tm, 0, pwm, 1, 2);
    CHECK_EQ("open switch still supplies startup current to a low pack", g_m.ccont.adc[3], 0x1F4 + 8);
    mad2_write(&g_tm, 0, cut, 1, 0x80);
    CHECK_EQ("CHARG_OFF also stops startup current", g_m.ccont.adc[3], 0x1F4);
    mad2_write(&g_tm, 0, cut, 1, 0);
    mad2_write(&g_tm, 0, pwm, 1, 0);
    mad2_set_battery_adc(&g_m, 737);
    CHECK_EQ("PSCC trips overvoltage above 3.46 V", g_m.ccont.adc[3], 737);
    mad2_set_battery_adc(&g_m, battery);
    CHECK_EQ("PSCC stays off as the battery voltage falls", g_m.ccont.adc[3], battery);
    machine_set_charger_connected(&g_tm, false);
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("unplug and replug resets the overvoltage latch", g_m.ccont.adc[3], battery + 29);
}

static void test_nse8_acp9(void)
{
    printf("[charger] NSE-8 external ACP-9 regulation and local PSCC switch\n");
    fixture();
    machine_init(&g_tm, model_by_name("3210"));
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;

    const uint32_t gensio = MMIO_BASE + g_m.model->gensio.ccont_w;
    const uint32_t pwm = MMIO_BASE + 0x31;
    const uint32_t cut = MMIO_BASE + 0x32;
    const uint16_t battery = g_m.ccont.adc[2];
    ccont_write_reg(0x0F, 0xF7);
    CHECK("ACP-9 attaches on the NSE-8 connector", machine_connect_acp9(&g_tm));
    CHECK_EQ("ACP-9 insertion raises CCONT INT3", g_m.irq_pending & 4u, 4u);
    ccont_write_reg(0, 0x58);
    CHECK_EQ("ACP-9 reads 8.4 V with CHARG_CTRL low",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 521);

    mad2_write(&g_tm, 0, gensio, 1, 8);
    mad2_write(&g_tm, 0, gensio, 1, 64);
    CHECK_EQ("changing PWM preserves the previous sample",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 521);
    ccont_write_reg(0, 0x58);
    CHECK_EQ("25% external PWM reduces VCHAR to 7.1 V",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 440);
    CHECK_EQ("external PWM alone draws no charging current", g_m.ccont.adc[3], battery);

    mad2_write(&g_tm, 0, pwm, 1, 0);
    CHECK_EQ("closing PSCC draws 800 mA through R137", g_m.ccont.adc[3], battery + 37);
    ccont_write_reg(0, 0x58);
    const uint16_t loaded = ((battery + 37u) * 4700u + 8065u) / 16131u;
    CHECK_EQ("PSCC samples the loaded adapter",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), loaded);
    mad2_write(&g_tm, 0, cut, 1, 0x80);
    CHECK_EQ("CHARGE_OFF interrupts ACP-9 charge", g_m.ccont.adc[3], battery);
    CHECK_EQ("CHARGE_OFF preserves the loaded sample",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), loaded);
    ccont_write_reg(0, 0x58);
    CHECK_EQ("CHARGE_OFF leaves 25% CHARG_CTRL active",
             ccont_read_reg(2) | ((ccont_read_reg(3) & 3u) << 8), 440);
    mad2_write(&g_tm, 0, cut, 1, 0);
    CHECK_EQ("releasing CHARGE_OFF resumes charge", g_m.ccont.adc[3], battery + 37);

    machine_set_charger_connected(&g_tm, false);
    CHECK_EQ("unplugging ACP-9 clears the current", g_m.ccont.adc[3], battery);
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("standard attachment restores ACP-8 current", g_m.ccont.adc[3], battery + 29);
    CHECK("ACP-9 cannot replace an attached ACP-8", !machine_connect_acp9(&g_tm));
    machine_set_charger_connected(&g_tm, false);
    CHECK("an unpowered PPH-1 still occupies both jacks",
          machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE) &&
          !machine_connect_acp9(&g_tm) && !g_m.ccont.charger_present);
}

static void test_battery_connectors(void)
{
    printf("[charger] battery connectors and vehicle supply inputs\n");
    for (int i = 0; i < model_count(); ++i) {
        const ModelProfile *model = model_at(i);
        const bool pscc = model->battery.charger_circuit == DCT3_CHARGER_PSCC_NSE8;
        machine_init(&g_tm, model);
        if (model->asic.ignition_mask) {
            const uint16_t supply = g_m.ccont.adc[2];
            CHECK("vehicle supply has no battery pack or charger",
                  !model_battery_pack(model->battery.pack) &&
                  model->battery.charger_circuit == DCT3_CHARGER_NONE && supply);
            machine_set_charger_connected(&g_tm, true);
            CHECK("vehicle charge inputs stay grounded", !g_m.ccont.charger_present &&
                  !g_m.ccont.adc[5] && !g_m.ccont.adc[7]);
            CHECK("ignition switch leaves supply connected",
                  machine_set_ignition(&g_tm, false) && g_m.ignition_off &&
                  g_m.ccont.adc[2] == supply && !g_m.power_off);
            CHECK("ignition on", machine_set_ignition(&g_tm, true) && !g_m.ignition_off);
            CHECK("dashboard dimmer", machine_set_dimmer(&g_tm, 40) &&
                  machine_dimmer(&g_tm) == 40 && !machine_set_dimmer(&g_tm, 101));
            continue;
        }
        CHECK(model->name, model_battery_pack(model->battery.pack) != NULL);
        CHECK("no vehicle controls", !machine_set_ignition(&g_tm, false) &&
              !machine_set_dimmer(&g_tm, 40));
        ccont_write_reg(0x0f, 0xf7);
        machine_start_on_charger(&g_tm);
        CHECK(model->name, (g_m.ccont.int_lines & 0x0eu) == 0x0cu && (g_m.irq_pending & 4u) &&
                           g_m.ccont.charger_present && !g_m.keypad.boot_power_hold);
        ccont_write_reg(0x0e, 8);
        CHECK_EQ("INT3 acknowledge leaves the cold-start source", g_m.ccont.int_lines & 0x0eu, 4u);
        ccont_write_reg(0x0e, 4);
        machine_set_charger_connected(&g_tm, false);
        CHECK(model->name, (g_m.ccont.int_lines & 0x0eu) == 8u && !g_m.ccont.charger_present);
        ccont_write_reg(0x0e, 8);
        machine_set_charger_connected(&g_tm, true);
        CHECK(model->name, (g_m.ccont.int_lines & 0x0eu) == 8u && g_m.ccont.charger_present);

        const uint16_t voltage = g_m.ccont.adc[2];
        const uint8_t sim = g_m.sim.present;
        mad2_ack_fiq(&g_m, 7);
        machine_remove_battery(&g_tm);
        CHECK(model->name, g_m.ccont.battery_removed && (g_m.fiq_pending & 0x80u) &&
                           g_m.sim.present == sim && !g_m.power_off);
        CHECK_EQ("open BSI or PSCC differential with no current", g_m.ccont.adc[3],
                 pscc ? voltage : 0x3ffu);
        CHECK_EQ("open connector draws no current", g_m.ccont.adc[7], 0u);
        const uint32_t cutoff = DCT3_ARM_HZ / 250u;
        CHECK_EQ("supply has a bounded hold-up", g_m.battery_deadline, cutoff);
        mad2_timers_tick(&g_m, NULL, cutoff - 1u);
        mad2_ack_fiq(&g_m, 7);
        machine_remove_battery(&g_tm);
        mad2_set_battery_adc(&g_m, 1);
        machine_set_charger_connected(&g_tm, false);
        machine_set_charger_connected(&g_tm, true);
        CHECK("adapter and host level changes cannot replace a missing pack",
              g_m.ccont.adc[2] == voltage && g_m.battery_deadline == cutoff &&
              !g_m.power_off && !(g_m.fiq_pending & 0x80u));
        mad2_timers_tick(&g_m, NULL, cutoff);
        CHECK("supply expires with the charger still connected", g_m.power_off &&
              !g_m.ccont.adc[2] && !g_m.battery_deadline && g_m.ccont.charger_present);
    }
}

// Restart the current path as the firmware would after a controller reset.
static void resume_test_charge(bool pscc)
{
    if (pscc) {
        mad2_write(&g_tm, 0, MMIO_BASE + 0x31, 1, 0);
    } else {
        ccont_write_reg(0, 0x80);
        ccont_write_reg(1, 0xff);
        machine_charger_control_changed(&g_tm);
    }
}

static void test_external_charge_reset(bool pscc)
{
    const ModelProfile *model = model_by_name(pscc ? "3210" : "5510");
    machine_init(&g_tm, model);
    if (!pscc) {
        CHECK("attach mono headset before reset",
              machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
        CHECK("hold hook across reset", machine_set_headset_hook(&g_tm, true));
    }
    machine_set_charger_connected(&g_tm, true);
    resume_test_charge(pscc);
    const uint16_t battery = g_m.ccont.adc[2];
    const uint64_t interval = g_m.battery_deadline - g_m.rtc_mono;
    CHECK("current flows before restart", interval > 0);
    g_m.rtc_mono += interval / 2;
    const uint64_t remaining = g_m.battery_deadline - g_m.rtc_mono;
    MachinePowerInputs saved = machine_save_power_inputs(&g_tm);
    mad2_init(&g_m, model);
    machine_restore_power_inputs(&g_tm, saved);
    if (!pscc)
        CHECK("reset retains headset and physical button",
              machine_audio_accessory(&g_tm) == DCT3_ACCESSORY_HEADSET &&
              (g_m.audio_accessory & MAD2_ACCESSORY_HOOK_PRESSED));
    CHECK("reset leaves charging switches open", !g_m.battery_deadline);
    // A second reset while the output is still off must retain partial charge.
    g_m.rtc_mono += interval;
    saved = machine_save_power_inputs(&g_tm);
    mad2_init(&g_m, model);
    machine_restore_power_inputs(&g_tm, saved);
    resume_test_charge(pscc);
    const uint64_t due = g_m.rtc_mono + remaining;
    CHECK("restarts retain the first half of the charge",
          g_m.battery_deadline >= due && g_m.battery_deadline <= due + 1);
    g_m.rtc_mono = due + 1;
    mad2_service_charger(&g_m);
    CHECK_EQ("one full interval charges one voltage step", g_m.ccont.adc[2], battery + 1u);
}

static void test_external_power_reset(void)
{
    printf("[charger] connected pack and supply persist across controller reset\n");
    test_external_charge_reset(false);
    test_external_charge_reset(true);
    const ModelProfile *model = model_by_name("3210");
    machine_init(&g_tm, model);
    mad2_set_battery_adc(&g_m, 610);
    CHECK("NSE-8 connects ACP-9", machine_connect_acp9(&g_tm));
    MachinePowerInputs saved = machine_save_power_inputs(&g_tm);
    mad2_init(&g_m, model);
    machine_restore_power_inputs(&g_tm, saved);
    CHECK("the same external supply survives reset", g_m.ccont.adc[2] == 610 &&
          g_m.ccont.adc[5] == 0x209 && ccont_charger_acp9_selected(&g_m.ccont));
    machine_remove_battery(&g_tm);
    mad2_timers_tick(&g_m, NULL, 121u);
    saved = machine_save_power_inputs(&g_tm);
    mad2_init(&g_m, model);
    machine_restore_power_inputs(&g_tm, saved);
    CHECK("a reset during removal keeps the remaining hold-up",
          g_m.ccont.battery_removed && g_m.battery_deadline == DCT3_ARM_HZ / 250u - 121u);

    model = model_by_name("5110");
    machine_init(&g_tm, model);
    CHECK("attach a passive HDC-9 before reset",
          machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
    saved = machine_save_power_inputs(&g_tm);
    mad2_init(&g_m, model);
    machine_restore_power_inputs(&g_tm, saved);
    CHECK("passive headset keeps EAD grounded without a new insertion edge",
          machine_audio_accessory(&g_tm) == DCT3_ACCESSORY_HEADSET &&
          !g_m.ccont.adc[0] && !(g_m.irq_pending & (1u << 6)));

    fixture();
    mad2_set_battery_adc(&g_m, 0x240);
    machine_set_charger_connected(&g_tm, true);
    ccont_write_reg(0, 0x80);
    ccont_write_reg(1, 0xff);
    machine_charger_control_changed(&g_tm);
    CHECK("current flowing before removal", g_m.ccont.adc[7] > 0);
    machine_remove_battery(&g_tm);
    CHECK("open-circuit protection stops full-duty charge",
          !g_m.ccont.adc[7] && g_m.ccont.adc[5] && g_m.battery_deadline == DCT3_ARM_HZ / 250u);
    mad2_init(&g_m, model_by_name("3310"));
    CHECK("cold initialization fits a new battery", !g_m.ccont.battery_removed &&
          !g_m.power_off && !g_m.battery_deadline);
}

static void test_charging_wait_deadline(void)
{
    printf("[charger] MCU wait batching stops at charger events\n");
    machine_init(&g_tm, model_by_name("3210"));
    g_tm.dsp_composition = DSP_COMPOSITION_C54X;
    g_tm.native_d2m.poll_enabled = 0;
    g_m.sim.present_seen = g_m.sim.present;
    (void)sim_next_wake(&g_m);
    const uint64_t idle_deadline = machine_wait_deadline(&g_tm);
    CHECK("unplugged idle admits wait batching", idle_deadline > g_m.rtc_mono);

    machine_set_charger_connected(&g_tm, true);
    ccont_write_reg(0x0E, 8);
    CHECK_EQ("a connected supply with charging paused admits batching",
             machine_wait_deadline(&g_tm), idle_deadline);

    const uint16_t battery = g_m.ccont.adc[2];
    mad2_write(&g_tm, 0, MMIO_BASE + 0x31, 1, 0);
    CHECK("PSCC charging schedules an update", g_m.battery_deadline > g_m.rtc_mono);
    const uint32_t rise = 12;
    g_m.battery_deadline = rise;
    CHECK_EQ("wait batching stops before the battery update", machine_wait_deadline(&g_tm), rise);
    mad2_advance_clock(&g_m, rise - 1);
    CHECK_EQ("clock-only wait preserves battery before its deadline", g_m.ccont.adc[2], battery);
    CHECK_EQ("the last cycle before the update has the same boundary",
             machine_wait_deadline(&g_tm), rise);
    mad2_timers_tick(&g_m, NULL, rise);
    CHECK_EQ("ordinary tick applies the battery update", g_m.ccont.adc[2], battery + 1u);

    g_m.ccont.adc[5] = 0;
    CHECK_EQ("a pending charger removal requires ordinary service", machine_wait_deadline(&g_tm), 0);
    mad2_timers_tick(&g_m, NULL, rise + 1);
    CHECK("ordinary tick latches INT3 on removal", g_m.ccont.int_lines & 8u);
}
