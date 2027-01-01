/* Accessory wiring and audio routes use the shared MAD2 device fixture. */

static int16_t observed_earpiece, observed_external;
static unsigned observed_outputs;

static void observe_codec_output(int16_t earpiece, int16_t external)
{
    observed_earpiece = earpiece;
    observed_external = external;
    ++observed_outputs;
}

static void check_codec_route(uint16_t control, uint16_t gain, uint16_t pdata, int16_t ear, int16_t ext)
{
    observed_outputs = 0;
    int16_t sample = emu_audio_cobba_output(&g_m, control, gain, pdata, INT16_MIN);
    CHECK_EQ("one observation per codec sample", observed_outputs, 1);
    CHECK_EQ("earpiece carries only its routed signal", observed_earpiece, ear);
    CHECK_EQ("accessory carries only its routed signal", observed_external, ext);
    CHECK_EQ("host plays one copy even with both outputs live", sample, ear ? ear : ext);
}

static void check_codec_output(uint16_t control, uint16_t pdata, int16_t ear, int16_t ext)
{
    check_codec_route(control, 0, pdata, ear, ext);
}

static void test_gm8b_audio(void)
{
    ModelProfile board = *model_by_name("5110");
    board.audio_connector = DCT3_AUDIO_CONNECTOR_GM8B;
    mad2_init(&g_m, &board);
    CHECK("fixed audio has no plug-in headset", !machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
    CHECK("fixed audio has no external kit", !machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE));
    CHECK("MIC0 before answer is disconnected", !emu_audio_cobba_mic_connected(&g_m, 0x602, 0x00f, 0));
    CHECK("hands-free MIC1", emu_audio_cobba_mic_connected(&g_m, 0x60e, 0x6a7, 0));
    CHECK("AH89 MIC2", emu_audio_cobba_mic_connected(&g_m, 0x60e, 0x968, 0));
    CHECK("MIC3 is open", !emu_audio_cobba_mic_connected(&g_m, 0x60e, 0xc00, 0));
    emu_set_codec_output_sink(&g_m, observe_codec_output);
    check_codec_route(0x602, 0x6a7, 0, 0, 0);
    check_codec_route(0x60e, 0x6a7, 0, 0, INT16_MIN);
    check_codec_route(0x60e, 0x00f, 0, 0, 0);
    check_codec_route(0x60e, 0x108, 0, INT16_MIN, 0);
    check_codec_route(0x60e, 0x968, 0, INT16_MIN, 0);
    check_codec_route(0x60e, 0x207, 0, 0, INT16_MIN);
    emu_set_codec_output_sink(&g_m, NULL);
}

static void test_empty_accessory_connector(void)
{
    static const char *const supported[] = {
        "5110", "5110i", "5130", "5190", "6110", "6130", "6150", "6190", "7110"
    };
    const uint32_t address = MMIO_BASE + IO_ACCESSORY;
    fixture();
    for (unsigned i = 0; i < sizeof supported / sizeof supported[0]; ++i) {
        const ModelProfile *model = model_by_name(supported[i]);
        CHECK("HookDet profile is available", model);
        if (!model)
            continue;
        mad2_init(&g_m, model);
        CHECK_EQ("empty connector pulls detector inputs high",
                 mad2_read(&g_tm, 0, address, 1, 0), 2u | model->asic.headdet_mask);
        CHECK_EQ("HookDet preserves other MMIO bits", mad2_read(&g_tm, 0, address, 1, 0x94u), 0x96u);
        CHECK_EQ("wide access retains backing", mad2_read(&g_tm, 0, address, 2, 0x9494u), 0x9494u);
    }
    ModelProfile unknown = *model_by_name("5210");
    unknown.audio_connector = DCT3_AUDIO_CONNECTOR_UNMODELED;
    mad2_init(&g_m, &unknown);
    CHECK_EQ("unmodeled accessory register retains its backing", mad2_read(&g_tm, 0, address, 1, 0x94u), 0x94u);
    CHECK_EQ("unmodeled board advertises no attachment interface",
             machine_audio_connector(&g_tm), DCT3_AUDIO_CONNECTOR_UNMODELED);
    CHECK("unknown board rejects handsfree attachment",
          !machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE));

    static const char *const connectors[] = {
        "5110", "5110i", "5130", "5190", "6110", "6130", "6150", "6190"
    };
    for (unsigned i = 0; i < sizeof connectors / sizeof connectors[0]; ++i) {
        mad2_init(&g_m, model_by_name(connectors[i]));
        g_m.irq_pending = 0;
        CHECK_EQ("board exposes the shared analog system connector",
                 machine_audio_connector(&g_tm), DCT3_AUDIO_CONNECTOR_NSE1_SYSTEM);
        CHECK("NSE-1 accepts HDC-9", machine_audio_accessory_supported(&g_tm, DCT3_ACCESSORY_HEADSET));
        CHECK("NSE-1 accepts HFU-1", machine_audio_accessory_supported(&g_tm, DCT3_ACCESSORY_HANDSFREE));
        CHECK("NSE-1 rejects invalid attachment", !machine_audio_accessory_supported(&g_tm, (Dct3AudioAccessory)255));
        emu_set_codec_output_sink(&g_m, observe_codec_output);
        check_codec_output(0x60a, 0, INT16_MIN, 0);
        check_codec_output(0x626, 0, 0, 0);
        CHECK("attach HDC-9", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
        check_codec_output(0x626, 0, 0, INT16_MIN);
        check_codec_output(0x60a, 0, INT16_MIN, 0);
        CHECK_EQ("headset sets HeadDet IRQ only", g_m.irq_pending, 1u << 6);
        CHECK_EQ("headset pulls EAD low", g_m.ccont.adc[0], 0);
        CHECK_EQ("released headset keeps HookDet high", mad2_read(&g_tm, 0, address, 1, 0x94), 0x96);

        g_m.irq_pending = 0;
        CHECK("press headset hook", machine_set_headset_hook(&g_tm, true));
        CHECK_EQ("hook press sets IRQ5 only", g_m.irq_pending, 1u << 5);
        CHECK_EQ("pressed hook pulls HookDet low", mad2_read(&g_tm, 0, address, 1, 0x96), 0x94);
        g_m.irq_pending = 0;
        CHECK("reattach same headset is idempotent", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
        CHECK_EQ("reattach does not change the hook", g_m.irq_pending, 0);
        CHECK("release headset hook", machine_set_headset_hook(&g_tm, false));
        CHECK_EQ("hook release sets IRQ5 only", g_m.irq_pending, 1u << 5);
        CHECK_EQ("released hook returns high", mad2_read(&g_tm, 0, address, 1, 0x94), 0x96);

        g_m.irq_pending = 0;
        CHECK("swap headphone for handsfree", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE));
        CHECK_EQ("swap changes both lines", g_m.irq_pending, (1u << 5) | (1u << 6));
        CHECK_EQ("handsfree keeps EAD open", g_m.ccont.adc[0], 0x3ff);
        CHECK_EQ("handsfree pulls HookDet low", mad2_read(&g_tm, 0, address, 1, 0x96), 0x94);
        CHECK("handsfree has no headset button", !machine_set_headset_hook(&g_tm, true));
        check_codec_output(0x606, 0, 0, INT16_MIN);
        check_codec_output(0x602, 0, 0, 0);
        emu_set_codec_output_sink(&g_m, NULL);

        g_m.irq_pending = 0;
        CHECK("remove handsfree", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_NONE));
        CHECK_EQ("handsfree removal sets HookDet IRQ", g_m.irq_pending, 1u << 5);
        CHECK_EQ("unplugged HookDet returns high", mad2_read(&g_tm, 0, address, 1, 0x94), 0x96);
    }

    mad2_init(&g_m, model_by_name("7110"));
    CHECK_EQ("7110 empty jack pulls both detector inputs high",
             mad2_read(&g_tm, 0, address, 1, 0x90), 0x96);
    CHECK("7110 internal earpiece can play with no accessory", emu_audio_cobba_speaker_connected(&g_m, 0x60b, 0));
    CHECK("7110 open HF connector has no speaker", !emu_audio_cobba_speaker_connected(&g_m, 0x606, 0));
    CHECK("7110 MIC2 follows handset bias", emu_audio_cobba_mic_connected(&g_m, 0x60b, 0x9c5, 0));
    CHECK("attach 7110 HDC-9", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
    CHECK_EQ("7110 headset pulls HeadDet low",
             mad2_read(&g_tm, 0, address, 1, 0x94), 0x92);
    CHECK("press 7110 HDC-9 hook", machine_set_headset_hook(&g_tm, true));
    CHECK_EQ("7110 pressed hook pulls both detector inputs low",
             mad2_read(&g_tm, 0, address, 1, 0x96), 0x90);
    CHECK("7110 HDC-9 plays on HF independently of the handsfree mute",
          emu_audio_cobba_speaker_connected(&g_m, 0x626, 0));
    CHECK("7110 HDC-9 hook leaves the biased XMIC connected to MIC3",
          emu_audio_cobba_mic_connected(&g_m, 0x626, 0xef9, 0));
    CHECK("7110 HDC-9 also reaches MIC1 through the same XMIC",
          emu_audio_cobba_mic_connected(&g_m, 0x626, 0x674, 0));
    CHECK("7110 HDC-9 has no signal with bias off",
          !emu_audio_cobba_mic_connected(&g_m, 0x606, 0xef9, 0));
    CHECK("attach 7110 HFU-1", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE));
    CHECK_EQ("7110 handsfree pulls HookDet low and leaves HeadDet high",
             mad2_read(&g_tm, 0, address, 1, 0x92), 0x94);
    CHECK("7110 PData2 low mutes the HFU-1 analog path",
          !emu_audio_cobba_speaker_connected(&g_m, 0x606, 0) &&
          !emu_audio_cobba_mic_connected(&g_m, 0x606, 0x674, 0));
    CHECK("7110 PData2 high unmutes the HFU-1 analog path",
          emu_audio_cobba_speaker_connected(&g_m, 0x606, NSE5_HFU1_UNMUTE) &&
          emu_audio_cobba_mic_connected(&g_m, 0x606, 0x674, NSE5_HFU1_UNMUTE));
    CHECK("detach 7110 HFU-1", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_NONE));
    CHECK_EQ("7110 detach restores both detector inputs",
             mad2_read(&g_tm, 0, address, 1, 0x90), 0x96);
}

static uint16_t fixture_cobba_audio_control(const void *ctx) {
    return ((const uint16_t *)ctx)[1];
}

static unsigned sample_accessory_ead(void) {
    const uint32_t write_port = MMIO_BASE + (g_m.model->gensio.ccont_w ?
        g_m.model->gensio.ccont_w : IO_GENSIO_CCONT_W);
    const uint32_t read_port = MMIO_BASE + (g_m.model->gensio.ccont_r ?
        g_m.model->gensio.ccont_r : IO_GENSIO_CCONT_R);
    mad2_write(&g_tm, 0, write_port, 1, 0);
    mad2_write(&g_tm, 0, write_port, 1, 0x08);
    mad2_write(&g_tm, 0, write_port, 1, (2 << 3) | 4);
    const uint32_t lo = mad2_read(&g_tm, 0, read_port, 1, 0);
    mad2_write(&g_tm, 0, write_port, 1, (3 << 3) | 4);
    const uint32_t hi = mad2_read(&g_tm, 0, read_port, 1, 0) & 3u;
    return (hi << 8) | lo;
}

static void test_nse5_accessory_adc(void)
{
    static const DspOps dsp = {
        .cobba_pdata = fixture_cobba_pdata,
        .cobba_audio_control = fixture_cobba_audio_control,
    };
    uint16_t codec[2] = { NSE5_HFU1_UNMUTE, 0 };
    mad2_init(&g_m, model_by_name("7110"));
    g_tm.dsp_selected = &dsp;
    g_m.dsp_backend = codec;

    CHECK_EQ("7110 open XMIC pulls EAD to full scale", sample_accessory_ead(), 0x3ff);
    CHECK("attach 7110 headset for ADC", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
    CHECK_EQ("7110 unloaded AUXOUT leaves the weak pull-up", sample_accessory_ead(), 104);
    codec[1] = COBBA_AUDIO_AUX_1V5;
    CHECK_EQ("7110 AUXOUT drives the headset bias", sample_accessory_ead(), 326);
    codec[1] = COBBA_AUDIO_AUX_2V1;
    CHECK_EQ("7110 higher AUXOUT produces a higher EAD reading", sample_accessory_ead(), 556);
    codec[0] = 0;
    CHECK_EQ("7110 PData2 clamps the loaded bias node", sample_accessory_ead(), 249);
    CHECK("attach 7110 handsfree for ADC", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE));
    CHECK_EQ("7110 PData2 clamps the unloaded bias node", sample_accessory_ead(), 443);
    codec[0] = NSE5_HFU1_UNMUTE;
    CHECK_EQ("7110 handsfree unmute restores the pull-up", sample_accessory_ead(), 0x3ff);

    g_m.dsp_backend = NULL;
}

static bool hfu2_expect_packet(const uint8_t *packet, size_t length)
{
    for (size_t i = 0; i < length; ++i) {
        g_m.rtc_mono = mbus_next_wake(&g_m.mbus);
        if (!g_m.rtc_mono || !mbus_tick(&g_m.mbus, g_m.rtc_mono, &g_m.fiq_pending, true) ||
            mbus_rx_pop(&g_m.mbus, &g_m.fiq_pending) != packet[i])
            return false;
    }
    return true;
}

static void hfu2_phone_send(const uint8_t *packet, size_t length)
{
    for (size_t i = 0; i < length; ++i) {
        mbus_tx_latch(&g_m.mbus, packet[i], g_m.rtc_mono, &g_m.fiq_pending);
        g_m.rtc_mono = mbus_next_wake(&g_m.mbus);
        mbus_tick(&g_m.mbus, g_m.rtc_mono, &g_m.fiq_pending, true);
    }
}

static void test_mad2wd1_connector(void)
{
    static const DspOps dsp = {
        .cobba_pdata = fixture_cobba_pdata,
        .cobba_audio_control = fixture_cobba_audio_control,
    };
    uint16_t codec[2] = { 0, COBBA_AUDIO_AUX_2V1 };
    fixture();
    mad2_init(&g_m, model_by_name("6210"));
    const Dct3BatteryPack *pack = model_battery_pack(g_m.model->battery.pack);
    CHECK("6210 fits the 900 mAh BLS-2N", pack && pack->capacity_mah == 900);
    CHECK_EQ("6210 cold boot latches its PWRONX input", g_m.ccont.int_lines & 2u, 2u);
    CHECK_EQ("6210 uses its BLS-2N calibration", g_m.ccont.adc[3], 0x208);
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;
    g_tm.dsp_selected = &dsp;
    g_m.dsp_backend = codec;
    const uint32_t detect = MMIO_BASE + IO_ACCESSORY;
    const uint32_t pd2 = MMIO_BASE + 0x33u;

    g_mem[pd2] = 1;
    CHECK_EQ("MAD2WD1 open jack leaves both detectors high", mad2_read(&g_tm, 0, detect, 1, 0), 6);
    CHECK("attach HDC-9P", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
    CHECK_EQ("HDC-9P XMIC pulls HeadDet low", mad2_read(&g_tm, 0, detect, 1, 0), 2);
    CHECK("HDC-9P hook loads XEAR", machine_set_headset_hook(&g_tm, true));
    CHECK_EQ("HDC-9P pressed pulls HookDet low", mad2_read(&g_tm, 0, detect, 1, 0), 0);
    CHECK("XMIC and XEAR edges latch their IRQs", (g_m.irq_pending & 0x60u) == 0x60u);
    CHECK_EQ("MAD2 PD2 high allows loaded AUXOUT on EAD", sample_accessory_ead(), 487);
    g_mem[pd2] = 0;
    codec[0] = NSE5_HFU1_UNMUTE;
    CHECK_EQ("COBBA PData2 cannot override MAD2 PD2", sample_accessory_ead(), 228);
    CHECK("attach the HFU-2", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE));
    CHECK_EQ("HFU-2 loads XEAR alone at rest", mad2_read(&g_tm, 0, detect, 1, 0), 4);
    machine_set_charger_connected(&g_tm, true);
    g_mem[pd2] = 1;
    CHECK("HFU-2 speaker waits for the MBUS command", !emu_audio_cobba_speaker_connected(&g_m, 0x606, 0));
    CHECK("HFU-2 schedules its MBUS wake on attachment", mbus_next_wake(&g_m.mbus) > g_m.rtc_mono);

    static const uint8_t wake[] = {0x1f, 0, 4, 0xd0, 0, 1, 4, 0, 0xce};
    static const uint8_t awake[] = {0x1f, 4, 0, 0xd0, 0, 1, 5, 2, 0xcd};
    static const uint8_t enable[] = {0x1f, 0, 4, 0x79, 0, 5, 2, 1, 1, 0x64, 0, 1, 0};
    static const uint8_t version[] = {0x1f, 0, 4, 0x79, 0, 0x12, 2, 1, 2, 6, 0, 'V', ' ',
                                      '0', '7', '.', '0', '0', '\n', 'H', 'F', 'U', '2', 0, 2, 0x49};
    static const uint8_t repeat[] = {0x1f, 0, 4, 0x79, 0, 5, 2, 1, 1, 0x64, 0, 3, 2};
    static const uint8_t ack_enable[] = {0x1f, 4, 0, 0x7f, 1, 0x65};
    static const uint8_t ack_version[] = {0x1f, 4, 0, 0x7f, 2, 0x66};
    static const uint8_t ignition_on[] = {0x1f, 0, 4, 0x79, 0, 5, 2, 1, 1, 0x63, 0, 5, 3};
    static const uint8_t lifted[] = {0x1f, 0, 4, 0x79, 0, 5, 2, 1, 1, 0x23, 0, 6, 0x40};
    static const uint8_t on_hook[] = {0x1f, 0, 4, 0x79, 0, 5, 2, 1, 1, 0x63, 0, 7, 1};
    static const uint8_t ignition_off[] = {0x1f, 0, 4, 0x79, 0, 5, 2, 1, 1, 0x61, 0, 8, 0x0c};
    static const uint8_t ack_on[] = {0x1f, 4, 0, 0x7f, 5, 0x61};
    static const uint8_t ack_lift[] = {0x1f, 4, 0, 0x7f, 6, 0x62};
    static const uint8_t ack_hook[] = {0x1f, 4, 0, 0x7f, 7, 0x63};
    static const uint8_t ack_off[] = {0x1f, 4, 0, 0x7f, 8, 0x6c};
    mbus_ctrl_write(&g_m.mbus, 0x40, &g_m.fiq_pending);
    CHECK("HFU-2 sends its captured wake frame", hfu2_expect_packet(wake, sizeof wake));
    hfu2_phone_send(awake, sizeof awake);
    CHECK("HFU-2 sends the captured enable", hfu2_expect_packet(enable, sizeof enable));
    hfu2_phone_send(ack_enable, sizeof ack_enable);
    CHECK("HFU-2 identifies as version 07.00", hfu2_expect_packet(version, sizeof version));
    hfu2_phone_send(ack_version, sizeof ack_version);
    CHECK("HFU-2 repeats its enable to finish startup", hfu2_expect_packet(repeat, sizeof repeat));

    CHECK("HFU-2 ignition input is available", machine_toggle_hfu2_input(&g_tm, MBUS_HFU2_IGNITION));
    CHECK("HFU-2 reports ignition on", hfu2_expect_packet(ignition_on, sizeof ignition_on));
    CHECK("HFU-2 repeats the same status on an ACK timeout", hfu2_expect_packet(ignition_on, sizeof ignition_on));
    CHECK("HFU-2 accepts a hook change while waiting for the ACK",
          machine_toggle_hfu2_input(&g_tm, MBUS_HFU2_HANDSET_LIFTED));
    hfu2_phone_send(ack_on, sizeof ack_on);
    CHECK("HFU-2 reports off-hook with ignition still on", hfu2_expect_packet(lifted, sizeof lifted));
    hfu2_phone_send(ack_lift, sizeof ack_lift);
    CHECK("HFU-2 ACK cancels its retry deadline", !mbus_next_wake(&g_m.mbus));
    CHECK("HFU-2 handset can be returned to its cradle",
          machine_toggle_hfu2_input(&g_tm, MBUS_HFU2_HANDSET_LIFTED));
    CHECK("HFU-2 reports on-hook", hfu2_expect_packet(on_hook, sizeof on_hook));
    hfu2_phone_send(ack_hook, sizeof ack_hook);
    CHECK("HFU-2 ignition can be switched off", machine_toggle_hfu2_input(&g_tm, MBUS_HFU2_IGNITION));
    CHECK("HFU-2 reports ignition off", hfu2_expect_packet(ignition_off, sizeof ignition_off));
    hfu2_phone_send(ack_off, sizeof ack_off);
    CHECK("HFU-2 ignition does not cut vehicle power", g_m.ccont.charger_present);

    static const uint8_t amplifier[] = {0x1f, 4, 0, 0x78, 0, 4, 1, 2, 0x0e, 3, 8, 0x61};
    hfu2_phone_send(amplifier, sizeof amplifier);
    CHECK("HFU-2 routes speaker on wire command and mic with PD2 high",
          emu_audio_cobba_speaker_connected(&g_m, 0x606, 0) &&
          emu_audio_cobba_mic_connected(&g_m, 0x606, 0x674, 0));
    CHECK("detach the HFU-2", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_NONE));
    CHECK("HFU-2 removal cancels the peer event and amp",
          !mbus_next_wake(&g_m.mbus) && !mbus_hfu2_speaker_on(&g_m.mbus));
    CHECK("HFU-2 inputs are unavailable with the kit detached",
          !machine_toggle_hfu2_input(&g_tm, MBUS_HFU2_IGNITION));
    CHECK("disconnected HFU-2 has no connection to retain", !machine_save_power_inputs(&g_tm).hfu2);
    CHECK("attach a powered kit before reset", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE));
    CHECK("switch on ignition before reset", machine_toggle_hfu2_input(&g_tm, MBUS_HFU2_IGNITION));
    const MachinePowerInputs connection = machine_save_power_inputs(&g_tm);
    mad2_init(&g_m, model_by_name("6210"));
    machine_restore_power_inputs(&g_tm, connection);
    CHECK("HFU-2 reset reconnects the physical kit with charger and ignition retained",
          machine_audio_accessory(&g_tm) == DCT3_ACCESSORY_HANDSFREE && g_m.ccont.charger_present &&
          mbus_next_wake(&g_m.mbus) && mbus_hfu2_inputs(&g_m.mbus) == MBUS_HFU2_IGNITION);
    static const uint8_t enable_ignition[] = {0x1f, 0, 4, 0x79, 0, 5, 2, 1, 1, 0x66, 0, 1, 2};
    static const uint8_t repeat_ignition[] = {0x1f, 0, 4, 0x79, 0, 5, 2, 1, 1, 0x66, 0, 3, 0};
    mbus_ctrl_write(&g_m.mbus, 0x40, &g_m.fiq_pending);
    CHECK("restored HFU-2 wakes the handset", hfu2_expect_packet(wake, sizeof wake));
    hfu2_phone_send(awake, sizeof awake);
    CHECK("startup announces retained ignition", hfu2_expect_packet(enable_ignition, sizeof enable_ignition));
    hfu2_phone_send(ack_enable, sizeof ack_enable);
    CHECK("restored HFU-2 sends its version", hfu2_expect_packet(version, sizeof version));
    hfu2_phone_send(ack_version, sizeof ack_version);
    CHECK("repeat enable includes ignition", hfu2_expect_packet(repeat_ignition, sizeof repeat_ignition));
    CHECK("startup leaves no spurious running ignition edge", !mbus_next_wake(&g_m.mbus));
    g_m.dsp_backend = NULL;
}

static void test_nse6_headset(void)
{
    static const DspOps dsp = { .cobba_audio_control = fixture_cobba_audio_control };
    uint16_t codec[2] = { 0, 0 };
    mad2_init(&g_m, model_by_name("8810"));
    if (!g_mem) g_mem = calloc(1, TEST_RAM_SIZE);
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;
    g_mem[MMIO_BASE + 0x24u] = 0;
    g_mem[MMIO_BASE + 0x20u] = 0;
    g_tm.dsp_selected = &dsp;
    g_m.dsp_backend = codec;
    const uint32_t detect = MMIO_BASE + IO_ACCESSORY;

    CHECK_EQ("8810 empty jack pulls both detectors high", mad2_read(&g_tm, 0, detect, 1, 0x90), 0x96);
    CHECK_EQ("8810 open jack reads the divided pull-up", sample_accessory_ead(), 921);
    CHECK("8810 jack has no analog handsfree option", !machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE));
    g_m.irq_pending = 0;
    CHECK("insert HDC-9 on the 8810", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
    CHECK_EQ("8810 headset insertion raises HeadDet IRQ", g_m.irq_pending, 1u << 6);
    CHECK_EQ("8810 headset loads HeadDet only", mad2_read(&g_tm, 0, detect, 1, 0x94), 0x92);
    CHECK_EQ("8810 unbiased headset loads XMIC", sample_accessory_ead(), 45);

    codec[1] = COBBA_AUDIO_AUX_1V5 | COBBA_AUDIO_HF;
    CHECK_EQ("8810 biased headset has a lower EAD reading than empty", sample_accessory_ead(), 269);
    g_m.irq_pending = 0;
    CHECK("press 8810 HDC-9 hook", machine_set_headset_hook(&g_tm, true));
    CHECK_EQ("8810 hook raises IRQ5", g_m.irq_pending, 1u << 5);
    CHECK_EQ("8810 hook pulls XEAR low", mad2_read(&g_tm, 0, detect, 1, 0x96), 0x90);
    CHECK_EQ("8810 hook does not change the XMIC load", sample_accessory_ead(), 269);
    CHECK("8810 HDC-9 uses HF and MIC3", emu_audio_cobba_speaker_connected(&g_m, codec[1], 0) &&
          emu_audio_cobba_mic_connected(&g_m, codec[1], 3u << 10, 0));
    CHECK("8810 headset jack leaves MIC1 disconnected", !emu_audio_cobba_mic_connected(&g_m, codec[1], 1u << 10, 0));
    CHECK("unplug 8810 HDC-9", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_NONE));
    CHECK_EQ("8810 open jack reads the unloaded AUXOUT", sample_accessory_ead(), 505);
    CHECK("8810 disconnected headset has no HF or MIC3 path", !emu_audio_cobba_speaker_connected(&g_m, codec[1], 0) &&
          !emu_audio_cobba_mic_connected(&g_m, codec[1], 3u << 10, 0));
    CHECK("8810 holds the handset microphone off with MICBIAS low",
          emu_audio_cobba_speaker_connected(&g_m, 0x60au, 0) &&
          !emu_audio_cobba_mic_connected(&g_m, 0x60au, 0x990u, 0));
    g_mem[MMIO_BASE + 0x24u] = 0x20;
    g_mem[MMIO_BASE + 0x20u] = 0x20;
    CHECK("8810 LCD reset GPIO leaves MICBIAS low",
          !emu_audio_cobba_mic_connected(&g_m, 0x60bu, 0x990u, 0));
    g_mem[MMIO_BASE + IO_PUP_GENOUT] = 0x20;
    CHECK("8810 MAD2 output powers MIC2 with COBBA MBIAS clear",
          emu_audio_cobba_mic_connected(&g_m, 0x60au, 0x990u, 0));
    CHECK("8810 inactive handset audio selects no microphone",
          !emu_audio_cobba_mic_connected(&g_m, 0x60au, 0x100u, 0));
    g_m.dsp_backend = NULL;
}

static void test_npm5_headset(void)
{
    static const DspOps dsp = { .cobba_audio_control = fixture_cobba_audio_control };
    uint16_t codec[2] = {0};
    machine_init(&g_tm, model_by_name("5510"));
    g_tm.dsp_selected = &dsp;
    g_m.dsp_backend = codec;
    const uint32_t detect = MMIO_BASE + IO_ACCESSORY;

    CHECK_EQ("5510 preserves unrelated CTSI inputs", mad2_read(&g_tm, 0, detect, 1, 0xff), 0xfb);
    CHECK("5510 accepts a mono HDC-5", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
    CHECK_EQ("5510 headset load asserts HeadDet", mad2_read(&g_tm, 0, detect, 1, 0), 6);
    CHECK_EQ("5510 headset attachment raises IRQ6", g_m.irq_pending, 1u << 6);
    CHECK_EQ("5510 unbiased microphone reads zero on EAD", sample_accessory_ead(), 0);
    g_m.irq_pending = 0;
    CHECK("5510 accepts button press with AUXOUT off", machine_set_headset_hook(&g_tm, true));
    CHECK_EQ("5510 button has no electrical edge without AUXOUT", g_m.irq_pending, 0);
    CHECK("5510 button release clears the physical press", machine_set_headset_hook(&g_tm, false));

    codec[1] = COBBA_AUDIO_AUX_2V1;
    CHECK_EQ("5510 headset under bias reads 1 V on EAD", sample_accessory_ead(), 682);
    CHECK("5510 HDC-5 call drives HF and biased MIC3",
          emu_audio_cobba_speaker_connected(&g_m, 0x626u, 0) &&
          emu_audio_cobba_mic_connected(&g_m, 0x626u, 0xed4u, 0));
    CHECK("5510 play without headset bias leaves XMIC off",
          !emu_audio_cobba_mic_connected(&g_m, 0x606u, 0xed4u, 0));
    CHECK("5510 closed codec selects neither speaker nor microphone",
          !emu_audio_cobba_speaker_connected(&g_m, 0x002u, 0) &&
          !emu_audio_cobba_mic_connected(&g_m, 0x002u, 0x10fu, 0));
    CHECK("5510 accepts button press with AUXOUT on", machine_set_headset_hook(&g_tm, true));
    CHECK_EQ("5510 pressed button pulls HookDet low", mad2_read(&g_tm, 0, detect, 1, 0), 4);
    CHECK_EQ("5510 button press raises IRQ5", g_m.irq_pending, 1u << 5);
    CHECK_EQ("5510 pressed button reads 0.85 V on EAD", sample_accessory_ead(), 580);
    g_m.irq_pending = 0;
    CHECK("5510 unplugs with button held", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_NONE));
    CHECK_EQ("5510 removal clears HeadDet and releases HookDet", mad2_read(&g_tm, 0, detect, 1, 0), 2);
    CHECK_EQ("5510 removal with button held reports both edges", g_m.irq_pending, (1u << 6) | (1u << 5));
    CHECK("5510 unplugging opens the HF and external mic circuits",
          !emu_audio_cobba_speaker_connected(&g_m, 0x626u, 0) &&
          !emu_audio_cobba_mic_connected(&g_m, 0x626u, 0xed4u, 0));
    CHECK("5510 handset call uses EAR and MBIAS on MIC2",
          emu_audio_cobba_speaker_connected(&g_m, 0x60bu, 0) &&
          emu_audio_cobba_mic_connected(&g_m, 0x60bu, 0x9b2u, 0));
    CHECK("5510 MIC2 needs handset microphone bias",
          !emu_audio_cobba_mic_connected(&g_m, 0x60au, 0x9b2u, 0));
    g_m.dsp_backend = NULL;
}

static void test_janette_accessory(void) {
    static const DspOps dsp = {
        .cobba_pdata = fixture_cobba_pdata,
        .cobba_audio_control = fixture_cobba_audio_control,
    };
    uint16_t codec[2] = { 0, 0 };
    machine_init(&g_tm, model_by_name("3210"));
    g_tm.dsp_selected = &dsp;
    g_m.dsp_backend = codec;
    const uint32_t detect = MMIO_BASE + 0x0E;

    CHECK_EQ("3210 empty jack keeps HeadDet low and HookDet high",
             mad2_read(&g_tm, 0, detect, 1, 0xFF), 0xFB);
    CHECK("handset call uses microphone bias", emu_audio_cobba_mic_connected(&g_m, 0x60bu, 0x9c5u, 0));
    CHECK("keypad output leaves the microphone off", !emu_audio_cobba_mic_connected(&g_m, 0x60au, 0x108u, 0));
    CHECK("handset call drives EAR", emu_audio_cobba_speaker_connected(&g_m, 0x60bu, 0));
    CHECK("empty HF connector has no speaker", !emu_audio_cobba_speaker_connected(&g_m, 0x607u, 0));
    g_m.irq_pending = 0;
    CHECK("attach HDC-5", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
    CHECK_EQ("HDC-5 insertion raises HeadDet edge", g_m.irq_pending, 1u << 6);
    CHECK_EQ("attached HDC-5 raises HeadDet", mad2_read(&g_tm, 0, detect, 1, 0), 6);
    CHECK_EQ("unbiased HDC-5 reads low on EAD", sample_accessory_ead(), 0);
    codec[1] = 0x0020u;
    CHECK_EQ("HDC-5 under AUXOUT bias reads 0.9 V on EAD", sample_accessory_ead(), 614);
    CHECK("HDC-5 call selects MIC3", emu_audio_cobba_mic_connected(&g_m, 0x626u, 0xec4u, 0));
    CHECK("HDC-5 without bias has no microphone", !emu_audio_cobba_mic_connected(&g_m, 0x606u, 0xec4u, 0));
    CHECK("HDC-5 uses HF without PPH-1 control", emu_audio_cobba_speaker_connected(&g_m, 0x626u, 0));
    g_m.irq_pending = 0;
    CHECK("press HDC-5 switch", machine_set_headset_hook(&g_tm, true));
    CHECK_EQ("pressed HDC-5 raises HookDet edge", g_m.irq_pending, 1u << 5);
    CHECK_EQ("pressed HDC-5 pulls HookDet low", mad2_read(&g_tm, 0, detect, 1, 0), 4);
    CHECK_EQ("pressed HDC-5 under bias reads 0.65 V on EAD", sample_accessory_ead(), 443);
    CHECK("unplug HDC-5", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_NONE));
    CHECK_EQ("the next conversion sees an open jack", sample_accessory_ead(), 0x3FF);

    codec[1] = 0;
    CHECK("attach PPH-1", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE));
    CHECK("PPH-1 lacks a hook button", !machine_set_headset_hook(&g_tm, true));
    CHECK_EQ("unpowered PPH-1 supplies no ID voltage", sample_accessory_ead(), 0);
    CHECK("unpowered PPH-1 cannot play", !emu_audio_cobba_speaker_connected(&g_m, 0x607u, 0x10u));
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("powered PPH-1 reads 1.30 V on EAD", sample_accessory_ead(), 887);
    CHECK("powered PPH-1 begins muted", !emu_audio_cobba_speaker_connected(&g_m, 0x607u, 0));
    CHECK("PData4 unmutes powered PPH-1", emu_audio_cobba_speaker_connected(&g_m, 0x607u, 0x10u));
    CHECK("PPH-1 without HFM-8 keeps MIC2", emu_audio_cobba_mic_connected(&g_m, 0x607u, 0xaf5u, 0x10));
    machine_pscc_control_changed(&g_tm, false, false);
    CHECK("PSCC charging offsets the EAD reading", sample_accessory_ead() < 846);
    machine_pscc_control_changed(&g_tm, false, true);
    CHECK_EQ("opening the PSCC switch restores the ID reading", sample_accessory_ead(), 887);
    codec[0] = 0x10;
    CHECK_EQ("PData4 grounds the PPH-1 ID line", sample_accessory_ead(), 0);
    g_m.dsp_backend = NULL;

    fixture();
    g_tm.dsp_selected = &dsp;
    g_m.dsp_backend = codec;
    codec[0] = codec[1] = 0;
    CHECK_EQ("3310 exposes the NHM-5 Janette circuit",
             machine_audio_connector(&g_tm), DCT3_AUDIO_CONNECTOR_NHM5_JANETTE);
    CHECK_EQ("3310 empty jack keeps only HookDet high", mad2_read(&g_tm, 0, detect, 1, 0), 2);
    CHECK_EQ("3310 empty unbiased jack reads ground at EAD", sample_accessory_ead(), 0);
    codec[1] = COBBA_AUDIO_AUX_1V5;
    CHECK_EQ("3310 empty jack divides 1.5 V bias at EAD", sample_accessory_ead(), 512);
    codec[1] = COBBA_AUDIO_AUX_2V1;
    CHECK_EQ("3310 empty jack divides 2.1 V bias at EAD", sample_accessory_ead(), 716);
    codec[0] = NHM5_AUXOUT_PULLDOWN;
    CHECK_EQ("3310 empty jack follows the AUXOUT pull-down", sample_accessory_ead(), 0);
    codec[0] = codec[1] = 0;
    CHECK("3310 on-hook audio never samples the mic", !emu_audio_cobba_mic_connected(&g_m, 0x60a, 0x108, 0));
    CHECK("3310 handset speech selects MIC2", emu_audio_cobba_mic_connected(&g_m, 0x60b, 0x9c5, 0x08));
    CHECK("3310 MBIAS alone cannot power MIC2", !emu_audio_cobba_mic_connected(&g_m, 0x60b, 0x9c5, 0));
    CHECK("3310 PData3 powers MIC2 independently", emu_audio_cobba_mic_connected(&g_m, 0x60a, 0x9c5, 0x08));
    CHECK("unplugged headset cannot feed MIC3", !emu_audio_cobba_mic_connected(&g_m, 0x626, 0xed4, 0));
    emu_set_codec_output_sink(&g_m, observe_codec_output);
    check_codec_output(0x602, 0, 0, 0); // PUP-only ringing.
    check_codec_output(0x626, 0, 0, 0); // Open jack.
    CHECK("insert HDC-5 on the 3310", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
    check_codec_output(0x626, 0, 0, INT16_MIN);
    check_codec_output(0x60b, 0, INT16_MIN, 0);
    check_codec_output(COBBA_AUDIO_EAR | COBBA_AUDIO_HF, 0, INT16_MIN, INT16_MIN);
    CHECK("3310 HDC-5 incoming speech selects MIC3", emu_audio_cobba_mic_connected(&g_m, 0x626, 0xed4, 0));
    CHECK("3310 ringing uses HF with the mic off",
          emu_audio_cobba_speaker_connected(&g_m, 0x626, 0) &&
          !emu_audio_cobba_mic_connected(&g_m, 0x626, 0x207, 0));
    CHECK_EQ("3310 HDC-5 starts unbiased", sample_accessory_ead(), 0);
    CHECK("press 3310 headset hook with no bias", machine_set_headset_hook(&g_tm, true));
    CHECK_EQ("unbiased HDC-5 switch leaves HookDet high", mad2_read(&g_tm, 0, detect, 1, 0), 6);
    CHECK("release 3310 headset hook", machine_set_headset_hook(&g_tm, false));
    codec[1] = 0x00A0;
    CHECK_EQ("3310 HDC-5 AUXOUT bias reaches EAD", sample_accessory_ead(), 614);
    codec[0] = 0x04;
    CHECK_EQ("PData2 pulls the 3310 AUXOUT low", sample_accessory_ead(), 0);
    g_mem[MMIO_BASE + 0x33] = 0x20;
    CHECK_EQ("3310 BUTTON_CTRL supplies bias independently", sample_accessory_ead(), 614);
    g_m.irq_pending = 0;
    CHECK("press 3310 headset hook with bias", machine_set_headset_hook(&g_tm, true));
    CHECK_EQ("3310 biased switch raises HookDet IRQ", g_m.irq_pending, 1u << 5);
    CHECK_EQ("3310 biased switch pulls HookDet low", mad2_read(&g_tm, 0, detect, 1, 0), 4);
    CHECK("the 3310 hook shorts the headset microphone", !emu_audio_cobba_mic_connected(&g_m, 0x626, 0xed4, 0));
    CHECK("insert PPH-1 on the 3310", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE));
    g_mem[MMIO_BASE + 0x33] = 0;
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("PData2 sinks the 3310 PPH-1 control line", sample_accessory_ead(), 0);
    CHECK("PData2 drives the powered 3310 PPH-1 speaker", emu_audio_cobba_speaker_connected(&g_m, 0x707, 0x04));
    CHECK("PData4 leaves the 3310 PPH-1 muted", !emu_audio_cobba_speaker_connected(&g_m, 0x707, 0x10));
    check_codec_output(0x707, 0x04, 0, INT16_MIN);
    check_codec_output(0x707, 0x10, 0, 0);
    machine_set_charger_connected(&g_tm, false);
    CHECK("3310 kit speaker needs power", !emu_audio_cobba_speaker_connected(&g_m, 0x707, 0x04));
    check_codec_output(0x707, 0x04, 0, 0);
    emu_set_codec_output_sink(&g_m, NULL);
    CHECK_EQ("detaching meters leaves playback intact", emu_audio_cobba_output(&g_m, 0x60b, 0, 0, 1337), 1337);
    CHECK_EQ("detached meter receives nothing", observed_outputs, 1);
    machine_set_charger_connected(&g_tm, true);
    codec[0] = 0x10;
    CHECK_EQ("PData4 is unwired on the 3310", sample_accessory_ead(), 888);
    CHECK("3310 bare kit supplies no MIC1 signal", !emu_audio_cobba_mic_connected(&g_m, 0x707, 0x6f5, 0x04));
    CHECK("insert PPH-1 with HFM-8 on the 3310",
          machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC));
    CHECK_EQ("powered HFM-8 kit has the distinct ID voltage", sample_accessory_ead(), 744);
    CHECK("HFM-8 supplies the selected MIC1 input", emu_audio_cobba_mic_connected(&g_m, 0x707, 0x6f5, 0x04));
    CHECK("HFM-8 kit uses the same HF speaker control", emu_audio_cobba_speaker_connected(&g_m, 0x707, 0x04));
    machine_set_charger_connected(&g_tm, false);
    CHECK("unpowered HFM-8 supplies no signal", !emu_audio_cobba_mic_connected(&g_m, 0x707, 0x6f5, 0x04));
    g_m.dsp_backend = NULL;
}

static void test_genio_janette_accessory(void)
{
    static const DspOps dsp = {
        .cobba_pdata = fixture_cobba_pdata,
        .cobba_audio_control = fixture_cobba_audio_control,
    };
    const uint32_t detect = MMIO_BASE + 0x0E;
    uint16_t codec[2] = {0, 0};

    fixture();
    machine_init(&g_tm, model_by_name("2100"));
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;
    g_tm.dsp_selected = &dsp;
    g_m.dsp_backend = codec;
    CHECK_EQ("2100 exposes the GenIO Janette circuit",
             machine_audio_connector(&g_tm), DCT3_AUDIO_CONNECTOR_GENIO_JANETTE);
    CHECK("2100 HDC-5 attaches", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
    CHECK_EQ("2100 attachment raises HeadDet", mad2_read(&g_tm, 0, detect, 1, 0), 6);
    CHECK_EQ("2100 unbiased HDC-5 has zero EAD", sample_accessory_ead(), 0);
    // The core writes the backing bytes before calling the bus callback.
    g_mem[MMIO_BASE + 0x20u] = 0x04;
    CHECK_EQ("2100 BUTTON_CTRL_2 needs output direction", sample_accessory_ead(), 0);
    g_mem[MMIO_BASE + 0x24u] = 0x04;
    CHECK("2100 BUTTON_CTRL_2 supplies XMIC+ bias", sample_accessory_ead() > 400);
    CHECK("2100 AUXOUT powers MIC1 and MIC3 on HDC-5",
          emu_audio_cobba_mic_connected(&g_m, COBBA_AUDIO_AUX_2V1, 0x400, 0) &&
          emu_audio_cobba_mic_connected(&g_m, COBBA_AUDIO_AUX_2V1, 0xc00, 0));
    CHECK("2100 BUTTON_CTRL_2 alone also biases the external mic",
          emu_audio_cobba_mic_connected(&g_m, 0, 0xc00, 0));
    g_mem[MMIO_BASE + 0x20u] = 0;
    g_m.irq_pending = 0;
    CHECK("2100 pressed hook is accepted", machine_set_headset_hook(&g_tm, true));
    CHECK_EQ("2100 unpowered hook stays high", g_m.irq_pending, 0);
    g_mem[MMIO_BASE + 0x20u] = 0x04;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x20u, 1, 0x04);
    CHECK_EQ("2100 bias pulse with the hook held raises IRQ5", g_m.irq_pending, 1u << 5);
    g_m.irq_pending = 0;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x20u, 1, 0x04);
    CHECK_EQ("2100 unchanged bias does not re-raise IRQ5", g_m.irq_pending, 0);
    CHECK_EQ("2100 pressed hook pulls HookDet low", mad2_read(&g_tm, 0, detect, 1, 0), 4);
    CHECK("2100 pressed hook shorts external mic", !emu_audio_cobba_mic_connected(&g_m, codec[1], 0xc00, 0));
    codec[0] = GENIO_JANETTE_AUXOUT_PULLDOWN;
    const unsigned clamped_ead = sample_accessory_ead();
    CHECK("2100 PData2 sinks BUTTON_CTRL_2 through the series resistors",
          clamped_ead > 0 && clamped_ead < 130);
    CHECK_EQ("2100 pull-down releases HookDet", mad2_read(&g_tm, 0, detect, 1, 0), 6);
    CHECK("2100 MIC2 derives bias from PData1", emu_audio_cobba_mic_connected(&g_m, 0, 0x800, 0x02));
    CHECK("2100 MBIAS and PData3 leave MIC2 off", !emu_audio_cobba_mic_connected(&g_m, 1, 0x800, 0x08));
    CHECK("2100 PPH-1 attaches", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE));
    machine_set_charger_connected(&g_tm, true);
    CHECK("2100 powered PPH-1 unmutes on PData2", emu_audio_cobba_speaker_connected(&g_m, 0x04, codec[0]));
    codec[0] = 0;
    CHECK("2100 powered PPH-1 supplies its ID when ungrounded", sample_accessory_ead() > 800);
    CHECK("2100 PPH-1 without HFM-8 has no XMIC signal",
          !emu_audio_cobba_mic_connected(&g_m, COBBA_AUDIO_MBIAS, 0x400, 0));
    CHECK("2100 PPH-1 with HFM-8 attaches",
          machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC));
    CHECK_EQ("2100 powered PPH-1 with HFM-8 has a separate ID", sample_accessory_ead(), 744);
    codec[0] = GENIO_JANETTE_AUXOUT_PULLDOWN;
    CHECK("2100 powered kit supplies XMIC with the loudspeaker unmuted",
          emu_audio_cobba_mic_connected(&g_m, 0, 0x400, codec[0]) &&
          emu_audio_cobba_mic_connected(&g_m, 0, 0xc00, codec[0]) &&
          emu_audio_cobba_speaker_connected(&g_m, COBBA_AUDIO_HF, codec[0]));
    machine_set_charger_connected(&g_tm, false);
    CHECK("2100 unpowered kit has no XMIC signal",
          !emu_audio_cobba_mic_connected(&g_m, 0, 0x400, codec[0]));
    g_m.dsp_backend = NULL;
}

static void test_rm7l_janette_accessory(void)
{
    static const DspOps dsp = {
        .cobba_pdata = fixture_cobba_pdata,
        .cobba_audio_control = fixture_cobba_audio_control,
    };
    const uint32_t detect = MMIO_BASE + 0x0E;
    uint16_t codec[2] = {0, 0};

    fixture();
    machine_init(&g_tm, model_by_name("8210"));
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;
    g_tm.dsp_selected = &dsp;
    g_m.dsp_backend = codec;
    CHECK_EQ("8210 cold start signals PWRONX", g_m.ccont.int_lines & 2u, 2u);
    CHECK("8210 HDC-5 attaches", machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HEADSET));
    g_mem[MMIO_BASE + 0x20u] = 0x06;
    g_mem[MMIO_BASE + 0x24u] = 0x06;
    CHECK_EQ("8210 unpopulated GenIO feed leaves XMIC unbiased", sample_accessory_ead(), 0);
    CHECK("8210 unpowered XMIC cannot supply the selected microphone",
          !emu_audio_cobba_mic_connected(&g_m, 0, 0xc00, 0));
    codec[1] = COBBA_AUDIO_AUX_2V1;
    CHECK_EQ("8210 released HDC-5 EAD derives from AUXOUT", sample_accessory_ead(), 530);
    CHECK("8210 pressed headset hook is accepted", machine_set_headset_hook(&g_tm, true));
    CHECK_EQ("8210 biased hook pulls HookDet low", mad2_read(&g_tm, 0, detect, 1, 0), 4);
    CHECK("8210 PData1 powers MIC2", emu_audio_cobba_mic_connected(&g_m, 0, 0x800, 0x02));

    codec[1] = 0;
    CHECK("8210 PPH-1 with HFM-8 attaches",
          machine_attach_audio_accessory(&g_tm, DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC));
    CHECK_EQ("8210 unpowered kit leaves HookDet high", mad2_read(&g_tm, 0, detect, 1, 0), 6);
    g_m.irq_pending = 0;
    machine_set_charger_connected(&g_tm, true);
    CHECK_EQ("8210 powered kit pulls HookDet low", mad2_read(&g_tm, 0, detect, 1, 0), 4);
    CHECK("8210 kit power edge raises IRQ5", g_m.irq_pending & (1u << 5));
    CHECK_EQ("8210 HFM-8 type is distinguishable at EAD", sample_accessory_ead(), 744);
    CHECK("8210 powered kit routes its microphone and speaker",
          emu_audio_cobba_mic_connected(&g_m, 0, 0x400, GENIO_JANETTE_AUXOUT_PULLDOWN) &&
          emu_audio_cobba_speaker_connected(&g_m, COBBA_AUDIO_HF, GENIO_JANETTE_AUXOUT_PULLDOWN));
    g_m.dsp_backend = NULL;
}
