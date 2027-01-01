/* Event-driven cold and warm boot, reset, and MCU–DSP ring contracts. */

extern bool dsp_boot_rom6_release_contract_test(void);
extern bool dsp_boot_rom6_ccch_reopen_contract_test(void);
extern bool dsp_boot_rom6_tuning_contract_test(void);
extern bool dsp_boot_rom6_direct_sch_contract_test(void);
extern bool dsp_boot_rom6_stopped_xcch_contract_test(void);
extern bool dsp_boot_rom6_traffic_sacch_contract_test(void);

static void advance_boot_event(Dct3Machine *mach, const DspOps *ops,
                                void *ctx, DspHostServices *svc)
{
    const uint64_t due = ops->next_wake(ctx, svc);
    CHECK(due != UINT64_MAX);
    if (due == UINT64_MAX)
        abort();
    mach->mad2.rtc_mono = due;
    ops->advance_to(ctx, svc, due);
}

#include "test_dsp54_bridge_contracts_mu4.h"

static void test_rom6_traffic_contracts(void)
{
    CHECK(dsp_boot_rom6_release_contract_test());
    CHECK(dsp_boot_rom6_ccch_reopen_contract_test());
    CHECK(dsp_boot_rom6_tuning_contract_test());
    CHECK(dsp_boot_rom6_direct_sch_contract_test());
    CHECK(dsp_boot_rom6_stopped_xcch_contract_test());
    CHECK(dsp_boot_rom6_traffic_sacch_contract_test());
}

static unsigned event_tone_frames, event_tone_nonzero, event_mic_reads;
static uint64_t event_tone_last_cycle;
static uint64_t event_mic_first_cycle, event_mic_last_cycle;
static int16_t event_tone_last_sample;

static int event_mic_source(Mad2 *m, int channel, uint64_t sample_cycle,
                            int16_t *sample)
{
    (void)m;
    CHECK(channel == 1);
    if (!event_mic_reads)
        event_mic_first_cycle = sample_cycle;
    event_mic_last_cycle = sample_cycle;
    ++event_mic_reads;
    *sample = 0;
    return 1;
}

static void event_tone_sink(Mad2 *m, int channel, int16_t sample)
{
    CHECK(channel == 1);
    if (event_tone_frames)
        CHECK(m->audio_last_codec_cyc - event_tone_last_cycle == 1625u);
    event_tone_last_cycle = m->audio_last_codec_cyc;
    event_tone_last_sample = sample;
    ++event_tone_frames;
    event_tone_nonzero += sample != 0;
}

static void test_rf_temperature_sample(void)
{
    const unsigned head = BOOT_MDI_SEND_TAIL - 1u;
    for (unsigned version = 4; version <= 6; version += 2u) {
        DspBootRfCalibration calibration = {0};
        Dsp54CobbaRegs cobba = {0};
        uint16_t shared[BOOT_MDI_SEND_HEAD + 1u] = {0};
        shared[BOOT_MDI_SEND_HEAD] = head;
        shared[head] = mdi_frame_word(0x4a, 4);
        shared[0] = 0x0161u;
        shared[1] = version == 4 ? 0u : 0x1450u;
        shared[BOOT_MDI_SEND_TAIL] = 1u;
        CHECK(!dsp_boot_mdi_rf_calibration(&calibration, &cobba, shared, version));
        CHECK(!calibration.temperature_sample && shared[BOOT_MDI_SEND_HEAD] == head);
        shared[BOOT_MDI_SEND_TAIL] = 2u;
        CHECK(dsp_boot_mdi_rf_calibration(&calibration, &cobba, shared, version));
        CHECK(calibration.temperature_sample == 0x0161u);
        CHECK(shared[BOOT_MDI_SEND_HEAD] == 2u);
    }
}

#include "test_dsp54_bridge_contracts_rom6_sweep.h"

static void test_rom4_cbch_topics(void)
{
    /* Unused words after the counts can contain data from the MCU stack. */
    DspBootCbchSetup setup = { .words = {
        0x0282, 1, 0x0305, 0x0005, 0x7f00, 0x3636, 50, 99, 0, 0, 0, 51
    } };
    DspBootCbchPage rx = {0};
    uint8_t b[BOOT_MDI_XCCH_SIZE] = {0x20, 0xc0, 0, 0, 51, 1, 0x11};
    CHECK(dsp_boot_mdi_cbch_valid(&setup, 4) && !dsp_boot_mdi_cbch_valid(&setup, 6));
    CHECK(!dsp_boot_rom4_cbch_block(&setup, &rx, b));
    b[4] = 50;
    CHECK(dsp_boot_rom4_cbch_block(&setup, &rx, b));
    b[0] = 0x22;
    CHECK(!dsp_boot_rom4_cbch_block(&setup, &rx, b));
    b[0] = 0x21;
    CHECK(dsp_boot_rom4_cbch_block(&setup, &rx, b));
    CHECK(dsp_boot_cbch_page_valid(&setup, &rx, 4) && !dsp_boot_cbch_page_valid(&setup, &rx, 6));
    b[0] = 0x22;
    CHECK(dsp_boot_rom4_cbch_block(&setup, &rx, b));
    b[0] = 0x33;
    CHECK(dsp_boot_rom4_cbch_block(&setup, &rx, b));
    b[0] = 0x20;
    CHECK(dsp_boot_rom4_cbch_block(&setup, &rx, b) && rx.next == 1u);
    CHECK(!dsp_boot_rom4_cbch_skip(&rx, 0x0141u) && rx.next == 1u);
    CHECK(dsp_boot_rom4_cbch_skip(&rx, 0x0041u) && !rx.next);
    CHECK(!dsp_boot_rom4_cbch_skip(&rx, 0x0041u));
    b[0] = 0x21;
    CHECK(!dsp_boot_rom4_cbch_block(&setup, &rx, b)); /* repeat body */
    b[0] = 0x20;
    ++b[2];
    CHECK(dsp_boot_rom4_cbch_block(&setup, &rx, b)); /* new serial */
    setup.words[3] = 0x0405;
    setup.words[4] = 0x0a06;
    setup.words[5] = 0x0705;
    CHECK(!dsp_boot_cbch_page_valid(&setup, &rx, 4));
    CHECK(!dsp_boot_rom4_cbch_block(&setup, &rx, b));
    b[5] = 5;
    CHECK(dsp_boot_rom4_cbch_block(&setup, &rx, b));
    setup.words[3] = 0x0505;
    CHECK(!dsp_boot_mdi_cbch_valid(&setup, 4));
}

static void test_rom6_noncombined_paging_and_aux_setup(void)
{
    const unsigned head = BOOT_MDI_SEND_TAIL - 1u;
    uint16_t shared[BOOT_MDI_SEND_HEAD + 1u] = {0};
    DspBootCbchSetup paging = {0};
    shared[BOOT_MDI_SEND_HEAD] = head;
    shared[head] = mdi_frame_word(0x04, 52);
    shared[0] = 0x0282u;
    shared[1] = 0x0001u;
    shared[2] = 0x0305u;
    shared[3] = 0x0001u;
    shared[25] = 0x9944u;
    shared[BOOT_MDI_SEND_TAIL] = 25u;
    CHECK(!dsp_boot_mdi_peek_cbch(shared, &paging, 6));
    CHECK(!paging.words[0]);
    shared[BOOT_MDI_SEND_TAIL] = 26u;
    CHECK(dsp_boot_mdi_peek_cbch(shared, &paging, 6) == 27u);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    CHECK(paging.words[25] == 0x9944u && dsp_boot_mdi_cbch_valid(&paging, 6));
    shared[3] = 0x0101u;
    CHECK(!dsp_boot_mdi_peek_cbch(shared, &paging, 6));
    CHECK(dsp_boot_mdi_peek_cbch(shared, &paging, 4) == 27u);
    CHECK(paging.words[25] == 0x9944u && !dsp_boot_mdi_cbch_valid(&paging, 6));
    shared[0] = 0x0082u;
    CHECK(dsp_boot_mdi_peek_cbch(shared, &paging, 4) == 27u && paging.words[1] == 1u);
    shared[0] = 0x0182u;
    CHECK(!dsp_boot_mdi_peek_cbch(shared, &paging, 4));
    shared[0] = 0x0282u;
    shared[3] = 0x0002u;
    CHECK(!dsp_boot_mdi_peek_cbch(shared, &paging, 6));
    shared[3] = 1u;
    shared[1] = 1024u;
    CHECK(!dsp_boot_mdi_peek_cbch(shared, &paging, 6));
    shared[1] = 512u;
    CHECK(dsp_boot_mdi_peek_cbch(shared, &paging, 6) == 27u);
    CHECK(paging.words[1] == 512u);
    memset(shared, 0, 25u * sizeof(*shared));
    CHECK(!dsp_boot_mdi_peek_cbch(shared, &paging, 6));
    shared[25] = 0;
    CHECK(dsp_boot_mdi_peek_cbch(shared, &paging, 6) == 27u);
    CHECK(!paging.words[0] && !paging.words[1] && !paging.words[25]);
    CHECK(!dsp_boot_mdi_peek_cbch(shared, &paging, 4));

    DspBootRom6AuxSetup aux = {0};
    shared[head] = mdi_frame_word(0x05, 14);
    shared[0] = 0x1e28u;
    shared[1] = 0;
    shared[2] = 7u;
    shared[3] = 0x42d2u;
    shared[4] = 0x0347u;
    shared[5] = 0x0201u;
    shared[6] = 0x4100u;
    uint8_t ack[8];
    const uint8_t expected_ack[] = {0x1e, 0, 0x28, 0x7f, 0, 2, 0, 1};
    shared[BOOT_MDI_SEND_TAIL] = 6u;
    CHECK(!dsp_boot_mdi_rom6_aux_setup(&aux, shared));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head && !aux.edge);
    shared[BOOT_MDI_SEND_TAIL] = 7u;
    CHECK(dsp_boot_mdi_rom6_aux_setup(&aux, shared) == 31u);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 7u && aux.words[3] == 0x4100u);
    CHECK(!dsp_boot_rom6_aux_link_ack(&aux, ack));
    CHECK(dsp_boot_rom6_aux_setup_step(&aux) == 9u && aux.pa1_status == 2u);
    CHECK(dsp_boot_rom6_aux_setup_step(&aux) == 30u && aux.pa2_mask == 0xfce5u);
    CHECK(!dsp_boot_rom6_aux_setup_step(&aux) && aux.pa0c_latch == 0x10u);
    CHECK(dsp_boot_rom6_aux_setup_valid(&aux, 6));
    CHECK(dsp_boot_rom6_aux_link_ack(&aux, ack));
    CHECK(memcmp(ack, expected_ack, sizeof ack) == 0);

    shared[BOOT_MDI_SEND_HEAD] = head;
    shared[head] = mdi_frame_word(0x05, 12);
    shared[2] = 6u;
    shared[BOOT_MDI_SEND_TAIL] = 6u;
    CHECK(dsp_boot_mdi_rom6_aux_setup(&aux, shared) == 170u);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 6u && aux.words[3] == 0x4100u);
    CHECK(dsp_boot_rom6_aux_setup_step(&aux) == 10u && aux.pa1_status == 0x0100u);
    CHECK(dsp_boot_rom6_aux_setup_step(&aux) == 2u && aux.pa2_mask == 0xece7u);
    CHECK(!dsp_boot_rom6_aux_setup_step(&aux) && aux.pa0c_latch == 0x30u);
    CHECK(dsp_boot_rom6_aux_setup_valid(&aux, 6));
    CHECK(!dsp_boot_rom6_aux_link_ack(&aux, ack));
    CHECK(!dsp_boot_rom6_aux_setup_valid(&aux, 4));
}

static void test_rom6_short_rf_calibration(void)
{
    const unsigned head = BOOT_MDI_SEND_TAIL - 1u;
    const uint16_t radio_21[] = {
        0x0026, 0x01f4, 0x0007, 0xfb82, 0x00fa, 0x007c, 0x0000,
        0x02bc, 0x0118, 0x027b, 0xfdc5, 0x0046, 0x0343, 0x0190,
    };
    const uint16_t radio_22[] = {
        0x027a, 0x018a, 0x065e, 0x001c, 0x000b, 0x001d, 0x000f, 0x0000,
        0x001a, 0x000f, 0x001e, 0x0523, 0x0017, 0x0011, 0x000c,
    };
    uint16_t shared[BOOT_MDI_SEND_HEAD + 1u] = {0};
    DspBootRfCalibration calibration = {0};
    Dsp54CobbaRegs cobba = {0};
    shared[BOOT_MDI_SEND_HEAD] = head;
    shared[head] = mdi_frame_word(0x21, sizeof radio_21);
    memcpy(shared, radio_21, sizeof radio_21);
    shared[BOOT_MDI_SEND_TAIL] = 13u;
    CHECK(!dsp_boot_mdi_rf_calibration(&calibration, &cobba, shared, 6));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    shared[14] = mdi_frame_word(0x22, sizeof radio_22);
    memcpy(shared + 15, radio_22, sizeof radio_22);
    shared[BOOT_MDI_SEND_TAIL] = 30u;
    CHECK(dsp_boot_mdi_rf_calibration(&calibration, &cobba, shared, 6));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 14u);
    CHECK(!memcmp(calibration.rom6_operation_21, radio_21, sizeof radio_21));
    CHECK(dsp_boot_mdi_rf_calibration(&calibration, &cobba, shared, 6));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 30u);
    CHECK(!memcmp(calibration.rom6_operation_22, radio_22, sizeof radio_22));
}

static void test_rom6_radio_startup(void)
{
    test_rom6_short_rf_calibration();
    test_rom6_pcs_sweep_and_serving();
    test_rom4_cbch_topics();
    test_rom6_noncombined_paging_and_aux_setup();
    test_rom6_mu4_ack_retirement();
}

/* NSE-8 v6.00 sends 0x1A with a nonempty neighbour list after a failed
 * single-carrier probe. A sweep must finish even with no signal. */
extern bool dsp_boot_rom4_retry_contract_test(const DspBootSearch *search);

static void test_rom4_search_retry(void)
{
    DspBootMdi mdi = {0};
    Dsp54CobbaRegs cobba = {0};
    uint8_t reply[BOOT_MDI_SIMLOCK_SIZE], serial[4] = {0};
    uint16_t shared[BOOT_MDI_SEND_HEAD + 1u] = {0};
    const unsigned head = BOOT_MDI_SEND_TAIL - 3u;
    shared[BOOT_MDI_SEND_HEAD] = head;
    shared[head] = mdi_frame_word(0x1a, 68);
    shared[head + 1] = 0x80;
    shared[head + 2] = 0x9800;
    shared[30] = 5;  /* two selected carriers, bits 0 and 2 */
    shared[BOOT_MDI_SEND_TAIL] = 31;
    CHECK(dsp_boot_mdi_dispatch(&mdi, &cobba, shared, 4, serial, 0, reply) == DSP_BOOT_MDI_UNHANDLED);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head && !mdi.search.pending);
    shared[BOOT_MDI_SEND_TAIL] = 32;
    CHECK(dsp_boot_mdi_dispatch(&mdi, &cobba, shared, 4, serial, 0, reply) == DSP_BOOT_MDI_SEARCH_STARTED);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 32 && mdi.search.rom4.channels == 2);
    CHECK(dsp_boot_rom4_retry_contract_test(&mdi.search));
}

extern bool dsp_boot_rom4_candidate_timing_contract_test(void);
extern bool dsp_boot_rom4_bcch_reread_contract_test(void);
extern bool dsp_boot_rom4_empty_search_contract_test(void);
extern bool dsp_boot_rom4_serving_stop_contract_test(void);
extern bool dsp_boot_rom4_gsm_selection_contract_test(void);
extern bool dsp_boot_rom4_pcs_selection_contract_test(void);

extern bool dsp_boot_rom4_saved_carrier_contract_test(const DspBootSearch *, uint16_t);

/* On the next start the first 1A can contain only the saved channel.
 * Exercise the ring import and receiver without a preceding sweep. */
static void test_rom4_saved_carrier(void)
{
    static const struct { uint16_t mode, bit, channel; } cases[] = {
        {0x10, 0, 1}, {0x10, 123, 124}, {0x10, 128, 0},
        {0x80, 123, 124}, {0x80, 124, 0}, {0x80, 127, 0}, {0x80, 128, 512},
        {0x20, 0, 0}, {0x20, 128, 512}, {0x20, 216, 600}, {0x20, 501, 885},
        {0x20, 502, 0}, {0x40, 128, 512}, {0x40, 216, 600}, {0x40, 426, 810},
        {0x40, 427, 0}, {0x40, 0, 0},
    };
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        DspBootMdi mdi = {0};
        Dsp54CobbaRegs cobba = {0};
        uint8_t reply[BOOT_MDI_SIMLOCK_SIZE], serial[4] = {0};
        uint16_t shared[BOOT_MDI_SEND_HEAD + 1u] = {0};
        unsigned bit = cases[i].bit;
        shared[0] = mdi_frame_word(0x1a, 68);
        shared[1] = cases[i].mode;
        shared[2] = 0x9800;
        shared[2 + 31 - bit / 16] |= 1u << (bit % 16);
        shared[BOOT_MDI_SEND_TAIL] = 35;
        CHECK(dsp_boot_mdi_dispatch(&mdi, &cobba, shared, 4, serial, 0, reply) ==
              DSP_BOOT_MDI_SEARCH_STARTED);
        CHECK(mdi.search.rom4.channels == 1u);
        CHECK(dsp_boot_rom4_saved_carrier_contract_test(&mdi.search, cases[i].channel));
    }
}

static void test_rom4_dual_band_setup(void)
{
    DspBootRfCalibration calibration = {0};
    Dsp54CobbaRegs cobba = {0};
    uint16_t shared[BOOT_MDI_SEND_HEAD + 1u] = {0};
    /* Stock 6150 NSM-1 v5.23 sends both 0x3C gain banks at 154 bytes. */
    shared[0] = mdi_frame_word(0x3c, 154);
    shared[1] = 0x1800;
    shared[24] = 0x1725;
    shared[76] = 0x0f02;
    shared[77] = 0x0012;
    shared[BOOT_MDI_SEND_TAIL] = 77;
    CHECK(!dsp_boot_mdi_rf_calibration(&calibration, &cobba, shared, 4));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 0);

    shared[BOOT_MDI_SEND_TAIL] = 78;
    CHECK(dsp_boot_mdi_rf_calibration(&calibration, &cobba, shared, 4));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 78);
    CHECK(calibration.gain_curve[1][0] == 0x1725);
    CHECK(calibration.cobba_trim[1] == 0x0f02);
    CHECK(calibration.alternate_offset == 0x0012);

    DspBootMdi mdi = {0};
    memset(shared, 0, sizeof shared);
    shared[0] = mdi_frame_word(0x46, 8);
    shared[3] = 1u;
    shared[BOOT_MDI_SEND_TAIL] = 5u;
    CHECK(!dsp_boot_mdi_serving_request(&mdi, shared, 512u, 6, false));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 0u);
    CHECK(dsp_boot_mdi_serving_request(&mdi, shared, 512u, 4, false));
    CHECK(mdi.msi_carrier == 1u && shared[BOOT_MDI_SEND_HEAD] == 5u);

    CHECK(dsp_boot_rom4_candidate_timing_contract_test());
    CHECK(dsp_boot_rom4_bcch_reread_contract_test());
    CHECK(dsp_boot_rom4_empty_search_contract_test());
    CHECK(dsp_boot_rom4_serving_stop_contract_test());
    test_rom4_search_retry();
    test_rom4_saved_carrier();
    CHECK(dsp_boot_rom4_gsm_selection_contract_test());
    CHECK(dsp_boot_rom4_pcs_selection_contract_test());

    const uint8_t stock_serial[] = {0x00, 0x16, 0x00, 0x10};
    const uint16_t trailer[] = {0, 0};
    Dct3Machine mach = {0};
    mach.mad2.model = model_by_name("6150");
    mach.dsp_image.protocol = DSP54_RF_PROTOCOL_ROM4;
    CHECK(mach.mad2.model != NULL);
    DspHostServices services = machine_dsp_services(&mach);
    CHECK(memcmp(services.sim.cobba_serial, stock_serial, sizeof stock_serial) != 0);
    CHECK(machine_attach_dsp_cold_boot(&mach, 4, trailer) == 0);
    services = machine_dsp_services(&mach);
    CHECK(memcmp(services.sim.cobba_serial, stock_serial, sizeof stock_serial) == 0);
    mad2_dsp_backend_destroy(&mach.mad2, machine_active_dsp(&mach));
}

static void post_event_voice_training(Dct3Machine *mach, unsigned start)
{
    static const uint16_t command[] = {
        0x1053, 0x0001, 0xff49, 0xffe3, 0x0030, 0x009a, 0x0190, 0x001e, 0x0050,
    };
    const uint32_t hpi = DSP_HPI_HOST_BASE;
    for (unsigned i = 0; i < sizeof command / sizeof command[0]; ++i)
        mad2_write(mach, 0, hpi + 2u * (start + i), 2, command[i]);
    mad2_write(mach, 0, hpi + 0xa4u, 2, start + 9u);
    mad2_write(mach, 0, 0x20008u, 1, 2);
}

static void test_event_aux_control(Dct3Machine *mach, const DspOps *ops,
                                   void *ctx, DspHostServices *svc, unsigned version)
{
    const uint32_t hpi = DSP_HPI_HOST_BASE;
    const size_t size = ops->snapshot_size(ctx);
    void *before = malloc(size);
    void *pending = malloc(size);
    CHECK(before && pending);
    if (!before || !pending)
        abort();
    const uint64_t start = mach->mad2.rtc_mono;
    CHECK(ops->snapshot_save(ctx, before, size) == 0);
    const unsigned head = mad2_read(mach, 0, hpi + 0xa6u, 2, 0);
    CHECK(head == 24u);
    mad2_write(mach, 0, hpi + 2u * head, 2, mdi_frame_word(0x4c, 4));
    mad2_write(mach, 0, hpi + 2u * (head + 1u), 2, version == 4 ? 0 : 0x0080u);
    mad2_write(mach, 0, hpi + 2u * (head + 2u), 2, version == 4 ? 0x010au : 0x0104u);
    mad2_write(mach, 0, hpi + 0xa4u, 2, head + 3u);
    mad2_write(mach, 0, 0x20008u, 1, 2);
    advance_boot_event(mach, ops, ctx, svc);
    const uint64_t consumed = mach->mad2.rtc_mono;
    const uint64_t command = consumed + (version == 4 ? 10u : 14u);
    const uint64_t finish = consumed + (version == 4 ? 87u : 104u);
    DspEventStatus event;
    ops->inspect_event(ctx, &event);
    CHECK(!event.halted && strcmp(event.phase, "AUX CONTROL") == 0);
    CHECK(event.mdi_consumer == head + 3u);
    mach->mad2.rtc_mono = command;
    ops->advance_to(ctx, svc, command);
    CHECK(ops->snapshot_save(ctx, pending, size) == 0);

    mach->mad2.rtc_mono = finish - 1u;
    ops->advance_to(ctx, svc, finish - 1u);
    ops->inspect_event(ctx, &event);
    CHECK(strcmp(event.phase, "AUX CONTROL") == 0);
    ops->reset(ctx, svc);
    CHECK(ops->next_wake(ctx, svc) == UINT64_MAX);
    mach->mad2.rtc_mono = command;
    CHECK(ops->snapshot_load(ctx, pending, size, svc) == 0);
    mach->mad2.rtc_mono = finish;
    ops->advance_to(ctx, svc, finish);
    ops->inspect_event(ctx, &event);
    CHECK(!event.halted && strcmp(event.phase, "RESIDENT") == 0);
    CHECK(event.mdi_consumer == head + 3u);
    if (version == 6)
        test_event_mu4_unanswered(mach, ops, ctx, svc);

    mach->mad2.rtc_mono = start;
    CHECK(ops->snapshot_load(ctx, before, size, svc) == 0);
    free(pending);
    free(before);
}

static void event_commit_cobba(Dct3Machine *mach, const DspOps *ops, void *ctx,
                               DspHostServices *svc, uint16_t command)
{
    const uint32_t hpi = DSP_HPI_HOST_BASE;
    mad2_write(mach, 0, hpi + 0xa8u, 2, command);
    mad2_write(mach, 0, hpi + 0xe0u, 2, 1u);
    mad2_write(mach, 0, 0x30001u, 1, 4u);
    mach->mad2.rtc_mono += 96u;
    ops->advance_to(ctx, svc, mach->mad2.rtc_mono);
}

static void test_rom6_voice_cancel(Dct3Machine *mach, const DspOps *ops,
                                   void *ctx, DspHostServices *svc)
{
    const uint32_t hpi = DSP_HPI_HOST_BASE;
    const size_t size = ops->snapshot_size(ctx);
    void *before = malloc(size);
    void *pending = malloc(size);
    CHECK(before && pending);
    if (!before || !pending)
        abort();
    const uint64_t start = mach->mad2.rtc_mono;
    CHECK(ops->snapshot_save(ctx, before, size) == 0);
    const uint16_t reply = mad2_read(mach, 0, hpi + 0x1c8u, 2, 0);
    post_event_voice_training(mach, 24);
    advance_boot_event(mach, ops, ctx, svc);
    advance_boot_event(mach, ops, ctx, svc);
    CHECK(mad2_read(mach, 0, hpi + 0xa6u, 2, 0) == 33u);
    CHECK(mad2_read(mach, 0, hpi + 2u * reply, 2, 0) == 0x029eu);
    CHECK(mad2_read(mach, 0, hpi + 2u * reply + 2u, 2, 0) == 0x0004u);

    DspEventStatus event;
    ops->inspect_event(ctx, &event);
    CHECK(!event.codec_mic_open);
    /* The 3310's UB4 board powers MIC2 through COBBA PData3. */
    event_commit_cobba(mach, ops, ctx, svc, 0x7008u);
    event_commit_cobba(mach, ops, ctx, svc, 0x99c5u);
    event_commit_cobba(mach, ops, ctx, svc, 0x860bu);
    event_mic_reads = 0;
    emu_set_pcm_source(&mach->mad2, event_mic_source);
    mad2_write(mach, 0, hpi + 0xbau, 2, 0x00a4u);
    ops->inspect_event(ctx, &event);
    CHECK(event.codec_mic_open);
    mach->mad2.rtc_mono += 2u * 1625u;
    ops->advance_to(ctx, svc, mach->mad2.rtc_mono);
    CHECK(event_mic_reads == 2u);
    CHECK(event_mic_last_cycle - event_mic_first_cycle == 1625u);
    CHECK(event_mic_last_cycle <= mach->mad2.rtc_mono);
    CHECK(mach->mad2.pcm_source_valid_mask & (1u << 1));
    mad2_write(mach, 0, hpi + 0xbau, 2, 0u);
    event_commit_cobba(mach, ops, ctx, svc, 0x860au);
    ops->inspect_event(ctx, &event);
    CHECK(!event.codec_mic_open);
    mach->mad2.rtc_mono += 1625u;
    ops->advance_to(ctx, svc, mach->mad2.rtc_mono);
    CHECK(event_mic_reads == 2u);
    emu_set_pcm_source(&mach->mad2, NULL);

    mad2_write(mach, 0, hpi + 66u, 2, 0x0253u);
    mad2_write(mach, 0, hpi + 0xa4u, 2, 34u);
    mad2_write(mach, 0, 0x20008u, 1, 2);
    advance_boot_event(mach, ops, ctx, svc);
    CHECK(!mach->dsp_event_halted);
    CHECK(mad2_read(mach, 0, hpi + 0xa6u, 2, 0) == 33u);

    mad2_write(mach, 0, hpi + 68u, 2, 0x000au);
    mad2_write(mach, 0, hpi + 70u, 2, 0x0253u);
    mad2_write(mach, 0, hpi + 72u, 2, 0x0009u);
    mad2_write(mach, 0, hpi + 0xa4u, 2, 37u);
    mad2_write(mach, 0, 0x20008u, 1, 2);
    advance_boot_event(mach, ops, ctx, svc);
    CHECK(!mach->dsp_event_halted);
    CHECK(mad2_read(mach, 0, hpi + 0xa6u, 2, 0) == 35u);
    const uint64_t canceled = mach->mad2.rtc_mono;
    CHECK(ops->snapshot_save(ctx, pending, size) == 0);

    for (unsigned pass = 0; pass < 2; ++pass) {
        if (pass) {
            mach->mad2.rtc_mono = canceled;
            CHECK(ops->snapshot_load(ctx, pending, size, svc) == 0);
        }
        advance_boot_event(mach, ops, ctx, svc);
        CHECK(!mach->dsp_event_halted);
        CHECK(mad2_read(mach, 0, hpi + 0xa6u, 2, 0) == 37u);
        const uint16_t next = mad2_read(mach, 0, hpi + 0x1c8u, 2, 0);
        CHECK(next == reply + 2u);
        post_event_voice_training(mach, 37);
        advance_boot_event(mach, ops, ctx, svc);
        advance_boot_event(mach, ops, ctx, svc);
        CHECK(mad2_read(mach, 0, hpi + 0xa6u, 2, 0) == 46u);
        CHECK(mad2_read(mach, 0, hpi + 2u * next, 2, 0) == 0x029eu);
        CHECK(mad2_read(mach, 0, hpi + 2u * next + 2u, 2, 0) == 0x0004u);
    }

    mach->mad2.rtc_mono = start;
    CHECK(ops->snapshot_load(ctx, before, size, svc) == 0);
    free(pending);
    free(before);
}

#include "test_dsp54_bridge_event_irda.h"

static void test_event_x80(Dct3Machine *mach, const DspOps *ops, void *ctx, DspHostServices *svc)
{
    DspFbus wire = {0};
    CHECK(!ops->fbus_attach(ctx, &wire));
    wire.rs232 = true;
    CHECK(ops->fbus_attach(ctx, &wire));
    CHECK(!ops->snapshot_size(ctx) && !atomic_load(&wire.rx_enabled));
    const uint16_t setup[] = {mdi_frame_word(0x4c, 4), 0x028c, 0x01ff};
    event_irda_post(mach, setup, 3);
    advance_boot_event(mach, ops, ctx, svc);
    CHECK(atomic_load(&wire.rx_enabled));

    /* A NUL inside the message is data. The final padding byte is not. */
    const uint16_t message[] = {mdi_frame_word(0x4d, 3), 0x4100, 0x42ee};
    event_irda_post(mach, message, 3);
    advance_boot_event(mach, ops, ctx, svc);
    const unsigned period = irda_char_clocks(GSM_MCU_HZ, RS232_BAUD);
    CHECK(atomic_load(&wire.tx_in) == 3 && wire.tx[0].word == 0x41);
    CHECK(wire.tx[1].word == 0 && wire.tx[2].word == 0x42);
    CHECK(wire.tx[2].due == wire.tx[0].due + 2u * period);

    const uint32_t hpi = DSP_HPI_HOST_BASE, tail = hpi + 2u * BOOT_MDI_RECV_TAIL;
    const unsigned start = mad2_read(mach, 0, tail, 2, 0);
    const uint64_t now = mach->mad2.rtc_mono;
    wire.rx[0] = (FbusInput){.start = now, .size = 1, .bytes = {0x5a}};
    atomic_store(&wire.rx_in, 1);
    const uint64_t report = ops->next_wake(ctx, svc);
    CHECK(report >= now + period && report <= now + period + GSM_MCU_CYCLES_PER_FRAME);
    mach->mad2.rtc_mono = report - 1u;
    ops->advance_to(ctx, svc, report - 1u);
    CHECK(mad2_read(mach, 0, tail, 2, 0) == start);
    advance_boot_event(mach, ops, ctx, svc);
    CHECK(mad2_read(mach, 0, hpi + 2u * start, 2, 0) == mdi_frame_word(0x9a, 1));
    CHECK(mad2_read(mach, 0, hpi + 2u * (start + 1u), 2, 0) == 0x5a00);
    CHECK(atomic_load(&wire.rx_out) == 1);
    CHECK(ops->fbus_attach(ctx, NULL) && ops->snapshot_size(ctx));
}

static void test_event_cold_boot(bool fault_case)
{
    ModelProfile x80 = model_5110;
    x80.asic.has_rs232 = 1;
    const ModelProfile *profiles[] = {
        &x80,
        &model_5110, &model_3310, model_by_name("8210"), model_by_name("6210"),
        model_by_name("6250"), model_by_name("6110"), model_by_name("7110")
    };
    const uint16_t trailer[2] = {0, 0};
    for (unsigned i = 0; i < sizeof profiles / sizeof profiles[0]; ++i) {
        if ((profiles[i]->asic.has_irda || profiles[i]->asic.has_rs232) && fault_case)
            continue;
        Dct3Machine mach = {0};
        const uint32_t control = 0x20002u;
        const uint32_t hpi = DSP_HPI_HOST_BASE;
        const uint32_t version = model_defaults_to_rom6(profiles[i]) ? 6u : 4u;
        mach.dsp_image.protocol = version == 6 ? DSP54_RF_PROTOCOL_ROM6 : DSP54_RF_PROTOCOL_ROM4;
        /* This fixture attaches the event backend without machine_init.
         * Reset control uses ordinary MMIO and IrDA uses the CCONT port. */
        mach.mad2.model = profiles[i];
        mach.mad2.ccont_serial = &machine_ccont_serial;
        mach.mad2.ports = mad2_register_ports();
        CHECK(machine_attach_dsp_cold_boot(&mach, version, trailer) == 0);
        CHECK((mach.mad2.fiq_pending & 3u) == 2u);
        const DspOps *ops = machine_active_dsp(&mach);
        void *ctx = machine_dsp_ctx(&mach.mad2, ops);

        mad2_write(&mach, 0, hpi, 4, 0xffffffffu);
        mad2_write(&mach, 0, hpi + 0x0e00, 4, 0xf7bb7718u);
        CHECK(mad2_read(&mach, 0, hpi + 0x0e00, 4, 0) == 0xf7bb7718u);
        CHECK(mad2_read(&mach, 0, hpi + 0x0e02, 4, 0) == 0x7718f7bbu);
        CHECK(mad2_read(&mach, 0, hpi + 0x0e02, 2, 0) == 0x7718u);
        mad2_write(&mach, 0, hpi + 0x00f6, 4, 0x01000300u);
        mad2_write(&mach, 0, hpi + 0x00fa, 4, 2u);
        mad2_write(&mach, 0, hpi + 0x00fe, 4, 0x00010001u);
        mad2_write(&mach, 0, hpi + 0x0102, 2, 1u);
        mad2_write(&mach, 0, control, 1, 1);
        CHECK(mad2_read(&mach, 0, hpi + 6, 2, 0) == 0);

        DspHostServices svc = machine_dsp_services(&mach);
        DspEventStatus event;
        ops->inspect_event(ctx, &event);
        CHECK(event.rom_version == version);
        CHECK(strcmp(event.phase, "VERSION B") == 0);
        CHECK(event.next_wake == ops->next_wake(ctx, &svc));
        mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
        CHECK(mad2_read(&mach, 0, hpi + 6, 2, 0) == version);
        CHECK(mad2_read(&mach, 0, hpi + 4, 2, 0) == 0);
        mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
        CHECK(mad2_read(&mach, 0, hpi + 4, 2, 0) == version);

        mad2_write(&mach, 0, hpi + 0x0200, 2, 0x1234);
        mad2_write(&mach, 0, hpi + 0x0600, 2, 0x5678);
        mad2_write(&mach, 0, hpi + 0x0100, 2, 0);
        CHECK(ops->next_wake(ctx, &svc) == UINT64_MAX);
        mad2_write(&mach, 0, hpi + 0x00fe, 2, 0);
        const uint64_t first = ops->next_wake(ctx, &svc);
        CHECK(first > mach.mad2.rtc_mono && first != UINT64_MAX);
        CHECK(mad2_read(&mach, 0, hpi + 0x00fe, 2, 0) == 0);
        mach.mad2.rtc_mono = first;
        ops->advance_to(ctx, &svc, first);
        CHECK(mad2_read(&mach, 0, hpi + 0x00fe, 2, 0) == 1);
        CHECK(mad2_read(&mach, 0, hpi + 0x00fc, 2, 0) == 1);
        const uint64_t second = ops->next_wake(ctx, &svc);
        CHECK(second > first && second != UINT64_MAX);
        mach.mad2.rtc_mono = second;
        ops->advance_to(ctx, &svc, second);
        CHECK(mad2_read(&mach, 0, hpi + 0x0100, 2, 0) == 1);
        CHECK(mad2_read(&mach, 0, hpi + 0x00fc, 2, 0) == 0);
        CHECK(mad2_read(&mach, 0, hpi + 2, 2, 0) == 0xffff);

        mach.mad2.rtc_mono = second + 1000;
        CHECK(mad2_read(&mach, 0, hpi + 2, 2, 0) == version);
        CHECK(mad2_read(&mach, 0, hpi, 2, 0) == 0);
        mad2_write(&mach, 0, control, 1, 0);
        CHECK(ops->next_wake(ctx, &svc) == UINT64_MAX);
        CHECK(mad2_read(&mach, 0, hpi + 0x0e02, 2, 0) == 0x7718);

        const uint32_t request = hpi + 0x00e2;
        const uint32_t reply = hpi + 0x00e4;
        mad2_write(&mach, 0, hpi + 0x0e00, 2, 0x7718);
        mad2_write(&mach, 0, reply, 2, 2);
        mad2_write(&mach, 0, control, 1, 1);
        CHECK(mad2_read(&mach, 0, reply, 2, 0) == 2);
        CHECK(!(mach.mad2.irq_pending & (1u << 4)));
        const uint64_t warm_release = mach.mad2.rtc_mono;
        const uint64_t request_at = ops->next_wake(ctx, &svc);
        const size_t snapshot_size = ops->snapshot_size(ctx);
        void *snapshot = malloc(snapshot_size);
        CHECK(snapshot != NULL);
        if (!snapshot)
            abort();
        CHECK(ops->snapshot_save(ctx, snapshot, snapshot_size) == 0);
        mach.mad2.rtc_mono = request_at;
        ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
        CHECK(mach.mad2.irq_pending & (1u << 4));
        CHECK(mad2_read(&mach, 0, reply, 2, 0) == 0);
        CHECK(mad2_read(&mach, 0, request, 2, 0) == (version == 4 ? 0x12 : 0x14));

        mad2_write(&mach, 0, 0x20009u, 1, 1u << 4);
        mach.mad2.rtc_mono = warm_release;
        CHECK(ops->snapshot_load(ctx, snapshot, snapshot_size - 1, &svc) != 0);
        DspSnapshotRestore pending_restore = {0};
        CHECK(ops->snapshot_prepare(ctx, snapshot, snapshot_size, &svc, &pending_restore) == 0);
        /* Cancelling restore must leave the processed warm request intact. */
        dsp_snapshot_discard(&pending_restore);
        CHECK(mad2_read(&mach, 0, reply, 2, 0) == 0);
        CHECK(ops->snapshot_load(ctx, snapshot, snapshot_size, &svc) == 0);
        const uint32_t pre_mu4_registration = 110u;
        const uint32_t pre_mu4_keys = 111u;
        const uint32_t pre_mu4_powerup = 109u;
        const uint32_t pre_candidate_tone = 108u;
        const uint32_t pre_rom4_gain = 104u;
        const size_t mu4_powerup_bytes = 8u;
        const size_t mu4_startup_phase_bytes = 8u;
        const size_t candidate_tone_bytes = 72u;
        const size_t mu4_keys_end = snapshot_size - 8u; /* aligned CBCH page */
        const size_t mu4_startup_end = mu4_keys_end - sizeof(Mu4FbusKeys);
        const size_t mu4_powerup_end = mu4_startup_end - mu4_startup_phase_bytes;
        const size_t candidate_tone_end = mu4_powerup_end - mu4_powerup_bytes;
        const uint32_t pre_cbch_page = 113u, fixed_paging = 112u;
        CHECK(ops->snapshot_load(ctx, snapshot, mu4_keys_end, &svc) != 0);
        memcpy(snapshot, &pre_cbch_page, sizeof pre_cbch_page);
        CHECK(ops->snapshot_load(ctx, snapshot, mu4_keys_end, &svc) == 0);
        memcpy(snapshot, &fixed_paging, sizeof fixed_paging);
        CHECK(ops->snapshot_load(ctx, snapshot, mu4_keys_end, &svc) == 0);
        memcpy(snapshot, &pre_mu4_keys, sizeof pre_mu4_keys);
        CHECK(ops->snapshot_load(ctx, snapshot, mu4_startup_end, &svc) == 0);
        memcpy(snapshot, &pre_mu4_registration, sizeof pre_mu4_registration);
        CHECK(ops->snapshot_load(ctx, snapshot, mu4_powerup_end, &svc) == 0);
        memcpy(snapshot, &pre_mu4_powerup, sizeof pre_mu4_powerup);
        CHECK(ops->snapshot_load(ctx, snapshot, candidate_tone_end, &svc) == 0);
        memcpy(snapshot, &pre_candidate_tone, sizeof pre_candidate_tone);
        CHECK(ops->snapshot_load(ctx, snapshot, candidate_tone_end - candidate_tone_bytes, &svc) == 0);
        memcpy(snapshot, &pre_rom4_gain, sizeof pre_rom4_gain);
        CHECK(ops->snapshot_load(ctx, snapshot, candidate_tone_end - candidate_tone_bytes - 48u, &svc) == 0);
        CHECK(ops->snapshot_load(ctx, snapshot, snapshot_size, &svc) != 0);
        free(snapshot);
        CHECK(ops->next_wake(ctx, &svc) == request_at);
        ops->inspect_event(ctx, &event);
        CHECK(strcmp(event.phase, "ENTRY REQUEST") == 0);
        CHECK(event.next_wake == request_at);
        CHECK(mad2_read(&mach, 0, reply, 2, 0) == 2);
        CHECK(!(mach.mad2.irq_pending & (1u << 4)));
        mach.mad2.rtc_mono = request_at;
        ops->advance_to(ctx, &svc, request_at);
        CHECK(mach.mad2.irq_pending & (1u << 4));
        CHECK(mad2_read(&mach, 0, request, 2, 0) == (version == 4 ? 0x12 : 0x14));

        mad2_write(&mach, 0, hpi + 0x00f6, 4, 0x09001000);
        mad2_write(&mach, 0, hpi + 0x00fa, 4, 0x00010100);
        mad2_write(&mach, 0, request, 2, 0);
        mad2_write(&mach, 0, reply, 2, 4);
        mach.mad2.rtc_mono += 200;
        ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
        CHECK(mad2_read(&mach, 0, request, 2, 0) == 1);

        mad2_write(&mach, 0, hpi + 0x00f6, 2, 0x2000);
        mad2_write(&mach, 0, hpi + 0x00fe, 2, 2);
        mad2_write(&mach, 0, reply, 2, 4);
        mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
        ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
        CHECK(mad2_read(&mach, 0, reply, 2, 0) == 0);
        CHECK(mad2_read(&mach, 0, hpi + 0x00f6, 2, 0) == 0x2001);
        CHECK(mad2_read(&mach, 0, hpi + 0x00fa, 2, 0) == (version == 4 ? 0 : 0xffff));
        {
            const uint16_t following[] = {2, 8, 3};
            const unsigned count = version == 4 ? 3u : 1u;
            for (unsigned n = 0; n < count; ++n) {
                mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
                ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
                CHECK(mad2_read(&mach, 0, request, 2, 0) == following[n]);
                const bool in_place = version == 4 && following[n] == 3u;
                mad2_write(&mach, 0, hpi + 0x00fa, 2, in_place ? 0x0451u : 1u);
                if (in_place) {
                    mad2_write(&mach, 0, hpi + 0x00f6, 2, 0x0926u);
                    mad2_write(&mach, 0, hpi + 0x00fc, 4, 0x01260460u);
                    mad2_write(&mach, 0, hpi + 2u * 0x0126u, 2, 0x7710u);
                    mad2_write(&mach, 0, reply, 2, 2);

                    void *pending = malloc(snapshot_size);
                    CHECK(pending != NULL);
                    if (!pending)
                        abort();
                    const uint64_t saved = mach.mad2.rtc_mono;
                    const uint64_t acknowledge = ops->next_wake(ctx, &svc);
                    CHECK(ops->snapshot_save(ctx, pending, snapshot_size) == 0);
                    for (unsigned pass = 0; pass < 2; ++pass) {
                        if (pass) {
                            mach.mad2.rtc_mono = saved;
                            CHECK(ops->snapshot_load(ctx, pending, snapshot_size, &svc) == 0);
                            CHECK(ops->next_wake(ctx, &svc) == acknowledge);
                        }
                        mach.mad2.rtc_mono = acknowledge;
                        ops->advance_to(ctx, &svc, acknowledge);
                        CHECK(mad2_read(&mach, 0, request, 2, 0) == 3u);
                        CHECK(mad2_read(&mach, 0, reply, 2, 0) == 0u);
                        CHECK(mad2_read(&mach, 0, hpi + 0x00f6, 2, 0) == 0x0926u);
                        CHECK(mad2_read(&mach, 0, hpi + 0x00fa, 2, 0) == 0x0451u);
                    }
                    free(pending);
                }
                mad2_write(&mach, 0, request, 2, 0);
                mad2_write(&mach, 0, reply, 2, 4);
                mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
                ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
                CHECK(mad2_read(&mach, 0, reply, 2, 0) == 0);
                if (in_place) {
                    CHECK(mad2_read(&mach, 0, hpi + 0x00f6, 2, 0) == 0x0926u);
                    CHECK(mad2_read(&mach, 0, hpi + 0x00fa, 2, 0) == 0x0451u);
                    CHECK(mad2_read(&mach, 0, hpi + 2u * 0x0126u, 2, 0) == 0x7710u);
                }
            }
        }
        CHECK(ops->next_wake(ctx, &svc) == UINT64_MAX);

        if (version == 6) {
            for (unsigned lane = 0; lane < 2; ++lane) {
                mad2_write(&mach, 0, 0x20009u, 1, 1u << 4);
                mad2_write(&mach, 0, hpi + 0xa8u, 2, 0x900fu);
                mad2_write(&mach, 0, hpi + 0xe0u, 2, 1);
                CHECK(ops->next_wake(ctx, &svc) == UINT64_MAX);
                mad2_write(&mach, 0, 0x30000u + lane, 1, 4);
                CHECK(ops->next_wake(ctx, &svc) != UINT64_MAX);
                mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
                ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
                CHECK(mad2_read(&mach, 0, hpi + 0xe0u, 2, 0) == 0);
                CHECK(mach.mad2.irq_pending & (1u << 4));
            }

            /* The host waits for an empty short mailbox before requesting
             * sweep continuation pages. */
            const uint16_t idle_short_commands[] = {0x0008u, 0x003eu};
            for (unsigned n = 0; n < sizeof idle_short_commands / sizeof idle_short_commands[0]; ++n) {
                const uint16_t command = idle_short_commands[n];
                mad2_write(&mach, 0, 0x20009u, 1, 1u << 4);
                mad2_write(&mach, 0, hpi + 0xdcu, 2, command);
                CHECK(mad2_read(&mach, 0, hpi + 0xdcu, 2, 0) == command);
                mad2_write(&mach, 0, 0x30000u, 2, 4);
                CHECK(mad2_read(&mach, 0, hpi + 0xdcu, 2, 0) == 0);
                CHECK(mach.mad2.irq_pending & (1u << 4));
            }
        }
        mad2_write(&mach, 0, hpi, 4, 0x0a051effu);
        mad2_write(&mach, 0, hpi + 4u, 4, 0x00d00003u);
        mad2_write(&mach, 0, hpi + 8u, 4, 0x0101e000u);
        mad2_write(&mach, 0, hpi + 0xa4u, 2, 6u);
        CHECK(ops->next_wake(ctx, &svc) == UINT64_MAX);
        mad2_write(&mach, 0, 0x20008u, 1, 1u);
        CHECK(ops->next_wake(ctx, &svc) == UINT64_MAX);
        mad2_write(&mach, 0, 0x20008u, 1, 2u);
        CHECK(mad2_read(&mach, 0, hpi + 0xa6u, 2, 0) == 0);
        CHECK(!(mach.mad2.fiq_pending & 2u));
        mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
        ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
        CHECK(mad2_read(&mach, 0, hpi + 0xa6u, 2, 0) == 6);
        CHECK(mach.mad2.fiq_pending & 2u);

        mad2_write(&mach, 0, hpi + 0x1c8u, 4, 0x00800080u);
        mad2_write(&mach, 0, hpi + 12u, 4, 0x06701304u);
        mad2_write(&mach, 0, hpi + 16u, 4, 0x12345678u);
        mad2_write(&mach, 0, hpi + 0xa4u, 2, 10u);
        mad2_write(&mach, 0, 0x20008u, 1, 2);
        mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
        ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
        CHECK(mad2_read(&mach, 0, hpi + 0xa6u, 2, 0) == 10);
        CHECK(mad2_read(&mach, 0, hpi + 0x1c8u, 2, 0) == 0x80);
        CHECK(!(mach.mad2.fiq_pending & 1u));
        mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
        ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
        CHECK(mach.mad2.fiq_pending & 1u);
        CHECK(mad2_read(&mach, 0, hpi + 0x100u, 2, 0) == 0x1074);
        CHECK(mad2_read(&mach, 0, hpi + 0x102u, 2, 0) == 0x340e);
        CHECK(mad2_read(&mach, 0, hpi + 0x1c8u, 2, 0) == 0x89);
        CHECK(mad2_read(&mach, 0, hpi + 0x1cau, 2, 0) == 0x80);

        /* ROM6 enters the resident startup path on the IMEI transaction
         * finishing, even when the posted record fails validation. */
        mad2_write(&mach, 0, hpi + 20u, 4, 0x16701514u);
        for (unsigned address = 24; address < 44; address += 4)
            mad2_write(&mach, 0, hpi + address, 4, 0);
        mad2_write(&mach, 0, hpi + 0xa4u, 2, 22u);
        mad2_write(&mach, 0, 0x20008u, 1, 2);
        mad2_write(&mach, 0, 0x20009u, 1, 1u << 4);
        mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
        ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
        CHECK(mad2_read(&mach, 0, hpi + 0xa6u, 2, 0) == 22);
        CHECK(!(mach.mad2.irq_pending & (1u << 4)));
        if (version == 6) {
            mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
            ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
            CHECK(mad2_read(&mach, 0, request, 2, 0) == 8);
            CHECK(mach.mad2.irq_pending & (1u << 4));
            mad2_write(&mach, 0, hpi + 0x00fa, 2, 1);
            mad2_write(&mach, 0, request, 2, 0);
            mad2_write(&mach, 0, reply, 2, 4);
            mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
            ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
            CHECK(mad2_read(&mach, 0, reply, 2, 0) == 0);
            CHECK(mad2_read(&mach, 0, hpi + 0x00fa, 2, 0) == 0);
            mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
            ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
            CHECK(mad2_read(&mach, 0, request, 2, 0) == 3);
            mad2_write(&mach, 0, hpi + 0x00f6, 2, 0x0900);
            mad2_write(&mach, 0, hpi + 0x00fa, 2, 1);
            mad2_write(&mach, 0, request, 2, 0);
            mad2_write(&mach, 0, reply, 2, 4);
            CHECK(mad2_read(&mach, 0, reply, 2, 0) == 4);
        }
        CHECK(ops->next_wake(ctx, &svc) == UINT64_MAX);

        mad2_write(&mach, 0, hpi + 44, 4, 0x02700d00u);
        mad2_write(&mach, 0, hpi + 0xa4u, 2, 24u);
        mad2_write(&mach, 0, 0x20008u, 1, 2);
        mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
        ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
        CHECK(mad2_read(&mach, 0, hpi + 0xa6u, 2, 0) == 24);
        mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
        ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
        CHECK(mad2_read(&mach, 0, hpi + 0x112u, 2, 0) == 0x0274);
        CHECK(mad2_read(&mach, 0, hpi + 0x114u, 2, 0) == 0x0d00);
        if (version == 6) {
            CHECK(mad2_read(&mach, 0, reply, 2, 0) == 4);
            mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
            ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
            CHECK(mad2_read(&mach, 0, reply, 2, 0) == 0);
            CHECK(mad2_read(&mach, 0, hpi + 0x00f6, 2, 0) == 0x0900);
            CHECK(mad2_read(&mach, 0, hpi + 0x00fa, 2, 0) == 1);
        }

        /* Both resident profiles acknowledge the audio mailbox on the
         * DSPIF strobe, after its scheduled serial control event. */
        const uint64_t audio_due = mach.mad2.rtc_mono + 96u;
        mad2_write(&mach, 0, 0x20009u, 1, 1u << 4);
        mad2_write(&mach, 0, hpi + 0xa8u, 2, 0x9104u);
        mad2_write(&mach, 0, hpi + 0xe0u, 2, 1u);
        mad2_write(&mach, 0, 0x30001u, 1, 4u);
        CHECK(mad2_read(&mach, 0, hpi + 0xe0u, 2, 0) == 1u);
        mach.mad2.rtc_mono = audio_due;
        ops->advance_to(ctx, &svc, audio_due);
        CHECK(mad2_read(&mach, 0, hpi + 0xe0u, 2, 0) == 0u);
        CHECK(mach.mad2.irq_pending & (1u << 4));

        if (fault_case) {
            /* Publish the header alone, then finish the unsupported request.
             * The first notification preserves the consumer cursor. */
            mad2_write(&mach, 0, hpi + 48u, 2, 0x0253u);
            mad2_write(&mach, 0, hpi + 0xa4u, 2, 25u);
            mad2_write(&mach, 0, 0x20008u, 1, 2);
            mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
            CHECK(mach.mad2.rtc_mono != UINT64_MAX);
            ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
            CHECK(mad2_read(&mach, 0, hpi + 0xa6u, 2, 0) == 24u);
            CHECK(!mach.dsp_event_halted);

            mad2_write(&mach, 0, hpi + 50u, 2, 0u);
            mad2_write(&mach, 0, hpi + 0xa4u, 2, 26u);
            mad2_write(&mach, 0, 0x20008u, 1, 2);
            mach.mad2.rtc_mono = ops->next_wake(ctx, &svc);
            const uint64_t fault_rtc = mach.mad2.rtc_mono;
            CHECK(fault_rtc != UINT64_MAX);
            ops->advance_to(ctx, &svc, fault_rtc);
            CHECK(mach.dsp_event_halted && ops->next_wake(ctx, &svc) == UINT64_MAX);
            CHECK(mad2_read(&mach, 0, hpi + 0xa6u, 2, 0) == 24u);
            ops->inspect_event(ctx, &event);
            CHECK(event.halted && event.halt_rtc == fault_rtc && event.halt_header == 0x0253u);
            CHECK(event.mdi_consumer == 24u && event.mdi_producer == 26u);
            void *fault_snapshot = malloc(snapshot_size);
            CHECK(fault_snapshot != NULL);
            if (fault_snapshot) {
                CHECK(ops->snapshot_save(ctx, fault_snapshot, snapshot_size) == 0);
                ops->reset(ctx, &svc);
                CHECK(!mach.dsp_event_halted);
                CHECK(ops->snapshot_load(ctx, fault_snapshot, snapshot_size, &svc) == 0);
                CHECK(mach.dsp_event_halted && ops->next_wake(ctx, &svc) == UINT64_MAX);
                ops->inspect_event(ctx, &event);
                CHECK(event.halted && event.halt_rtc == fault_rtc && event.halt_header == 0x0253u);
                free(fault_snapshot);
            }
            ops->reset(ctx, &svc);
            CHECK(!mach.dsp_event_halted);
            mad2_dsp_backend_destroy(&mach.mad2, ops);
            continue;
        }

        if (mach.mad2.model->asic.has_rs232) {
            test_event_x80(&mach, ops, ctx, &svc);
            mad2_dsp_backend_destroy(&mach.mad2, ops);
            continue;
        }
        if (mach.mad2.model->asic.has_irda) {
            test_event_irda(&mach, ops, ctx, &svc);
            mad2_dsp_backend_destroy(&mach.mad2, ops);
            continue;
        }
        CHECK(!ops->irda_attach(ctx, NULL));
        test_event_aux_control(&mach, ops, ctx, &svc, version);
        if (version == 6)
            test_rom6_voice_cancel(&mach, ops, ctx, &svc);
        const uint64_t tone_commit = mach.mad2.rtc_mono + 96u;
        const uint64_t first_audio = tone_commit - tone_commit % 1625u + 1625u;
        emu_set_pcm_sink(&mach.mad2, event_tone_sink);
        emu_set_pcm_source(&mach.mad2, event_mic_source);
        event_tone_frames = event_tone_nonzero = 0;
        event_mic_reads = 0;
        mad2_write(&mach, 0, hpi + 0xacu, 2, version == 4 ? 0x0003u : 0x00e1u);
        mad2_write(&mach, 0, hpi + 0xaeu, 2, 0x0e10u);
        mad2_write(&mach, 0, hpi + 0xb6u, 2, 0x7fffu);
        /* Enable the handset earpiece on both ROM4 and ROM6 boards. */
        mad2_write(&mach, 0, hpi + 0xa8u, 2, 0x860au);
        mad2_write(&mach, 0, hpi + 0xe0u, 2, 1u);
        mad2_write(&mach, 0, 0x30001u, 1, 4u);
        mach.mad2.rtc_mono = first_audio + 1625u;
        ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
        CHECK(event_tone_frames == 2u && event_tone_nonzero == 1u);
        CHECK(event_mic_reads == 0u);
        emu_set_pcm_source(&mach.mad2, NULL);
        CHECK(event_tone_last_cycle == first_audio + 1625u);
        CHECK(version == 6 ? event_tone_last_sample < 0 : event_tone_last_sample > 0);
        CHECK(mach.mad2.pcm_rate == 8000.0);

        mad2_write(&mach, 0, 0x20009u, 1, 1u << 4);
        mad2_write(&mach, 0, hpi + 0xdcu, 2, 0xa54fu);
        mad2_write(&mach, 0, 0x30001u, 1, 4u);
        CHECK(mad2_read(&mach, 0, hpi + 0xdcu, 2, 0) == 0u);
        CHECK(mach.mad2.irq_pending & (1u << 4));
        ops->inspect_event(ctx, &event);
        CHECK(!event.halted && event.host_payload_status == 0xa5u);
        if (version == 4) {
            mad2_write(&mach, 0, 0x20009u, 1, 1u << 4);
            mad2_write(&mach, 0, hpi + 0xdcu, 2, 0x013eu);
            mad2_write(&mach, 0, 0x30001u, 1, 4u);
            CHECK(mad2_read(&mach, 0, hpi + 0xdcu, 2, 0) == 0u);
            CHECK(mach.mad2.irq_pending & (1u << 4));
            ops->inspect_event(ctx, &event);
            CHECK(!event.halted && event.rom4_traffic_audio_enabled);
        } else {
            mad2_write(&mach, 0, 0x20009u, 1, 1u << 4);
            mad2_write(&mach, 0, hpi + 0xdcu, 2, 0x013eu);
            mad2_write(&mach, 0, 0x30001u, 1, 4u);
            CHECK(mad2_read(&mach, 0, hpi + 0xdcu, 2, 0) == 0u);
            CHECK(mach.mad2.irq_pending & (1u << 4));
            ops->inspect_event(ctx, &event);
            CHECK(!event.halted && !event.codec_mic_open);
        }
        void *tone_snapshot = malloc(snapshot_size);
        CHECK(tone_snapshot != NULL);
        if (tone_snapshot) {
            CHECK(ops->snapshot_save(ctx, tone_snapshot, snapshot_size) == 0);
            mad2_write(&mach, 0, hpi + 0xdcu, 2, 0x004fu);
            mad2_write(&mach, 0, 0x30001u, 1, 4u);
            ops->inspect_event(ctx, &event);
            CHECK(!event.halted && event.host_payload_status == 0u);
            if (version == 4) {
                mad2_write(&mach, 0, hpi + 0xdcu, 2, 0x003eu);
                mad2_write(&mach, 0, 0x30001u, 1, 4u);
                ops->inspect_event(ctx, &event);
                CHECK(!event.halted && !event.rom4_traffic_audio_enabled);
            }
            mach.mad2.rtc_mono = first_audio + 2u * 1625u;
            ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
            const int16_t next_sample = event_tone_last_sample;
            CHECK(ops->snapshot_load(ctx, tone_snapshot, snapshot_size, &svc) == 0);
            ops->inspect_event(ctx, &event);
            CHECK(event.host_payload_status == 0xa5u);
            CHECK(event.rom4_traffic_audio_enabled == (version == 4));
            event_tone_frames = 0;
            ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
            CHECK(event_tone_frames == 1u && event_tone_last_sample == next_sample);

            /* A new key can replace the oscillator before the next edge.
             * That edge still presents the old word held by the DAC. */
            mach.mad2.rtc_mono = first_audio + 3u * 1625u;
            ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
            const int16_t uninterrupted_sample = event_tone_last_sample;
            mach.mad2.rtc_mono = first_audio + 1625u;
            CHECK(ops->snapshot_load(ctx, tone_snapshot, snapshot_size, &svc) == 0);
            event_tone_frames = 0;
            mad2_write(&mach, 0, hpi + 0xaeu, 2, 0x4000u);
            mad2_write(&mach, 0, hpi + 0xe0u, 2, 1u);
            mad2_write(&mach, 0, 0x30001u, 1, 4u);
            mach.mad2.rtc_mono = first_audio + 2u * 1625u;
            ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
            CHECK(event_tone_last_sample == next_sample);
            mach.mad2.rtc_mono = first_audio + 3u * 1625u;
            ops->advance_to(ctx, &svc, mach.mad2.rtc_mono);
            CHECK(event_tone_last_sample != 0 && event_tone_last_sample != uninterrupted_sample);
            free(tone_snapshot);
        }
        emu_set_pcm_sink(&mach.mad2, NULL);

        if (version == 6) {
            const uint64_t before_survey = mach.mad2.rtc_mono;
            void *survey_snapshot = malloc(snapshot_size);
            CHECK(survey_snapshot != NULL);
            if (!survey_snapshot)
                abort();
            CHECK(ops->snapshot_save(ctx, survey_snapshot, snapshot_size) == 0);
            const unsigned head = mad2_read(&mach, 0, hpi + 0xa6u, 2, 0);
            const unsigned tail = (head + 3u) % BOOT_MDI_SEND_TAIL;
            mad2_write(&mach, 0, hpi + 2u * head, 2, mdi_frame_word(0x55, 4));
            mad2_write(&mach, 0, hpi + 2u * ((head + 1u) % BOOT_MDI_SEND_TAIL), 2, 0x0305u);
            mad2_write(&mach, 0, hpi + 2u * ((head + 2u) % BOOT_MDI_SEND_TAIL), 2, 0u);
            mad2_write(&mach, 0, hpi + 0xa4u, 2, tail);
            mad2_write(&mach, 0, 0x20008u, 1, 2u);
            for (unsigned i = 0; i < 128u &&
                 mad2_read(&mach, 0, hpi + 0xa6u, 2, 0) == head; ++i) {
                const uint64_t due = ops->next_wake(ctx, &svc);
                if (due == UINT64_MAX)
                    break;
                mach.mad2.rtc_mono = due;
                ops->advance_to(ctx, &svc, due);
            }
            CHECK(!mach.dsp_event_halted);
            CHECK(mad2_read(&mach, 0, hpi + 0xa6u, 2, 0) == tail);
            CHECK(ops->next_wake(ctx, &svc) > mach.mad2.rtc_mono);
            CHECK(ops->next_wake(ctx, &svc) != UINT64_MAX);
            mach.mad2.rtc_mono = before_survey;
            CHECK(ops->snapshot_load(ctx, survey_snapshot, snapshot_size, &svc) == 0);
            free(survey_snapshot);
        }

        /* Reset with a pending MDI command. An old epoch may neither
         * consume it nor post its reply after the worker is reset. */
        mad2_write(&mach, 0, hpi + 48u, 4, 0x02700d00u);
        mad2_write(&mach, 0, hpi + 0xa4u, 2, 26u);
        mad2_write(&mach, 0, 0x20008u, 1, 2);
        const uint64_t old_deadline = ops->next_wake(ctx, &svc);
        CHECK(old_deadline > mach.mad2.rtc_mono && old_deadline != UINT64_MAX);
        if (version == 4) {
            const uint64_t short_rtc = mach.mad2.rtc_mono;
            mad2_write(&mach, 0, hpi + 0xdcu, 2, 0x7feeu);
            CHECK(!mach.dsp_event_halted);
            mad2_write(&mach, 0, 0x30001u, 1, 4u);
            CHECK(mach.dsp_event_halted && ops->next_wake(ctx, &svc) == UINT64_MAX);
            CHECK(mad2_read(&mach, 0, hpi + 0xdcu, 2, 0) == 0x7feeu);
            ops->inspect_event(ctx, &event);
            CHECK(event.halted && event.halt_rtc == short_rtc && event.halt_header == 0x02eeu);
            CHECK(event.halt_short_word == 0x7feeu);
            CHECK(event.mdi_consumer == 24u && event.mdi_producer == 26u);
            void *short_snapshot = malloc(snapshot_size);
            CHECK(short_snapshot != NULL);
            if (short_snapshot) {
                CHECK(ops->snapshot_save(ctx, short_snapshot, snapshot_size) == 0);
                ops->reset(ctx, &svc);
                CHECK(!mach.dsp_event_halted);
                CHECK(ops->snapshot_load(ctx, short_snapshot, snapshot_size, &svc) == 0);
                ops->inspect_event(ctx, &event);
                CHECK(event.halted && event.halt_rtc == short_rtc && event.halt_short_word == 0x7feeu);
                free(short_snapshot);
            }
        }
        ops->reset(ctx, &svc);
        ops->inspect_event(ctx, &event);
        CHECK(!event.halted && event.host_payload_status == 0u);
        CHECK(!event.rom4_traffic_audio_enabled);
        CHECK(ops->next_wake(ctx, &svc) == UINT64_MAX);
        mach.mad2.rtc_mono = old_deadline;
        ops->advance_to(ctx, &svc, old_deadline);
        CHECK(mad2_read(&mach, 0, hpi + 0xa4u, 2, 0) == 0);
        CHECK(mad2_read(&mach, 0, hpi + 0xa6u, 2, 0) == 0);
        CHECK(mad2_read(&mach, 0, hpi + 0x112u, 2, 0) == 0);
        CHECK(ops->next_wake(ctx, &svc) == UINT64_MAX);
        mad2_dsp_backend_destroy(&mach.mad2, ops);
    }
}

static void test_mdi_aux_control(void)
{
    DspBootAuxControl control = {0};
    Dsp54CobbaPar parallel = {0};
    uint16_t shared[BOOT_MDI_SEND_HEAD + 1u] = {
        [BOOT_MDI_SEND_TAIL - 1u] = mdi_frame_word(0x4c, 4),
        [0] = 0x0080u, [1] = 0x0104u,
        [BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1u, [BOOT_MDI_SEND_TAIL] = 1,
    };
    CHECK(!dsp_boot_mdi_aux_control_ready(shared, false));
    CHECK(!dsp_boot_mdi_aux_control(&control, shared, false));
    CHECK(control.edge == 0 && shared[BOOT_MDI_SEND_HEAD] == BOOT_MDI_SEND_TAIL - 1u);
    shared[BOOT_MDI_SEND_TAIL] = 2;
    shared[0] |= 0x0100u;
    CHECK(!dsp_boot_mdi_aux_control_ready(shared, false));
    CHECK(!dsp_boot_mdi_aux_control(&control, shared, false));
    shared[0] &= (uint16_t)~0x0100u;
    CHECK(dsp_boot_mdi_aux_control_ready(shared, false));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == BOOT_MDI_SEND_TAIL - 1u);
    CHECK(dsp_boot_mdi_aux_control(&control, shared, false));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 2u && control.mode == 2u);
    CHECK(control.pending == 0x0880u && control.scale_slow == 21u && control.scale_fast == 866u);
    unsigned rtc = 5u;
    for (unsigned elapsed; (elapsed = dsp_boot_aux_control_step(&control, &parallel, 6));) {
        if (rtc == 14u)
            CHECK(control.pa0_strobe && parallel.latch[6] == 0xc01cu);
        if (rtc == 34u)
            CHECK(!control.pa0_strobe && parallel.latch[6] == 0x4000u);
        rtc += elapsed;
    }
    CHECK(rtc == 104u && parallel.nwr_port == 5u);
    CHECK(control.pending == 0 && control.edge == 0 && control.pa0_strobe);
    CHECK(control.pa1_status == 0x0700u && control.pa2_control_enabled);

    /* NME-3 serial setup, split at the end of the ring. */
    shared[BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1u;
    shared[0] = 0x028c;
    shared[1] = 0x01ff;
    shared[BOOT_MDI_SEND_TAIL] = 1;
    CHECK(!dsp_boot_mdi_rom4_aux_active(&control, shared));
    shared[BOOT_MDI_SEND_TAIL] = 2;
    shared[1]--;
    CHECK(!dsp_boot_mdi_rom4_aux_active(&control, shared));
    shared[1]++;
    CHECK(!dsp_boot_mdi_aux_control(&control, shared, false));
    CHECK(dsp_boot_mdi_rom4_aux_active(&control, shared));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 2u && control.edge == 0 &&
          control.pending == 0x028cu && control.scale_fast == UINT16_MAX);
    CHECK(dsp_boot_aux_control_valid(&control, 4, false));
    CHECK(!dsp_boot_aux_control_valid(&control, 6, false));
    CHECK(!dsp_boot_aux_control_valid(&control, 4, true));
    CHECK(!dsp_boot_mdi_rom4_aux_active(&control, shared));
}

static void test_mdi_rom4_traffic_power(void)
{
    DspBootMdi mdi = {0};
    uint16_t shared[DSP_HPI_WORD_COUNT] = {
        [BOOT_MDI_SEND_TAIL - 1] = 0x041fu, [0] = 0x000cu, [1] = 0x050cu,
        [BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1,
        [BOOT_MDI_SEND_TAIL] = 1,
    };
    CHECK(!dsp_boot_mdi_tx_control(&mdi, shared, 4u, true));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == BOOT_MDI_SEND_TAIL - 1);
    shared[BOOT_MDI_SEND_TAIL] = 2;
    CHECK(dsp_boot_mdi_tx_control(&mdi, shared, 4u, true));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 2);
    CHECK(mdi.traffic_tx_power == 5 && mdi.access_tx_power == 0);
    shared[BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1;
    shared[1] = 0x056cu;
    CHECK(dsp_boot_mdi_tx_control(&mdi, shared, 4u, true));
    CHECK(mdi.traffic_tx_power == 5 && mdi.tx_control[1] == 0x056cu);
    shared[BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1;
    shared[0] = 4u;
    shared[1] = 0x072cu;
    CHECK(!dsp_boot_mdi_tx_control(&mdi, shared, 4u, true));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == BOOT_MDI_SEND_TAIL - 1);
    CHECK(dsp_boot_mdi_tx_control(&mdi, shared, 4u, false));
    CHECK(mdi.traffic_tx_power == 5 && mdi.access_tx_power == 7);

    shared[BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1;
    shared[0] = 0x000du;
    shared[1] = 0x0900u;
    CHECK(!dsp_boot_mdi_tx_control(&mdi, shared, 6u, true));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == BOOT_MDI_SEND_TAIL - 1);
    CHECK(dsp_boot_mdi_tx_control(&mdi, shared, 4u, true));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 2 && mdi.tx_control[1] == 0x0900u);
    CHECK(mdi.traffic_tx_power == 9 && mdi.access_tx_power == 7);

    shared[BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1;
    shared[0] = 0x0007u;
    shared[1] = 0x133fu;
    CHECK(dsp_boot_mdi_tx_control(&mdi, shared, 4u, true));
    CHECK(mdi.traffic_tx_power == 9 && mdi.access_tx_power == 0x13u);
}

static void test_mdi_csd_partial_and_wrapped(void)
{
    uint16_t shared[DSP_HPI_WORD_COUNT] = {
        [BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1u,
        [BOOT_MDI_SEND_TAIL] = 15u,
        [BOOT_MDI_SEND_TAIL - 1u] = 0x2050u,
        [0] = 0x00d9u, [1] = 0xf91fu,
    };
    uint8_t record[DSP_BOOT_CSD_RECORD_BYTES] = {0xffu};
    CHECK(!dsp_boot_mdi_peek_csd(shared, 0xd9u, record));
    CHECK(record[0] == 0xffu);
    shared[BOOT_MDI_SEND_TAIL] = 16u;
    CHECK(!dsp_boot_mdi_peek_csd(shared, 0xdau, record));
    CHECK(!dsp_boot_mdi_peek_csd(shared, 0xc1u, record));
    CHECK(dsp_boot_mdi_peek_csd(shared, 0xd9u, record) == 17u);
    CHECK(record[0] == 0 && record[1] == 0xd9u &&
          record[2] == 0xf9u && record[3] == 0x1fu && record[31] == 0);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == BOOT_MDI_SEND_TAIL - 1u);
    shared[0] = 0x02d9u;
    CHECK(!dsp_boot_mdi_peek_csd(shared, 0xd9u, record));
}

static void test_mdi_csd_release_drain(void)
{
    uint16_t shared[DSP_HPI_WORD_COUNT] = {0};
    const unsigned cap = BOOT_MDI_SEND_TAIL;
    const unsigned head = cap - 3u;
    const unsigned next = (head + 17u) % cap;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)head;
    shared[head] = mdi_frame_word(0x50u, DSP_BOOT_CSD_RECORD_BYTES);
    shared[(head + 1u) % cap] = 0x01d9u;

    shared[BOOT_MDI_SEND_TAIL] = (uint16_t)((head + 16u) % cap);
    dsp_boot_mdi_discard_released_csd(shared, 0xd9u);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    shared[BOOT_MDI_SEND_TAIL] = (uint16_t)((next + 2u) % cap);
    shared[next] = mdi_frame_word(0x4au, 2u);
    dsp_boot_mdi_discard_released_csd(shared, 0xdau);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    dsp_boot_mdi_discard_released_csd(shared, 0xd9u);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == next);
}

static void test_csd_uplink_queue_follows_air_diagonal(void)
{
    const uint8_t sabm[DSP_BOOT_CSD_RECORD_BYTES] = {0u, 0xd9u, 0xf9u, 0x1fu};
    uint8_t bits[GSM_TCH_F96_BURST_BITS];
    uint8_t expected[GSM_TCH_F96_INFO_BITS];
    uint8_t decoded[GSM_TCH_F96_INFO_BITS];
    DspBootCsdTx tx = {0};
    GsmTchF96Rx rx = {0};

    CHECK(dsp_boot_csd_queue_uplink(&tx, 0xd9u, false, sabm, sizeof sabm));
    CHECK(!dsp_boot_csd_queue_uplink(&tx, 0xd9u, false, sabm, sizeof sabm));
    CHECK(dsp_boot_csd_uplink_burst(&tx, 11u, bits) && tx.queued);
    CHECK(!dsp_boot_csd_uplink_burst(&tx, 12u, bits) && tx.queued);
    CHECK(dsp_boot_csd_encode_uplink(0xd9u, false, sabm, sizeof sabm, expected));
    bool decoded_sabm = false;
    for (uint64_t frame = 13u; frame <= 36u; ++frame) {
        if (!dsp_boot_csd_uplink_burst(&tx, frame, bits))
            continue;
        CHECK(!tx.queued);
        if (gsm_tch_f96_rx_burst(&rx, frame, bits, 0u, decoded) &&
            !memcmp(decoded, expected, sizeof expected))
            decoded_sabm = true;
    }
    CHECK(decoded_sabm);
    /* A transparent frame uses all 30 octets, including the RLP FCS positions. */
    uint8_t raw[DSP_BOOT_CSD_RECORD_BYTES] = {0u, 0xd9u, 0x01u, [29] = 0x37u, [31] = 0x80u};
    uint8_t reply[sizeof raw];
    CHECK(dsp_boot_csd_encode_uplink(0xd9u, true, raw, sizeof raw, expected));
    CHECK(expected[0] == 1u && !expected[7] && !expected[232] && expected[239] == 1u);
    dsp_boot_csd_decode_downlink(0xd9u, true, expected, reply);
    CHECK(reply[0] == 0xd9u && !reply[1] && !memcmp(reply + 2, raw + 2, sizeof raw - 2));
    CHECK(!dsp_boot_csd_uplink_burst(&tx, 11u, bits));
}

static void test_csd_downlink_waits_for_full_receive_diagonal(void)
{
    DspBootCsdRx rx = {0};
    uint8_t idle[GSM_TCH_F96_GROUP_BURSTS][GSM_TCH_F96_BURST_BITS];
    gsm_tch_f96_idle_bursts(idle);
    unsigned published = 0;
    for (uint32_t frame = 0; frame < 40u; ++frame) {
        const uint64_t ordinal = gsm_tch_f96_traffic_ordinal(frame);
        if (!ordinal)
            continue;
        int8_t samples[GSM_TCH_F96_BURST_BITS];
        for (unsigned bit = 0; bit < GSM_TCH_F96_BURST_BITS; ++bit)
            samples[bit] = idle[(ordinal - 1u) % GSM_TCH_F96_GROUP_BURSTS][bit] ? -127 : 127;
        if (dsp_boot_csd_receive(&rx, 0xd9u, false, frame, samples, 0u, 12u * (frame + 1u))) {
            CHECK(ordinal == GSM_TCH_F96_BURSTS);
            ++published;
        }
    }
    CHECK(published == 1u && rx.record[0] == 0xd9u && rx.record[1] == 0u);
    CHECK(rx.record[2] == 0xf8u && rx.record[3] == 0x3du);
    CHECK(rx.captured_rtc != 0u);
    CHECK(!dsp_boot_csd_receive(&rx, 0xdau, false, 42u, NULL, 0u, 600u));
    CHECK(rx.channel == 0xdau && !rx.captured_rtc);
}

static void test_mdi_rom6_traffic_cipher(void)
{
    uint16_t shared[DSP_HPI_WORD_COUNT] = {
        [BOOT_MDI_SEND_TAIL - 1] = 0x0c14u,
        [0] = 0x0300u, [1] = 0x0123u, [2] = 0x4567u, [3] = 0x89abu, [4] = 0xcdefu,
        [BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1,
        [BOOT_MDI_SEND_TAIL] = 6,
    };
    const uint8_t expected[] = {0xcd, 0xef, 0x89, 0xab, 0x45, 0x67, 0x01, 0x23};
    uint8_t enabled = 0;
    uint8_t key[sizeof expected] = {0};
    CHECK(!dsp_boot_mdi_cipher(shared, 4, key, &enabled));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == BOOT_MDI_SEND_TAIL - 1 && !enabled);
    CHECK(dsp_boot_mdi_cipher(shared, 6, key, &enabled));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 6 && enabled);
    CHECK(!memcmp(key, expected, sizeof key));

    shared[BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1;
    shared[0] = 0x0017u;
    CHECK(dsp_boot_mdi_cipher(shared, 6, key, &enabled));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 6 && !enabled);
    const uint8_t clear[sizeof expected] = {0};
    CHECK(!memcmp(key, clear, sizeof key));

    const unsigned head = BOOT_MDI_SEND_TAIL - 1u;
    shared[BOOT_MDI_SEND_HEAD] = head;
    shared[head] = mdi_frame_word(0x14, 10u);
    shared[0] = 0x0200u;
    shared[5] = mdi_frame_word(0x1b, 26u);
    shared[BOOT_MDI_SEND_TAIL] = 4u;
    CHECK(!dsp_boot_mdi_cipher(shared, 6, key, &enabled));
    shared[BOOT_MDI_SEND_TAIL] = 6u;
    CHECK(!dsp_boot_mdi_cipher(shared, 4, key, &enabled));
    CHECK(dsp_boot_mdi_cipher(shared, 6, key, &enabled));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 5u && enabled);
    CHECK(!memcmp(key, expected, sizeof key));

    shared[6] = 0x0080u;
    shared[7] = 0x013fu;
    shared[18] = 0x0600u;
    shared[19] = mdi_frame_word(0x46, 6);
    uint8_t channel = 0, words = 0;
    uint8_t block[BOOT_MDI_XCCH_SIZE] = {0};
    shared[BOOT_MDI_SEND_TAIL] = 18u;
    CHECK(!dsp_boot_mdi_peek_xcch(shared, 6, &channel, block, &words));
    shared[BOOT_MDI_SEND_TAIL] = 20u;
    CHECK(dsp_boot_mdi_peek_xcch(shared, 6, &channel, block, &words));
    CHECK(words == 14u && channel == 0x80u);
    CHECK(block[0] == 0x01u && block[1] == 0x3fu && block[22] == 0x06u);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 5u);
}

static void test_mdi_rom6_radio_status(void)
{
    const unsigned head = BOOT_MDI_SEND_TAIL - 1u;
    uint16_t shared[DSP_HPI_WORD_COUNT] = {
        [BOOT_MDI_SEND_TAIL - 1u] = 0x0270u,
        [BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1u,
        [0] = 0x10c0u,
    };
    uint8_t reply[BOOT_MDI_ROM6_RADIO_STATUS_SIZE] = {0};
    const uint8_t expected[] = {0x10, 0, 0xff, 0xa7, 5, 45};
    CHECK(!dsp_boot_mdi_rom6_radio_status(shared, 0xffa7u, 5, 45, reply));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    shared[BOOT_MDI_SEND_TAIL] = 1;
    shared[0] = 0x11c0u;
    CHECK(!dsp_boot_mdi_rom6_radio_status(shared, 0xffa7u, 5, 45, reply));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    shared[0] = 0x10c0u;
    CHECK(dsp_boot_mdi_rom6_radio_status(shared, 0xffa7u, 5, 45, reply));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 1);
    CHECK(!memcmp(reply, expected, sizeof reply));
}

static void test_mdi_rom6_radio_controls(void)
{
    test_mdi_rom6_traffic_cipher();
    test_mdi_rom6_radio_status();
}

static void test_mdi_setup_wrap(void)
{
    DspBootMdi mdi = {0};
    uint16_t shared[DSP_HPI_WORD_COUNT] = {
        [81] = 0x0805u, [0] = 0x1e14u, [1] = 0x00f4u,
        [2] = 1u, [3] = 0x0300u,
        [BOOT_MDI_SEND_HEAD] = 81u, [BOOT_MDI_SEND_TAIL] = 3u,
    };
    CHECK(!dsp_boot_mdi_setup(&mdi, shared));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 81);
    shared[BOOT_MDI_SEND_TAIL] = 4;
    CHECK(dsp_boot_mdi_setup(&mdi, shared));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 4);
    CHECK(mdi.config_f4.parameter == 0x1e14u && mdi.config_f4.payload[0] == 0x0300u);
    CHECK(mdi.parallel.nwr_port == 0);
}

static void test_mdi_local_code_status(void)
{
    /* Ring wraps after the command. The next command belongs to the
     * next dispatch. The stock 7110 and 6210 leave different padding. */
    static const uint16_t payloads[][3] = {
        {0x1234, 0xd0f0, 0x1300}, {0x9876, 0xd0f0, 0x1300},
        {0x1234, 0xd000, 0xf000}, {0x9876, 0xd000, 0xf000},
        {0x8000, 0, 0}, {0, 0x0080, 0}, {0, 0, 0x0001},
    };
    const uint8_t status[] = {0x36, 2, 1, 0};
    const uint8_t serial[4] = {0};
    DspBootMdi mdi = {0};
    Dsp54CobbaRegs cobba = {0};
    uint8_t reply[BOOT_MDI_SIMLOCK_SIZE];
    for (unsigned rom = 4; rom <= 6; rom += 2) {
        uint16_t shared[DSP_HPI_WORD_COUNT] = {
            [81] = 0x0870, [0] = 0x1806, [4] = 0x0270, [5] = 0x0a09,
            [BOOT_MDI_SEND_HEAD] = 81, [BOOT_MDI_SEND_TAIL] = 3,
        };
        memset(reply, 0x5a, sizeof reply);
        shared[1] = 0xffff;
        CHECK(dsp_boot_mdi_dispatch(&mdi, &cobba, shared, rom, serial, 0, reply)
              == DSP_BOOT_MDI_UNHANDLED);
        shared[BOOT_MDI_SEND_TAIL] = 6;
        shared[81] = 0x0670;
        CHECK(dsp_boot_mdi_dispatch(&mdi, &cobba, shared, rom, serial, 0, reply)
              == DSP_BOOT_MDI_UNHANDLED);
        shared[81] = 0x0870;
        shared[1] = shared[2] = 0x7777;
        shared[3] = 0x7700;
        CHECK(dsp_boot_mdi_dispatch(&mdi, &cobba, shared, rom, serial, 0, reply)
              == DSP_BOOT_MDI_UNHANDLED);
        CHECK(shared[BOOT_MDI_SEND_HEAD] == 81 && reply[0] == 0x5a);
        for (unsigned i = 0; i < sizeof payloads / sizeof payloads[0]; ++i) {
            shared[BOOT_MDI_SEND_HEAD] = 81;
            memcpy(shared + 1, payloads[i], sizeof payloads[i]);
            CHECK(dsp_boot_mdi_dispatch(&mdi, &cobba, shared, rom, serial, 0, reply)
                  == DSP_BOOT_MDI_SEND_CODE_STATUS);
            CHECK(!memcmp(reply, status, sizeof status) && reply[4] == 0x5a);
            CHECK(shared[BOOT_MDI_SEND_HEAD] == 4 && shared[BOOT_MDI_SEND_TAIL] == 6);
        }
        CHECK(dsp_boot_mdi_dispatch(&mdi, &cobba, shared, rom, serial, 0, reply)
              == DSP_BOOT_MDI_SEND_VERSION);
        CHECK(shared[BOOT_MDI_SEND_HEAD] == 6 && reply[3] == rom);
    }
}

static void test_mdi_identity_records(void)
{
    test_mdi_local_code_status();
    const uint8_t serial[4] = {0x01, 0x23, 0x45, 0x67};
    const uint8_t bcd[8] = {0x35, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0xff};
    for (unsigned algo = 0x82; algo <= 0x83; ++algo) {
        DspBootMdi mdi = { .seed = {0x12, 0x34, 0x56, 0x78}, .algo = algo };
        uint16_t shared[DSP_HPI_WORD_COUNT] = {
            [81] = 0x0e70, [0] = 0x140c,
            [BOOT_MDI_SEND_HEAD] = 81, [BOOT_MDI_SEND_TAIL] = 6,
        };
        uint8_t plain[12] = {0};
        uint8_t encrypted[12];
        memcpy(plain, mdi.seed, sizeof mdi.seed);
        calcul_ppm_crc(plain);
        CHECK(calcul_encode(plain, algo, CALCUL_MODE_FLASH, serial, encrypted));
        for (unsigned i = 0; i < 6; ++i)
            shared[1 + i] = (uint16_t)(encrypted[2 * i] << 8 | encrypted[2 * i + 1]);
        CHECK(!dsp_boot_mdi_identity_record(&mdi, shared, serial));
        CHECK(shared[BOOT_MDI_SEND_HEAD] == 81);
        shared[BOOT_MDI_SEND_TAIL] = 7;
        CHECK(dsp_boot_mdi_identity_record(&mdi, shared, serial) == DSP_BOOT_IDENTITY_FAID);
        CHECK(shared[BOOT_MDI_SEND_HEAD] == 7 && mdi.faid_valid);
        shared[BOOT_MDI_SEND_HEAD] = 81;
        mdi.seed[0] ^= 1;
        CHECK(dsp_boot_mdi_identity_record(&mdi, shared, serial) == DSP_BOOT_IDENTITY_FAID);
        CHECK(!mdi.faid_valid);

        const uint8_t header[] = {0x79, 0x29};
        memset(plain, 0, sizeof plain);
        memcpy(plain, header, sizeof header);
        memcpy(plain + 2, bcd, 7);
        plain[9] = algo == 0x82 ? 0xff : 0;
        CHECK(calcul_encode(plain, algo, CALCUL_MODE_IMEI, serial, encrypted));
        shared[7] = 0x1670;
        shared[8] = 0x1514;
        for (unsigned i = 0; i < 6; ++i)
            shared[9 + i] = (uint16_t)(encrypted[2 * i] << 8 | encrypted[2 * i + 1]);
        for (unsigned i = 0; i < 4; ++i)
            shared[15 + i] = (uint16_t)(bcd[2 * i] << 8 | bcd[2 * i + 1]);
        shared[BOOT_MDI_SEND_TAIL] = 19;
        CHECK(dsp_boot_mdi_identity_record(&mdi, shared, serial) == DSP_BOOT_IDENTITY_IMEI);
        CHECK(shared[BOOT_MDI_SEND_HEAD] == 19 && mdi.imei_valid);
        shared[BOOT_MDI_SEND_HEAD] = 7;
        shared[15] ^= 1;
        CHECK(dsp_boot_mdi_identity_record(&mdi, shared, serial) == DSP_BOOT_IDENTITY_IMEI);
        CHECK(!mdi.imei_valid);
    }
}

static void test_mdi_simlock_reply(void)
{
    const uint8_t serial[4] = {0x01, 0x23, 0x45, 0x67};
    DspBootMdi mdi = { .algo = 0x83 };
    uint16_t shared[DSP_HPI_WORD_COUNT] = {
        [80] = 0x1a70, [81] = 0x1618,
        [BOOT_MDI_SEND_HEAD] = 80, [BOOT_MDI_SEND_TAIL] = 11,
        [BOOT_MDI_RECV_TAIL] = 0xe3, [BOOT_MDI_RECV_HEAD] = 0x80,
    };
    uint8_t decoded[12] = {0x12, 0x34, [10] = 0x54, [11] = 0xc2};
    uint8_t encrypted[24];
    uint8_t reply[BOOT_MDI_SIMLOCK_SIZE];
    CHECK(calcul_encode(decoded, mdi.algo, CALCUL_MODE_SIMLOCK, serial, encrypted));
    memcpy(encrypted + 12, encrypted, 12);
    for (unsigned i = 0; i < 12; ++i)
        shared[i] = (uint16_t)(encrypted[2 * i] << 8 | encrypted[2 * i + 1]);
    CHECK(!dsp_boot_mdi_simlock(&mdi, shared, serial, reply));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 80);
    shared[BOOT_MDI_SEND_TAIL] = 12;
    CHECK(dsp_boot_mdi_simlock(&mdi, shared, serial, reply));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 12 && mdi.simlock_valid);
    CHECK(reply[0] == 0x35 && reply[1] == 0x32 && reply[2] == 0 && reply[3] == 0);
    CHECK(!memcmp(reply + 4, decoded, 10) && !memcmp(reply + 16, decoded, 10));
    CHECK(reply[14] == 0 && reply[15] == 0 && reply[26] == 0 && reply[27] == 0);
    CHECK(!memcmp(reply + 28, encrypted, sizeof encrypted));

    CHECK(!dsp_boot_mdi_post_reply(shared, reply, sizeof reply));
    CHECK(shared[0xe3] == 0 && shared[BOOT_MDI_RECV_TAIL] == 0xe3);
    shared[BOOT_MDI_RECV_HEAD] = 0xe3;
    CHECK(dsp_boot_mdi_post_reply(shared, reply, sizeof reply));
    CHECK(shared[0xe3] == 0x3474 && shared[0x80] == 0x3532);
    CHECK(shared[BOOT_MDI_RECV_TAIL] == 0x9a && shared[BOOT_MDI_RECV_HEAD] == 0xe3);

    decoded[10] ^= 1;
    CHECK(calcul_encode(decoded, mdi.algo, CALCUL_MODE_SIMLOCK, serial, encrypted + 12));
    for (unsigned i = 6; i < 12; ++i)
        shared[i] = (uint16_t)(encrypted[2 * i] << 8 | encrypted[2 * i + 1]);
    shared[BOOT_MDI_SEND_HEAD] = 80;
    CHECK(dsp_boot_mdi_simlock(&mdi, shared, serial, reply));
    CHECK(!mdi.simlock_valid && !memcmp(reply + 28, encrypted, sizeof encrypted));
}

static void test_mdi_sch_data(void)
{
    uint8_t burst[148], decoded[35], data[BOOT_MDI_SCH_DATA_SIZE];
    uint32_t frame = 0;
    uint8_t bsic = 0;
    static const uint8_t expected[] = {0x14, 0x00, 0x2d, 0x63};
    /* The successful stock 5110 candidate follows air frame 1051. Its
     * separate local frame counter is 52 in the MDI header. */
    gsm_sch_burst(1051u, 5u, burst);
    CHECK(gsm_sch_decode_burst(burst, &frame, &bsic, decoded));
    CHECK(frame == 1051u && bsic == 5u);
    dsp_boot_mdi_sch_data(data, decoded);
    CHECK(memcmp(data, expected, sizeof expected) == 0);
}
