/* ROM6 power surveys, serving scans and staged measurements. */
extern bool dsp_boot_rom6_serving_bands_contract_test(void);

static void test_rom6_pcs_sweep_and_serving(void)
{
    CHECK(dsp_boot_rom6_serving_bands_contract_test());
    uint16_t shared[BOOT_MDI_SEND_HEAD + 1u] = {0};
    const unsigned head = BOOT_MDI_SEND_TAIL - 1u;
    DspBootRom6SweepMode mode;
    shared[BOOT_MDI_SEND_HEAD] = head;
    shared[head] = mdi_frame_word(0x55, 4);
    shared[0] = 0x0408u;
    shared[BOOT_MDI_SEND_TAIL] = 1u;
    CHECK(!dsp_boot_mdi_rom6_sweep_words(shared, &mode));
    shared[BOOT_MDI_SEND_TAIL] = 2u;
    CHECK(dsp_boot_mdi_rom6_sweep_words(shared, &mode) == 3u);
    CHECK(mode == BOOT_ROM6_SWEEP_PCS);

    /* The 2100 uses the automatic sweep without a trailing zero word. */
    shared[head] = mdi_frame_word(0x55, 2);
    shared[0] = 0x0305u;
    shared[1] = mdi_frame_word(0x20, 68);
    shared[BOOT_MDI_SEND_TAIL] = 0u;
    CHECK(!dsp_boot_mdi_rom6_sweep_words(shared, &mode));
    shared[BOOT_MDI_SEND_TAIL] = 2u;
    CHECK(dsp_boot_mdi_rom6_sweep_words(shared, &mode) == 2u);
    CHECK(mode == BOOT_ROM6_SWEEP_AUTOMATIC);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    shared[0] = 0x0408u;
    CHECK(!dsp_boot_mdi_rom6_sweep_words(shared, &mode));

    /* After a saved-carrier restart the 2100 and 3410 also omit
     * the padding word on the serving scan. Leave the next frame alone. */
    shared[head] = mdi_frame_word(0x57, 2);
    CHECK(!dsp_boot_mdi_rom6_sweep_words(shared, &mode));
    shared[0] = 0x0305u;
    shared[BOOT_MDI_SEND_TAIL] = 0u;
    CHECK(!dsp_boot_mdi_rom6_sweep_words(shared, &mode));
    shared[BOOT_MDI_SEND_TAIL] = 2u;
    CHECK(dsp_boot_mdi_rom6_sweep_words(shared, &mode) == 2u);
    CHECK(mode == BOOT_ROM6_SWEEP_SERVING);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    CHECK(shared[1] == mdi_frame_word(0x20, 68));

    shared[head] = mdi_frame_word(0x57, 4);
    shared[0] = 0x0305u;
    shared[1] = 0;
    shared[BOOT_MDI_SEND_TAIL] = 1u;
    CHECK(!dsp_boot_mdi_rom6_sweep_words(shared, &mode));
    shared[BOOT_MDI_SEND_TAIL] = 2u;
    CHECK(dsp_boot_mdi_rom6_sweep_words(shared, &mode) == 3u);
    CHECK(mode == BOOT_ROM6_SWEEP_SERVING);
    shared[0] = 0x0408u;
    shared[1] = 1u;
    CHECK(!dsp_boot_mdi_rom6_sweep_words(shared, &mode));
    shared[1] = 0u;
    CHECK(dsp_boot_mdi_rom6_sweep_words(shared, &mode) == 3u);
    CHECK(mode == BOOT_ROM6_SWEEP_SERVING_PCS);
    CHECK(dsp_boot_rom6_pcs_sweep(mode));
    shared[0] = 0x0114u;
    CHECK(dsp_boot_mdi_rom6_sweep_words(shared, &mode) == 3u);
    CHECK(mode == BOOT_ROM6_SWEEP_SERVING_GSM900);
    CHECK(!dsp_boot_rom6_pcs_sweep(mode));
    shared[0] = 0x0303u;
    CHECK(dsp_boot_mdi_rom6_sweep_words(shared, &mode) == 3u);
    CHECK(mode == BOOT_ROM6_SWEEP_MANUAL);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);

    DspBootMdi mdi = {0};
    shared[head] = mdi_frame_word(0x46, 8);
    shared[0] = 0;
    shared[1] = 0;
    shared[2] = 1u;
    shared[BOOT_MDI_SEND_TAIL] = 4u;
    CHECK(!dsp_boot_mdi_serving_request(&mdi, shared, 586u, 6, false));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    CHECK(dsp_boot_mdi_serving_request(&mdi, shared, 586u, 6, true));
    CHECK(mdi.msi_carrier == 586u && shared[BOOT_MDI_SEND_HEAD] == 4u);

    /* The 2100 and 3410 select the serving carrier with three words. */
    shared[BOOT_MDI_SEND_HEAD] = head;
    shared[head] = mdi_frame_word(0x46, 6);
    shared[2] = 1u;
    shared[3] = mdi_frame_word(0x20, 68);
    shared[BOOT_MDI_SEND_TAIL] = 2u;
    CHECK(!dsp_boot_mdi_serving_request(&mdi, shared, 1u, 6, false));
    shared[BOOT_MDI_SEND_TAIL] = 4u;
    CHECK(!dsp_boot_mdi_serving_request(&mdi, shared, 586u, 6, false));
    CHECK(!dsp_boot_mdi_serving_request(&mdi, shared, 1u, 4, false));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    CHECK(dsp_boot_mdi_serving_request(&mdi, shared, 1u, 6, false));
    CHECK(mdi.msi_carrier == 1u && shared[BOOT_MDI_SEND_HEAD] == 3u);

    shared[BOOT_MDI_SEND_HEAD] = head;
    shared[head] = mdi_frame_word(0x0f, 66);
    shared[0] = 0x8400u;
    for (unsigned i = 1; i < 33u; ++i)
        shared[i] = 0xffffu;
    shared[33] = mdi_frame_word(0x20, 68);
    shared[BOOT_MDI_SEND_TAIL] = 32u;
    CHECK(!dsp_boot_mdi_serving_request(&mdi, shared, 1u, 6, false));
    shared[BOOT_MDI_SEND_TAIL] = 34u;
    shared[32] = 0;
    CHECK(!dsp_boot_mdi_serving_request(&mdi, shared, 1u, 6, false));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    shared[32] = 0xffffu;
    CHECK(dsp_boot_mdi_serving_request(&mdi, shared, 1u, 6, false));
    CHECK(mdi.neighbour_control == 0x8400u && shared[BOOT_MDI_SEND_HEAD] == 33u);

    shared[BOOT_MDI_SEND_HEAD] = head;
    shared[head] = mdi_frame_word(0x0c, 6);
    shared[0] = 1u;
    shared[1] = 0x1201u;
    shared[2] = 0x08a7u;
    shared[3] = mdi_frame_word(0x20, 68);
    shared[BOOT_MDI_SEND_TAIL] = 2u;
    DspBootAccess access = {0};
    CHECK(!dsp_boot_mdi_peek_access(shared, 6, &access));
    shared[BOOT_MDI_SEND_TAIL] = 4u;
    CHECK(!dsp_boot_mdi_peek_access(shared, 4, &access));
    const unsigned access_words = dsp_boot_mdi_peek_access(shared, 6, &access);
    CHECK(access_words == 4u);
    CHECK(access.mode == 1u && access.ra == 0x12u &&
          access.count == 1u && access.base_frame == 0x08a7u);
    dsp_boot_mdi_consume_access(shared, access_words);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 3u);
}
