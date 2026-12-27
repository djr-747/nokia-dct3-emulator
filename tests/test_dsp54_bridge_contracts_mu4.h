/* NPM-5 serial wire, MDI and application routing contracts. */

static void test_mu4_key_wire(void)
{
    Dsp54Mu4Link link = {0};
    Dsp54Accif serial = {0};
    uint64_t now = 10u;
    CHECK(dsp54_mu4_link_queue_key(&link, now, 11u, true));
    CHECK(dsp54_mu4_link_queue_key(&link, now, 11u, false));
    const uint16_t words[] = {0x1e00, 0x2800, 0x0009, 0xd242, 0x0001, 0x0100, 0x0b01, 0x4200};
    uint16_t checksum = 0;
    for (unsigned i = 0; i < MU4_FBUS_KEY_WORDS; ++i) {
        dsp54_mu4_link_receive_next(&link, &serial, now, 2u);
        now += 2u;
        CHECK(dsp54_accif_service(&serial, now).requests == DSP54_ACCIF_P1_RX);
        uint16_t received = 0;
        CHECK(dsp54_accif_read(&serial, &received));
        CHECK(received == (i + 1u == MU4_FBUS_KEY_WORDS ? checksum : words[i]));
        checksum ^= received;
    }
    CHECK(dsp54_mu4_link_deadline(&link, &serial) > now);
    const uint16_t wrong_ack[] = {0x1e28, 0x007f, 0x0002, 0x0001, 0x1e54};
    const uint16_t good_ack[] = {0x1e28, 0x007f, 0x0002, 0x0002, 0x1e57};
    for (unsigned i = 0; i < MU4_FBUS_ACK_WORDS; ++i)
        dsp54_mu4_link_transmitted(&link, now, wrong_ack[i]);
    CHECK(link.keys.count == 2u && link.keys.next_word == MU4_FBUS_KEY_WORDS);
    for (unsigned i = 0; i < MU4_FBUS_ACK_WORDS; ++i)
        dsp54_mu4_link_transmitted(&link, now, good_ack[i]);
    CHECK(link.keys.count == 1u && link.keys.next_word == 0u);
    CHECK(dsp54_mu4_link_deadline(&link, &serial) == now);

    /* A second peer spoke between the two edges. Replay valid and
     * invalid ACKs for the pending key-up through the entire wire parser. */
    for (unsigned i = 0; i < MU4_FBUS_KEY_WORDS; ++i) {
        dsp54_mu4_link_receive_next(&link, &serial, now, 2u);
        now += 2u;
        CHECK(dsp54_accif_service(&serial, now).requests == DSP54_ACCIF_P1_RX);
        uint16_t received = 0;
        CHECK(dsp54_accif_read(&serial, &received));
        if (i == 7u)
            CHECK(received == 0x4300u);
    }
    const uint16_t attempts[][MU4_FBUS_ACK_WORDS] = {
        {0x1e28, 0x007f, 0x0002, 0x0082, 0x1ed7}, /* stale */
        {0x1e28, 0x007f, 0x0002, 0x008b, 0x1ede}, /* reserved bit */
        {0x1e0c, 0x007f, 0x0002, 0x0083, 0x1ef2}, /* PC */
        {0x1e28, 0x007f, 0x0002, 0xd083, 0xced6}, /* D0 */
        {0x1e28, 0x007f, 0x0002, 0x0083, 0x1ed7}, /* corrupt */
        {0x1e28, 0x007f, 0x0002, 0x0083, 0x1ed6},
    };
    for (size_t n = 0; n < sizeof attempts / sizeof attempts[0]; ++n) {
        CHECK(link.keys.count == 1u && link.keys.next_word == MU4_FBUS_KEY_WORDS);
        for (unsigned i = 0; i < MU4_FBUS_ACK_WORDS; ++i)
            dsp54_mu4_link_transmitted(&link, now, attempts[n][i]);
    }
    CHECK(link.keys.count == 0u && link.keys.edge == 2u);
}

static void test_rom6_mu4_ack_retirement(void)
{
    /* NPM-5 v3.50 sends 28 D2 during playback. ROM6 transmits it and
     * retires the record, but it never goes to U101 as a 42 D2 command. */
    uint8_t frame[MU4_FBUS_APP_FRAME_MAX];
    uint16_t data[BOOT_MDI_SEND_HEAD + 1u] = {
        [BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1u,
        [BOOT_MDI_SEND_TAIL - 1u] = 0x1005u,
        [0] = 0x1e28u, 0x0000u, 0x0009u, 0x28d2u, 0xfffeu, 0xffffu, 0xff01u, 0x4100u,
    };
    data[BOOT_MDI_SEND_TAIL] = 7u;
    CHECK(!dsp_boot_rom6_take_mu4_data(data, frame, sizeof frame));
    data[BOOT_MDI_SEND_TAIL] = 8u;
    CHECK(!dsp_boot_rom6_take_mu4_data(data, frame, 14u));
    data[7] = 0x4800u;
    CHECK(!dsp_boot_rom6_take_mu4_data(data, frame, sizeof frame));
    CHECK(data[BOOT_MDI_SEND_HEAD] == BOOT_MDI_SEND_TAIL - 1u);
    data[7] = 0x4100u;
    CHECK(dsp_boot_rom6_take_mu4_data(data, frame, sizeof frame) == 15u);
    CHECK(data[BOOT_MDI_SEND_HEAD] == 8u);
    CHECK(!mu4_fbus_application_request(frame, 15u));
    data[BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1u;
    data[3] = 0x42d2u;
    CHECK(dsp_boot_rom6_take_mu4_data(data, frame, sizeof frame) == 15u);
    CHECK(mu4_fbus_application_request(frame, 15u) == 5u);

    /* The spare MDI byte must never reach the controller, even when
     * the record wraps or the sender has left a non-zero byte there. */
    data[BOOT_MDI_SEND_HEAD] = BOOT_MDI_SEND_TAIL - 1u;
    data[7] = 0x41ffu;
    data[0] = 0x1e0cu;
    CHECK(!dsp_boot_rom6_take_mu4_wire(data, frame, sizeof frame));
    data[0] = 0x1e28u;
    CHECK(!dsp_boot_rom6_take_mu4_wire(data, frame, 17u));
    CHECK(data[BOOT_MDI_SEND_HEAD] == BOOT_MDI_SEND_TAIL - 1u);
    CHECK(dsp_boot_rom6_take_mu4_wire(data, frame, sizeof frame) == 18u);
    CHECK(data[BOOT_MDI_SEND_HEAD] == 8u);
    CHECK(frame[14] == 0x41 && !frame[15]);
    for (unsigned i = 0; i < 2; ++i) {
        uint8_t checksum = 0;
        for (unsigned j = i; j < 18; j += 2)
            checksum ^= frame[j];
        CHECK(checksum == 0);
    }

    /* A real 2C reply is needed to release the CMT request semaphore.
     * The McBSP and FBUS link ACKs alone do not release it. */
    uint16_t volume[] = {9, 0x54, 1, 10, 4};
    const uint8_t expected_volume[] = {9, 0x54, 1, 10, 4};
    CHECK(mu4_fbus_copy_octets(true, 9, 0x2c, volume, 5, frame) == 5u);
    CHECK(!memcmp(frame, expected_volume, sizeof expected_volume));
    CHECK(!mu4_fbus_copy_octets(false, 9, 0x2c, volume, 5, frame));
    CHECK(!mu4_fbus_copy_octets(true, 8, 0x2c, volume, 5, frame));
    CHECK(!mu4_fbus_copy_octets(true, 9, 0x2b, volume, 5, frame));
    volume[4] = 0x104u;
    CHECK(!mu4_fbus_copy_octets(true, 9, 0x2c, volume, 5, frame));
    const uint16_t metadata[] = {0, 3, 1, 1, 1, 'A'};
    CHECK(mu4_fbus_copy_octets(false, 0, 0, metadata, 6, frame) == 6u);

    /* R061 sends a fourth length slot even at the end of a full page.
     * The handset uses only the first three variable-length entries. */
    uint16_t page[] = {6, 0x65, 1, 6, 0, 6, 1,
                       2, 'A', 0, 1, 3, 'B', 'B', 0, 2, 2, 'C', 0, 3, 0xab67};
    const size_t words = sizeof page / sizeof page[0];
    CHECK(mu4_fbus_copy_octets(true, 6, 0x3d, page, words, frame) == words);
    for (size_t i = 0; i < words; ++i)
        CHECK(frame[i] == (uint8_t)page[i]);
    page[8] |= 0x100u;
    CHECK(!mu4_fbus_copy_octets(true, 6, 0x3d, page, words, frame));
    page[8] = 'A';
    page[7] = 11;
    CHECK(!mu4_fbus_copy_octets(true, 6, 0x3d, page, words, frame));

    const unsigned head = BOOT_MDI_SEND_TAIL - 1u;
    uint16_t shared[BOOT_MDI_SEND_HEAD + 1u] = {
        [BOOT_MDI_SEND_HEAD] = head,
        [BOOT_MDI_SEND_TAIL] = 4u,
        [BOOT_MDI_SEND_TAIL - 1u] = 0x0905u,
        [0] = 0x1e28u, [1] = 0x007fu, [2] = 0x0002u, [3] = 0x0001u,
        [4] = 0xff00u,
    };
    CHECK(!dsp_boot_rom6_mu4_retire_ack(shared, NULL));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);

    shared[BOOT_MDI_SEND_TAIL] = 5u;
    shared[1] = 0x0000u;
    CHECK(!dsp_boot_rom6_mu4_retire_ack(shared, NULL));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);

    shared[1] = 0x007fu;
    CHECK(dsp_boot_rom6_take_mu4_wire(shared, frame, sizeof frame) == 10u);
    const uint8_t wire_ack[] = {0x1e, 0x28, 0, 0x7f, 0, 2, 0, 1, 0x1e, 0x54};
    CHECK(!memcmp(frame, wire_ack, sizeof wire_ack));
    shared[BOOT_MDI_SEND_HEAD] = head;
    CHECK(dsp_boot_rom6_mu4_retire_ack(shared, NULL));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 5u);

    shared[BOOT_MDI_SEND_HEAD] = head;
    uint16_t id;
    shared[3] = 0x0089u;
    CHECK(!dsp_boot_rom6_mu4_retire_ack(shared, &id));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == head);
    shared[3] = 0x0081u;
    CHECK(dsp_boot_rom6_mu4_retire_ack(shared, &id) && id == 1u);
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 5u);

    shared[BOOT_MDI_SEND_HEAD] = head;
    shared[3] = 0xd000u;
    CHECK(dsp_boot_rom6_mu4_retire_ack(shared, &id) && id == 0xd000u);

    shared[BOOT_MDI_SEND_HEAD] = head;
    shared[head] = mdi_frame_word(0x05, 10);
    shared[1] = 0x00d0u;
    shared[2] = 0x0003u;
    shared[3] = 0x0501u;
    shared[4] = 0x4100u;
    uint8_t ack[MU4_FBUS_ACK_SIZE];
    const uint8_t expected[] = {0x1e, 0, 0x28, 0x7f, 0, 2, 0xd0, 1};
    CHECK(dsp_boot_rom6_mu4_registration_ack(shared, ack));
    CHECK(shared[BOOT_MDI_SEND_HEAD] == 5u);
    CHECK(memcmp(ack, expected, sizeof expected) == 0);
}

/* With no music DSP installed, NPM-5 v3.50 sends this FBUS record three
 * times. ROM6 consumes each transmission without generating a reply. */
static void test_event_mu4_unanswered(Dct3Machine *mach, const DspOps *ops,
                                      void *ctx, DspHostServices *svc)
{
    const ModelProfile *original = mach->mad2.model;
    ModelProfile profile = *original;
    profile.asic.dsp_accif_baud = 115200;
    mach->mad2.model = &profile;
    const uint32_t hpi = DSP_HPI_HOST_BASE;
    const uint16_t tx[] = {
        mdi_frame_word(0x05, 16), 0x1e28, 0, 9, 0x28d2, 0xfffe, 0xffff, 0xff01, 0x4300,
    };
    const uint16_t rx = mad2_read(mach, 0, hpi + 2u * BOOT_MDI_RECV_TAIL, 2, 0);
    unsigned tail = mad2_read(mach, 0, hpi + 2u * BOOT_MDI_SEND_TAIL, 2, 0);
    for (unsigned attempt = 0; attempt < 3u; ++attempt) {
        for (unsigned i = 0; i < sizeof tx / sizeof *tx; ++i) {
            mad2_write(mach, 0, hpi + 2u * tail, 2, tx[i]);
            tail = (tail + 1u) % BOOT_MDI_SEND_TAIL;
        }
        mad2_write(mach, 0, hpi + 2u * BOOT_MDI_SEND_TAIL, 2, tail);
        mad2_write(mach, 0, 0x20008u, 1, 2);
        advance_boot_event(mach, ops, ctx, svc);
        DspEventStatus event;
        ops->inspect_event(ctx, &event);
        CHECK(!event.halted && event.mdi_consumer == tail);
        CHECK(strcmp(event.phase, "RESIDENT") == 0);
        CHECK(mad2_read(mach, 0, hpi + 2u * BOOT_MDI_RECV_TAIL, 2, 0) == rx);
        if (event.halted)
            break;
    }
    mach->mad2.model = original;
}
