#include "machine/dsp_boot_mdi.h"
#include "models/model.h"

#if DCT3_HAS_C54X
#include "dsp/mdi/mdi.h"
#include "machine/dsp_boot_mdi_internal.h"
#include "services/dct3_calcul.h"
#include <string.h>

unsigned dsp_boot_mdi_peek_cbch(const uint16_t *shared, DspBootCbchSetup *setup, unsigned version)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD], tail = shared[BOOT_MDI_SEND_TAIL];
    const unsigned words = BOOT_MDI_CBCH_WORDS + 1u;
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words ||
        shared[head] != mdi_frame_word(0x04, 2u * BOOT_MDI_CBCH_WORDS))
        return 0;
    DspBootCbchSetup request;
    for (unsigned i = 0; i < BOOT_MDI_CBCH_WORDS; ++i)
        request.words[i] = ring_word(shared, head, i + 1u);
    if (!dsp_boot_mdi_cbch_valid(&request, version) || (version != 6 && !request.words[0]))
        return 0;
    *setup = request;
    return words;
}

bool dsp_boot_mdi_cbch_valid(const DspBootCbchSetup *setup, unsigned version)
{
    const uint16_t *words = setup->words;
    /* An empty snapshot is always valid. ROM6 also sends all zeros to stop.
     * ROM4 clears the receive enable byte but retains the channel and filters. */
    if (!words[0])
        return memcmp(setup, &(DspBootCbchSetup){0}, sizeof *setup) == 0;
    if (!words[1] || words[1] >= 1024u || words[2] != 0x0305u)
        return false;
    if (version == 4) {
        /* Language count, then topic count. Five topic positions are
         * transferred even when only one topic has been marked. */
        const unsigned topics = words[3] & 0xffu;
        return (words[0] == 0x0282u || words[0] == 0x0082u) &&
               (words[3] >> 8) <= 4u && (topics == 1u || topics == 5u);
    }
    return version == 6 && words[0] == 0x0282u && words[3] == 0x0001u;
}

static bool cbch_wanted(const DspBootCbchSetup *setup, uint16_t topic, uint8_t dcs)
{
    const unsigned count = setup->words[3] & 0xffu;
    const unsigned languages = setup->words[3] >> 8;
    if (setup->words[0] != 0x0282u || count > 5u || languages > 4u)
        return false;
    /* The all-languages request has count zero. Neither unused
     * language bytes nor unused topic words have defined contents. */
    bool match = !languages;
    for (unsigned i = 0; i < languages; ++i) {
        const uint16_t pair = setup->words[4u + i / 2u];
        if ((uint8_t)(pair >> (i & 1u ? 0u : 8u)) == dcs)
            match = true;
    }
    if (!match)
        return false;
    for (unsigned i = 0; i < count; ++i)
        if (setup->words[6u + i] == topic)
            return true;
    return false;
}

bool dsp_boot_cbch_page_valid(const DspBootCbchSetup *setup, const DspBootCbchPage *page,
                              unsigned version)
{
    if (!page->next)
        return !page->serial && !page->topic && !page->page && !page->dcs;
    return version == 4 && page->next <= 4u && cbch_wanted(setup, page->topic, page->dcs);
}

/* The MCU recognises an already displayed message from its header.
 * ROM4 short command 41 cancels this page, retaining the subscription. */
bool dsp_boot_rom4_cbch_skip(DspBootCbchPage *page, uint16_t command)
{
    if (command != 0x0041u || !page->next)
        return false;
    *page = (DspBootCbchPage){0};
    return true;
}

bool dsp_boot_rom4_cbch_block(const DspBootCbchSetup *setup, DspBootCbchPage *page,
                              const uint8_t data[BOOT_MDI_XCCH_SIZE])
{
    /* TS 44.012 basic CBCH. The sequence number identifies each piece.
     * Only the first one contains the serial, topic and page (TS 23.041). */
    const unsigned sequence = data[0] & 15u;
    if ((data[0] & 0xe0u) != 0x20u || sequence > 3u ||
        (!(data[0] & 0x10u) && sequence == 3u))
        return false;
    if (!sequence) {
        const uint16_t serial = (uint16_t)(data[1] << 8 | data[2]);
        const uint16_t topic = (uint16_t)(data[3] << 8 | data[4]);
        *page = (DspBootCbchPage){0};
        if (!cbch_wanted(setup, topic, data[5]))
            return false;
        *page = (DspBootCbchPage){
            .serial = serial, .topic = topic, .page = data[6], .dcs = data[5], .next = 1,
        };
    } else {
        if (sequence != page->next)
            return false;
        ++page->next;
    }
    if (data[0] & 0x10u)
        page->next = 4u;
    return true;
}

bool dsp_boot_mdi_setup(DspBootMdi *mdi, uint16_t *shared)
{
    const unsigned producer = shared[BOOT_MDI_SEND_TAIL];
    const unsigned consumer = shared[BOOT_MDI_SEND_HEAD];
    if (producer >= BOOT_MDI_SEND_TAIL || consumer >= BOOT_MDI_SEND_TAIL ||
        producer == consumer)
        return false;
    const uint16_t frame = shared[consumer];
    const unsigned bytes = mdi_frame_len(frame);
    if (mdi_frame_opcode(frame) != 5 || (bytes != 8 && bytes != 10))
        return false;
    const unsigned words = 1u + bytes / 2u;
    if (mdi_ring_avail(producer, consumer, BOOT_MDI_SEND_TAIL) < words)
        return false;

    const unsigned selector = ring_word(shared, consumer, 2);
    const unsigned count = ring_word(shared, consumer, 3);
    const unsigned payload_words = (count + 1u) / 2u;
    DspMdiSetup *config;
    switch (selector) {
    case 0x00d0u: config = &mdi->config_d0; break;
    case 0x00f4u: config = &mdi->config_f4; break;
    default: return false;
    }
    if (!payload_words || payload_words != words - 4u || payload_words > 2u)
        return false;
    *config = (DspMdiSetup){
        .parameter = ring_word(shared, consumer, 1),
        .item_count = (uint16_t)count,
    };
    for (unsigned i = 0; i < payload_words; ++i)
        config->payload[i] = ring_word(shared, consumer, 4u + i);
    if (selector == 0x00d0u)
        cobba_parallel_latch_write(&mdi->parallel, 0x34u, config->parameter);
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((consumer + words) % BOOT_MDI_SEND_TAIL);
    return true;
}

bool dsp_boot_mdi_identity(DspBootMdi *mdi, uint16_t *shared, unsigned version,
                           const uint8_t serial[4], uint8_t response[BOOT_MDI_IDENTITY_SIZE])
{
    const unsigned producer = shared[BOOT_MDI_SEND_TAIL];
    const unsigned consumer = shared[BOOT_MDI_SEND_HEAD];
    if (producer >= BOOT_MDI_SEND_TAIL || consumer >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(producer, consumer, BOOT_MDI_SEND_TAIL) < 4 ||
        shared[consumer] != mdi_frame_word(0x70, 6) ||
        ring_word(shared, consumer, 1) != 0x1304u)
        return false;

    const uint16_t high = ring_word(shared, consumer, 2);
    const uint16_t low = ring_word(shared, consumer, 3);
    const uint8_t seed[4] = { high >> 8, high, low >> 8, low };
    const uint8_t rom4_hash[4] = { 0xa8, 0xa9, 0xaa, 0x60 };
    const uint8_t rom6_hash[4] = { 0xac, 0xad, 0xab, 0x00 };
    if (!calcul_mint_msid(version == 4 ? 0x82 : 0x83, seed, serial,
                          version == 4 ? rom4_hash : rom6_hash, response + 3))
        return false;
    response[0] = 0x34;
    response[1] = 0x0e;
    response[2] = 0;
    memcpy(mdi->seed, seed, sizeof mdi->seed);
    mdi->algo = response[3];
    mdi->faid_valid = false;
    mdi->imei_valid = false;
    mdi->simlock_valid = false;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((consumer + 4u) % BOOT_MDI_SEND_TAIL);
    return true;
}

DspBootIdentityRecord dsp_boot_mdi_identity_record(DspBootMdi *mdi, uint16_t *shared,
                                                   const uint8_t serial[4])
{
    const unsigned producer = shared[BOOT_MDI_SEND_TAIL];
    const unsigned consumer = shared[BOOT_MDI_SEND_HEAD];
    if (producer >= BOOT_MDI_SEND_TAIL || consumer >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(producer, consumer, BOOT_MDI_SEND_TAIL) < 2)
        return DSP_BOOT_IDENTITY_NONE;

    const uint16_t header = ring_word(shared, consumer, 1);
    const bool faid = header == 0x140cu;
    if (!faid && header != 0x1514u)
        return DSP_BOOT_IDENTITY_NONE;
    const unsigned bytes = faid ? 12u : 20u;
    const unsigned words = 2u + bytes / 2u;
    if (shared[consumer] != mdi_frame_word(0x70, bytes + 2) ||
        mdi_ring_avail(producer, consumer, BOOT_MDI_SEND_TAIL) < words)
        return DSP_BOOT_IDENTITY_NONE;

    uint8_t record[20];
    for (unsigned i = 0; i < bytes; i += 2) {
        const uint16_t word = ring_word(shared, consumer, 2u + i / 2u);
        record[i] = (uint8_t)(word >> 8);
        record[i + 1u] = (uint8_t)word;
    }
    uint8_t plain[12];
    const bool decoded = calcul_decode(record, mdi->algo,
        faid ? CALCUL_MODE_FLASH : CALCUL_MODE_IMEI, serial, plain);
    if (faid) {
        uint8_t expected[12] = {0};
        memcpy(expected, mdi->seed, sizeof mdi->seed);
        calcul_ppm_crc(expected);
        mdi->faid_valid = decoded && memcmp(plain, expected, sizeof plain) == 0;
    } else {
        mdi->imei_valid = decoded && plain[0] == 0x79u && plain[1] == 0x29u &&
            memcmp(plain + 2, record + 12, 7) == 0 &&
            (plain[9] == 0 || plain[9] == 0xffu) && plain[10] == 0 && plain[11] == 0;
    }
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((consumer + words) % BOOT_MDI_SEND_TAIL);
    return faid ? DSP_BOOT_IDENTITY_FAID : DSP_BOOT_IDENTITY_IMEI;
}

bool dsp_boot_mdi_simlock(DspBootMdi *mdi, uint16_t *shared, const uint8_t serial[4],
                          uint8_t response[BOOT_MDI_SIMLOCK_SIZE])
{
    const unsigned producer = shared[BOOT_MDI_SEND_TAIL];
    const unsigned consumer = shared[BOOT_MDI_SEND_HEAD];
    const unsigned words = 14;
    if (producer >= BOOT_MDI_SEND_TAIL || consumer >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(producer, consumer, BOOT_MDI_SEND_TAIL) < words ||
        shared[consumer] != mdi_frame_word(0x70, 26) ||
        ring_word(shared, consumer, 1) != 0x1618u)
        return false;

    uint8_t encrypted[24], decoded[24];
    for (unsigned i = 0; i < sizeof encrypted; i += 2) {
        const uint16_t word = ring_word(shared, consumer, 2u + i / 2u);
        encrypted[i] = (uint8_t)(word >> 8);
        encrypted[i + 1u] = (uint8_t)word;
    }
    if (!calcul_decode(encrypted, mdi->algo, CALCUL_MODE_SIMLOCK, serial, decoded) ||
        !calcul_decode(encrypted + 12, mdi->algo, CALCUL_MODE_SIMLOCK, serial, decoded + 12))
        return false;

    /* Both ROMs test the two decoded trailers internally, then remove the
     * trailers from the report regardless of that comparison's result. */
    mdi->simlock_valid = decoded[10] == 0x54 && decoded[11] == 0xc2 &&
                         decoded[22] == 0x54 && decoded[23] == 0xc2;
    decoded[10] = decoded[11] = decoded[22] = decoded[23] = 0;
    const uint8_t header[] = {0x35, 0x32, 0, 0};
    memcpy(response, header, sizeof header);
    memcpy(response + sizeof header, decoded, sizeof decoded);
    memcpy(response + sizeof header + sizeof decoded, encrypted, sizeof encrypted);
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((consumer + words) % BOOT_MDI_SEND_TAIL);
    return true;
}

bool dsp_boot_mdi_selftest(uint16_t *shared, uint8_t status,
                           uint8_t response[BOOT_MDI_SELFTEST_SIZE])
{
    const unsigned producer = shared[BOOT_MDI_SEND_TAIL];
    const unsigned consumer = shared[BOOT_MDI_SEND_HEAD];
    if (producer >= BOOT_MDI_SEND_TAIL || consumer >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(producer, consumer, BOOT_MDI_SEND_TAIL) < 2 ||
        shared[consumer] != mdi_frame_word(0x70, 2) ||
        ring_word(shared, consumer, 1) != 0x0d00u)
        return false;
    response[0] = 0x0d;
    response[1] = status;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((consumer + 2u) % BOOT_MDI_SEND_TAIL);
    return true;
}

static void import_words(uint16_t *dest, unsigned count, const uint16_t *shared,
                         unsigned head, unsigned offset)
{
    for (unsigned i = 0; i < count; ++i)
        dest[i] = ring_word(shared, head, offset + i);
}

unsigned dsp_boot_mdi_peek_rom4_neighbour(const uint16_t *shared,
                                         DspBootRom4NeighbourRequest *request)
{
    enum { WORDS = 7 };
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < WORDS ||
        shared[head] != mdi_frame_word(0x11, 12))
        return 0;
    const uint16_t control = ring_word(shared, head, 1);
    const uint16_t retries = ring_word(shared, head, 5);
    const uint16_t slot = ring_word(shared, head, 3);
    const uint16_t arfcn = ring_word(shared, head, 4);
    const bool sch = control == 0x0200 && retries == 6u && slot < 51u;
    /* The resident handler consumes the first five payload words. The
     * sixth can retain data from an earlier record in the ring. */
    const bool bcch = (control & 0xffc0u) == 0x0300u && retries == 0 && slot < 204u;
    if ((!sch && !bcch) || arfcn > 124u)
        return 0;
    *request = (DspBootRom4NeighbourRequest){
        .timing = ring_word(shared, head, 2), .arfcn = arfcn, .slot = slot,
        .mode = (uint8_t)(control >> 8), .bsic = (uint8_t)control,
    };
    return WORDS;
}

bool dsp_boot_mdi_peek_channel(const uint16_t *shared, unsigned version,
                               DspBootChannelConfig *config)
{
    enum { CHANNEL_WORDS = 11, ROM6_EXTENDED_WORDS = 13 };
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL)
        return false;
    const unsigned available = mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL);
    const bool extended = version == 6 && shared[head] == mdi_frame_word(0x02, 24);
    const unsigned words = extended ? ROM6_EXTENDED_WORDS : CHANNEL_WORDS;
    if (available < words || (!extended && shared[head] != mdi_frame_word(0x02, 20)))
        return false;
    /* Model the stock extended channel requests observed with no extension flags. */
    if (extended && (ring_word(shared, head, 11) || ring_word(shared, head, 12)))
        return false;
    const uint16_t control = ring_word(shared, head, 1);
    const uint16_t logical = ring_word(shared, head, 4);
    const uint16_t mode = ring_word(shared, head, 5);
    const uint16_t coding = ring_word(shared, head, 2);
    if (control >> 8 != 4u || (control & 0xffu) > 63u || coding >> 8 > 7u)
        return false;
    *config = (DspBootChannelConfig){
        .arfcn = ring_word(shared, head, 6),
        .slot_qs = ring_word(shared, head, 3),
        .flags = ring_word(shared, head, 7),
        .coding = (uint8_t)coding,
        .bsic = (uint8_t)control,
        .tsc = (uint8_t)(coding >> 8),
        .logical = (uint8_t)(mode >> 8),
        .selector = (uint8_t)logical,
        .request_words = (uint8_t)words,
        .frame_delta = (uint32_t)ring_word(shared, head, 9) << 16 |
                       ring_word(shared, head, 10),
    };
    return true;
}

void dsp_boot_mdi_consume_channel(uint16_t *shared, const DspBootChannelConfig *config)
{
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((shared[BOOT_MDI_SEND_HEAD] +
                                           config->request_words) % BOOT_MDI_SEND_TAIL);
}

bool dsp_boot_mdi_serving_request(DspBootMdi *mdi, uint16_t *shared, uint16_t carrier,
                                  unsigned version, bool pcs_sweep)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL || !carrier)
        return false;
    const unsigned count = mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL);
    if (version == 6 && count >= 4u && shared[head] == mdi_frame_word(0x46, 6)) {
        const uint16_t requested = ring_word(shared, head, 3);
        if (requested != carrier || ring_word(shared, head, 1) ||
            ring_word(shared, head, 2))
            return false;
        mdi->msi_carrier = requested;
        shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 4u) % BOOT_MDI_SEND_TAIL);
        return true;
    }
    if (count >= 5u && shared[head] == mdi_frame_word(0x46, 8)) {
        const uint16_t requested = ring_word(shared, head, 3);
        /* Stock ROM4 and ROM6 PCS can queue the channel-1 measurement
         * parameter while camped. The following channel setup owns the tune. */
        const bool staged_measurement = (version == 4 || pcs_sweep) && requested == 1u &&
            !ring_word(shared, head, 1) && !ring_word(shared, head, 2) &&
            !ring_word(shared, head, 4);
        if (requested != carrier && !staged_measurement)
            return false;
        /* PCS's staged parameter prepares the current serving carrier. */
        mdi->msi_carrier = pcs_sweep && staged_measurement ? carrier : requested;
        shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 5u) % BOOT_MDI_SEND_TAIL);
        return true;
    }
    const bool short_rom6 = version == 6 && shared[head] == mdi_frame_word(0x0f, 66u);
    const unsigned words = version == 6 ? (short_rom6 ? 34u : 35u) : 33u;
    if (count < words || shared[head] != mdi_frame_word(0x0f, 2u * (words - 1u)))
        return false;
    const uint16_t control = ring_word(shared, head, 1);
    if (control != 0x8400u && control != 0x0400u)
        return false;
    /* The short ROM6 record omits the terminator after its 32 entries. */
    for (unsigned i = 2; i < words; ++i) {
        const uint16_t expected = version == 6 && (short_rom6 || i + 1u < words)
            ? 0xffffu : 0u;
        if (ring_word(shared, head, i) != expected)
            return false;
    }
    mdi->neighbour_control = control;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + words) % BOOT_MDI_SEND_TAIL);
    return true;
}

bool dsp_boot_mdi_rom6_tx_control(DspBootMdi *mdi, DspBootRom6TxControl *control,
                                  uint16_t *shared, bool dedicated)
{
    enum { WORDS = 7 };
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < WORDS ||
        shared[head] != mdi_frame_word(0x1f, 12))
        return false;
    const uint16_t mode = ring_word(shared, head, 1);
    const uint16_t power = ring_word(shared, head, 2);
    const uint16_t ramp = ring_word(shared, head, 3);
    enum { ACCESS_POWER = 0x0004, TRAFFIC_SECONDARY = 0x0009, TRAFFIC_POWER = 0x000c };
    if (mode != ACCESS_POWER && mode != TRAFFIC_SECONDARY &&
        (mode != TRAFFIC_POWER || !dedicated))
        return false;
    /* Stock power requests fill the unused extension words with all ones. */
    const uint16_t unused = mode == TRAFFIC_SECONDARY ? 0 : 0xffffu;
    if (ring_word(shared, head, 4) != unused || ring_word(shared, head, 5) != unused ||
        ring_word(shared, head, 6))
        return false;
    switch (mode) {
    case ACCESS_POWER:
        mdi->access_tx_power = (power >> 8) & 0x1fu;
        control->access_ramp = (uint8_t)ramp;
        break;
    case TRAFFIC_SECONDARY:
        control->traffic_secondary = (uint8_t)power;
        break;
    case TRAFFIC_POWER:
        mdi->traffic_tx_power = (uint8_t)(power >> 8);
        control->traffic_ramp = (uint8_t)ramp;
        break;
    }
    import_words(mdi->tx_control, 2, shared, head, 1);
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + WORDS) % BOOT_MDI_SEND_TAIL);
    return true;
}

bool dsp_boot_mdi_tx_control(DspBootMdi *mdi, uint16_t *shared, unsigned version, bool dedicated)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < 3u ||
        shared[head] != mdi_frame_word(0x1f, 4))
        return false;
    const uint16_t control = ring_word(shared, head, 1);
    const bool rom4 = version == 4u;
    const bool traffic_power = control == 0x000cu || (rom4 && control == 0x000du);
    const bool access_after_assignment = rom4 && control == 0x0007u;
    if (dedicated && !traffic_power && !access_after_assignment)
        return false;
    import_words(mdi->tx_control, 2, shared, head, 1);
    const uint8_t power = (uint8_t)(mdi->tx_control[1] >> 8);
    if (traffic_power && (dedicated || rom4))
        mdi->traffic_tx_power = power;
    else if (control == 0x0004u || access_after_assignment)
        mdi->access_tx_power = power & 0x1fu;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 3u) % BOOT_MDI_SEND_TAIL);
    return true;
}

unsigned dsp_boot_mdi_peek_access(const uint16_t *shared, unsigned version, DspBootAccess *access)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL)
        return 0;
    const uint16_t header = shared[head];
    const unsigned words = version == 6 && header == mdi_frame_word(0x0c, 6) ? 4u : 5u;
    if (header != mdi_frame_word(0x0c, (words - 1u) * 2u) ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words)
        return 0;
    const uint16_t ra_count = ring_word(shared, head, 2);
    *access = (DspBootAccess){
        .mode = ring_word(shared, head, 1),
        .base_frame = ring_word(shared, head, 3),
        .ra = (uint8_t)(ra_count >> 8),
        .count = (uint8_t)ra_count,
    };
    return words;
}

void dsp_boot_mdi_consume_access(uint16_t *shared, unsigned words)
{
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((shared[BOOT_MDI_SEND_HEAD] + words) %
                                           BOOT_MDI_SEND_TAIL);
}

unsigned dsp_boot_mdi_peek_csd(const uint16_t *shared, uint8_t channel,
                              uint8_t record[DSP_BOOT_CSD_RECORD_BYTES])
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    const unsigned words = 1u + DSP_BOOT_CSD_RECORD_BYTES / 2u;
    if (!dsp_boot_csd_channel(channel) ||
        head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words ||
        shared[head] != mdi_frame_word(0x50u, DSP_BOOT_CSD_RECORD_BYTES))
        return 0;
    const uint16_t control = ring_word(shared, head, 1u);
    if ((uint8_t)control != channel || (control >> 8) > 1u)
        return 0;

    for (unsigned i = 0; i < DSP_BOOT_CSD_RECORD_BYTES; i += 2u) {
        const uint16_t word = ring_word(shared, head, 1u + i / 2u);
        record[i] = (uint8_t)(word >> 8);
        record[i + 1u] = (uint8_t)word;
    }
    return words;
}

void dsp_boot_mdi_discard_released_csd(uint16_t *shared, uint8_t channel)
{
    uint8_t record[DSP_BOOT_CSD_RECORD_BYTES];
    unsigned words;
    while ((words = dsp_boot_mdi_peek_csd(shared, channel, record))) {
        shared[BOOT_MDI_SEND_HEAD] = (uint16_t)(
            (shared[BOOT_MDI_SEND_HEAD] + words) % BOOT_MDI_SEND_TAIL);
    }
}

bool dsp_boot_mdi_peek_xcch(const uint16_t *shared, unsigned version, uint8_t *logical,
                            uint8_t block[BOOT_MDI_XCCH_SIZE],
                            uint8_t *words)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL)
        return false;
    const uint16_t header = shared[head];
    const uint8_t count = version == 6 && header == mdi_frame_word(0x1b, 28) ? 15u : 14u;
    if (mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < count)
        return false;
    const uint16_t channel = ring_word(shared, head, 1);
    if (channel != 0x0080u && channel != 0x00b0u &&
        (version != 6 || channel != 0x0070u))
        return false;
    if (header != mdi_frame_word(0x1b, 26) &&
        header != mdi_frame_word(0x1b, version == 6 ? 28 : 25))
        return false;
    for (unsigned i = 0; i < BOOT_MDI_XCCH_SIZE; ++i) {
        const uint16_t word = ring_word(shared, head, 2u + i / 2u);
        block[i] = (uint8_t)(word >> (i & 1u ? 0 : 8));
    }
    *logical = (uint8_t)channel;
    *words = count;
    return true;
}

bool dsp_boot_mdi_cipher(uint16_t *shared, unsigned version, uint8_t key[8], uint8_t *enabled)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL)
        return false;
    const bool short_rom6 = version == 6 && shared[head] == mdi_frame_word(0x14, 10);
    const unsigned words = short_rom6 ? 6u : 7u;
    if ((!short_rom6 && shared[head] != mdi_frame_word(0x14, 12)) ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words)
        return false;
    const uint16_t control = ring_word(shared, head, 1);
    /* The low byte is a separate operand. ROM6 also supplies the active
     * key with mode 3 when switching from dedicated signaling to traffic. */
    const uint16_t mode = control & 0xff00u;
    if (mode != 0 && mode != 0x0200u && !(version == 6 && mode == 0x0300u))
        return false;
    *enabled = mode != 0;
    for (unsigned i = 0; i < 4u; ++i) {
        const uint16_t word = *enabled ? ring_word(shared, head, 5u - i) : 0;
        key[2u * i] = (uint8_t)(word >> 8);
        key[2u * i + 1u] = (uint8_t)word;
    }
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + words) % BOOT_MDI_SEND_TAIL);
    return true;
}

static void import_rom4_search(DspBootSearch *search, const uint16_t *shared, unsigned head)
{
    const uint16_t control = ring_word(shared, head, 1);
    const uint16_t level = ring_word(shared, head, 2);
    const int threshold = level >> 8;
    search->rom4.control = (uint8_t)control;
    search->rom4.minimum_level = threshold < 128 ? threshold : threshold - 256;
    import_words(search->rom4.bitmap, 32, shared, head, 2);
    search->rom4.bitmap[0] &= 0xffu;
    if (!(control & 1u)) {
        unsigned selected = 0;
        for (unsigned i = 0; i < 32; ++i) {
            for (uint16_t bits = search->rom4.bitmap[i]; bits; bits &= (uint16_t)(bits - 1u))
                ++selected;
        }
        search->rom4.channels = selected;
    } else if (control & 0x80u) {
        search->rom4.channels = 498;
    } else if (control & 0x20u) {
        search->rom4.channels = 374;
    } else {
        search->rom4.channels = control & 0x40u ? 299 : 124;
    }
}

static bool import_search(DspBootSearch *search, uint16_t *shared, unsigned head,
                          unsigned producer, unsigned version, uint16_t frame)
{
    const unsigned payload_words = version == 4 ? 34u : 80u;
    const unsigned opcode = version == 4 ? 0x1au : 0x56u;
    if (frame != mdi_frame_word(opcode, payload_words * 2) ||
        mdi_ring_avail(producer, head, BOOT_MDI_SEND_TAIL) < payload_words + 1u)
        return false;
    if (version == 4) {
        import_rom4_search(search, shared, head);
    } else {
        import_words(search->rom6.list, payload_words, shared, head, 1);
        search->rom6.cursor = 0;
    }
    search->pending = true;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 1u + payload_words) % BOOT_MDI_SEND_TAIL);
    return true;
}

static bool import_overlay(DspBootMdi *mdi, uint16_t *shared, unsigned head,
                           unsigned producer, unsigned bytes)
{
    if (bytes < 4u || (bytes & 1u))
        return false;
    const unsigned words = 1u + bytes / 2u;
    if (mdi_ring_avail(producer, head, BOOT_MDI_SEND_TAIL) < words)
        return false;

    const unsigned destination = ring_word(shared, head, 1) - BOOT_MDI_OVERLAY_BASE;
    const unsigned payload_words = words - 2u;
    if (destination >= BOOT_MDI_OVERLAY_WORDS ||
        payload_words > BOOT_MDI_OVERLAY_WORDS - destination)
        return false;

    import_words(mdi->overlay + destination, payload_words, shared, head, 2);
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + words) % BOOT_MDI_SEND_TAIL);
    return true;
}

static bool import_gain_calibration(DspBootRfCalibration *data, Dsp54CobbaRegs *cobba,
                                    const uint16_t *shared, unsigned head,
                                    unsigned version, unsigned words)
{
    const uint16_t control = ring_word(shared, head, 1);
    const unsigned level_bank = (control & 0x3000u) != 0;
    const unsigned gain_bank = (control & 0x1000u) != 0;
    const bool split = version == 6;
    const unsigned power_start = split ? 45u : 44u;
    const unsigned trim = power_start + 32u;
    /* The short ROM4 form omits the second bank's temperature reference.
     * The extended form supplies it after the alternate offset. */
    const unsigned reference = trim + 1u + gain_bank;
    const unsigned last = split ? reference : trim + 1u;
    if (words <= last || words > last + 2u)
        return false;

    data->radio_control = control;
    import_words(data->level_curve[level_bank], 18, shared, head, 2);
    data->level_offset[level_bank] = ring_word(shared, head, 20);
    import_words(data->level_limits, 2, shared, head, 21);
    data->gain_offset = ring_word(shared, head, 23);
    import_words(data->gain_curve[gain_bank], split ? 9u : 20u, shared, head, 24);
    if (split)
        import_words(data->gain_coefficients, 12, shared, head, 33);
    import_words(data->power_curve[level_bank], 32, shared, head, power_start);
    data->cobba_trim[gain_bank] = ring_word(shared, head, trim);
    if (gain_bank)
        data->alternate_offset = ring_word(shared, head, trim + 1u);
    if (!gain_bank || !(control & 0x0800u))
        cobba_serial_select(cobba, 12, data->cobba_trim[gain_bank] & 0x0fffu);
    if (words > reference)
        data->temperature_reference = ring_word(shared, head, reference);
    return true;
}

bool dsp_boot_mdi_rf_calibration(DspBootRfCalibration *data, Dsp54CobbaRegs *cobba,
                                 uint16_t *shared, unsigned version)
{
    const unsigned producer = shared[BOOT_MDI_SEND_TAIL];
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    if (producer >= BOOT_MDI_SEND_TAIL || head >= BOOT_MDI_SEND_TAIL || producer == head)
        return false;
    const unsigned bytes = mdi_frame_len(shared[head]);
    const unsigned words = 1u + bytes / 2u;
    if (bytes < 2 || (bytes & 1u) || mdi_ring_avail(producer, head, BOOT_MDI_SEND_TAIL) < words)
        return false;

    const uint8_t opcode = mdi_frame_opcode(shared[head]);
    if (opcode == 0x3c) {
        if (!import_gain_calibration(data, cobba, shared, head, version, words))
            return false;
    } else if (opcode == 0x0d && bytes == 66) {
        const unsigned block = ring_word(shared, head, 1);
        if (block >= (version == 4 ? 4u : 8u))
            return false;
        import_words(data->filter[block], 32, shared, head, 2);
    } else if (version == 6 && opcode == 0x20 && bytes == 68) {
        import_words(data->rom6_operation_20, 34, shared, head, 1);
    } else if (version == 6 && opcode == 0x21 && (bytes == 28 || bytes == 32)) {
        import_words(data->rom6_operation_21, 14, shared, head, 1);
    } else if (version == 6 && opcode == 0x22 && (bytes == 30 || bytes == 32)) {
        import_words(data->rom6_operation_22, 15, shared, head, 1);
    } else if (opcode == 0x4a && ((version == 4 && bytes == 4) ||
                                   (version == 6 && (bytes == 2 || bytes == 4)))) {
        /* The resident handlers retain the first word for RF calibration. */
        data->temperature_sample = ring_word(shared, head, 1);
    } else {
        return false;
    }
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + words) % BOOT_MDI_SEND_TAIL);
    return true;
}

unsigned dsp_boot_mdi_rom6_sweep_words(const uint16_t *shared, DspBootRom6SweepMode *request)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned producer = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || producer >= BOOT_MDI_SEND_TAIL)
        return 0;
    const unsigned available = mdi_ring_avail(producer, head, BOOT_MDI_SEND_TAIL);
    if (available < 2u)
        return 0;
    const uint16_t mode = ring_word(shared, head, 1);
    const uint16_t frame = shared[head];
    const bool serving = frame == mdi_frame_word(0x57, 2) || frame == mdi_frame_word(0x57, 4);
    if (!serving && frame != mdi_frame_word(0x55, 2) && frame != mdi_frame_word(0x55, 4))
        return 0;
    const unsigned words = 1u + mdi_frame_len(frame) / 2u;
    if (available < words || (words == 3u && ring_word(shared, head, 2)))
        return 0;

    if (mode == 0x0305u)
        *request = serving ? BOOT_ROM6_SWEEP_SERVING : BOOT_ROM6_SWEEP_AUTOMATIC;
    else if (words == 3u && mode == 0x0114u)
        *request = serving ? BOOT_ROM6_SWEEP_SERVING_GSM900 : BOOT_ROM6_SWEEP_GSM900;
    else if (words == 3u && mode == 0x0408u)
        *request = serving ? BOOT_ROM6_SWEEP_SERVING_PCS : BOOT_ROM6_SWEEP_PCS;
    else if (words == 3u && serving && mode == 0x0303u)
        *request = BOOT_ROM6_SWEEP_MANUAL;
    else
        return 0;
    return words;
}

unsigned dsp_boot_mdi_candidate_words(const uint16_t *shared,
                                           uint16_t channels[BOOT_MDI_ROM6_CANDIDATES])
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    const unsigned words = 1u + BOOT_MDI_ROM6_CANDIDATES;
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words ||
        shared[head] != mdi_frame_word(0x09, 2u * BOOT_MDI_ROM6_CANDIDATES))
        return 0;

    bool ended = false;
    for (unsigned i = 0; i < BOOT_MDI_ROM6_CANDIDATES; ++i) {
        const uint16_t channel = ring_word(shared, head, i + 1u);
        if (channel == UINT16_MAX)
            ended = true;
        else if (ended || (channel > 124u && (channel < 512u || channel > 885u) &&
                           (channel < 975u || channel > 1023u)))
            return 0;
        channels[i] = channel;
    }
    return words;
}

/* Local 18/06. ROM4 and ROM6 compare three request words verbatim
 * against three masked DSP words. Bits outside those masks prove a
 * mismatch independently of the resident identity. This covers normal
 * handset menu entries. The MCU still checks its own EEPROM code.
 * Leave the other comparison path to the full core. */
static bool local_code_status(uint16_t *shared, uint8_t response[BOOT_MDI_CODE_STATUS_SIZE])
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (shared[head] != mdi_frame_word(0x70, 8) ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < 5)
        return false;
    const uint16_t masks[] = {0x7777u, 0x7777u, 0x7700u};
    for (unsigned i = 0; i < 3; ++i) {
        if (ring_word(shared, head, 2u + i) & (uint16_t)~masks[i]) {
            const uint8_t status[] = {0x36, 2, 1, 0};
            memcpy(response, status, sizeof status);
            shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 5u) % BOOT_MDI_SEND_TAIL);
            return true;
        }
    }
    return false;
}

DspBootMdiAction dsp_boot_mdi_dispatch(DspBootMdi *mdi, Dsp54CobbaRegs *cobba,
                                      uint16_t *shared, unsigned version,
                                      const uint8_t serial[4], uint8_t codec_status,
                                      uint8_t response[BOOT_MDI_SIMLOCK_SIZE])
{
    const unsigned producer = shared[BOOT_MDI_SEND_TAIL];
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    if (producer >= BOOT_MDI_SEND_TAIL || head >= BOOT_MDI_SEND_TAIL || producer == head)
        return DSP_BOOT_MDI_UNHANDLED;

    const uint16_t frame = shared[head];
    switch (mdi_frame_opcode(frame)) {
    case 0x05:
        if (dsp_boot_mdi_setup(mdi, shared))
            return DSP_BOOT_MDI_IMPORTED;
        break;
    case 0x51:
        if (import_overlay(mdi, shared, head, producer, mdi_frame_len(frame)))
            return DSP_BOOT_MDI_IMPORTED;
        break;
    case 0x1a:
    case 0x56:
        if (import_search(&mdi->search, shared, head, producer, version, frame))
            return DSP_BOOT_MDI_SEARCH_STARTED;
        break;
    case 0x70:
        if (mdi_ring_avail(producer, head, BOOT_MDI_SEND_TAIL) < 2)
            break;
        switch (ring_word(shared, head, 1)) {
        case 0x1304:
            if (dsp_boot_mdi_identity(mdi, shared, version, serial, response))
                return DSP_BOOT_MDI_SEND_IDENTITY;
            break;
        case 0x140c:
        case 0x1514:
            switch (dsp_boot_mdi_identity_record(mdi, shared, serial)) {
            case DSP_BOOT_IDENTITY_FAID: return DSP_BOOT_MDI_IMPORTED;
            case DSP_BOOT_IDENTITY_IMEI: return DSP_BOOT_MDI_IMEI;
            default: break;
            }
            break;
        case 0x1618:
            if (dsp_boot_mdi_simlock(mdi, shared, serial, response))
                return DSP_BOOT_MDI_SEND_SIMLOCK;
            break;
        case 0x1806:
            if ((version == 4 || version == 6) && local_code_status(shared, response))
                return DSP_BOOT_MDI_SEND_CODE_STATUS;
            break;
        case 0x0d00:
            if (dsp_boot_mdi_selftest(shared, codec_status, response))
                return DSP_BOOT_MDI_SEND_SELFTEST;
            break;
        case 0x0a09:
            if (mdi_frame_len(frame) == 2) {
                response[0] = 0x0a;
                response[1] = 9;
                response[2] = 0;
                response[3] = (uint8_t)version;
                shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 2u) % BOOT_MDI_SEND_TAIL);
                return DSP_BOOT_MDI_SEND_VERSION;
            }
            break;
        }
        break;
    default:
        if (dsp_boot_mdi_rf_calibration(&mdi->rf, cobba, shared, version))
            return DSP_BOOT_MDI_IMPORTED;
        break;
    }
    return DSP_BOOT_MDI_UNHANDLED;
}

bool dsp_boot_mdi_complete_request(const uint16_t *shared)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL || head == tail)
        return false;

    const uint16_t header = shared[head];
    const unsigned length = mdi_frame_len(header);
    const unsigned words = 1u + (length + 1u) / 2u;
    return mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) >= words;
}

bool dsp_boot_mdi_rom6_radio_status(uint16_t *shared, uint16_t afc_code,
                                   uint8_t gain, uint8_t ccch_quality,
                                   uint8_t response[BOOT_MDI_ROM6_RADIO_STATUS_SIZE])
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < 2u ||
        shared[head] != mdi_frame_word(0x70, 2) ||
        ring_word(shared, head, 1) >> 8 != 0x10u)
        return false;

    /* The resident reports the current AFC code and gain/CCCH quality pair. */
    response[0] = 0x10;
    response[1] = 0;
    response[2] = (uint8_t)(afc_code >> 8);
    response[3] = (uint8_t)afc_code;
    response[4] = gain;
    response[5] = ccch_quality;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 2u) % BOOT_MDI_SEND_TAIL);
    return true;
}

bool dsp_boot_mdi_post_reply(uint16_t *shared, const uint8_t *response, uint8_t length)
{
    return dsp_boot_mdi_post_record(shared, 0x74, response, length);
}

void dsp_boot_mdi_sch_data(uint8_t data[BOOT_MDI_SCH_DATA_SIZE],
                          const uint8_t decoded[35])
{
    /* The resident report carries 25 information and seven parity bits. */
    memset(data, 0, BOOT_MDI_SCH_DATA_SIZE);
    for (unsigned i = 0; i < 8u * BOOT_MDI_SCH_DATA_SIZE; ++i)
        data[i >> 3] |= (uint8_t)((decoded[i] & 1u) << (i & 7u));
}

bool dsp_boot_mdi_post_record(uint16_t *shared, uint8_t opcode,
                              const uint8_t *response, uint8_t length)
{
    uint16_t producer = shared[BOOT_MDI_RECV_TAIL];
    const uint16_t consumer = shared[BOOT_MDI_RECV_HEAD];
    const unsigned words = 1u + ((unsigned)length + 1u) / 2u;
    if (producer < MDI_D2M_FIRST_IDX || producer > MDI_D2M_LAST_IDX ||
        consumer < MDI_D2M_FIRST_IDX || consumer > MDI_D2M_LAST_IDX ||
        mdi_ring_avail(producer, consumer, MDI_RING_SLOTS) + words > MDI_D2M_CAPACITY)
        return false;
    shared[producer] = mdi_frame_word(opcode, length);
    producer = mdi_d2m_index_next(producer);
    for (unsigned i = 0; i < length; i += 2) {
        shared[producer] = (uint16_t)(((uint16_t)response[i] << 8) |
                          (i + 1u < length ? response[i + 1u] : 0));
        producer = mdi_d2m_index_next(producer);
    }
    shared[BOOT_MDI_RECV_TAIL] = producer;
    return true;
}

bool dsp_boot_cobba_apply(Dsp54CobbaRegs *cobba, uint16_t *shared)
{
    if (shared[BOOT_COBBA_COMMAND] != 1)
        return false;

    /* The audio mailbox holds a packed serial register selection
     * and value. Its initialization path updates reg8 before committing
     * the selected output register, with the idle bias bits masked. */
    const uint16_t command = shared[0x54];
    const uint16_t reg = command >> 12;
    cobba_serial_select(cobba, 0x18, 0);
    const uint16_t bias = cobba_serial_read_value(cobba);
    cobba_serial_select(cobba, 8, (uint16_t)(bias | 0x0600u));
    const uint16_t mask = reg == 8 ? 0x09ffu : 0x0fffu;
    cobba_serial_select(cobba, reg, command & mask);
    shared[BOOT_COBBA_COMMAND] = 0;
    return true;
}

uint8_t dsp_boot_cobba_selftest(Dsp54CobbaRegs *cobba, unsigned version)
{
    const uint16_t test_reg = version == 4 ? 3 : 12;
    const uint16_t patterns[] = {0x0555, 0x0aaa, 0};
    const uint16_t loopback = 0x0610;
    const uint16_t transmit = 0x0aaa;
    uint8_t status = 0;

    cobba_serial_select(cobba, 0x18, 0);
    const uint16_t control = cobba_serial_read_value(cobba);
    cobba_serial_select(cobba, 8, control | loopback);
    for (unsigned i = 0; i < sizeof patterns / sizeof *patterns; ++i) {
        cobba_serial_select(cobba, test_reg, patterns[i]);
        cobba_serial_select(cobba, 0x10u | test_reg, 0);
        if (cobba_serial_read_value(cobba) != patterns[i])
            status = 2;
    }
    if (status)
        return status;

    /* SPC0 has enabled both directions. One codec frame in digital
     * loopback clocks the current transmit word into the receive latch. */
    cobba_serial_select(cobba, 0x18, 0);
    const uint16_t active_control = cobba_serial_read_value(cobba);
    const uint16_t receive = (active_control & loopback) == loopback ? transmit : 0;
    cobba_serial_select(cobba, 8, active_control & ~loopback);
    return receive == transmit ? 0 : 1;
}
#endif
