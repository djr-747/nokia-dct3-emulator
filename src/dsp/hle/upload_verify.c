#include "dsp/hle/upload_verify.h"
#include "dsp/host/dsp_hpi.h"

#include <stddef.h>

/* Word offsets relative to the shared data aperture. The two loader
 * implementations use the same descriptor and mailbox layout. */
enum {
    UPLOAD_BUFFER_A = 0x7b,
    UPLOAD_REMAINING_HIGH = 0x7d,
    UPLOAD_REMAINING_LOW = 0x7e,
    UPLOAD_MAILBOX_A = 0x7f,
    UPLOAD_BUFFER_LENGTH = 0x81,
    UPLOAD_LOADER_BASE = 0x0f00,
    UPLOAD_LOADER_WORDS = 0x100,
    UPLOAD_GROUP_WORDS = 16,
    UPLOAD_ROM6_TRAILER = 0x0f6e,
    UPLOAD_GROUPED_TRAILER = 0x0f64,
};

/* Loader1 stores an immediate in 0x803 and publishes the mask-ROM
 * version independently at 0x802. The native preludes share this offset. */
uint16_t dsp_loader_status_b(const uint16_t *shared, uint16_t rom_version)
{
    const uint16_t *code = shared + (UPLOAD_LOADER_BASE - DSP_HPI_DATA_BASE) + 12u;
    const uint16_t version = code[2];
    if (code[0] == 0x76f8u && code[1] == 0x0803u &&
        code[3] == 0x7df8u && code[4] == 0x0803u && code[5] == 0xff87u &&
        code[6] == 0x7cf8u && code[7] == 0x0802u && code[8] == 0xff87u &&
        version >= 3u && version <= 6u)
        return version;
    return rom_version;
}

/* Loader1's two mailbox paths call the same verifier. Follow that target
 * and check the routine with its two internal branch operands relocated.
 * Both observed ROM6 layouts use the same ROM helper and finalizer. */
static bool grouped_loader(const uint16_t *shared)
{
    static const uint16_t code[] = {
        0x6bf8, 0x0013, 0x0800, 0x7210, 0x0881, 0x7717, 0, 0xe900,
        0x771a, 0x000e, 0xf072, 0, 0x32f8, 0x0017, 0x4a0b, 0x4a0c,
        0x4a0d, 0x57f8, 0x0060, 0xf682, 0x1c93, 0x8a0d, 0x8a0c, 0x8a0b,
        0x6bf8, 0x0017, 0xffff, 0xf500, 0x56f8, 0x0060, 0xf330, 0xffff,
        0xf600, 0x4ef8, 0x0060, 0x7712, 1, 0x6bf8, 0x0010, 0xfff0,
        0xf074, 0x861f, 0x6c80, 0, 0xfc00,
    };
    enum { REPEAT_END = 11, REPEAT_ENTRY = 43 };
    const uint16_t *loader = shared + (UPLOAD_LOADER_BASE - DSP_HPI_DATA_BASE);
    const unsigned entry = loader[0x1e];
    if (loader[0] != 0xf7bbu || loader[0x1d] != 0xf074u ||
        loader[0x34] != 0xf074u || loader[0x35] != entry ||
        loader[0x45] != 0xf074u || loader[0x46] != 0x0f66u ||
        loader[0x68] != 0x7713u || loader[0x69] != UPLOAD_GROUPED_TRAILER ||
        entry < UPLOAD_LOADER_BASE ||
        entry + sizeof code / sizeof *code > UPLOAD_LOADER_BASE + UPLOAD_LOADER_WORDS)
        return false;

    const uint16_t *routine = loader + (entry - UPLOAD_LOADER_BASE);
    for (unsigned index = 0; index < sizeof code / sizeof *code; ++index) {
        const uint16_t expected = index == REPEAT_END ? entry + 27u
            : index == REPEAT_ENTRY ? entry + 5u : code[index];
        if (routine[index] != expected)
            return false;
    }
    return true;
}

const uint16_t *dsp_crc_rom6_trailer(const uint16_t *shared)
{
    const unsigned address = grouped_loader(shared) ? UPLOAD_GROUPED_TRAILER : UPLOAD_ROM6_TRAILER;
    return shared + (address - DSP_HPI_DATA_BASE);
}

/* Four MSB-first shifts through polynomial 0x20497e95. Incoming data
 * enters at bit zero, so it cannot affect these four outgoing carries. */
static const struct {
    uint32_t feedback;
    uint8_t carries;
} checksum_nibble[16] = {
    { UINT32_C(0x00000000), 0 }, { UINT32_C(0x20497e95), 1 },
    { UINT32_C(0x4092fd2a), 1 }, { UINT32_C(0x60db83bf), 2 },
    { UINT32_C(0x8125fa54), 1 }, { UINT32_C(0xa16c84c1), 2 },
    { UINT32_C(0xc1b7077e), 2 }, { UINT32_C(0xe1fe79eb), 3 },
    { UINT32_C(0x22028a3d), 2 }, { UINT32_C(0x024bf4a8), 1 },
    { UINT32_C(0x62907717), 3 }, { UINT32_C(0x42d90982), 2 },
    { UINT32_C(0xa3277069), 3 }, { UINT32_C(0x836e0efc), 2 },
    { UINT32_C(0xe3b58d43), 4 }, { UINT32_C(0xc3fcf3d6), 3 },
};

static uint32_t checksum_words(uint32_t crc, const uint16_t *words, uint32_t count,
                               uint32_t *instructions)
{
    /* Two carry rotates feed each complemented input word, MSB first,
     * into the low bit of the 32-bit accumulator. The outgoing top bit
     * selects the polynomial XOR. */
    uint32_t carries = 0;
    for (uint32_t index = 0; index < count; ++index) {
        const uint32_t input = (uint16_t)~words[index];
        for (int shift = 12; shift >= 0; shift -= 4) {
            const unsigned upper = crc >> 28;
            carries += checksum_nibble[upper].carries;
            crc = (crc << 4) ^ checksum_nibble[upper].feedback ^ ((input >> shift) & 0xfu);
        }
    }
    /* Five word-loop instructions, and six unconditional operations for
     * each of the sixteen bit iterations. The two conditional XORs run
     * only on carry. Call/return and mailbox timing are separate. */
    if (instructions)
        *instructions = count * (5u + 16u * 6u) + 2u * carries;
    return crc;
}

static uint32_t checksum_groups(uint32_t crc, const uint16_t *words, uint32_t count,
                                uint32_t *instructions)
{
    /* One entry pair and return for the buffer. For each group there are
     * four setup, 15 x 12 fold, eight finish, and five ROM wrapper
     * instructions. The ROM helper shifts the final word through the CRC. */
    uint32_t executed = 3;
    for (uint32_t offset = 0; offset < count; offset += UPLOAD_GROUP_WORDS) {
        uint32_t subtotal = 0;
        for (unsigned shift = 0; shift < UPLOAD_GROUP_WORDS - 1u; ++shift)
            subtotal += ((uint16_t)(crc >> shift)) ^ words[offset + shift];
        crc += (uint16_t)subtotal;
        uint32_t polynomial_instructions;
        crc = checksum_words(crc, words + offset + UPLOAD_GROUP_WORDS - 1u, 1,
                             &polynomial_instructions);
        executed += 4u + 15u * 12u + 8u + 5u + polynomial_instructions;
    }
    *instructions = executed;
    return crc;
}

void dsp_crc_stream_begin(DspUploadVerify *state)
{
    *state = (DspUploadVerify){ .checksum = UINT32_C(0x5a197b2d) };
}

bool dsp_crc_stream_controls_overlap(unsigned first_word, unsigned word_count)
{
    return word_count && first_word <= UPLOAD_BUFFER_LENGTH &&
           (first_word >= UPLOAD_BUFFER_A || word_count > UPLOAD_BUFFER_A - first_word);
}

bool dsp_crc_stream_prepare(const DspUploadVerify *state, const uint16_t *shared,
                            DspUploadAck *ack)
{
    const unsigned mailbox = UPLOAD_MAILBOX_A + state->buffer;
    if (state->drained || shared[mailbox] != 0)
        return false;

    const uint32_t start = shared[UPLOAD_BUFFER_A + state->buffer];
    const uint32_t count = shared[UPLOAD_BUFFER_LENGTH];
    uint32_t remaining = ((uint32_t)shared[UPLOAD_REMAINING_HIGH] << 16) |
                         shared[UPLOAD_REMAINING_LOW];
    if (count == 0 || count > remaining || start + count > DSP_HPI_WORD_COUNT)
        return false;

    if (grouped_loader(shared)) {
        if (count % UPLOAD_GROUP_WORDS != 0)
            return false;
        ack->checksum = checksum_groups(state->checksum, shared + start, count,
                                       &ack->instructions);
    } else {
        ack->checksum = checksum_words(state->checksum, shared + start, count,
                                      &ack->instructions);
    }
    ack->remaining = remaining - count;
    return true;
}

void dsp_crc_stream_publish(DspUploadVerify *state, uint16_t *shared,
                            const DspUploadAck *ack)
{
    state->checksum = ack->checksum;
    shared[UPLOAD_MAILBOX_A + state->buffer] = 1;
    shared[UPLOAD_REMAINING_HIGH] = (uint16_t)(ack->remaining >> 16);
    shared[UPLOAD_REMAINING_LOW] = (uint16_t)ack->remaining;
    state->buffer ^= 1u;
    state->drained = ack->remaining == 0;
}

bool dsp_crc_stream_ack(DspUploadVerify *state, uint16_t *shared)
{
    DspUploadAck ack;
    if (!dsp_crc_stream_prepare(state, shared, &ack))
        return false;
    dsp_crc_stream_publish(state, shared, &ack);
    return true;
}

bool dsp_crc_stream_result(const DspUploadVerify *state, const uint16_t trailer[2],
                           uint32_t *result)
{
    if (!state->drained)
        return false;
    /* The direct finalization call skips the buffer entry's pre-decrement.
     * Its initial count of one runs once before the decrementing test and
     * then takes one branch for the second word. */
    *result = checksum_words(state->checksum, trailer, 2, NULL);
    return true;
}
