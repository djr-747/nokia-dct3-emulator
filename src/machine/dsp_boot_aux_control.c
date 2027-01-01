#include "machine/dsp_boot_mdi_internal.h"

#if DCT3_HAS_C54X
#include "dsp/host/dsp_mu4_fbus.h"
#include "dsp/mdi/mdi.h"

unsigned dsp_boot_mdi_rom6_aux_setup(DspBootRom6AuxSetup *setup, uint16_t *shared)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < 4u ||
        mdi_frame_opcode(shared[head]) != 0x05u || ring_word(shared, head, 1) != 0x1e28u ||
        ring_word(shared, head, 2))
        return 0;
    const unsigned count = ring_word(shared, head, 3);
    const unsigned payload_words = (count + 1u) / 2u;
    const unsigned words = 4u + payload_words;
    if ((count != 6u && count != 7u) ||
        shared[head] != mdi_frame_word(0x05, 2u * (words - 1u)) ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words ||
        ring_word(shared, head, 4) != 0x42d2u)
        return 0;

    /* 0x05 copies the occupied words to auxiliary scratch. The shorter
     * packet retains the last word populated by the earlier setup. */
    for (unsigned i = 0; i < payload_words; ++i)
        setup->words[i] = ring_word(shared, head, 4u + i);
    setup->count = (uint8_t)count;
    setup->edge = 1;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + words) % BOOT_MDI_SEND_TAIL);
    return count == 7u ? 31u : 170u;
}

unsigned dsp_boot_rom6_aux_setup_step(DspBootRom6AuxSetup *setup)
{
    const bool initial = setup->count == 7u;
    switch (setup->edge) {
    case 1:
        setup->pa1_status = initial ? 0x0002u : 0x0100u;
        setup->edge = 2;
        return initial ? 9u : 10u;
    case 2:
        setup->pa2_mask = initial ? 0xfce5u : 0xece7u;
        setup->edge = 3;
        return initial ? 30u : 2u;
    case 3:
        /* PA0C reads back the latched bits selected by its port mask. */
        setup->pa0c_latch = (initial ? 0x0010u : 0x0031u) & 0x003cu;
        setup->edge = 0;
        break;
    }
    return 0;
}

bool dsp_boot_rom6_aux_setup_valid(const DspBootRom6AuxSetup *setup, unsigned version)
{
    if (!setup->count)
        return !setup->edge && !setup->pa1_status && !setup->pa2_mask && !setup->pa0c_latch &&
               !setup->words[0] && !setup->words[1] && !setup->words[2] && !setup->words[3];
    return version == 6 && (setup->count == 6u || setup->count == 7u) &&
           setup->words[0] == 0x42d2u && setup->edge <= 3u &&
           (setup->pa1_status == 0 || setup->pa1_status == 2u || setup->pa1_status == 0x0100u) &&
           (setup->pa2_mask == 0 || setup->pa2_mask == 0xfce5u || setup->pa2_mask == 0xece7u) &&
           (setup->pa0c_latch == 0 || setup->pa0c_latch == 0x10u || setup->pa0c_latch == 0x30u);
}

bool dsp_boot_rom6_aux_link_ack(const DspBootRom6AuxSetup *setup, uint8_t *ack)
{
    if (setup->count != 7u || setup->edge)
        return false;
    const uint8_t frame[MU4_FBUS_REQUEST_SIZE] = {
        0x1e, 0x28, 0, 0, 0, setup->count,
        (uint8_t)(setup->words[0] >> 8), (uint8_t)setup->words[0],
        (uint8_t)(setup->words[1] >> 8), (uint8_t)setup->words[1],
        (uint8_t)(setup->words[2] >> 8), (uint8_t)setup->words[2],
        (uint8_t)(setup->words[3] >> 8),
    };
    return mu4_fbus_request_ack(frame, sizeof frame, ack);
}

static unsigned take_mu4(uint16_t *shared, uint8_t *frame, unsigned capacity, bool wire)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL)
        return 0;
    const unsigned bytes = mdi_frame_len(shared[head]);
    const unsigned words = 1u + (bytes + 1u) / 2u;
    if (mdi_frame_opcode(shared[head]) != 0x05u || bytes < MU4_FBUS_ACK_SIZE ||
        bytes > MU4_FBUS_APP_FRAME_MAX + 1u ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words)
        return 0;
    const unsigned length = 6u + ring_word(shared, head, 3);
    /* ROM6 uses the FBUS header's length and discards the spare MDI byte. */
    if (length < MU4_FBUS_ACK_SIZE || length > MU4_FBUS_APP_FRAME_MAX ||
        length + (wire ? (length & 1u) + 2u : 0u) > capacity ||
        bytes < length || bytes > length + 1u || ring_word(shared, head, 1) != 0x1e28u)
        return 0;
    for (unsigned i = 0; i < length; ++i) {
        const uint16_t word = ring_word(shared, head, 1u + i / 2u);
        frame[i] = i & 1u ? (uint8_t)word : (uint8_t)(word >> 8);
    }
    if (!wire && !mu4_fbus_data_frame(frame, length))
        return 0;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + words) % BOOT_MDI_SEND_TAIL);
    if (!wire)
        return length;
    /* Emulate the ROM6 transmitter. U301 handles registration, ACKs and
     * applications itself. Never forward the unused MDI record byte. */
    const unsigned padded = length + (length & 1u);
    for (unsigned i = length; i < padded + 2; ++i)
        frame[i] = 0;
    for (unsigned i = 0; i < length; ++i)
        frame[padded + (i & 1u)] ^= frame[i];
    return padded + 2;
}

unsigned dsp_boot_rom6_take_mu4_data(uint16_t *shared, uint8_t *frame, unsigned capacity)
{
    return take_mu4(shared, frame, capacity, false);
}

unsigned dsp_boot_rom6_take_mu4_wire(uint16_t *shared, uint8_t *frame, unsigned capacity)
{
    return take_mu4(shared, frame, capacity, true);
}

bool dsp_boot_rom6_mu4_retire_ack(uint16_t *shared, uint16_t *type_sequence)
{
    /* The MDI record carries an extra byte after the declared FBUS body.
     * ROM6 drops it when constructing the wire frame. An ACK generates
     * no return record. */
    const unsigned bytes = MU4_FBUS_ACK_SIZE + 1u;
    const unsigned words = 1u + (bytes + 1u) / 2u;
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words ||
        shared[head] != mdi_frame_word(0x05, bytes) ||
        ring_word(shared, head, 1) != 0x1e28u ||
        ring_word(shared, head, 2) != 0x007fu ||
        ring_word(shared, head, 3) != 2u)
        return false;
    const unsigned ack = mu4_fbus_ack_id(ring_word(shared, head, 4));
    if ((ack & 0x00f8u) || ((ack >> 8) != 0u && (ack >> 8) != 0xd0u))
        return false;

    if (type_sequence)
        *type_sequence = (uint16_t)ack;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + words) % BOOT_MDI_SEND_TAIL);
    return true;
}

bool dsp_boot_rom6_mu4_registration_ack(uint16_t *shared, uint8_t *ack)
{
    /* Round the declared body to the DSP's last 16-bit write. */
    const unsigned bytes = MU4_FBUS_REGISTRATION_SIZE + 1u;
    const unsigned words = 1u + bytes / 2u;
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words ||
        shared[head] != mdi_frame_word(0x05, bytes))
        return false;

    uint8_t frame[MU4_FBUS_REGISTRATION_SIZE];
    for (unsigned i = 0; i < sizeof frame; ++i) {
        const uint16_t word = ring_word(shared, head, 1u + i / 2u);
        frame[i] = i & 1u ? (uint8_t)word : (uint8_t)(word >> 8);
    }
    if (!mu4_fbus_registration_ack(frame, sizeof frame, ack))
        return false;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + words) % BOOT_MDI_SEND_TAIL);
    return true;
}

bool dsp_boot_mdi_aux_control_ready(const uint16_t *shared, bool ir_fitted)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < 3u ||
        shared[head] != mdi_frame_word(0x4c, 4))
        return false;

    const uint16_t config = ring_word(shared, head, 1);
    const uint16_t scale = ring_word(shared, head, 2);
    /* The idle branch is known on both ROM families. The active branches
     * consult separate service flags before entering the PA36 transaction. */
    /* NSM-3 issues two releases on timeout, 0000 010A followed by
     * 0000 0004. Both run the idle PA36 transaction. */
    return ((config == 0 || config == 0x0080u) && (scale >> 8) == 1u) ||
           (ir_fitted && !config && scale == 4u);
}

bool dsp_boot_mdi_aux_control(DspBootAuxControl *control, uint16_t *shared, bool ir_fitted)
{
    if (!dsp_boot_mdi_aux_control_ready(shared, ir_fitted))
        return false;
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const uint16_t config = ring_word(shared, head, 1);
    const unsigned scale = ring_word(shared, head, 2);
    const unsigned fine = scale & 0xffu;
    control->mode = 2;
    control->pending = 0x0800u | config;
    control->scale_slow = ((scale >> 8) * 347u) >> 4;
    control->scale_fast = fine == 0xffu ? UINT16_MAX : (fine * 3467u) >> 4;
    control->edge = 1;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 3u) % BOOT_MDI_SEND_TAIL);
    return true;
}

/* NME-3 5.13 A requests the wired data interface. After draining
 * the last F-Bus word, ROM4 switches PA36 to single characters at
 * 19200 bit/s. It does not run the idle/release strobe sequence. */
enum { ROM4_AUX_WIRED = 0x028c };

bool dsp_boot_mdi_rom4_aux_active(DspBootAuxControl *control, uint16_t *shared)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < 3u ||
        shared[head] != mdi_frame_word(0x4c, 4) ||
        ring_word(shared, head, 1) != ROM4_AUX_WIRED ||
        ring_word(shared, head, 2) != 0x01ffu || control->edge)
        return false;
    control->mode = 2;
    control->pending = ROM4_AUX_WIRED;
    control->scale_slow = 347u >> 4;
    control->scale_fast = UINT16_MAX;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 3u) % BOOT_MDI_SEND_TAIL);
    return true;
}

enum { ROM6_AUX_PARAMETER_MODE = 0x8100 };

bool dsp_boot_mdi_rom6_aux_active(DspBootAuxControl *control,
                                  DspBootAuxParameters *parameters, uint16_t *shared)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL)
        return false;
    const unsigned count = mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL);
    if (count >= 3u && shared[head] == mdi_frame_word(0x4c, 4) &&
        ring_word(shared, head, 1) == 0x0280u && ring_word(shared, head, 2) == 0x01ffu) {
        control->mode = 2;
        control->pending = DSP_BOOT_ROM6_AUX_ACTIVE_PENDING;
        control->scale_slow = 347u >> 4;
        control->scale_fast = UINT16_MAX;
        parameters->awaiting_parameters = 1;
        shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 3u) % BOOT_MDI_SEND_TAIL);
        return true;
    }
    if (control->pending != DSP_BOOT_ROM6_AUX_ACTIVE_PENDING || count < 5u ||
        shared[head] != mdi_frame_word(0x4d, 8) ||
        ring_word(shared, head, 1) != ROM6_AUX_PARAMETER_MODE ||
        ring_word(shared, head, 2) != 0x0400u || ring_word(shared, head, 4) != 0x0100u)
        return false;
    if (parameters->awaiting_parameters) {
        parameters->awaiting_parameters = 0;
        control->edge = 1;
    }
    for (unsigned index = 0; index < 4u; ++index)
        parameters->words[index] = ring_word(shared, head, index + 1u);
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + 5u) % BOOT_MDI_SEND_TAIL);
    return true;
}

unsigned dsp_boot_rom6_aux_active_step(DspBootAuxControl *control,
                                       DspBootAuxParameters *parameters)
{
    switch (control->edge) {
    case 1:
        control->pa1_status = 0x0100u;
        control->edge = 2;
        return 6;
    case 2:
        control->pa2_control_enabled = 0;
        control->edge = 3;
        return 5;
    case 3:
        parameters->pa0c_control_enabled = 1;
        control->edge = 0;
        break;
    }
    return 0;
}

bool dsp_boot_rom6_aux_active_valid(const DspBootAuxControl *control,
                                    const DspBootAuxParameters *parameters, unsigned version)
{
    const bool has_parameters = parameters->words[0] != 0;
    if (parameters->pa0c_control_enabled > 1u || parameters->awaiting_parameters > 1u ||
        (!has_parameters && (parameters->words[1] || parameters->words[2] ||
                             parameters->words[3] || parameters->pa0c_control_enabled)))
        return false;
    if (version != 6)
        return !has_parameters && !parameters->awaiting_parameters;
    if (has_parameters && (parameters->words[0] != ROM6_AUX_PARAMETER_MODE ||
        parameters->words[1] != 0x0400u || parameters->words[3] != 0x0100u))
        return false;
    if (control->pending != DSP_BOOT_ROM6_AUX_ACTIVE_PENDING)
        return !parameters->awaiting_parameters;
    return control->edge ? has_parameters && !parameters->awaiting_parameters
                         : has_parameters || parameters->awaiting_parameters;
}

unsigned dsp_boot_aux_control_step(DspBootAuxControl *control, Dsp54CobbaPar *parallel,
                                   unsigned version)
{
    enum { CLEAR_STROBE, COMMAND, ACK, ACK_CLEAR, STATUS, SET_STROBE, ENABLE, END };
    struct Edge { uint8_t action, following; };
    /* Inter-write intervals in MCU RTCs. ROM6 port polls have a few RTCs of
     * phase variation at 7:2. These intervals follow the 3330 reference. */
    static const struct Edge rom4[] = {
        {CLEAR_STROBE, 3}, {COMMAND, 17}, {ACK_CLEAR, 5}, {ACK, 15},
        {ACK, 15}, {SET_STROBE, 5}, {STATUS, 7}, {ACK, 8}, {ENABLE, 5}, {END, 0},
    };
    static const struct Edge rom6[] = {
        {CLEAR_STROBE, 9}, {COMMAND, 15}, {ACK, 5}, {CLEAR_STROBE, 5},
        {ACK, 14}, {ACK, 18}, {SET_STROBE, 8}, {STATUS, 10},
        {ACK, 8}, {ENABLE, 7}, {END, 0},
    };
    const struct Edge edge = (version == 4 ? rom4 : rom6)[control->edge++ - 1u];
    const uint16_t ready = cobba_parallel_control_read();
    switch (edge.action) {
    case CLEAR_STROBE:
        control->pa0_strobe = 0;
        break;
    case COMMAND:
        cobba_parallel_latch_write(parallel, 0x36, ready | 0x801cu);
        control->pa0_strobe = 1;
        break;
    case ACK_CLEAR:
        cobba_parallel_latch_write(parallel, 0x36, ready);
        control->pa0_strobe = 0;
        break;
    case ACK:
        cobba_parallel_latch_write(parallel, 0x36, ready);
        break;
    case STATUS:
        control->pa1_status = 0x0700u;
        break;
    case SET_STROBE:
        control->pa0_strobe = 1;
        break;
    case ENABLE:
        control->pa2_control_enabled = 1;
        break;
    case END:
        /* PA0C bit 0 does not persist through the shared read mask. */
        control->pending = 0;
        control->edge = 0;
        break;
    }
    return edge.following;
}

bool dsp_boot_aux_control_valid(const DspBootAuxControl *control, unsigned version, bool running)
{
    if (version == 4 && control->pending == ROM4_AUX_WIRED)
        return !running && !control->edge && control->mode == 2u &&
            control->scale_slow == (347u >> 4) && control->scale_fast == UINT16_MAX &&
            control->pa0_strobe <= 1u && control->pa2_control_enabled <= 1u;
    if (version == 6 && control->pending == DSP_BOOT_ROM6_AUX_ACTIVE_PENDING)
        return control->edge <= 3u && (control->edge != 0) == running && control->mode == 2u &&
            control->pa0_strobe <= 1u && control->pa2_control_enabled <= 1u;
    return control->edge <= (version == 4 ? 10u : 11u) &&
        (control->edge != 0) == running &&
        (control->pending != 0) == running &&
        (!running || (control->mode == 2 &&
                      (control->pending == 0x0800u || control->pending == 0x0880u))) &&
        control->pa0_strobe <= 1 && control->pa2_control_enabled <= 1;
}

#endif
