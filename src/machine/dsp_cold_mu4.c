#include "machine/machine.h"

#if DCT3_HAS_C54X
#include "machine/dsp_cold_internal.h"
#include "machine/dsp_boot_mdi.h"
#include "dsp/c54x/mu4/board.h"
#include "gsm/radio/clocks.h"

static uint32_t wire_word_clocks(const ColdBoot *boot)
{
    return mu4_fbus_word_clocks(boot->owner->mad2.model->asic.dsp_accif_baud, GSM_MCU_HZ);
}

bool dsp_cold_mu4_attach(void *context, struct Mu4Board *board)
{
    ColdBoot *boot = context;
    if (!boot || boot->version != 6 || !boot->owner->mad2.model->asic.dsp_accif_baud)
        return false;
    dsp54_mu4_controller_bind(&boot->mu4_controller, board);
    if (mu4_board_has_u301(board))
        boot->mu4_powerup_due = 0;
    return true;
}

bool dsp_cold_mu4_jack(const void *context, Mu4Jack jack, bool *inserted)
{
    const ColdBoot *boot = context;
    return boot && mu4_board_jack(boot->mu4_controller.board, jack, inserted);
}

bool dsp_cold_mu4_set_jack(void *context, Mu4Jack jack, bool inserted)
{
    ColdBoot *boot = context;
    return boot && dsp54_mu4_controller_set_jack(&boot->mu4_controller, jack, inserted);
}

bool dsp_cold_mu4_request(ColdBoot *boot, uint64_t rtc)
{
    if (boot->version != 6 || !boot->owner->mad2.model->asic.dsp_accif_baud)
        return false;
    ColdState *state = &boot->state;
    if (mu4_board_has_u301(boot->mu4_controller.board)) {
        uint8_t wire[2 * MU4_WIRE_WORDS];
        unsigned count = dsp_boot_rom6_take_mu4_wire(state->shared, wire, sizeof wire);
        if (!count)
            return false;
        dsp54_mu4_controller_sync(&boot->mu4_controller);
        /* The handset has already committed this frame even if the
         * receiving UART is disabled or overruns. */
        mu4_board_receive(boot->mu4_controller.board, rtc, wire, count);
        return true;
    }
    uint8_t frame[MU4_FBUS_APP_FRAME_MAX];
    const unsigned length = dsp_boot_rom6_take_mu4_data(state->shared, frame, sizeof frame);
    if (!length)
        return false;
    /* ROM6 has transmitted the complete record even with the peer absent.
     * Leave reception idle and let the CMT decide whether to retry. */
    if (!boot->mu4_controller.board)
        return true;
    const uint64_t arrived = rtc + (uint64_t)wire_word_clocks(boot) *
        ((length + 1u) / 2u + 1u);
    if (dsp54_mu4_controller_request(&boot->mu4_controller, arrived, frame, length,
                                     state->mdi_response)) {
        state->mdi_response_size = MU4_FBUS_ACK_SIZE;
        state->phase = RUN_MDI_REPLY;
        state->deadline = arrived + (uint64_t)wire_word_clocks(boot) * MU4_FBUS_ACK_WORDS;
    }
    return true;
}

bool dsp_cold_mu4_key(void *context, const DspHostServices *svc, uint8_t raw, bool down)
{
    ColdBoot *boot = context;
    if (!boot || boot->version != 6 || !boot->owner->mad2.model->asic.dsp_accif_baud)
        return false;
    /* The owner has joined the event worker before queueing physical input. */
    dsp54_mu4_controller_sync(&boot->mu4_controller);
    if (mu4_board_has_u301(boot->mu4_controller.board))
        return mu4_board_key(boot->mu4_controller.board, raw, down);
    const uint64_t due = svc->clock.rtc_mono + MU4_FBUS_KEY_WORDS * (uint64_t)wire_word_clocks(boot);
    return mu4_fbus_queue_key(&boot->mu4_keys, due, raw, down);
}

bool dsp_cold_mu4_retire_ack(ColdBoot *boot, uint64_t rtc)
{
    uint16_t ack;
    if (!dsp_boot_rom6_mu4_retire_ack(boot->state.shared, &ack))
        return false;
    Mu4FbusKeys *keys = &boot->mu4_keys;
    const unsigned sequence = boot->mu4_controller.board
        ? boot->mu4_controller.key_sequence : (keys->edge + 2u) & 7u;
    if (keys->count && keys->next_word == MU4_FBUS_KEY_WORDS && ack == sequence) {
        const uint64_t next = rtc + (MU4_FBUS_ACK_WORDS + MU4_FBUS_KEY_WORDS) *
                                    (uint64_t)wire_word_clocks(boot);
        mu4_fbus_key_acked(keys, next);
    }
    return true;
}

uint64_t dsp_cold_mu4_deadline(const ColdBoot *boot)
{
    const Dsp54Mu4Controller *controller = &boot->mu4_controller;
    const uint64_t service = mu4_board_next_service(controller->board);
    if (boot->state.phase != RUN_SETUP)
        return service;
    uint64_t due = boot->mu4_powerup_due;
    if (!due && boot->mu4_keys.count)
        due = boot->mu4_keys.due;
    if (!boot->mu4_powerup_due && controller->count &&
        (!due || !dsp54_mu4_key_turn(controller, due)))
        due = controller->reply_due;
    if (!due && boot->fbus && controller->ready && !mu4_board_has_u301(controller->board))
        due = dsp54_mu4_rejoin_deadline(boot->fbus);
    return due && due < service ? due : service;
}

void dsp_cold_mu4_receive(ColdBoot *boot, uint64_t rtc)
{
    Dsp54Mu4Controller *controller = &boot->mu4_controller;
    dsp54_mu4_controller_tick(controller, rtc, boot->mu4_keys.count, boot->mu4_powerup_due);
    if (boot->state.phase != RUN_SETUP)
        return;
    if (boot->mu4_powerup_due > rtc)
        return;
    if (boot->mu4_powerup_due) {
        const bool registration = boot->mu4_startup_phase == MU4_STARTUP_REGISTRATION;
        if (!boot->mdi_reply && dsp_cold_post_mdi_reply(boot, 0x8e,
                registration ? mu4_fbus_registration : mu4_fbus_powerup,
                registration ? MU4_FBUS_REGISTRATION_SIZE : MU4_FBUS_POWERUP_SIZE))
            boot->mu4_powerup_due = registration ? rtc + MU4_REGISTRATION_RETRY_RTC : 0;
        else
            boot->mu4_powerup_due = rtc + DSP_FRAME_RTC;
        return;
    }

    dsp54_mu4_controller_queue_jacks(controller, rtc);
    if (boot->fbus && controller->ready && boot->owner->mad2.model->asic.dsp_accif_baud)
        dsp54_mu4_rejoin(controller, boot->fbus, rtc, boot->mu4_keys.count,
                         MU4_FBUS_REGISTRATION_WORDS * wire_word_clocks(boot));
    if (!dsp54_mu4_key_turn(controller, rtc)) {
        if (controller->reply_due <= rtc) {
            controller->processing = false;
            uint8_t frame[MU4_FBUS_APP_FRAME_MAX];
            const unsigned length = 6u + controller->reply[2];
            if (length > sizeof frame || (length + 1u) / 2u + 1u != controller->count) {
                controller->count = 0;
                controller->reply_due = 0;
                return;
            }
            for (unsigned i = 0; i < length; ++i) {
                const uint16_t word = controller->reply[i / 2u];
                frame[i] = i & 1u ? (uint8_t)word : (uint8_t)(word >> 8);
            }
            if (!boot->mdi_reply && dsp_cold_post_mdi_reply(boot, 0x8e, frame, length)) {
                controller->count = 0;
                controller->reply_due = 0;
            } else {
                controller->reply_due = rtc + DSP_FRAME_RTC;
            }
        }
        return;
    }
    Mu4FbusKeys *keys = &boot->mu4_keys;
    if (!keys->count || keys->due > rtc)
        return;
    const uint8_t sequence = dsp54_mu4_key_sequence(controller, keys);
    uint8_t frame[MU4_FBUS_KEY_SIZE];
    mu4_fbus_key(frame, keys->raw[keys->head], keys->down[keys->head], sequence);
    if (!boot->mdi_reply && dsp_cold_post_mdi_reply(boot, 0x8e, frame, sizeof frame)) {
        if (!keys->next_word)
            dsp54_mu4_key_started(controller, sequence);
        keys->next_word = MU4_FBUS_KEY_WORDS;
        keys->due = rtc + MU4_FBUS_KEY_RETRY_RTC + MU4_FBUS_KEY_WORDS *
                          (uint64_t)wire_word_clocks(boot);
    } else {
        keys->due = rtc + DSP_FRAME_RTC;
    }
}
#endif
