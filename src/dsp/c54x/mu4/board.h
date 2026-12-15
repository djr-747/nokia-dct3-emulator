#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct Mu4Board Mu4Board;
/* Time at the headphone jack, in handset RTC cycles. Silence emitted
 * while the jack is open has no presentation timestamp (zero). */
typedef void (*Mu4AudioSink)(void *opaque, uint64_t cycle, int16_t left, int16_t right);
enum { MU4_AUDIO_SAMPLE_HZ = 44100 };

/* The resident is a TI boot table and NAND is the sparse factory or saved
 * image. The board owns its runtime copies. The RTC rate is in Hz. */
Mu4Board *mu4_board_create(const uint8_t *resident, size_t resident_size,
                           const uint8_t *nand, size_t nand_size, uint32_t rtc_hz);
void mu4_board_destroy(Mu4Board *board);
#ifdef DCT3_MU4_WORKER
/* Stop the worker before saving NAND, replacing sinks or detaching. */
bool mu4_board_start_worker(Mu4Board *board);
void mu4_board_stop_worker(Mu4Board *board);
#endif
/* The first member of Mu4Board is the handset-facing view. The clock
 * owner publishes a grant before waking the worker. It reads the actual
 * device deadline only when all grants have been joined. Jack transitions
 * are serialized with the board. Keep the hot queries out of the DSP core. */
typedef struct {
    uint64_t issued_due, device_due;
    bool mono_inserted, stereo_inserted;
} Mu4BoardPins;

static inline const Mu4BoardPins *mu4_board_pins(const Mu4Board *board)
{
    return (const Mu4BoardPins *)board;
}

static inline bool mu4_board_stereo_inserted(const Mu4Board *board)
{
    return mu4_board_pins(board)->stereo_inserted;
}
void mu4_board_set_stereo(Mu4Board *board, bool inserted);
static inline bool mu4_board_mono_inserted(const Mu4Board *board)
{
    return mu4_board_pins(board)->mono_inserted;
}
void mu4_board_set_mono(Mu4Board *board, bool inserted);
/* Media status carried alongside the controller's physical jack states. */
typedef struct {
    uint8_t status;
    uint8_t media[2];
} Mu4MediaStatus;

Mu4MediaStatus mu4_board_media_status(const Mu4Board *board);
bool mu4_board_update_media_status(Mu4Board *board, Mu4MediaStatus status);
void mu4_board_select_fm(Mu4Board *board, bool selected);
void mu4_board_select_phone(Mu4Board *board, bool selected);
void mu4_board_xear(Mu4Board *board, uint64_t rtc, int16_t sample);
void mu4_board_set_audio_sink(Mu4Board *board, Mu4AudioSink sink, void *opaque);

/* Run the independent oscillator to a monotonic handset RTC boundary. */
static inline uint64_t mu4_board_next_service(const Mu4Board *board)
{
    if (!board)
        return UINT64_MAX;
    const Mu4BoardPins *pins = mu4_board_pins(board);
    return pins->issued_due ? pins->issued_due : pins->device_due;
}
bool mu4_board_advance(Mu4Board *board, uint64_t rtc);

enum {
    MU4_MCBSP_PAYLOAD_WORDS = 79,
    MU4_MCBSP_FRAME_WORDS = MU4_MCBSP_PAYLOAD_WORDS + 6,
};

/* Synchronous observation at the last word of each validated frame or ACK.
 * The words are owned by the board and only valid during the callback. */
typedef void (*Mu4SerialSink)(void *opaque, bool from_dsp, uint64_t rtc,
                              uint64_t cycles, uint16_t clkmd, const uint16_t *words, unsigned count);
void mu4_board_set_serial_sink(Mu4Board *board, Mu4SerialSink sink, void *opaque);

typedef struct Mu4Packet {
    uint16_t words[MU4_MCBSP_PAYLOAD_WORDS];
    uint8_t length;
    bool mode_accepted;
} Mu4Packet;

/* A queued request becomes eligible at its handset RTC tick. The McBSP ACK
 * retires the transmission. Application packets use a separate FIFO. */
bool mu4_board_submit(Mu4Board *board, uint64_t rtc, const uint8_t *request, size_t length);
bool mu4_board_take_packet(Mu4Board *board, Mu4Packet *packet);
bool mu4_board_nand_dirty(const Mu4Board *board);
size_t mu4_board_nand_size(const Mu4Board *board);
bool mu4_board_nand_save(const Mu4Board *board, uint8_t *image, size_t length);
