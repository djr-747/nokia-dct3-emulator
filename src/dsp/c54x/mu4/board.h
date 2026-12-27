#pragma once

#include "hw/mu4/profile.h"
#include "dsp/host/dsp_mu4_jacks.h"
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
/* With a U301 program the controller releases U101 and sends the boot
 * table from its own flash. A supplied U101 mask ROM runs the real loader.
 * Otherwise the TI serial loader consumes that same stream. Without U301
 * the HLE starts U101 from the resident table as before. */
enum { MU4_U301_BYTES = 16384, MU4_MASKROM_BYTES = 32768, MU4_WIRE_WORDS = 46 };

typedef struct {
    const uint8_t *resident, *u301, *maskrom;
    size_t resident_size, u301_size, maskrom_size;
} Mu4Firmware;

Mu4Board *mu4_board_create_profile(const Mu4Profile *profile, const Mu4Firmware *images,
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
    uint64_t issued_due, device_due, jack_due;
    bool mono_inserted, stereo_inserted, line_inserted, firmware;
    uint8_t jack_reported; /* last stable combination sent by HLE */
} Mu4BoardPins;

static inline const Mu4BoardPins *mu4_board_pins(const Mu4Board *board)
{
    return (const Mu4BoardPins *)board;
}

static inline bool mu4_board_has_u301(const Mu4Board *board)
{
    return board && mu4_board_pins(board)->firmware;
}

/* The board input owner must join any outstanding worker grant first.
 * Incoming characters are paced at the handset's 115200 baud. Outgoing
 * frames include the actual padding and two wire checksums. */
bool mu4_board_key(Mu4Board *board, uint8_t raw, bool down);
bool mu4_board_receive(Mu4Board *board, uint64_t rtc, const uint8_t *bytes, size_t count);
unsigned mu4_board_take_wire(Mu4Board *board, uint16_t words[MU4_WIRE_WORDS]);

typedef struct {
    uint64_t clocks, instructions, interrupts;
    uint32_t resets, tx_bytes, rx_bytes, to_dsp, from_dsp, overruns;
    uint16_t pc, address, opcode;
    bool failed, released, booting;
} Mu4U301Status;
bool mu4_board_u301_status(const Mu4Board *board, Mu4U301Status *status);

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
bool mu4_board_jack(const Mu4Board *board, Mu4Jack jack, bool *inserted);
bool mu4_board_set_jack(Mu4Board *board, Mu4Jack jack, bool inserted);
/* Poll the HLE's PLUG_SCAN task. Hold a stable result until the UART
 * is available. A firmware controller scans the port independently. */
bool mu4_board_jacks_pending(const Mu4Board *board);
bool mu4_board_scan_jacks(Mu4Board *board, uint64_t now, bool busy);
/* U602 input pins P6.1:P6.0 (ADC_SEL2:ADC_SEL1). The controller can
 * change the selector independently of the plugs. Read after joining. */
typedef enum { MU4_LINE = 0, MU4_FM = 1, MU4_PHONE = 2, MU4_DISCONNECTED = 3 } Mu4Input;
Mu4Input mu4_board_input(const Mu4Board *board);
uint8_t mu4_board_audio_mode(const Mu4Board *board);
/* Media status carried alongside the controller's physical jack states. */
typedef struct {
    uint8_t status;
    uint8_t media[2];
} Mu4MediaStatus;

Mu4MediaStatus mu4_board_media_status(const Mu4Board *board);
bool mu4_board_update_media_status(Mu4Board *board, Mu4MediaStatus status);
void mu4_board_xear(Mu4Board *board, uint64_t rtc, int16_t sample);
void mu4_board_set_audio_sink(Mu4Board *board, Mu4AudioSink sink, void *opaque);

/* The clock owner reads one stereo pair per codec frame when the line
 * plug is present and U602 selects it. Bind only with the worker joined. */
typedef void (*Mu4LineSource)(void *opaque, int16_t channels[2]);
void mu4_board_set_line_source(Mu4Board *board, Mu4LineSource source, void *opaque);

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
    bool local; /* U301 can answer a query without waiting for U101. */
} Mu4Packet;

/* A queued request becomes eligible at its handset RTC tick. The McBSP ACK
 * retires the transmission. Application packets use a separate FIFO. */
bool mu4_board_submit(Mu4Board *board, uint64_t rtc, const uint8_t *request, size_t length);
bool mu4_board_take_packet(Mu4Board *board, Mu4Packet *packet);
bool mu4_board_nand_dirty(const Mu4Board *board);
size_t mu4_board_nand_size(const Mu4Board *board);
bool mu4_board_nand_save(const Mu4Board *board, uint8_t *image, size_t length);
