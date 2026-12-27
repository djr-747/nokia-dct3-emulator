#pragma once

#include "board.h"

#include "dsp/c54x/chips/vc5416/vc5416.h"
#include "codec.h"
#include "nand.h"
#include "phone.h"
#include "tuner.h"
#include "worker.h"

enum {
    GPIOCR = 0x3c, GPIOSR = 0x3d,
    USB_ADDRESS_MASK = 0xe000, USB_ADDRESS = 0xc000, USB_COMMAND_PIN = 1,
    USB_SET_DMA = 0xfb, USB_DMA_ENABLE = 4, USB_DMA_AUTORELOAD = 0x10,
    CODEC_PORT = 1, HOST_PORT = 2,
    HOST_WAKE = 18, HOST_RINT = 22, HOST_XINT = 23, HOST_TX_REQUEST = 1u << 4,
    HOST_FRAME = 0x1e, HOST_ACK = 0x7f, HOST_SYNC = 0xaa, HOST_END = 0x55,
    HOST_WORD_CLOCKS = 768, MU4_CRYSTAL_HZ = 11995200, RTC_SHIFT = 16,
    PACKET_QUEUE_SIZE = 8, REQUEST_QUEUE_SIZE = 8,
    HOST_ACK_TIMEOUT_CLOCKS = 25000000, HOST_MAX_ATTEMPTS = 3,
    MAX_CATCHUP_CLOCKS = 450000000,
};

typedef struct Mu4HostRequest {
    uint64_t rtc_fixed;
    uint8_t bytes[MU4_MCBSP_PAYLOAD_WORDS];
    uint8_t length;
} Mu4HostRequest;

typedef struct {
    uint8_t handset_id, dsp_id, level;
    bool pending;
} Mu4Fade;

typedef struct {
    uint16_t words[MU4_MCBSP_FRAME_WORDS];
    unsigned used;
} Mu4McbspFrame;

typedef struct Mu4Serial {
    uint16_t incoming[MU4_MCBSP_FRAME_WORDS];
    Mu4McbspFrame outgoing;
    Mu4Packet packets[PACKET_QUEUE_SIZE];
    Mu4HostRequest requests[REQUEST_QUEUE_SIZE];
    Mu4Fade fade;
    uint16_t tx_word, ack_sequence;
    unsigned count, sent;
    uint64_t next_word, request_deadline;
    uint8_t sequence, request_head, request_count, packet_head, packet_count;
    uint8_t attempts;
    bool tx_pending, ack_pending, failed;
} Mu4Serial;

struct Mu4Board {
    Mu4BoardPins pins;
    struct Mu4U301 *u301;
    uint32_t rtc_hz;
#ifdef DCT3_MU4_WORKER
    Mu4Worker *worker;
#endif
    /* Keep the host's jack and deadline reads out of the worker's hot
     * register cache line. The ROM is read-only after initialization. */
    uint16_t rom[0x4000];
    Vc5416 chip;
    Mu4Nand nand;
    Mu4Tuner tuner;
    Mu4Codec codec;
    Mu4Serial host;
    Mu4MediaStatus media_status;
    uint16_t gpio_outputs;
    uint64_t codec_ready;
    Mu4SerialSink serial_sink;
    void *serial_opaque;
    Mu4AudioSink audio_sink;
    void *audio_opaque;
    Mu4LineSource line_source;
    void *line_opaque;
    uint64_t audio_at;
    unsigned audio_phase, word_in_frame, samples;
    int16_t line_input[2], headphone[2];
    uint8_t usb_command, usb_dma_config, audio_mode;
    Mu4Xear xear;
    Mu4Input input;
    bool media_status_known;
    bool clock_failed;
    uint64_t rtc_fixed;
    uint32_t rtc_service_ticks;
    /* Eight extra fraction bits keep the accumulated RTC precise across
     * short and split grants. CLKMD supports rates up to 15 x CLKIN. */
    uint8_t rtc_fraction;
    uint64_t rtc_step[4 * 15 + 1];
};

void mu4_hle_step(Mu4Board *board);
unsigned mu4_mcbsp_accept(Mu4McbspFrame *frame, bool from_dsp, uint16_t word);
void mu4_observe_serial(const Mu4Board *board, bool from_dsp, const uint16_t *words, unsigned count);

/* The controller owns U101 reset and serial clocks in firmware mode. */
bool mu4_dsp_advance(Mu4Board *board, uint64_t rtc);
bool mu4_dsp_start(Mu4Board *board, const uint8_t *table, size_t length);
bool mu4_u301_init(Mu4Board *board, const Mu4Profile *profile, const Mu4Firmware *images);
bool mu4_u301_advance(Mu4Board *board, uint64_t rtc);
void mu4_u301_jacks(Mu4Board *board);
