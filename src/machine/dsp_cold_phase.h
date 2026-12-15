#ifndef DCT3_DSP_COLD_PHASE_H
#define DCT3_DSP_COLD_PHASE_H

#include <stdbool.h>
#include <stdint.h>
#include "machine/dsp_boot_mdi.h"
#include "machine/dsp_boot_radio.h"
#include "dsp/hle/upload_verify.h"
#include "dsp/host/dsp_hpi.h"

/* Values are stored in the event DSP snapshot. Keep their order stable. */
typedef enum ColdPhase {
    COLD_HELD,
    COLD_VERSION_B,
    COLD_VERSION_A,
    COLD_STREAM,
    COLD_TRAILER,
    COLD_COBBA,
    COLD_PARKED,
    WARM_REQUEST_ENTRY,
    WARM_WAIT_ENTRY,
    WARM_CONSUME_ENTRY,
    WARM_REQUEST_MAIN,
    WARM_WAIT_MAIN,
    WARM_COPY_MAIN,
    RUN_SETUP,
    RUN_MDI_REPLY,
    RUN_DEFERRED_OVERLAY,
    RUN_ROM6_CCCH_REQUEST,
    RUN_ROM6_CCCH_OVERLAY,
    RUN_HALTED_MDI,
    RUN_HALTED_SHORT,
    RUN_AUX_CONTROL
} ColdPhase;

static inline bool cold_phase_halted(ColdPhase phase)
{
    return phase == RUN_HALTED_MDI || phase == RUN_HALTED_SHORT;
}

static inline const char *cold_phase_name(ColdPhase phase)
{
    static const char *const labels[] = {
        [COLD_HELD] = "HELD",
        [COLD_VERSION_B] = "VERSION B",
        [COLD_VERSION_A] = "VERSION A",
        [COLD_STREAM] = "UPLOAD",
        [COLD_TRAILER] = "UPLOAD TRAILER",
        [COLD_COBBA] = "COBBA SETUP",
        [COLD_PARKED] = "PARKED",
        [WARM_REQUEST_ENTRY] = "ENTRY REQUEST",
        [WARM_WAIT_ENTRY] = "ENTRY WAIT",
        [WARM_CONSUME_ENTRY] = "ENTRY COPY",
        [WARM_REQUEST_MAIN] = "MAIN REQUEST",
        [WARM_WAIT_MAIN] = "MAIN WAIT",
        [WARM_COPY_MAIN] = "MAIN COPY",
        [RUN_SETUP] = "RESIDENT",
        [RUN_MDI_REPLY] = "MDI REPLY",
        [RUN_DEFERRED_OVERLAY] = "OVERLAY ACK",
        [RUN_ROM6_CCCH_REQUEST] = "CCCH REQUEST",
        [RUN_ROM6_CCCH_OVERLAY] = "CCCH OVERLAY",
        [RUN_HALTED_MDI] = "UNMODELED MDI",
        [RUN_HALTED_SHORT] = "UNMODELED SHORT",
        [RUN_AUX_CONTROL] = "AUX CONTROL",
    };
    return (unsigned)phase < sizeof labels / sizeof *labels && labels[phase]
        ? labels[phase] : "UNKNOWN";
}

/* Input classes and payload for the event worker. */
typedef enum ColdEventKind {
    COLD_READ,
    COLD_WRITE,
    COLD_CONTROL,
    COLD_ADVANCE,
    COLD_RESET,
    COLD_POST_MDI,
    COLD_DSPINT,
    COLD_RX_SAMPLES,
    COLD_RX_FCCH_I,
    COLD_RX_FCCH_Q,
    COLD_RX_SCH,
    COLD_RX_BCCH,
    COLD_RX_RSSI,
    COLD_RX_ROM4_MANUAL,
    COLD_RX_ROM4_CANDIDATE,
    COLD_RX_ROM4_NEIGHBOUR_SCH,
    COLD_RX_ROM4_NEIGHBOUR_BCCH,
    COLD_RX_ROM6_POWER,
    COLD_RX_ROM4_TRAFFIC
} ColdEventKind;

typedef struct ColdEvent {
    uint32_t address;
    uint32_t size;
    uint32_t value;
    uint8_t serial[4];
} ColdEvent;

typedef struct WarmCopy {
    unsigned source;
    unsigned dest;
    unsigned count;
    uint16_t remaining;
    uint8_t finished;
} WarmCopy;

typedef struct ColdState {
    uint16_t shared[DSP_HPI_WORD_COUNT];
    uint16_t warm_words[UINT16_MAX + 1u];
    Dsp54CobbaRegs cobba;
    DspBootMdi mdi;
    DspBootRadio receiver;
    uint8_t mdi_response[BOOT_MDI_SIMLOCK_SIZE];
    DspUploadVerify crc;
    DspUploadAck pending;
    WarmCopy copy;
    uint64_t deadline;
    uint64_t cobba_deadline;
    uint64_t mdi_not_before;
    uint64_t rom4_page_due;
    uint64_t rom4_ccch_event_due;
    uint64_t rom6_temperature_due;
    uint64_t rom6_channel_change_due;
    uint32_t final_crc;
    ColdPhase phase;
    uint8_t released;
    uint8_t cold_complete;
    uint8_t mdi_posted;
    uint8_t mdi_response_size;
    uint8_t codec_status;
    uint8_t rom4_page;
    uint8_t host_payload_status;
    uint8_t traffic_audio_enabled;
    unsigned warm_block;
} ColdState;

#endif
