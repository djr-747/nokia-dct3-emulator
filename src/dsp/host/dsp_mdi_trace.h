#ifndef DSP_HOST_MDI_TRACE_H
#define DSP_HOST_MDI_TRACE_H

#include <stdint.h>

/* One coherent read of the four hardware ring cursors.  The values are
 * absolute word indices (MDISND tail/head, then MDIRCV tail/head).  A bridge
 * may acquire this once at its host-tick boundary and let several observers
 * consume the same sample; this keeps diagnostic and production edge logic
 * from issuing duplicate HPI reads. */
typedef struct MdiCursorSnapshot {
    uint16_t snd_tail;
    uint16_t snd_head;
    uint16_t rcv_tail;
    uint16_t rcv_head;
    uint8_t valid;
} MdiCursorSnapshot;

/* Value-only records for the shared MDI transport observer.  The DSP/MDI
 * sampler owns cursor arithmetic and ring reads; this port carries a copied
 * record to the harness formatter without exposing ring memory or machine
 * state to the observer. */
#define DSP_MDI_TRACE_TAG_MAX 16u
#define DSP_MDI_TRACE_ORIGIN_MAX 80u
#define DSP_MDI_TRACE_DATA_MAX 255u

typedef enum DspMdiTraceKind {
    DSP_MDI_TRACE_RECORD = 0,
    DSP_MDI_TRACE_CONSUMED,
} DspMdiTraceKind;

typedef enum DspMdiTraceDirection {
    DSP_MDI_TRACE_M2D = 0,
    DSP_MDI_TRACE_D2M,
} DspMdiTraceDirection;

typedef enum DspMdiTraceRing {
    DSP_MDI_TRACE_SND = 0,
    DSP_MDI_TRACE_RCV,
} DspMdiTraceRing;

typedef struct DspMdiTraceEvent {
    DspMdiTraceKind kind;
    DspMdiTraceDirection direction;
    DspMdiTraceRing ring;
    uint8_t op;
    uint8_t length;
    uint16_t word;
    uint16_t from;
    uint16_t to;
    uint64_t dsp_steps;
    uint64_t mcu_steps;
    uint8_t data_len;
    uint8_t data[DSP_MDI_TRACE_DATA_MAX];
    char tag[DSP_MDI_TRACE_TAG_MAX];
    char origin[DSP_MDI_TRACE_ORIGIN_MAX];
} DspMdiTraceEvent;

/* Format one already-decoded event.  The producer calls this synchronously;
 * the formatter retains no event pointer or machine state. */
void dsp_mdi_trace_emit(const DspMdiTraceEvent *event);
void dsp_mdi_trace_unmodeled(unsigned rom, uint64_t rtc, unsigned opcode,
                             unsigned length, unsigned head, unsigned tail);
void dsp_mdi_trace_unmodeled_short(unsigned rom, uint64_t rtc, unsigned word,
                                  unsigned head, unsigned tail);

typedef struct DspMdiTraceSchCapture {
    uint64_t rtc;
    unsigned frame;
    unsigned arfcn;
    unsigned words;
    unsigned timing;
    unsigned alignment;
    unsigned measured;
    unsigned incomplete;
    int correction;
} DspMdiTraceSchCapture;

void dsp_mdi_trace_unmodeled_sch(const DspMdiTraceSchCapture *capture);

#endif /* DSP_HOST_MDI_TRACE_H */
