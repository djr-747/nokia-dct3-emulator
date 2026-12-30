/* DSP receiver control and sample readout. The bridge remains opaque. */
#ifndef DSP54_BRIDGE_RX_H
#define DSP54_BRIDGE_RX_H

#include "dsp54_machine_stamp.h"
#include "dsp54_rx_sequence.h"
#include "dsp/host/dsp54_p27_trace.h"
#include "dsp/host/dsp54_port_trace.h"
#include "hw/cobba/cobba.h"

struct Dsp54BridgeCtx;
struct Dsp54;
struct Dsp54DiagRxConjugationState;

/* One P04/P29 operation. The image is latched before the later
 * transfer can arm it. P27 consumes it only on the first read. */
typedef struct {
    struct Dsp54BridgeCtx *bridge;
    struct Dsp54 *core;
    CobbaRfOwner *owner;
    Dsp54RxSequence *sequence;
    int *readout_armed;
    Dsp54MachineStamp now;
    uint64_t host_cycle;
    uint16_t gate, profile;
} Dsp54RxCapture;

void dsp54_rx_latch(const Dsp54RxCapture *port, GsmRadioCaptureGeometry geometry,
                    CobbaRfSampleObserverContext *monitor);
void dsp54_rx_advance(const Dsp54RxCapture *port, uint16_t value);
void dsp54_rx_trace_latch(const Dsp54RxCapture *port, const CobbaRfCaptureSetupState *before,
                          CobbaRfLatchResult result);
void dsp54_rx_trace_arm(const Dsp54RxCapture *port, uint16_t previous);

typedef struct {
    struct Dsp54BridgeCtx *bridge;
    struct Dsp54 *core;
    CobbaRfOwner *owner;
    Dsp54MachineStamp now;
    uint64_t host_cycle;
    int *readout_armed;
    bool streaming, setup_image, setup32;

    /* Optional diagnostic experiment and read-only observations. */
    struct Dsp54DiagRxConjugationState *conjugation;
    const Dsp54PortLog *log;
    Dsp54P27History *history;
    bool source_trace;
    uint64_t compare_generation, compare_deadline;
} Dsp54RxPort;

uint16_t dsp54_rx_port_read(const Dsp54RxPort *port,
                            CobbaRfSampleObserverContext *monitor);
void dsp54_rx_trace_capture(const Dsp54RxPort *port);
void dsp54_rx_trace_discard(const Dsp54RxPort *port);
void dsp54_rx_trace_word(const Dsp54RxPort *port, uint16_t word);

#endif
