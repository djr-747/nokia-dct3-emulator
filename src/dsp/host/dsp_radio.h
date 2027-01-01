/* Radio binding, commands and observations shared by the DSP backends. */
#ifndef DSP_HOST_RADIO_H
#define DSP_HOST_RADIO_H

#include <stdbool.h>
#include <stdint.h>

// Radio binding and immutable board facts for the selected handset.
// Only the radio owner interprets the borrowed endpoint. A null binding
// represents a disconnected device, even if the board facts are present.
struct DspRadioEndpoint;
typedef struct DspRadioPort {
    struct DspRadioEndpoint *rf_endpoint;
    uint8_t rf_synth_model;
    /* Value-only image/profile facts projected by the machine composition
     * edge.  Their numeric domains are Dsp54ImageId,
     * Dsp54ImageResolveError, Dsp54RfProtocol and Dsp54RfTopology from the
     * model contract; keeping this backend-neutral avoids a dsp-contract ->
     * model dependency and duplicates no enum definitions. */
    uint8_t dsp_image_id;
    uint8_t dsp_image_error;
    uint8_t dsp_image_protocol;
    uint8_t rf_topology;
    uint8_t rf_timed_divider;
    /* Name the tail padding so a native snapshot can clear it without
     * discarding any board facts or changing the v79 layout. */
    uint8_t reserved[2];
} DspRadioPort;

static inline bool dsp_radio_bound(const DspRadioPort *port)
{
    return port && port->rf_endpoint;
}

/* Compare hardware identity only. Board facts can change on a reset. */
static inline bool dsp_radio_same_binding(const DspRadioPort *a, const DspRadioPort *b)
{
    return dsp_radio_bound(a) && b && a->rf_endpoint == b->rf_endpoint;
}

typedef enum DspRadioRxEffectKind {
    DSP_RADIO_RX_NONE = 0,
    DSP_RADIO_RX_GAIN,
    DSP_RADIO_RX_TUNE,
    DSP_RADIO_RX_NO_CARRIER,
    DSP_RADIO_RX_UNTUNE,
    /* A packed PLL strobe completes a dwell even on the same carrier.
     * Replaying a timed configuration has no such side effect. */
    DSP_RADIO_RX_TUNE_STROBE,
    DSP_RADIO_RX_MEASURE, /* Intra-frame receiver excursion. */
    DSP_RADIO_RX_RETURN,
} DspRadioRxEffectKind;

typedef struct DspRadioRxEffect {
    DspRadioRxEffectKind kind;
    uint16_t channel;
    uint32_t gain_q15;
} DspRadioRxEffect;

/* A passive read never starts the RF front end or advances its clock. */
typedef struct DspRadioReceiver {
    uint16_t channel;
    bool on;
    bool gain_valid;
    bool legacy_rf_rx_window;
    uint32_t gain_q15;
} DspRadioReceiver;
bool dsp_radio_read_receiver(const DspRadioPort *port, DspRadioReceiver *out);

/* A zero margin means the tuned channel is missing or at/below the
 * receiver floor. An unbound radio returns false and leaves out alone. */
typedef struct DspRadioCarrier {
    uint16_t arfcn;
    uint32_t margin_db;
} DspRadioCarrier;
bool dsp_radio_read_carrier(const DspRadioPort *radio, DspRadioCarrier *out);

/* Read the installed cell's 23-byte BCCH block for a TC slot (0..7).
 * An unbound port or unconfigured cell leaves the destination unchanged. */
bool dsp_radio_read_bcch(const DspRadioPort *radio, unsigned tc, uint8_t out[23]);

#endif
