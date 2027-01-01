#ifndef DSP54_ACCIF_H
#define DSP54_ACCIF_H

#include <stdbool.h>
#include <stdint.h>
#include "dsp/host/dsp_mu4_fbus.h"
#include "dsp/host/dsp_mu4_jacks.h"

enum {
    DSP54_ACCIF_P1_TX = 0x0100u,
    DSP54_ACCIF_P1_RX = 0x0200u,
    DSP54_ACCIF_P1_SERIAL = DSP54_ACCIF_P1_TX | DSP54_ACCIF_P1_RX,
    DSP54_ACCIF_TX_PORT = 0x34u,
    DSP54_ACCIF_RX_PORT = 0x35u,
    DSP54_ACCIF_GENOUT = 0x0cu,
    DSP54_ACCIF_IRON = 0x0008u,
    DSP54_ACCIF_PINS = 0x1cu,
    DSP54_ACCIF_IRONX = 0x0200u,
    DSP54_ACCIF_CONTROL = 0x36u,
    DSP54_ACCIF_RATE_MASK = 0x001cu,
    DSP54_ACCIF_RATE_19200 = 0x000cu,
    DSP54_ACCIF_SIR = 0x0020u,
    DSP54_ACCIF_TX_OCTET = 0x0100u,
    DSP54_ACCIF_TX_IDLE = 0x1000u,
    DSP54_ACCIF_MODE_MASK = 0x01ffu,
};

static inline bool dsp54_accif_x80_mode(uint16_t control)
{
    return (control & (DSP54_ACCIF_SIR | DSP54_ACCIF_RATE_MASK)) == DSP54_ACCIF_RATE_19200;
}

/* The observed FBUS mode transfers two characters per DSP data access.
 * The clock period is provided by the machine, in its monotonic RTC domain.
 * A zero deadline means the corresponding shifter is idle. */
typedef struct Dsp54Accif {
    uint64_t tx_due;
    uint64_t rx_due;
    uint16_t tx_shift;
    uint16_t rx_shift;
    uint16_t rx_data;
    bool rx_full;
    bool rx_started; /* first RX enable since power-on, in v76 tail padding */
} Dsp54Accif;

typedef struct Dsp54AccifEvents {
    uint16_t requests;
    uint16_t transmitted;
} Dsp54AccifEvents;

typedef struct Dsp54Mu4Link {
    uint16_t frame_xor;
    uint16_t frame_words;
    uint16_t wire_words;
    uint8_t frame[MU4_FBUS_REQUEST_SIZE];
    uint16_t reply[(MU4_FBUS_ACK_SIZE / 2u) + 1u];
    uint8_t reply_next;
    uint8_t reply_end;
    uint64_t powerup_due;
    uint8_t powerup_next;
    uint8_t startup_phase;
    bool finish_registration;
    Mu4FbusKeys keys;
} Dsp54Mu4Link;

struct Mu4Board;
typedef struct Dsp54Mu4Controller {
    struct Mu4Board *board;
    uint64_t reply_due;
    uint16_t reply[46];
    uint8_t count, next, sequence;
    /* Keep the key and transaction bits at their D54SNAP v76 positions.
     * Plug sensing is state of the external MU4 board. */
    bool ready : 1;
    bool : 1;
    uint8_t key_sequence : 3;
    bool : 1;
    bool processing : 1;
    uint8_t frame[MU4_FBUS_APP_FRAME_MAX];
    uint8_t last_request_seq, last_request_transaction;
    bool last_request_valid;
    uint8_t last_request_command;
} Dsp54Mu4Controller;

bool dsp54_mu4_link_queue_key(Dsp54Mu4Link *link, uint64_t now, uint8_t raw, bool down);
void dsp54_mu4_link_transmitted(Dsp54Mu4Link *link, uint64_t now, uint16_t word);
void dsp54_mu4_controller_transmitted(Dsp54Mu4Link *link, Dsp54Mu4Controller *controller,
                                      uint64_t now, uint16_t word);
void dsp54_mu4_controller_bind(Dsp54Mu4Controller *controller, struct Mu4Board *board);
bool dsp54_mu4_controller_set_jack(Dsp54Mu4Controller *controller, Mu4Jack jack, bool inserted);
bool dsp54_mu4_controller_set_stereo(Dsp54Mu4Controller *controller, bool inserted);
void dsp54_mu4_controller_set_mono(Dsp54Mu4Controller *controller, bool inserted);
void dsp54_mu4_controller_service(Dsp54Mu4Controller *controller, uint64_t now);
void dsp54_mu4_controller_tick(Dsp54Mu4Controller *controller, uint64_t now,
                               bool wire_busy, uint64_t startup_due);
void dsp54_mu4_controller_sync(Dsp54Mu4Controller *controller);
void dsp54_mu4_link_receive_next(Dsp54Mu4Link *link, Dsp54Accif *serial,
                                uint64_t now, uint32_t word_clocks);
void dsp54_mu4_controller_receive_next(Dsp54Mu4Link *link, Dsp54Mu4Controller *controller,
                                      Dsp54Accif *serial, uint64_t now, uint32_t word_clocks);
bool dsp54_mu4_controller_jack_pending(const Dsp54Mu4Controller *controller);
void dsp54_mu4_controller_queue_jacks(Dsp54Mu4Controller *controller, uint64_t now);
/* Only a still-processing application reply leaves the serial port free.
 * Registration, jack reports and frames in flight retain priority. */
static inline bool dsp54_mu4_key_turn(const Dsp54Mu4Controller *c, uint64_t now)
{
    return !c || !c->count || (c->ready && c->processing && !c->next && now < c->reply_due);
}
uint8_t dsp54_mu4_key_sequence(const Dsp54Mu4Controller *controller, const Mu4FbusKeys *keys);
void dsp54_mu4_key_started(Dsp54Mu4Controller *controller, uint8_t sequence);
bool dsp54_mu4_controller_request(Dsp54Mu4Controller *controller, uint64_t now,
                                  const uint8_t *frame, size_t length, uint8_t *ack);

/* Preserve the serial, link and controller order of the native snapshot. */
typedef struct Dsp54AccessoryPort {
    Dsp54Accif serial;
    Dsp54Mu4Link link;
    Dsp54Mu4Controller controller;
    struct DspFbus *external;
    uint16_t control;
    bool ir_fitted, ir_shutdown;
    struct DspIrda *infrared;
    uint64_t tx_low_due;
    uint8_t tx_low;
    bool rs232_fitted; /* in tail padding on both ILP32 and LP64 */
} Dsp54AccessoryPort;

uint64_t dsp54_mu4_rejoin_deadline(const struct DspFbus *bus);
void dsp54_mu4_rejoin(Dsp54Mu4Controller *controller, struct DspFbus *bus,
                      uint64_t now, bool busy, uint32_t wire_delay);

uint64_t dsp54_accessory_active_deadline(const Dsp54AccessoryPort *port);
uint64_t dsp54_accessory_idle_peer_deadline(const Dsp54AccessoryPort *port);

/* A disconnected, idle interface has no clock edge to schedule. Inspect
 * the shifters before the peer so detaching a cable cannot drop a byte
 * already in flight. */
static inline uint64_t dsp54_accessory_deadline(const Dsp54AccessoryPort *port)
{
    /* Keep the live IR receiver in the transfer path even when both
     * shifters are idle. A peer can supply the next octet at any grant. */
    if (port->serial.tx_due | port->serial.rx_due | port->tx_low_due | port->link.powerup_due |
        port->link.keys.count | port->controller.count | (port->control & DSP54_ACCIF_SIR))
        return dsp54_accessory_active_deadline(port);
    if (port->external || port->controller.board || port->controller.ready)
        return dsp54_accessory_idle_peer_deadline(port);
    return UINT64_MAX;
}

struct Dsp54BridgeCtx;
void dsp54_bridge_accif_start(struct Dsp54BridgeCtx *bridge);
uint16_t dsp54_accessory_control_read(const Dsp54AccessoryPort *port);
void dsp54_accessory_ir_shutdown(Dsp54AccessoryPort *port, bool shutdown);
void dsp54_accessory_control_write(Dsp54AccessoryPort *port, uint16_t value);
bool dsp54_accessory_read(Dsp54AccessoryPort *port, uint32_t baud, uint16_t *value);
bool dsp54_accessory_write(Dsp54AccessoryPort *port, uint32_t baud, uint16_t value, uint64_t rtc);
void dsp54_accessory_set_mask(Dsp54AccessoryPort *port, uint16_t mask);
void dsp54_accessory_ack_rx(Dsp54AccessoryPort *port, uint32_t baud, uint64_t rtc);
void dsp54_accessory_power_on(Dsp54AccessoryPort *port, uint32_t baud);
uint16_t dsp54_accessory_service(Dsp54AccessoryPort *port, uint32_t baud,
                                 uint64_t rtc, uint16_t pending);

uint64_t dsp54_accif_deadline(const Dsp54Accif *serial);
uint64_t dsp54_mu4_link_deadline(const Dsp54Mu4Link *link, const Dsp54Accif *serial);
bool dsp54_accif_transmit(Dsp54Accif *serial, uint64_t now,
                         uint32_t word_clocks, uint16_t word);
bool dsp54_accif_receive(Dsp54Accif *serial, uint64_t now,
                        uint32_t word_clocks, uint16_t word);
bool dsp54_accif_read(Dsp54Accif *serial, uint16_t *word);
Dsp54AccifEvents dsp54_accif_service(Dsp54Accif *serial, uint64_t now);

#endif
