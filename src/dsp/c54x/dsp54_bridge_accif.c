/* Bind the MAD accessory serial ports to the bridge clock and the MU4 peer. */
#include "dsp54_bridge_ports_internal.h"
#include "dsp/host/dsp_fbus.h"
#include "gsm/radio/clocks.h"
#include "mu4/board.h"

static uint64_t __attribute__((noinline))
active_deadline(const Dsp54AccessoryPort *port)
{
    const Dsp54Mu4Controller *controller = &port->controller;
    const Dsp54Mu4Link *link = &port->link;
    uint64_t serial = dsp54_accif_deadline(&port->serial);
    uint64_t powerup = dsp54_mu4_link_deadline(link, &port->serial);
    if (port->external && !port->serial.rx_due && !port->serial.rx_full) {
        const FbusInput *frame = dsp_fbus_input(port->external);
        if (frame && frame->start < serial && !port->external->rx_due)
            serial = frame->start;
        const uint64_t rejoin = dsp54_mu4_rejoin_deadline(port->external);
        if (rejoin < serial && !mu4_board_has_u301(controller->board))
            serial = rejoin;
    }
    if (controller->board) {
        const uint64_t music = mu4_board_next_service(controller->board);
        if (music < serial)
            serial = music;
    }
    if ((controller->count || controller->ready) &&
        !port->serial.rx_due && !port->serial.rx_full &&
        !link->powerup_next && (!link->keys.next_word || link->keys.next_word == MU4_FBUS_KEY_WORDS) &&
        (controller->next || link->reply_next == link->reply_end)) {
        if (controller->count && (controller->reply_due < powerup ||
            (!link->powerup_due && !dsp54_mu4_key_turn(controller, powerup))))
            powerup = controller->reply_due;
        else if (!controller->count && dsp54_mu4_controller_jack_pending(controller)) {
            const uint64_t scan = mu4_board_pins(controller->board)->jack_due;
            if (scan < powerup)
                powerup = scan;
        }
    }
    return serial < powerup ? serial : powerup;
}

uint64_t dsp54_accessory_deadline(const Dsp54AccessoryPort *port)
{
    /* Between transfers the only possible wakeups are a jack change and
     * the board clock. Read the live pins on every grant, including when
     * the music worker owns a later, as yet unjoined clock boundary. */
    const DspFbus *bus = port->external;
    if ((bus && (bus->cable_activity || dsp_fbus_input(bus))) ||
        (port->serial.tx_due | port->serial.rx_due | port->link.powerup_due |
         port->link.keys.count | port->controller.count))
        return active_deadline(port);
    if (port->controller.ready && (!port->controller.board ||
        dsp54_mu4_controller_jack_pending(&port->controller)))
        return active_deadline(port);
    return mu4_board_next_service(port->controller.board);
}

bool dsp54_accessory_read(Dsp54AccessoryPort *port, uint32_t baud, uint16_t *value)
{
    if (!baud && !port->external)
        return false;
    dsp54_accif_read(&port->serial, value);
    return true;
}

bool dsp54_accessory_write(Dsp54AccessoryPort *port, uint32_t baud, uint16_t value, uint64_t rtc)
{
    if (!baud && !port->external)
        return false;
    /* The verified word mode shifts two 8N1 characters per access. */
    dsp54_accif_transmit(&port->serial, rtc, mu4_fbus_word_clocks(baud ? baud : FBUS_BAUD,
                                                                GSM_MCU_HZ), value);
    return true;
}

static void receive_next(Dsp54AccessoryPort *port, uint32_t baud, uint64_t rtc)
{
    DspFbus *bus = port->external;
    Dsp54Mu4Controller *controller = &port->controller;
    /* U301 runs from power-on and may finish a frame while AccIF is
     * still off. The wire has no flow control. Lose the whole frame
     * here and let the controller's UART send its ordinary retry. */
    if (controller->count && mu4_board_has_u301(controller->board) &&
        !port->serial.rx_started) {
        controller->count = controller->next = 0;
        controller->reply_due = 0;
    }
    /* A second transmitter may start only between frames. Finish a pending
     * U301 reply or key before handing the wire to the service cable. */
    if (baud && (!bus || !bus->rx_offset)) {
        if (bus)
            dsp54_mu4_rejoin(&port->controller, bus, rtc,
                             port->link.keys.count || port->link.powerup_due ||
                             port->link.reply_next != port->link.reply_end, 0);
        dsp54_mu4_controller_receive_next(&port->link, &port->controller,
            &port->serial, rtc, mu4_fbus_word_clocks(baud, GSM_MCU_HZ));
    }
    if (!bus || port->serial.rx_due || port->serial.rx_full)
        return;
    const FbusInput *frame = dsp_fbus_input(bus);
    if (!frame || frame->start > rtc)
        return;
    /* Pass the wire checksum through unchanged. The stock DSP validates it. */
    if (dsp54_accif_receive(&port->serial, rtc, mu4_fbus_word_clocks(FBUS_BAUD, GSM_MCU_HZ),
                            fbus_word(frame->bytes + bus->rx_offset))) {
        bus->rx_offset += 2u;
        if (bus->rx_offset == frame->size) {
            const bool shared = baud && port->controller.ready && !fbus_input_checksum(frame);
            dsp_fbus_consume(bus, shared ? port->serial.rx_due : 0);
        }
    }
}

/* ROM6 clears pending events before it first unmasks AccIF RX. Until
 * then the serial block is idle. Subsequent interrupt masks must not
 * drop words already being shifted or queued. */
void dsp54_accessory_set_mask(Dsp54AccessoryPort *port, uint16_t mask)
{
    if (mask & DSP54_ACCIF_P1_RX)
        return;
    port->serial.rx_started = true;
    if (port->external)
        atomic_store(&port->external->rx_enabled, true);
}

void dsp54_accessory_ack_rx(Dsp54AccessoryPort *port, uint32_t baud, uint64_t rtc)
{
    if (port->external)
        port->external->rx_due = 0;
    if (baud)
        dsp54_mu4_controller_sync(&port->controller);
    receive_next(port, baud, rtc);
}

void dsp54_accessory_power_on(Dsp54AccessoryPort *port, uint32_t baud)
{
    port->serial.rx_started = false;
    dsp_fbus_reset_rx(port->external);
    if (baud && !mu4_board_has_u301(port->controller.board)) {
        port->link.startup_phase = MU4_STARTUP_REGISTRATION;
        port->link.powerup_due = MU4_REGISTRATION_RTC;
    }
}

uint16_t dsp54_accessory_service(Dsp54AccessoryPort *port, uint32_t baud,
                                 uint64_t rtc, uint16_t pending)
{
    Dsp54AccifEvents events = dsp54_accif_service(&port->serial, rtc);
    if (port->external) {
        if (events.requests & DSP54_ACCIF_P1_TX)
            dsp_fbus_output(port->external, rtc, events.transmitted);
        if (events.requests & DSP54_ACCIF_P1_RX)
            port->external->rx_due = UINT64_MAX; /* wait for the PA1 acknowledgement */
    }
    dsp54_mu4_controller_tick(&port->controller, rtc,
        events.requests || port->link.keys.count || port->serial.tx_due ||
        port->serial.rx_due || port->serial.rx_full, port->link.powerup_due);
    if ((events.requests & DSP54_ACCIF_P1_TX) ||
        dsp54_accessory_deadline(port) <= rtc) {
        if (baud && (events.requests & DSP54_ACCIF_P1_TX))
            dsp54_mu4_controller_transmitted(&port->link, &port->controller,
                rtc, events.transmitted);
        if (!(pending & DSP54_ACCIF_P1_RX))
            receive_next(port, baud, rtc);
    }
    return events.requests;
}
