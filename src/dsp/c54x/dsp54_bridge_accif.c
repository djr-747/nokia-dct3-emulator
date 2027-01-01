/* Bind the MAD accessory serial ports to the bridge clock and the MU4 peer. */
#include "dsp54_bridge_ports_internal.h"
#include "dsp54_bridge_cobba.h"
#include "dsp/host/dsp_fbus.h"
#include "dsp/host/dsp_irda.h"
#include "gsm/radio/clocks.h"
#include "mu4/board.h"

/* The NSM-3 stock discovery setting is 0332. The firmware selects
 * 9600 bit/s at the start of an IrLAP exchange. */
static unsigned optical_baud(const Dsp54AccessoryPort *port)
{
    return !port->ir_shutdown && (port->control & DSP54_ACCIF_SIR)
        ? irda_baud_from_control(port->control) : 0;
}

static uint32_t character_clocks(const Dsp54AccessoryPort *port)
{
    return irda_char_clocks(GSM_MCU_HZ, irda_baud_from_control(port->control));
}

/* ROM4 uses the same PA34/35 and PA36 baud selector in both modes.
 * The GM8B data connector can only receive at its specified line rate. */
static bool rs232_active(const Dsp54AccessoryPort *port)
{
    return port->rs232_fitted && dsp54_accif_x80_mode(port->control);
}

static void update_receiver(Dsp54AccessoryPort *port)
{
    DspFbus *bus = port->external;
    if (bus)
        atomic_store(&bus->rx_enabled, port->serial.rx_started &&
                     (bus->rs232 ? rs232_active(port) : !(port->control & DSP54_ACCIF_SIR)));
}

uint64_t dsp54_accessory_active_deadline(const Dsp54AccessoryPort *port)
{
    if (port->control & DSP54_ACCIF_SIR) {
        const Dsp54Accif *s = &port->serial;
        const uint64_t due = dsp54_accif_deadline(s);
        if (port->tx_low_due)
            return port->tx_low_due < due ? port->tx_low_due : due;
        if (!port->infrared || port->ir_shutdown || s->rx_due || s->rx_full || s->tx_due)
            return due;
        return irda_next(&port->infrared->rx);
    }

    const Dsp54Mu4Controller *controller = &port->controller;
    const Dsp54Mu4Link *link = &port->link;
    uint64_t serial = dsp54_accif_deadline(&port->serial);
    if (port->tx_low_due && port->tx_low_due < serial)
        serial = port->tx_low_due;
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

uint64_t dsp54_accessory_idle_peer_deadline(const Dsp54AccessoryPort *port)
{
    /* Check the cable queue and live pins on every grant. The board
     * clock can advance while the music worker still owns a grant. */
    const DspFbus *bus = port->external;
    if (bus && (bus->cable_activity || dsp_fbus_input(bus)))
        return dsp54_accessory_active_deadline(port);
    if (port->controller.ready && (!port->controller.board ||
        dsp54_mu4_controller_jack_pending(&port->controller)))
        return dsp54_accessory_active_deadline(port);
    return mu4_board_next_service(port->controller.board);
}

/* Bit 14 reports completion of the control transaction. Bit 12 is a
 * separate condition: ROM6 waits for the last data word to leave the
 * shifter before it can switch the shared pins to infrared. */
uint16_t dsp54_accessory_control_read(const Dsp54AccessoryPort *port)
{
    uint16_t value = cobba_parallel_control_read();
    if (port && (port->ir_fitted || port->rs232_fitted)) {
        value |= port->control;
        if (!port->serial.tx_due && !port->tx_low_due)
            value |= DSP54_ACCIF_TX_IDLE;
    }
    return value;
}

void dsp54_accessory_control_write(Dsp54AccessoryPort *port, uint16_t value)
{
    if (!port->ir_fitted && !port->rs232_fitted)
        return;
    const uint16_t changed = port->control ^ value;
    port->control = value & DSP54_ACCIF_MODE_MASK;
    const bool reroute = (changed & DSP54_ACCIF_SIR) ||
                         (port->rs232_fitted && (changed & DSP54_ACCIF_RATE_MASK));
    if (reroute || (value & DSP54_ACCIF_TX_OCTET))
        port->tx_low_due = 0;
    if (reroute) {
        port->serial.rx_due = 0;
        port->serial.rx_full = false;
        dsp_fbus_reset_rx(port->external);
        update_receiver(port);
    }
    if (changed & (DSP54_ACCIF_SIR | DSP54_ACCIF_RATE_MASK))
        irda_set_baud(port->infrared, optical_baud(port));
}

void dsp54_accessory_ir_shutdown(Dsp54AccessoryPort *port, bool shutdown)
{
    port->ir_shutdown = shutdown;
    if (shutdown && (port->control & DSP54_ACCIF_SIR)) {
        port->serial.rx_due = 0;
        port->serial.rx_full = false;
    }
    irda_set_baud(port->infrared, optical_baud(port));
}

bool dsp54_accessory_read(Dsp54AccessoryPort *port, uint32_t baud, uint16_t *value)
{
    if (!baud && !port->external && !port->ir_fitted && !port->rs232_fitted)
        return false;
    dsp54_accif_read(&port->serial, value);
    return true;
}

bool dsp54_accessory_write(Dsp54AccessoryPort *port, uint32_t baud, uint16_t value, uint64_t rtc)
{
    if (!baud && !port->external && !port->ir_fitted && !port->rs232_fitted)
        return false;
    if ((port->control & DSP54_ACCIF_SIR) || rs232_active(port)) {
        const uint32_t clocks = character_clocks(port);
        if (rtc < port->tx_low_due)
            rtc = port->tx_low_due;
        if (!clocks || rtc >= UINT64_MAX - 2u * clocks)
            return false;
        return dsp54_accif_transmit(&port->serial, rtc, clocks, value);
    }
    /* The verified word mode shifts two 8N1 characters per access. */
    dsp54_accif_transmit(&port->serial, rtc, mu4_fbus_word_clocks(baud ? baud : FBUS_BAUD,
                                                                GSM_MCU_HZ), value);
    return true;
}

static void receive_next(Dsp54AccessoryPort *port, uint32_t baud, uint64_t rtc)
{
    if (port->control & DSP54_ACCIF_SIR) {
        Dsp54Accif *s = &port->serial;
        if (!port->ir_shutdown && port->infrared && !s->tx_due && !port->tx_low_due &&
            !s->rx_full && !s->rx_due) {
            const int byte = irda_pop(&port->infrared->rx, rtc);
            if (byte >= 0)
                dsp54_accif_receive(s, rtc, character_clocks(port),
                                    (uint16_t)(byte << 8));
        }
        return;
    }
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
    if (bus->rs232) {
        /* Unlike SIR the wired UART can shift RX and TX simultaneously.
         * ROM4 reads one octet from the high byte of PA35. */
        if (!rs232_active(port)) {
            dsp_fbus_consume(bus, 0);
            return;
        }
        const uint16_t data = (uint16_t)frame->bytes[bus->rx_offset] << 8;
        if (dsp54_accif_receive(&port->serial, rtc, character_clocks(port), data) &&
            ++bus->rx_offset == frame->size)
            dsp_fbus_consume(bus, 0);
        return;
    }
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
    update_receiver(port);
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
    port->control = 0;
    port->tx_low_due = 0;
    dsp54_accessory_ir_shutdown(port, true);
    port->serial.rx_started = false;
    dsp_fbus_reset_rx(port->external);
    if (baud && !mu4_board_has_u301(port->controller.board)) {
        port->link.startup_phase = MU4_STARTUP_REGISTRATION;
        port->link.powerup_due = MU4_REGISTRATION_RTC;
    }
}

static void output_character(Dsp54AccessoryPort *port, uint64_t due, uint8_t byte)
{
    if (port->control & DSP54_ACCIF_SIR)
        irda_output(port->infrared, due, byte);
    else if (port->external && port->external->rs232)
        dsp_fbus_output(port->external, due, byte);
}

uint16_t dsp54_accessory_service(Dsp54AccessoryPort *port, uint32_t baud,
                                 uint64_t rtc, uint16_t pending)
{
    const uint64_t tx_due = port->serial.tx_due;
    Dsp54AccifEvents events = dsp54_accif_service(&port->serial, rtc);
    if ((port->control & DSP54_ACCIF_SIR) || rs232_active(port)) {
        /* The high byte leaving the shifter frees PA34. The DSP uses
         * this interrupt to select an odd last character in PA36
         * or to fill the holding register while the low byte shifts. */
        if (port->tx_low_due && rtc >= port->tx_low_due) {
            output_character(port, port->tx_low_due, port->tx_low);
            port->tx_low_due = 0;
        }
        if (events.requests & DSP54_ACCIF_P1_TX) {
            output_character(port, tx_due, (uint8_t)(events.transmitted >> 8));
            port->tx_low = (uint8_t)events.transmitted;
            port->tx_low_due = tx_due + character_clocks(port);
        }
        if (port->external && port->external->rs232 && (events.requests & DSP54_ACCIF_P1_RX))
            port->external->rx_due = UINT64_MAX; /* wait for the PA1 acknowledgement */
        if (!((events.requests | pending) & DSP54_ACCIF_P1_RX))
            receive_next(port, baud, rtc);
        return events.requests;
    }
    if (port->external) {
        if ((events.requests & DSP54_ACCIF_P1_TX) && !port->external->rs232)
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
