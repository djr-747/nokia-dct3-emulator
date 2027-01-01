#include "dsp54_bridge_test_common.h"
#include "dsp54_accif.h"
#include "dsp/c54x/mu4/board.h"
#include "dsp/c54x/mu4/nand.h"
#include "dsp/host/dsp_fbus.h"
#include "gsm/radio/clocks.h"

static int failures;

#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    failures++; } } while (0)

/* Each source can wake a previously idle serial port on its own. */
static void test_accessory_deadlines(void)
{
    Dsp54AccessoryPort port = {0};
    CHECK(dsp54_accessory_deadline(&port) == UINT64_MAX);
    port.serial.tx_due = 23;
    CHECK(dsp54_accessory_deadline(&port) == 23);
    port.serial.rx_due = 19;
    CHECK(dsp54_accessory_deadline(&port) == 19);
    port.serial.tx_due = 0;
    CHECK(dsp54_accessory_deadline(&port) == 19);
    port.serial.rx_due = 0;
    port.link.keys.count = 1;
    port.link.keys.due = 17;
    CHECK(dsp54_accessory_deadline(&port) == 17);
    port.link.keys.count = 0;
    port.link.powerup_due = 29;
    CHECK(dsp54_accessory_deadline(&port) == 29);
    port.link.powerup_due = 0;
    port.controller.count = 1;
    port.controller.reply_due = 31;
    CHECK(dsp54_accessory_deadline(&port) == 31);
    port.controller.count = 0;
    CHECK(dsp54_accessory_deadline(&port) == UINT64_MAX);
}

static void test_port_deadlines(void)
{
    Dsp54BridgeCtx c = {0};
    c.selected_image_protocol = DSP54_RF_PROTOCOL_ROM6;
    c.selected_image_protocol_valid = 1;
    CHECK(dsp54_bridge_port_deadline(&c, 0) == UINT64_MAX);
    c.rf_frame_counter.coarse_deadline = 44;
    c.timed_output.pending = c.timed_output.deadline_valid = 1;
    c.timed_output.deadline_rtc_mono = 32;
    c.pa09_compare.pending = 1;
    c.pa09_compare.deadline_rtc_mono = 20;
    CHECK(!dsp54_pa09_busy(&c.pa09_compare));
    CHECK(dsp54_bridge_port_deadline(&c, 0) == 20);
    CHECK(dsp54_bridge_port_deadline(&c, 20) == 20);
    CHECK(dsp54_bridge_port_deadline(&c, 21) == 32);
    CHECK(dsp54_bridge_port_deadline(&c, 33) == 44);
    CHECK(dsp54_bridge_port_deadline(&c, 45) == UINT64_MAX);
    c.accessory.serial.rx_due = 20;
    CHECK(dsp54_bridge_port_deadline(&c, 21) == 20);
    c.pa09_compare.phase_queued = 1;
    CHECK(dsp54_pa09_busy(&c.pa09_compare));
}

/* An equipped radio clocks the F-Bus even with no terminal connected.
 * Only the connector hardware changes. The ROM4 PA1/2 masks stay intact. */
static void test_accif_wired(void)
{
    ModelProfile radio = model_5110;
    Dct3Machine mach = {0};
    mach.mad2.model = &radio;
    Dsp54BridgeCtx c = {.owner = &mach.mad2, .selected_image_protocol_valid = 1,
                        .selected_image_protocol = DSP54_RF_PROTOCOL_ROM4};
    Dsp54AccessoryPort *port = &c.accessory;
    dsp54_bridge_accif_start(&c);
    CHECK(!port->rs232_fitted && !port->ir_fitted);
    CHECK(!dsp54_accessory_write(port, 0, 0x1eff, 100));

    radio.asic.has_rs232 = 1;
    dsp54_bridge_accif_start(&c);
    CHECK(port->rs232_fitted && !port->ir_fitted);
    dsp54_accessory_control_write(port, 0x0080);
    CHECK(dsp54_accessory_control_read(port) == 0x5080);
    CHECK(dsp54_accessory_write(port, 0, 0x1eff, 100));
    CHECK(dsp54_accessory_control_read(port) == 0x4080);
    const uint64_t due = dsp54_accessory_deadline(port);
    CHECK(due > 100 && due != UINT64_MAX);
    CHECK(!dsp54_accessory_service(port, 0, due - 1, 0));
    CHECK(dsp54_accessory_service(port, 0, due, 0) == DSP54_ACCIF_P1_TX);
    CHECK(dsp54_accessory_deadline(port) == UINT64_MAX);
    CHECK(dsp54_accessory_control_read(port) == 0x5080);
    DspFbus cable = {.rs232 = true};
    CHECK(mad2_dsp_c54x.fbus_attach(&c, &cable));
    dsp54_accessory_set_mask(port, 0);
    CHECK(!atomic_load(&cable.rx_enabled));
    dsp54_accessory_control_write(port, 0x518c);
    CHECK(dsp54_accessory_control_read(port) == 0x518c);
    CHECK(atomic_load(&cable.rx_enabled));
    /* Shift an incoming byte while sending a pair, then send one
     * character with an unused trailing byte. TX and RX both fire. */
    cable.rx[0] = (FbusInput){.start = due, .size = 1, .bytes = {0x41}};
    atomic_store(&cable.rx_in, 1);
    CHECK(dsp54_accessory_write(port, 0, 0x4f4b, due));
    CHECK(!dsp54_accessory_service(port, 0, due, 0));
    const uint64_t tick = (GSM_MCU_HZ * 10u + RS232_BAUD - 1u) / RS232_BAUD;
    CHECK(dsp54_accessory_deadline(port) == due + tick);
    CHECK(dsp54_accessory_service(port, 0, due + tick, 0) == DSP54_ACCIF_P1_SERIAL);
    uint16_t byte = 0;
    CHECK(dsp54_accessory_read(port, 0, &byte) && byte == 0x4100);
    dsp54_accessory_ack_rx(port, 0, due + tick);
    CHECK(atomic_load(&cable.tx_in) == 1 && cable.tx[0].word == 'O');
    dsp54_accessory_control_write(port, 0x508c);
    CHECK(dsp54_accessory_write(port, 0, 0x0dff, due + tick));
    CHECK(dsp54_accessory_deadline(port) == due + 2 * tick);
    CHECK(!dsp54_accessory_service(port, 0, due + 2 * tick, 0));
    CHECK(atomic_load(&cable.tx_in) == 2 && cable.tx[1].word == 'K');
    CHECK(dsp54_accessory_service(port, 0, due + 3 * tick, 0) == DSP54_ACCIF_P1_TX);
    dsp54_accessory_control_write(port, 0x518c);
    CHECK(dsp54_accessory_deadline(port) == UINT64_MAX);
    CHECK(atomic_load(&cable.tx_in) == 3 && cable.tx[2].word == '\r');
    dsp54_accessory_control_write(port, 0x5080);
    CHECK(!atomic_load(&cable.rx_enabled));
}

static void test_accif_full_duplex_word(void)
{
    Dsp54Accif serial = {0};
    Dsp54BridgeRequests request = {0};
    uint16_t word = 0;
    uint16_t previous = 0;

    CHECK(dsp54_accif_deadline(&serial) == UINT64_MAX);
    CHECK(!dsp54_accif_transmit(&serial, UINT64_MAX - 1u, 1u, 0u));
    CHECK(dsp54_accif_transmit(&serial, 100u, 30u, 0x1e28u));
    CHECK(dsp54_accif_receive(&serial, 101u, 29u, 0x1e00u));
    CHECK(!dsp54_accif_transmit(&serial, 102u, 30u, 0x1234u));
    CHECK(!dsp54_accif_receive(&serial, 102u, 30u, 0x5678u));
    CHECK(dsp54_accif_deadline(&serial) == 130u);
    CHECK(!dsp54_accif_read(&serial, &word));
    CHECK(dsp54_accif_service(&serial, 129u).requests == 0u);

    Dsp54AccifEvents events = dsp54_accif_service(&serial, 130u);
    CHECK(events.requests == DSP54_ACCIF_P1_SERIAL);
    CHECK(events.transmitted == 0x1e28u);
    CHECK(dsp54_accif_service(&serial, 130u).requests == 0u);
    CHECK(dsp54_accif_deadline(&serial) == UINT64_MAX);
    CHECK(!dsp54_accif_receive(&serial, 131u, 30u, 0x5678u));
    CHECK(dsp54_accif_read(&serial, &word));
    CHECK(word == 0x1e00u);
    CHECK(!dsp54_accif_read(&serial, &word));
    CHECK(dsp54_accif_receive(&serial, 131u, 30u, 0x5678u));

    dsp54_bridge_requests_state_write_pa2(&request, DSP54_ACCIF_P1_TX);
    CHECK(dsp54_bridge_requests_state_assert(&request, events.requests,
                                            &previous) == DSP54_BRIDGE_REQUESTS_OK);
    CHECK(previous == 0u);
    CHECK(dsp54_bridge_requests_state_ack(&request, DSP54_ACCIF_P1_RX) ==
          DSP54_ACCIF_P1_SERIAL);
    CHECK(dsp54_bridge_requests_state_read_pa1(&request) == DSP54_ACCIF_P1_TX);
}

#include "test_dsp54_bridge_irda.h"

static void test_fbus_cable_word_timing(void)
{
    DspFbus wire = {0};
    Dsp54AccessoryPort port = {.external = &wire};
    const uint32_t ticks = 2257u; /* ceil(2 * 10 * 13 MHz / 115200) */
    uint64_t now = 100;
    dsp54_accessory_set_mask(&port, 0xffff);
    CHECK(!atomic_load(&wire.rx_enabled));
    dsp54_accessory_set_mask(&port, 0xfdff);
    CHECK(atomic_load(&wire.rx_enabled));
    dsp54_accessory_set_mask(&port, 0xffff);
    CHECK(atomic_load(&wire.rx_enabled)); /* masking isn't a receiver reset */

    /* The external cable works without an on-board MU4. Start an RX
     * request and a TX word together and let PA1 arbitrate both. */
    wire.rx[0] = (FbusInput){.start = now, .size = 16, .bytes = {
        0x1e, 0, 0x0c, 0xd1, 0, 7, 0, 1, 0, 3, 0, 1, 0x60, 0, 0x72, 0xd5}};
    atomic_store(&wire.rx_in, 1);
    CHECK(dsp54_accessory_deadline(&port) == now);
    CHECK(dsp54_accessory_write(&port, 0, 0x1eff, now));
    CHECK(!dsp54_accessory_service(&port, 0, now, 0));
    for (unsigned i = 0; i < 16; i += 2) {
        CHECK(dsp54_accessory_deadline(&port) == now + ticks);
        CHECK(!dsp54_accessory_service(&port, 0, now + ticks - 1, 0));
        now += ticks;
        const uint16_t events = dsp54_accessory_service(&port, 0, now, 0);
        CHECK(events == (i ? DSP54_ACCIF_P1_RX : DSP54_ACCIF_P1_SERIAL));
        uint16_t value = 0;
        CHECK(dsp54_accessory_read(&port, 0, &value));
        CHECK(value == fbus_word(wire.rx[0].bytes + i));
        CHECK(dsp54_accessory_deadline(&port) == UINT64_MAX);
        now += 20;
        CHECK(!dsp54_accessory_service(&port, 0, now, DSP54_ACCIF_P1_RX));
        CHECK(!port.serial.rx_due);
        dsp54_accessory_ack_rx(&port, 0, now);
    }
    CHECK(!dsp_fbus_input(&wire));
    CHECK(atomic_load(&wire.tx_in) == 1 && wire.tx[0].word == 0x1eff);
    CHECK(wire.tx[0].due == 100u + ticks);
    CHECK(!atomic_load(&wire.overflow));
    dsp54_accessory_power_on(&port, 0);
    CHECK(!atomic_load(&wire.rx_enabled));
}

/* A PC ACK is enough to displace the music board on NPM-5. Exercise the
 * actual shifter, including the last word and the PA1 acknowledgement. */
static uint64_t shift_service_ack(Dsp54AccessoryPort *port, uint64_t now, bool corrupt)
{
    DspFbus *bus = port->external;
    unsigned in = atomic_load(&bus->rx_in);
    FbusInput *frame = &bus->rx[in % FBUS_RX_FRAMES];
    *frame = (FbusInput){.start = now, .size = 10, .bytes = {
        0x1e, 0, 0x0c, 0x7f, 0, 2, 0xd2, 4, 0xc0, 0x79}};
    if (corrupt)
        frame->bytes[9] ^= 1;
    atomic_store(&bus->rx_in, in + 1);
    CHECK(!dsp54_accessory_service(port, FBUS_BAUD, now, 0));
    for (unsigned i = 0; i < frame->size; i += 2) {
        uint16_t word = 0;
        now += 2257u;
        CHECK(dsp54_accessory_service(port, FBUS_BAUD, now, 0) == DSP54_ACCIF_P1_RX);
        CHECK(dsp54_accessory_read(port, FBUS_BAUD, &word));
        CHECK(word == fbus_word(frame->bytes + i));
        dsp54_accessory_ack_rx(port, FBUS_BAUD, now);
    }
    return now;
}

static void test_mu4_idle_deadline(Mu4Board *board)
{
    Dsp54AccessoryPort port = {0};
    dsp54_mu4_controller_bind(&port.controller, board);
    const uint64_t tick = mu4_board_next_service(board);
    CHECK(tick == 13000u);
    CHECK(dsp54_accessory_deadline(&port) == tick);
    CHECK(dsp54_mu4_controller_set_stereo(&port.controller, true));
    CHECK(dsp54_accessory_deadline(&port) == tick);
    port.controller.ready = true;
    CHECK(dsp54_accessory_deadline(&port) == 0u);
    port.serial.rx_full = true;
    CHECK(dsp54_accessory_deadline(&port) == tick);
    port.serial.rx_full = false;
    port.link.reply_end = 1;
    CHECK(dsp54_accessory_deadline(&port) == tick);
    port.link.reply_end = 0;
    CHECK(dsp54_accessory_deadline(&port) == 0u);
    CHECK(dsp54_mu4_controller_set_stereo(&port.controller, false));
    CHECK(dsp54_accessory_deadline(&port) == tick);
    dsp54_mu4_controller_set_mono(&port.controller, true);
    CHECK(dsp54_accessory_deadline(&port) == 0u);
    dsp54_mu4_controller_set_mono(&port.controller, false);
    port.serial.tx_due = tick + 2;
    CHECK(dsp54_accessory_deadline(&port) == tick);
    port.serial.rx_due = tick - 1;
    CHECK(dsp54_accessory_deadline(&port) == tick - 1);
    port.serial = (Dsp54Accif){0};
    port.controller.count = 1;
    port.controller.reply_due = tick - 3;
    CHECK(dsp54_accessory_deadline(&port) == tick - 3);
    port.controller.count = 0;
    CHECK(dsp54_accessory_deadline(&port) == tick);
}

static void test_mu4_key_during_processing(Mu4Board *board)
{
    /* A pending application response has reserved sequence 7. Exercise
     * both positions of the final byte and wraparound to sequence 0. */
    for (unsigned odd = 0; odd < 2; ++odd) {
        Dsp54AccessoryPort port = {0};
        Dsp54Mu4Controller *c = &port.controller;
        dsp54_mu4_controller_bind(c, board);
        c->ready = c->processing = true;
        c->sequence = 7;
        c->reply_due = 1300000u;
        c->count = 8;
        const uint16_t body[] = { 0x1e00, 0x2800, 8 - odd, 0xd242, 0x0054,
                                  odd ? 0x0101 : 0x0106, odd ? 0x4700 : 0x0147 };
        for (unsigned i = 0; i < 7; ++i) {
            c->reply[i] = body[i];
            c->reply[7] ^= body[i];
        }
        CHECK(dsp54_mu4_link_queue_key(&port.link, 1, 51, false));
        CHECK(dsp54_accessory_deadline(&port) == 1);
        uint8_t key[MU4_FBUS_KEY_SIZE + 1] = {0};
        mu4_fbus_key(key, 51, false, 7);
        uint64_t now = 1;
        for (unsigned frame = 0; frame < 2; ++frame) {
            uint16_t sum = 0;
            unsigned count = frame ? 8 : MU4_FBUS_KEY_WORDS;
            for (unsigned i = 0; i < count; ++i) {
                dsp54_mu4_controller_receive_next(&port.link, c, &port.serial, now, 2257u);
                if (!port.serial.rx_due) {
                    CHECK(port.serial.rx_due);
                    return;
                }
                now += 2257u;
                CHECK(dsp54_accif_service(&port.serial, now).requests == DSP54_ACCIF_P1_RX);
                uint16_t word = 0;
                CHECK(dsp54_accif_read(&port.serial, &word));
                if (i + 1 < count) {
                    uint16_t expected = !frame ? fbus_word(key + 2 * i) : i != 6 ? body[i]
                                                 : odd ? 0x4000 : 0x0140;
                    CHECK(word == expected);
                }
                sum ^= word;
            }
            CHECK(!sum);
            if (!frame) {
                CHECK(c->key_sequence == 7 && !c->sequence && !c->next);
                CHECK(c->reply_due == 1300000u);
                now = c->reply_due;
            }
        }
        CHECK(!c->count);
    }
}

static void test_mu4_after_service_cable(void)
{
    DspFbus wire = {0};
    Dsp54AccessoryPort port = {.external = &wire};
    uint64_t now = shift_service_ack(&port, 100, false);
    CHECK(dsp54_accessory_deadline(&port) == UINT64_MAX); /* startup unfinished */
    /* Standalone TI boot table with IDLE 1, so the board supplies real
     * jack pins but no application traffic during these serial checks. */
    const uint8_t idle[] = {
        8, 0xaa, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x10, 0,
        0, 1, 0, 0, 0x10, 0, 0xf4, 0xe1, 0, 0,
    };
    const uint8_t nand[MU4_NAND_RECORD_SIZE] = {0};
    Mu4Board *board = mu4_board_create(idle, sizeof idle, nand, sizeof nand, 13000000);
    CHECK(board);
    if (!board)
        return;
    test_mu4_idle_deadline(board);
    test_mu4_key_during_processing(board);
    dsp54_mu4_controller_bind(&port.controller, board);
    port.controller.ready = true;
    /* The music clock still runs between transfers. An asynchronous jack
     * edge must wake the controller before the next oscillator grant. */
    CHECK(dsp54_accessory_deadline(&port) == mu4_board_next_service(board));
    CHECK(dsp54_mu4_controller_set_stereo(&port.controller, true));
    CHECK(dsp54_accessory_deadline(&port) == 0);
    CHECK(dsp54_mu4_controller_set_stereo(&port.controller, false));
    CHECK(dsp54_accessory_deadline(&port) == mu4_board_next_service(board));
    now = shift_service_ack(&port, now + 10, true);
    now += MU4_REGISTRATION_RETRY_RTC;
    CHECK(!dsp54_accessory_service(&port, FBUS_BAUD, now, 0));
    CHECK(!port.serial.rx_due);
    now = shift_service_ack(&port, now + 10, false);
    now = shift_service_ack(&port, now + 1000000, false);
    /* The end of a phone transmission extends the idle interval too. */
    CHECK(dsp54_accessory_write(&port, FBUS_BAUD, 0x5555, now));
    now += 2257u;
    CHECK(dsp54_accessory_service(&port, FBUS_BAUD, now, 0) == DSP54_ACCIF_P1_TX);
    now += MU4_REGISTRATION_RETRY_RTC;
    CHECK(!dsp54_accessory_service(&port, FBUS_BAUD, now - 1u, 0));
    CHECK(!port.serial.rx_due);
    CHECK(!dsp54_accessory_service(&port, FBUS_BAUD, now, 0));
    CHECK(port.serial.rx_due == now + 2257u);
    if (!port.serial.rx_due) {
        mu4_board_destroy(board);
        return;
    }
    for (unsigned i = 0; i < MU4_FBUS_REGISTRATION_WORDS; ++i) {
        uint16_t word = 0;
        now += 2257u;
        CHECK(dsp54_accessory_service(&port, FBUS_BAUD, now, 0) == DSP54_ACCIF_P1_RX);
        CHECK(dsp54_accessory_read(&port, FBUS_BAUD, &word));
        CHECK(word == mu4_fbus_registration_word(i));
        dsp54_accessory_ack_rx(&port, FBUS_BAUD, now);
    }
    CHECK(port.controller.ready && !port.link.powerup_due);
    CHECK(!dsp54_accessory_service(&port, FBUS_BAUD, now + MU4_REGISTRATION_RETRY_RTC, 0));
    CHECK(!port.serial.rx_due);
    /* An ordinary key event can take the link back immediately. */
    now = shift_service_ack(&port, now + MU4_REGISTRATION_RETRY_RTC + 1u, false);
    now += 25;
    CHECK(dsp54_mu4_link_queue_key(&port.link, now, 44, true));
    CHECK(!dsp54_accessory_service(&port, FBUS_BAUD, now, 0));
    CHECK(port.serial.rx_due == now + 2257u);
    uint8_t key[MU4_FBUS_KEY_SIZE + 1] = {0};
    mu4_fbus_key(key, 44, true, 1);
    uint16_t sum = 0;
    for (unsigned i = 0; i < MU4_FBUS_KEY_WORDS; ++i) {
        uint16_t word = 0;
        now += 2257u;
        CHECK(dsp54_accessory_service(&port, FBUS_BAUD, now, 0) == DSP54_ACCIF_P1_RX);
        CHECK(dsp54_accessory_read(&port, FBUS_BAUD, &word));
        CHECK(word == (i + 1 == MU4_FBUS_KEY_WORDS ? sum : fbus_word(key + 2 * i)));
        sum ^= word;
        dsp54_accessory_ack_rx(&port, FBUS_BAUD, now);
    }
    CHECK(!sum && !port.controller.count && !wire.cable_activity);
    /* Once a controller report is queued it owns the link ahead of a
     * waiting key, even when the key's deadline is earlier. */
    Dsp54AccessoryPort pending = {.controller = port.controller};
    CHECK(dsp54_mu4_link_queue_key(&pending.link, now + 1, 44, false));
    CHECK(dsp54_accessory_deadline(&pending) == now + 1);
    dsp54_mu4_controller_set_mono(&pending.controller, true);
    CHECK(dsp54_accessory_deadline(&pending) == 0);
    dsp54_mu4_controller_queue_jacks(&pending.controller, now + 2);
    /* Scanning the contact leaves the key free to go first. Once the
     * status is queued it owns the next transfer. */
    CHECK(!pending.controller.count);
    CHECK(dsp54_accessory_deadline(&pending) == now + 1);
    now += 2 + 30u * 13000u; /* 30 ms */
    CHECK(mu4_board_advance(board, now));
    dsp54_mu4_controller_queue_jacks(&pending.controller, now);
    CHECK(pending.controller.count == 11);
    CHECK(dsp54_accessory_deadline(&pending) == now);
    mu4_board_destroy(board);
}

static void test_mu4_fbus_serial_ack(void)
{
    static const uint16_t request[] = {
        0x1e28u, 0x0000u, 0x0007u, 0x42d2u, 0x0347u, 0x0201u, 0x4100u,
    };
    static const uint16_t reply[] = {0x1e00u, 0x287fu, 0x0002u, 0x0001u, 0x367cu};
    Dsp54Mu4Link link = {0};
    Dsp54Accif serial = {0};

    for (unsigned i = 0; i < sizeof request / sizeof request[0]; ++i)
        dsp54_mu4_link_transmitted(&link, 0u, request[i]);
    dsp54_mu4_link_transmitted(&link, 0u, 0x1cbau);
    dsp54_mu4_link_receive_next(&link, &serial, 0u, 2257u);
    CHECK(dsp54_accif_deadline(&serial) == UINT64_MAX);

    for (unsigned i = 0; i < sizeof request / sizeof request[0]; ++i)
        dsp54_mu4_link_transmitted(&link, 0u, request[i]);
    dsp54_mu4_link_transmitted(&link, 0u, 0x1cbbu);
    CHECK(link.reply_end == sizeof reply / sizeof reply[0]);
    for (unsigned i = 0; i < sizeof reply / sizeof reply[0]; ++i) {
        uint64_t start = i * 2257u;
        uint16_t word = 0;
        dsp54_mu4_link_receive_next(&link, &serial, start, 2257u);
        CHECK(dsp54_accif_service(&serial, start + 2256u).requests == 0u);
        CHECK(dsp54_accif_service(&serial, start + 2257u).requests == DSP54_ACCIF_P1_RX);
        CHECK(dsp54_accif_read(&serial, &word));
        CHECK(word == reply[i]);
    }
    dsp54_mu4_link_receive_next(&link, &serial, 11285u, 2257u);
    CHECK(dsp54_accif_deadline(&serial) == UINT64_MAX);
}

static void test_mu4_fbus_powerup(void)
{
    static const uint16_t frame[] = {
        0x1e00u, 0x2800u, 0x0006u, 0xd242u, 0x0006u, 0x0141u, 0xe503u,
    };
    Dsp54Mu4Link link = {.powerup_due = MU4_POWERUP_RTC};
    Dsp54Accif serial = {0};
    const uint32_t clocks = 2257u;
    uint64_t now = MU4_POWERUP_RTC;
    CHECK(dsp54_mu4_link_deadline(&link, &serial) == now);
    dsp54_mu4_link_receive_next(&link, &serial, now - 1u, clocks);
    CHECK(dsp54_accif_deadline(&serial) == UINT64_MAX);
    for (unsigned i = 0; i < sizeof frame / sizeof frame[0]; ++i) {
        uint16_t word = 0;
        dsp54_mu4_link_receive_next(&link, &serial, now, clocks);
        CHECK(dsp54_mu4_link_deadline(&link, &serial) == UINT64_MAX);
        CHECK(dsp54_accif_service(&serial, now + clocks - 1u).requests == 0u);
        now += clocks;
        CHECK(dsp54_accif_service(&serial, now).requests == DSP54_ACCIF_P1_RX);
        CHECK(dsp54_accif_read(&serial, &word));
        CHECK(word == frame[i]);
    }
    CHECK(link.powerup_due == 0);
    dsp54_mu4_link_receive_next(&link, &serial, now, clocks);
    CHECK(dsp54_accif_deadline(&serial) == UINT64_MAX);
}

static void test_mu4_fbus_registration(void)
{
    static const uint16_t request[] = {0x1e00u, 0x28d0u, 0x0003u, 0x0401u, 0x6000u, 0x52d2u};
    static const uint16_t reply[] = {0x1e28u, 0x00d0u, 0x0003u, 0x0501u, 0x4100u, 0x5afau};
    static const uint16_t ack[] = {0x1e00u, 0x287fu, 0x0002u, 0xd001u, 0xe67cu};
    Dsp54Mu4Link link = {
        .powerup_due = MU4_REGISTRATION_RTC, .startup_phase = MU4_STARTUP_REGISTRATION,
    };
    Dsp54Accif serial = {0};
    const uint32_t clocks = 2257u;
    uint64_t now = MU4_REGISTRATION_RTC;
    for (unsigned i = 0; i < sizeof request / sizeof request[0]; ++i) {
        uint16_t word = 0;
        dsp54_mu4_link_receive_next(&link, &serial, now, clocks);
        now += clocks;
        CHECK(dsp54_accif_service(&serial, now).requests == DSP54_ACCIF_P1_RX);
        CHECK(dsp54_accif_read(&serial, &word) && word == request[i]);
    }
    CHECK(dsp54_mu4_link_deadline(&link, &serial) == now + MU4_REGISTRATION_RETRY_RTC);
    for (unsigned i = 0; i < sizeof reply / sizeof reply[0] - 1u; ++i)
        dsp54_mu4_link_transmitted(&link, now, reply[i]);
    dsp54_mu4_link_transmitted(&link, now, 0x5afbu);
    CHECK(link.startup_phase == MU4_STARTUP_REGISTRATION);
    CHECK(dsp54_mu4_link_deadline(&link, &serial) == now + MU4_REGISTRATION_RETRY_RTC);
    for (unsigned i = 0; i < sizeof reply / sizeof reply[0]; ++i)
        dsp54_mu4_link_transmitted(&link, now, reply[i]);
    CHECK(link.startup_phase == MU4_STARTUP_POWERUP);
    for (unsigned i = 0; i < sizeof ack / sizeof ack[0]; ++i) {
        uint16_t word = 0;
        dsp54_mu4_link_receive_next(&link, &serial, now, clocks);
        now += clocks;
        CHECK(dsp54_accif_service(&serial, now).requests == DSP54_ACCIF_P1_RX);
        CHECK(dsp54_accif_read(&serial, &word) && word == ack[i]);
    }
    CHECK(dsp54_mu4_link_deadline(&link, &serial) == MU4_POWERUP_RTC);
}

static void test_rom6_request_source_rejection(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    Dsp54MachineStamp now = { 48000u, 4000u };
    unsigned before;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    if (!c) {
        mad2_dsp_backend_destroy(&mach.mad2,
                                 mad2_active_dsp(&mach.mad2));
        return;
    }
    c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->selected_image_protocol_valid = 1u;
    dsp54_bridge_requests_init(&c->requests);

    dsp54_rf_edge_fault_test_termination(1, 1);
    CHECK(dsp54_bridge_requests_assert(c, now, 0x0008u) == 0u);
    CHECK(c->requests.pending == 0x0008u);

    /* An unsupported source faults before mutating any supported pending
     * source; mixed masks are rejected atomically rather than partially set. */
    before = dsp54_rf_edge_fault_test_termination_count();
    CHECK(dsp54_bridge_requests_assert(c, now, 0x0020u) == 0x0008u);
    CHECK(c->requests.pending == 0x0008u);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before + 1u);
    CHECK(dsp54_bridge_requests_assert(c, now, 0x0022u) == 0x0008u);
    CHECK(c->requests.pending == 0x0008u);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before + 2u);

    /* A supported request still asserts after the rejected attempts. */
    CHECK(dsp54_bridge_requests_ack(c, 0x0008u) == 0x0008u);
    CHECK(c->requests.pending == 0u);
    CHECK(dsp54_bridge_requests_assert(c, now, 0x0002u) == 0u);
    CHECK(c->requests.pending == 0x0002u);

    dsp54_rf_edge_fault_test_termination(0, 1);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
}

static void test_unknown_pa2_guest_read_fatal(Dsp54BridgeCtx *ctx)
{
    int diag_pipe[2], sentinel_pipe[2];
    pid_t child;
    int status = 0;
    struct rlimit no_core = { 0, 0 };
    char log[1024];
    size_t used = 0u;
    char sentinel;
    ssize_t nread;

    if (pipe(diag_pipe) != 0) {
        CHECK(0 && "PA2 fatal diagnostic pipe");
        return;
    }
    if (pipe(sentinel_pipe) != 0) {
        close(diag_pipe[0]);
        close(diag_pipe[1]);
        CHECK(0 && "PA2 fatal sentinel pipe");
        return;
    }
    child = fork();
    CHECK(child >= 0);
    if (child < 0)
        return;
    if (child == 0) {
        close(diag_pipe[0]);
        close(sentinel_pipe[0]);
        if (setrlimit(RLIMIT_CORE, &no_core) != 0 ||
            dup2(diag_pipe[1], STDERR_FILENO) < 0)
            _exit(90);
        close(diag_pipe[1]);
        dsp54_rf_edge_fault_test_termination(1, 1);
        (void)c54x_port_read(ctx, 0x02u);
        if (write(sentinel_pipe[1], "R", 1u) != 1)
            _exit(91);
        _exit(99);
    }

    close(diag_pipe[1]);
    close(sentinel_pipe[1]);
    memset(log, 0, sizeof log);
    while (used + 1u < sizeof log &&
           (nread = read(diag_pipe[0], log + used,
                         sizeof log - used - 1u)) > 0)
        used += (size_t)nread;
    close(diag_pipe[0]);
    CHECK(waitpid(child, &status, 0) == child);
    nread = read(sentinel_pipe[0], &sentinel, 1u);
    close(sentinel_pipe[0]);
    CHECK(nread == 0); /* guest read never returned to its caller */
    CHECK(WIFEXITED(status));
    if (WIFEXITED(status))
        CHECK(WEXITSTATUS(status) == EXIT_FAILURE);
    CHECK(strstr(log,
          "CTSI-REQUEST-FAULT reason=pa2-mask-uninitialized") != NULL);
    CHECK(strstr(log, "pending=0008 source=0000") != NULL);
}

static void test_rom6_request_bridge_paths(void)
{
    Dct3Machine mach;
    Dsp54BridgeCtx *c;
    Dsp54BridgeCtx other = {0};
    Dsp54MachineStamp now;
    Dsp54HotEnv saved_hot_env = g_hot_env;
    unsigned before;
    DspFiqAckEvent ack_event = { 0x02u, 0x00u };

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&mach, &model_3310);
    c = (Dsp54BridgeCtx *)mach.mad2.dsp_backend;
    CHECK(c != NULL);
    if (!c) {
        mad2_dsp_backend_destroy(&mach.mad2,
                                 mad2_active_dsp(&mach.mad2));
        return;
    }
    /* First real MCU bus write: generic C54x write dispatch binds the
     * catalog-selected image before the post-write IO_FIQ_ACT callback. */
    CHECK(c->dsp == NULL);
    CHECK(mach.dsp_image.protocol == DSP54_RF_PROTOCOL_ROM6);
    CHECK((mach.mad2.fiq_pending & 3u) == 2u);
    dsp54_rf_edge_fault_test_termination(1, 1);
    before = dsp54_rf_edge_fault_test_termination_count();
    mad2_write(&mach, 0u, 0x00020008u, 2, 0x0200u);
    CHECK(c->dsp != NULL);
    CHECK(c->selected_image_protocol_valid == 1u);
    CHECK(c->selected_image_protocol == (uint8_t)DSP54_RF_PROTOCOL_ROM6);
    CHECK(c->requests.pending == 0x040Bu);
    CHECK(c->requests.mask_valid && c->requests.mask == 0xFFFFu);
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    CHECK(c->dsp != NULL);
    if (!c->dsp) {
        mad2_dsp_backend_destroy(&mach.mad2,
                                 mad2_active_dsp(&mach.mad2));
        return;
    }
    /* The fully masked cold request survives hold and release. */
    mad2_write(&mach, 0u, 0x00020002u, 2, 0x0000u);
    CHECK(c->requests.pending == 0x040Bu);
    CHECK(c->requests.mask_valid && c->requests.mask == 0xFFFFu);
    cmdlevel_eval();
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before);
    CHECK(c->requests.pending == 0x040Bu);
    mad2_write(&mach, 0u, 0x00020002u, 2, 0x0001u);
    c->tick_svc = machine_dsp_tick_services(&mach);
    dsp54_bridge_activate_ctx(c);
    before = dsp54_rf_edge_fault_test_termination_count();
    cmdlevel_eval();
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before);
    CHECK(c->requests.pending == 0x040Bu);
    CHECK(c->requests.mask_valid && c->requests.mask == 0xFFFFu);
    CHECK(c->requests.line == DSP54_REQUEST_LINE_LOW);
    c54x_port_write(c, 0x02u, 0xFFFFu);
    c54x_port_write(c, 0x01u, 0x0002u);
    CHECK(c->requests.pending == 0x0409u);
    CHECK(c->requests.mask_valid == 1u);
    dsp54_rf_edge_fault_test_termination(0, 1);

    c->tick_svc = machine_dsp_tick_services(&mach);
    c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    c->selected_image_protocol_valid = 1u;
    c->dsp_run = 1;
    dsp54_bridge_activate_ctx(c);
    dsp54_bridge_requests_init(&c->requests);
    dsp54_hpi_write(c->dsp, 0x000100A8u, 0x840Au);
    dsp54_hpi_write(c->dsp, 0x000100AAu, 0xA55Au);

    /* Stage the guest store before sampling the unknown request line.
     * Resetting at the store itself would discard the pending IRQ. */
    static const uint8_t pmst_store[] = { 0x77u, 0x1Du, 0x05u, 0x98u };
    dsp54_fixture_program(c->dsp, pmst_store, sizeof pmst_store);

    /* A pending request before PA2 initialization remains a possible line
     * edge. Sampling it is safe; a guest PORT read of unknown PA2 is still a
     * contract fault because the read requires a concrete value. */
    now = dsp54_machine_stamp(&mach.mad2);
    before = dsp54_rf_edge_fault_test_termination_count();
    CHECK(dsp54_bridge_requests_assert(c, now, 0x0008u) == 0u);
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before);
    before = dsp54_rf_edge_fault_test_termination_count();
    cmdlevel_eval();
    CHECK(dsp54_rf_edge_fault_test_termination_count() == before);
    CHECK(c->requests.line == DSP54_REQUEST_LINE_UNKNOWN);
    {
        Dsp54Status status;
        dsp54_status(c->dsp, &status);
        CHECK((status.ifr_known & (1u << 1)) == 0u);
    }
    test_unknown_pa2_guest_read_fatal(c);
    CHECK(c->requests.mask_valid == 0u);
    CHECK(c->requests.pending == 0x0008u);

    /* Regression for the ROM6 timer's old aggregate-line repulse shortcut.
     * Reach a held HIGH line after unknown IFR2, then fire the actual counter
     * expiry twice. Repeated compare delivery must preserve both uncertainty
     * and a non-resident PMST; after real W1C, another expiry must not relatch. */
    {
        Dsp54Status status;
        CobbaRfState *rf = bridge_test_radio(c);
        uint64_t first_due = 0u;
        uint64_t fires_before;
        uint64_t edges_before;

        CHECK(dsp54_step_cycles(c->dsp, 2) == 1);
        dsp54_status(c->dsp, &status);
        CHECK(status.pmst == 0x0598u);
        CHECK(status.idle == 0);
        CHECK(status.st1 & 0x0800u);

        g_hot_env.init = 1;
        dsp54_bridge_activate_ctx(c);
        c54x_port_write(c, 0x02u, 0xFFF7u);
        CHECK(c->requests.pending == 0x0008u);
        CHECK(c->requests.line == DSP54_REQUEST_LINE_HIGH);
        dsp54_status(c->dsp, &status);
        CHECK((status.ifr_known & (1u << 1)) == 0u);
        CHECK(status.pmst == 0x0598u);
        edges_before = c->trace.cmdlevel_edges;

        CHECK(rf != NULL);
        if (rf) {
            dsp54_bridge_rf_counter_init(&c->rf_frame_counter);
            CHECK(dsp54_bridge_rf_counter_write_top(
                      &c->rf_frame_counter, 4999u, 1200u) ==
                  DSP54_RF_COUNTER_OK);
            CHECK(dsp54_bridge_rf_counter_write_load(
                      &c->rf_frame_counter, 0u, 1200u) ==
                  DSP54_RF_COUNTER_OK);
            dsp54_bridge_rf_counter_write_compare(&c->rf_frame_counter,
                                                  3800u);
            CHECK(dsp54_bridge_rf_counter_deadline(
                      &c->rf_frame_counter, 1200u,
                      DSP54_RF_COUNTER_INCLUDE_CURRENT,
                      &first_due) == DSP54_RF_COUNTER_OK);
            c->rf_frame_counter.compare_armed = 1u;
            c->rf_frame_counter.fine_deadline = first_due;
            fires_before = c->rf_frame_counter.fine_matches;
            now.mono_cycles = first_due;
            now.dsp_steps = first_due;
            dsp54_bridge_slottimer_service(c, now);
            CHECK(c->rf_frame_counter.fine_matches == fires_before + 1u);
            CHECK(c->requests.pending == 0x0008u);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_HIGH);
            CHECK(c->trace.cmdlevel_edges == edges_before);
            dsp54_status(c->dsp, &status);
            CHECK((status.ifr_known & (1u << 1)) == 0u);
            CHECK(status.pmst == 0x0598u);

            dsp54_interrupt_clear(c->dsp, 17) /* INT1: bench-pinned ROM6 route */;
            dsp54_status(c->dsp, &status);
            CHECK((status.ifr_known & (1u << 1)) != 0u);
            CHECK((status.ifr & (1u << 1)) == 0u);
            fires_before = c->rf_frame_counter.fine_matches;
            now.mono_cycles = c->rf_frame_counter.fine_deadline;
            now.dsp_steps = now.mono_cycles;
            dsp54_bridge_slottimer_service(c, now);
            CHECK(c->rf_frame_counter.fine_matches == fires_before + 1u);
            CHECK(c->requests.pending == 0x0008u);
            CHECK(c->requests.line == DSP54_REQUEST_LINE_HIGH);
            CHECK(c->trace.cmdlevel_edges == edges_before);
            dsp54_status(c->dsp, &status);
            CHECK((status.ifr_known & (1u << 1)) != 0u);
            CHECK((status.ifr & (1u << 1)) == 0u);
            CHECK(status.pmst == 0x0598u);
        }
    }

    /* Drive the selected-ROM6 release through real counter/codec ports. A
     * complete buffer must survive nonmatching expiry and unsupported image
     * identity, then retire once at the matching counter deadline. */
    {
        static const uint16_t words[15] = {
            0xB9FFu, 0xFA4Bu, 0x33FDu, 0x0AB3u, 0x7078u,
            0x1E27u, 0x4DE3u, 0x03C4u, 0xFFFEu, 0x1FFFu,
            0xFFFFu, 0x1FFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu,
        };
        CobbaRfState *rf = bridge_test_radio(c);
        uint64_t due, fires_before;

        CHECK(rf != NULL);
        if (rf) {
            timed_output_test_clock(c, 120000u);
            c54x_port_write(c, 0x0Eu, 4999u);
            c54x_port_write(c, 0x0Du, 0u);
            c54x_port_write(c, 0x0Fu, 0x01F4u);
            c54x_port_write(c, 0x0Fu, 0x03E8u);
            c54x_port_write(c, 0x0Fu, 0x0604u);
            c54x_port_write(c, 0x0Fu, 0x09C4u);
            CHECK(c->rf_frame_counter.compare_armed != 0u);
            CHECK(c->rf_frame_counter.compare == 0x09C4u);
            CHECK(c->rf_frame_counter.compare == 0x09C4u);
            c54x_port_write(c, 0x21u, 0x0A00u);
            for (unsigned i = 0u; i < 15u; ++i)
                c54x_port_write(c, 0x27u, words[i]);
            c54x_port_write(c, 0x21u, 0x0600u);
            CHECK(c->p27_tx.active == 2u && c->tx.request_valid == 1u);
            CHECK(c->p27_tx.request_cycle == 120000u);
            CHECK(!memcmp(c->p27_tx.words, words, sizeof words));

            c54x_port_write(c, 0x0Fu, 0x0BB8u);
            due = c->rf_frame_counter.fine_deadline;
            CHECK(due > 120000u);
            fires_before = c->rf_frame_counter.fine_matches;
            now.mono_cycles = due - 1u;
            now.dsp_steps = due - 1u;
            dsp54_bridge_slottimer_service(c, now);
            CHECK(c->rf_frame_counter.fine_matches == fires_before && c->p27_tx.active == 2u);
            now.mono_cycles = now.dsp_steps = due;
            c->selected_image_protocol_valid = 0u;
            dsp54_bridge_slottimer_service(c, now);
            CHECK(c->rf_frame_counter.fine_matches == fires_before && c->p27_tx.active == 2u);
            c->selected_image_protocol_valid = 1u;
            dsp54_bridge_slottimer_service(c, now);
            CHECK(c->rf_frame_counter.fine_matches == fires_before + 1u);
            CHECK(c->p27_tx.active == 2u && c->tx.request_valid == 1u);
            CHECK(c->requests.pending & 0x0008u);

            timed_output_test_clock(c, due + 12u);
            c54x_port_write(c, 0x0Fu, 0x09C4u);
            due = c->rf_frame_counter.fine_deadline;
            fires_before = c->rf_frame_counter.fine_matches;
            now.mono_cycles = now.dsp_steps = due;
            dsp54_bridge_slottimer_service(c, now);
            CHECK(c->rf_frame_counter.fine_matches == fires_before + 1u);
            CHECK(c->p27_tx.active == 0u && !c->tx.request_valid);
            CHECK(c->p27_tx.request_cycle == 0u);
            CHECK(!memcmp(c->p27_tx.words, words, sizeof words));
            CHECK(c->rf_frame_counter.compare_armed != 0u);
            CHECK(c->rf_frame_counter.fine_deadline > due);
            dsp54_bridge_slottimer_service(c, now);
            CHECK(c->rf_frame_counter.fine_matches == fires_before + 1u);
            CHECK(c->p27_tx.active == 0u);
        }
    }

    /* A PORTW also establishes a mask for an unbound sampler. A masked
     * pending timer request remains latched with CMDLEVEL low. */
    c54x_port_write(c, 0x02u, 0xFFFFu);
    CHECK(c->requests.mask_valid == 1u);
    CHECK(c->requests.mask == 0xFFFFu);
    CHECK(c54x_port_read(c, 0x02u) == 0xFFFFu);
    CHECK(c54x_port_read(c, 0x01u) == 0x0008u);
    cmdlevel_eval();
    CHECK(c->requests.line == DSP54_REQUEST_LINE_LOW);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100AAu) == 0xA55Au);

    /* Exercise the production MCU HPI wrapper with the timer knob enabled.
     * The prior API payload has bit 3 set, but the new arbitrary payload must
     * not inherit it or mutate the independent request latch. */
    dsp54_mcu_hpi_write(0x000100A8u, 0x8402u);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8402u);
    CHECK(c->requests.pending == 0x0008u);
    CHECK(c54x_port_read(c, 0x01u) == 0x0008u);

    /* Unmask the request through the real PA2 port path. */
    c54x_port_write(c, 0x02u, 0xFFF5u);
    CHECK(c->requests.mask == 0xFFF5u);
    CHECK(c54x_port_read(c, 0x02u) == 0xFFF5u);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100AAu) == 0xA55Au);

    /* Peripheral status, comparator, and DSP ACK use the independent latch;
     * the arbitrary API payload (including bit 3) stays byte-for-byte. */
    CHECK(c54x_port_read(c, 0x01u) == 0x0008u);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8402u);
    cmdlevel_eval();
    CHECK(c->requests.line == DSP54_REQUEST_LINE_HIGH);
    c54x_port_write(c, 0x01u, 0x001Cu);
    CHECK(c->requests.pending == 0u);
    CHECK(c->requests.line == DSP54_REQUEST_LINE_LOW);
    CHECK(c54x_port_read(c, 0x01u) == 0u);

    /* PA1.1 returns FIQ1. A repeated ARM acknowledgement coalesces. */
    mach.mad2.fiq_pending &= (uint8_t)~0x02u;
    CHECK(c->requests.pending == 0u);
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    mach.mad2.fiq_mask |= 0x02u;
    c54x_port_write(c, 0x01u, 0x0002u);
    CHECK(c->requests.pending == 0u);
    CHECK((mach.mad2.fiq_pending & 0x02u) != 0u);
    mad2_write(&mach, 0u, 0x00020008u, 2, 0x0200u);
    CHECK(c->requests.pending == 0x0002u);
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    mad2_write(&mach, 0u, 0x00020008u, 2, 0x0200u);
    CHECK(c->requests.pending == 0x0002u); /* repeated strobe coalesces */
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8402u);
    c54x_port_write(c, 0x01u, 0x0002u);
    CHECK(c->requests.pending == 0u);
    CHECK((mach.mad2.fiq_pending & 0x02u) != 0u);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8402u);
    mad2_write(&mach, 0u, 0x00020008u, 2, 0x0200u);
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    CHECK(c->requests.pending == 0x0002u);

    /* An activated but non-current bridge can retain its own peripheral
     * request without driving the active context's CMDLEVEL comparator. */
    dsp54_bridge_requests_ack(c, 0x0002u);
    cmdlevel_eval();
    dsp54_bridge_requests_init(&other.requests);
    other.selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    other.selected_image_protocol_valid = 1u;
    dsp54_bridge_activate_ctx(&other);
    dsp54_bridge_requests_mcu_fiq_ack(c, now, &ack_event);
    CHECK(c->requests.pending == 0x0002u);
    CHECK(other.requests.pending == 0u);
    dsp54_bridge_activate_ctx(c);
    dsp54_bridge_requests_ack(c, 0x0002u);
    cmdlevel_eval();

    dsp54_mcu_hpi_write(0x000100A8u, 0x840Au);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x840Au);
    CHECK(c->requests.pending == 0u);
    CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
    cmdlevel_eval();
    CHECK(c->requests.line == DSP54_REQUEST_LINE_LOW);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x840Au);
    CHECK(dsp54_hpi_read(c->dsp, 0x000100AAu) == 0xA55Au);

    /* Cursor movement alone is not a ROM6 request or FIQ1 source. Exercise
     * the ordinary command-level evaluation and tick sampling around an empty
     * baseline, an MCU tail advance, then a DSP head advance. */
    {
        DspTickServices cursor_svc = machine_dsp_tick_services(&mach);
        c->tick_svc = cursor_svc;
        dsp54_bridge_activate_ctx(c);
        mach.mad2.fiq_pending &= (uint8_t)~0x02u;
        /* The API cell is ordinary payload. A cursor-only store must not
         * set its bit1 behind the firmware's back either. */
        dsp54_hpi_write(c->dsp, 0x000100A8u, 0x8408u);
        dsp54_mcu_hpi_write(0x000100A4u, 0x0010u);
        dsp54_hpi_write(c->dsp, 0x000100A6u, 0x0010u);
        cmdlevel_eval();
        c54x_tick(c, &cursor_svc);
        CHECK((c->requests.pending & 0x0002u) == 0u);
        CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
        CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8408u);

        dsp54_mcu_hpi_write(0x000100A4u, 0x0014u);
        cmdlevel_eval();
        c54x_tick(c, &cursor_svc);
        CHECK((c->requests.pending & 0x0002u) == 0u);
        CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
        CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8408u);

        dsp54_hpi_write(c->dsp, 0x000100A6u, 0x0014u);
        cmdlevel_eval();
        c54x_tick(c, &cursor_svc);
        CHECK((c->requests.pending & 0x0002u) == 0u);
        CHECK((mach.mad2.fiq_pending & 0x02u) == 0u);
        CHECK(dsp54_hpi_read(c->dsp, 0x000100A8u) == 0x8408u);
    }

    dsp54_rf_edge_fault_test_termination(0, 1);
    mad2_dsp_backend_destroy(&mach.mad2, mad2_active_dsp(&mach.mad2));
    g_hot_env = saved_hot_env;
}

/* ---- ROM6 unknown-mask concrete oracle ---------------------------------
 *
 * Keep this oracle independent of the bridge representation.  It enumerates
 * the four concrete reset masks for PA1.0 and PA1.1, retaining pending
 * state, the previously sampled shared line, and the CPU IFR2 latch.  The
 * production sampler can then be checked against the join of these concrete
 * outcomes without making an unknown reset mask look like a guessed value.
 */
#define ORACLE_ROM6_SOURCE_FIQ0 0x0001u
#define ORACLE_ROM6_SOURCE_FIQ1 0x0002u
#define ORACLE_ROM6_SOURCE_MASK \
    (ORACLE_ROM6_SOURCE_FIQ0 | ORACLE_ROM6_SOURCE_FIQ1)

typedef struct Rom6RequestOracleState {
    uint16_t mask;
    uint16_t pending;
    uint8_t mask_valid;
    uint8_t line_prev;
    uint8_t ifr2;
} Rom6RequestOracleState;

typedef enum Rom6RequestOracleEdge {
    ORACLE_EDGE_NONE = 0,
    ORACLE_EDGE_POSSIBLE,
    ORACLE_EDGE_DEFINITE
} Rom6RequestOracleEdge;

static void oracle_make_unknown_masks(Rom6RequestOracleState state[4])
{
    static const uint16_t masks[4] = { 0x0000u, 0x0001u, 0x0002u, 0x0003u };
    size_t i;

    for (i = 0; i < 4u; i++) {
        memset(&state[i], 0, sizeof state[i]);
        state[i].mask = masks[i];
        state[i].mask_valid = 1u; /* each enumerated concrete state is known */
    }
}

static void oracle_write_pa2(Rom6RequestOracleState *state, uint16_t mask)
{
    state->mask = mask;
    state->mask_valid = 1u;
}

static void oracle_assert_source(Rom6RequestOracleState *state,
                                 uint16_t source_bits)
{
    state->pending |= (uint16_t)(source_bits & ORACLE_ROM6_SOURCE_MASK);
}

static void oracle_ack_source(Rom6RequestOracleState *state,
                              uint16_t source_bits)
{
    state->pending &= (uint16_t)~(source_bits & ORACLE_ROM6_SOURCE_MASK);
}

static Rom6RequestOracleEdge oracle_sample(
    Rom6RequestOracleState *state)
{
    uint8_t line = 0u;
    uint8_t edge;

    if (state->mask_valid)
        line = (uint8_t)((state->pending & ORACLE_ROM6_SOURCE_MASK &
                          (uint16_t)~state->mask) != 0u);
    edge = (uint8_t)(!state->line_prev && line);
    state->line_prev = line;
    if (edge)
        state->ifr2 = 1u;
    return edge ? ORACLE_EDGE_DEFINITE : ORACLE_EDGE_NONE;
}

static Rom6RequestOracleEdge oracle_join_sample(
    Rom6RequestOracleState *state, size_t count)
{
    size_t i;
    size_t edges = 0u;

    for (i = 0; i < count; i++)
        edges += oracle_sample(&state[i]) == ORACLE_EDGE_DEFINITE;
    if (edges == 0u)
        return ORACLE_EDGE_NONE;
    return edges == count ? ORACLE_EDGE_DEFINITE : ORACLE_EDGE_POSSIBLE;
}

static int oracle_ifr_known(const Rom6RequestOracleState *state,
                            size_t count, uint8_t *value)
{
    size_t i;

    if (!count || !value)
        return 0;
    *value = state[0].ifr2;
    for (i = 1u; i < count; i++)
        if (state[i].ifr2 != *value)
            return 0;
    return 1;
}

static void oracle_w1c_ifr2(Rom6RequestOracleState *state)
{
    state->ifr2 = 0u;
}

static void oracle_cpu_reset(Rom6RequestOracleState *state)
{
    /* CPU reset clears the CPU latch, but does not reset peripheral history. */
    state->ifr2 = 0u;
}

typedef struct Rom6IrqValidityPair {
    Rom6RequestOracleState concrete[4];
    Dsp54BridgeRequests requests;
    Dsp54 *dsp;
    uint16_t expected_pmst;
} Rom6IrqValidityPair;

static void rom6_irq_validity_compare(Rom6IrqValidityPair *pair)
{
    Dsp54Status status;
    uint8_t expected;
    size_t i;
    const uint16_t bit = 1u << 2; /* facade vector 18 -> IFR2 */

    dsp54_status(pair->dsp, &status);
    CHECK(status.pmst == pair->expected_pmst);
    if (status.ifr_known & bit) {
        for (i = 0; i < 4u; i++)
            CHECK(((status.ifr & bit) != 0u) ==
                  (pair->concrete[i].ifr2 != 0u));
        CHECK(oracle_ifr_known(pair->concrete, 4u, &expected));
        CHECK(((status.ifr & bit) != 0u) == (expected != 0u));
    }
}

static void rom6_irq_validity_expect(Rom6IrqValidityPair *pair, int value)
{
    Dsp54Status status;
    const uint16_t bit = 1u << 2;

    dsp54_status(pair->dsp, &status);
    CHECK((status.ifr_known & bit) != 0u);
    CHECK(((status.ifr & bit) != 0u) == (value != 0));
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_sample(Rom6IrqValidityPair *pair)
{
    Dsp54BridgeRequestEdges actual;
    Rom6RequestOracleEdge joined = oracle_join_sample(pair->concrete, 4u);
    actual = dsp54_bridge_requests_sample(&pair->requests,
                                          ORACLE_ROM6_SOURCE_MASK);

    if (joined == ORACLE_EDGE_DEFINITE)
        CHECK(actual.int2 == DSP54_REQUEST_EDGE_DEFINITE);
    if (actual.int2 == DSP54_REQUEST_EDGE_DEFINITE)
        CHECK(joined == ORACLE_EDGE_DEFINITE);
    if (actual.int2 == DSP54_REQUEST_EDGE_POSSIBLE)
        dsp54_host_interrupt_evidence(pair->dsp, 18,
                                      DSP54_REQUEST_EDGE_POSSIBLE);
    else if (actual.int2 == DSP54_REQUEST_EDGE_DEFINITE)
        dsp54_host_interrupt_evidence(pair->dsp, 18,
                                      DSP54_REQUEST_EDGE_DEFINITE);
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_assert(Rom6IrqValidityPair *pair,
                                     uint16_t bits)
{
    uint16_t previous;
    size_t i;

    CHECK(dsp54_bridge_requests_state_assert(&pair->requests, bits,
              &previous) == DSP54_BRIDGE_REQUESTS_OK);
    for (i = 0; i < 4u; i++)
        oracle_assert_source(&pair->concrete[i], bits);
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_ack(Rom6IrqValidityPair *pair,
                                  uint16_t bits)
{
    size_t i;

    (void)dsp54_bridge_requests_state_ack(&pair->requests, bits);
    for (i = 0; i < 4u; i++)
        oracle_ack_source(&pair->concrete[i], bits);
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_mask(Rom6IrqValidityPair *pair, uint16_t mask)
{
    size_t i;

    dsp54_bridge_requests_state_write_pa2(&pair->requests, mask);
    for (i = 0; i < 4u; i++)
        oracle_write_pa2(&pair->concrete[i], mask);
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_w1c(Rom6IrqValidityPair *pair)
{
    size_t i;

    dsp54_interrupt_clear(pair->dsp, 18);
    for (i = 0; i < 4u; i++)
        oracle_w1c_ifr2(&pair->concrete[i]);
    rom6_irq_validity_compare(pair);
}

static void rom6_irq_validity_cpu_reset(Rom6IrqValidityPair *pair)
{
    size_t i;

    dsp54_warm_reset(pair->dsp, 0xFF80u);
    pair->expected_pmst = 0xFFA8u;
    for (i = 0; i < 4u; i++)
        oracle_cpu_reset(&pair->concrete[i]);
    rom6_irq_validity_compare(pair);
}

static void test_rom6_request_concrete_oracle(void)
{
    Rom6IrqValidityPair pair;
    uint8_t image[(0x3002u) * 2u];

    memset(&pair, 0, sizeof pair);
    memset(image, 0, sizeof image);
    /* Guest STM #0x0598, PMST at 0x3000. The instruction sits beyond the
     * reset OVLY window, so fetch uses the real program image. */
    image[0x3000u * 2u] = 0x77u;
    image[0x3000u * 2u + 1u] = 0x1Du;
    image[0x3001u * 2u] = 0x05u;
    image[0x3001u * 2u + 1u] = 0x98u;
    oracle_make_unknown_masks(pair.concrete);
    dsp54_bridge_requests_init(&pair.requests);
    pair.dsp = dsp54_fixture_image(DSP54_IMAGE_ROM6_PROGRAM, image, sizeof image);
    CHECK(pair.dsp != NULL);
    if (!pair.dsp)
        return;
    dsp54_warm_reset(pair.dsp, 0x3000u);
    CHECK(dsp54_step_cycles(pair.dsp, 2) == 1);
    {
        Dsp54Status status;
        dsp54_status(pair.dsp, &status);
        CHECK(status.pmst == 0x0598u);
        CHECK(status.idle == 0);
        CHECK(status.st1 & 0x0800u); /* INTM remains set */
    }
    pair.expected_pmst = 0x0598u;
    rom6_irq_validity_expect(&pair, 0);

    /* All three systems start from a sampled low line and an awake CPU with
     * INTM set, so evidence changes typed IFR state without vectoring. */
    rom6_irq_validity_sample(&pair);
    rom6_irq_validity_assert(&pair, ORACLE_ROM6_SOURCE_FIQ1);
    rom6_irq_validity_sample(&pair); /* post FIQ1 */
    rom6_irq_validity_sample(&pair); /* repeated signature */
    rom6_irq_validity_w1c(&pair);    /* real facade W1C */
    rom6_irq_validity_expect(&pair, 0);
    rom6_irq_validity_sample(&pair);

    rom6_irq_validity_assert(&pair, ORACLE_ROM6_SOURCE_FIQ0);
    rom6_irq_validity_sample(&pair); /* FIQ0 asserts the shared .int2 input */
    rom6_irq_validity_ack(&pair, ORACLE_ROM6_SOURCE_FIQ1);
    rom6_irq_validity_sample(&pair); /* FIQ0 retains the asserted line */

    rom6_irq_validity_mask(&pair, 0xFFFFu);
    rom6_irq_validity_sample(&pair); /* known-low convergence */
    rom6_irq_validity_mask(&pair, 0xFFFEu);
    rom6_irq_validity_sample(&pair); /* known FIQ0 rising edge */
    rom6_irq_validity_expect(&pair, 1);
    rom6_irq_validity_w1c(&pair);
    rom6_irq_validity_expect(&pair, 0);
    rom6_irq_validity_sample(&pair); /* W1C does not re-edge held-high line */
    rom6_irq_validity_ack(&pair, ORACLE_ROM6_SOURCE_FIQ0);
    rom6_irq_validity_sample(&pair);

    rom6_irq_validity_mask(&pair, 0xFFFCu);
    rom6_irq_validity_assert(&pair, ORACLE_ROM6_SOURCE_FIQ1 |
                                    ORACLE_ROM6_SOURCE_FIQ0);
    rom6_irq_validity_sample(&pair); /* known shared-input edge */
    rom6_irq_validity_expect(&pair, 1);
    rom6_irq_validity_ack(&pair, ORACLE_ROM6_SOURCE_FIQ1);
    rom6_irq_validity_sample(&pair); /* FIQ0 remains high; no synthetic edge */
    CHECK(pair.requests.pending == ORACLE_ROM6_SOURCE_FIQ0);

    rom6_irq_validity_cpu_reset(&pair);
    rom6_irq_validity_expect(&pair, 0);
    rom6_irq_validity_sample(&pair); /* CPU reset preserved peripheral history */
    rom6_irq_validity_ack(&pair, ORACLE_ROM6_SOURCE_FIQ0);
    rom6_irq_validity_sample(&pair);
    dsp54_destroy(pair.dsp);
}

static Dsp54 *make_guest_pmst_fixture(void)
{
    static const uint8_t pmst_store[] = { 0x77u, 0x1Du, 0x05u, 0x98u };
    Dsp54 *dsp = dsp54_fixture_blank(DSP54_IMAGE_ROM6_PROGRAM);

    if (!dsp)
        return NULL;
    dsp54_fixture_program(dsp, pmst_store, sizeof pmst_store);
    if (dsp54_step_cycles(dsp, 2) != 1) {
        dsp54_destroy(dsp);
        return NULL;
    }
    return dsp;
}

static void test_rom6_native_interrupt_router(void)
{
    Dsp54BridgeCtx rom6 = {0};
    Dsp54BridgeCtx rom4 = {0};
    Dsp54 *rom6_dsp = make_guest_pmst_fixture();
    Dsp54 *rom4_dsp = make_guest_pmst_fixture();
    Dsp54 *legacy_dsp = make_guest_pmst_fixture();
    Dsp54 *nmi_dsp = make_guest_pmst_fixture();
    Dsp54Status status, legacy_status, before_nmi, after_nmi;

    CHECK(rom6_dsp && rom4_dsp && legacy_dsp && nmi_dsp);
    if (!rom6_dsp || !rom4_dsp || !legacy_dsp || !nmi_dsp)
        goto done;

    rom6.dsp = rom6_dsp;
    rom6.selected_image_protocol_valid = 1u;
    rom6.selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
    rom4.dsp = rom4_dsp;
    rom4.selected_image_protocol_valid = 1u;
    rom4.selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM4;

    /* Both protocol adapters and the public host-input facade preserve
     * vector placement selected by the guest program. */
    dsp54_bridge_interrupt(&rom6, 18);
    dsp54_status(rom6_dsp, &status);
    CHECK(status.pmst == 0x0598u);
    CHECK((status.ifr_known & (1u << 2)) != 0u);
    CHECK((status.ifr & (1u << 2)) != 0u);

    dsp54_bridge_interrupt(&rom4, 18);
    dsp54_host_interrupt(legacy_dsp, 18);
    dsp54_status(rom4_dsp, &status);
    dsp54_status(legacy_dsp, &legacy_status);
    CHECK(status.pmst == legacy_status.pmst);
    CHECK(status.ifr == legacy_status.ifr);
    CHECK(status.ifr_known == legacy_status.ifr_known);
    CHECK(status.pmst == 0x0598u);

    /* A ROM6-routed native vec1 NMI bypasses INTM while retaining the exact
     * known/unknown IFR2 evidence established by the possible vec18 edge. */
    rom6.dsp = nmi_dsp;
    dsp54_host_interrupt_evidence(nmi_dsp, 18, DSP54_REQUEST_EDGE_POSSIBLE);
    dsp54_status(nmi_dsp, &before_nmi);
    CHECK((before_nmi.ifr_known & (1u << 2)) == 0u);
    CHECK(before_nmi.pmst == 0x0598u);
    dsp54_bridge_interrupt(&rom6, 1);
    dsp54_status(nmi_dsp, &after_nmi);
    CHECK(after_nmi.pmst == 0x0598u);
    CHECK(after_nmi.ifr == before_nmi.ifr);
    CHECK(after_nmi.ifr_known == before_nmi.ifr_known);
    CHECK(after_nmi.pc == 0x0584u);

done:
    dsp54_destroy(rom6_dsp);
    dsp54_destroy(rom4_dsp);
    dsp54_destroy(legacy_dsp);
    dsp54_destroy(nmi_dsp);
}

/* Exercise the shared PA1.0/PA1.1 input through production .int2 sampling. */
static Dsp54BridgeRequestEdge rom6_sample_int2(Dsp54BridgeRequests *state,
                                               uint16_t dispatch)
{
    Dsp54BridgeRequestEdges edges =
        dsp54_bridge_requests_sample(state, dispatch);
    return edges.int2;
}

static void test_rom6_request_sampler_contract(void)
{
    static const uint16_t masks[] = { 0x0000u, 0x0001u, 0x0002u, 0x0003u };
    const uint16_t dispatch = 0x0003u;
    Dsp54BridgeRequests state;
    Dsp54BridgeRequestEdge edge;
    uint16_t previous;
    size_t i;

    for (i = 0u; i < sizeof masks / sizeof masks[0]; i++) {
        dsp54_bridge_requests_init(&state);
        dsp54_bridge_requests_state_write_pa2(&state, masks[i]);
        edge = rom6_sample_int2(&state, dispatch);
        CHECK(edge == DSP54_REQUEST_EDGE_NONE);
        CHECK(state.line_sample_valid == 1u &&
              state.line == DSP54_REQUEST_LINE_LOW);
        CHECK(dsp54_bridge_requests_state_assert(
                  &state, ORACLE_ROM6_SOURCE_FIQ1, &previous) ==
              DSP54_BRIDGE_REQUESTS_OK);
        CHECK(previous == 0u);
        edge = rom6_sample_int2(&state, dispatch);
        if ((masks[i] & ORACLE_ROM6_SOURCE_FIQ1) == 0u) {
            CHECK(edge == DSP54_REQUEST_EDGE_DEFINITE);
            CHECK(state.line == DSP54_REQUEST_LINE_HIGH);
        } else {
            CHECK(edge == DSP54_REQUEST_EDGE_NONE);
            CHECK(state.line == DSP54_REQUEST_LINE_LOW);
        }
        edge = rom6_sample_int2(&state, dispatch);
        CHECK(edge == DSP54_REQUEST_EDGE_NONE);
    }

    /* No PA2 write means the pending edge is possible, then idempotent. */
    dsp54_bridge_requests_init(&state);
    edge = rom6_sample_int2(&state, dispatch);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE &&
          state.line == DSP54_REQUEST_LINE_LOW);
    CHECK(dsp54_bridge_requests_state_assert(
              &state, ORACLE_ROM6_SOURCE_FIQ1, &previous) ==
          DSP54_BRIDGE_REQUESTS_OK);
    edge = rom6_sample_int2(&state, dispatch);
    CHECK(edge == DSP54_REQUEST_EDGE_POSSIBLE &&
          state.line == DSP54_REQUEST_LINE_UNKNOWN);
    edge = rom6_sample_int2(&state, dispatch);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE);

    /* Changed mask history is possible; after convergence, a fresh rise is
     * definite. ACK only changes pending state, not the sampled input. */
    dsp54_bridge_requests_state_write_pa2(&state, 0xFFFDu);
    edge = rom6_sample_int2(&state, dispatch);
    CHECK(edge == DSP54_REQUEST_EDGE_POSSIBLE &&
          state.line == DSP54_REQUEST_LINE_HIGH);
    CHECK(dsp54_bridge_requests_state_ack(
              &state, ORACLE_ROM6_SOURCE_FIQ1) == ORACLE_ROM6_SOURCE_FIQ1);
    edge = rom6_sample_int2(&state, dispatch);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE &&
          state.line == DSP54_REQUEST_LINE_LOW);
    CHECK(dsp54_bridge_requests_state_assert(
              &state, ORACLE_ROM6_SOURCE_FIQ1, &previous) ==
          DSP54_BRIDGE_REQUESTS_OK);
    edge = rom6_sample_int2(&state, dispatch);
    CHECK(edge == DSP54_REQUEST_EDGE_DEFINITE &&
          state.line == DSP54_REQUEST_LINE_HIGH);

    /* The other shared bit keeps .int2 high after FIQ1 is acknowledged. */
    dsp54_bridge_requests_state_write_pa2(&state, 0xFFFCu);
    CHECK(dsp54_bridge_requests_state_assert(
              &state, ORACLE_ROM6_SOURCE_FIQ0, &previous) ==
          DSP54_BRIDGE_REQUESTS_OK);
    edge = rom6_sample_int2(&state, dispatch);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE &&
          state.line == DSP54_REQUEST_LINE_HIGH);
    CHECK(dsp54_bridge_requests_state_ack(
              &state, ORACLE_ROM6_SOURCE_FIQ1) ==
          (ORACLE_ROM6_SOURCE_FIQ0 | ORACLE_ROM6_SOURCE_FIQ1));
    edge = rom6_sample_int2(&state, dispatch);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE &&
          state.line == DSP54_REQUEST_LINE_HIGH);
    CHECK(dsp54_bridge_requests_state_ack(
              &state, ORACLE_ROM6_SOURCE_FIQ0) == ORACLE_ROM6_SOURCE_FIQ0);
    edge = rom6_sample_int2(&state, dispatch);
    CHECK(edge == DSP54_REQUEST_EDGE_NONE &&
          state.line == DSP54_REQUEST_LINE_LOW);

    /* A held message must not hide either of the other rising edges. */
    const uint16_t all = DSP54_REQUEST_TIMER | DSP54_REQUEST_BIT10 |
                         DSP54_REQUEST_MESSAGES;
    dsp54_bridge_requests_state_write_pa2(&state, 0u);
    CHECK(dsp54_bridge_requests_state_assert(
              &state, ORACLE_ROM6_SOURCE_FIQ1, &previous) == DSP54_BRIDGE_REQUESTS_OK);
    Dsp54BridgeRequestEdges edges = dsp54_bridge_requests_sample(&state, all);
    CHECK(edges.int1 == DSP54_REQUEST_EDGE_NONE);
    CHECK(edges.int2 == DSP54_REQUEST_EDGE_DEFINITE);
    CHECK(edges.vec24 == DSP54_REQUEST_EDGE_NONE);
    CHECK(dsp54_bridge_requests_state_assert(
              &state, DSP54_REQUEST_TIMER | DSP54_REQUEST_BIT10,
              &previous) == DSP54_BRIDGE_REQUESTS_OK);
    edges = dsp54_bridge_requests_sample(&state, all);
    CHECK(edges.int1 == DSP54_REQUEST_EDGE_DEFINITE);
    CHECK(edges.int2 == DSP54_REQUEST_EDGE_NONE);
    CHECK(edges.vec24 == DSP54_REQUEST_EDGE_DEFINITE);
}

/* Clock one 32-word block through the production RX source and report the
 * last consumed word's provenance tag. Scan windows tag 'P'; live air tags
 * the scheduled burst letter. */

static void mailbox_history_sample(Dsp54BridgeCtx *ctx)
{
    dsp54_bridge_activate_ctx(ctx);
    cmdlevel_eval();
}

static void test_mailbox_notification_lifecycle(const ModelProfile *model)
{
    Dct3Machine first, second;
    Dsp54BridgeCtx *a, *b;
    DspHostServices services;
    uint8_t *snapshot = NULL;
    size_t size;

    setenv("DSP54_COSIM", "1", 1);
    machine_init(&first, model);
    mad2_dsp_c54x_ensure_init(&first.mad2);
    machine_init(&second, model);
    mad2_dsp_c54x_ensure_init(&second.mad2);
    a = first.mad2.dsp_backend;
    b = second.mad2.dsp_backend;
    CHECK(a && a->dsp && b && b->dsp);
    if (!a || !a->dsp || !b || !b->dsp)
        goto done;
    a->dsp_run = b->dsp_run = 1;
    a->tick_svc = machine_dsp_tick_services(&first);
    b->tick_svc = machine_dsp_tick_services(&second);

    /* The two machines keep independent latches and queue contents. */
    dsp54_bridge_activate_ctx(a);
    c54x_port_write(a, 0x01u, 0x0409u);
    dsp54_hpi_write(a->dsp, 0x000100A4u, 0x0010u);
    c54x_port_write(a, 0x01u, 0x0002u);
    mailbox_history_sample(a);
    c54x_port_write(a, 0x01u, 0x0002u);
    mailbox_history_sample(a);
    dsp54_bridge_activate_ctx(b);
    dsp54_hpi_write(b->dsp, 0x000100A4u, 0x0030u);
    c54x_port_write(b, 0x01u, 0x0002u);
    mailbox_history_sample(b);
    CHECK(!(c54x_port_read(b, 0x01u) & 0x0002u));
    mailbox_history_sample(a);
    CHECK(!(c54x_port_read(a, 0x01u) & 0x0002u));

    dsp54_hpi_write(a->dsp, 0x000100A4u, 0x0014u);
    mailbox_history_sample(a);
    CHECK(!(c54x_port_read(a, 0x01u) & 0x0002u));
    mad2_write(&first, 0u, 0x20008u, 1, 2u);
    CHECK(c54x_port_read(a, 0x01u) & 0x0002u);
    c54x_port_write(a, 0x01u, 0x0002u);
    mailbox_history_sample(a);
    dsp54_hpi_write(a->dsp, DSP54_HPI_PA1, 0x9623u);
    dsp54_bridge_requests_assert(a, (Dsp54MachineStamp){0}, 0x0008u);
    c54x_port_write(a, 0x02u, 0xFFFFu);
    services = machine_dsp_services(&first);
    size = mad2_dsp_c54x.snapshot_size(a);
    CHECK(size > 0u);
    snapshot = size ? malloc(size) : NULL;
    CHECK(snapshot != NULL);
    if (!snapshot)
        goto done;
    CHECK(mad2_dsp_c54x.snapshot_save(a, snapshot, size) == 0);
    c54x_port_write(a, 0x01u, 0x0008u);
    dsp54_hpi_write(a->dsp, DSP54_HPI_PA1, 0x1234u);

    /* Work after the save cannot manufacture a post after loading it. */
    dsp54_hpi_write(a->dsp, 0x000100A4u, 0x0018u);
    mailbox_history_sample(a);
    CHECK(!(c54x_port_read(a, 0x01u) & 0x0002u));
    mad2_write(&first, 0u, 0x20008u, 1, 2u);
    CHECK(c54x_port_read(a, 0x01u) & 0x0002u);
    uint32_t current_version, old_version = 47u;
    memcpy(&current_version, snapshot + 8, sizeof current_version);
    CHECK(current_version > old_version);
    memcpy(snapshot + 8, &old_version, sizeof old_version);
    CHECK(mad2_dsp_c54x.snapshot_load(a, snapshot, size, &services) != 0);
    CHECK(dsp54_hpi_read(a->dsp, DSP54_HPI_PA1) == 0x1234u);
    CHECK(c54x_port_read(a, 0x01u) & 0x0002u);
    memcpy(snapshot + 8, &current_version, sizeof current_version);
    CHECK(mad2_dsp_c54x.snapshot_load(a, snapshot, size, &services) == 0);
    CHECK(c54x_port_read(a, 0x01u) == 0x0008u);
    CHECK(dsp54_hpi_read(a->dsp, DSP54_HPI_PA1) == 0x9623u);
    mailbox_history_sample(a);
    CHECK(!(c54x_port_read(a, 0x01u) & 0x0002u));
    dsp54_hpi_write(a->dsp, 0x000100A4u, 0x0018u);
    mailbox_history_sample(a);
    CHECK(!(c54x_port_read(a, 0x01u) & 0x0002u));
    mad2_write(&first, 0u, 0x20008u, 1, 2u);
    CHECK(c54x_port_read(a, 0x01u) & 0x0002u);

    /* A DSP reset leaves the external handshake in its current polarity. */
    uint16_t retained = c54x_port_read(a, 0x01u);
    CHECK(retained == 0x000au);
    DspTickServices ticks = machine_dsp_tick_services(&first);
    c54x_backend_warm_reset(a, &ticks, (Dsp54MachineStamp){0}, 0xFF80u);
    a->dsp_run = 1;
    mailbox_history_sample(b);
    CHECK(!(c54x_port_read(b, 0x01u) & 0x0002u));
    mailbox_history_sample(a);
    CHECK(c54x_port_read(a, 0x01u) == retained);
    CHECK(c54x_port_read(a, 0x02u) == 0x3fffu);
    c54x_port_write(a, 1u, 2u);
    CHECK(c54x_port_read(a, 1u) == 8u);
    CHECK((first.mad2.fiq_pending & 3u) == 3u);

done:
    free(snapshot);
    mad2_dsp_backend_destroy(&first.mad2, mad2_active_dsp(&first.mad2));
    mad2_dsp_backend_destroy(&second.mad2, mad2_active_dsp(&second.mad2));
}

int dsp54_bridge_rom6_request_contract_tests(void)
{
    test_accessory_deadlines();
    test_port_deadlines();
    test_accif_full_duplex_word();
    test_accif_wired();
    test_accif_control();
    test_accif_infrared();
    test_fbus_cable_word_timing();
    test_mu4_after_service_cable();
    test_mu4_fbus_serial_ack();
    test_mu4_fbus_powerup();
    test_mu4_fbus_registration();
    test_mailbox_notification_lifecycle(&model_5110);
    test_rom6_request_source_rejection();
    test_rom6_request_bridge_paths();
    test_rom6_request_concrete_oracle();
    test_rom6_native_interrupt_router();
    test_rom6_request_sampler_contract();
    return failures;
}
