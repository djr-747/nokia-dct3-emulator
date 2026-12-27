/* Asset-free checks of the controller socket, the NPM-5 contacts and FBUS. */
#include "dsp/c54x/dsp54_accif.h"
#include "dsp/c54x/mu4/board.h"
#include "dsp/c54x/mu4/nand.h"
#include "models/5510/mu4.h"
#include "host/stereo_wave.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

enum { RTC_HZ = 13000000, MS = RTC_HZ / 1000 };
static const uint8_t page[MU4_NAND_RECORD_SIZE] = {0};

static void plugs(Dsp54Mu4Controller *c, unsigned mask)
{
    for (unsigned i = 0; i < 3; ++i) {
        bool inserted = mask & (1u << i), actual = !inserted;
        assert(dsp54_mu4_controller_set_jack(c, (Mu4Jack)i, inserted));
        assert(mu4_board_jack(c->board, (Mu4Jack)i, &actual) && actual == inserted);
    }
}

static void valid(const Dsp54Mu4Controller *c)
{
    assert(c->count == 4u + (c->reply[2] + 1u) / 2u);
    uint16_t checksum = 0;
    for (unsigned i = 0; i < c->count; ++i)
        checksum ^= c->reply[i];
    assert(!checksum);
}

static void status(const Dsp54Mu4Controller *c, unsigned mask, uint16_t command, unsigned mode)
{
    valid(c);
    assert(c->count == 11 && c->reply[2] == 14 && c->reply[3] == 0xd242);
    assert(c->reply[4] == command && c->reply[5] == 0x100 + mode);
    assert(c->reply[6] == (((mask & 1) << 8) | ((mask >> 1) & 1)));
    assert(c->reply[7] == ((mask & 4) << 6)); /* line-in, no USB */
    assert(c->reply[8] == 0x0708); /* unplugging never changes media */
}

static void select_input(Mu4Board *board, uint64_t now, uint8_t command, uint8_t arg,
                         Mu4Input input)
{
    const uint8_t request[] = {1, command, arg};
    assert(mu4_board_submit(board, now, request, sizeof request));
    assert(mu4_board_input(board) == input);
}

static void test_hle(void)
{
    /* TI boot table containing IDLE 1. No U101 application to answer
     * controller-local queries or produce spurious plug reports. */
    const uint8_t idle[] = {
        8, 0xaa, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x10, 0,
        0, 1, 0, 0, 0x10, 0, 0xf4, 0xe1, 0, 0,
    };
    Mu4Board *b = mu4_board_create(idle, sizeof idle, page, sizeof page, RTC_HZ);
    assert(b && !mu4_board_has_u301(b));
    Dsp54Mu4Controller c;
    dsp54_mu4_controller_bind(&c, b);
    assert(!mu4_board_key(b, 17, true));
    assert(!mu4_board_set_jack(b, (Mu4Jack)3, true));
    assert(mu4_board_update_media_status(b, (Mu4MediaStatus){1, {7, 8}}));
    plugs(&c, 7);
    assert(!dsp54_mu4_controller_jack_pending(&c));
    c.ready = true;
    uint64_t now = MS;
    for (int mask = 7; mask >= 0; --mask) {
        plugs(&c, mask);
        assert(dsp54_mu4_controller_jack_pending(&c));
        dsp54_mu4_controller_service(&c, now);
        assert(!c.count && mu4_board_pins(b)->jack_due == now + 30 * MS);
        now += 30 * MS;
        plugs(&c, mask); /* no change, so do not extend the delay */
        dsp54_mu4_controller_service(&c, now - 1);
        assert(!c.count);
        dsp54_mu4_controller_service(&c, now);
        status(&c, mask, 2, 2);
        assert(!dsp54_mu4_controller_jack_pending(&c));
        c.count = 0;
        dsp54_mu4_controller_service(&c, now);
        assert(!c.count);
    }
    /* A bouncing plug changes the electrical path immediately, but a
     * contact that reopens before the scan completes produces no frame. */
    plugs(&c, 2);
    dsp54_mu4_controller_service(&c, now);
    assert(mu4_board_stereo_inserted(b) && !c.count);
    plugs(&c, 0);
    dsp54_mu4_controller_service(&c, now + MS);
    now += 30 * MS;
    dsp54_mu4_controller_service(&c, now);
    assert(!c.count && !dsp54_mu4_controller_jack_pending(&c));
    /* Also exercise direct physical edges between serial polls. The
     * first insertion must not advance the second one's deadline. */
    mu4_board_set_stereo(b, true);
    dsp54_mu4_controller_service(&c, now);
    mu4_board_set_stereo(b, false);
    mu4_board_set_stereo(b, true);
    now += 30 * MS;
    dsp54_mu4_controller_service(&c, now);
    assert(!c.count && mu4_board_pins(b)->jack_due == now + 30 * MS);
    mu4_board_set_stereo(b, false);
    const uint8_t mode[] = {5, 0x2b, 1};
    assert(mu4_board_submit(b, now, mode, sizeof mode));
    dsp54_mu4_controller_service(&c, now);
    valid(&c);
    assert(c.reply[4] == 0x0553 && c.reply[5] == 0x0101);
    c.count = 0;
    plugs(&c, 1);
    const uint8_t query[] = {6, 0x2a};
    assert(mu4_board_submit(b, now, query, sizeof query));
    dsp54_mu4_controller_service(&c, now);
    status(&c, 0, 0x0652, 1); /* last stable contacts */
    /* A key takes the reserved sequence before this reply goes on
     * the wire. The next plug change must wait without losing an edge. */
    Mu4FbusKeys keys = {0};
    unsigned sequence = dsp54_mu4_key_sequence(&c, &keys);
    dsp54_mu4_key_started(&c, sequence);
    status(&c, 0, 0x0652, 1);
    assert((c.reply[9] & 7) == ((sequence + 1) & 7));
    plugs(&c, 5);
    dsp54_mu4_controller_service(&c, now + MS);
    status(&c, 0, 0x0652, 1);
    assert(dsp54_mu4_controller_jack_pending(&c));
    c.count = 0;
    dsp54_mu4_controller_service(&c, now + 30 * MS);
    assert(!c.count);
    dsp54_mu4_controller_service(&c, now + 31 * MS);
    status(&c, 5, 2, 1);
    /* The cable is present, but mode 1 with no matching media status
     * left the phone selected. Only AUDIO_MSG can change the switch. */
    assert(mu4_board_input(b) == MU4_PHONE);
    select_input(b, now, 0x39, 0, MU4_LINE);
    select_input(b, now, 0x3a, 0, MU4_DISCONNECTED);
    select_input(b, now, 0x40, 0, MU4_LINE);
    select_input(b, now, 0x2b, 0, MU4_PHONE);
    assert(mu4_board_update_media_status(b, (Mu4MediaStatus){1, {1, 0}}));
    select_input(b, now, 0x2b, 1, MU4_FM);
    select_input(b, now, 0x42, 0, MU4_LINE);
    select_input(b, now, 0x2b, 2, MU4_DISCONNECTED);
    /* The idle DSP cannot drain the eight queued requests. */
    const uint8_t busy[] = {2, 0x39, 0};
    assert(!mu4_board_submit(b, now, busy, sizeof busy));
    assert(mu4_board_input(b) == MU4_DISCONNECTED);
    mu4_board_destroy(b);
}

/* An echo program stands in for the UART sender. Exercise power-on
 * and PA2 over the same shifter as the baseband ROM. */
static void test_receiver_startup(Mu4Board *board, uint64_t now)
{
    const uint32_t baud = 115200;
    Dsp54AccessoryPort port = {0};
    dsp54_mu4_controller_bind(&port.controller, board);
    dsp54_accessory_power_on(&port, baud);
    dsp54_accessory_set_mask(&port, 0xffff);
    assert(!port.link.powerup_due); /* U301 owns the registration */

    uint8_t frame[2 * MU4_FBUS_REGISTRATION_WORDS];
    for (unsigned i = 0; i < MU4_FBUS_REGISTRATION_WORDS; ++i) {
        const uint16_t word = mu4_fbus_registration_word(i);
        frame[2 * i] = word >> 8;
        frame[2 * i + 1] = (uint8_t)word;
    }
    /* A frame sent while the receiver is off cannot hold RX full
     * after the baseband clears requests and starts the receiver. */
    assert(mu4_board_receive(board, now, frame, sizeof frame));
    now += 3 * MS;
    assert(!dsp54_accessory_service(&port, baud, now, 0));
    assert(!port.serial.rx_due && !port.serial.rx_full && !port.controller.count);
    dsp54_accessory_ack_rx(&port, baud, now);
    dsp54_accessory_set_mask(&port, 0xfdff);
    assert(dsp54_accessory_deadline(&port) > now);

    /* Now the retry must arrive intact. Masking the IRQ during the
     * transfer does not turn the already running receiver off. */
    assert(mu4_board_receive(board, now, frame, sizeof frame));
    now += 3 * MS;
    assert(!dsp54_accessory_service(&port, baud, now, 0));
    assert(port.serial.rx_due);
    dsp54_accessory_set_mask(&port, 0xffff);
    for (unsigned i = 0; i < MU4_FBUS_REGISTRATION_WORDS; ++i) {
        now += 2257; /* two 8N1 bytes at 115200 baud, 13 MHz RTC */
        assert(dsp54_accessory_service(&port, baud, now, 0) == DSP54_ACCIF_P1_RX);
        uint16_t value = 0;
        assert(dsp54_accessory_read(&port, baud, &value));
        assert(value == mu4_fbus_registration_word(i));
        dsp54_accessory_ack_rx(&port, baud, now);
    }
    assert(!port.serial.rx_due && !port.controller.count);
}

static void test_contact_map(void)
{
    /* Each raw key closes one contact. P1.1 is outside the matrix. */
    uint8_t rows[8] = {0};
    for (unsigned key = 1; key <= MU4_KEY_CONTACTS; ++key) {
        unsigned col = mu4_npm5.key[key].column;
        unsigned mask = mu4_npm5.key[key].row_mask;
        assert(col < 8 && mask && !(mask & (mask - 1)));
        assert(!(rows[col] & mask));
        rows[col] |= mask;
    }
    for (unsigned col = 0; col < 8; ++col)
        assert(rows[col] == 0xfd);
}

static void test_firmware(void)
{
    /* A little test program, independent of the controller dump. Echo
     * the UART, replacing FF and FE with the actual P2 and P1 levels. */
    static const uint16_t program[] = {
        0x40b2, 0x5a80, 0x0120, /* stop watchdog */
        0x40f2, 0x00c0, 4,      /* ME1 */
        0x40f2, 68, 0x74,       /* UBR0 */
        0x40f2, 0x30, 0x71,     /* U0TCTL */
        0x40f2, 0x10, 0x70,     /* U0CTL */
        0x40f2, 4, 0x32,        /* P5DIR */
        0x40f2, 4, 0x31,        /* drive column 2 */
        0xb0f2, 0x40, 2, 0x27fc, /* poll URXIFG0 */
        0x4254, 0x76,           /* MOV.B &U0RXBUF, R4 */
        0x9074, 0xff, 0x2002, 0x4254, 0x28,
        0x9074, 0xfe, 0x2002, 0x4254, 0x20,
        0x44c2, 0x77, 0x3fed,   /* MOV.B R4, &U0TXBUF then repeat */
    };
    uint8_t rom[MU4_U301_BYTES] = {0};
    for (size_t i = 0; i < sizeof program / sizeof *program; ++i) {
        rom[2*i] = (uint8_t)program[i];
        rom[2*i+1] = program[i] >> 8;
    }
    Mu4Firmware fw = {.u301 = rom, .u301_size = sizeof rom};
    assert(!mu4_board_create_profile(&mu4_npm5, &fw, page, sizeof page, RTC_HZ));
    rom[sizeof rom - 1] = 0xc0;
    assert(!mu4_board_create_profile(NULL, &fw, page, sizeof page, RTC_HZ));
    --fw.u301_size;
    assert(!mu4_board_create_profile(&mu4_npm5, &fw, page, sizeof page, RTC_HZ));
    ++fw.u301_size;
    Mu4Board *b = mu4_board_create_profile(&mu4_npm5, &fw, page, sizeof page, RTC_HZ);
    assert(b && mu4_board_has_u301(b));
    memset(rom, 0, sizeof rom);
    assert(mu4_board_advance(b, MS)); /* board owns the program */
    assert(!mu4_board_key(b, 0, true) && !mu4_board_key(b, 57, false));
    Dsp54Mu4Controller c;
    dsp54_mu4_controller_bind(&c, b);
    c.ready = true;
    assert(mu4_board_key(b, 16, true)); /* another column */
    for (unsigned i = 0; i < 8; ++i) {
        uint64_t rtc = (1 + i * 2) * MS;
        plugs(&c, i);
        assert(!dsp54_mu4_controller_jack_pending(&c));
        assert(mu4_board_key(b, 17, i & 1));
        uint8_t p2 = 0x80 | ((i & 1) << 3) | (i >> 1);
        uint8_t p1 = (i & 1) ? 0x20 : 0;
        const uint8_t poll[] = {0x1e, 0, 0x28, 0, 0, 2, 0xff, 0xfe, 0x36 ^ p2, 2 ^ p1};
        assert(!mu4_board_submit(b, rtc, poll, sizeof poll));
        assert(mu4_board_receive(b, rtc, poll, sizeof poll));
        assert(mu4_board_advance(b, rtc + MS / 2));
        dsp54_mu4_controller_service(&c, rtc + MS / 2);
        assert(!c.count);
        assert(mu4_board_advance(b, rtc + 2 * MS));
        dsp54_mu4_controller_service(&c, rtc + 2 * MS);
        valid(&c);
        assert(c.count == 5 && c.reply[3] == ((p2 << 8) | p1));
        c.count = 0;
    }
    Mu4U301Status s;
    assert(mu4_board_u301_status(b, &s));
    assert(s.tx_bytes == 80 && s.rx_bytes == 80 && !s.overruns && !s.failed);
    assert(s.instructions && !s.resets && !s.released);
    test_receiver_startup(b, 17 * MS);
    mu4_board_destroy(b);
}

static void test_line_source(void)
{
    /* One padded unknown RIFF chunk and two unequal stereo pairs. */
    uint8_t bytes[] = {
        'R','I','F','F',54,0,0,0, 'W','A','V','E',
        'J','U','N','K',1,0,0,0, 0xfe,0,
        'f','m','t',' ',16,0,0,0, 1,0,2,0, 0x44,0xac,0,0,
        0x10,0xb1,2,0, 4,0,16,0, 'd','a','t','a',8,0,0,0,
        0,0x80,0xff,0x7f, 0x34,0x12,0xff,0xff,
    };
    StereoWave wave = {0};
    const unsigned hz = MU4_AUDIO_SAMPLE_HZ;
    assert(stereo_wave_open(&wave, bytes, sizeof bytes, hz));
    int16_t pair[2];
    stereo_wave_next(&wave, pair);
    assert(pair[0] == INT16_MIN && pair[1] == INT16_MAX);
    assert(!stereo_wave_open(&wave, bytes, sizeof bytes, hz + 1));
    assert(!stereo_wave_open(&wave, bytes, sizeof bytes - 1, hz));
    bytes[50] = 6;
    assert(!stereo_wave_open(&wave, bytes, sizeof bytes, hz));
    bytes[50] = 8;
    memset(bytes + 16, 0xff, 4);
    assert(!stereo_wave_open(&wave, bytes, sizeof bytes, hz));
    /* Invalid replacement leaves the source and its position alone. */
    stereo_wave_next(&wave, pair);
    assert(pair[0] == 0x1234 && pair[1] == -1);
    stereo_wave_next(&wave, pair);
    assert(pair[0] == INT16_MIN && pair[1] == INT16_MAX);
    assert(wave.frames == 3);
}

static void test_sequential_read(void)
{
    Mu4Nand n = {0};
    const uint8_t image[MU4_NAND_RECORD_SIZE * 2] = {
        [0] = 31, [4] = 0x5a, [MU4_NAND_RECORD_SIZE] = 32,
        [MU4_NAND_RECORD_SIZE + 4] = 0xa5
    };
    assert(mu4_nand_load(&n, image, sizeof image));
    mu4_nand_write(&n, 1, 0);
    mu4_nand_write(&n, 2, 0);
    mu4_nand_write(&n, 2, 30);
    mu4_nand_write(&n, 2, 0);
    mu4_nand_write(&n, 2, 0);
    for (unsigned i = 0; i < MU4_NAND_PAGE_SIZE; ++i)
        assert(mu4_nand_read(&n) == 0xff);
    assert(mu4_nand_read(&n) == 0x5a);
    for (unsigned i = 1; i < MU4_NAND_PAGE_SIZE; ++i)
        assert(!mu4_nand_read(&n));
    assert(mu4_nand_read(&n) == 0xff && n.row == 31 && !n.failed);
    mu4_nand_destroy(&n);
}

int main(void)
{
    test_hle();
    test_contact_map();
    test_firmware();
    test_sequential_read();
    test_line_source();
    puts("MU4 controller, scanned keys, all eight plug states and NAND read boundary passed");
}
