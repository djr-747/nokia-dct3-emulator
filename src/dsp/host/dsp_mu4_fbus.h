#ifndef DSP_MU4_FBUS_H
#define DSP_MU4_FBUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    MU4_FBUS_REQUEST_SIZE = 13,
    MU4_FBUS_APP_MAX = 79,
    MU4_FBUS_APP_FRAME_MAX = 10 + MU4_FBUS_APP_MAX,
    MU4_FBUS_ACK_SIZE = 8,
    MU4_FBUS_ACK_WORDS = MU4_FBUS_ACK_SIZE / 2 + 1,
    MU4_FBUS_REQUEST_WORDS = (MU4_FBUS_REQUEST_SIZE + 1) / 2 + 1,
    MU4_FBUS_POWERUP_SIZE = 12,
    MU4_FBUS_POWERUP_WORDS = MU4_FBUS_POWERUP_SIZE / 2 + 1,
    MU4_FBUS_REGISTRATION_SIZE = 9,
    MU4_FBUS_REGISTRATION_WORDS = (MU4_FBUS_REGISTRATION_SIZE + 1) / 2 + 1,
    MU4_FBUS_KEY_SIZE = 15,
    MU4_FBUS_KEY_WORDS = (MU4_FBUS_KEY_SIZE + 1) / 2 + 1,
    MU4_KEY_CAPACITY = 16,
    /* Estimated delays from board reset. These lie in the verified stock
     * receive window. Hardware POR and retry times remain unmeasured. */
    MU4_REGISTRATION_RTC = 12000000,
    MU4_POWERUP_RTC = 13000000,
    MU4_REGISTRATION_RETRY_RTC = 13000000,
    MU4_FBUS_KEY_RETRY_RTC = 13000000,
};

typedef struct Mu4FbusKeys {
    uint64_t due;
    uint8_t raw[MU4_KEY_CAPACITY];
    uint8_t down[MU4_KEY_CAPACITY];
    uint8_t head;
    uint8_t count;
    uint8_t edge;
    uint8_t next_word;
} Mu4FbusKeys;

static inline bool mu4_fbus_queue_key(Mu4FbusKeys *keys, uint64_t due, uint8_t raw, bool down)
{
    if (keys->count == MU4_KEY_CAPACITY)
        return false;
    const unsigned tail = (keys->head + keys->count) % MU4_KEY_CAPACITY;
    keys->raw[tail] = raw;
    keys->down[tail] = down;
    if (!keys->count++)
        keys->due = due;
    return true;
}

static inline void mu4_fbus_key_acked(Mu4FbusKeys *keys, uint64_t next_due)
{
    keys->head = (keys->head + 1u) % MU4_KEY_CAPACITY;
    --keys->count;
    ++keys->edge;
    keys->next_word = 0;
    keys->due = next_due;
}

static inline bool mu4_fbus_keys_valid(const Mu4FbusKeys *keys)
{
    return keys->head < MU4_KEY_CAPACITY && keys->count <= MU4_KEY_CAPACITY &&
           keys->next_word <= MU4_FBUS_KEY_WORDS && (keys->count || !keys->next_word);
}

/* NPM-5 can set bit 7 of the ACK sequence after another FBUS peer
 * transmits. The key was delivered: retrying it holds the edge down.
 * Keep the type and all reserved bits for the caller's exact match. */
static inline uint16_t mu4_fbus_ack_id(uint16_t type_sequence)
{
    return type_sequence & 0xff7fu;
}

static inline bool mu4_fbus_key_ack(const uint8_t *frame, size_t length, uint8_t sequence)
{
    return length == MU4_FBUS_ACK_SIZE && frame[0] == 0x1e && frame[1] == 0x28 &&
           frame[2] == 0 && frame[3] == 0x7f && frame[4] == 0 && frame[5] == 2 &&
           frame[6] == 0 && mu4_fbus_ack_id(frame[7]) == (sequence & 7u);
}

enum {
    MU4_STARTUP_POWERUP,
    MU4_STARTUP_REGISTRATION,
};

static const uint8_t mu4_fbus_registration[MU4_FBUS_REGISTRATION_SIZE] = {
    0x1e, 0x00, 0x28, 0xd0, 0x00, 0x03, 0x04, 0x01, 0x60,
};

/* Captured MU4 POWER_UP_IND body and even/odd wire checksums. */
static const uint8_t mu4_fbus_powerup[MU4_FBUS_POWERUP_SIZE] = {
    0x1e, 0x00, 0x28, 0x00, 0x00, 0x06, 0xd2, 0x42, 0x00, 0x06, 0x01, 0x41,
};

static inline uint16_t mu4_fbus_powerup_word(unsigned word)
{
    if (word == MU4_FBUS_POWERUP_WORDS - 1u)
        return 0xe503u;
    return (uint16_t)((mu4_fbus_powerup[2u * word] << 8) |
                      mu4_fbus_powerup[2u * word + 1u]);
}

static inline uint16_t mu4_fbus_registration_word(unsigned word)
{
    if (word == MU4_FBUS_REGISTRATION_WORDS - 1u)
        return 0x52d2u;
    return (uint16_t)((mu4_fbus_registration[2u * word] << 8) |
        (2u * word + 1u < MU4_FBUS_REGISTRATION_SIZE
            ? mu4_fbus_registration[2u * word + 1u] : 0));
}

/* The CMT's MU4 indication handler reads the edge at byte 10 and the
 * raw key at byte 12. The two FBUS link fields follow the indication. */
static inline void mu4_fbus_key(uint8_t frame[MU4_FBUS_KEY_SIZE],
                               uint8_t raw, bool down, uint8_t sequence)
{
    const uint8_t indication[] = {
        0x1e, 0, 0x28, 0, 0, 9, 0xd2, 0x42, 0, 1,
        down, 0, raw, 1, (uint8_t)(0x40u | (sequence & 7u)),
    };
    for (size_t i = 0; i < sizeof indication; ++i)
        frame[i] = indication[i];
}

/* Body of the CMT's D0/05 reply, followed by MU4's link ACK. */
static inline bool mu4_fbus_registration_ack(const uint8_t *frame, size_t length,
                                            uint8_t ack[MU4_FBUS_ACK_SIZE])
{
    if (length != MU4_FBUS_REGISTRATION_SIZE ||
        frame[0] != 0x1eu || frame[1] != 0x28u || frame[2] != 0 ||
        frame[3] != 0xd0u || frame[4] != 0 || frame[5] != 3u ||
        frame[6] != 5u || frame[7] != 1u || (frame[8] & 0xf8u) != 0x40u)
        return false;
    const uint8_t reply[] = {0x1e, 0, 0x28, 0x7f, 0, 2, 0xd0, frame[8] & 7u};
    for (size_t i = 0; i < sizeof reply; ++i)
        ack[i] = reply[i];
    return true;
}

/* A complete single-fragment data frame to endpoint 28. The two routing
 * bytes inside its body belong to the application, not the serial link.
 * On the wire, AccIF also checks the even/odd XOR before dispatch. */
static inline bool mu4_fbus_data_frame(const uint8_t *frame, size_t length)
{
    return length >= 12u && length - 6u == (((size_t)frame[4] << 8) | frame[5]) &&
           frame[0] == 0x1eu && frame[1] == 0x28u && !frame[2] && !frame[3] &&
           frame[length - 2u] == 1u && (frame[length - 1u] & 0xf8u) == 0x40u;
}

static inline size_t mu4_fbus_application_request(const uint8_t *frame, size_t length)
{
    if (!mu4_fbus_data_frame(frame, length) || frame[6] != 0x42u || frame[7] != 0xd2u)
        return 0;
    return length - 10u;
}

/* U101 appends the next name length after each track number. On a full
 * page the fourth length is an unused stack word. NPM-5 consumes at most
 * three entries. Identify that trailing slot by walking the actual lengths
 * so a wide word inside a field still fails the octet check. */
static inline bool mu4_fbus_list_padding(const uint16_t *payload, size_t words)
{
    if (words < 8u || payload[1] != 0x65u || payload[2] != 1u ||
        payload[3] != 6u || payload[5] < 3u)
        return false;
    size_t offset = 7u;
    for (unsigned track = 0; track < 3u; ++track) {
        if (offset >= words || !payload[offset])
            return false;
        offset += 2u + payload[offset]; /* length, name, track number */
    }
    return offset + 1u == words;
}

/* NPM-5 serializes its requests. R060/R061 echo the transaction and
 * use command + 0x28 for the reply. Status packets with full 16-bit
 * fields have a separate layout. */
static inline size_t mu4_fbus_copy_octets(bool have_request, uint8_t transaction,
                                          uint8_t command, const uint16_t *payload,
                                          size_t words, uint8_t response[MU4_FBUS_APP_MAX])
{
    if (words < 2u || words > MU4_FBUS_APP_MAX)
        return 0;
    /* Track metadata is unsolicited. It may arrive during a command. */
    const bool metadata = !payload[0] && payload[1] == 0x03u;
    if (!metadata && (!have_request || payload[0] != transaction ||
                      payload[1] != (unsigned)command + 0x28u))
        return 0;
    for (size_t i = 0; i < words; ++i) {
        if (payload[i] > UINT8_MAX &&
            !(i + 1u == words && mu4_fbus_list_padding(payload, words)))
            return 0;
        response[i] = (uint8_t)payload[i];
    }
    return words;
}

/* ACK the observed self-test exchange at the FBUS boundary. */
static inline bool mu4_fbus_request_ack(const uint8_t *frame, size_t length,
                                       uint8_t ack[MU4_FBUS_ACK_SIZE])
{
    if (mu4_fbus_application_request(frame, length) != 3u ||
        frame[9] != 0x47u || frame[10] != 0x02u)
        return false;

    ack[0] = frame[0];
    ack[1] = frame[2];
    ack[2] = frame[1];
    ack[3] = 0x7fu;
    ack[4] = 0;
    ack[5] = 2;
    ack[6] = frame[3];
    ack[7] = frame[12] & 7u;
    return true;
}

static inline uint32_t mu4_fbus_word_clocks(uint32_t baud, uint64_t hz)
{
    return (uint32_t)((20u * hz + baud - 1u) / baud);
}

#endif
