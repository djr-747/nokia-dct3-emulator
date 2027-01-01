/* RTE-2HJ handset at MBUS node 34. Zero at reset. All queued data and
 * parser state belong to one wire, including across a machine snapshot. */
#ifndef HW_MBUS_RTE2HJ_H
#define HW_MBUS_RTE2HJ_H

#include "lib/gsm_sim/gsm_sim.h"
#include <stdbool.h>
#include <stdint.h>

enum {
    RTE2HJ_OFF, RTE2HJ_DISCOVERY, RTE2HJ_ATTACHED,
    RTE2HJ_QUEUE = 8, RTE2HJ_FRAGMENT = 122, RTE2HJ_EDGES = 32,
    RTE2HJ_PACKET = 8 + 5 + RTE2HJ_FRAGMENT, RTE2HJ_INCOMING = 544,
};

typedef struct {
    uint8_t data[RTE2HJ_PACKET];
    uint8_t size;
} Rte2hjPacket;

typedef struct {
    SimCard card;
    uint8_t command[RTE2HJ_FRAGMENT + 120], response[1 + SIM_RESPONSE_MAX];
    uint8_t offset, p3, remaining;
    char imsi[16];
    uint8_t mnc_digits;
    bool present, announced, selected, monitoring;
    uint64_t insert_cyc; /* End of the open contact interval during a swap. */
    uint32_t apdus, errors;
} Rte2hjReader;

/* Contacts awaiting a quiet wire are independent of the reply queue.
 * Keep a final switch level as well so that a full queue cannot leave
 * a released key pressed. */
typedef struct {
    uint32_t held, queued;
    uint8_t edge[RTE2HJ_EDGES], first, count, transaction;
    uint32_t reports, overflows;
} Rte2hjInput;

typedef struct {
    Rte2hjReader reader;
    Rte2hjInput input;
    uint64_t next, last_rx;
    uint8_t in[RTE2HJ_INCOMING];
    uint16_t used, display_len;
    Rte2hjPacket out[RTE2HJ_QUEUE];
    uint8_t head, count, pos, seq, phase, last_seq, have_seq;
    uint8_t setting, level, configured, key_times[3];
    uint8_t key_light; /* AH89 keypad PWM target, in percent. */
    bool service_tap; /* An attached client drains the host ring independently. */
    bool powered; /* An MCU-only reset leaves the handset running. */
    uint32_t received, sent, bad, duplicates, dropped, displays, collisions;
} Rte2hjState;

/* The radio always rediscovers its peer. Only a handset power cycle
 * also produces a new controller startup report. */
typedef struct {
    SimCard card;
    bool present, lifted, powered;
    uint64_t insert_after;
} Rte2hjRetained;

struct MbusState;
bool rte2hj_snapshot_valid(const Rte2hjState *hs);
void rte2hj_save(const Rte2hjState *hs, Rte2hjRetained *save, uint64_t now, bool keep_power);
void rte2hj_restore(struct MbusState *bus, const Rte2hjRetained *save);
bool rte2hj_card_present(struct MbusState *bus, uint64_t now, bool present);
bool rte2hj_key(struct MbusState *bus, uint64_t now, unsigned row, unsigned col, bool down);
void rte2hj_set_hook(struct MbusState *bus, uint64_t now, bool lifted);
bool rte2hj_lifted(const Rte2hjState *hs);

/* Run after mbus_tick on the UART deadline. Returns true for a new FIFO
 * byte. A complete new display message is in in[6..6+display_len) until
 * the next call. A caller must consume it during this event. */
bool rte2hj_tick(struct MbusState *bus, uint64_t now, uint8_t *fiq_pending, bool shifted);

#endif
