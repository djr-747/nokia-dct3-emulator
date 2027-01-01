#ifndef DCT3_HOST_V110_H
#define DCT3_HOST_V110_H

#include <stdbool.h>
#include <stdint.h>

/* Single-slot transparent 9.6 kbit/s over the 12 kbit/s radio interface.
 * Each 20 ms group has four modified V.110 frames. All arrays use one
 * byte per bit, in time order. Zero the state for each new assignment. */
enum {
    V110_AIR_BITS = 240,
    V110_USER_BITS = 192,
    V110_MAX_BYTES = (V110_USER_BITS + 9) / 10,
};

typedef struct V110Peer {
    bool aligned;
    bool paused;
    uint8_t sync_left;
} V110Peer;

bool v110_receive(V110Peer *peer, const uint8_t air[V110_AIR_BITS],
                  uint8_t data[V110_USER_BITS]);
bool v110_ready(const V110Peer *peer);
void v110_send(V110Peer *peer, const uint8_t data[V110_USER_BITS],
               uint8_t air[V110_AIR_BITS]);

/* The asynchronous interface streams through the frame boundaries. */
typedef struct V110Async {
    uint16_t tx;
    uint8_t tx_left;
    uint8_t rx;
    uint8_t rx_count;
} V110Async;

unsigned v110_async_read(V110Async *line, const uint8_t data[V110_USER_BITS],
                         uint8_t bytes[V110_MAX_BYTES]);
unsigned v110_async_capacity(const V110Async *line);
unsigned v110_async_write(V110Async *line, const uint8_t *bytes, unsigned length,
                          uint8_t data[V110_USER_BITS]);

#endif
