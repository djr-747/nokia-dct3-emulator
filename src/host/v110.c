#include "host/v110.h"

#include <string.h>

/* TS 44.021 figure 5. In each 60-bit frame, six data bits precede
 * each S or X bit. The four E bits between the two halves stay high
 * on these asynchronous and fax bearers. */
static unsigned row_start(unsigned row)
{
    return 60u * (row / 8u) + 7u * (row % 8u) + (row % 8u >= 4u ? 4u : 0u);
}

bool v110_receive(V110Peer *peer, const uint8_t air[V110_AIR_BITS],
                  uint8_t data[V110_USER_BITS])
{
    unsigned off = 0, marks = 0, x_off = 0;
    for (unsigned row = 0; row < 32u; ++row) {
        const uint8_t *p = air + row_start(row);
        for (unsigned i = 0; i < 6u; ++i) {
            data[6u * row + i] = p[i];
            marks += p[i];
        }
        off += p[6];
        if (row % 4u == 1u)
            x_off += p[6];
    }
    /* TS 29.007 9.2.3.4.1. Start T on receipt of 1/OFF, ignoring E,
     * and keep transmitting the pattern for a further 500 ms. */
    if (!peer->aligned) {
        if (off == 32u && marks == V110_USER_BITS) {
            peer->aligned = true;
            peer->sync_left = 25;
        }
        return false;
    }
    if (!v110_ready(peer))
        return false;
    /* Sample the majority of the eight X and 24 S bits separately. */
    peer->paused = x_off > 4u;
    return off - x_off < 12u;
}

bool v110_ready(const V110Peer *peer)
{
    return peer->aligned && !peer->sync_left;
}

void v110_send(V110Peer *peer, const uint8_t data[V110_USER_BITS],
               uint8_t air[V110_AIR_BITS])
{
    memset(air, 1, V110_AIR_BITS);
    if (!v110_ready(peer)) {
        if (peer->sync_left)
            --peer->sync_left;
        return;
    }
    for (unsigned row = 0; row < 32u; ++row) {
        uint8_t *p = air + row_start(row);
        if (data)
            memcpy(p, data + 6u * row, 6u);
        p[6] = 0;  /* SA, SB and X ON */
    }
}

unsigned v110_async_read(V110Async *line, const uint8_t data[V110_USER_BITS],
                         uint8_t bytes[V110_MAX_BYTES])
{
    unsigned used = 0;
    for (unsigned i = 0; i < V110_USER_BITS; ++i) {
        if (!line->rx_count) {
            if (!data[i]) {
                line->rx_count = 1;
                line->rx = 0;
            }
        } else if (line->rx_count <= 8u) {
            line->rx |= (uint8_t)(data[i] << (line->rx_count - 1u));
            ++line->rx_count;
        } else {
            if (data[i])
                bytes[used++] = line->rx;
            line->rx_count = 0;
        }
    }
    return used;
}

unsigned v110_async_capacity(const V110Async *line)
{
    return (V110_USER_BITS - line->tx_left + 9u) / 10u;
}

unsigned v110_async_write(V110Async *line, const uint8_t *bytes, unsigned length,
                          uint8_t data[V110_USER_BITS])
{
    unsigned used = 0;
    for (unsigned i = 0; i < V110_USER_BITS; ++i) {
        if (!line->tx_left) {
            if (used == length) {
                memset(data + i, 1, V110_USER_BITS - i);
                break;
            }
            line->tx = (uint16_t)(0x200u | ((unsigned)bytes[used++] << 1));
            line->tx_left = 10;
        }
        data[i] = line->tx & 1u;
        line->tx >>= 1;
        --line->tx_left;
    }
    return used;
}
