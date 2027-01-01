#include "host/v110.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_sync(void)
{
    V110Peer peer = {0};
    uint8_t user[V110_USER_BITS] = {0}, air[V110_AIR_BITS];
    for (unsigned i = 0; i < 32; ++i) {
        v110_send(&peer, user, air);
        for (unsigned j = 0; j < sizeof air; ++j)
            assert(air[j] == 1u);
    }
    assert(!v110_ready(&peer));
    air[12] = 0;
    assert(!v110_receive(&peer, air, user) && !peer.aligned);
    air[12] = 1;
    air[28] = 0; /* E4 is ignored on receipt. */
    assert(!v110_receive(&peer, air, user) && peer.aligned);
    for (unsigned i = 0; i < 25; ++i) {
        assert(!v110_ready(&peer));
        v110_send(&peer, NULL, air);
        assert(air[6] && air[13] && air[59]);
        assert(!v110_receive(&peer, air, user));
    }
    assert(v110_ready(&peer));
    /* 6090 ROM4 MDI 50 data for mark idle. Low-order bit first. */
    static const uint8_t idle[] = {
        0xbf, 0xdf, 0xef, 0xf7, 0xbf, 0xdf, 0xef, 0xf7, 0xfb, 0xfd, 0x7e, 0xff, 0xfb, 0xfd, 0x7e,
    };
    v110_send(&peer, NULL, air);
    for (unsigned i = 0; i < sizeof air; ++i)
        assert(air[i] == ((idle[(i / 8) % sizeof idle] >> (i % 8)) & 1u));
    assert(v110_receive(&peer, air, user) && !peer.paused);
    for (unsigned i = 0; i < sizeof user; ++i)
        assert(user[i] == 1);
    for (unsigned f = 0; f < 4; ++f)
        air[60*f + 13] = air[60*f + 45] = 1;
    assert(v110_receive(&peer, air, user) && peer.paused);
}

static void test_characters(void)
{
    V110Peer peer = {.aligned = true};
    V110Async line = {0};
    uint8_t octets[256], payload[V110_USER_BITS], air[V110_AIR_BITS];
    uint8_t bytes[V110_MAX_BYTES], data[V110_USER_BITS];
    for (unsigned i = 0; i < sizeof octets; ++i)
        octets[i] = (uint8_t)i;
    unsigned sent = 0, received = 0;
    for (unsigned i = 0; i < 14; ++i) {
        unsigned remaining = sizeof octets - sent;
        unsigned capacity = v110_async_capacity(&line);
        unsigned n = v110_async_write(&line, octets + sent, remaining, payload);
        assert(n == (remaining > capacity ? capacity : remaining));
        if (!sent) {
            assert(n == 20 && !payload[0] && payload[9]);
            assert(!payload[10] && payload[11] && !payload[18] && payload[19]);
        }
        sent += n;
        v110_send(&peer, payload, air);
        assert(v110_receive(&peer, air, data) && !memcmp(payload, data, sizeof data));
        n = v110_async_read(&line, data, bytes);
        assert(received + n <= sent);
        assert(!memcmp(bytes, octets + received, n));
        received += n;
    }
    assert(received == 256 && !line.tx_left && !line.rx_count);
}

int main(void)
{
    test_sync();
    test_characters();
    puts("Transparent TCH/F9.6 synchronization and 8N1 adaptation passed");
    return 0;
}
