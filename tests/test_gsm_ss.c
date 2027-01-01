#include "gsm/l3/gsm_ss.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* From NME-3 5.13 A. The second request crosses the SDCCH boundary
 * immediately after the address type, before any of the BCD digits. */
static const uint8_t status[] = {
    0x1b,0x7b,0x1c,13,0xa1,11,2,1,1,2,1,14,0x30,3,4,1,0x21,0x7f,1,0
};
static const uint8_t divert[] = {
    0x1b,0x7b,0x1c,19,0xa1,17,2,1,1,2,1,10,0x30,9,4,1,0x21,
    0x84,4,0x81,0x21,0x43,0xf5,0x7f,1,0
};

static GsmSsResult request(GsmSsSubscriber *s, int op, int code,
                           const uint8_t *extra, unsigned n)
{
    uint8_t bytes[64];
    memcpy(bytes, status, 17);
    assert(n <= sizeof bytes - 17);
    bytes[0] = 0x4b;
    bytes[1] = 0x3b;
    bytes[8] = 9;
    bytes[11] = op;
    bytes[16] = code;
    bytes[3] += n;
    bytes[5] += n;
    bytes[13] += n;
    if (n)
        memcpy(bytes + 17, extra, n);
    GsmSsResult r;
    GsmSsSubscriber saved = *s;
    assert(gsm_ss_register(s, bytes, 17 + n, &r));
    assert(!memcmp(&saved, s, sizeof saved));
    assert(r.length <= sizeof r.l3 && r.length == r.l3[3] + 4);
    assert(r.l3[0] == 0xcb && r.l3[1] == 0x2a && r.l3[8] == 9);
    assert(r.l3[5] + 6 == r.length);
    if (r.error) {
        assert(r.l3[4] == 0xa3 || r.l3[4] == 0xa4);
        assert(!memcmp(&saved, &r.subscriber, sizeof saved));
    } else {
        assert(r.l3[4] == 0xa2 && r.l3[13] == op && r.l3[10] + 11 == r.length);
        *s = r.subscriber;
    }
    return r;
}

static void calls(void)
{
    static const uint8_t inactive[] = {
        0x9b,0x2a,0x1c,13,0xa2,11,2,1,1,0x30,6,2,1,14,0x80,1,4
    };
    static const uint8_t speech[] = {0x83,1,0x10};
    static const uint8_t data[] = {0x82,1,0x10};
    static const uint8_t sms[] = {0x83,1,0x20};
    GsmSsSubscriber s = {0};
    GsmSsResult r;
    char n[18];
    assert(gsm_ss_register(&s, status, sizeof status, &r));
    assert(r.length == sizeof inactive && !memcmp(r.l3, inactive, sizeof inactive));
    assert(request(&s, 12, 0x21, NULL, 0).error == 16);
    assert(request(&s, 14, 0x21, sms, sizeof sms).error == 11);
    assert(gsm_ss_register(&s, divert, sizeof divert, &r));
    assert(!r.error && !s.forward[0][0].active && r.l3[14] == 0xa0);
    s = r.subscriber;
    for (unsigned g = 0; g < GSM_SS_GROUPS; ++g)
        assert(gsm_ss_destination(&s, g, GSM_SS_ALWAYS, n) && !strcmp(n, "12345"));
    r = request(&s, 14, 0x21, speech, sizeof speech);
    static const uint8_t registered[] = {
        0xa3,14,0x30,12,0x83,1,0x10,0x84,1,7,0x85,4,0x81,0x21,0x43,0xf5
    };
    assert(r.length == 14 + sizeof registered && !memcmp(r.l3 + 14, registered, sizeof registered));
    assert(!request(&s, 13, 0x21, speech, sizeof speech).error);
    assert(!gsm_ss_destination(&s, GSM_SS_SPEECH, 0, n) && !*n);
    assert(gsm_ss_destination(&s, GSM_SS_FAX, 0, n));
    assert(!request(&s, 12, 0x21, speech, sizeof speech).error);
    assert(gsm_ss_destination(&s, GSM_SS_SPEECH, 0, n));
    assert(!request(&s, 11, 0x21, data, sizeof data).error);
    assert(!gsm_ss_destination(&s, GSM_SS_ASYNC, 0, n));
    assert(gsm_ss_destination(&s, GSM_SS_SPEECH, 0, n));
    uint8_t delay[] = {0x83,1,0x10,0x84,3,0x91,0x00,0x12,0x85,1,25};
    assert(!request(&s, 10, 0x2a, delay, sizeof delay).error);
    r = request(&s, 14, 0x2a, speech, sizeof speech);
    assert(r.l3[23] == 15 && r.l3[r.length - 1] == 25);
    assert(gsm_ss_destination(&s, 0, GSM_SS_NO_REPLY, n) && !strcmp(n, "12345"));
    assert(!request(&s, 11, 0x21, NULL, 0).error);
    assert(gsm_ss_destination(&s, 0, GSM_SS_NO_REPLY, n) && !strcmp(n, "+0021"));
    assert(!gsm_ss_destination(&s, 0, GSM_SS_UNREACHABLE, n));
    delay[10] = 31;
    assert(request(&s, 10, 0x2a, delay, sizeof delay).error == 36);
    assert(!request(&s, 10, 0x2a, delay, 8).error);
    assert(s.forward[GSM_SS_NO_REPLY][0].seconds == 25);
    assert(!request(&s, 10, 0x29, delay, 8).error);
    assert(!request(&s, 10, 0x2b, delay, 8).error);
    assert(!request(&s, 11, 0x20, NULL, 0).error);
    assert(!memcmp(&s, &(GsmSsSubscriber){0}, sizeof s));
    assert(!request(&s, 12, 0x41, NULL, 0).error && s.waiting == 7);
    assert(!request(&s, 13, 0x41, speech, sizeof speech).error && s.waiting == 6);
    r = request(&s, 14, 0x41, NULL, 0);
    assert(!r.error && r.l3[14] == 0xa2 && r.l3[15] == 6);
    assert(!request(&s, 13, 0x41, NULL, 0).error && !s.waiting);
    r = request(&s, 14, 0x41, NULL, 0);
    assert(!r.error && r.l3[14] == 0x80 && r.l3[16] == 4);
}

static void malformed(void)
{
    GsmSsSubscriber s = {0};
    GsmSsResult r;
    uint8_t buf[sizeof divert];
    for (unsigned i = 0; i < sizeof buf; ++i)
        if (i != sizeof buf - 3) /* optional SS version */
            assert(!gsm_ss_register(&s, divert, i, &r));
    for (unsigned i = 0; i < sizeof buf; ++i) {
        memcpy(buf, divert, sizeof buf);
        for (unsigned j = 0; j < 256; ++j) {
            buf[i] = j;
            if (gsm_ss_register(&s, buf, sizeof buf, &r)) {
                assert(r.length <= sizeof r.l3 && r.length == r.l3[3] + 4);
                if (r.error)
                    assert(!memcmp(&s, &r.subscriber, sizeof s));
            }
        }
    }
    const uint8_t bad[] = {0x84,3,0x81,0xf1,0x23};
    assert(request(&s, 10, 0x21, bad, sizeof bad).error == 36);
    assert(request(&s, 10, 0x21, NULL, 0).error == 35);
    assert(request(&s, 59, 0x21, NULL, 0).l3[4] == 0xa4);
    s.forward[0][0].length = 255;
    assert(!gsm_ss_register(&s, status, sizeof status, &r));
}

int main(void)
{
    calls();
    malformed();
    puts("GSM SS: REGISTER, forwarding, waiting, rejection and bounds passed");
    return 0;
}
