// Exercise the public handset entry points used by the GUI and the browser.
#include <assert.h>
#include <limits.h>
#include <string.h>

#include "hw/mad2/mad2.h"

static Mad2 handset;

static void check_page(Mad2 *m)
{
    const DspOps *ops = &mad2_dsp_rom4;
    Rom4Dsp *r = &m->rom4;
    m->rtc_mono = 123456;
    r->registered = 1;
    assert(!rom4_queue_incoming_page(m, ops)); // acquiring
    r->registered = 0;
    r->radioPhase = ROM4_RP_SERVING_BCCH;
    assert(!rom4_queue_incoming_page(m, ops));
    r->registered = 1;
    assert(!rom4_queue_incoming_page(NULL, ops));
    assert(!rom4_queue_incoming_page(m, &mad2_dsp_rom6));
    assert(!r->incomingPagePending && !r->pagePchActive);

    assert(rom4_queue_incoming_page(m, ops));
    assert(r->incomingPagePending && r->pagePchActive);
    assert(r->pagingMobidValid && r->pagingMobid[0] == 0x09);
    assert(r->pagingPhase == 1 && r->pagingOffset == 6);
    assert(r->reportsRemaining == 12 && r->nextReportCycle == 183456);
    assert(!rom4_queue_incoming_page(m, ops));
    r->incomingPagePending = 0;
    r->incomingPageTransmitted = 1;
    assert(!rom4_queue_incoming_page(m, ops));
}

static void check_services(Mad2 *m)
{
    const DspOps *ops = &mad2_dsp_rom6;
    const DspOps *other = &mad2_dsp_rom4;
    const uint8_t bytes[] = { 0x00, 0x81, 0xff };
    Rom6Dsp *r = &m->rom6;
    rom6_reset(m);
    assert(r->wakeDeadline == UINT64_MAX && r->nextSmsReference == 0x40);
    assert(!rom6_queue_incoming_call(NULL, ops, "1"));
    assert(!rom6_queue_incoming_sms(NULL, ops, "2", "x"));
    assert(!rom6_queue_incoming_sms_bin(NULL, ops, "3", bytes, 3, 1, 2));
    assert(!rom6_queue_incoming_call(m, other, "1"));
    assert(!rom6_queue_incoming_sms(m, other, "2", "x"));
    assert(!rom6_queue_incoming_sms_bin(m, other, "3", bytes, 3, 1, 2));
    assert(!rom6_queue_incoming_sms_bin(m, ops, "3", NULL, 3, 1, 2));
    assert(!rom6_queue_incoming_sms_bin(m, ops, "3", bytes, 0, 1, 2));
    assert(!r->incomingTail && r->nextSmsReference == 0x40);

    r->suppressImsiPaging = 1;
    r->currentCycles = 57u * 60000u; // exactly on the group's frame
    assert(rom6_queue_incoming_call(m, ops, "+12-34"));
    assert(r->incoming[0].kind == 1 && !strcmp(r->incoming[0].address, "1234"));
    assert(r->incomingPagingActive && r->pagingMobid[0] == 0x09);
    assert(r->pagingPhase == 1 && r->pagingOffset == 6);
    assert(r->nextIncomingPagingCycle == (57u + 102u) * 60000u);

    // Additional services must not replace an active page.
    r->incomingPagingBursts = 2;
    assert(rom6_queue_incoming_sms(m, ops, "5", "a\nb"));
    assert(r->incoming[1].kind == 2 && !strcmp(r->incoming[1].text, "a b"));
    assert(rom6_queue_incoming_sms_bin(m, ops, "6", bytes, sizeof bytes, 10, 20));
    const Rom6IncomingService *sms = &r->incoming[2];
    assert(sms->kind == 2 && sms->binLen == sizeof bytes);
    assert(sms->destPort == 10 && sms->srcPort == 20);
    assert(!memcmp(sms->bin, bytes, sizeof bytes));
    assert(r->incomingPagingBursts == 2 && r->incomingTail == 3);

    rom6_reset(m);
    assert(!r->incomingTail && !r->incomingHead && !r->incomingPagingActive);
    assert(r->nextIncomingPagingCycle == UINT64_MAX && r->nextSmsReference == 0x40);
    assert(m->rom4.incomingPageTransmitted); // only the selected engine reset
    r->suppressImsiPaging = 1;
    r->dedicatedConfigured = 1;
    assert(rom6_queue_incoming_sms(m, ops, "7", "held"));
    assert(!r->incomingPagingActive && r->incomingTail == 1);
}

static void check_binary_admission(Mad2 *m)
{
    const DspOps *ops = &mad2_dsp_rom6;
    Rom6Dsp *r = &m->rom6;
    uint8_t payload[897];
    for (unsigned i = 0; i < sizeof payload; i++)
        payload[i] = (uint8_t)i;

    // One header leaves 133 bytes. Concatenation leaves 128 per part.
    // Start at the last slot so every multipart example wraps.
    static const struct { unsigned len, parts; } valid[] = {
        { 133, 1 }, { 134, 2 }, { 896, 7 }
    };
    for (unsigned n = 0; n < sizeof valid / sizeof valid[0]; n++) {
        rom6_reset(m);
        r->incomingHead = r->incomingTail = ROM6_INCOMING_N - 1;
        r->suppressImsiPaging = 1;
        assert(rom6_queue_incoming_sms_bin(m, ops, "1", payload, valid[n].len, 10, 20));
        assert(r->incomingPagingActive && r->nextSmsReference == 0x41);
        assert(r->incomingTail == valid[n].parts - 1);
        unsigned off = 0;
        for (unsigned i = 0; i < valid[n].parts; i++) {
            const Rom6IncomingService *s = &r->incoming[(r->incomingHead + i) % ROM6_INCOMING_N];
            assert(s->destPort == 10 && s->srcPort == 20);
            if (valid[n].parts == 1) {
                assert(!s->sarTotal && !s->sarSeq && !s->sarRef);
            } else {
                assert(s->sarTotal == valid[n].parts && s->sarSeq == i + 1 && s->sarRef == 0x41);
                if (i + 1 < valid[n].parts) assert(s->binLen == 128);
            }
            assert(off + s->binLen <= valid[n].len);
            assert(!memcmp(s->bin, payload + off, s->binLen));
            off += s->binLen;
        }
        assert(off == valid[n].len);
    }

    // An unsuccessful attempt must not enqueue a prefix, consume a
    // reference, or arm paging. Include occupied, wrapped and full rings.
    static const struct { unsigned used, len; } rejected[] = {
        { 0, 0 }, { 0, 897 }, { 0, UINT_MAX }, { 6, 134 }, { 7, 1 }
    };
    for (unsigned n = 0; n < sizeof rejected / sizeof rejected[0]; n++) {
        rom6_reset(m);
        r->incomingHead = r->incomingTail = 3;
        for (unsigned i = 0; i < rejected[n].used; i++)
            assert(rom6_queue_incoming_call(m, ops, "123"));
        r->suppressImsiPaging = 1;
        static unsigned char before[sizeof *r];
        memcpy(before, r, sizeof *r);
        int ok = rom6_queue_incoming_sms_bin(m, ops, "1", payload, rejected[n].len, 10, 20);
        assert(!ok && !memcmp(before, r, sizeof *r));
    }
}

void test_hle_incoming(void)
{
    // Subscriber suffix 009 selects group 9, block 0 of the second multiframe.
    memcpy(handset.sim.imsi, "001010000000009", 16);
    check_page(&handset);
    check_services(&handset);
    check_binary_admission(&handset);
}
