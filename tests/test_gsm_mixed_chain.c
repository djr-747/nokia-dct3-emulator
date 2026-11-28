#include "harness/mixed_chain.h"
#include "harness/provenance/provenance.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static GsmMixedLegStatus clear_status(uint64_t n)
{
    GsmMixedLegStatus s;
    memset(&s, 0, sizeof s);
    s.leg = GSM_MIXED_LEG_MT_CALL_1;
    s.armed = 1u;
    s.protocol_complete = 1u;
    s.physical_complete = 1u;
    s.serving_state = 0x80u;
    s.serving_reg_value = 0x80u;
    /* The old native assignment is invalid, but its generation remains
     * visible and newer than the active frozen epoch. */
    s.native_generation = 2u;
    s.native_config_epoch = 1u;
    s.assignment_generation = 1u;
    s.config_epoch = 1u;
    s.ui_complete = 1u;
    s.persistence_complete = 1u;
    s.active_evidence = 1u;
    s.p1_sequence = n;
    s.native_sequence = n;
    s.source_sequence = n;
    return s;
}

static void test_fail_closed_gates(void)
{
    GsmMixedChain c;
    GsmMixedLegStatus s;
    gsm_mixed_chain_init(&c);
    assert(gsm_mixed_chain_start(&c));
    assert(gsm_mixed_chain_arm(&c));
    s = clear_status(1u);
    s.serving_state = 0x00u;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_SERVING_NOT_IDLE);
    /* Per-model registered byte: an NHM-style latch (state 1, reg 1) must
     * fall through the serving gate exactly like an NSE-style latch
     * (0x80/0x80) — the next gate (leg order) is what rejects it here. */
    s.serving_state = 0x01u;
    s.serving_reg_value = 0x01u;
    s.leg = GSM_MIXED_LEG_MO_CALL_1;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_LEG_ORDER);
    /* Crossed pair (state 1 against reg 0x80) stays shut at the serving gate
     * (leg restored first — leg order is checked before serving state). */
    s.leg = GSM_MIXED_LEG_MT_CALL_1;
    s.serving_reg_value = 0x80u;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_SERVING_NOT_IDLE);
    s.serving_state = 0x80u;
    s.leg = GSM_MIXED_LEG_MO_CALL_1;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_LEG_ORDER);
    s.leg = GSM_MIXED_LEG_MT_CALL_1;
    s.native_valid = 1u;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_NATIVE_STILL_VALID);
    s.native_valid = 0u;
    /* A regressed radio generation (older than the leg's epoch) fails. */
    s.native_generation = 0u;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_NATIVE_STILL_VALID);
    s.native_generation = 2u;
    s.facch_pending = 1u;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_PHYSICAL_LEDGER_BUSY);
}

static void test_stream_owner_and_floors(void)
{
    GsmMixedChain c;
    CobbaRfP1Event e;
    NativeD2mReport r;
    GsmMixedLegStatus s;
    memset(&e, 0, sizeof e);
    memset(&r, 0, sizeof r);
    gsm_mixed_chain_init(&c);
    assert(gsm_mixed_chain_start(&c));
    assert(!gsm_mixed_chain_route_p1(&c, &e));
    assert(c.reason == GSM_MIXED_REASON_NOT_ARMED);
    assert(gsm_mixed_chain_arm(&c));
    e.sequence = 1u;
    e.type = COBBA_RF_P1_UL_BLOCK;
    e.ul.meta.source_seq = 1u;
    assert(gsm_mixed_chain_route_p1(&c, &e));
    assert(!gsm_mixed_chain_route_p1(&c, &e));
    assert(c.reason == GSM_MIXED_REASON_STALE_P1);
    e.sequence = 2u;
    e.ul.meta.source_seq = 1u;
    assert(!gsm_mixed_chain_route_p1(&c, &e));
    assert(c.reason == GSM_MIXED_REASON_STALE_SOURCE);
    assert(c.p1_last == 1u);
    r.sequence = 1u;
    assert(gsm_mixed_chain_route_native(&c, &r));
    assert(!gsm_mixed_chain_route_native(&c, &r));
    assert(c.reason == GSM_MIXED_REASON_STALE_NATIVE);
    s = clear_status(2u);
    s.source_sequence = 2u;
    s.config_epoch = 1u;
    assert(gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.leg == GSM_MIXED_LEG_MO_CALL_1);
    assert(!c.armed);
    assert(c.baseline_pending && c.baseline_count == 0u);
    assert(!gsm_mixed_chain_arm(&c));
    assert(gsm_mixed_chain_baseline_done(&c));
    assert(c.baseline_count == 1u);
    /* The old transaction cannot leak into the next owner. */
    assert(!gsm_mixed_chain_route_p1(&c, &e));
    assert(c.reason == GSM_MIXED_REASON_NOT_ARMED);
    assert(gsm_mixed_chain_arm(&c));
    e.sequence = 2u;
    assert(!gsm_mixed_chain_route_p1(&c, &e));
    assert(c.reason == GSM_MIXED_REASON_STALE_P1);
    e.sequence = 3u;
    e.ul.meta.source_seq = 3u;
    assert(gsm_mixed_chain_route_p1(&c, &e));
}

static void test_exact_four_leg_order(void)
{
    /* Four-leg verification: one MT call, one MO call, one MO SMS, one
     * MT SMS last.  MO-SMS runs on the clean phone (no unread-SMS
     * notification reshaping the Messages menu); the older ten-leg
     * stress order (repeat legs, negative CC-cause legs) lives in git
     * history. */
    static const GsmMixedLeg expected[] = {
        GSM_MIXED_LEG_MT_CALL_1, GSM_MIXED_LEG_MO_CALL_1,
        GSM_MIXED_LEG_MO_SMS_1, GSM_MIXED_LEG_MT_SMS_1,
    };
    GsmMixedChain c;
    gsm_mixed_chain_init(&c);
    assert(gsm_mixed_chain_start(&c));
    for (unsigned i = 0u; i < sizeof expected / sizeof expected[0]; ++i) {
        GsmMixedLegStatus s = clear_status((uint64_t)(10u + i));
        s.leg = expected[i];
        s.assignment_generation = i + 1u;
        /* BTS identity is frozen across the complete chain; only the
         * assignment/native transaction generations advance per leg. */
        s.config_epoch = 1u;
        /* SMS legs report a zero native epoch (no native config) while the
         * radio generation still advances; call legs advance the epoch. */
        if (expected[i] == GSM_MIXED_LEG_MT_SMS_1 ||
            expected[i] == GSM_MIXED_LEG_MO_SMS_1)
            s.native_config_epoch = 0u;
        else
            s.native_config_epoch = i + 1u;
        s.native_generation = i + 2u;
        assert(c.leg == expected[i]);
        assert(gsm_mixed_chain_arm(&c));
        assert(gsm_mixed_chain_observe_complete(&c, &s));
        if (i + 1u < sizeof expected / sizeof expected[0])
            assert(gsm_mixed_chain_baseline_done(&c));
    }
    assert(gsm_mixed_chain_done(&c));
    assert(!gsm_mixed_chain_failed(&c));
    assert(c.leg == GSM_MIXED_LEG_DONE);
    assert(c.transitions == 4u);
    assert(c.baseline_count == 3u);
    assert(c.config_floor == 1u);
    assert(c.assignment_floor == 4u);
    /* The native floor moves on call legs only; the last call leg
     * (mo-call-1) reports epoch 2. */
    assert(c.native_config_floor == 2u);
    assert(!strcmp(gsm_mixed_chain_leg_name(GSM_MIXED_LEG_MT_SMS_1),
                   "mt-sms-1"));
    assert(!strcmp(gsm_mixed_chain_leg_name(GSM_MIXED_LEG_MO_SMS_1),
                   "mo-sms-1"));
    /* The four-leg order carries no negative legs. */
    assert(!gsm_mixed_leg_is_negative_leg(GSM_MIXED_LEG_MT_CALL_1));
    assert(!gsm_mixed_leg_is_negative_leg(GSM_MIXED_LEG_MO_CALL_1));
    assert(!gsm_mixed_leg_is_negative_leg(GSM_MIXED_LEG_MT_SMS_1));
    assert(!gsm_mixed_leg_is_negative_leg(GSM_MIXED_LEG_MO_SMS_1));
}

static void test_config_identity_and_generation_floors(void)
{
    GsmMixedChain c;
    GsmMixedLegStatus s;
    gsm_mixed_chain_init(&c);
    assert(gsm_mixed_chain_start(&c));
    assert(gsm_mixed_chain_arm(&c));

    s = clear_status(1u);
    s.assignment_generation = 10u;
    s.config_epoch = 1u;
    s.native_config_epoch = 20u;
    s.native_generation = 21u;
    assert(gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.config_floor == 1u);
    assert(gsm_mixed_chain_baseline_done(&c));
    assert(gsm_mixed_chain_arm(&c));

    /* A new BTS identity is a provenance failure, even with fresh
     * transaction generations. */
    s = clear_status(2u);
    s.leg = GSM_MIXED_LEG_MO_CALL_1;
    s.assignment_generation = 11u;
    s.config_epoch = 2u;
    s.native_config_epoch = 21u;
    s.native_generation = 22u;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_LEG_ORDER);

    /* Restore the anchored identity: assignment generation must still be
     * newer than the prior leg. */
    s.config_epoch = 1u;
    s.assignment_generation = 10u;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_LEG_ORDER);

    /* Assignment is now fresh, but native config generation is stale. */
    s.assignment_generation = 11u;
    s.native_config_epoch = 20u;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_LEG_ORDER);
}

static void test_explicit_abort(void)
{
    GsmMixedChain c;
    gsm_mixed_chain_init(&c);
    assert(gsm_mixed_chain_start(&c));
    assert(gsm_mixed_chain_arm(&c));
    gsm_mixed_chain_fail(&c, GSM_MIXED_REASON_LEG_ORDER);
    assert(gsm_mixed_chain_failed(&c));
    assert(!gsm_mixed_chain_done(&c));
    assert(c.leg == GSM_MIXED_LEG_FAILED);
    assert(c.reason == GSM_MIXED_REASON_LEG_ORDER);
    assert(!gsm_mixed_chain_arm(&c));
}

/* Teardown leaves the last native generation visible and frozen (invalid
 * with generation equal to the leg's epoch): that must complete, since no
 * newer radio config can exist before the next handoff.  A strictly newer
 * generation (idle-bump worlds) completes too. */
static void test_native_generation_frozen_equals_epoch(void)
{
    GsmMixedChain c;
    GsmMixedLegStatus s;
    gsm_mixed_chain_init(&c);
    assert(gsm_mixed_chain_start(&c));
    assert(gsm_mixed_chain_arm(&c));
    s = clear_status(1u);
    s.native_generation = 1u;
    assert(gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.leg == GSM_MIXED_LEG_MO_CALL_1);
    assert(gsm_mixed_chain_baseline_done(&c));
    assert(gsm_mixed_chain_arm(&c));
    s = clear_status(2u);
    s.leg = GSM_MIXED_LEG_MO_CALL_1;
    s.assignment_generation = 2u;
    s.config_epoch = 1u;
    s.native_config_epoch = 2u;
    s.native_generation = 3u;
    assert(gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.leg == GSM_MIXED_LEG_MO_SMS_1);
}

/* MO-SMS runs third on the clean phone, MT-SMS last: the reordered
 * chain is MT call -> MO call -> MO SMS -> MT SMS.  MT-SMS completes on
 * BTS-visible evidence alone (the runner reports ui/persistence complete
 * once the CP/RP exchange, channel release, and registered-idle verdict
 * land — no phone-side UI-envelope or EF-SMS SIM-store observation),
 * and its completion ends the chain.  The chain must therefore refuse
 * the last leg without BTS protocol evidence, then advance to DONE on
 * protocol+physical completion. */
static void test_mt_sms_last_bts_only_completion(void)
{
    GsmMixedChain c;
    GsmMixedLegStatus s;
    gsm_mixed_chain_init(&c);
    assert(gsm_mixed_chain_start(&c));
    assert(gsm_mixed_chain_arm(&c));
    s = clear_status(1u);
    s.native_generation = 1u;
    assert(gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.leg == GSM_MIXED_LEG_MO_CALL_1);
    assert(gsm_mixed_chain_baseline_done(&c));
    assert(gsm_mixed_chain_arm(&c));
    s = clear_status(2u);
    s.leg = GSM_MIXED_LEG_MO_CALL_1;
    s.assignment_generation = 2u;
    s.config_epoch = 1u;
    s.native_config_epoch = 2u;
    s.native_generation = 3u;
    assert(gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.leg == GSM_MIXED_LEG_MO_SMS_1);
    assert(gsm_mixed_chain_baseline_done(&c));
    assert(gsm_mixed_chain_arm(&c));
    s = clear_status(3u);
    s.leg = GSM_MIXED_LEG_MO_SMS_1;
    s.assignment_generation = 3u;
    s.config_epoch = 1u;
    assert(gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.leg == GSM_MIXED_LEG_MT_SMS_1);
    assert(c.transitions == 3u);
    assert(gsm_mixed_chain_baseline_done(&c));
    assert(gsm_mixed_chain_arm(&c));
    s = clear_status(4u);
    s.leg = GSM_MIXED_LEG_MT_SMS_1;
    s.assignment_generation = 4u;
    s.config_epoch = 1u;
    s.protocol_complete = 0u;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_NOT_COMPLETE);
    assert(c.leg == GSM_MIXED_LEG_MT_SMS_1);
    s.protocol_complete = 1u;
    assert(gsm_mixed_chain_observe_complete(&c, &s));
    assert(gsm_mixed_chain_done(&c));
    assert(c.leg == GSM_MIXED_LEG_DONE);
    assert(c.transitions == 4u);
}

static void test_call_requires_active_evidence(void)
{
    GsmMixedChain c;
    GsmMixedLegStatus s;
    gsm_mixed_chain_init(&c);
    assert(gsm_mixed_chain_start(&c));
    assert(gsm_mixed_chain_arm(&c));
    s = clear_status(1u);
    s.active_evidence = 0u;
    assert(!gsm_mixed_chain_observe_complete(&c, &s));
    assert(c.reason == GSM_MIXED_REASON_NOT_COMPLETE);
}

/* The four-leg order has no negative legs: the table-driven negative
 * predicate stays false and the expected cause stays zero for every
 * leg.  (Exact-cause acceptance lived with the removed reject/noanswer
 * legs; the helpers remain for any future negative leg.) */
static void test_four_leg_order_has_no_negative_legs(void)
{
    static const GsmMixedLeg legs[] = {
        GSM_MIXED_LEG_MT_CALL_1, GSM_MIXED_LEG_MO_CALL_1,
        GSM_MIXED_LEG_MO_SMS_1, GSM_MIXED_LEG_MT_SMS_1,
    };
    for (unsigned i = 0u; i < sizeof legs / sizeof legs[0]; ++i) {
        const GsmMixedLegDescriptor *d =
            gsm_mixed_leg_descriptor(legs[i]);
        assert(d);
        assert(!d->is_negative);
        assert(d->expected_cause == 0u);
        assert(!gsm_mixed_leg_is_negative_leg(legs[i]));
        assert(gsm_mixed_leg_expected_cause(legs[i]) == 0u);
    }
}

/* Per-model replay fixtures (tests/fixtures/mixed-chain-10leg-replay[-<model>].json).
 * Each file is a flat array of single-line {"leg","after","key","hold"} objects
 * (the frontend parser skips only space/tab, so multi-line objects are rejected
 * there too).  This test pins the per-model shape the stress proofs run with:
 * event counts per leg, key names per leg, strictly increasing non-overlapping
 * per-leg offsets, and the keyless legs.  Absolute offsets are the measured
 * per-model timing contract and live in the fixture files, not here; this test
 * pins each leg's first offset (the arm-relative anchor the proof depends on)
 * and the total event count each proof's replay=NN/NN line must show. */
typedef struct {
    const char *leg;
    unsigned count;
    unsigned long long first_after;
    const char *keys; /* comma-separated key names in fixture order */
} FixtureLegExpect;

static char *read_file_all(const char *path, size_t *len_out)
{
    FILE *f;
    long len;
    char *buf;
    size_t got;
    f = fopen(path, "rb");
    if (!f)
        return NULL;
    fseek(f, 0, SEEK_END);
    len = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (len < 0L || len > 65536L) {
        fclose(f);
        return NULL;
    }
    buf = (char *)malloc((size_t)len + 1u);
    if (!buf) {
        fclose(f);
        return NULL;
    }
    got = fread(buf, 1, (size_t)len, f);
    fclose(f);
    buf[got] = '\0';
    if (len_out)
        *len_out = got;
    return buf;
}

/* Scan one {"leg","after","key","hold"} record starting at *pp (which points
 * at the opening '{').  Returns 1 on success, advancing *pp past the record. */
static int scan_fixture_record(const char **pp, char *leg, size_t leg_cap,
                               unsigned long long *after, char *key,
                               size_t key_cap, unsigned long long *hold)
{
    const char *p = *pp;
    const char *end;
    const char *q;
    size_t n;
    if (!p || *p != '{')
        return 0;
    end = strchr(p, '}');
    if (!end)
        return 0;
    /* leg */
    q = strstr(p, "\"leg\"");
    if (!q || q >= end)
        return 0;
    q = strchr(q, ':');
    if (!q || q >= end)
        return 0;
    ++q;
    while (q < end && (*q == ' ' || *q == '\t'))
        ++q;
    if (q >= end || *q != '"')
        return 0;
    ++q;
    n = 0u;
    while (q < end && *q != '"' && n + 1u < leg_cap)
        leg[n++] = *q++;
    leg[n] = '\0';
    if (q >= end || *q != '"')
        return 0;
    /* after */
    q = strstr(p, "\"after\"");
    if (!q || q >= end)
        return 0;
    q = strchr(q, ':');
    if (!q || q >= end)
        return 0;
    *after = strtoull(q + 1, NULL, 10);
    /* key */
    q = strstr(p, "\"key\"");
    if (!q || q >= end)
        return 0;
    q = strchr(q, ':');
    if (!q || q >= end)
        return 0;
    ++q;
    while (q < end && (*q == ' ' || *q == '\t'))
        ++q;
    if (q >= end || *q != '"')
        return 0;
    ++q;
    n = 0u;
    while (q < end && *q != '"' && n + 1u < key_cap)
        key[n++] = *q++;
    key[n] = '\0';
    if (q >= end || *q != '"')
        return 0;
    /* hold */
    q = strstr(p, "\"hold\"");
    if (!q || q >= end)
        return 0;
    q = strchr(q, ':');
    if (!q || q >= end)
        return 0;
    *hold = strtoull(q + 1, NULL, 10);
    if (*hold == 0u)
        return 0;
    *pp = end + 1;
    return 1;
}

static void test_one_fixture(const char *path, unsigned expect_total,
                             const FixtureLegExpect *legs, size_t n_legs)
{
    static const char *const order[] = {
        "mt-call-1", "mo-call-1", "mt-sms-1", "mt-call-2",
        "mo-sms-1", "mo-call-2", "mt-sms-2", "mo-sms-2",
        "mt-call-reject", "mt-call-noanswer"
    };
    char *buf;
    const char *p;
    unsigned total = 0u;
    unsigned last_li = 0u;
    int have_last = 0;
    unsigned counts[10] = { 0u };
    unsigned long long last_after[10] = { 0u };
    unsigned long long last_end[10] = { 0u };
    unsigned seen[10] = { 0u };
    unsigned first_checked[10] = { 0u };
    char keyseq[10][512];
    memset(keyseq, 0, sizeof keyseq);
    buf = read_file_all(path, NULL);
    assert(buf);
    p = buf;
    while ((p = strchr(p, '{')) != NULL) {
        char leg[24] = { 0 };
        char key[8] = { 0 };
        unsigned long long after = 0u, hold = 0u;
        unsigned li;
        assert(scan_fixture_record(&p, leg, sizeof leg, &after, key,
                                   sizeof key, &hold));
        for (li = 0u; li < 10u; ++li)
            if (!strcmp(leg, order[li]))
                break;
        assert(li < 10u);
        /* File order must follow chain order: the frontend consumes the
         * array sequentially and silently parks on an event whose leg is
         * still ahead, so a misordered file stalls instead of failing. */
        if (have_last)
            assert(li >= last_li);
        last_li = li;
        have_last = 1;
        /* Per-leg offsets strictly increase and never overlap (mirrors the
         * frontend's overlap/out-of-order rejection). */
        if (seen[li]) {
            assert(after > last_after[li]);
            assert(last_end[li] <= after);
        } else {
            seen[li] = 1u;
        }
        last_after[li] = after;
        last_end[li] = after + hold;
        counts[li]++;
        total++;
        if (!first_checked[li]) {
            first_checked[li] = 1u;
            for (size_t e = 0u; e < n_legs; ++e)
                if (!strcmp(legs[e].leg, leg))
                    assert(after == legs[e].first_after);
        }
        if (keyseq[li][0])
            assert(strlen(keyseq[li]) + strlen(key) + 2u <
                   sizeof keyseq[li]);
        if (keyseq[li][0])
            strcat(keyseq[li], ",");
        strcat(keyseq[li], key);
    }
    free(buf);
    assert(total == expect_total);
    for (size_t e = 0u; e < n_legs; ++e) {
        unsigned li;
        for (li = 0u; li < 10u; ++li)
            if (!strcmp(legs[e].leg, order[li]))
                break;
        assert(li < 10u);
        assert(counts[li] == legs[e].count);
        assert(!strcmp(keyseq[li], legs[e].keys));
    }
    /* Keyless legs carry no events. */
    assert(counts[2] == 0u);
    assert(counts[6] == 0u);
    assert(counts[9] == 0u);
}

static void test_per_model_fixtures(void)
{
    /* 5110 (NSE-1): Navi/Menu answers and hangs up MT calls, C exits
     * screens, 83 events. */
    static const FixtureLegExpect fixt_5110[] = {
        { "mt-call-1", 2u, 60000000u, "soft1,soft1" },
        { "mo-call-1", 7u, 120000000u, "1,2,3,4,5,soft1,soft1" },
        { "mt-call-2", 2u, 60000000u, "soft1,soft1" },
        { "mo-sms-1", 28u, 10000000u,
          "c,menu,down,soft1,down,down,soft1,4,4,3,3,5,5,5,5,5,5,6,6,6,"
          "soft1,soft1,1,2,3,4,5,soft1" },
        { "mo-call-2", 15u, 20000000u,
          "c,c,c,c,c,c,c,c,1,2,3,4,5,soft1,soft1" },
        { "mo-sms-2", 28u, 10000000u,
          "c,menu,down,soft1,down,down,soft1,4,4,3,3,5,5,5,5,5,5,6,6,6,"
          "soft1,soft1,1,2,3,4,5,soft1" },
        { "mt-call-reject", 1u, 96000000u, "c" },
    };
    /* 6110/6150 (NSM Family-A): send answers, end hangs up and exits
     * screens, composer enters via soft1, 68 events.  Post-SDCCH MT legs
     * (mt-call-2, mt-call-reject) answer at +300M: their page races the
     * prior SDCCH teardown into a BTS repage, so +60M/+96M would land
     * pre-ringing (measured repage-case ALERTING ~+210M cycles). */
    static const FixtureLegExpect fixt_nsm[] = {
        { "mt-call-1", 2u, 60000000u, "send,end" },
        { "mo-call-1", 7u, 120000000u, "1,2,3,4,5,send,end" },
        { "mt-call-2", 2u, 300000000u, "send,end" },
        { "mo-sms-1", 27u, 10000000u,
          "end,soft1,soft1,down,down,soft1,4,4,3,3,5,5,5,5,5,5,6,6,6,"
          "soft1,soft1,1,2,3,4,5,soft1" },
        { "mo-call-2", 15u, 20000000u,
          "end,end,end,end,end,end,end,end,1,2,3,4,5,send,end" },
        { "mo-sms-2", 14u, 110000000u,
          "end,soft1,soft1,down,down,soft1,"
          "soft1,soft1,1,2,3,4,5,soft1" },
        { "mt-call-reject", 1u, 300000000u, "end" },
    };
    test_one_fixture("tests/fixtures/mixed-chain-10leg-replay-relative.json",
                     83u, fixt_5110,
                     sizeof fixt_5110 / sizeof fixt_5110[0]);
    test_one_fixture("tests/fixtures/mixed-chain-10leg-replay-6110.json",
                     68u, fixt_nsm,
                     sizeof fixt_nsm / sizeof fixt_nsm[0]);
    test_one_fixture("tests/fixtures/mixed-chain-10leg-replay-6150.json",
                     68u, fixt_nsm,
                     sizeof fixt_nsm / sizeof fixt_nsm[0]);
}

/* Four-leg proof replay shape contract (shared by the 5110 and 3310
 * fixtures): per-leg event counts, key names in fixture order, strictly
 * increasing non-overlapping per-leg offsets, and the keyless legs.
 * Absolute offsets are the measured per-model timing contract and live in
 * the fixture files, not here; each caller pins its leg counts, first
 * offsets (the arm-relative anchors the proof depends on) and the total
 * event count its proof's replay=NN/NN line must show. */
static void test_four_leg_fixture_at(const char *path,
                                       const FixtureLegExpect *legs,
                                       size_t n_legs, unsigned expect_total)
{
    static const char *const order[] = {
        "mt-call-1", "mo-call-1", "mo-sms-1", "mt-sms-1"
    };
    char *buf;
    const char *p;
    unsigned total = 0u;
    unsigned last_li = 0u;
    int have_last = 0;
    unsigned counts[4] = { 0u };
    unsigned long long last_after[4] = { 0u };
    unsigned long long last_end[4] = { 0u };
    unsigned seen[4] = { 0u };
    unsigned first_checked[4] = { 0u };
    char keyseq[4][512];
    memset(keyseq, 0, sizeof keyseq);
    buf = read_file_all(path, NULL);
    assert(buf);
    p = buf;
    while ((p = strchr(p, '{')) != NULL) {
        char leg[24] = { 0 };
        char key[8] = { 0 };
        unsigned long long after = 0u, hold = 0u;
        unsigned li;
        assert(scan_fixture_record(&p, leg, sizeof leg, &after, key,
                                  sizeof key, &hold));
        for (li = 0u; li < 4u; ++li)
            if (!strcmp(leg, order[li]))
                break;
        assert(li < 4u);
        if (have_last)
            assert(li >= last_li);
        last_li = li;
        have_last = 1;
        if (seen[li]) {
            assert(after > last_after[li]);
            assert(last_end[li] <= after);
        } else {
            seen[li] = 1u;
        }
        last_after[li] = after;
        last_end[li] = after + hold;
        counts[li]++;
        total++;
        if (!first_checked[li]) {
            first_checked[li] = 1u;
            for (size_t e = 0u; e < n_legs; ++e)
                if (!strcmp(legs[e].leg, leg))
                    assert(after == legs[e].first_after);
        }
        if (keyseq[li][0])
            assert(strlen(keyseq[li]) + strlen(key) + 2u <
                   sizeof keyseq[li]);
        if (keyseq[li][0])
            strcat(keyseq[li], ",");
        strcat(keyseq[li], key);
    }
    free(buf);
    assert(total == expect_total);
    for (size_t e = 0u; e < n_legs; ++e) {
        unsigned li;
        for (li = 0u; li < 4u; ++li)
            if (!strcmp(legs[e].leg, order[li]))
                break;
        assert(li < 4u);
        assert(counts[li] == legs[e].count);
        assert(!strcmp(keyseq[li], legs[e].keys));
    }
}

/* Four-leg proof replay (tests/fixtures/mixed-chain-4leg-replay-relative.json):
 * the 5110 choreography for one MT call, one MO call, one MT SMS and one
 * MO SMS — 37 events.  MT-SMS is keyless and the MO-SMS handover is
 * BTS-only, so no key may be queued past its verdict: MO-SMS ends at the
 * Send confirm. */
static void test_four_leg_fixture(void)
{
    static const FixtureLegExpect legs[] = {
        { "mt-call-1", 3u, 60000000u, "soft1,soft1,soft1" },
        { "mo-call-1", 6u, 10000000u, "1,2,3,4,5,soft1" },
        { "mt-sms-1", 0u, 0u, "" },
        { "mo-sms-1", 28u, 10000000u,
          "c,menu,down,soft1,down,down,soft1,4,4,3,3,5,5,5,5,5,5,6,6,6,"
          "soft1,soft1,1,2,3,4,5,soft1" },
    };
    test_four_leg_fixture_at(
        "tests/fixtures/mixed-chain-4leg-replay-relative.json",
        legs, sizeof legs / sizeof legs[0], 37u);
}

/* 3310 four-leg proof replay
 * (tests/fixtures/mixed-chain-4leg-replay-3310.json): the run-28 winning
 * macro — 33 events, replay=33/33, transitions=4.  Single-softkey
 * choreography: END (menu) tail on MO call, GUI-verbatim T9 composer
 * (menu straight from Write, 0.65M holds, sentence-case Hello), no
 * post-send exits (the BTS-only handover fires at release). */
static void test_four_leg_fixture_3310(void)
{
    static const FixtureLegExpect legs[] = {
        { "mt-call-1", 2u, 230000000u, "soft1,soft1" },
        { "mo-call-1", 13u, 70000000u,
          "1,2,3,4,5,soft1,c,up,down,1,soft1,soft1,c" },
        { "mo-sms-1", 18u, 10000000u,
          "c,menu,down,menu,menu,4,3,5,5,6,menu,menu,1,2,3,4,5,menu" },
        { "mt-sms-1", 0u, 0u, "" },
    };
    test_four_leg_fixture_at("tests/fixtures/mixed-chain-4leg-replay-3310.json",
                             legs, sizeof legs / sizeof legs[0], 33u);
}

static void test_mo_auto_arm_no_knobs(void)
{
    /* No MO* knob + no other harness: arm at start, re-arm after every
     * completion, deterministically (completion counter advances exactly
     * once per observed completion). */
    GsmMoAutoArm p;
    gsm_mo_auto_arm_init(&p, 0, 0, 0);
    assert(gsm_mo_auto_arm_mode(&p));
    assert(gsm_mo_auto_arm_should_arm(&p));
    assert(!gsm_mo_auto_arm_should_rearm(&p));
    /* A completion before the arm is not a completion. */
    gsm_mo_auto_arm_observe_complete(&p);
    assert(p.completions == 0u);
    assert(!gsm_mo_auto_arm_should_rearm(&p));
    gsm_mo_auto_arm_armed(&p);
    assert(!gsm_mo_auto_arm_should_arm(&p));
    gsm_mo_auto_arm_observe_complete(&p);
    assert(p.completions == 1u);
    assert(gsm_mo_auto_arm_should_rearm(&p));
    gsm_mo_auto_arm_rearmed(&p);
    assert(!gsm_mo_auto_arm_should_rearm(&p));
    assert(!gsm_mo_auto_arm_should_arm(&p));
    /* Second completion re-arms identically: unbounded within the run. */
    gsm_mo_auto_arm_observe_complete(&p);
    assert(p.completions == 2u);
    assert(gsm_mo_auto_arm_should_rearm(&p));
    gsm_mo_auto_arm_rearmed(&p);
    assert(!gsm_mo_auto_arm_should_rearm(&p));
    /* NULL policy fails closed. */
    assert(!gsm_mo_auto_arm_mode(NULL));
    assert(!gsm_mo_auto_arm_should_arm(NULL));
    assert(!gsm_mo_auto_arm_should_rearm(NULL));
}

static void test_mo_auto_arm_manual_path(void)
{
    /* ANY MO* knob passed (or another harness active): the policy stays
     * disengaged and the frontend follows the historical knob-driven
     * path untouched — arm/complete/rearm observations are all ignored. */
    GsmMoAutoArm p;
    gsm_mo_auto_arm_init(&p, 1, 0, 0);
    assert(!gsm_mo_auto_arm_mode(&p));
    assert(!gsm_mo_auto_arm_should_arm(&p));
    gsm_mo_auto_arm_armed(&p);
    assert(p.armed == 0u);
    gsm_mo_auto_arm_observe_complete(&p);
    assert(p.completions == 0u);
    assert(!gsm_mo_auto_arm_should_rearm(&p));
    gsm_mo_auto_arm_rearmed(&p);
    assert(p.completions == 0u);
    /* Another harness owns the P1 stream: manual too. */
    gsm_mo_auto_arm_init(&p, 0, 1, 0);
    assert(!gsm_mo_auto_arm_mode(&p));
    assert(!gsm_mo_auto_arm_should_arm(&p));
    gsm_mo_auto_arm_armed(&p);
    gsm_mo_auto_arm_observe_complete(&p);
    assert(p.completions == 0u);
    assert(!gsm_mo_auto_arm_should_rearm(&p));
    /* Both signals: still manual. */
    gsm_mo_auto_arm_init(&p, 1, 1, 0);
    assert(!gsm_mo_auto_arm_mode(&p));
}

static void test_mo_auto_arm_sms_instance(void)
{
    /* The SMS adapter owns a second policy instance with its own
     * arm/complete/rearm state: full lifecycle, then independence of two
     * engaged instances under interleaved observations. */
    GsmMoAutoArm sms;
    GsmMoAutoArm call;
    gsm_mo_auto_arm_init(&sms, 0, 0, 0);
    assert(gsm_mo_auto_arm_mode(&sms));
    assert(gsm_mo_auto_arm_should_arm(&sms));
    gsm_mo_auto_arm_armed(&sms);
    assert(!gsm_mo_auto_arm_should_arm(&sms));
    assert(!gsm_mo_auto_arm_should_rearm(&sms));
    gsm_mo_auto_arm_observe_complete(&sms);
    assert(sms.completions == 1u);
    assert(gsm_mo_auto_arm_should_rearm(&sms));
    gsm_mo_auto_arm_rearmed(&sms);
    assert(!gsm_mo_auto_arm_should_rearm(&sms));
    /* Second SMS completion re-arms identically. */
    gsm_mo_auto_arm_observe_complete(&sms);
    assert(sms.completions == 2u);
    assert(gsm_mo_auto_arm_should_rearm(&sms));
    gsm_mo_auto_arm_rearmed(&sms);

    /* Independence: a call completion advances only the call instance,
     * an SMS completion only the SMS instance. */
    gsm_mo_auto_arm_init(&call, 0, 0, 0);
    gsm_mo_auto_arm_init(&sms, 0, 0, 0);
    gsm_mo_auto_arm_armed(&call);
    gsm_mo_auto_arm_observe_complete(&call);
    assert(call.completions == 1u);
    assert(gsm_mo_auto_arm_should_rearm(&call));
    assert(sms.completions == 0u);
    assert(!gsm_mo_auto_arm_should_rearm(&sms));
    assert(gsm_mo_auto_arm_should_arm(&sms));
    gsm_mo_auto_arm_rearmed(&call);
    gsm_mo_auto_arm_armed(&sms);
    gsm_mo_auto_arm_observe_complete(&sms);
    assert(sms.completions == 1u);
    assert(gsm_mo_auto_arm_should_rearm(&sms));
    assert(call.completions == 1u);
    assert(!gsm_mo_auto_arm_should_rearm(&call));

    /* SMS-side disengagement: any MO* knob (including the SMS knobs) or
     * another P1 owner keeps the SMS instance manual while observations
     * on it disturb nothing. */
    gsm_mo_auto_arm_init(&sms, 1, 0, 0);
    assert(!gsm_mo_auto_arm_mode(&sms));
    assert(!gsm_mo_auto_arm_should_arm(&sms));
    gsm_mo_auto_arm_armed(&sms);
    gsm_mo_auto_arm_observe_complete(&sms);
    assert(sms.completions == 0u);
    assert(!gsm_mo_auto_arm_should_rearm(&sms));
    gsm_mo_auto_arm_init(&sms, 0, 1, 0);
    assert(!gsm_mo_auto_arm_mode(&sms));
    gsm_mo_auto_arm_armed(&sms);
    gsm_mo_auto_arm_observe_complete(&sms);
    assert(sms.completions == 0u);
    assert(sms.armed == 0u);
    assert(!gsm_mo_auto_arm_should_rearm(&sms));
}

/* The leg-descriptor table is the single source of the leg policy:
 * every enum leg has exactly one descriptor, names are unique and match
 * the pinned enum-order contract, the derived verdict counts equal the
 * 10-transition/9-baseline pins, and the per-leg kind/cause policy is
 * exactly the proven one (6 call legs, reject=17, no-answer=19). */
static void test_leg_table_consistency(void)
{
    static const char *const order[] = {
        "mt-call-1", "mo-call-1", "mo-sms-1", "mt-sms-1"
    };
    static const uint8_t want_call[] = {
        1u, 1u, 0u, 0u
    };
    static const uint8_t want_negative[] = {
        0u, 0u, 0u, 0u
    };
    static const uint8_t want_cause[] = {
        0u, 0u, 0u, 0u
    };
    const GsmMixedLegDescriptor *table;
    unsigned n = 0u;
    unsigned seen[GSM_MIXED_LEG_COUNT];
    memset(seen, 0, sizeof seen);
    table = gsm_mixed_leg_table(&n);
    assert(table);
    assert(gsm_mixed_leg_table(NULL) == table);
    assert(n == GSM_MIXED_LEG_COUNT);
    assert(n == sizeof order / sizeof order[0]);
    assert(n == 4u);
    /* Derived verdict counts equal the historical pins. */
    assert(gsm_mixed_leg_expected_transitions() == 4u);
    assert(gsm_mixed_leg_expected_baselines() == 3u);
    assert(gsm_mixed_leg_expected_transitions() == n);
    assert(gsm_mixed_leg_expected_baselines() == n - 1u);
    for (unsigned i = 0u; i < n; ++i) {
        GsmMixedLeg leg = (GsmMixedLeg)i;
        const GsmMixedLegDescriptor *d = gsm_mixed_leg_descriptor(leg);
        GsmMixedLeg parsed = GSM_MIXED_LEG_FAILED;
        assert(d);
        assert(d == &table[i]);
        assert(d->leg == leg);
        assert(d->name);
        /* Exactly one descriptor per enum leg. */
        assert((unsigned)d->leg < n);
        assert(seen[(unsigned)d->leg] == 0u);
        seen[(unsigned)d->leg] = 1u;
        /* Pinned order contract: table position == enum value, names
         * stable, and leg_name() serves the same strings. */
        assert(!strcmp(d->name, order[i]));
        assert(!strcmp(gsm_mixed_chain_leg_name(leg), order[i]));
        /* Kind/cause policy per leg. */
        assert((uint8_t)(gsm_mixed_leg_is_call_leg(leg) != 0) ==
               want_call[i]);
        assert((uint8_t)(gsm_mixed_leg_is_negative_leg(leg) != 0) ==
               want_negative[i]);
        assert((uint8_t)(d->is_call != 0) == want_call[i]);
        assert((uint8_t)(d->is_negative != 0) == want_negative[i]);
        assert(gsm_mixed_leg_expected_cause(leg) == want_cause[i]);
        assert(d->expected_cause == want_cause[i]);
        /* Replay-name round trip through the table. */
        assert(gsm_mixed_leg_parse(d->name, &parsed));
        assert(parsed == leg);
    }
    for (unsigned i = 0u; i < n; ++i)
        assert(seen[i] == 1u);
    /* Names unique across the table. */
    for (unsigned i = 0u; i < n; ++i)
        for (unsigned j = i + 1u; j < n; ++j)
            assert(strcmp(table[i].name, table[j].name));
    /* Chain states are not legs: no descriptor, no call/cause policy,
     * no replay name. */
    assert(!gsm_mixed_leg_descriptor(GSM_MIXED_LEG_DONE));
    assert(!gsm_mixed_leg_descriptor(GSM_MIXED_LEG_FAILED));
    assert(!gsm_mixed_leg_descriptor((GsmMixedLeg)99));
    assert(!gsm_mixed_leg_is_call_leg(GSM_MIXED_LEG_DONE));
    assert(!gsm_mixed_leg_is_negative_leg(GSM_MIXED_LEG_FAILED));
    assert(gsm_mixed_leg_expected_cause(GSM_MIXED_LEG_DONE) == 0u);
    assert(!strcmp(gsm_mixed_chain_leg_name(GSM_MIXED_LEG_DONE), "done"));
    assert(!strcmp(gsm_mixed_chain_leg_name(GSM_MIXED_LEG_FAILED),
                   "failed"));
    {
        GsmMixedLeg parsed = GSM_MIXED_LEG_MT_CALL_1;
        assert(!gsm_mixed_leg_parse("done", &parsed));
        assert(!gsm_mixed_leg_parse("failed", &parsed));
        assert(!gsm_mixed_leg_parse("mt-call-3", &parsed));
        /* Removed ten-leg names no longer resolve. */
        assert(!gsm_mixed_leg_parse("mt-call-2", &parsed));
        assert(!gsm_mixed_leg_parse("mo-call-2", &parsed));
        assert(!gsm_mixed_leg_parse("mt-sms-2", &parsed));
        assert(!gsm_mixed_leg_parse("mo-sms-2", &parsed));
        assert(!gsm_mixed_leg_parse("mt-call-reject", &parsed));
        assert(!gsm_mixed_leg_parse("mt-call-noanswer", &parsed));
        assert(!gsm_mixed_leg_parse("", &parsed));
        assert(!gsm_mixed_leg_parse(NULL, &parsed));
        assert(!gsm_mixed_leg_parse("mt-call-1", NULL));
        /* Failed parses leave the output untouched. */
        assert(parsed == GSM_MIXED_LEG_MT_CALL_1);
    }
}

/* GSM_MO_AUTO=0 (parsed to auto_disabled=1) forces the manual path
 * under every knob/harness combination — even with no knobs and no
 * other harness.  With auto_disabled=0 the current truth table is
 * preserved exactly (auto iff no knobs and no other harness). */
static void test_mo_auto_override_matrix(void)
{
    GsmMoAutoArm p;
    for (int knobs = 0; knobs <= 1; ++knobs) {
        for (int other = 0; other <= 1; ++other) {
            gsm_mo_auto_arm_init(&p, knobs, other, 1);
            assert(!gsm_mo_auto_arm_mode(&p));
            assert(!gsm_mo_auto_arm_should_arm(&p));
            gsm_mo_auto_arm_armed(&p);
            assert(p.armed == 0u);
            gsm_mo_auto_arm_observe_complete(&p);
            assert(p.completions == 0u);
            assert(!gsm_mo_auto_arm_should_rearm(&p));
            gsm_mo_auto_arm_rearmed(&p);
            assert(p.completions == 0u);
            assert(!gsm_mo_auto_arm_should_rearm(&p));
        }
    }
    /* Unset-equivalent input preserves the current truth table. */
    gsm_mo_auto_arm_init(&p, 0, 0, 0);
    assert(gsm_mo_auto_arm_mode(&p));
    assert(gsm_mo_auto_arm_should_arm(&p));
    gsm_mo_auto_arm_init(&p, 1, 0, 0);
    assert(!gsm_mo_auto_arm_mode(&p));
    gsm_mo_auto_arm_init(&p, 0, 1, 0);
    assert(!gsm_mo_auto_arm_mode(&p));
    gsm_mo_auto_arm_init(&p, 1, 1, 0);
    assert(!gsm_mo_auto_arm_mode(&p));
}

/* The frontend maps the GSM_MO_AUTO value through this parser: only the
 * exact string "0" disables auto.  Unset (NULL) and any other value —
 * including "1": there is no force-on mode — behave as unset. */
static void test_mo_auto_parse_override(void)
{
    assert(gsm_mo_auto_parse_override(NULL) == 0);
    assert(gsm_mo_auto_parse_override("") == 0);
    assert(gsm_mo_auto_parse_override("0") == 1);
    assert(gsm_mo_auto_parse_override("1") == 0);
    assert(gsm_mo_auto_parse_override("00") == 0);
    assert(gsm_mo_auto_parse_override(" 0") == 0);
    assert(gsm_mo_auto_parse_override("0 ") == 0);
    assert(gsm_mo_auto_parse_override("false") == 0);
    assert(gsm_mo_auto_parse_override("off") == 0);
}

/* The model-keyed glyph table is the single source of the editor-gate
 * masks: every supported model has a named entry with both masks, the
 * row counts are sane, cross-model masks differ (the keying matters),
 * and the gate resolver maps each active model to its own entry. */
static void test_mo_glyph_table_consistency(void)
{
    const GsmMoGlyphEntry *table;
    unsigned n = 0u;
    table = gsm_mo_glyph_table(&n);
    assert(table);
    assert(gsm_mo_glyph_table(NULL) == table);
    assert(n == GSM_MO_GLYPH_MODEL_COUNT);
    assert(n == 2u);
    assert(GSM_MO_GLYPH_MENU_ROWS == 7u);
    assert(GSM_MO_GLYPH_OPTIONS_ROWS == 8u);
    assert(strcmp(table[0].name, table[1].name) != 0);
    for (unsigned i = 0u; i < n; ++i) {
        GsmMoGlyphModel model = (GsmMoGlyphModel)i;
        const GsmMoGlyphEntry *d = gsm_mo_glyph_for_model(model);
        assert(d);
        assert(d == &table[i]);
        assert(d->model == model);
        assert(d->name && d->name[0]);
        /* Every supported model carries both masks. */
        assert(d->menu);
        assert(d->options);
    }
    /* Cross-model masks differ: resolving the wrong model would gate
     * wrong — first-row pins plus a full-row difference scan. */
    assert(table[0].menu[0] == 0x1040000u);
    assert(table[1].menu[0] == 0x2080000u);
    assert(table[0].options[0] == UINT64_C(0x3C03300000));
    assert(table[1].options[0] == UINT64_C(0x1E019800000));
    {
        int menu_diff = 0;
        int options_diff = 0;
        for (unsigned r = 0u; r < GSM_MO_GLYPH_MENU_ROWS; ++r)
            menu_diff |= table[0].menu[r] != table[1].menu[r];
        for (unsigned r = 0u; r < GSM_MO_GLYPH_OPTIONS_ROWS; ++r)
            options_diff |= table[0].options[r] != table[1].options[r];
        assert(menu_diff);
        assert(options_diff);
    }
    /* The gate resolves the active model; unknown models fail closed. */
    assert(gsm_mo_glyph_for_model(GSM_MO_GLYPH_MODEL_5110)->menu ==
           table[GSM_MO_GLYPH_MODEL_5110].menu);
    assert(gsm_mo_glyph_for_model(GSM_MO_GLYPH_MODEL_NSM)->options ==
           table[GSM_MO_GLYPH_MODEL_NSM].options);
    assert(!gsm_mo_glyph_for_model(GSM_MO_GLYPH_MODEL_COUNT));
    assert(!gsm_mo_glyph_for_model((GsmMoGlyphModel)99));
}

static void test_release_before_final_replay_key(void)
{
    ReplayEvt events[] = {
        { .relative = 1, .has_leg = 1, .leg = GSM_MIXED_LEG_MO_CALL_1 },
        { .relative = 1, .has_leg = 1, .leg = GSM_MIXED_LEG_MO_SMS_1 }
    };
    ProvenanceTimeline tl = { .evts = events, .n = 2 };
    /* A released call can precede the final C press. Keep its scenario
     * selected until both physical key edges have run, without moving C. */
    assert(!provenance_timeline_leg_drained(&tl, GSM_MIXED_LEG_MO_CALL_1));
    tl.i = 1;
    tl.down = 1;
    assert(!provenance_timeline_leg_drained(&tl, GSM_MIXED_LEG_MO_CALL_1));
    tl.down = 0;
    assert(provenance_timeline_leg_drained(&tl, GSM_MIXED_LEG_MO_CALL_1));
    assert(!provenance_timeline_leg_drained(&tl, GSM_MIXED_LEG_MO_SMS_1));
    tl.i = 2;
    assert(provenance_timeline_leg_drained(&tl, GSM_MIXED_LEG_MO_SMS_1));
    tl.invalid = 1;
    assert(!provenance_timeline_leg_drained(&tl, GSM_MIXED_LEG_MO_SMS_1));
    tl.invalid = 0;
    tl.i = 0;
    assert(!provenance_timeline_leg_drained(&tl, GSM_MIXED_LEG_MO_SMS_1));
    tl.i = 3;
    assert(!provenance_timeline_leg_drained(&tl, GSM_MIXED_LEG_MO_SMS_1));
}

int main(void)
{
    test_release_before_final_replay_key();
    test_leg_table_consistency();
    test_fail_closed_gates();
    test_stream_owner_and_floors();
    test_exact_four_leg_order();
    test_config_identity_and_generation_floors();
    test_explicit_abort();
    test_call_requires_active_evidence();
    test_mt_sms_last_bts_only_completion();
    test_native_generation_frozen_equals_epoch();
    test_four_leg_order_has_no_negative_legs();
    test_mo_auto_arm_no_knobs();
    test_mo_auto_arm_manual_path();
    test_mo_auto_arm_sms_instance();
    test_mo_auto_override_matrix();
    test_mo_auto_parse_override();
    test_mo_glyph_table_consistency();
    test_per_model_fixtures();
    test_four_leg_fixture();
    test_four_leg_fixture_3310();
    puts("gsm mixed chain tests: PASS");
    return 0;
}
