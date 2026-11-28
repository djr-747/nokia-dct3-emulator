#include "harness/mixed_chain.h"

#include <string.h>

/* The leg policy, in one place.  Entry order is the chain order and
 * doubles as the enum order (leg value == table index); both are pinned
 * stable by unit test. */
static const GsmMixedLegDescriptor kLegTable[] = {
    { GSM_MIXED_LEG_MT_CALL_1, "mt-call-1", 1u, 0u, 0u },
    { GSM_MIXED_LEG_MO_CALL_1, "mo-call-1", 1u, 0u, 0u },
    { GSM_MIXED_LEG_MO_SMS_1, "mo-sms-1", 0u, 0u, 0u },
    { GSM_MIXED_LEG_MT_SMS_1, "mt-sms-1", 0u, 0u, 0u },
};

static unsigned leg_table_count(void)
{
    return (unsigned)(sizeof kLegTable / sizeof kLegTable[0]);
}

const GsmMixedLegDescriptor *gsm_mixed_leg_table(unsigned *n_out)
{
    if (n_out)
        *n_out = leg_table_count();
    return kLegTable;
}

const GsmMixedLegDescriptor *gsm_mixed_leg_descriptor(GsmMixedLeg leg)
{
    unsigned n = leg_table_count();
    for (unsigned i = 0u; i < n; ++i) {
        if (kLegTable[i].leg == leg)
            return &kLegTable[i];
    }
    return NULL;
}

unsigned gsm_mixed_leg_expected_transitions(void)
{
    return leg_table_count();
}

unsigned gsm_mixed_leg_expected_baselines(void)
{
    unsigned n = leg_table_count();
    return n ? n - 1u : 0u;
}

int gsm_mixed_leg_is_call_leg(GsmMixedLeg leg)
{
    const GsmMixedLegDescriptor *d = gsm_mixed_leg_descriptor(leg);
    return d && d->is_call;
}

int gsm_mixed_leg_is_negative_leg(GsmMixedLeg leg)
{
    const GsmMixedLegDescriptor *d = gsm_mixed_leg_descriptor(leg);
    return d && d->is_negative;
}

uint8_t gsm_mixed_leg_expected_cause(GsmMixedLeg leg)
{
    const GsmMixedLegDescriptor *d = gsm_mixed_leg_descriptor(leg);
    return (d && d->is_negative) ? d->expected_cause : 0u;
}

int gsm_mixed_leg_parse(const char *name, GsmMixedLeg *out)
{
    unsigned n = leg_table_count();
    if (!name || !out)
        return 0;
    for (unsigned i = 0u; i < n; ++i) {
        if (!strcmp(name, kLegTable[i].name)) {
            *out = kLegTable[i].leg;
            return 1;
        }
    }
    return 0;
}

void gsm_mixed_chain_init(GsmMixedChain *c)
{
    if (!c)
        return;
    memset(c, 0, sizeof *c);
    c->leg = kLegTable[0].leg;
}

int gsm_mixed_chain_start(GsmMixedChain *c)
{
    if (!c || c->started || c->failed || c->complete)
        return 0;
    c->started = 1u;
    c->leg = kLegTable[0].leg;
    c->reason = GSM_MIXED_REASON_NONE;
    return 1;
}

int gsm_mixed_chain_arm(GsmMixedChain *c)
{
    if (!c || !c->started || c->failed || c->complete || c->armed ||
        c->baseline_pending)
        return 0;
    c->armed = 1u;
    c->reason = GSM_MIXED_REASON_NONE;
    return 1;
}

void gsm_mixed_chain_fail(GsmMixedChain *c, GsmMixedReason reason)
{
    if (!c || c->complete)
        return;
    c->failed = 1u;
    c->armed = 0u;
    c->baseline_pending = 0u;
    c->leg = GSM_MIXED_LEG_FAILED;
    c->reason = reason == GSM_MIXED_REASON_NONE
        ? GSM_MIXED_REASON_BAD_ARGUMENT : reason;
}

static int route_common(GsmMixedChain *c, GsmMixedStream stream,
                        uint64_t sequence, uint64_t source)
{
    if (!c || !c->started || c->failed || c->complete) {
        if (c && !c->failed)
            c->reason = GSM_MIXED_REASON_NOT_ARMED;
        return 0;
    }
    if (!c->armed) {
        c->reason = GSM_MIXED_REASON_NOT_ARMED;
        return 0;
    }
    if (!sequence) {
        c->reason = stream == GSM_MIXED_STREAM_P1
            ? GSM_MIXED_REASON_STALE_P1 : GSM_MIXED_REASON_STALE_NATIVE;
        return 0;
    }
    /* Validate every provenance floor before mutating any cursor.  A stale
     * source must not consume a fresh P1/native sequence. */
    if (stream == GSM_MIXED_STREAM_P1) {
        if (sequence <= c->owner.p1_floor || sequence <= c->p1_last) {
            c->reason = GSM_MIXED_REASON_STALE_P1;
            return 0;
        }
    } else {
        if (sequence <= c->owner.native_floor || sequence <= c->native_last) {
            c->reason = GSM_MIXED_REASON_STALE_NATIVE;
            return 0;
        }
    }
    if (source) {
        if (source <= c->owner.source_floor || source <= c->source_last) {
            c->reason = GSM_MIXED_REASON_STALE_SOURCE;
            return 0;
        }
    }
    if (stream == GSM_MIXED_STREAM_P1)
        c->p1_last = sequence;
    else
        c->native_last = sequence;
    if (source)
        c->source_last = source;
    c->reason = GSM_MIXED_REASON_NONE;
    return 1;
}

int gsm_mixed_chain_route_p1(GsmMixedChain *c, const CobbaRfP1Event *e)
{
    uint64_t source = 0u;
    int routed;
    if (!e)
        return 0;
    /* UL metadata is the only P1 source identity available in this ABI.  A
     * zero source is intentionally treated as absent, not manufactured. */
    if (e->type == COBBA_RF_P1_UL_BLOCK)
        source = e->ul.meta.source_seq;
    routed = route_common(c, GSM_MIXED_STREAM_P1, e->sequence, source);
    if (routed && e->type == COBBA_RF_P1_ASSIGNMENT &&
        e->assignment_generation != 0u) {
        /* Uplink source domains restart with each assignment: the UL
         * decoder numbers blocks within the current receive assignment,
         * so a fresh generation always starts below the previous leg's
         * committed floor.  Without a reset every post-handoff SABM
         * (and every later UL on the new channel) trips STALE_SOURCE
         * and the new leg starves while the air exchange succeeds.
         * Generation mismatch stays the precise stale guard: the
         * adapters still reject blocks from a superseded assignment. */
        c->source_last = 0u;
        c->owner.source_floor = 0u;
    }
    return routed;
}

int gsm_mixed_chain_route_native(GsmMixedChain *c,
                                 const NativeD2mReport *r)
{
    if (!r)
        return 0;
    return route_common(c, GSM_MIXED_STREAM_NATIVE, r->sequence, 0u);
}

static int physical_clear(const GsmMixedLegStatus *s)
{
    return s && !s->page_pending && !s->page_air_pending &&
           !s->sdcch_pending && !s->sdcch_air_pending &&
           !s->facch_pending && !s->facch_air_pending &&
           !s->sacch_pending && !s->sacch_air_pending;
}

static int call_leg(GsmMixedLeg leg)
{
    return gsm_mixed_leg_is_call_leg(leg);
}

/* Negative legs clear without ever reaching ACTIVE: no audio milestone is
 * possible, so the exact CC cause is the completion evidence instead. */
static int negative_leg(GsmMixedLeg leg)
{
    return gsm_mixed_leg_is_negative_leg(leg);
}

static uint8_t negative_cause(GsmMixedLeg leg)
{
    return gsm_mixed_leg_expected_cause(leg);
}

int gsm_mixed_chain_observe_complete(GsmMixedChain *c,
                                     const GsmMixedLegStatus *s)
{
    if (!c || !s || !c->started || c->failed || c->complete) {
        if (c && !c->failed)
            c->reason = GSM_MIXED_REASON_BAD_ARGUMENT;
        return 0;
    }
    if (!c->armed) {
        c->reason = GSM_MIXED_REASON_NOT_ARMED;
        return 0;
    }
    if (!s->armed) {
        c->reason = GSM_MIXED_REASON_NOT_ARMED;
        return 0;
    }
    if (s->leg != c->leg) {
        c->reason = GSM_MIXED_REASON_LEG_ORDER;
        return 0;
    }
    if (!s->protocol_complete || !s->physical_complete) {
        c->reason = GSM_MIXED_REASON_NOT_COMPLETE;
        return 0;
    }
    if (!s->ui_complete || !s->persistence_complete) {
        c->reason = GSM_MIXED_REASON_NOT_COMPLETE;
        return 0;
    }
    if (call_leg(s->leg) && !negative_leg(s->leg) && !s->active_evidence) {
        c->reason = GSM_MIXED_REASON_NOT_COMPLETE;
        return 0;
    }
    if (negative_leg(s->leg) &&
        (s->active_evidence || !s->clear_cause_valid ||
         s->clear_cause != negative_cause(s->leg))) {
        c->reason = GSM_MIXED_REASON_NOT_COMPLETE;
        return 0;
    }
    if (s->serving_state != s->serving_reg_value) {
        c->reason = GSM_MIXED_REASON_SERVING_NOT_IDLE;
        return 0;
    }
    /* Teardown leaves the last native generation visible and frozen: the
     * radio reports invalid with the generation equal to the leg's epoch,
     * and no newer config can exist yet (the next assignment only happens
     * after this handoff).  Demanding a strictly newer radio generation
     * deadlocks every leg; only a regressed generation fails.  This mirrors
     * the assignment twin below, which likewise requires invalid alone. */
    if (s->native_valid || s->native_generation < s->native_config_epoch) {
        c->reason = GSM_MIXED_REASON_NATIVE_STILL_VALID;
        return 0;
    }
    if (s->assignment_valid) {
        c->reason = GSM_MIXED_REASON_ASSIGNMENT_STILL_VALID;
        return 0;
    }
    if (!physical_clear(s)) {
        c->reason = GSM_MIXED_REASON_PHYSICAL_LEDGER_BUSY;
        return 0;
    }
    if (!s->p1_sequence || s->p1_sequence <= c->owner.p1_floor ||
        !s->native_sequence || s->native_sequence <= c->owner.native_floor ||
        !s->source_sequence || s->source_sequence <= c->owner.source_floor) {
        c->reason = GSM_MIXED_REASON_STALE_SOURCE;
        return 0;
    }
    /* SDCCH SMS transactions carry no firmware-native radio config: the
     * BTS validly issues their assignments with a zero native epoch.
     * Their freshness is proven by assignment_generation (above) plus the
     * advancing stream sequences; the native-epoch advancement rule
     * applies to call (TCH/native-radio) legs only. */
    if (!s->assignment_generation ||
        s->assignment_generation <= c->assignment_floor ||
        !s->config_epoch ||
        (c->config_floor && s->config_epoch != c->config_floor) ||
        (call_leg(s->leg) &&
         (!s->native_config_epoch ||
          s->native_config_epoch <= c->native_config_floor))) {
        c->reason = GSM_MIXED_REASON_LEG_ORDER;
        return 0;
    }
    if (s->p1_sequence > c->p1_last)
        c->p1_last = s->p1_sequence;
    if (s->native_sequence > c->native_last)
        c->native_last = s->native_sequence;
    if (s->source_sequence > c->source_last)
        c->source_last = s->source_sequence;
    c->owner.p1_floor = c->p1_last;
    c->owner.native_floor = c->native_last;
    c->owner.source_floor = c->source_last;
    c->assignment_floor = s->assignment_generation;
    c->config_floor = s->config_epoch;
    if (call_leg(s->leg))
        c->native_config_floor = s->native_config_epoch;
    c->transitions++;
    c->armed = 0u;
    {
        /* Advance by table position: the last descriptor completes the
         * chain, any other advances to the next descriptor's leg. */
        const GsmMixedLegDescriptor *d = gsm_mixed_leg_descriptor(c->leg);
        unsigned n = leg_table_count();
        if (d && (unsigned)(d - kLegTable) + 1u < n) {
            c->leg = (d + 1)->leg;
            c->baseline_pending = 1u;
        } else {
            c->leg = GSM_MIXED_LEG_DONE;
            c->complete = 1u;
        }
    }
    c->reason = GSM_MIXED_REASON_NONE;
    return 1;
}

int gsm_mixed_chain_baseline_done(GsmMixedChain *c)
{
    if (!c || !c->started || c->failed || c->complete ||
        !c->baseline_pending)
        return 0;
    c->baseline_pending = 0u;
    c->baseline_count++;
    c->reason = GSM_MIXED_REASON_NONE;
    return 1;
}

GsmMixedLeg gsm_mixed_chain_leg(const GsmMixedChain *c)
{
    return c ? c->leg : GSM_MIXED_LEG_FAILED;
}

const char *gsm_mixed_chain_leg_name(GsmMixedLeg leg)
{
    const GsmMixedLegDescriptor *d = gsm_mixed_leg_descriptor(leg);
    if (d)
        return d->name;
    switch (leg) {
    case GSM_MIXED_LEG_DONE: return "done";
    case GSM_MIXED_LEG_FAILED: return "failed";
    default: return "unknown";
    }
}

const char *gsm_mixed_chain_reason_name(GsmMixedReason reason)
{
    switch (reason) {
    case GSM_MIXED_REASON_NONE: return "none";
    case GSM_MIXED_REASON_BAD_ARGUMENT: return "bad-argument";
    case GSM_MIXED_REASON_NOT_ARMED: return "not-armed";
    case GSM_MIXED_REASON_STALE_P1: return "stale-p1";
    case GSM_MIXED_REASON_STALE_NATIVE: return "stale-native";
    case GSM_MIXED_REASON_STALE_SOURCE: return "stale-source";
    case GSM_MIXED_REASON_NOT_COMPLETE: return "not-complete";
    case GSM_MIXED_REASON_SERVING_NOT_IDLE: return "serving-not-idle";
    case GSM_MIXED_REASON_NATIVE_STILL_VALID: return "native-still-valid";
    case GSM_MIXED_REASON_ASSIGNMENT_STILL_VALID: return "assignment-still-valid";
    case GSM_MIXED_REASON_PHYSICAL_LEDGER_BUSY: return "physical-ledger-busy";
    case GSM_MIXED_REASON_LEG_ORDER: return "leg-order";
    default: return "unknown";
    }
}

int gsm_mixed_chain_done(const GsmMixedChain *c)
{
    return c && c->complete;
}

int gsm_mixed_chain_failed(const GsmMixedChain *c)
{
    return c && c->failed;
}

int gsm_mo_auto_parse_override(const char *env_value)
{
    return env_value && !strcmp(env_value, "0");
}

void gsm_mo_auto_arm_init(GsmMoAutoArm *p, int mo_knobs_present,
                          int other_harness, int auto_disabled)
{
    if (!p)
        return;
    memset(p, 0, sizeof *p);
    p->auto_mode =
        (!auto_disabled && !mo_knobs_present && !other_harness) ? 1u : 0u;
}

int gsm_mo_auto_arm_mode(const GsmMoAutoArm *p)
{
    return p && p->auto_mode;
}

int gsm_mo_auto_arm_should_arm(const GsmMoAutoArm *p)
{
    return p && p->auto_mode && !p->armed && !p->rearm_pending;
}

void gsm_mo_auto_arm_armed(GsmMoAutoArm *p)
{
    if (!p || !p->auto_mode)
        return;
    p->armed = 1u;
}

void gsm_mo_auto_arm_observe_complete(GsmMoAutoArm *p)
{
    if (!p || !p->auto_mode || !p->armed)
        return;
    p->completions++;
    p->rearm_pending = 1u;
}

int gsm_mo_auto_arm_should_rearm(const GsmMoAutoArm *p)
{
    return p && p->auto_mode && p->armed && p->rearm_pending;
}

void gsm_mo_auto_arm_rearmed(GsmMoAutoArm *p)
{
    if (!p || !p->auto_mode)
        return;
    p->rearm_pending = 0u;
}

/* Standby Menu label, Family-B centered at x=28..53, y=40..46. */
static const uint32_t kGlyphMenu5110[GSM_MO_GLYPH_MENU_ROWS] = {
    0x1040000u, 0x18C0000u, 0x1DCE79Bu, 0x1FDB6DBu,
    0x1ADF6DBu, 0x18D86DBu, 0x18CF6CFu };
/* Standby Menu label, NSM left-aligned at x=0..25, y=40..46 (6110
 * REPLAYSHOT capture; corroborated on a second run + exit-probe final). */
static const uint32_t kGlyphMenuNsm[GSM_MO_GLYPH_MENU_ROWS] = {
    0x2080000u, 0x3180000u, 0x3B9CF36u, 0x3FB6DB6u,
    0x35BEDB6u, 0x31B0DB6u, 0x319ED9Eu };
/* Editor Options label, Family-B at x=20..61, y=40..47 (stock MO-SMS
 * editor screen proof from /tmp/5110-m1-rerun-20260901/final.pgm). */
static const uint64_t kGlyphOptions5110[GSM_MO_GLYPH_OPTIONS_ROWS] = {
    UINT64_C(0x3C03300000), UINT64_C(0x6603000000),
    UINT64_C(0x66F3B39E38), UINT64_C(0x66DB36DB60),
    UINT64_C(0x66DB36DB78), UINT64_C(0x66F336DB18),
    UINT64_C(0x3CC1B39B70), UINT64_C(0xC0000000) };
/* Editor Options label, NSM left-aligned at x=0..41, y=40..47 (6110
 * REPLAYSHOT capture; ABC/HELLO above match both layouts verbatim). */
static const uint64_t kGlyphOptionsNsm[GSM_MO_GLYPH_OPTIONS_ROWS] = {
    UINT64_C(0x1E019800000), UINT64_C(0x33018000000),
    UINT64_C(0x3379D9CF1C0), UINT64_C(0x336D9B6DB00),
    UINT64_C(0x336D9B6DBC0), UINT64_C(0x33799B6D8C0),
    UINT64_C(0x1E60D9CDB80), UINT64_C(0x00600000000) };

static const GsmMoGlyphEntry kGlyphTable[] = {
    { GSM_MO_GLYPH_MODEL_5110, "5110", kGlyphMenu5110, kGlyphOptions5110 },
    { GSM_MO_GLYPH_MODEL_NSM, "nsm", kGlyphMenuNsm, kGlyphOptionsNsm },
};

static unsigned glyph_table_count(void)
{
    return (unsigned)(sizeof kGlyphTable / sizeof kGlyphTable[0]);
}

const GsmMoGlyphEntry *gsm_mo_glyph_table(unsigned *n_out)
{
    if (n_out)
        *n_out = glyph_table_count();
    return kGlyphTable;
}

const GsmMoGlyphEntry *gsm_mo_glyph_for_model(GsmMoGlyphModel model)
{
    unsigned n = glyph_table_count();
    for (unsigned i = 0u; i < n; ++i) {
        if (kGlyphTable[i].model == model)
            return &kGlyphTable[i];
    }
    return NULL;
}
