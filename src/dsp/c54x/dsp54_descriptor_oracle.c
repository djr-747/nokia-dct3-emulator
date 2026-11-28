/* UNFAITHFULL diagnostic request eligibility; no physical RF interpretation. */
#include "dsp54_descriptor_oracle.h"
#include <string.h>

static void oracle_error(Dsp54DescriptorOracle *s)
{
    s->state = DSP54_ORACLE_ERROR;
    s->claim_available = 0u;
}

int dsp54_descriptor_oracle_tracks_queue(const Dsp54DescriptorOracle *s)
{
    return s && (s->config.scenario == DSP54_ORACLE_SCENARIO_KIND9_PAIR ||
                 s->config.scenario == DSP54_ORACLE_SCENARIO_KIND9_REARM ||
                 s->config.scenario == DSP54_ORACLE_SCENARIO_KINDC_SINGLE);
}

void dsp54_descriptor_oracle_init(Dsp54DescriptorOracle *s,
    int enabled, int image_bound, uint64_t first_word, Dsp54OracleConfig config)
{
    unsigned limit = dsp54_oracle_window_limit(config.scenario);
    memset(s, 0, sizeof *s);
    s->state = !enabled ? DSP54_ORACLE_DISABLED :
        image_bound && dsp54_oracle_config_valid(config) &&
        !(first_word & 1u) && limit &&
        first_word <= UINT64_MAX - 32u * limit
        ? DSP54_ORACLE_WAIT_ZERO : DSP54_ORACLE_ERROR;
    s->cursor = first_word;
    s->config = config;
}

static void oracle_arm(Dsp54DescriptorOracle *s, uint64_t now,
    uint64_t cycles_per_qs, Dsp54OracleState armed_state)
{
    if (!cycles_per_qs || cycles_per_qs > (UINT64_MAX - now) / 32u) {
        oracle_error(s);
        return;
    }
    s->state = armed_state;
    s->deadline = now + 32u * cycles_per_qs;
    s->claim_available = 0u;
}

static int oracle_identity(const Dsp54Rom6RequestRow *r,
    uint16_t kind, uint16_t parameter)
{
    return r && r->valid && r->kind == kind && r->parameter == parameter;
}

/* One authoritative request predicate for tick observation AND pre-pop.
 * Transient stores may be observed before the FIRST pop, but cannot qualify
 * a real pop until the native pre-read phase is complete. */
static int oracle_queued_row(const Dsp54DescriptorOracle *s,
    const Dsp54Rom6RequestRow *r, int prepop)
{
    unsigned n = s->admitted_windows;
    if (!oracle_identity(r, s->accepted_kind, s->accepted_parameter))
        return 0;
    if (n == 1u && s->state != DSP54_ORACLE_WAIT_FILL_DONE)
        return 0;
    if (n == 2u && s->state != DSP54_ORACLE_SECOND_QUEUED)
        return 0;
    if (n >= 3u && s->state != DSP54_ORACLE_REARM_QUEUED)
        return 0;
    if (s->config.scenario == DSP54_ORACLE_SCENARIO_KINDC_SINGLE) {
        if (n != 1u)
            return 0;
        if (s->first_pop_style == DSP54_ORACLE_FIRST_POP_RESIDENT_FILL)
            return r->raw_fill == 1u && r->opaque_work == 1u;
        if (s->first_pop_style == DSP54_ORACLE_FIRST_POP_UPLOADED_PROCESSING)
            return r->raw_fill == 0u && r->opaque_work == 2u;
        if ((r->raw_fill == 1u && r->opaque_work == 1u) ||
            (r->raw_fill == 0u && r->opaque_work == 2u))
            return 1;
        /* Native preclear may expose raw0 before its work2 store. It is
         * observable only before any pop, never a valid read phase. */
        return !prepop && s->queued_words == 32u &&
            r->raw_fill == 0u && r->opaque_work == 1u;
    }
    if (s->config.scenario == DSP54_ORACLE_SCENARIO_KIND9_PAIR)
        return n == 1u ? r->raw_fill <= 1u : n == 2u && r->raw_fill == 0u;
    if (s->config.scenario != DSP54_ORACLE_SCENARIO_KIND9_REARM)
        return 0;
    if (n == 1u) {
        if (r->raw_fill == 0u && r->opaque_work == 2u)
            return 1;
        return !prepop && s->queued_words == 32u && r->opaque_work == 1u &&
            r->raw_fill <= 1u;
    }
    if (n == 2u)
        return r->raw_fill == 0u && r->opaque_work == 1u;
    if (n >= 3u && n <= 7u)
        return r->raw_fill == 8u - n && r->opaque_work == 0u;
    /* Native kind1 initializes work from an auxiliary cell after the final
     * fill. Neither its transient nor final value defines processing. */
    if (n == 8u)
        return r->raw_fill == 0u;
    return 0;
}

int dsp54_descriptor_oracle_prepop(Dsp54DescriptorOracle *s,
    const Dsp54Rom6RequestRow *row)
{
    if (!dsp54_descriptor_oracle_tracks_queue(s) || !s->queued_words)
        return 0;
    if (!oracle_queued_row(s, row, 1)) {
        oracle_error(s);
        return -1;
    }
    if (s->config.scenario == DSP54_ORACLE_SCENARIO_KINDC_SINGLE &&
        s->admitted_windows == 1u &&
        s->first_pop_style == DSP54_ORACLE_FIRST_POP_UNSET) {
        s->first_pop_style = row->raw_fill == 1u
            ? DSP54_ORACLE_FIRST_POP_RESIDENT_FILL
            : DSP54_ORACLE_FIRST_POP_UPLOADED_PROCESSING;
    }
    return 1;
}

/* Empty completion polls can skip forward over several native stores, but
 * observed work/parameter progress must not move backwards. No private PC
 * or port hook establishes this diagnostic lineage. */
static void oracle_wait_rearm(Dsp54DescriptorOracle *s,
    const Dsp54Rom6RequestRow *r, uint64_t now, uint64_t cycles_per_qs)
{
    /* UNFAITHFULL finite continuation follows the native2427 ANDM: raw5
     * can be visible while kind is still9. Only final kind1 may arm W3.
     * Polls need not witness each intermediate store or the port writes. */
    if (oracle_identity(r, 1u, 1u) && r->raw_fill == 5u && r->opaque_work == 0u) {
        s->accepted_kind = 1u;
        s->accepted_parameter = 1u;
        oracle_arm(s, now, cycles_per_qs, DSP54_ORACLE_REARM_ARMED);
        return;
    }
    if (!r || !r->valid || r->kind != 9u) {
        oracle_error(s);
        return;
    }
    if (r->parameter == 4u && r->raw_fill == 0u) {
        if (s->state == DSP54_ORACLE_WAIT_REARM && r->opaque_work == 1u)
            return;
        if ((s->state == DSP54_ORACLE_WAIT_REARM ||
             s->state == DSP54_ORACLE_WAIT_REARM_PARAMETER) && r->opaque_work == 0u) {
            s->state = DSP54_ORACLE_WAIT_REARM_PARAMETER;
            return;
        }
    }
    if (r->parameter == 1u && r->opaque_work == 0u) {
        if (r->raw_fill == 0u && s->state != DSP54_ORACLE_WAIT_REARM_KIND) {
            s->state = DSP54_ORACLE_WAIT_REARM_STORE;
            return;
        }
        if (r->raw_fill == 5u) {
            s->state = DSP54_ORACLE_WAIT_REARM_KIND;
            return;
        }
    }
    oracle_error(s);
}

static int oracle_next_rearm_row(const Dsp54DescriptorOracle *s,
    const Dsp54Rom6RequestRow *r)
{
    unsigned n = s->admitted_windows;
    return oracle_identity(r, 1u, 1u) && n >= 2u && n <= 7u &&
        r->raw_fill == 7u - n && (n == 7u || r->opaque_work == 0u);
}

void dsp54_descriptor_oracle_observe(Dsp54DescriptorOracle *s,
    const Dsp54Rom6RequestRow *row, uint64_t now, uint64_t cycles_per_qs)
{
    int rearm, kindc;
    if (!s || s->state == DSP54_ORACLE_DISABLED || s->state == DSP54_ORACLE_DONE ||
        s->state == DSP54_ORACLE_ERROR)
        return;
    rearm = s->config.scenario == DSP54_ORACLE_SCENARIO_KIND9_REARM;
    kindc = s->config.scenario == DSP54_ORACLE_SCENARIO_KINDC_SINGLE;
    if (s->state == DSP54_ORACLE_WAIT_ZERO || s->state == DSP54_ORACLE_WAIT_EDGE) {
        if (!row || !row->valid)
            return;
        if (s->state == DSP54_ORACLE_WAIT_ZERO && row->raw_fill == 0u) {
            s->state = DSP54_ORACLE_WAIT_EDGE;
            return;
        }
        if (s->state != DSP54_ORACLE_WAIT_EDGE || row->raw_fill == 0u)
            return;
        s->state = DSP54_ORACLE_WAIT_ZERO;
        if (row->raw_fill != 1u)
            return;
        if (kindc) {
            if (!oracle_identity(row, 0x000cu, 4u) || row->opaque_work != 1u)
                return;
        } else if (dsp54_descriptor_oracle_tracks_queue(s)) {
            if (!oracle_identity(row, 9u, 4u) || (rearm && row->opaque_work != 1u))
                return;
        } else if (!oracle_identity(row, 1u, 1u) &&
            !(s->config.scenario == DSP54_ORACLE_SCENARIO_SINGLE &&
              oracle_identity(row, 9u, 4u))) {
            return;
        }
        s->accepted_kind = row->kind;
        s->accepted_parameter = row->parameter;
        oracle_arm(s, now, cycles_per_qs, DSP54_ORACLE_ARMED);
        return;
    }
    /* SINGLE retains the original one-window behavior after eligibility. */
    if (s->config.scenario == DSP54_ORACLE_SCENARIO_SINGLE)
        return;
    if (s->state == DSP54_ORACLE_WAIT_REARM ||
        s->state == DSP54_ORACLE_WAIT_REARM_PARAMETER ||
        s->state == DSP54_ORACLE_WAIT_REARM_STORE ||
        s->state == DSP54_ORACLE_WAIT_REARM_KIND) {
        oracle_wait_rearm(s, row, now, cycles_per_qs);
        return;
    }
    if (s->state == DSP54_ORACLE_REARM_ARMED) {
        if (!oracle_next_rearm_row(s, row))
            oracle_error(s);
        return;
    }
    if (s->state == DSP54_ORACLE_REARM_QUEUED ||
        s->state == DSP54_ORACLE_SECOND_QUEUED ||
        (s->state == DSP54_ORACLE_WAIT_FILL_DONE &&
         dsp54_descriptor_oracle_tracks_queue(s) && s->queued_words)) {
        if (!oracle_queued_row(s, row, 0))
            oracle_error(s);
        return;
    }
    if (s->state == DSP54_ORACLE_WAIT_REARM_PROGRESS) {
        unsigned n = s->admitted_windows;
        if (!oracle_identity(row, 1u, 1u)) {
            oracle_error(s);
            return;
        }
        if (n >= 3u && n <= 7u && row->raw_fill == 8u - n &&
            row->opaque_work == 0u)
            return;
        if (oracle_next_rearm_row(s, row)) {
            oracle_arm(s, now, cycles_per_qs, DSP54_ORACLE_REARM_ARMED);
            return;
        }
        oracle_error(s);
        return;
    }
    if (!oracle_identity(row, s->accepted_kind, s->accepted_parameter)) {
        oracle_error(s);
        return;
    }
    if (s->state == DSP54_ORACLE_ARMED) {
        if (row->raw_fill != 1u || ((rearm || kindc) && row->opaque_work != 1u))
            oracle_error(s);
        return;
    }
    if (s->state == DSP54_ORACLE_SECOND_ARMED) {
        if (row->raw_fill != 0u || (rearm && row->opaque_work != 1u))
            oracle_error(s);
        return;
    }
    if (s->state == DSP54_ORACLE_WAIT_FILL_DONE) {
        if (rearm) {
            if (row->raw_fill == 0u && row->opaque_work == 2u)
                return;
            if (row->raw_fill != 0u || row->opaque_work != 1u) {
                oracle_error(s);
                return;
            }
        } else if (row->raw_fill > 1u) {
            oracle_error(s);
            return;
        }
        if (row->raw_fill == 0u)
            oracle_arm(s, now, cycles_per_qs, DSP54_ORACLE_SECOND_ARMED);
    }
}

int dsp54_descriptor_oracle_due(const Dsp54DescriptorOracle *s, uint64_t now)
{
    return s && (s->state == DSP54_ORACLE_ARMED ||
                 s->state == DSP54_ORACLE_SECOND_ARMED ||
                 s->state == DSP54_ORACLE_REARM_ARMED) && now >= s->deadline;
}

void dsp54_descriptor_oracle_finish(Dsp54DescriptorOracle *s,
    CobbaRfWindowAdmission admission, uint64_t now)
{
    unsigned limit;
    if (!dsp54_descriptor_oracle_due(s, now))
        return;
    limit = dsp54_oracle_window_limit(s->config.scenario);
    if (admission != COBBA_RF_WINDOW_OK || s->admitted_windows >= limit) {
        oracle_error(s);
        return;
    }
    ++s->admitted_windows;
    s->cursor += 32u;
    s->queued_words = 32u;
    s->claim_available = 0u;
    if (s->admitted_windows == 1u) {
        s->state = limit == 1u && !dsp54_descriptor_oracle_tracks_queue(s)
            ? DSP54_ORACLE_DONE : DSP54_ORACLE_WAIT_FILL_DONE;
        s->claim_cycle = now;
        s->claim_available = 1u;
    } else if (s->admitted_windows == 2u) {
        s->state = dsp54_descriptor_oracle_tracks_queue(s) ?
            DSP54_ORACLE_SECOND_QUEUED : DSP54_ORACLE_DONE;
    } else {
        s->state = DSP54_ORACLE_REARM_QUEUED;
    }
}

int dsp54_descriptor_oracle_claim(Dsp54DescriptorOracle *s, uint64_t now)
{
    if (!s || !s->claim_available || s->claim_cycle != now)
        return 0;
    s->claim_available = 0u;
    return 1;
}

void dsp54_descriptor_oracle_consume(Dsp54DescriptorOracle *s)
{
    if (!dsp54_descriptor_oracle_tracks_queue(s) || !s->queued_words ||
        (s->state != DSP54_ORACLE_WAIT_FILL_DONE &&
         s->state != DSP54_ORACLE_SECOND_QUEUED &&
         s->state != DSP54_ORACLE_REARM_QUEUED))
        return;
    if (--s->queued_words)
        return;
    if (s->config.scenario == DSP54_ORACLE_SCENARIO_KINDC_SINGLE) {
        /* The native raw2 publication is outside this completed attempt. */
        s->state = DSP54_ORACLE_DONE;
        s->claim_available = 0u;
    } else if (s->state == DSP54_ORACLE_SECOND_QUEUED)
        s->state = s->config.scenario == DSP54_ORACLE_SCENARIO_KIND9_REARM ?
            DSP54_ORACLE_WAIT_REARM : DSP54_ORACLE_DONE;
    else if (s->state == DSP54_ORACLE_REARM_QUEUED)
        s->state = s->admitted_windows == 8u ?
            DSP54_ORACLE_DONE : DSP54_ORACLE_WAIT_REARM_PROGRESS;
}
