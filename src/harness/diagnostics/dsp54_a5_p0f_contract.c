#include "dsp54_a5_p0f_contract.h"

#include "models/dsp54_model_contract.h"

#include <stdlib.h>

static Dsp54A5P0fObserver g_a5_p0f_observer;
static int g_a5_p0f_observer_init;

static const char *protocol_name(uint8_t protocol)
{
    switch ((Dsp54RfProtocol)protocol) {
    case DSP54_RF_PROTOCOL_ROM3: return "ROM3";
    case DSP54_RF_PROTOCOL_ROM4: return "ROM4";
    case DSP54_RF_PROTOCOL_ROM5: return "ROM5";
    case DSP54_RF_PROTOCOL_ROM6: return "ROM6";
    case DSP54_RF_PROTOCOL_UNKNOWN:
    default: return "UNKNOWN";
    }
}

static const char *topology_name(uint8_t topology)
{
    switch ((Dsp54RfTopology)topology) {
    case DSP54_RF_TOPOLOGY_PLUSSA_CRFU: return "PLUSSA_CRFU";
    case DSP54_RF_TOPOLOGY_HAGAR: return "HAGAR";
    case DSP54_RF_TOPOLOGY_SUMMA_CRFU3: return "SUMMA_CRFU3";
    case DSP54_RF_TOPOLOGY_SUMMA_ROM4: return "SUMMA_ROM4";
    case DSP54_RF_TOPOLOGY_UNKNOWN:
    default: return "UNKNOWN";
    }
}

static unsigned bounded_event_limit(unsigned max_events)
{
    if (max_events > DSP54_A5_P0F_CONTRACT_MAX_EVENTS)
        return DSP54_A5_P0F_CONTRACT_MAX_EVENTS;
    return max_events;
}

void dsp54_a5_p0f_observer_configure(Dsp54A5P0fObserver *observer,
                                    int enabled, uint16_t target_word,
                                    unsigned max_write_events,
                                    unsigned max_expiry_events,
                                    int expiry_p04_3a98_only)
{
    if (!observer)
        return;
    *observer = (Dsp54A5P0fObserver){
        .target_word = target_word,
        .write_event_limit = bounded_event_limit(max_write_events),
        .expiry_event_limit = bounded_event_limit(max_expiry_events),
        .enabled = (uint8_t)(enabled != 0),
        .expiry_p04_3a98_only = (uint8_t)(expiry_p04_3a98_only != 0),
    };
}

void dsp54_a5_p0f_observer_capture_begin(Dsp54A5P0fObserver *observer)
{
    if (!observer || !observer->enabled || !observer->expiry_p04_3a98_only)
        return;
    observer->expiry_event_count = 0u;
    observer->target_expiry_count = 0u;
    observer->unclassified_expiry_count = 0u;
    observer->p04_3a98_count = 0u;
    observer->all_gates_count = 0u;
    observer->dropped_qualifying_rows = 0u;
    observer->dsp_step_min = 0u;
    observer->dsp_step_max = 0u;
    observer->mono_cycles_min = 0u;
    observer->mono_cycles_max = 0u;
    observer->sample_clock_bounds_valid = 0u;
}

static int observer_can_emit_write(const Dsp54A5P0fObserver *observer,
                                   FILE *out)
{
    return observer && observer->enabled && out &&
           observer->write_event_count < observer->write_event_limit;
}

static int observer_can_emit_expiry(const Dsp54A5P0fObserver *observer,
                                    FILE *out)
{
    return observer && observer->enabled && out &&
           observer->expiry_event_count < observer->expiry_event_limit;
}

static void emit_write(Dsp54A5P0fObserver *observer, FILE *out,
                       const Dsp54A5P0fWriteEvent *event,
                       const char *action)
{
    char writer_pc[16];

    if (!observer_can_emit_write(observer, out))
        return;
    ++observer->write_event_count;
    if (event->writer_pc_available)
        (void)snprintf(writer_pc, sizeof writer_pc, "0x%04x",
                       event->writer_pc);
    else
        (void)snprintf(writer_pc, sizeof writer_pc, "unavailable");
    fprintf(out,
            "[dsp54] A5-P0F-CONTRACT {\"schema\":\"dsp54.a5-p0f.v4\","
            "\"event\":\"write\",\"action\":\"%s\","
            "\"machine_token\":\"0x%016llx\","
            "\"dsp_step\":%llu,\"port\":%u,"
            "\"writer_pc_available\":%s,\"writer_pc\":\"%s\","
            "\"raw_old_word\":\"0x%04x\","
            "\"raw_new_word\":\"0x%04x\","
            "\"active_word_before\":\"0x%04x\","
            "\"active_word_after\":\"0x%04x\","
            "\"target_word\":\"0x%04x\","
            "\"protocol_id\":%u,\"protocol\":\"%s\","
            "\"board_topology_id\":%u,\"board_topology\":\"%s\","
            "\"deadline_before_mono_cycles\":%llu,"
            "\"deadline_after_mono_cycles\":%llu,"
            "\"generation_before\":%llu,\"generation_after\":%llu}\n",
            action, (unsigned long long)event->machine_token,
            (unsigned long long)event->dsp_step, event->port,
            event->writer_pc_available ? "true" : "false", writer_pc,
            event->old_word, event->new_word,
            event->active_word_before, event->active_word_after,
            observer->target_word, event->protocol,
            protocol_name(event->protocol), event->board_topology,
            topology_name(event->board_topology),
            (unsigned long long)event->deadline_before,
            (unsigned long long)event->deadline_after,
            (unsigned long long)event->generation_before,
            (unsigned long long)event->generation_after);
}

static void emit_expiry(Dsp54A5P0fObserver *observer, FILE *out,
                        const Dsp54A5P0fExpiryEvent *event)
{
    const Dsp54A5P0fHandoffGates *gates = &event->handoff_gates;

    if (!observer_can_emit_expiry(observer, out))
        return;
    ++observer->expiry_event_count;
    fprintf(out,
            "[dsp54] A5-P0F-CONTRACT {\"schema\":\"dsp54.a5-p0f.v4\","
            "\"event\":\"expiry\",\"action\":\"%s\","
            "\"machine_token\":\"0x%016llx\","
            "\"mono_cycles\":%llu,\"dsp_step\":%llu,\"port\":%u,"
            "\"active_word_before\":\"0x%04x\","
            "\"active_word_after\":\"0x%04x\","
            "\"target_word\":\"0x%04x\","
            "\"protocol_id\":%u,\"protocol\":\"%s\","
            "\"board_topology_id\":%u,\"board_topology\":\"%s\","
            "\"deadline_before_mono_cycles\":%llu,"
            "\"deadline_after_mono_cycles\":%llu,"
            "\"generation_before\":%llu,\"generation_after\":%llu,"
            "\"writer_pc_available\":false,"
            "\"writer_pc\":\"unavailable\","
            "\"handoff_gates_valid\":%s,"
            "\"rx_block_clock_enabled\":%u,\"rx_stream_enabled\":%u,"
            "\"p03_latch\":\"0x%04x\",\"p03_bit0\":%u,"
            "\"p04_word\":\"0x%04x\","
            "\"active_p0f_word\":\"0x%04x\","
            "\"active_phasebank\":%u,\"p29_pending\":%u,"
            "\"full_handoff_conjunction_match\":%s,"
            "\"rf_deadline_mono_cycles\":%llu,"
            "\"rf_block_generation\":%u}\n",
            event->action ? event->action : "existing_compare_expiry",
            (unsigned long long)event->machine_token,
            (unsigned long long)event->mono_cycles,
            (unsigned long long)event->dsp_step, event->port,
            event->active_word_before, event->active_word_after,
            observer->target_word, event->protocol,
            protocol_name(event->protocol), event->board_topology,
            topology_name(event->board_topology),
            (unsigned long long)event->deadline_before,
            (unsigned long long)event->deadline_after,
            (unsigned long long)event->generation_before,
            (unsigned long long)event->generation_after,
            gates->valid ? "true" : "false",
            (unsigned)gates->rx_block_clock_enabled,
            (unsigned)gates->rx_stream_enabled,
            gates->p03_latch,
            (unsigned)(gates->p03_latch & 1u),
            gates->p04_word, gates->active_p0f_word,
            (unsigned)gates->active_phasebank,
            (unsigned)gates->p29_pending,
            gates->full_handoff_conjunction_match ? "true" : "false",
            (unsigned long long)gates->rf_deadline_mono_cycles,
            (unsigned)gates->rf_block_generation);
}

static int expiry_profile_is_3a98(const Dsp54A5P0fExpiryEvent *event)
{
    const Dsp54A5P0fHandoffGates *gates = &event->handoff_gates;
    return gates->valid &&
           gates->p04_word == DSP54_A5_P0F_CONTRACT_PROFILE_WORD;
}

static void note_expiry_sample_clocks(Dsp54A5P0fObserver *observer,
                                      const Dsp54A5P0fExpiryEvent *event)
{
    if (!observer->sample_clock_bounds_valid) {
        observer->dsp_step_min = event->dsp_step;
        observer->dsp_step_max = event->dsp_step;
        observer->mono_cycles_min = event->mono_cycles;
        observer->mono_cycles_max = event->mono_cycles;
        observer->sample_clock_bounds_valid = 1u;
        return;
    }
    if (event->dsp_step < observer->dsp_step_min)
        observer->dsp_step_min = event->dsp_step;
    if (event->dsp_step > observer->dsp_step_max)
        observer->dsp_step_max = event->dsp_step;
    if (event->mono_cycles < observer->mono_cycles_min)
        observer->mono_cycles_min = event->mono_cycles;
    if (event->mono_cycles > observer->mono_cycles_max)
        observer->mono_cycles_max = event->mono_cycles;
}

static const char *write_action(const Dsp54A5P0fWriteEvent *event,
                                uint16_t target_word)
{
    if (event->active_word_before != target_word &&
        event->active_word_after == target_word)
        return event->active_word_before == 0u
            ? "existing_active_target_armed"
            : "existing_active_target_selected";
    if (event->active_word_before == target_word &&
        event->active_word_after != target_word)
        return event->active_word_after == 0u
            ? "existing_active_target_cleared"
            : "existing_active_target_replaced";
    if (event->active_word_before == target_word &&
        event->active_word_after == target_word &&
        event->deadline_before != event->deadline_after)
        return "existing_active_target_deadline_changed";
    if (event->active_word_before == target_word &&
        event->active_word_after == target_word)
        return "existing_active_target_preserved";
    return "existing_raw_target_word_write";
}

void dsp54_a5_p0f_observer_write(Dsp54A5P0fObserver *observer, FILE *out,
                                 const Dsp54A5P0fWriteEvent *event)
{
    int target_match;

    if (!observer || !event || !observer->enabled || !out ||
        event->port != 0x0fu)
        return;

    /* Filter on raw writes and active compare samples before quota. Shadow
     * writes can advance the raw generation while leaving the compare active. */
    target_match = event->old_word == observer->target_word ||
                   event->new_word == observer->target_word ||
                   event->active_word_before == observer->target_word ||
                   event->active_word_after == observer->target_word;
    if (!target_match)
        return;
    emit_write(observer, out, event, write_action(event, observer->target_word));
}

void dsp54_a5_p0f_observer_expiry(Dsp54A5P0fObserver *observer, FILE *out,
                                  const Dsp54A5P0fExpiryEvent *event)
{
    int profile_match;

    if (!observer || !event || !observer->enabled || !out ||
        event->port != 0x0fu ||
        event->active_word_before != observer->target_word)
        return;

    ++observer->target_expiry_count;
    note_expiry_sample_clocks(observer, event);
    if (!event->handoff_gates.valid)
        ++observer->unclassified_expiry_count;
    profile_match = expiry_profile_is_3a98(event);
    if (profile_match)
        ++observer->p04_3a98_count;
    if (event->handoff_gates.valid &&
        event->handoff_gates.full_handoff_conjunction_match)
        ++observer->all_gates_count;

    /* This opt-in selector is evaluated before the independent expiry quota.
     * Mismatched and unclassified gates therefore consume no rows. */
    if (observer->expiry_p04_3a98_only && !profile_match)
        return;
    if (!observer_can_emit_expiry(observer, out)) {
        ++observer->dropped_qualifying_rows;
        return;
    }
    emit_expiry(observer, out, event);
}

void dsp54_a5_p0f_observer_capture_summary(
    const Dsp54A5P0fObserver *observer, FILE *out, int capture_complete)
{
    if (!observer || !observer->enabled ||
        !observer->expiry_p04_3a98_only || !out)
        return;

    fprintf(out,
            "[dsp54] A5-P0F-CONTRACT {\"schema\":\"dsp54.a5-p0f-summary.v1\","
            "\"event\":\"summary\",\"capture_complete\":%s,"
            "\"target_word\":\"0x%04x\","
            "\"target_expiry_count\":%llu,"
            "\"unclassified_expiry_count\":%llu,"
            "\"p04_3a98_count\":%llu,"
            "\"all_gates_count\":%llu,"
            "\"emitted_qualifying_rows\":%u,"
            "\"dropped_qualifying_rows\":%llu,"
            "\"sample_clock_bounds_valid\":%s,"
            "\"target_expiry_dsp_step_min\":%llu,"
            "\"target_expiry_dsp_step_max\":%llu,"
            "\"target_expiry_mono_cycles_min\":%llu,"
            "\"target_expiry_mono_cycles_max\":%llu}\n",
            capture_complete ? "true" : "false", observer->target_word,
            (unsigned long long)observer->target_expiry_count,
            (unsigned long long)observer->unclassified_expiry_count,
            (unsigned long long)observer->p04_3a98_count,
            (unsigned long long)observer->all_gates_count,
            observer->expiry_event_count,
            (unsigned long long)observer->dropped_qualifying_rows,
            observer->sample_clock_bounds_valid ? "true" : "false",
            (unsigned long long)observer->dsp_step_min,
            (unsigned long long)observer->dsp_step_max,
            (unsigned long long)observer->mono_cycles_min,
            (unsigned long long)observer->mono_cycles_max);
}

static unsigned parse_unsigned_env(const char *name, unsigned fallback,
                                  unsigned maximum)
{
    const char *value = getenv(name);
    char *end = NULL;
    unsigned long parsed;

    if (!value || !*value)
        return fallback;
    parsed = strtoul(value, &end, 0);
    if (end == value || *end || parsed > maximum)
        return fallback;
    return (unsigned)parsed;
}

static void observer_lazy_init(void)
{
    const char *enabled;
    unsigned target;
    unsigned write_limit;
    unsigned expiry_limit;
    unsigned expiry_profile_only;

    if (g_a5_p0f_observer_init)
        return;
    g_a5_p0f_observer_init = 1;
    enabled = getenv("DSP54_A5_P0F_CONTRACT");
    target = parse_unsigned_env("DSP54_A5_P0F_CONTRACT_VALUE",
                                DSP54_A5_P0F_CONTRACT_DEFAULT_WORD,
                                0xffffu);
    write_limit = parse_unsigned_env(
        "DSP54_A5_P0F_CONTRACT_MAX",
        DSP54_A5_P0F_CONTRACT_DEFAULT_MAX_EVENTS,
        DSP54_A5_P0F_CONTRACT_MAX_EVENTS);
    if (!write_limit)
        write_limit = DSP54_A5_P0F_CONTRACT_DEFAULT_MAX_EVENTS;
    expiry_limit = parse_unsigned_env(
        "DSP54_A5_P0F_CONTRACT_EXPIRY_MAX",
        DSP54_A5_P0F_CONTRACT_DEFAULT_EXPIRY_MAX_EVENTS,
        DSP54_A5_P0F_CONTRACT_MAX_EVENTS);
    if (!expiry_limit)
        expiry_limit = DSP54_A5_P0F_CONTRACT_DEFAULT_EXPIRY_MAX_EVENTS;
    expiry_profile_only = parse_unsigned_env(
        "DSP54_A5_P0F_CONTRACT_EXPIRY_P04_3A98_ONLY", 0u, 1u);
    dsp54_a5_p0f_observer_configure(
        &g_a5_p0f_observer, enabled && *enabled && strtoul(enabled, NULL, 0),
        (uint16_t)target, write_limit, expiry_limit,
        (int)expiry_profile_only);
}

void dsp54_a5_p0f_contract_port_write(const Dsp54A5P0fWriteEvent *event)
{
    observer_lazy_init();
    dsp54_a5_p0f_observer_write(&g_a5_p0f_observer, stderr, event);
}

void dsp54_a5_p0f_contract_capture_begin(void)
{
    observer_lazy_init();
    dsp54_a5_p0f_observer_capture_begin(&g_a5_p0f_observer);
}

void dsp54_a5_p0f_contract_capture_summary(int capture_complete)
{
    observer_lazy_init();
    dsp54_a5_p0f_observer_capture_summary(
        &g_a5_p0f_observer, stderr, capture_complete);
}

Dsp54A5P0fExpiryToken dsp54_a5_p0f_contract_expiry_begin(
    uintptr_t machine_token, uint64_t mono_cycles,
    uint16_t active_word_before,
    uint64_t deadline_before, uint64_t generation_before,
    uint8_t protocol, uint8_t board_topology)
{
    Dsp54A5P0fExpiryToken token = { 0 };
    observer_lazy_init();
    token.event.machine_token = machine_token;
    token.event.mono_cycles = mono_cycles;
    token.event.port = 0x0fu;
    token.event.active_word_before = active_word_before;
    token.event.deadline_before = deadline_before;
    token.event.generation_before = generation_before;
    token.event.protocol = protocol;
    token.event.board_topology = board_topology;
    return token;
}

void dsp54_a5_p0f_contract_expiry_set_handoff_gates(
    Dsp54A5P0fExpiryToken *token,
    const Dsp54A5P0fHandoffGates *gates)
{
    if (token && gates)
        token->event.handoff_gates = *gates;
}

void dsp54_a5_p0f_contract_expiry_mark_presch(
    Dsp54A5P0fExpiryToken *token)
{
    if (token)
        token->presch_held = 1u;
}

void dsp54_a5_p0f_contract_expiry_complete(
    Dsp54A5P0fExpiryToken *token, uint64_t dsp_step,
    uint16_t active_word_after, uint64_t deadline_after,
    uint64_t generation_after, int hold_serving3800,
    int hold_terminal_service)
{
    if (token) {
        token->event.dsp_step = dsp_step;
        token->event.active_word_after = active_word_after;
        token->event.deadline_after = deadline_after;
        token->event.generation_after = generation_after;
        token->event.action = token->presch_held
            ? "existing_presch_compare_held"
            : hold_serving3800
              ? "existing_serving_3800_service_held"
              : hold_terminal_service
                ? "existing_terminal_service_held"
                : "existing_p1_bit3_request_and_cmdlevel_eval";
        dsp54_a5_p0f_observer_expiry(&g_a5_p0f_observer, stderr,
                                    &token->event);
    }
}

void dsp54_a5_p0f_contract_slottimer_log(uint64_t fires,
                                         uint64_t dsp_step,
                                         uint64_t rtc_mono)
{
    fprintf(stderr,
            "[dsp54] SLOTTIMER fire#%llu: host-cmd req bit3 @dsp_steps=%lluk rtc=%llu\n",
            (unsigned long long)fires, (unsigned long long)(dsp_step / 1000u),
            (unsigned long long)rtc_mono);
}
