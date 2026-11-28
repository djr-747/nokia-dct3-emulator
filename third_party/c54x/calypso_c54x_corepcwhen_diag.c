/* SPDX-License-Identifier: GPL-2.0-or-later */
/* COREPCWHEN is an opt-in observation only. Keep its parsing and formatting
 * outside the instruction interpreter while the caller preserves the exact
 * pre-instruction sampling boundary. */
#include "calypso_c54x_corepcwhen_diag.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
    C54X_COREPCWHEN_MAX_PCS = 16u,
    C54X_COREPCWHEN_MAX_HITS = 512u,
    C54X_COREPCWHEN_MAX_DARAM_WORDS = 16u,
    C54X_COREPCWHEN_DARAM_BASE = 0x0060u
};

static int g_corepcwhen_enabled;
static uint16_t g_corepcwhen_pc[C54X_COREPCWHEN_MAX_PCS];
static unsigned g_corepcwhen_n;
static unsigned g_corepcwhen_hits[C54X_COREPCWHEN_MAX_PCS];
static unsigned g_corepcwhen_after;
static uint16_t g_corepcwhen_daram[C54X_COREPCWHEN_MAX_DARAM_WORDS];
static unsigned g_corepcwhen_daram_n;
static int g_corepcwhen_daram_valid;

enum { C54X_IDLETRACE_MAX_HITS = 32u };
static int g_idle_trace_enabled;
static unsigned g_idle_trace_hits;
static int g_idle_trace_pc_filter_enabled;
static uint16_t g_idle_trace_pc_filter;
static const uint16_t g_idle_trace_cells[] = {
    0x04FAu, 0x0866u, 0x2639u, 0x263Au,
    0x2F01u, 0x2F02u, 0x2F03u, 0x2F04u, 0x2F05u, 0x2F06u
};

void c54x_idle_trace_configure(void)
{
    const char *enabled = getenv("DSP54_IDLETRACE");
    const char *pc_filter = getenv("DSP54_IDLETRACE_PC");
    g_idle_trace_enabled = enabled && strcmp(enabled, "1") == 0;
    g_idle_trace_hits = 0u;
    g_idle_trace_pc_filter_enabled = 0;
    g_idle_trace_pc_filter = 0u;
    if (pc_filter && *pc_filter) {
        char *end = NULL;
        unsigned long value;
        errno = 0;
        value = strtoul(pc_filter, &end, 0);
        if (pc_filter[0] != '+' && pc_filter[0] != '-' && end != pc_filter &&
            *end == '\0' && errno != ERANGE && value <= 0xFFFFul) {
            g_idle_trace_pc_filter = (uint16_t)value;
            g_idle_trace_pc_filter_enabled = 1;
        } else {
            /* A malformed requested filter fails closed instead of widening
             * a targeted capture to every IDLE entry. */
            g_idle_trace_enabled = 0;
        }
    }
}

void c54x_idle_trace_emit(const C54xState *state)
{
    if (!g_idle_trace_enabled || !state ||
        g_idle_trace_hits >= C54X_IDLETRACE_MAX_HITS)
        return;
    if (g_idle_trace_pc_filter_enabled &&
        (state->pc & 0xFFFFu) != g_idle_trace_pc_filter)
        return;

    ++g_idle_trace_hits;
    fprintf(stderr,
            "[dsp54-idle] hit=%u pc=%04x ar2=%04x ar3=%04x sp=%04x "
            "st0=%04x st1=%04x pmst=%04x imr=%04x ifr=%04x ifr_unknown=%04x",
            g_idle_trace_hits, (unsigned)(state->pc & 0xFFFFu),
            state->ar[2], state->ar[3], state->sp,
            state->st0, state->st1, state->pmst, state->imr,
            state->ifr, state->ifr_unknown);
    for (unsigned i = 0; i < sizeof g_idle_trace_cells / sizeof g_idle_trace_cells[0]; ++i) {
        uint16_t address = g_idle_trace_cells[i];
        fprintf(stderr, " %04x=%04x", address, state->data[address]);
    }
    fputc('\n', stderr);
}

/* The core-only test/replay closure does not link the bridge observer.  An
 * absent helper therefore disables this optional row instead of creating a
 * new raw state-read path or a link-time requirement. */
extern C54xCorePointerMap dsp54_core_pointer_observer_read_word(
    const C54xState *state,
    uint16_t address,
    int private_obs_enabled,
    uint16_t *value) __attribute__((weak));

static int corepcwhen_parse_daram(const char *list)
{
    char copy[256];
    char *cursor;
    unsigned n = 0u;

    g_corepcwhen_daram_n = 0u;
    g_corepcwhen_daram_valid = 0;
    if (!list || !*list || strlen(list) >= sizeof copy)
        return 0;
    memcpy(copy, list, strlen(list) + 1u);
    cursor = copy;
    for (;;) {
        char *end;
        unsigned long value;

        while (*cursor && isspace((unsigned char)*cursor))
            ++cursor;
        if (!*cursor || *cursor == '+' || *cursor == '-')
            return 0;
        errno = 0;
        value = strtoul(cursor, &end, 0);
        if (end == cursor || errno == ERANGE ||
            value >= C54X_DATA_SIZE ||
            value < C54X_COREPCWHEN_DARAM_BASE)
            return 0;
        while (*end && isspace((unsigned char)*end))
            ++end;
        if (*end != '\0' && *end != ',')
            return 0;
        if (n >= C54X_COREPCWHEN_MAX_DARAM_WORDS)
            return 0;
        g_corepcwhen_daram[n++] = (uint16_t)value;
        if (*end == '\0')
            break;
        cursor = end + 1;
    }
    g_corepcwhen_daram_n = n;
    g_corepcwhen_daram_valid = n > 0u;
    return g_corepcwhen_daram_valid;
}

static const char *pointer_map_name(C54xCorePointerMap map)
{
    switch (map) {
    case C54X_CORE_POINTER_MAP_UNMAPPED: return "unmapped";
    case C54X_CORE_POINTER_MAP_DATA: return "data";
    case C54X_CORE_POINTER_MAP_API_RAM: return "api-ram";
    case C54X_CORE_POINTER_MAP_INVALID:
    default: return "invalid";
    }
}

static const char *pointer_value(const C54xCorePointerObservation *observation,
                                 int ar2, char value[8])
{
    C54xCorePointerMap map = ar2 ? observation->ar2_map : observation->ar5_map;
    uint16_t word = ar2 ? observation->ar2_value : observation->ar5_value;

    if (map != C54X_CORE_POINTER_MAP_DATA &&
        map != C54X_CORE_POINTER_MAP_API_RAM)
        return "unknown";
    snprintf(value, 8u, "%04x", word);
    return value;
}

static const char *mapped_word_value(C54xCorePointerMap map, uint16_t word,
                                     char value[8])
{
    if (map != C54X_CORE_POINTER_MAP_DATA &&
        map != C54X_CORE_POINTER_MAP_API_RAM)
        return "unknown";
    snprintf(value, 8u, "%04x", word);
    return value;
}

/* Called only after core_pointer_observe has returned an authorized decision
 * for this exact selected PC.  The helper below owns the DARAM lock and map
 * validity; an unavailable observer or an invalid backing store emits no
 * guessed value. */
static void corepcwhen_emit_acquisition(const C54xState *state, unsigned hit)
{
    if (!state || !g_corepcwhen_daram_valid ||
        !dsp54_core_pointer_observer_read_word)
        return;

    fprintf(stderr,
            "[corepcwhen-acq] pc=%04x hit=%u insn=%u "
            "ar0=%04x ar7=%04x word_count=%u",
            state->pc, hit, (unsigned)state->insn_count,
            state->ar[0], state->ar[7], g_corepcwhen_daram_n);
    for (unsigned i = 0; i < g_corepcwhen_daram_n; ++i) {
        uint16_t value = 0u;
        C54xCorePointerMap map = dsp54_core_pointer_observer_read_word(
            state, g_corepcwhen_daram[i], 1, &value);
        char value_text[8];
        int valid = map == C54X_CORE_POINTER_MAP_DATA ||
            map == C54X_CORE_POINTER_MAP_API_RAM;
        fprintf(stderr, " word[%04x]=%s map=%s valid=%u",
                g_corepcwhen_daram[i], mapped_word_value(
                    map, value, value_text), pointer_map_name(map),
                (unsigned)valid);
    }
    fputc('\n', stderr);
}

int c54x_corepcwhen_configure(void)
{
    const char *pc_list = getenv("DSP54_COREPCWHEN");
    const char *daram_list;
    char pc_copy[128];

    g_corepcwhen_enabled = 0;
    g_corepcwhen_n = 0u;
    g_corepcwhen_after = 0u;
    memset(g_corepcwhen_hits, 0, sizeof g_corepcwhen_hits);
    corepcwhen_parse_daram(NULL);
    if (!pc_list || !*pc_list)
        return 0;

    snprintf(pc_copy, sizeof pc_copy, "%s", pc_list);
    for (char *token = strtok(pc_copy, ",");
         token && g_corepcwhen_n < C54X_COREPCWHEN_MAX_PCS;
         token = strtok(NULL, ","))
        g_corepcwhen_pc[g_corepcwhen_n++] = (uint16_t)strtoul(token, NULL, 0);

    pc_list = getenv("DSP54_COREPCWHEN_AFTER");
    if (pc_list && *pc_list)
        g_corepcwhen_after = (unsigned)strtoul(pc_list, NULL, 0);
    daram_list = getenv("DSP54_COREPCWHEN_DARAM");
    (void)corepcwhen_parse_daram(daram_list);
    g_corepcwhen_enabled = g_corepcwhen_n > 0u;
    return g_corepcwhen_enabled;
}

void c54x_corepcwhen_reset(void)
{
    memset(g_corepcwhen_hits, 0, sizeof g_corepcwhen_hits);
}

void c54x_corepcwhen_emit(const C54xState *state,
                          const C54xHostDiagOps *host_diag,
                          C54xCorePointerCellRead read_cell)
{
    if (!g_corepcwhen_enabled || !state)
        return;

    for (unsigned i = 0; i < g_corepcwhen_n; ++i) {
        if (state->insn_count < g_corepcwhen_after ||
            state->pc != g_corepcwhen_pc[i] ||
            g_corepcwhen_hits[i] >= C54X_COREPCWHEN_MAX_HITS)
            continue;

        if (!host_diag || !host_diag->core_pointer_observe) {
            unsigned hit = ++g_corepcwhen_hits[i];
            fprintf(stderr,
                    "[corepcwhen] pc=%04x hit=%u insn=%u "
                    "observation=redacted reason=observer-unavailable\n",
                    state->pc, hit, (unsigned)state->insn_count);
            continue;
        }

        {
            C54xCorePointerObservation observation = {0};
            C54xCorePointerDecision decision =
                host_diag->core_pointer_observe(
                    state, &observation, host_diag->core_rom6_profile != 0u);
            if (decision == C54X_CORE_POINTER_SUPPRESS) {
                ++g_corepcwhen_hits[i];
                continue;
            }
            if (decision == C54X_CORE_POINTER_REDACT) {
                unsigned hit = ++g_corepcwhen_hits[i];
                fprintf(stderr,
                        "[corepcwhen] pc=%04x hit=%u insn=%u "
                        "observation=redacted gate=DSP54_PRIVATE_OBS\n",
                        state->pc, hit, (unsigned)state->insn_count);
                continue;
            }
            if (decision == C54X_CORE_POINTER_NARROW) {
                unsigned hit = ++g_corepcwhen_hits[i];
                char ar2_value[8], ar5_value[8];
                fprintf(stderr,
                        "[corepcwhen-a4] pc=%04x hit=%u insn=%u "
                        "ar2=%04x ar2map=%s ar2v=%s "
                        "ar5=%04x ar5map=%s ar5v=%s "
                        "mmr_al[EA=0008]=%04x mmr_ah[EA=0009]=%04x\n",
                        state->pc, hit, (unsigned)state->insn_count,
                        observation.ar2, pointer_map_name(observation.ar2_map),
                        pointer_value(&observation, 1, ar2_value),
                        observation.ar5, pointer_map_name(observation.ar5_map),
                        pointer_value(&observation, 0, ar5_value),
                        observation.mmr_al, observation.mmr_ah);
                corepcwhen_emit_acquisition(state, hit);
                continue;
            }
            if (decision == C54X_CORE_POINTER_ROM6_RSSI_BRANCH_INPUT) {
                unsigned hit = ++g_corepcwhen_hits[i];
                uint64_t dsp_steps = 0u, host_cycle = 0u;
                char selector_flags[8], statistic_candidate[8];
                char threshold_candidate[8];
                char dsp_steps_value[24] = "unknown";
                char host_cycle_value[24] = "unknown";
                int clock_valid = host_diag->core_pointer_clock &&
                    host_diag->core_pointer_clock(&dsp_steps, &host_cycle);
                int selector_flags_valid =
                    observation.rom6_rssi_selector_flags_map ==
                        C54X_CORE_POINTER_MAP_DATA ||
                    observation.rom6_rssi_selector_flags_map ==
                        C54X_CORE_POINTER_MAP_API_RAM;
                int statistic_candidate_valid =
                    observation.rom6_rssi_statistic_candidate_map ==
                        C54X_CORE_POINTER_MAP_DATA ||
                    observation.rom6_rssi_statistic_candidate_map ==
                        C54X_CORE_POINTER_MAP_API_RAM;
                int threshold_candidate_valid =
                    observation.rom6_rssi_threshold_candidate_map ==
                        C54X_CORE_POINTER_MAP_DATA ||
                    observation.rom6_rssi_threshold_candidate_map ==
                        C54X_CORE_POINTER_MAP_API_RAM;
                if (clock_valid) {
                    snprintf(dsp_steps_value, sizeof dsp_steps_value, "%llu",
                             (unsigned long long)dsp_steps);
                    snprintf(host_cycle_value, sizeof host_cycle_value, "%llu",
                             (unsigned long long)host_cycle);
                }

                fprintf(stderr,
                        "[corepcwhen-rom6-rssi-branch-input] "
                        "pc=%04x hit=%u insn=%u "
                        "dsp_steps=%s dsp_steps_valid=%u "
                        "host_cycle=%s host_cycle_valid=%u "
                        "selector_flags[%04x]=%s selector_flags_valid=%u "
                        "selector_flags_map=%s "
                        "statistic_candidate[%04x]=%s "
                        "statistic_candidate_valid=%u "
                        "statistic_candidate_map=%s "
                        "threshold_candidate[%04x]=%s "
                        "threshold_candidate_valid=%u "
                        "threshold_candidate_map=%s\n",
                        state->pc, hit, (unsigned)state->insn_count,
                        dsp_steps_value, (unsigned)clock_valid,
                        host_cycle_value, (unsigned)clock_valid,
                        observation.rom6_rssi_selector_flags_addr,
                        mapped_word_value(
                            observation.rom6_rssi_selector_flags_map,
                            observation.rom6_rssi_selector_flags,
                            selector_flags),
                        (unsigned)selector_flags_valid,
                        pointer_map_name(
                            observation.rom6_rssi_selector_flags_map),
                        observation.rom6_rssi_statistic_candidate_addr,
                        mapped_word_value(
                            observation.rom6_rssi_statistic_candidate_map,
                            observation.rom6_rssi_statistic_candidate,
                            statistic_candidate),
                        (unsigned)statistic_candidate_valid,
                        pointer_map_name(
                            observation.rom6_rssi_statistic_candidate_map),
                        observation.rom6_rssi_threshold_candidate_addr,
                        mapped_word_value(
                            observation.rom6_rssi_threshold_candidate_map,
                            observation.rom6_rssi_threshold_candidate,
                            threshold_candidate),
                        (unsigned)threshold_candidate_valid,
                        pointer_map_name(
                            observation.rom6_rssi_threshold_candidate_map));
                corepcwhen_emit_acquisition(state, hit);
                continue;
            }
            if (decision != C54X_CORE_POINTER_LEGACY) {
                unsigned hit = ++g_corepcwhen_hits[i];
                fprintf(stderr,
                        "[corepcwhen] pc=%04x hit=%u insn=%u "
                        "observation=redacted "
                        "reason=invalid-observer-decision\n",
                        state->pc, hit, (unsigned)state->insn_count);
                continue;
            }
        }

        {
            unsigned hit = ++g_corepcwhen_hits[i];
            char burst = host_diag->rf_last_burst
                ? host_diag->rf_last_burst() : '-';
            uint32_t frame = host_diag->rf_last_frame
                ? host_diag->rf_last_frame() : 0u;
            uint32_t pos = host_diag->rf_last_pos
                ? host_diag->rf_last_pos() : 0u;
            C54xCorePointerCellRead cell = read_cell;
            fprintf(stderr,
                    "[corepcwhen] pc=%04x hit=%u insn=%u "
                    "rf=%c/%u/%u "
                    "fn=%04x t2=%04x t3=%04x t1=%04x "
                    "active=%04x flags=%04x desc=%04x next=%04x "
                    "mail=%04x cmd=%04x osc=%04x pars=%04x "
                    "m192f=%04x m17ae=%04x m17af=%04x m17b0=%04x m218b=%04x caller=%04x 195c=%04x 195d=%04x 216a=%04x 06be=%04x 086e=%04x 06e3=%04x 009e=%04x 07fb=%04x 07fc=%04x 19fe=%04x 1835=%04x 1836=%04x 1869=%04x 17a8=%04x 00aa=%04x 00ac=%04x 06bc=%04x "
                    "m0060=%04x m0008=%04x m0009=%04x "
                    "st0=%04x st1=%04x t=%04x brc=%04x rpt=%u "
                    "ar0=%04x ar2=%04x ar2v=%04x ar3=%04x ar3v=%04x ar4=%04x ar5=%04x ar7=%04x "
                    "a=%010llx b=%010llx\n",
                    state->pc, hit, (unsigned)state->insn_count,
                    burst, frame, pos,
                    state->api_ram ? state->api_ram[0x0913u - 0x0800u] : 0,
                    state->api_ram ? state->api_ram[0x0914u - 0x0800u] : 0,
                    state->api_ram ? state->api_ram[0x0915u - 0x0800u] : 0,
                    state->api_ram ? state->api_ram[0x0916u - 0x0800u] : 0,
                    state->api_ram ? state->api_ram[0x1835u - 0x0800u] : 0,
                    state->api_ram ? state->api_ram[0x194bu - 0x0800u] : 0,
                    state->api_ram ? state->api_ram[0x194cu - 0x0800u] : 0,
                    state->api_ram ? state->api_ram[0x194eu - 0x0800u] : 0,
                    state->api_ram ? state->api_ram[0x0870u - 0x0800u] : 0,
                    state->api_ram ? state->api_ram[0x085du - 0x0800u] : 0,
                    state->api_ram ? state->api_ram[0x0856u - 0x0800u] : 0,
                    state->api_ram ? state->api_ram[0x085eu - 0x0800u] : 0,
                    state->data[0x192fu], state->data[0x17aeu],
                    state->data[0x17afu], state->data[0x17b0u],
                    state->data[0x218bu], state->data[state->sp],
                    cell ? cell(state, 0x195cu) : state->data[0x195cu],
                    cell ? cell(state, 0x195du) : state->data[0x195du],
                    cell ? cell(state, 0x216au) : state->data[0x216au],
                    cell ? cell(state, 0x06beu) : state->data[0x06beu],
                    cell ? cell(state, 0x086eu) : state->data[0x086eu],
                    cell ? cell(state, 0x06e3u) : state->data[0x06e3u],
                    cell ? cell(state, 0x009eu) : state->data[0x009eu],
                    cell ? cell(state, 0x07fbu) : state->data[0x07fbu],
                    cell ? cell(state, 0x07fcu) : state->data[0x07fcu],
                    cell ? cell(state, 0x19feu) : state->data[0x19feu],
                    cell ? cell(state, 0x1835u) : state->data[0x1835u],
                    cell ? cell(state, 0x1836u) : state->data[0x1836u],
                    cell ? cell(state, 0x1869u) : state->data[0x1869u],
                    cell ? cell(state, 0x17a8u) : state->data[0x17a8u],
                    state->data[0x00aau], state->data[0x00acu],
                    state->data[0x06bcu], state->data[0x0060u],
                    state->data[0x0008u], state->data[0x0009u],
                    state->st0, state->st1, state->t, state->brc,
                    state->rpt_active, state->ar[0], state->ar[2],
                    state->data[state->ar[2]], state->ar[3],
                    state->data[state->ar[3]], state->ar[4], state->ar[5],
                    state->ar[7],
                    (unsigned long long)(state->a & UINT64_C(0xffffffffff)),
                    (unsigned long long)(state->b & UINT64_C(0xffffffffff)));
            corepcwhen_emit_acquisition(state, hit);
        }
    }
}
