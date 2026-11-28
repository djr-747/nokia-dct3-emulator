/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Bounded COREPCWHEN A4 and ROM6 RSSI observers. Kept outside the bridge
 * diagnostics module so its hot policy/printing surface stays below the
 * source-size cap. */
#include "dsp54_core_pointer_observer.h"

#include "dsp54_bridge_diag.h"
#include "calypso_c54x.h"
#include "hw/arm/calypso/calypso_full_pcb.h"

#include <string.h>

enum { DSP54_CORE_POINTER_OBSERVER_MAX_ROWS = 256u };

static unsigned g_core_pointer_observer_rows;
static unsigned g_rom6_rssi_observer_rows;
static unsigned g_corepcwhen_redacted_rows;

void dsp54_core_pointer_observer_bind(C54xHostDiagOps *ops,
                                      Dsp54RfProtocol selected_protocol)
{
    if (!ops)
        return;
    ops->core_rom6_profile =
        (uint8_t)(selected_protocol == DSP54_RF_PROTOCOL_ROM6);
    ops->core_pointer_observe = dsp54_diag_core_pointer_observe_profile;
}

C54xCorePointerDecision dsp54_diag_core_pointer_observe_profile(
    const struct C54xState *state,
    C54xCorePointerObservation *observation,
    int selected_rom6_profile)
{
    Dsp54PrivateObservationPolicy *policy;

    dsp54_diag_private_observation_audit_init();
    policy = dsp54_diag_private_observation_policy();
    if (policy->audit) {
        ++policy->count;
        if (state && observation && policy->unlocked)
            ++policy->allowed_count;
    }
    return dsp54_core_pointer_observer_observe(
        state, observation, policy->unlocked, selected_rom6_profile);
}

C54xCorePointerDecision dsp54_diag_core_pointer_observe(
    const struct C54xState *state,
    C54xCorePointerObservation *observation)
{
    return dsp54_diag_core_pointer_observe_profile(state, observation, 0);
}

uint64_t dsp54_diag_private_observation_count(void)
{
    return dsp54_diag_private_observation_policy()->count;
}

static int core_pointer_observer_pc(uint16_t pc)
{
    switch (pc) {
    case 0xA23Au:
    case 0xA23Eu:
    case 0xA242u:
    case 0x4020u:
    case 0x4025u:
        return 1;
    default:
        return 0;
    }
}

/* Read only a real backing store. An absent API-RAM window is unknown here;
 * do not report the core's stale data[] fallback as live shared-RAM state. */
static C54xCorePointerMap core_pointer_live_word(
    const struct C54xState *state, uint32_t addr, uint16_t *value)
{
    if (addr >= C54X_DATA_SIZE)
        return C54X_CORE_POINTER_MAP_INVALID;

    if (addr >= C54X_API_BASE && addr < C54X_API_BASE + C54X_API_SIZE) {
        C54xCorePointerMap map;

        /* Match data_read's shared-RAM synchronization for the API window. */
        qemu_mutex_lock(&calypso_pcb_daram_lock);
        if (!state->api_ram) {
            map = C54X_CORE_POINTER_MAP_UNMAPPED;
        } else {
            *value = state->api_ram[addr - C54X_API_BASE];
            map = C54X_CORE_POINTER_MAP_API_RAM;
        }
        qemu_mutex_unlock(&calypso_pcb_daram_lock);
        return map;
    }

    if (addr >= 0x0060u)
        qemu_mutex_lock(&calypso_pcb_daram_lock);
    *value = state->data[addr];
    if (addr >= 0x0060u)
        qemu_mutex_unlock(&calypso_pcb_daram_lock);
    return C54X_CORE_POINTER_MAP_DATA;
}

C54xCorePointerMap dsp54_core_pointer_observer_read_word(
    const struct C54xState *state,
    uint16_t address,
    int private_obs_enabled,
    uint16_t *value)
{
    if (value)
        *value = 0u;
    if (!private_obs_enabled || !state || !value ||
        (uint32_t)address < DSP54_CORE_POINTER_DARAM_BASE ||
        (uint32_t)address >= C54X_DATA_SIZE)
        return C54X_CORE_POINTER_MAP_INVALID;
    return core_pointer_live_word(state, address, value);
}

C54xCorePointerDecision dsp54_core_pointer_observer_observe(
    const struct C54xState *state,
    C54xCorePointerObservation *observation,
    int private_obs_enabled,
    int selected_rom6_profile)
{
    uint16_t pc;

    if (!state || !observation)
        return C54X_CORE_POINTER_SUPPRESS;
    memset(observation, 0, sizeof *observation);
    if (!private_obs_enabled) {
        if (g_corepcwhen_redacted_rows >=
            DSP54_CORE_POINTER_OBSERVER_MAX_ROWS)
            return C54X_CORE_POINTER_SUPPRESS;
        ++g_corepcwhen_redacted_rows;
        return C54X_CORE_POINTER_REDACT;
    }

    pc = (uint16_t)state->pc;
    if (pc == C54X_ROM6_RSSI_SELECTOR_BIT_TEST_PC) {
        if (!selected_rom6_profile)
            return C54X_CORE_POINTER_LEGACY;
        if (g_rom6_rssi_observer_rows >=
            DSP54_CORE_POINTER_OBSERVER_MAX_ROWS)
            return C54X_CORE_POINTER_SUPPRESS;

        ++g_rom6_rssi_observer_rows;
        observation->rom6_rssi_selector_flags_addr =
            C54X_ROM6_RSSI_SELECTOR_FLAGS_ADDR;
        observation->rom6_rssi_selector_flags_map = core_pointer_live_word(
            state, observation->rom6_rssi_selector_flags_addr,
            &observation->rom6_rssi_selector_flags);
        observation->rom6_rssi_statistic_candidate_addr =
            C54X_ROM6_RSSI_STATISTIC_CANDIDATE_ADDR;
        observation->rom6_rssi_statistic_candidate_map = core_pointer_live_word(
            state, observation->rom6_rssi_statistic_candidate_addr,
            &observation->rom6_rssi_statistic_candidate);
        observation->rom6_rssi_threshold_candidate_addr =
            C54X_ROM6_RSSI_THRESHOLD_CANDIDATE_ADDR;
        observation->rom6_rssi_threshold_candidate_map =
            core_pointer_live_word(
                state, observation->rom6_rssi_threshold_candidate_addr,
                &observation->rom6_rssi_threshold_candidate);
        return C54X_CORE_POINTER_ROM6_RSSI_BRANCH_INPUT;
    }
    if (!core_pointer_observer_pc(pc))
        return C54X_CORE_POINTER_LEGACY;
    if (g_core_pointer_observer_rows >= DSP54_CORE_POINTER_OBSERVER_MAX_ROWS)
        return C54X_CORE_POINTER_SUPPRESS;

    ++g_core_pointer_observer_rows;
    observation->ar2 = state->ar[2];
    observation->ar2_map = core_pointer_live_word(
        state, observation->ar2, &observation->ar2_value);
    observation->ar5 = state->ar[5];
    observation->ar5_map = core_pointer_live_word(
        state, observation->ar5, &observation->ar5_value);
    observation->mmr_al = (uint16_t)((uint64_t)state->a & 0xffffu);
    observation->mmr_ah = (uint16_t)(((uint64_t)state->a >> 16) & 0xffffu);
    return C54X_CORE_POINTER_NARROW;
}
