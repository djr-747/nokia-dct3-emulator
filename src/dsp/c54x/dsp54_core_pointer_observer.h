/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef DSP54_CORE_POINTER_OBSERVER_H
#define DSP54_CORE_POINTER_OBSERVER_H

#include "calypso_c54x.h"
#include "models/dsp54_model_contract.h"

typedef struct Dsp54PrivateObservationPolicy {
    int audit;
    int unlocked;
    uint64_t count;
    uint64_t allowed_count;
} Dsp54PrivateObservationPolicy;

Dsp54PrivateObservationPolicy *dsp54_diag_private_observation_policy(void);
void dsp54_core_pointer_observer_bind(C54xHostDiagOps *ops,
                                      Dsp54RfProtocol selected_protocol);

/* Data-space addresses below 0x60 are MMR/peripheral space, not DARAM.  This
 * helper is the one read boundary for the optional COREPCWHEN acquisition row:
 * it requires the caller's private-observation authorization before taking
 * the existing DARAM lock, and returns map validity instead of a stale mirror.
 */
enum { DSP54_CORE_POINTER_DARAM_BASE = 0x0060u };
C54xCorePointerMap dsp54_core_pointer_observer_read_word(
    const struct C54xState *state,
    uint16_t address,
    int private_obs_enabled,
    uint16_t *value);

/* Bounded COREPCWHEN A4 and ROM6 RSSI branch-input observations. The caller
 * owns the explicit private-observation gate and passes the selected profile;
 * this module only selects and reads narrow diagnostic rows. */
C54xCorePointerDecision dsp54_core_pointer_observer_observe(
    const struct C54xState *state,
    C54xCorePointerObservation *observation,
    int private_obs_enabled,
    int selected_rom6_profile);

#endif /* DSP54_CORE_POINTER_OBSERVER_H */
