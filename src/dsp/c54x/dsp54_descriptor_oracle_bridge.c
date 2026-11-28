/* Native UNFAITHFULL descriptor adapter; host lifetime, no port token. */
#include "dsp54_descriptor_oracle.h"
#include "dsp54_bridge_diag.h"
#include "dct3_dsp54.h"
#include <string.h>

/* Host-owned diagnostic sidecar, never copied into bridge snapshots. The
 * bounded first experiment permits one active native machine only. */
static struct {
    void *bridge;
    Dsp54 *dsp;
    const Dsp54OracleFixture *fixture;
    Dsp54DescriptorOracle controller;
    Dsp54Rom6RequestRow last_row;
    const void *queued_owner;
    uint32_t queued_generation;
} binding;

void dsp54_descriptor_oracle_bind(void *bridge, Dsp54 *dsp,
    const void *program, size_t program_bytes, int selected_rom6)
{
    const Dsp54OracleFixture *fixture;
    if (!bridge || !dsp)
        return;
    fixture = dsp54_descriptor_oracle_host_fixture(program, program_bytes);
    if (!fixture)
        return;
    if (!selected_rom6) {
        dsp54_descriptor_oracle_host_event(DSP54_ORACLE_ERROR, 0, NULL, 0,
                                           COBBA_RF_WINDOW_INVALID);
        return;
    }
    if (binding.bridge) {
        if (binding.bridge != bridge || binding.dsp != dsp)
            dsp54_descriptor_oracle_host_event(DSP54_ORACLE_ERROR, 0, NULL, 0,
                                               COBBA_RF_WINDOW_BUSY);
        return;
    }
    binding.bridge = bridge;
    binding.dsp = dsp;
    binding.fixture = fixture;
    dsp54_descriptor_oracle_init(&binding.controller, 1, 1,
        fixture->first_word, fixture->config);
}

void dsp54_descriptor_oracle_retire(const void *bridge)
{
    if (binding.bridge == bridge)
        memset(&binding, 0, sizeof binding);
}

int dsp54_descriptor_oracle_active(const void *bridge)
{
    return bridge && binding.bridge == bridge;
}

static void oracle_stop(uint64_t now, const Dsp54Rom6RequestRow *row,
    CobbaRfWindowAdmission reason)
{
    binding.controller.state = DSP54_ORACLE_ERROR;
    binding.controller.claim_available = 0u;
    dsp54_descriptor_oracle_host_stop(now, row, binding.controller.cursor, reason);
}

/* Check the existing FIFO without lazy RF accessors or modifying hardware.
 * Ordinary producer overwrite/append and another consumer are falsifiers. */
static void oracle_check_queue(CobbaRfOwner *owner, uint64_t now,
    const Dsp54Rom6RequestRow *row)
{
    const Dsp54DescriptorOracle *s = &binding.controller;
    CobbaRfDiagnosticQueueStatus queue;
    if (!s->queued_words)
        return;
    if (!cobba_rf_diagnostic_queue_status(owner, &queue) ||
        queue.owner_identity != binding.queued_owner ||
        queue.count != s->queued_words ||
        queue.generation != binding.queued_generation)
        oracle_stop(now, row, COBBA_RF_WINDOW_BUSY);
    if (queue.head_generation != binding.queued_generation ||
        queue.provider_id != binding.fixture->provider_id ||
        queue.window_id !=
            binding.fixture->window_id + s->admitted_windows - 1u ||
        queue.word_offset != s->cursor - s->queued_words)
        oracle_stop(now, row, COBBA_RF_WINDOW_BUSY);
}

void dsp54_descriptor_oracle_guard_p27(const void *bridge, Dsp54 *dsp,
    CobbaRfOwner *owner, uint64_t now)
{
    Dsp54Rom6RequestRow row = {0};
    if (!dsp54_descriptor_oracle_active(bridge) ||
        !dsp54_descriptor_oracle_tracks_queue(&binding.controller) ||
        !binding.controller.queued_words)
        return;
    /* UNFAITHFULL diagnostic bypass: recheck identity at the actual read,
     * including changes made inside the current core execution slice. */
    if (binding.dsp != dsp)
        oracle_stop(now, &row, COBBA_RF_WINDOW_INVALID);
    dsp54_diag_rom6_request_observe(dsp, 1, &row);
    if (dsp54_descriptor_oracle_prepop(&binding.controller, &row) != 1)
        oracle_stop(now, &row, COBBA_RF_WINDOW_INVALID);
    oracle_check_queue(owner, now, &row);
    binding.last_row = row;
    dsp54_descriptor_oracle_consume(&binding.controller);
}

int dsp54_descriptor_oracle_tick(void *bridge, Dsp54 *dsp,
    CobbaRfOwner *owner, uint64_t now, uint64_t cycles_per_qs)
{
    Dsp54Rom6RequestRow row = {0};
    Dsp54OracleState before;
    CobbaRfWindowAdmission admitted;
    const Dsp54OracleFixture *f;
    if (!dsp54_descriptor_oracle_active(bridge) || binding.dsp != dsp)
        return 0;
    before = binding.controller.state;
    if (before != DSP54_ORACLE_DISABLED && before != DSP54_ORACLE_DONE &&
        before != DSP54_ORACLE_ERROR &&
        !(before == DSP54_ORACLE_ARMED &&
          binding.controller.config.scenario == DSP54_ORACLE_SCENARIO_SINGLE)) {
        dsp54_diag_rom6_request_observe(dsp, 1, &row);
        if (row.valid)
            binding.last_row = row;
        dsp54_descriptor_oracle_observe(&binding.controller, &row, now, cycles_per_qs);
        if (binding.controller.state == DSP54_ORACLE_ERROR)
            oracle_stop(now, &row, COBBA_RF_WINDOW_INVALID);
        if (dsp54_descriptor_oracle_tracks_queue(&binding.controller))
            oracle_check_queue(owner, now, &row);
        if (binding.controller.state != before)
            dsp54_descriptor_oracle_host_event(binding.controller.state, now,
                &row, binding.controller.cursor, 0u);
    }
    if (!dsp54_descriptor_oracle_due(&binding.controller, now))
        return 0;
    f = binding.fixture;
    if (binding.controller.cursor > f->word_count ||
        (uint64_t)f->window_id + binding.controller.admitted_windows > UINT32_MAX ||
        f->word_count - (size_t)binding.controller.cursor < 32u) {
        admitted = COBBA_RF_WINDOW_INVALID;
    } else {
        CobbaRfDiagnosticWindow window = {
            f->words + (size_t)binding.controller.cursor, 32u,
            f->provider_id, f->window_id + binding.controller.admitted_windows,
            binding.controller.cursor,
            f->source_arfcn, f->burst
        };
        admitted = cobba_rf_enqueue_diagnostic_window(owner, &window);
    }
    dsp54_descriptor_oracle_finish(&binding.controller, admitted, now);
    if (admitted == COBBA_RF_WINDOW_OK &&
        dsp54_descriptor_oracle_tracks_queue(&binding.controller)) {
        CobbaRfDiagnosticQueueStatus queue;
        if (!cobba_rf_diagnostic_queue_status(owner, &queue))
            oracle_stop(now, &binding.last_row, COBBA_RF_WINDOW_BUSY);
        binding.queued_owner = queue.owner_identity;
        binding.queued_generation = queue.generation;
    }
    dsp54_descriptor_oracle_host_event(binding.controller.state, now, &binding.last_row,
        binding.controller.cursor, admitted);
    /* UNFAITHFULL continuation replaces input only: neither a second added
     * INT0 nor a second physical-producer claim is created. Existing native
     * interrupts/ordinary producers remain observable, including overwrite. */
    return admitted == COBBA_RF_WINDOW_OK &&
        binding.controller.admitted_windows == 1u;
}

int dsp54_descriptor_oracle_claim_bridge(const void *bridge, uint64_t now)
{
    int claimed = dsp54_descriptor_oracle_active(bridge) &&
        dsp54_descriptor_oracle_claim(&binding.controller, now);
    if (claimed)
        dsp54_descriptor_oracle_host_event(DSP54_ORACLE_CLAIMED, now, &binding.last_row,
            binding.controller.cursor, COBBA_RF_WINDOW_OK);
    return claimed;
}
