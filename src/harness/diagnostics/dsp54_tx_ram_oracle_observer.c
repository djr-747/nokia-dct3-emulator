/* Application policy and rendering for the explicit diagnostic TX oracle. */
#include "dsp/host/dsp54_tx_ram_oracle_observer.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *tx_timing_gate_name(enum Dsp54TxTimingGate gate)
{
    switch (gate) {
    case DSP54_TX_TIMING_OK: return "ok";
    case DSP54_TX_TIMING_NO_OUTPUT: return "no-output";
    case DSP54_TX_TIMING_COUNTER_BLOCK_OFF: return "counter-block-off";
    case DSP54_TX_TIMING_COUNTER_INVALID: return "counter-invalid";
    case DSP54_TX_TIMING_COUNTER_UNANCHORED: return "counter-unanchored";
    case DSP54_TX_TIMING_TRACE_EPOCH_MISSING: return "trace-epoch-missing";
    case DSP54_TX_TIMING_SCALE_INVALID: return "scale-invalid";
    case DSP54_TX_TIMING_FREEFRAME_EPOCH_INVALID: return "freeframe-epoch-invalid";
    case DSP54_TX_TIMING_DEADLINE_ZERO: return "deadline-zero";
    case DSP54_TX_TIMING_PHASE_INVALID: return "phase-invalid";
    case DSP54_TX_TIMING_COUNTER_PERIOD_INVALID: return "counter-period-invalid";
    case DSP54_TX_TIMING_PROVIDER_AMBIGUOUS: return "provider-ambiguous";
    }
    return "unknown";
}

static const char *tx_clock_source_name(
    enum Dsp54TxRamOracleClockSource clock_source)
{
    switch (clock_source) {
    case DSP54_TX_RAM_ORACLE_CLOCK_LOCAL: return "local";
    case DSP54_TX_RAM_ORACLE_CLOCK_BTS_REFERENCE: return "bts-reference";
    }
    return "unknown";
}

Dsp54TxRamOracleOptions dsp54_tx_ram_oracle_options(void)
{
    const char *optin = getenv("DSP54_ROM6_TX_RAM_ORACLE");
    const char *mutation = getenv("DSP54_PRIVATE_MUTATION");
    const char *clock_optin = getenv("DSP54_ROM6_TX_RAM_ORACLE_BTS_CLOCK");
    Dsp54TxRamOracleOptions options = {0};
    int clock_option_valid = 1;

    options.enabled = optin && strcmp(optin, "1") == 0;
    options.private_mutation_enabled =
        mutation && strcmp(mutation, "1") == 0;
    options.clock_source = DSP54_TX_RAM_ORACLE_CLOCK_LOCAL;
    if (clock_optin && strcmp(clock_optin, "1") == 0) {
        options.clock_source = DSP54_TX_RAM_ORACLE_CLOCK_BTS_REFERENCE;
    } else if (clock_optin && strcmp(clock_optin, "0") != 0) {
        clock_option_valid = 0;
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] invalid BTS clock option; "
                "expected 0 or 1; diagnostic oracle refused\n");
    }
    /* The clock selector is policy only; it can never opt into the oracle. */
    if (!clock_option_valid)
        options.enabled = 0;
    if (optin && *optin && strcmp(optin, "0") != 0 &&
        strcmp(optin, "1") != 0)
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] invalid opt-in; expected 0 or 1\n");
    return options;
}

void dsp54_tx_ram_oracle_observe(const Dsp54TxRamOracleEvent *event)
{
    if (!event)
        return;
    switch (event->kind) {
    case DSP54_TX_RAM_ORACLE_BIND_NO_INSTANCE:
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] opt-in rejected clock=%s: "
                "no owned C54 instance\n",
                tx_clock_source_name(event->clock_source));
        break;
    case DSP54_TX_RAM_ORACLE_BIND_ALLOCATION_FAILED:
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] allocation failed clock=%s\n",
                tx_clock_source_name(event->clock_source));
        break;
    case DSP54_TX_RAM_ORACLE_BIND_REJECTED:
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] opt-in rejected clock=%s "
                "status=%u\n",
                tx_clock_source_name(event->clock_source), event->status);
        break;
    case DSP54_TX_RAM_ORACLE_BIND_ENABLED:
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] enabled clock=%s "
                "image=%u protocol=%u\n",
                tx_clock_source_name(event->clock_source),
                event->image, event->protocol);
        break;
    case DSP54_TX_RAM_ORACLE_READY:
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] ready clock=%s gen=%u "
                "captured_host=%llu captured_dsp=%llu assignment=%u epoch=%u\n",
                tx_clock_source_name(event->clock_source),
                event->generation,
                (unsigned long long)event->captured_host,
                (unsigned long long)event->captured_dsp,
                event->assignment_generation, event->assignment_epoch);
        break;
    case DSP54_TX_RAM_ORACLE_COMPLETE_ASSIGNMENT_REJECTED:
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] drop gen=%u "
                "reason=assignment-invalid-at-complete captured=%u/%u\n",
                event->generation, event->assignment_generation,
                event->assignment_epoch);
        break;
    case DSP54_TX_RAM_ORACLE_CONSUME_FAILED:
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] drop reason=collector-consume-failed\n");
        break;
    case DSP54_TX_RAM_ORACLE_WORD_REJECTED:
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] rejected addr=%04X "
                "prior_words=%u reason=%s\n",
                (unsigned)event->address, (unsigned)event->prior_words,
                event->address == 0x0439u ? "invalid-final-pad-or-length"
                                          : "unexpected-order-or-overlap");
        break;
    case DSP54_TX_RAM_ORACLE_SERVICE_NO_TIMING:
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] drop clock=%s gen=%u "
                "reason=no-timing-epoch "
                "gate=%s service_now=%llu scale=%llu counter_tick=%llu "
                "trace_generation=%llu epoch_next=%llu epoch_generation=%llu "
                "counter_count=%u counter_period=%u epoch_phase=%u "
                "counter_block=%u freeframe=%u counter_valid=%u "
                "counter_anchored=%u epoch_valid=%u\n",
                tx_clock_source_name(event->clock_source), event->generation,
                tx_timing_gate_name(event->timing.gate),
                (unsigned long long)event->timing.service_now,
                (unsigned long long)event->timing.scale,
                (unsigned long long)event->timing.counter_tick,
                (unsigned long long)event->timing.trace_generation,
                (unsigned long long)event->timing.epoch_next,
                (unsigned long long)event->timing.epoch_generation,
                (unsigned)event->timing.counter_count,
                (unsigned)event->timing.counter_period,
                (unsigned)event->timing.epoch_phase,
                event->timing.counter_block, event->timing.freeframe,
                event->timing.counter_valid, event->timing.counter_anchored,
                event->timing.epoch_valid);
        break;
    case DSP54_TX_RAM_ORACLE_SERVICE_REJECTED:
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] drop clock=%s gen=%u "
                "reason=assignment-or-scheduler-rejected result=%d\n",
                tx_clock_source_name(event->clock_source),
                event->generation, event->result);
        break;
    case DSP54_TX_RAM_ORACLE_SERVICE_NO_REFERENCE_TIMING:
        fprintf(stderr,
                "[UNFAITHFULL-TX-RAM-ORACLE] drop clock=%s gen=%u "
                "reason=no-reference-timing\n",
                tx_clock_source_name(event->clock_source), event->generation);
        break;
    }
}
