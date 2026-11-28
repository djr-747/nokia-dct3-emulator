#define _POSIX_C_SOURCE 200809L

#include "harness/diagnostics/dsp54_a5_p0f_contract.h"

#include "models/dsp54_model_contract.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Scratch logs are memory-backed (open_memstream) rather than tmpfile():
 * glibc tmpfile() always targets /tmp, so a scratch-filesystem outage
 * (e.g. write() failing EDQUOT) would surface here as zero log bytes even
 * though the observer emitted correctly. Memory streams keep this contract
 * test hermetic; every assertion below is unchanged. */
static FILE *open_scratch(char **buffer, size_t *length)
{
    FILE *stream = open_memstream(buffer, length);
    assert(stream);
    return stream;
}

static void close_scratch(FILE *stream, char *buffer)
{
    assert(stream);
    fclose(stream);
    free(buffer);
}

static size_t read_stream(FILE *stream, char *buffer, size_t capacity)
{
    size_t got;
    assert(stream);
    assert(capacity > 0u);
    fflush(stream);
    rewind(stream);
    got = fread(buffer, 1u, capacity - 1u, stream);
    buffer[got] = '\0';
    /* Leave the stream positioned for append: memory-backed scratch logs
     * overwrite from the read position on the next emit unless explicitly
     * repositioned, while regular files already sit at end-of-read here. */
    fseek(stream, 0, SEEK_END);
    return got;
}

static unsigned newline_count(const char *text)
{
    unsigned count = 0u;
    while (*text) {
        if (*text++ == '\n')
            ++count;
    }
    return count;
}

int main(void)
{
    Dsp54A5P0fObserver off, on, selector_off;
    Dsp54A5P0fWriteEvent write_event = {
        .machine_token = 0x1234u,
        .dsp_step = 123456u,
        .port = 0x0fu,
        .old_word = 0x1234u,
        .new_word = DSP54_A5_P0F_CONTRACT_DEFAULT_WORD,
        .active_word_before = 0x1234u,
        .active_word_after = DSP54_A5_P0F_CONTRACT_DEFAULT_WORD,
        .deadline_before = 0u,
        .deadline_after = 9000u,
        .generation_before = 4u,
        .generation_after = 5u,
        .writer_pc = 0x5A9Cu,
        .protocol = DSP54_RF_PROTOCOL_ROM6,
        .board_topology = DSP54_RF_TOPOLOGY_HAGAR,
        .writer_pc_available = 1u,
    };
    Dsp54A5P0fWriteEvent write_snapshot = write_event;
    Dsp54A5P0fWriteEvent filtered_write = write_event;
    Dsp54A5P0fWriteEvent shadow_write = write_event;
    Dsp54A5P0fWriteEvent unavailable_pc_write = write_event;
    Dsp54A5P0fWriteEvent unavailable_pc_snapshot;
    Dsp54A5P0fWriteEvent target_write = write_event;
    Dsp54A5P0fObserver quota, selected, incomplete_summary;
    Dsp54A5P0fExpiryEvent target_expiry, profile_mismatch, profile_gatefail;
    Dsp54A5P0fExpiryEvent hold_path_expiry;
    Dsp54A5P0fExpiryEvent wrong_expiry = {
        .machine_token = 0x5678u,
        .mono_cycles = 1300000u,
        .dsp_step = 124000u,
        .port = 0x0fu,
        .active_word_before = 0x7777u,
        .active_word_after = DSP54_A5_P0F_CONTRACT_DEFAULT_WORD,
        .deadline_before = 9000u,
        .deadline_after = 0u,
        .generation_before = 20u,
        .generation_after = 20u,
        .protocol = DSP54_RF_PROTOCOL_ROM6,
        .board_topology = DSP54_RF_TOPOLOGY_HAGAR,
        .action = "existing_p1_bit3_request_and_cmdlevel_eval",
    };
    Dsp54A5P0fExpiryEvent expiry_event = {
        .machine_token = 0x5678u,
        .mono_cycles = 1300100u,
        .dsp_step = 124100u,
        .port = 0x0fu,
        .active_word_before = DSP54_A5_P0F_CONTRACT_DEFAULT_WORD,
        .active_word_after = 0u,
        .deadline_before = 9000u,
        .deadline_after = 0u,
        .generation_before = 21u,
        .generation_after = 21u,
        .protocol = DSP54_RF_PROTOCOL_ROM6,
        .board_topology = DSP54_RF_TOPOLOGY_HAGAR,
        .action = "existing_p1_bit3_request_and_cmdlevel_eval",
        .handoff_gates = {
            .rf_deadline_mono_cycles = 0u,
            .rf_block_generation = 9u,
            .p03_latch = 1u,
            .p04_word = 0x3A98u,
            .active_p0f_word = 0x3A98u,
            .rx_block_clock_enabled = 1u,
            .rx_stream_enabled = 1u,
            .active_phasebank = 0u,
            .p29_pending = 0u,
            .full_handoff_conjunction_match = 1u,
            .valid = 1u,
        },
    };
    Dsp54A5P0fExpiryEvent expiry_snapshot = expiry_event;
    char *off_buf = NULL, *on_buf = NULL;
    char *quota_buf = NULL, *selected_buf = NULL;
    char *default_filter_buf = NULL, *complete_summary_buf = NULL;
    char *incomplete_summary_buf = NULL, *unclassified_summary_buf = NULL;
    size_t off_len = 0u, on_len = 0u;
    size_t quota_len = 0u, selected_len = 0u;
    size_t default_filter_len = 0u, complete_summary_len = 0u;
    size_t incomplete_summary_len = 0u, unclassified_summary_len = 0u;
    FILE *off_log = open_scratch(&off_buf, &off_len);
    FILE *on_log = open_scratch(&on_buf, &on_len);
    FILE *quota_log = open_scratch(&quota_buf, &quota_len);
    FILE *selected_log = open_scratch(&selected_buf, &selected_len);
    FILE *default_filter_log =
        open_scratch(&default_filter_buf, &default_filter_len);
    FILE *complete_summary_log =
        open_scratch(&complete_summary_buf, &complete_summary_len);
    FILE *incomplete_summary_log =
        open_scratch(&incomplete_summary_buf, &incomplete_summary_len);
    FILE *unclassified_summary_log =
        open_scratch(&unclassified_summary_buf, &unclassified_summary_len);
    char output[8192];

    assert(DSP54_A5_P0F_CONTRACT_DEFAULT_WORD == 0x0ED8u);
    assert(off_log && on_log && quota_log && selected_log &&
           default_filter_log && complete_summary_log &&
           incomplete_summary_log && unclassified_summary_log);
    unavailable_pc_write.writer_pc = 0xBEEFu;
    unavailable_pc_write.writer_pc_available = 0u;
    unavailable_pc_snapshot = unavailable_pc_write;

    /* Off/on calls receive immutable event samples, so the bridge's sampled
     * result cannot be changed by diagnostic collection. */
    dsp54_a5_p0f_observer_configure(&off, 0,
                                    DSP54_A5_P0F_CONTRACT_DEFAULT_WORD,
                                    2u, 2u, 0);
    dsp54_a5_p0f_observer_write(&off, off_log, &write_event);
    assert(memcmp(&write_event, &write_snapshot, sizeof write_event) == 0);
    dsp54_a5_p0f_observer_expiry(&off, off_log, &expiry_event);
    assert(memcmp(&expiry_event, &expiry_snapshot, sizeof expiry_event) == 0);
    assert(read_stream(off_log, output, sizeof output) == 0u);
    assert(off.write_event_count == 0u);
    assert(off.expiry_event_count == 0u);

    /* The machine token and all active tuple fields are immutable samples. */
    dsp54_a5_p0f_observer_configure(&on, 1,
                                   DSP54_A5_P0F_CONTRACT_DEFAULT_WORD,
                                   4u, 4u, 0);
    filtered_write.port = 0x04u;
    dsp54_a5_p0f_observer_write(&on, on_log, &filtered_write);
    filtered_write.port = 0x0fu;
    filtered_write.new_word = 0x7777u;
    filtered_write.old_word = 0x7777u;
    filtered_write.active_word_before = 0x7777u;
    filtered_write.active_word_after = 0x7777u;
    dsp54_a5_p0f_observer_write(&on, on_log, &filtered_write);
    dsp54_a5_p0f_observer_expiry(&on, on_log, &wrong_expiry);
    assert(on.write_event_count == 0u);
    assert(on.expiry_event_count == 0u);

    dsp54_a5_p0f_observer_write(&on, on_log, &write_event);
    assert(memcmp(&write_event, &write_snapshot, sizeof write_event) == 0);
    shadow_write.machine_token = 0x5678u;
    shadow_write.dsp_step = 123900u;
    shadow_write.old_word = 0x7777u;
    shadow_write.new_word = 0x7777u;
    shadow_write.active_word_before = DSP54_A5_P0F_CONTRACT_DEFAULT_WORD;
    shadow_write.active_word_after = DSP54_A5_P0F_CONTRACT_DEFAULT_WORD;
    shadow_write.deadline_before = 9000u;
    shadow_write.deadline_after = 9000u;
    shadow_write.generation_before = 20u;
    shadow_write.generation_after = 21u;
    dsp54_a5_p0f_observer_write(&on, on_log, &shadow_write);
    assert(shadow_write.generation_after != write_event.generation_after);
    dsp54_a5_p0f_observer_expiry(&on, on_log, &expiry_event);
    assert(memcmp(&expiry_event, &expiry_snapshot, sizeof expiry_event) == 0);
    assert(on.write_event_count == 2u);
    assert(on.expiry_event_count == 1u);
    dsp54_a5_p0f_observer_write(&on, on_log, &unavailable_pc_write);
    assert(memcmp(&unavailable_pc_write, &unavailable_pc_snapshot,
                  sizeof unavailable_pc_write) == 0);
    assert(on.write_event_count == 3u);
    dsp54_a5_p0f_observer_write(&on, on_log, &write_event);
    assert(on.write_event_count == 4u);
    dsp54_a5_p0f_observer_write(&on, on_log, &write_event);
    assert(on.write_event_count == 4u);
    assert(on.expiry_event_count == 1u);

    assert(read_stream(on_log, output, sizeof output) > 0u);
    assert(newline_count(output) == 5u);
    assert(strstr(output, "\"schema\":\"dsp54.a5-p0f.v4\""));
    assert(strstr(output, "\"event\":\"write\""));
    assert(strstr(output, "\"event\":\"expiry\""));
    assert(strstr(output, "\"protocol\":\"ROM6\""));
    assert(strstr(output, "\"board_topology\":\"HAGAR\""));
    assert(strstr(output, "\"machine_token\":\"0x0000000000001234\""));
    assert(strstr(output, "\"machine_token\":\"0x0000000000005678\""));
    assert(strstr(output, "\"raw_old_word\":\"0x7777\""));
    assert(strstr(output, "\"active_word_before\":\"0x0ed8\""));
    assert(strstr(output, "\"deadline_before_mono_cycles\":9000"));
    assert(strstr(output, "\"generation_before\":20,\"generation_after\":21"));
    assert(strstr(output,
                  "\"writer_pc_available\":true,\"writer_pc\":\"0x5a9c\""));
    assert(strstr(output,
                  "\"writer_pc_available\":false,\"writer_pc\":\"unavailable\""));
    assert(strstr(output,
                  "\"writer_pc_available\":false,\"writer_pc\":\"unavailable\","
                  "\"handoff_gates_valid\":true"));
    assert(strstr(output, "\"mono_cycles\":1300100,\"dsp_step\":124100"));
    assert(strstr(output,
                  "\"rx_block_clock_enabled\":1,\"rx_stream_enabled\":1"));
    assert(strstr(output, "\"p03_bit0\":1,\"p04_word\":\"0x3a98\""));
    assert(strstr(output, "\"active_p0f_word\":\"0x3a98\""));
    assert(strstr(output, "\"active_phasebank\":0,\"p29_pending\":0"));
    assert(strstr(output, "\"full_handoff_conjunction_match\":true"));
    assert(strstr(output, "\"rf_deadline_mono_cycles\":0,\"rf_block_generation\":9"));
    assert(!strstr(output, "\"writer_pc\":\"0xbeef\""));
    assert(strstr(output, "\"action\":\"existing_active_target_preserved\""));
    assert(strstr(output, "\"action\":\"existing_p1_bit3_request_and_cmdlevel_eval\""));
    assert(!strstr(output, "correlation_generation"));
    assert(!strstr(output, "replaced_generation"));

    /* A 3A98 target expiry has its own bounded quota, independent of writes. */
    target_write.new_word = 0x3A98u;
    target_write.active_word_after = 0x3A98u;
    target_write.deadline_after = 900000u;
    target_write.generation_after = 22u;
    target_expiry = expiry_event;
    target_expiry.active_word_before = 0x3A98u;
    target_expiry.active_word_after = 0u;
    target_expiry.generation_before = 22u;
    target_expiry.generation_after = 22u;
    dsp54_a5_p0f_observer_configure(&quota, 1, 0x3A98u, 1u, 2u, 0);
    dsp54_a5_p0f_observer_write(&quota, quota_log, &target_write);
    dsp54_a5_p0f_observer_write(&quota, quota_log, &target_write);
    dsp54_a5_p0f_observer_expiry(&quota, quota_log, &wrong_expiry);
    dsp54_a5_p0f_observer_expiry(&quota, quota_log, &target_expiry);
    dsp54_a5_p0f_observer_expiry(&quota, quota_log, &target_expiry);
    dsp54_a5_p0f_observer_expiry(&quota, quota_log, &target_expiry);
    assert(quota.write_event_count == 1u);
    assert(quota.expiry_event_count == 2u);
    assert(read_stream(quota_log, output, sizeof output) > 0u);
    assert(newline_count(output) == 3u);
    assert(strstr(output, "\"target_word\":\"0x3a98\""));

    /* The selector checks P04 before quota. Several nonmatching 3A98
     * expiries precede selected rows without consuming the expiry quota. */
    profile_mismatch = target_expiry;
    profile_mismatch.handoff_gates.p04_word = 0x0174u;
    profile_mismatch.handoff_gates.full_handoff_conjunction_match = 0u;
    profile_gatefail = target_expiry;
    profile_gatefail.handoff_gates.rf_deadline_mono_cycles = 55u;
    profile_gatefail.handoff_gates.full_handoff_conjunction_match = 0u;
    dsp54_a5_p0f_observer_configure(&selected, 1, 0x3A98u, 1u, 2u, 1);
    dsp54_a5_p0f_observer_expiry(&selected, selected_log, &wrong_expiry);
    for (unsigned i = 0u; i < 4u; ++i) {
        profile_mismatch.dsp_step = 10u + i;
        profile_mismatch.mono_cycles = 100u + i;
        dsp54_a5_p0f_observer_expiry(&selected, selected_log,
                                     &profile_mismatch);
    }
    assert(selected.target_expiry_count == 4u);
    assert(selected.p04_3a98_count == 0u);
    assert(selected.expiry_event_count == 0u);
    for (unsigned i = 0u; i < 3u; ++i) {
        target_expiry.dsp_step = 20u + i;
        target_expiry.mono_cycles = 200u + i;
        dsp54_a5_p0f_observer_expiry(&selected, selected_log,
                                     &target_expiry);
    }
    profile_gatefail.dsp_step = 30u;
    profile_gatefail.mono_cycles = 300u;
    dsp54_a5_p0f_observer_expiry(&selected, selected_log, &profile_gatefail);
    assert(selected.target_expiry_count == 8u);
    assert(selected.p04_3a98_count == 4u);
    assert(selected.all_gates_count == 3u);
    assert(selected.expiry_event_count == 2u);
    assert(selected.dropped_qualifying_rows == 2u);
    dsp54_a5_p0f_observer_write(&selected, selected_log, &target_write);
    dsp54_a5_p0f_observer_write(&selected, selected_log, &target_write);
    assert(selected.write_event_count == 1u);
    assert(read_stream(selected_log, output, sizeof output) > 0u);
    assert(newline_count(output) == 3u);

    /* With the selector off, target-only expiry output remains unchanged. */
    dsp54_a5_p0f_observer_configure(&selector_off, 1, 0x3A98u,
                                   1u, 2u, 0);
    dsp54_a5_p0f_observer_expiry(&selector_off, default_filter_log,
                                 &profile_mismatch);
    assert(selector_off.expiry_event_count == 1u);
    assert(read_stream(default_filter_log, output, sizeof output) > 0u);
    assert(newline_count(output) == 1u);

    incomplete_summary = selected;
    dsp54_a5_p0f_observer_capture_summary(&selected, complete_summary_log, 1);
    dsp54_a5_p0f_observer_capture_summary(&incomplete_summary,
                                          incomplete_summary_log, 0);
    assert(read_stream(complete_summary_log, output, sizeof output) > 0u);
    assert(strstr(output, "\"capture_complete\":true"));
    assert(strstr(output, "\"target_expiry_count\":8"));
    assert(strstr(output, "\"unclassified_expiry_count\":0"));
    assert(strstr(output, "\"p04_3a98_count\":4"));
    assert(strstr(output, "\"all_gates_count\":3"));
    assert(strstr(output, "\"emitted_qualifying_rows\":2"));
    assert(strstr(output, "\"dropped_qualifying_rows\":2"));
    assert(strstr(output, "\"target_expiry_dsp_step_min\":10"));
    assert(strstr(output, "\"target_expiry_dsp_step_max\":30"));
    assert(strstr(output, "\"target_expiry_mono_cycles_min\":100"));
    assert(strstr(output, "\"target_expiry_mono_cycles_max\":300"));
    assert(read_stream(incomplete_summary_log, output, sizeof output) > 0u);
    assert(strstr(output, "\"capture_complete\":false"));

    /* ctsi_hold_presch_compare bypasses the later handoff snapshot. Preserve
     * that target expiry as unclassified rather than calling it a P04 miss. */
    hold_path_expiry = target_expiry;
    hold_path_expiry.dsp_step = 40u;
    hold_path_expiry.mono_cycles = 400u;
    hold_path_expiry.handoff_gates = (Dsp54A5P0fHandoffGates){ 0 };
    dsp54_a5_p0f_observer_capture_begin(&selected);
    dsp54_a5_p0f_observer_expiry(&selected, selected_log, &hold_path_expiry);
    assert(selected.target_expiry_count == 1u);
    assert(selected.unclassified_expiry_count == 1u);
    assert(selected.p04_3a98_count == 0u);
    assert(selected.all_gates_count == 0u);
    assert(selected.expiry_event_count == 0u);
    assert(selected.dropped_qualifying_rows == 0u);
    dsp54_a5_p0f_observer_capture_summary(&selected,
                                          unclassified_summary_log, 1);
    assert(read_stream(unclassified_summary_log, output, sizeof output) > 0u);
    assert(strstr(output, "\"capture_complete\":true"));
    assert(strstr(output, "\"target_expiry_count\":1"));
    assert(strstr(output, "\"unclassified_expiry_count\":1"));
    assert(strstr(output, "\"p04_3a98_count\":0"));

    /* Default target-only logging still records that same hold-path expiry. */
    dsp54_a5_p0f_observer_expiry(&selector_off, default_filter_log,
                                 &hold_path_expiry);
    assert(selector_off.target_expiry_count == 2u);
    assert(selector_off.expiry_event_count == 2u);
    assert(read_stream(default_filter_log, output, sizeof output) > 0u);
    assert(newline_count(output) == 2u);
    assert(strstr(output, "\"handoff_gates_valid\":false"));

    /* Per-run capture reset leaves existing write quota behavior untouched. */
    dsp54_a5_p0f_observer_capture_begin(&selected);
    assert(selected.target_expiry_count == 0u);
    assert(selected.unclassified_expiry_count == 0u);
    assert(selected.expiry_event_count == 0u);
    assert(selected.dropped_qualifying_rows == 0u);
    assert(selected.sample_clock_bounds_valid == 0u);
    assert(selected.write_event_count == 1u);

    close_scratch(off_log, off_buf);
    close_scratch(on_log, on_buf);
    close_scratch(quota_log, quota_buf);
    close_scratch(selected_log, selected_buf);
    close_scratch(default_filter_log, default_filter_buf);
    close_scratch(complete_summary_log, complete_summary_buf);
    close_scratch(incomplete_summary_log, incomplete_summary_buf);
    close_scratch(unclassified_summary_log, unclassified_summary_buf);
    puts("A5/P0F contract observer tests passed");
    return 0;
}
