#include "dsp_sync_stats.h"
#include <stdlib.h>
#include <string.h>

static uint64_t histogram_count(const uint64_t *bins)
{
    uint64_t count = 0u;
    for (unsigned i = 0; i < DSP_SYNC_HISTOGRAM_BINS; ++i) count += bins[i];
    return count;
}

static void test_sync_stats(void)
{
    DspSyncStats *stats = calloc(1u, sizeof *stats);
    DspSyncEvent event = {.reason = DSP_SYNC_BUS_READ, .epoch = 1u,
        .issued = 8u, .wait_ns = 90u, .address = 0x200001u,
        .access_size = 2u, .has_access = 1, .had_worker = 1,
        .wait = {.target = 7u, .completed_at_entry = 6u, .spin_polls = 3u}};
    assert(stats);
    assert(dsp_sync_histogram_bin(0u) == 0u);
    assert(dsp_sync_histogram_bin(1u) == 1u);
    assert(dsp_sync_histogram_bin(2u) == 2u);
    assert(dsp_sync_histogram_bin(3u) == 2u);
    assert(dsp_sync_histogram_bin(UINT64_MAX) == DSP_SYNC_HISTOGRAM_BINS - 1u);
    dsp_sync_stats_observe(stats, &event);
    DspSyncReasonStats *r = &stats->reason[DSP_SYNC_BUS_READ];
    assert(r->requests == 1u && r->waits == 1u && r->spun == 1u && !r->ready && !r->slept);
    assert(r->outstanding[2] == 1u && r->requested_ticks[1] == 1u && r->issued_gap[0] == 1u);
    event.issued = 10u;
    event.wait = (DspDomainWaitObservation){.target = 10u, .completed_at_entry = 10u, .ready_at_entry = 1};
    event.wait_ns = 7u;
    dsp_sync_stats_observe(stats, &event);
    assert(r->ready == 1u && r->issued_gap[2] == 1u && r->outstanding[0] == 1u);
    event.issued = 11u;
    event.wait = (DspDomainWaitObservation){.target = 10u, .completed_at_entry = 9u,
        .spin_polls = 128u, .condition_waits = 2u};
    event.wait_ns = 5000u;
    dsp_sync_stats_observe(stats, &event);
    assert(r->slept == 1u && r->condition_waits == 2u && r->spun == 1u);
    assert(r->wait_ns == 5097u && r->pending_wait_ns == 5090u && r->max_wait_ns == 5000u);
    assert(r->outstanding_max == 2u && r->requested_max == 1u && r->gap_max == 2u);
    event.epoch = 2u; event.issued = 100u;
    event.wait = (DspDomainWaitObservation){.target = 100u, .completed_at_entry = 99u};
    event.wait_ns = 3u; event.result = -1;
    dsp_sync_stats_observe(stats, &event);
    assert(r->issued_gap[0] == 2u && r->spun == 1u); /* no phantom spin on failure/rejection */
    assert(histogram_count(r->issued_gap) == 4u && histogram_count(r->requested_ticks) == 4u);
    event.had_worker = 0; event.result = -1;
    dsp_sync_stats_observe(stats, &event);
    assert(r->requests == 5u && r->waits == 4u && r->no_worker == 1u && r->failures == 2u);
    unsigned found = 0u;
    for (unsigned i = 0; i < DSP_SYNC_ACCESS_SLOTS; ++i) {
        DspSyncAccessStats *a = &stats->access[i];
        if (a->used) { ++found; assert(a->requests == 5u && a->waits == 4u && a->wait_ns == 5100u); }
    }
    assert(found == 1u);
    DspSyncEvent other = event;
    other.reason = DSP_SYNC_BUS_WRITE; other.access_size = 4u;
    other.result = 0; other.had_worker = 1; other.wait_ns = 99999999u;
    other.wait = (DspDomainWaitObservation){.target = 100u, .completed_at_entry = 100u, .ready_at_entry = 1};
    dsp_sync_stats_observe(stats, &other);
    FILE *report = tmpfile(); assert(report);
    dsp_sync_stats_report(stats, report, 65000000u, 0);
    assert(stats->intervals == 1u && !r->requests && stats->previous_issue == 100u && stats->previous_epoch == 2u);
    rewind(report);
    char text[8192] = {0}; size_t count = fread(text, 1u, sizeof text - 1u, report);
    assert(count && !ferror(report) && feof(report)); fclose(report);
    assert(strstr(text, "interval=0 rtc=65000000 final=0 access_overflow=0"));
    assert(strstr(text, "reason=bus-read requests=5 no_worker=1 waits=4 ready=1 spun=1 slept=1"));
    assert(strstr(text, "rank=1 reason=bus-read address=0x00200001 size=2 requests=5"));
    assert(strstr(text, "rank=2 reason=bus-write address=0x00200001 size=4 requests=1"));
    assert(strstr(text, "wait_p50_le_ns=7 wait_p95_le_ns=5000"));
    /* Keep cross-interval batching continuity while resetting accumulated rows. */
    event.result = 0; event.had_worker = 1; event.issued = 104u;
    dsp_sync_stats_observe(stats, &event);
    assert(r->issued_gap[3] == 1u);
    /* Exhausted/colliding tables fail visibly, with bounded lookup work. */
    for (unsigned i = 0; i < DSP_SYNC_ACCESS_SLOTS; ++i)
        stats->access[i] = (DspSyncAccessStats){.used = 1u, .address = UINT32_MAX};
    dsp_sync_stats_observe(stats, &event);
    assert(stats->access_overflow == 1u);
    event.reason = (DspSyncReason)999u; event.has_access = 0;
    dsp_sync_stats_observe(stats, &event);
    assert(stats->reason[DSP_SYNC_UNCLASSIFIED].requests == 1u);
    free(stats);
    puts("dsp sync stats: reasons, wait classes, histograms, addresses, overflow, interval reset PASS");
}
