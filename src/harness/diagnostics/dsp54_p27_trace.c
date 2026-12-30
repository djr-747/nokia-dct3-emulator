#include "dsp/host/dsp54_p27_trace.h"
#include <stdio.h>

void dsp54_trace_p27_transfer(const Dsp54P27Trace *trace, unsigned sequence)
{
    const Dsp54P27Write *row = &trace->transfer;
    fprintf(stderr,
            "[dsp54] P27-WRITE-TX #%u words=%u stored=%u hash=%08x "
            "pc=%04x-%04x host=%llu-%llu rtc=%llu-%llu dsp=%llu-%llu "
            "mode=%04x-%04x desc=%04x-%04x air=%u/%u-%u/%u "
            "diag_rach=%04x/%04x/%04x/%04x "
            "req=%u stage=%u "
            "producer_ar2=%04x producer_words=%u producer_hash=%08x producer=",
            sequence, row->words,
            row->stored, row->hash,
            row->first_pc, row->last_pc,
            (unsigned long long)row->first_host,
            (unsigned long long)row->last_host,
            (unsigned long long)row->first_rtc,
            (unsigned long long)row->last_rtc,
            (unsigned long long)row->first_dsp,
            (unsigned long long)row->last_dsp,
            row->first_mode, row->last_mode,
            row->first_desc, row->last_desc,
            row->first_fn, row->first_pos,
            row->last_fn, row->last_pos,
            row->diag_rach_w1838,
            row->diag_rach_ra,
            row->diag_rach_delta,
            row->diag_rach_base,
            trace->req_valid,
            trace->start_stage,
            row->producer_ar2,
            row->producer_count,
            row->producer_hash);
    for (unsigned i = 0; i < row->producer_count; ++i)
        fprintf(stderr, "%s%04x", i ? "," : "",
                row->producer_words[i]);
    fputs(" p27_vals=", stderr);
    for (unsigned i = 0; i < row->stored; ++i)
        fprintf(stderr, "%s%04x", i ? "," : "", row->values[i]);
    if (row->stored < row->words)
        fputs(",...", stderr);
    fputc('\n', stderr);
}

void dsp54_trace_p27_capture(Dsp54P27History *history, const Dsp54P27Capture *r)
{
    int refill = history->captures && r->epoch != history->capture_epoch;
    history->capture_epoch = r->epoch;
    fprintf(stderr,
            "[dsp54] CAPTRACE-DIAG host=%llu dsp=%llu "
            "mode=%04x desc=%04x fn=%u bt32=%c bt56=%c "
            "w32=%04x w56=%04x w88=%04x "
            "rd#%u epoch=%u fcch=%u sync=%04x%s\n",
            (unsigned long long)r->host, (unsigned long long)r->dsp,
            r->mode, r->descriptor, r->frame, r->burst32, r->burst56,
            r->word32, r->word56, r->word88, ++history->captures, r->epoch,
            r->fcch, r->sync, refill ? " REFILL-MID-READOUT" : "");
}

void dsp54_trace_p27_producer(const Dsp54P27Producer *r, unsigned sequence)
{
    fprintf(stderr,
            "[dsp54] RFPROD #%u host=%llu rtc=%llu dsp=%llu "
            "pc=%04x b1=%04x mode=%04x desc=%04x "
            "p0f_gen=%llu p0f_deadline=%llu "
            "rf=%u/%u/%c fifo=%u master_qs=%llu "
            "src_valid=%u src_qs=%llu src=%u/%u/%c/%c "
            "src_block=%u\n",
            sequence, (unsigned long long)r->host, (unsigned long long)r->rtc,
            (unsigned long long)r->dsp, r->pc, r->b1, r->mode, r->descriptor,
            (unsigned long long)r->compare_generation, (unsigned long long)r->deadline,
            r->frame, r->pos, r->burst ? r->burst : '-', r->count,
            (unsigned long long)r->master_qs, r->valid ? 1u : 0u,
            (unsigned long long)r->source_qs, r->source_frame, r->source_pos,
            r->source_burst ? r->source_burst : '-',
            r->source_lane ? r->source_lane : '-', r->source_block);
}

void dsp54_trace_fcch_start(uint32_t frame, uint16_t block, uint16_t mode,
                            uint16_t pc, uint32_t time)
{
    fprintf(stderr, "[rf] FCCHSTART fn=%u block=%u mode=%u pc=%04x time=%u\n",
            frame, block, mode, pc, time);
}
