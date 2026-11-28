/* Exact formatters for the bounded MCU-to-DSP HPI write observers. */

#include "dsp/host/dsp54_upload_trace.h"

#include <stdio.h>

static unsigned long long steps_k(uint64_t steps)
{
    return (unsigned long long)(steps / 1000u);
}

static const char *cmd_tag(uint32_t word_index)
{
    if (word_index == 0x52u)
        return "MDISND_TAIL";
    if (word_index == 0x53u)
        return "MDISND_HEAD";
    if (word_index == 0x81u)
        return "PORT1_CMD";
    if (word_index == 0x80u)
        return "PORT2";
    return "MDISND_RING";
}

void dsp54_upload_trace_emit(const Dsp54UploadTraceEvent *event)
{
    if (!event)
        return;

    switch (event->kind) {
        case DSP54_UPLOAD_TRACE_FIRST_TOUCH:
            fprintf(stderr,
                    "[dsp54] HPI write FIRST-TOUCH word 0x%03X "
                    "(mcu 0x%05X) = 0x%04X @dsp_steps=%lluk\n",
                    (unsigned)event->word_index, (unsigned)event->addr,
                    (unsigned)event->value, steps_k(event->dsp_steps));
            break;
        case DSP54_UPLOAD_TRACE_CMDLOG:
            fprintf(stderr,
                    "[dsp54] CMDLOG #%u %s word 0x%02X (mcu 0x%05X) "
                    "= 0x%04X @dsp_steps=%lluk\n",
                    (unsigned)event->ordinal, cmd_tag(event->word_index),
                    (unsigned)event->word_index, (unsigned)event->addr,
                    (unsigned)event->value, steps_k(event->dsp_steps));
            break;
        case DSP54_UPLOAD_TRACE_HDRLOG:
            fprintf(stderr,
                    "[dsp54] HDRLOG #%u %s=0x%04X @%lluk "
                    "hdr[7B..7F]=%04X %04X %04X %04X %04X | "
                    "low: 100=%04X 126=%04X 500=%04X 580=%04X 700=%04X | "
                    "run: 926=%04X D00=%04X D80=%04X F00=%04X\n",
                    (unsigned)event->ordinal,
                    event->trigger_reply ? "reply" : "hdr7F",
                    (unsigned)event->value, steps_k(event->dsp_steps),
                    (unsigned)event->header[0], (unsigned)event->header[1],
                    (unsigned)event->header[2], (unsigned)event->header[3],
                    (unsigned)event->header[4], (unsigned)event->low[0],
                    (unsigned)event->low[1], (unsigned)event->low[2],
                    (unsigned)event->low[3], (unsigned)event->low[4],
                    (unsigned)event->run[0], (unsigned)event->run[1],
                    (unsigned)event->run[2], (unsigned)event->run[3]);
            break;
        case DSP54_UPLOAD_TRACE_HOMELOG:
            fprintf(stderr,
                    "[dsp54] HOMELOG: MCU->home k=0x%03X (DSP 0x%04X) "
                    "= 0x%04X @dsp_steps=%lluk\n",
                    (unsigned)event->word_index,
                    (unsigned)(0x800u + event->word_index),
                    (unsigned)event->value, steps_k(event->dsp_steps));
            break;
        case DSP54_UPLOAD_TRACE_CELLWATCH:
            fprintf(stderr,
                    "[dsp54] CELLWATCH-MCU [0x%04X] <- 0x%04X "
                    "mcu_pc=0x%06X @%lluk\n",
                    (unsigned)event->word_index, (unsigned)event->value,
                    (unsigned)event->mcu_pc, steps_k(event->dsp_steps));
            break;
    }
}
