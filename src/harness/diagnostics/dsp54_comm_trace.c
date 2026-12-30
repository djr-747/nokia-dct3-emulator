/* Optional, bounded formatting edge for the DSP54 COMMLOG observer. */

#include "dsp/host/dsp_comm_trace.h"
#include "dsp/host/dsp54_upload_trace.h"

#include <stdio.h>
#include <stdlib.h>

static const char *comm_trace_kname(uint32_t k)
{
    switch (k) {
        case 0x02: return "VERSION_A";
        case 0x03: return "VERSION_B";
        case 0x52: return "MDISND_TAIL";
        case 0x53: return "MDISND_HEAD";
        case 0x54: return "HOSTCMD_REQ(p1)";
        case 0x55: return "HOSTCMD_ACK(p2)";
        case 0x5D: return "AUDIO_CMD";
        case 0x70: return "API_MAILBOX";
        case 0x71: return "UPLOADREQ/READY";
        case 0x72: return "UPLOADREPLY/GO";
        case 0x7F: return "MBOX0";
        case 0x80: return "MBOX1/PORT2";
        case 0x81: return "PORT1/CMD(legacy)";
        case 0xE4: return "MDIRCV_TAIL";
        case 0xE5: return "MDIRCV_HEAD";
        default: break;
    }
    if (k >= 0x7B && k <= 0x7E)
        return "UPLOADHEADER";
    if (k <= 0x51)
        return "MDISND_RING";
    if (k >= 0x82 && k <= 0xE3)
        return "MDIRCV_RING";
    if (k >= 0x100 && k <= 0x4FF)
        return "UPLOAD_BUF";
    return "window";
}

/* ---- DSPIFAUDIT ---- */
void dsp54_dspif_hint_emit(uint64_t dsp_steps, uint64_t edge)
{
    static unsigned count;
    if (count < 16u)
        fprintf(stderr, "[dsp54] HINT->IRQ4 #%u: DSP BSCR.b3 doorbell (edge %llu) -> "
                "MCU IRQ4 @dsp_steps=%lluk\n", ++count, (unsigned long long)edge,
                (unsigned long long)(dsp_steps / 1000u));
}

int dsp54_dspif_audit_requested(void)
{
    return getenv("DSP54_DSPIFAUDIT") != NULL;
}

void dsp54_dspif_audit_emit(uint64_t dsp_steps, uint32_t mcu_pc,
                            const char* dir,
                            uint32_t addr, int size, uint32_t value)
{
    static int n;
    if (n >= 400) return;
    if (!((addr >= 0x00030000u && addr < 0x00030040u) ||
          (addr >= 0x00040000u && addr < 0x00040040u))) return;
    fprintf(stderr, "[dspif-audit] @%-9llu %s [%05X] %s 0x%04X sz=%d mcu_pc=0x%06X (#%d)\n",
            (unsigned long long)dsp_steps, dir, addr,
            dir[0]=='W' ? "<=" : "->", (uint16_t)value, size,
            mcu_pc & 0xFFFFFFu, n);
    n++;
}

int dsp54_comm_trace_level(void)
{
    static int level = -1;

    if (level < 0) {
        const char *e = getenv("DSP54_COMMLOG");
        level = e ? atoi(e) : 0;
    }
    return level;
}

void dsp54_comm_trace_emit(const Dsp54CommTraceEvent *event)
{
    if (!event)
        return;

    switch (event->kind) {
        case DSP54_COMM_TRACE_READ:
            fprintf(stderr,
                    "[comm] @%-7lluk M->D READ      %-14s "
                    "[%05X k=%03X DSP %04X]->0x%04X  mcu_pc=0x%06X\n",
                    (unsigned long long)(event->dsp_steps / 1000u),
                    comm_trace_kname(event->word_index), event->addr,
                    event->word_index, 0x800u + event->word_index,
                    event->value, event->mcu_pc & 0xFFFFFFu);
            break;
        case DSP54_COMM_TRACE_RESET_CTRL:
            fprintf(stderr,
                    "[comm] @%-7lluk M->D RESET-CTRL  [%05X]=0x%02X  "
                    "bit0=%d (%s)        mcu_pc=0x%06X\n",
                    (unsigned long long)(event->dsp_steps / 1000u),
                    event->addr, event->value & 0xFFu,
                    (int)(event->value & 1u),
                    (event->value & 1u) ? "RELEASE" : "HOLD",
                    event->mcu_pc & 0xFFFFFFu);
            break;
        case DSP54_COMM_TRACE_CTSI_WDT:
            fprintf(stderr,
                    "[comm] @%-7lluk M     CTSI-WDT    [%05X]=0x%02X  "
                    "(%s)        mcu_pc=0x%06X\n",
                    (unsigned long long)(event->dsp_steps / 1000u),
                    event->addr, event->value & 0xFFu,
                    (event->value & 0xFFu) ? "kick" : "POWER-OFF",
                    event->mcu_pc & 0xFFFFFFu);
            break;
        case DSP54_COMM_TRACE_DSPINT:
            fprintf(stderr,
                    "[comm] @%-7lluk M->D DSPINT      [%05X]=0x%04X  "
                    "API=%d INT=%d (doorbell)  mcu_pc=0x%06X\n",
                    (unsigned long long)(event->dsp_steps / 1000u),
                    event->addr, event->value,
                    (event->value >> 1) & 1u, (event->value >> 2) & 1u,
                    event->mcu_pc & 0xFFFFFFu);
            break;
        case DSP54_COMM_TRACE_HPI_WRITE:
            fprintf(stderr,
                    "[comm] @%-7lluk M->D %-14s "
                    "[%05X k=%03X DSP %04X]=0x%04X     "
                    "mcu_pc=0x%06X\n",
                    (unsigned long long)(event->dsp_steps / 1000u),
                    comm_trace_kname(event->word_index), event->addr,
                    event->word_index, 0x800u + event->word_index,
                    event->value, event->mcu_pc & 0xFFFFFFu);
            break;
        case DSP54_COMM_TRACE_PORTR:
            fprintf(stderr,
                    "[comm] @%-7lluk D->R PORTR pa=0x%02X -> 0x%04X "
                    "(host cmd read)          dsp_pc=0x%04X\n",
                    (unsigned long long)(event->dsp_steps / 1000u),
                    event->pa, event->value, event->dsp_pc);
            break;
        case DSP54_COMM_TRACE_PORTW:
            fprintf(stderr,
                    "[comm] @%-7lluk M<-D PORT%-10u pa=0x%02X <= 0x%04X "
                    "(DSP->host mailbox)   dsp_pc=0x%04X\n",
                    (unsigned long long)(event->dsp_steps / 1000u),
                    event->pa, event->pa, event->value, event->dsp_pc);
            break;
        case DSP54_COMM_TRACE_HINT:
            fprintf(stderr,
                    "[comm] @%-7lluk M<-D HINT       BSCR.b3 doorbell -> "
                    "MCU IRQ4 (edge %llu)   dsp_pc=0x%04X\n",
                    (unsigned long long)(event->dsp_steps / 1000u),
                    (unsigned long long)event->edge, event->dsp_pc);
            break;
        case DSP54_COMM_TRACE_RINGTICK:
            fprintf(stderr,
                    "[comm] @%-7lluk M<-D %-14s [k=%03X DSP %04X] "
                    "0x%04X->0x%04X  dsp_pc=0x%04X\n",
                    (unsigned long long)(event->dsp_steps / 1000u),
                    comm_trace_kname(event->word_index), event->word_index,
                    0x800u + event->word_index, event->old_value,
                    event->value, event->dsp_pc);
            break;
    }
}

/* Batching would hide individual MCU writes from these observers. */
static bool hpi_batch_allowed(void)
{
#if C54X_DIAGNOSTIC_BUILD
    if (getenv("DSP54_MDISND_INJECT"))
        return false;
#endif
    return !dsp54_comm_trace_level() && !dsp54_upload_trace_requested();
}

int dsp54_cold_upload_trial_enabled(void)
{
    static int enabled = -1;
    if (enabled < 0) {
        const char *setting = getenv("DSP54_BATCH_COLD_UPLOAD");
        enabled = setting && setting[0] == '1' && !setting[1] &&
                  hpi_batch_allowed();
    }
    return enabled;
}

int dsp54_resident_hpi_trial_enabled(void)
{
    static int enabled = -1;
    if (enabled < 0) {
        const char *setting = getenv("DSP54_BATCH_RESIDENT_HPI");
        enabled = setting && setting[0] >= '1' && setting[0] <= '3' && !setting[1] &&
                  hpi_batch_allowed() ? setting[0] - '0' : 0;
    }
    return enabled;
}
