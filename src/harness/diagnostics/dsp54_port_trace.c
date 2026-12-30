/* Resolve process settings before the bridge installs port callbacks. */
#include "dsp/host/dsp54_port_trace.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int parse_range(const char *text,
                       uint64_t *lo_out,
                       uint64_t *hi_out)
{
    const char *comma;
    const char *p;
    char *end;
    unsigned long long lo;
    unsigned long long hi;

    if (!text || !lo_out || !hi_out)
        return 0;
    comma = text;
    while (*comma && *comma != ',') {
        if (*comma < '0' || *comma > '9')
            return 0;
        ++comma;
    }
    if (comma == text || *comma != ',' || !comma[1])
        return 0;
    for (p = comma + 1; *p; ++p) {
        if (*p < '0' || *p > '9')
            return 0;
    }

    errno = 0;
    lo = strtoull(text, &end, 10);
    if (errno == ERANGE || end != comma || lo > UINT64_MAX)
        return 0;
    errno = 0;
    hi = strtoull(comma + 1, &end, 10);
    if (errno == ERANGE || end == comma + 1 || *end || hi > UINT64_MAX ||
        lo > hi)
        return 0;

    *lo_out = (uint64_t)lo;
    *hi_out = (uint64_t)hi;
    return 1;
}

static void select_port(Dsp54PortTrace *trace, unsigned pa)
{
    trace->ports[pa >> 5] |= UINT32_C(1) << (pa & 31u);
}

static void select_ports(Dsp54PortTrace *trace, const char *list)
{
    static const uint8_t defaults[] = {
        0x03u, 0x04u, 0x0Cu, 0x0Du, 0x0Eu, 0x0Fu, 0x10u, 0x29u, 0x31u, 0x32u
    };
    bool selected = false;
    if (list && *list) {
        char buf[128];
        snprintf(buf, sizeof buf, "%s", list);
        for (char *p = buf; p && *p; ) {
            char *next = strchr(p, ',');
            if (next) *next++ = '\0';
            if (*p) {
                unsigned pa = (unsigned)strtoul(p, NULL, 16);
                if (pa < 256u) {
                    select_port(trace, pa);
                    selected = true;
                }
            }
            p = next;
        }
    }
    if (!selected)
        for (size_t i = 0; i < sizeof defaults / sizeof defaults[0]; ++i)
            select_port(trace, defaults[i]);
}

static bool nonzero(const char *value)
{
    return value && *value && strtol(value, NULL, 0) != 0;
}

Dsp54PortLog dsp54_port_log_settings(void)
{
    return (Dsp54PortLog){
        .log = getenv("DSP54_LOG") != NULL,
        .rflog = getenv("DSP54_RFLOG") != NULL,
        .rfprodtrace = getenv("DSP54_RF_PRODUCER_TRACE") != NULL,
        .fcchpairtrace = getenv("DSP54_FCCHPAIRTRACE") != NULL,
        .cobbalog = getenv("DSP54_COBBALOG") != NULL,
        .rf_windowtrace = nonzero(getenv("DSP54_RF_WINDOWTRACE"))
    };
}

static unsigned trace_limit(const char *value, unsigned initial, unsigned limit)
{
    unsigned long count = value && *value ? strtoul(value, NULL, 0) : 0;
    if (!count) return initial;
    return count > limit ? limit : (unsigned)count;
}

void dsp54_port_trace_configure(Dsp54PortTrace *trace)
{
    const char *setup = getenv("DSP54_PORT040BTRACE");
    const char *pa = getenv("DSP54_PORT040BTRACE_PA");
    const char *source = getenv("DSP54_P27SOURCE_TRACE");
    const char *after = getenv("DSP54_P27SOURCE_DSP_AFTER");
    const char *write = getenv("DSP54_P27_WRITE_TRACE");
    const char *port = getenv("DSP54_P29TRACE_PA");
    *trace = (Dsp54PortTrace){
        .p27_source = source && *source,
        .source_after = after && *after ? strtoull(after, NULL, 0) : 0u,
        .source_max = trace_limit(getenv("DSP54_P27SOURCE_MAX"), 131072u, 131072u),
        .p27_write = write && *write && atoi(write) != 0,
        .write_remaining = trace_limit(getenv("DSP54_P27_WRITE_TRACE_MAX"), 64u, 256u),
        .p29 = nonzero(getenv("DSP54_P29TRACE")),
        .writes_only = nonzero(getenv("DSP54_P29TRACE_WRITES_ONLY")),
        .p29_pa = port && *port ? (int)strtol(port, NULL, 0) : -1,
        .p29_max = trace_limit(getenv("DSP54_P29TRACE_MAX"), 4096u, 65536u),
        .setup = setup && *setup,
        .post0050 = setup && !strcmp(setup, "post0050"),
        .setup_pa = pa && *pa ? (int)strtol(pa, NULL, 0) : -1
    };
    if (parse_range(getenv("DSP54_PORTLEDGER_HOST"), &trace->first, &trace->last)) {
        trace->remaining = 65536u;
        trace->include_pc = getenv("DSP54_PORTLEDGER_PC") != NULL;
        select_ports(trace, getenv("DSP54_PORTLEDGER_PORTS"));
    }
}

bool dsp54_port_ledger_accept(Dsp54PortTrace *trace, uint64_t host, uint16_t pa)
{
    if (!trace->remaining || host < trace->first || host > trace->last ||
        pa >= 256u || !(trace->ports[pa >> 5] & (UINT32_C(1) << (pa & 31u))))
        return false;
    --trace->remaining;
    return true;
}

void dsp54_port_ledger_pc(char dir, uint16_t pa, uint16_t value,
                          uint64_t host, uint64_t steps, const char *pc,
                          const char *source, const Dsp54PortStatus *status)
{
    char sp[16] = "unavailable";
    char st1[16] = "unavailable";
    char ifr[16] = "unavailable";
    char imr[16] = "unavailable";
    char pmst[16] = "unavailable";
    char idle[16] = "unavailable";
    char insn[16] = "unavailable";

    if (status) {
        snprintf(sp, sizeof sp, "%04x", status->sp);
        snprintf(st1, sizeof st1, "%04x", status->st1);
        snprintf(ifr, sizeof ifr, "%04x/known:%04x", status->ifr, status->ifr_known);
        snprintf(imr, sizeof imr, "%04x", status->imr);
        snprintf(pmst, sizeof pmst, "%04x", status->pmst);
        snprintf(idle, sizeof idle, "%d", status->idle);
        snprintf(insn, sizeof insn, "%u", status->insn);
    }
    fprintf(stderr,
            "[dsp54] PORTLEDGER-PC dir=%c pa=%02x val=%04x host=%llu dsp=%llu "
            "pc=%s pc_source=%s sp=%s st1=%s ifr=%s imr=%s pmst=%s "
            "idle=%s insn=%s\n",
            dir, pa, value,
            (unsigned long long)host,
            (unsigned long long)steps,
            pc, source,
            sp, st1, ifr, imr, pmst, idle, insn);
}

void dsp54_port_log_read(uint16_t pa, uint16_t value)
{
    fprintf(stderr, "[dsp54] PORTR pa=0x%02X -> 0x%04X\n", pa, value);
}

void dsp54_port_log_write(uint16_t pa, uint16_t value)
{
    fprintf(stderr, "[dsp54] PORTW pa=0x%02X val=0x%04X\n", pa, value);
}

void dsp54_trace_rx_read(unsigned index, uint16_t pc, uint16_t value,
                         uint64_t rtc, uint64_t steps)
{
    fprintf(stderr,
            "[dsp54] P03-COMPLETION-READ #%u pc=%04x "
            "value=%04x rtc=%llu dsp=%llu\n",
            index, pc, value, (unsigned long long)rtc, (unsigned long long)steps);
}

void dsp54_trace_rx_close(Dsp54RxEdge edge, uint16_t old_p03, uint16_t compare,
                          uint16_t selected, uint16_t capture, uint16_t sweep,
                          uint16_t image, uint16_t step)
{
    fprintf(stderr,
            "[dsp54] P03-CLOSE host=%llu p03=%04x->%04x "
            "p04=%04x p0f=%04x rx=%u/%u "
            "p29=sweep:%04x/image:%04x/capture:%04x\n",
            (unsigned long long)edge.rtc, old_p03, edge.p03, edge.p04, compare,
            selected, capture, sweep, image, step);
}

void dsp54_trace_rx_refinement(Dsp54RxEdge edge, uint16_t old_p03, bool complete,
                               bool terminal, uint64_t origin, uint16_t stage)
{
    fprintf(stderr,
            "[dsp54] CTSI-FCCH-SWEEP edge=p03-close qs=%llu "
            "complete=%u terminal=%u origin=%llu p03=%04x->%04x p04=%04x stage=%u\n",
            (unsigned long long)edge.qs, (unsigned)complete, (unsigned)terminal,
            (unsigned long long)origin, old_p03, edge.p03, edge.p04, stage);
}

void dsp54_trace_rx_acquisition(Dsp54RxEdge edge, uint16_t value, uint16_t before,
                                uint16_t after, bool terminal, uint16_t mode, uint16_t desc)
{
    fprintf(stderr,
            "[dsp54] CTSI-FCCH-P29 val=%04x seq=%u->%u "
            "terminal=%u qs=%llu p03=%04x p04=%04x mode=%04x desc=%04x\n",
            value, before, after, (unsigned)terminal, (unsigned long long)edge.qs,
            edge.p03, edge.p04, mode, desc);
}

void dsp54_trace_rx_sch(Dsp54RxEdge edge)
{
    fprintf(stderr, "[dsp54] CTSI-SCH-ARM edge=p29-terminal now=%llu "
            "host=%llu p03=%04x p04=%04x\n", (unsigned long long)edge.qs,
            (unsigned long long)edge.rtc, edge.p03, edge.p04);
}

void dsp54_trace_rx_release(Dsp54RxEdge edge)
{
    fprintf(stderr,
            "[dsp54] CTSI-P29-SWEEP release edge=p03-close "
            "host=%llu dsp=%llu p03=%04x p04=%04x\n",
            (unsigned long long)edge.rtc, (unsigned long long)edge.steps, edge.p03, edge.p04);
}

void dsp54_trace_rx_progress(Dsp54RxEdge edge, uint16_t val, bool image, bool sweep)
{
    if (image)
        fprintf(stderr, "[dsp54] CTSI-P29-IMAGE complete edge=p29-%04x "
                "host=%llu dsp=%llu p03=%04x p04=%04x\n", val,
                (unsigned long long)edge.rtc, (unsigned long long)edge.steps,
                edge.p03, edge.p04);
    if (sweep)
        fprintf(stderr, "[dsp54] CTSI-P29-SWEEP terminal edge=p29-%04x "
                "host=%llu dsp=%llu p03=%04x p04=%04x\n", val,
                (unsigned long long)edge.rtc, (unsigned long long)edge.steps,
                edge.p03, edge.p04);
}

void dsp54_trace_rx_stream(const Dsp54RxStreamRow *r)
{
    fprintf(stderr,
            "[rf] rxstream %u->%u mode=%u logch=%04x sched=%04x "
            "dsp_pc=%04x cycle=%llu rf=%u/%u read=%u ifr-cleared=%u "
            "local=%04x/%04x/%04x/%04x p0d=%04x p10=%04x "
            "epoch_gen=%llu p0f_gen=%llu p0f_deadline=%llu "
            "event_idx=%04x event_limit=%04x state=%04x ifr=%04x imr=%04x rx_st_ifr_known=%04x\n",
            r->old_gate, r->gate, r->mode, r->channel, r->schedule,
            r->pc, (unsigned long long)r->host, r->frame, r->pos, r->time,
            (unsigned)r->cleared, r->local[0], r->local[1], r->local[2],
            r->local[3], r->fine, r->coarse, (unsigned long long)r->epoch,
            (unsigned long long)r->generation, (unsigned long long)r->deadline,
            r->event, r->limit, r->state, r->ifr, r->imr, r->known);
}

void dsp54_trace_cobba_read(uint16_t reg, uint16_t value, uint16_t pc)
{
    fprintf(stderr, "[cobba] R reg[0x%02X] -> 0x%03X  dsp_pc=0x%04X\n",
            reg, value, pc);
}

void dsp54_trace_cobba_select(bool read, uint16_t select, uint16_t reg, uint16_t pc)
{
    fprintf(stderr, "[cobba] %c sel 0x2C<=0x%02X reg=0x%02X%s  dsp_pc=0x%04X\n",
            read ? 'R' : 'W', select & 0xffu, reg, read ? "" : " (write)", pc);
}

void dsp54_trace_cobba_parallel(uint16_t port, uint16_t value, uint16_t pc, unsigned sequence)
{
    fprintf(stderr, "[cobba] PAR port(%02Xh)<=0x%04X  dsp_pc=0x%04X (#%u)\n",
            port, value, pc, sequence);
}

void dsp54_trace_cobba_transfer(const char *kind, uint16_t value, unsigned phase,
                                unsigned writes, unsigned valid, const uint16_t local[4],
                                uint64_t host, uint64_t steps, uint16_t pc)
{
    fprintf(stderr, "[dsp54] P39TRACE kind=%s val=%04x phase=%u writes=%u "
            "valid=%u local=%04x/%04x/%04x/%04x host=%llu dsp=%llu pc=%04x\n",
            kind, value, phase, writes, valid, local[0], local[1], local[2], local[3],
            (unsigned long long)host, (unsigned long long)steps, pc);
}
