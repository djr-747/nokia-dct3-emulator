#include "boot_trace_config.h"

#include <limits.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>

BootTraceConfig g_boot_trace_config; /* zero-init: every knob NULL until populate */

static int boot_trace_config_parse_u64_decimal_span(
        const char *text, size_t length, uint64_t *value_out)
{
    uint64_t value = 0u;

    if (!text || !length || !value_out)
        return 0;
    for (size_t i = 0; i < length; ++i) {
        unsigned digit;
        if (text[i] < '0' || text[i] > '9')
            return 0;
        digit = (unsigned)(text[i] - '0');
        if (value > (UINT64_MAX - digit) / 10u)
            return 0;
        value = value * 10u + digit;
    }
    *value_out = value;
    return 1;
}

static uint64_t input_deadline(const char *text)
{
    return text ? strtoull(text, NULL, 0) : UINT64_MAX;
}

BootTraceInputs boot_trace_config_inputs(const BootTraceConfig *cfg, bool serial_keypad)
{
    /* Serial scanning needs a longer debounce interval. An explicit
     * duration, including zero, applies to both KEYPRESS and REPLAY. */
    BootTraceInputs input = {
        .power_release = input_deadline(cfg->keyrelease),
        .slide_open = input_deadline(cfg->slideopen),
        .slide_close = input_deadline(cfg->slideclose),
        .key_down = input_deadline(cfg->keypress),
        .key_up = UINT64_MAX,
        .hold = cfg->keypressdur ? strtoull(cfg->keypressdur, NULL, 0)
                                 : (serial_keypad ? 1500000u : 400000u),
        .row = 1,
        .col = 2
    };
    if (input.hold <= UINT64_MAX - input.key_down)
        input.key_up = input.key_down + input.hold;
    if (cfg->keypressrc) {
        /* Keep the three-bit coordinates and independent defaults of
         * the original row,col option, including a row supplied alone. */
        char *end;
        long row = strtol(cfg->keypressrc, &end, 10);
        if (end != cfg->keypressrc) {
            input.row = (unsigned)row & 7u;
            if (*end == ',') {
                const char *col_text = end + 1;
                long col = strtol(col_text, &end, 10);
                if (end != col_text)
                    input.col = (unsigned)col & 7u;
            }
        }
    }
    return input;
}

BootTracePcProbes boot_trace_config_pc_probes(const BootTraceConfig *cfg)
{
    long edges = cfg->edges ? strtol(cfg->edges, NULL, 0) : 0;
    return (BootTracePcProbes){
        .from = cfg->tracefrom ? (uint32_t)strtoul(cfg->tracefrom, NULL, 0) : 0,
        .after = cfg->traceafter ? atol(cfg->traceafter) : 0,
        .count = cfg->tracen ? atol(cfg->tracen) : 200,
        .irq2_after = cfg->irq2trace_after ? atol(cfg->irq2trace_after) : 0,
        .irq2_count = cfg->irq2trace ? atol(cfg->irq2trace) : 0,
        .edge_capacity = edges <= 0 ? 0u : edges > 4000 ? 4000u : (unsigned)edges,
        .edge_first = cfg->edge_from ? atol(cfg->edge_from) : 0,
        .edge_last = cfg->edge_to ? atol(cfg->edge_to) : 0x7FFFFFFF,
        .strings = cfg->getstr != NULL,
        .string_limit = cfg->getstr && cfg->getstrn ? atol(cfg->getstrn) : 120
    };
}

BootTraceControlFlow boot_trace_config_control_flow(const BootTraceConfig *cfg)
{
    return (BootTraceControlFlow){
        .flow = {
            .enabled = cfg->cftrace != NULL,
            .after = cfg->cftrace_after ? atol(cfg->cftrace_after) : 0,
            .until = cfg->cftrace_until ? atol(cfg->cftrace_until) : 0,
            .remaining = cfg->cftrace_cap ? atol(cfg->cftrace_cap) : 500000
        },
        .interrupts = {
            .enabled = cfg->intfire != NULL,
            .after = cfg->intfire_after ? atol(cfg->intfire_after) : 0,
            .remaining = cfg->intfire_cap ? atol(cfg->intfire_cap) : 4000000
        }
    };
}

static bool parse_word(const char **text, int32_t min, uint32_t max, uint32_t *word)
{
    char *end;
    errno = 0;
    long long value = strtoll(*text, &end, 0);
    if (end == *text || errno == ERANGE || value < min || value > max)
        return false;
    while (isspace((unsigned char)*end))
        ++end;
    *text = end;
    *word = (uint32_t)value;
    return true;
}

static bool call_list(const char *text, uint32_t *values, unsigned *count)
{
    while (text && *text) {
        if (*count == BOOT_TRACE_CALL_LIST_MAX ||
            !parse_word(&text, INT32_MIN, UINT32_MAX, &values[*count]))
            return false;
        ++*count;
        if (!*text)
            break;
        if (*text != ',' || !text[1])
            return false;
        ++text;
    }
    return true;
}

bool boot_trace_config_firmware_call(const BootTraceConfig *cfg, BootTraceFirmwareCall *out)
{
    const char *args[] = { cfg->callr0, cfg->callr1, cfg->callr2, cfg->callr3 };
    BootTraceFirmwareCall call = {
        .function = cfg->call ? (uint32_t)strtoul(cfg->call, NULL, 0) : 0,
        .count = cfg->calln ? atol(cfg->calln) : 1,
        .due = cfg->callafter ? atol(cfg->callafter) : 6000000,
        .interval = cfg->callevery ? atol(cfg->callevery) :
                    cfg->callfnlist ? 50000 : cfg->callr0list ? 3000 : 200000,
        .window = cfg->callsteps ? atol(cfg->callsteps) : 3000000
    };
    for (unsigned i = 0; i < 4; ++i)
        if (args[i])
            call.args[i] = (uint32_t)strtoul(args[i], NULL, 0);
    if (!call_list(cfg->callr0list, call.r0, &call.r0_count) ||
        !call_list(cfg->callfnlist, call.functions, &call.function_count))
        return false;
    if (!call.function && call.function_count)
        call.function = call.functions[0];
    if (call.count < (long)call.r0_count)
        call.count = call.r0_count;
    if (call.count < (long)call.function_count)
        call.count = call.function_count;
    *out = call;
    return true;
}

long boot_trace_next_call(long due, long interval)
{
    if (interval > 0 && due > LONG_MAX - interval)
        return LONG_MAX;
    if (interval < 0 && due < LONG_MIN - interval)
        return LONG_MIN;
    return due + interval;
}

static BootTraceCallSchedule call_schedule(bool enabled, const char *count,
                                           const char *after, const char *dwell)
{
    BootTraceCallSchedule schedule = {
        .enabled = enabled,
        .count = count ? (unsigned)strtoul(count, NULL, 0) : 1u,
        .after = after ? strtoull(after, NULL, 0) : 0
    };
    if (!schedule.count)
        schedule.count = 1u;
    /* Repeated calls let the previous release finish unless the caller
     * explicitly asks for zero dwell. Never wrap a bad delay into a retry. */
    if (!dwell || !*dwell) {
        if (schedule.count > 1)
            schedule.rearm_steps = BOOT_TRACE_CALL_DWELL_STEPS;
    } else {
        char *end;
        errno = 0;
        unsigned long long steps = strtoull(dwell, &end, 0);
        schedule.rearm_steps = errno == ERANGE || end == dwell || *end ? UINT64_MAX : steps;
    }
    return schedule;
}

BootTraceCalls boot_trace_config_calls(const BootTraceConfig *cfg, bool live_peer, bool gui_3310)
{
    bool mixed = !live_peer && cfg->gsm_mixed_chain && atoi(cfg->gsm_mixed_chain) == 1;
    bool p1 = !live_peer && (mixed || (cfg->gsm_call_p1 && atoi(cfg->gsm_call_p1) == 1));
    bool mo = !live_peer && (mixed || (cfg->gsm_call_mo && atoi(cfg->gsm_call_mo) == 1));
    const char *alert = cfg->gsm_call_mo_alert_frames;
    unsigned frames = alert && *alert ? (unsigned)strtoul(alert, NULL, 0) : 650u;
    return (BootTraceCalls){
        .mixed = mixed,
        .p1 = call_schedule(p1, cfg->gsm_call_p1_count, cfg->gsm_call_p1_after,
                            cfg->gsm_call_p1_rearm_idle_steps),
        .mo = call_schedule(mo, cfg->gsm_call_mo_count, cfg->gsm_call_mo_after,
                            cfg->gsm_call_mo_rearm_idle_steps),
        /* Even an empty explicit setting disables automatic origination. */
        .mo_options = cfg->gsm_call_mo || cfg->gsm_call_mo_after || alert ||
                      cfg->gsm_call_mo_count || cfg->gsm_call_mo_rearm_idle_steps ||
                      cfg->gsm_call_mo_network_clear,
        .network_clear = !live_peer && cfg->gsm_call_mo_network_clear &&
                         atoi(cfg->gsm_call_mo_network_clear) == 1,
        .alert_frames = frames,
        .peer_alert_frames = gui_3310 ? (alert && *alert ? frames : 1u) : 650u
    };
}

uint64_t boot_trace_call_rearm_step(uint64_t completed, uint64_t delay)
{
    return delay > UINT64_MAX - completed ? UINT64_MAX : completed + delay;
}

BootTraceHostCommands boot_trace_config_commands(const BootTraceConfig *cfg)
{
    BootTraceHostCommands commands = {
        .provision_step = cfg->reprovision_at ? strtol(cfg->reprovision_at, NULL, 10) : 40000000L,
        .page_pending = cfg->incoming_page != NULL,
        .page_nonempty = cfg->incoming_page && *cfg->incoming_page,
        .page_cycle = cfg->incoming_at ? strtoull(cfg->incoming_at, NULL, 0) : 35000000u,
        .mbus_period = cfg->mbuspoll_cyc ? strtoull(cfg->mbuspoll_cyc, NULL, 0) : 4096u
    };
    const char *mode = cfg->reprovision;
    if (mode && commands.provision_step >= 0) {
        if (!strcmp(mode, "verify") || !strcmp(mode, "2"))
            commands.provision = BOOT_PROVISION_VERIFY;
        else if (!strcmp(mode, "1"))
            commands.provision = BOOT_PROVISION_WRITE;
        else if (!strcmp(mode, "with-ui-reset"))
            commands.provision = BOOT_PROVISION_UI_RESET;
        else
            commands.provision = BOOT_PROVISION_INVALID;
    }
    return commands;
}

static int mbus_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static bool parse_step(const char **text, int base, long *step)
{
    char *end;
    errno = 0;
    long value = strtol(*text, &end, base);
    if (end == *text || errno == ERANGE)
        return false;
    while (isspace((unsigned char)*end))
        ++end;
    *step = value;
    *text = end;
    return true;
}

/* Validate every operand before exposing any part of a diagnostic command. */
const char *boot_trace_config_overrides(const BootTraceConfig *cfg, BootTraceOverrides *out)
{
    BootTraceOverrides values = { .irq_period = 30000 };
    const char *p = cfg->irqinject;
    if (p && *p) {
        uint32_t mask;
        if (!parse_word(&p, 0, UINT8_MAX, &mask))
            return "IRQINJECT";
        values.irq_mask = (uint8_t)mask;
        if (*p == ',') {
            ++p;
            long period = 0;
            if (*p != ',' && !parse_step(&p, 0, &period))
                return "IRQINJECT";
            if (period > 0)
                values.irq_period = period;
            if (*p == ',') {
                ++p;
                if (!parse_step(&p, 0, &values.irq_after))
                    return "IRQINJECT";
            }
        }
        if (*p)
            return "IRQINJECT";
    }

    p = cfg->poke;
    while (p && *p) {
        uint32_t value;
        if (values.count == BOOT_TRACE_POKE_MAX ||
            !parse_word(&p, 0, UINT32_MAX, &values.address[values.count]) || *p != '=')
            return "POKE";
        ++p;
        if (!parse_word(&p, 0, UINT8_MAX, &value))
            return "POKE";
        values.value[values.count++] = (uint8_t)value;
        if (!*p)
            break;
        if (*p != ',' || !p[1])
            return "POKE";
        ++p;
    }
    p = cfg->pokeafter;
    if (values.count && p && *p && (!parse_step(&p, 10, &values.after) || *p))
        return "POKEAFTER";
    *out = values;
    return NULL;
}

const char *boot_trace_config_mbus(const BootTraceConfig *cfg, BootTraceMbusScript *script)
{
    const char *p = cfg->mbusframe;
    const char *at = cfg->mbusat;
    const char *gap = cfg->mbusgap;
    size_t count = 0;
    long step = 0;
    script->count = 0;
    script->gap = 0;
    script->log = cfg->mbuslog != NULL;
    while (p && *p) {
        if (*p == ';' || *p == ',' || isspace((unsigned char)*p)) {
            ++p;
            continue;
        }
        if (count == BOOT_TRACE_MBUS_FRAMES)
            return "MBUSFRAME";
        BootTraceMbusFrame *frame = &script->frames[count++];
        frame->length = 0;
        while (*p && *p != ';') {
            if (*p == ',' || isspace((unsigned char)*p)) {
                ++p;
                continue;
            }
            int hi = mbus_nibble(p[0]);
            int lo = mbus_nibble(p[1]);
            if (hi < 0 || lo < 0 || frame->length == BOOT_TRACE_MBUS_BYTES)
                return "MBUSFRAME";
            frame->bytes[frame->length++] = (uint8_t)((hi << 4) | lo);
            p += 2;
        }
        /* Later frames inherit the last supplied start step. */
        if (at && *at) {
            if (!parse_step(&at, 10, &step) || (*at && *at != ','))
                return "MBUSAT";
            if (*at == ',')
                ++at;
        }
        frame->step = step;
    }
    if (count && at && *at)
        return "MBUSAT";
    if (count && gap && *gap && (!parse_step(&gap, 10, &script->gap) || *gap))
        return "MBUSGAP";
    script->count = count;
    return NULL;
}

static bool keyseq_number(const char **text, uint64_t *value)
{
    const char *p = *text;
    while (isspace((unsigned char)*p))
        ++p;
    if (*p == '+')
        ++p;
    const size_t n = strspn(p, "0123456789");
    if (!boot_trace_config_parse_u64_decimal_span(p, n, value))
        return false;
    *text = p + n;
    return true;
}

/* r,c@cycle[:hold] or a 7110 roll-up@cycle / roll-down@cycle detent.
 * Reject just the malformed entry. A later valid key must still fire. */
static bool keyseq_entry(const char *p, BootTraceKeyEvent *event)
{
    BootTraceKeyEvent key = { .action = BOOT_KEY_PRESS };

    if (!strncmp(p, "pwr@", 4)) {
        key.power = true;
        p += 4;
#ifdef DCT3_NME3
    } else if (!strncmp(p, "ignition-on@", 12)) {
        key.action = BOOT_IGNITION_ON;
        p += 12;
    } else if (!strncmp(p, "ignition-off@", 13)) {
        key.action = BOOT_IGNITION_OFF;
        p += 13;
    } else if (!strncmp(p, "dimmer-", 7)) {
        uint64_t duty;
        p += 7;
        if (!keyseq_number(&p, &duty) || duty > 100 || *p++ != '@')
            return false;
        key.action = BOOT_DIMMER;
        key.duty = (uint8_t)duty;
    } else if (!strncmp(p, "lift@", 5)) {
        key.action = BOOT_CRADLE_LIFT;
        p += 5;
    } else if (!strncmp(p, "replace@", 8)) {
        key.action = BOOT_CRADLE_REPLACE;
        p += 8;
#endif
    } else if (!strncmp(p, "roll-up@", 8)) {
        key.action = BOOT_ROLL_UP;
        p += 8;
    } else if (!strncmp(p, "roll-down@", 10)) {
        key.action = BOOT_ROLL_DOWN;
        p += 10;
    } else {
        uint64_t row, col;
        if (!keyseq_number(&p, &row) || row >= 8 || *p++ != ',' ||
            !keyseq_number(&p, &col) || col >= 8 || *p++ != '@')
            return false;
        key.row = (uint8_t)row;
        key.col = (uint8_t)col;
    }
    if (!keyseq_number(&p, &key.cycle) || !key.cycle)
        return false;
    if (key.action == BOOT_KEY_PRESS) {
        uint64_t hold = 300000u;
        if (*p == ':') {
            ++p;
            if (!keyseq_number(&p, &hold))
                return false;
        }
        if (hold > UINT64_MAX - key.cycle)
            return false;
        key.release_cycle = key.cycle + hold;
    }
    while (isspace((unsigned char)*p))
        ++p;
    if (*p && *p != ';')
        return false;
    *event = key;
    return true;
}

size_t boot_trace_config_parse_keyseq(const char *text,
                                      BootTraceKeyEvent events[BOOT_TRACE_KEYSEQ_MAX])
{
    size_t count = 0;
    if (!text || !events)
        return 0;
    while (*text && count < BOOT_TRACE_KEYSEQ_MAX) {
        if (keyseq_entry(text, &events[count]))
            ++count;
        const char *separator = strchr(text, ';');
        if (!separator)
            break;
        text = separator + 1;
    }
    return count;
}

int boot_trace_config_parse_sendlog_pcs(const char *text, uint32_t pcs[3])
{
    uint32_t parsed[3];

    if (!text || !pcs)
        return 0;
    for (size_t i = 0; i < 3u; ++i) {
        char *end;
        while (isspace((unsigned char)*text))
            ++text;
        if (*text == '-')
            return 0;
        errno = 0;
        unsigned long address = strtoul(text, &end, 0);
        if (end == text || errno == ERANGE || address > UINT32_MAX)
            return 0;
        parsed[i] = (uint32_t)address;
        while (isspace((unsigned char)*end))
            ++end;
        if (!*end) {
            memcpy(pcs, parsed, (i + 1u) * sizeof *pcs);
            return 1;
        }
        if (*end != ',')
            return 0;
        text = end + 1;
    }
    return 0;
}

int boot_trace_config_parse_u64_decimal(const char *text, uint64_t *value_out)
{
    if (!text)
        return 0;
    return boot_trace_config_parse_u64_decimal_span(text, strlen(text), value_out);
}

int boot_trace_config_parse_rx_conjugation_window(
        const char *after_text, const char *until_text,
        uint64_t *after_cycle_out, uint64_t *until_cycle_out)
{
    uint64_t after_cycle, until_cycle = 0u;

    if (!after_text || !after_cycle_out || !until_cycle_out ||
        !boot_trace_config_parse_u64_decimal(after_text, &after_cycle))
        return 0;
    if (until_text &&
        (!boot_trace_config_parse_u64_decimal(until_text, &until_cycle) ||
         (until_cycle != 0u && until_cycle <= after_cycle)))
        return 0;
    *after_cycle_out = after_cycle;
    *until_cycle_out = until_cycle;
    return 1;
}

int boot_trace_config_parse_sendlog_bytes(const char *text, unsigned *bytes_out)
{
    uint64_t value;
    if (!bytes_out || !boot_trace_config_parse_u64_decimal(text, &value) || value > BOOT_TRACE_SENDLOG_MAX_BYTES)
        return 0;
    *bytes_out = (unsigned)value;
    return 1;
}

BootTraceWatch boot_trace_config_watch(const BootTraceConfig *cfg)
{
    unsigned long bytes = cfg->watchbuflen ? strtoul(cfg->watchbuflen, NULL, 0) : 16;
    return (BootTraceWatch){
        .pc = cfg->watch ? (uint32_t)strtoul(cfg->watch, NULL, 0) : 0,
        .r0 = cfg->watchval ? (uint32_t)strtoul(cfg->watchval, NULL, 0) : 0,
        .filter_r0 = cfg->watchval != NULL,
        .buffer = cfg->watchbuf != NULL,
        .bytes = bytes > 64 ? 64 : (unsigned)bytes,
        .limit = cfg->watchmax ? strtol(cfg->watchmax, NULL, 10) : 12,
        .tail = cfg->watchtail ? strtol(cfg->watchtail, NULL, 10) : 0
    };
}

BootTraceRamWatch boot_trace_config_ram_watch(const BootTraceConfig *cfg)
{
    unsigned long length = cfg->ramwatchlen ? strtoul(cfg->ramwatchlen, NULL, 0) : 1;
    return (BootTraceRamWatch){
        .address = cfg->ramwatch ? (uint32_t)strtoul(cfg->ramwatch, NULL, 0) : 0,
        .length = length > BOOT_TRACE_RAM_WATCH_BYTES ? BOOT_TRACE_RAM_WATCH_BYTES : (unsigned)length,
        .after = cfg->ramwatchfrom ? strtol(cfg->ramwatchfrom, NULL, 10) : 0,
        .limit = cfg->ramwatchcap ? strtol(cfg->ramwatchcap, NULL, 10) : 60
    };
}

BootTraceSendLog boot_trace_config_sendlog(const BootTraceConfig *cfg, uint32_t mmi_send)
{
    /* NHM-5 v5.79 SEND_TASK_MESSAGE, TASK_SEND_IRQ and TASK_SEND_TYPED.
     * A resolved MMI poster replaces all three. An explicit list replaces
     * only the supplied prefix, even when an address is zero. */
    BootTraceSendLog log = {
        .pc = { 0x29921Cu, 0x2997B0u, 0x299134u },
        .enabled = cfg->sendlog != NULL,
        .after = cfg->sendlog_after ? strtol(cfg->sendlog_after, NULL, 10) : 0,
        .remaining = cfg->sendlog_max ? strtol(cfg->sendlog_max, NULL, 10) : 4000
    };
    if (mmi_send) {
        log.pc[0] = mmi_send;
        log.pc[1] = log.pc[2] = 0;
    }
    log.invalid_pc = cfg->sendlog_pc &&
        !boot_trace_config_parse_sendlog_pcs(cfg->sendlog_pc, log.pc);
    log.invalid_bytes = cfg->sendlog_bytes &&
        !boot_trace_config_parse_sendlog_bytes(cfg->sendlog_bytes, &log.bytes);
    return log;
}

size_t boot_trace_config_parse_rf_cell_dbm_at(
    const char *text, BootTraceRfCellDbmChange *changes, size_t capacity)
{
    if (!text || !*text || !changes)
        return 0;
    for (const char *p = text; *p; ++p)
        if (isspace((unsigned char)*p))
            return 0;
    for (size_t i = 0; i < capacity; ++i) {
        const char *colon = strchr(text, ':');
        uint64_t cycle;
        if (!colon || !boot_trace_config_parse_u64_decimal_span(
                text, (size_t)(colon - text), &cycle) ||
            (i && cycle <= changes[i - 1].cycle))
            return 0;
        const char *number = colon + 1;
        char *end;
        errno = 0;
        long arfcn = strtol(number, &end, 10);
        if (errno || end == number || *end != ':' || arfcn < 1 || arfcn > 1023)
            return 0;
        number = end + 1;
        errno = 0;
        long dbm = strtol(number, &end, 10);
        if (errno || end == number || (*end && *end != ',') || dbm < -120 || dbm > 0)
            return 0;
        changes[i] = (BootTraceRfCellDbmChange){cycle, (uint16_t)arfcn, (int)dbm};
        if (!*end)
            return i + 1;
        text = end + 1;
    }
    return 0;
}

int boot_trace_config_parse_rf_bts_phase_at(
    const char *text, uint64_t *cycle_out, uint32_t *phase_qs_out)
{
    const char *colon = text ? strchr(text, ':') : NULL;
    uint64_t cycle, phase;
    if (!colon || !cycle_out || !phase_qs_out ||
        !boot_trace_config_parse_u64_decimal_span(text, (size_t)(colon - text), &cycle) ||
        !boot_trace_config_parse_u64_decimal(colon + 1, &phase) || phase > UINT32_MAX)
        return 0;
    *cycle_out = cycle;
    *phase_qs_out = (uint32_t)phase;
    return 1;
}

/* The original step:label form never created a file. Only the step
 * participates in the in-memory round trip. Keep base prefixes. */
bool boot_trace_config_parse_fidelity(const char *text, uint64_t *step)
{
    if (!text || !step || !isdigit((unsigned char)*text))
        return false;
    char *end;
    errno = 0;
    unsigned long long value = strtoull(text, &end, 0);
    if (errno == ERANGE || value > UINT64_MAX || (*end && *end != ':'))
        return false;
    *step = (uint64_t)value;
    return true;
}

int boot_trace_config_parse_exec_toggles(const char *text,
                                         BootTraceExecToggle *out,
                                         size_t capacity,
                                         size_t *count_out)
{
    const char *cursor;
    size_t count = 0u;

    if (!text || !*text || !out || !count_out || capacity == 0u)
        return 0;
    *count_out = 0u;
    cursor = text;
    for (;;) {
        const char *colon = strchr(cursor, ':');
        const char *comma;
        size_t mode_len;
        uint64_t completed_step;
        int threaded;

        if (!colon || colon == cursor ||
            !boot_trace_config_parse_u64_decimal_span(
                cursor, (size_t)(colon - cursor), &completed_step))
            return 0;
        comma = strchr(colon + 1, ',');
        mode_len = comma ? (size_t)(comma - (colon + 1))
                         : strlen(colon + 1);
        if (mode_len == 6u && !memcmp(colon + 1, "inline", 6u))
            threaded = 0;
        else if (mode_len == 8u && !memcmp(colon + 1, "threaded", 8u))
            threaded = 1;
        else
            return 0;
        if (count >= capacity ||
            (count != 0u &&
             completed_step <= out[count - 1u].completed_step))
            return 0;
        out[count].completed_step = completed_step;
        out[count].threaded = threaded;
        ++count;
        if (!comma)
            break;
        cursor = comma + 1;
        if (!*cursor)
            return 0;
    }
    *count_out = count;
    return 1;
}

/* Release applies to frontend options. The DSP also reads its own trace
 * switches, so their presence affects quiet grants in either build. */
static const char *boot_trace_config_lookup(const char *name, bool release)
{
#ifdef DCT3_RELEASE
    if (!release)
        return NULL;
#else
    (void)release;
#endif
    return getenv(name);
}

#define CFG_ROW(nm, fld) { nm, offsetof(BootTraceConfig, fld), false }
#define RELEASE_ROW(nm, fld) { nm, offsetof(BootTraceConfig, fld), true }
static const BootTraceConfigEntry boot_trace_config_entries[] = {
    RELEASE_ROW("AUDIO_ACCESSORY", audio_accessory),
    CFG_ROW("BSI", bsi),
    CFG_ROW("BTEMP", btemp),
    CFG_ROW("CALL", call),
    CFG_ROW("CALLAFTER", callafter),
    CFG_ROW("CALLEVERY", callevery),
    CFG_ROW("CALLFNLIST", callfnlist),
    CFG_ROW("CALLLOG", calllog),
    CFG_ROW("CALLLOGN", calllogn),
    CFG_ROW("CALLN", calln),
    CFG_ROW("CALLR0", callr0),
    CFG_ROW("CALLR0LIST", callr0list),
    CFG_ROW("CALLR1", callr1),
    CFG_ROW("CALLR2", callr2),
    CFG_ROW("CALLR3", callr3),
    CFG_ROW("CALLSTEPS", callsteps),
    CFG_ROW("CFTRACE", cftrace),
    CFG_ROW("CFTRACE_AFTER", cftrace_after),
    CFG_ROW("CFTRACE_CAP", cftrace_cap),
    CFG_ROW("CFTRACE_UNTIL", cftrace_until),
    CFG_ROW("CHARGER", charger),
    CFG_ROW("CHARGER_BOOT", charger_boot),
    CFG_ROW("CHARGERAT", chargerat),
    CFG_ROW("UNCHARGERAT", unchargerat),
    CFG_ROW("RECHARGERAT", rechargerat),
    CFG_ROW("BATTERY_REMOVE_AT", battery_remove_at),
    RELEASE_ROW("POWER_ON_AFTER_MS", power_on_after_ms),
    RELEASE_ROW("BOARD", board),
    RELEASE_ROW("DSP54_COBBA_REG5", dsp54_cobba_reg5),
    RELEASE_ROW("DSP54_COBBA_REG6", dsp54_cobba_reg6),
    RELEASE_ROW("DSP54_COSIM", dsp54_cosim),
    CFG_ROW("HLE_COLD_BOOT", hle_cold_boot),
    CFG_ROW("DSP54_EXEC_TOGGLE_AT", dsp54_exec_toggle_at),
    CFG_ROW("DSP54_LU_TIMEOUT_DUMP", dsp54_lu_timeout_dump),
    CFG_ROW("DSP54_PCMCAP", dsp54_pcmcap),
    CFG_ROW("DSP54_PCMIN_FILE", dsp54_pcmin_file),
    CFG_ROW("DSP54_PCMIN_LOCAL", dsp54_pcmin_local),
    CFG_ROW("DSP54_PCMIN_FIXTURE", dsp54_pcmin_fixture),
    CFG_ROW("DSP54_PCMIN_RATE", dsp54_pcmin_rate),
    CFG_ROW("DSP54_PCMIN_START_RTC", dsp54_pcmin_start_rtc),
    CFG_ROW("DSP54_PCMIN_TIMELINE", dsp54_pcmin_timeline),
    CFG_ROW("DSP54_PCMIN_RETURN", dsp54_pcmin_return),
    CFG_ROW("DSP54_ROM6_RX_CONJUGATE_AFTER", dsp54_rom6_rx_conjugate_after),
    CFG_ROW("DSP54_ROM6_RX_CONJUGATE_UNTIL", dsp54_rom6_rx_conjugate_until),
    CFG_ROW("DSP54_SNAPSHOT_FIDELITY", dsp54_snapshot_fidelity),
    CFG_ROW("DSP54_BENCH_MCU_CYCLES", dsp54_bench_mcu_cycles),
    CFG_ROW("DSP54_SYNC_STATS", dsp54_sync_stats),
    CFG_ROW("DUMP", dump),
    CFG_ROW("EDGES", edges),
    CFG_ROW("EDGE_FROM", edge_from),
    CFG_ROW("EDGE_TO", edge_to),
    CFG_ROW("EE5110SAVE", ee5110save),
    CFG_ROW("EEPROM", eeprom),
    CFG_ROW("FLASHCKSUM_RAW", flashcksum_raw),
    CFG_ROW("FLASHLOG", flashlog),
    CFG_ROW("FLASHPORT", flashport),
    CFG_ROW("FLASHWAIT", flashwait),
    CFG_ROW("FLASHCHIP", flashchip),
    CFG_ROW("FLASHASIC", flashasic),
    CFG_ROW("FUBU", fubu),
    CFG_ROW("GETSTR", getstr),
    CFG_ROW("GETSTRN", getstrn),
    RELEASE_ROW("BTS_SECOND_ARFCN", bts_second_arfcn),
    RELEASE_ROW("BTS_SECOND_PLMN", bts_second_plmn),
    RELEASE_ROW("GSM_BTS_CIPHER", gsm_bts_cipher),
    CFG_ROW("REPLAY_BTS_RAND", replay_bts_rand),
    RELEASE_ROW("GSM_BTS_TIME", gsm_bts_time),
    CFG_ROW("GSM_CALL_IMSI", gsm_call_imsi),
    CFG_ROW("GSM_CALL_MO", gsm_call_mo),
    CFG_ROW("GSM_CALL_MO_AFTER", gsm_call_mo_after),
    CFG_ROW("GSM_CALL_MO_ALERT_FRAMES", gsm_call_mo_alert_frames),
    CFG_ROW("GSM_CALL_MO_COUNT", gsm_call_mo_count),
    CFG_ROW("GSM_CALL_MO_NETWORK_CLEAR", gsm_call_mo_network_clear),
    CFG_ROW("GSM_CALL_MO_REARM_IDLE_STEPS", gsm_call_mo_rearm_idle_steps),
    CFG_ROW("GSM_CALL_P1", gsm_call_p1),
    CFG_ROW("GSM_CALL_P1_AFTER", gsm_call_p1_after),
    CFG_ROW("GSM_CALL_P1_COUNT", gsm_call_p1_count),
    CFG_ROW("GSM_CALL_P1_REARM_IDLE_STEPS", gsm_call_p1_rearm_idle_steps),
    CFG_ROW("GSM_FAX_OUT", gsm_fax_out),
    CFG_ROW("GSM_HEARTBEAT_STEPS", gsm_heartbeat_steps),
    CFG_ROW("GSM_LINK", gsm_link),
    CFG_ROW("GSM_LINK_CA", gsm_link_ca),
    CFG_ROW("GSM_LINK_CRED_ID", gsm_link_cred_id),
    CFG_ROW("GSM_LINK_DEVICE_ID", gsm_link_device_id),
    CFG_ROW("GSM_LINK_EPOCH", gsm_link_epoch),
    CFG_ROW("GSM_LINK_HOST", gsm_link_host),
    CFG_ROW("GSM_LINK_PORT", gsm_link_port),
    CFG_ROW("GSM_LINK_SECRET_FILE", gsm_link_secret_file),
    CFG_ROW("GSM_LINK_SNI", gsm_link_sni),
    CFG_ROW("GSM_LINK_SMS_DB", gsm_link_sms_db),
    CFG_ROW("GSM_MIXED_CHAIN", gsm_mixed_chain),
    CFG_ROW("GSM_MO_AUTO", gsm_mo_auto),
    CFG_ROW("GSM_MO_SMS", gsm_mo_sms),
    CFG_ROW("GSM_MO_SMS_AFTER", gsm_mo_sms_after),
    CFG_ROW("GSM_MO_SMS_RESULT", gsm_mo_sms_result),
    CFG_ROW("GSM_MO_SMS_RP_CAUSE", gsm_mo_sms_rp_cause),
    CFG_ROW("GSM_MO_SMS_ENTRY", gsm_mo_sms_entry),
    CFG_ROW("GSM_MO_SMS_RP_ERROR", gsm_mo_sms_rp_error),
    CFG_ROW("GSM_MT_SMS", gsm_mt_sms),
    CFG_ROW("GSM_MT_SMS_AFTER", gsm_mt_sms_after),
    CFG_ROW("GSM_MT_SMS_CP_IEI", gsm_mt_sms_cp_iei),
    CFG_ROW("GSM_MT_SMS_FROM", gsm_mt_sms_from),
    CFG_ROW("GSM_MT_SMS_IMSI", gsm_mt_sms_imsi),
    CFG_ROW("GSM_MT_SMS_MR", gsm_mt_sms_mr),
    CFG_ROW("GSM_MT_SMS_SCTS", gsm_mt_sms_scts),
    CFG_ROW("GSM_MT_SMS_SMSC", gsm_mt_sms_smsc),
    CFG_ROW("GSM_MT_SMS_TEXT", gsm_mt_sms_text),
    CFG_ROW("GSM_MT_SMS_TI", gsm_mt_sms_ti),
    CFG_ROW("GSM_SMS_LOOPBACK", gsm_sms_loopback),
    CFG_ROW("GSM_SMS_LOOPBACK_DELAY_FRAMES", gsm_sms_loopback_delay_frames),
    RELEASE_ROW("GUI", gui),
    CFG_ROW("DCT3_GUI_MCU_WORKER", gui_mcu_worker),
    CFG_ROW("GUI_SPEAKER_GAIN_DB", gui_speaker_gain_db),
    RELEASE_ROW("GUIPWROFF", guipwroff),
    RELEASE_ROW("GUIQUITAT", guiquitat),
    CFG_ROW("INCOMING_AT", incoming_at),
    CFG_ROW("INCOMING_PAGE", incoming_page),
    CFG_ROW("INTFIRE", intfire),
    CFG_ROW("INTFIRE_AFTER", intfire_after),
    CFG_ROW("INTFIRE_CAP", intfire_cap),
    CFG_ROW("IRQ2TRACE", irq2trace),
    CFG_ROW("IRQ2TRACE_AFTER", irq2trace_after),
    CFG_ROW("IRQINJECT", irqinject),
    CFG_ROW("KEYSEQ", keyseq),
    CFG_ROW("KEYPRESS", keypress),
    CFG_ROW("KEYPRESSDUR", keypressdur),
    CFG_ROW("KEYPRESSRC", keypressrc),
    CFG_ROW("KEYRELEASE", keyrelease),
    CFG_ROW("LCDOUT", lcdout),
    CFG_ROW("FBUSPORT", fbusport),
    CFG_ROW("FBUSPTY", fbuspty),
    CFG_ROW("FBUSBRIDGE", fbusbridge),
#ifdef DCT3_NME3
    CFG_ROW("MODEMPORT", modem_port),
    CFG_ROW("MODEMPTY", modem_pty),
#endif
    CFG_ROW("IRDAPORT", irdaport),
    CFG_ROW("IRDAPTY", irdapty),
    CFG_ROW("MBUSAT", mbusat),
    CFG_ROW("MBUSBRIDGE", mbusbridge),
    CFG_ROW("MBUSECHO", mbusecho),
    CFG_ROW("MBUSFRAME", mbusframe),
    CFG_ROW("MBUSGAP", mbusgap),
    CFG_ROW("MBUSLOG", mbuslog),
    CFG_ROW("I2CLOG", i2clog),
    CFG_ROW("MBUSPOLL_CYC", mbuspoll_cyc),
    CFG_ROW("MBUSPORT", mbusport),
    CFG_ROW("MBUSPTY", mbuspty),
    CFG_ROW("MBUSTNT", mbustnt),
    CFG_ROW("MEMLOG", memlog),
    CFG_ROW("MEMLOGN", memlogn),
    CFG_ROW("MEMLOGRD", memlogrd),
    CFG_ROW("MODEL", model),
    RELEASE_ROW("MU4_DIR", mu4_dir),
    RELEASE_ROW("MU4_STATE", mu4_state),
    RELEASE_ROW("MU4_MSP430", mu4_msp430),
    RELEASE_ROW("MU4_MASKROM", mu4_maskrom),
    RELEASE_ROW("MU4_LINE_WAV", mu4_line_wav),
    CFG_ROW("PCMSINK", pcmsink),
    CFG_ROW("POKE", poke),
    CFG_ROW("POKEAFTER", pokeafter),
    CFG_ROW("PPM", ppm),
    CFG_ROW("RAMDUMP", ramdump),
    CFG_ROW("RAMDUMPAFTER", ramdumpafter),
    CFG_ROW("RAMDUMPAT", ramdumpat),
    CFG_ROW("RAMDUMPPC", ramdumppc),
    CFG_ROW("RAMDUMPSTOP", ramdumpstop),
    CFG_ROW("RAMDUMPWATCH", ramdumpwatch),
    CFG_ROW("RAMWATCH", ramwatch),
    CFG_ROW("RAMWATCHCAP", ramwatchcap),
    CFG_ROW("RAMWATCHFROM", ramwatchfrom),
    CFG_ROW("RAMWATCHLEN", ramwatchlen),
    CFG_ROW("REPLAY", replay),
    CFG_ROW("REPLAYDUR", replaydur),
    CFG_ROW("REPLAYSHOT", replayshot),
    CFG_ROW("REPLAY_AFTER", replay_after),
    CFG_ROW("REPLAY_AT", replay_at),
    CFG_ROW("REPLAY_OUTDIR", replay_outdir),
    CFG_ROW("REPLAY_RUNS", replay_runs),
    CFG_ROW("REPROVISION", reprovision),
    CFG_ROW("REPROVISION_AT", reprovision_at),
    CFG_ROW("RF_CELL_DBM_AT", rf_cell_dbm_at),
    CFG_ROW("RF_BTS_PHASE_AT", rf_bts_phase_at),
    RELEASE_ROW("ROM6_IDENTITY", rom6_identity),
    RELEASE_ROW("ROM6_KEY_HI", rom6_key_hi),
    RELEASE_ROW("ROM6_KEY_LO", rom6_key_lo),
    RELEASE_ROW("ROM6_MANIFEST", rom6_manifest),
    CFG_ROW("SENDLOG", sendlog),
    CFG_ROW("SENDLOG_AFTER", sendlog_after),
    CFG_ROW("SENDLOG_BYTES", sendlog_bytes),
    CFG_ROW("SENDLOG_MAX", sendlog_max),
    CFG_ROW("SENDLOG_PC", sendlog_pc),
#ifdef DCT3_NME3
    CFG_ROW("HS_SIM_IN", hs_sim_in),
    CFG_ROW("HS_SIM_OUT", hs_sim_out),
    CFG_ROW("HS_SIM_PROFILE", hs_sim_profile),
    CFG_ROW("HS_SIMPINON", hs_simpinon),
    CFG_ROW("HS_SIMPIN", hs_simpin),
    CFG_ROW("HS_SIMPUK", hs_simpuk),
#endif
    CFG_ROW("SIM_EVENTS", sim_events),
    CFG_ROW("SIM_IN", sim_in),
    CFG_ROW("SIM_OUT", sim_out),
    CFG_ROW("SIM_PROFILE", sim_profile),
    CFG_ROW("SLIDECLOSE", slideclose),
    CFG_ROW("SLIDEOPEN", slideopen),
    CFG_ROW("SNAPSHOT_AT", snapshot_at),
    CFG_ROW("SNAPSHOT_CONT", snapshot_cont),
    CFG_ROW("SNAPSHOT_IN", snapshot_in),
    CFG_ROW("SNAPSHOT_OUT", snapshot_out),
    CFG_ROW("SNAPTRACE_EVERY", snaptrace_every),
    CFG_ROW("SNAPTRACE_FROM", snaptrace_from),
    CFG_ROW("SPINLIMIT", spinlimit),
    CFG_ROW("SREAD", sread),
    CFG_ROW("SREADLEN", sreadlen),
    CFG_ROW("TRACE", trace),
    CFG_ROW("TRACEAFTER", traceafter),
    CFG_ROW("TRACEFROM", tracefrom),
    CFG_ROW("TRACEN", tracen),
    CFG_ROW("VBATT", vbatt),
    CFG_ROW("VERBOSE", verbose),
    CFG_ROW("WATCH", watch),
    CFG_ROW("WATCHBUF", watchbuf),
    CFG_ROW("WATCHBUFLEN", watchbuflen),
    CFG_ROW("WATCHMAX", watchmax),
    CFG_ROW("WATCHTAIL", watchtail),
    CFG_ROW("WATCHVAL", watchval),
    CFG_ROW("WRWATCH", wrwatch),
    CFG_ROW("WRWATCH_MAX", wrwatch_max),
};
#undef CFG_ROW
#undef RELEASE_ROW

_Static_assert(sizeof boot_trace_config_entries / sizeof boot_trace_config_entries[0]
               == BOOT_TRACE_CONFIG_KNOB_COUNT, "wrong frontend option count");

const BootTraceConfigEntry *boot_trace_config_table(void)
{
    return boot_trace_config_entries;
}

const BootTraceConfigEntry *boot_trace_config_find(const char *name)
{
    size_t i;
    if (!name)
        return 0;
    for (i = 0; i < BOOT_TRACE_CONFIG_KNOB_COUNT; i++)
        if (strcmp(boot_trace_config_entries[i].name, name) == 0)
            return &boot_trace_config_entries[i];
    return 0;
}

const char *boot_trace_config_field(const BootTraceConfigEntry *e)
{
    const char *base;
    if (!e)
        return 0;
    base = (const char *)&g_boot_trace_config;
    return *(const char *const *)(base + e->offset);
}

int boot_trace_config_tick_diagnostics_requested(void)
{
    return g_boot_trace_config.tick_diagnostics;
}

void boot_trace_config_populate(void)
{
    char *base = (char *)&g_boot_trace_config;
    for (size_t i = 0; i < BOOT_TRACE_CONFIG_KNOB_COUNT; ++i) {
        const BootTraceConfigEntry *e = &boot_trace_config_entries[i];
        *(const char **)(base + e->offset) =
            boot_trace_config_lookup(e->name, e->release);
    }
    /* Even an empty string or "0" counts as present for these observers. */
    g_boot_trace_config.tick_diagnostics =
        boot_trace_config_lookup("DSP54_PCWHEN", true) != NULL ||
        boot_trace_config_lookup("DSP54_PCTRACE", true) != NULL;
}
