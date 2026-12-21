#include "boot_trace_config.h"

#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>

BootTraceConfig g_boot_trace_config; /* zero-init: every knob NULL until populate */

int boot_trace_config_tick_diagnostics_requested(void)
{
    const BootTraceConfig *cfg = &g_boot_trace_config;
    return cfg->dsp54_cmdpoll || cfg->dsp54_frameper ||
           cfg->dsp54_bts_xcch_delay || cfg->dsp54_pcwhen ||
           cfg->dsp54_pchist || cfg->dsp54_snapshot ||
           cfg->dsp54_waittrace || cfg->dsp54_pctrace ||
           cfg->dsp54_hslog || cfg->dsp54_hshalt || cfg->dsp54_hsstop;
}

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
    if (!bytes_out || !boot_trace_config_parse_u64_decimal(text, &value) || value > 32u)
        return 0;
    *bytes_out = (unsigned)value;
    return 1;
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

#ifdef DCT3_RELEASE
/* Release allowlist, moved verbatim from boot_trace.c: only these knobs are
 * honoured in the release binary; every other name resolves to NULL. */
static const char *const dct3_release_allow[] = {
    "GUI", "GUIPWROFF", "GUIQUITAT", "AUDIO_ACCESSORY",
    "BTS_SECOND_ARFCN", "BTS_SECOND_PLMN",
    "GSM_BTS_CIPHER", "GSM_BTS_TIME",
    /* Pre-boot ROM6 identity runs in release too (it always has: the service
     * used to read these names directly); without them the release binary
     * would silently skip the decode and boot on modeled defaults. */
    "DSP54_COBBA_REG5", "DSP54_COBBA_REG6", "DSP54_COSIM",
    "ROM6_IDENTITY", "ROM6_KEY_HI", "ROM6_KEY_LO", "ROM6_MANIFEST", 0
};
#endif

/* Release builds apply the allowlist to frontend settings. Admission-only
 * rows also observe flags read independently by the DSP backend, so they
 * can make quiet grants ineligible in either build. */
static const char *boot_trace_config_lookup(const BootTraceConfigEntry *entry)
{
#ifdef DCT3_RELEASE
    if (entry->type == BOOT_TRACE_CONFIG_STR) {
        int i;
        for (i = 0; dct3_release_allow[i]; i++)
            if (strcmp(entry->name, dct3_release_allow[i]) == 0)
                break;
        if (!dct3_release_allow[i])
            return 0;
    }
#endif
    return getenv(entry->name);
}

#define CFG_ROW(nm, fld) \
    { nm, offsetof(BootTraceConfig, fld), BOOT_TRACE_CONFIG_STR, 0 }
#define DSP_ADMISSION_ROW(nm, fld) \
    { nm, offsetof(BootTraceConfig, fld), BOOT_TRACE_CONFIG_DSP_ADMISSION, 0 }
static const BootTraceConfigEntry boot_trace_config_entries[] = {
    CFG_ROW("AUDIO_ACCESSORY", audio_accessory),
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
    CFG_ROW("CCVERBOSE", ccverbose),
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
    CFG_ROW("DSP54_COBBA_REG5", dsp54_cobba_reg5),
    CFG_ROW("DSP54_COBBA_REG6", dsp54_cobba_reg6),
    CFG_ROW("DSP54_COSIM", dsp54_cosim),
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
    DSP_ADMISSION_ROW("DSP54_CMDPOLL", dsp54_cmdpoll),
    DSP_ADMISSION_ROW("DSP54_FRAMEPER", dsp54_frameper),
    DSP_ADMISSION_ROW("DSP54_BTS_XCCH_DELAY", dsp54_bts_xcch_delay),
    DSP_ADMISSION_ROW("DSP54_PCWHEN", dsp54_pcwhen),
    DSP_ADMISSION_ROW("DSP54_PCHIST", dsp54_pchist),
    DSP_ADMISSION_ROW("DSP54_SNAPSHOT", dsp54_snapshot),
    DSP_ADMISSION_ROW("DSP54_WAITTRACE", dsp54_waittrace),
    DSP_ADMISSION_ROW("DSP54_PCTRACE", dsp54_pctrace),
    DSP_ADMISSION_ROW("DSP54_HSLOG", dsp54_hslog),
    DSP_ADMISSION_ROW("DSP54_HSHALT", dsp54_hshalt),
    DSP_ADMISSION_ROW("DSP54_HSSTOP", dsp54_hsstop),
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
    CFG_ROW("BTS_SECOND_ARFCN", bts_second_arfcn),
    CFG_ROW("BTS_SECOND_PLMN", bts_second_plmn),
    CFG_ROW("GSM_BTS_CIPHER", gsm_bts_cipher),
    CFG_ROW("REPLAY_BTS_RAND", replay_bts_rand),
    CFG_ROW("GSM_BTS_TIME", gsm_bts_time),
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
    CFG_ROW("GUI", gui),
    CFG_ROW("DCT3_GUI_MCU_WORKER", gui_mcu_worker),
    CFG_ROW("GUI_SPEAKER_GAIN_DB", gui_speaker_gain_db),
    CFG_ROW("GUIPWROFF", guipwroff),
    CFG_ROW("GUIQUITAT", guiquitat),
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
    CFG_ROW("MBUSAT", mbusat),
    CFG_ROW("MBUSBRIDGE", mbusbridge),
    CFG_ROW("MBUSECHO", mbusecho),
    CFG_ROW("MBUSFRAME", mbusframe),
    CFG_ROW("MBUSGAP", mbusgap),
    CFG_ROW("MBUSLOG", mbuslog),
    CFG_ROW("MBUSPOLL_CYC", mbuspoll_cyc),
    CFG_ROW("MBUSPORT", mbusport),
    CFG_ROW("MBUSPTY", mbuspty),
    CFG_ROW("MBUSTNT", mbustnt),
    CFG_ROW("MEMLOG", memlog),
    CFG_ROW("MEMLOGN", memlogn),
    CFG_ROW("MEMLOGRD", memlogrd),
    CFG_ROW("MODEL", model),
    CFG_ROW("MU4_DIR", mu4_dir),
    CFG_ROW("MU4_STATE", mu4_state),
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
    CFG_ROW("ROM6_IDENTITY", rom6_identity),
    CFG_ROW("ROM6_KEY_HI", rom6_key_hi),
    CFG_ROW("ROM6_KEY_LO", rom6_key_lo),
    CFG_ROW("ROM6_MANIFEST", rom6_manifest),
    CFG_ROW("SENDLOG", sendlog),
    CFG_ROW("SENDLOG_AFTER", sendlog_after),
    CFG_ROW("SENDLOG_BYTES", sendlog_bytes),
    CFG_ROW("SENDLOG_MAX", sendlog_max),
    CFG_ROW("SENDLOG_PC", sendlog_pc),
    CFG_ROW("SIMLOG", simlog),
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
#undef DSP_ADMISSION_ROW

/* Compile-time pin: one table row per knob. Bump
 * BOOT_TRACE_CONFIG_KNOB_COUNT (and the seam test) with any new row. */
typedef char boot_trace_config_count_check[
    (sizeof(boot_trace_config_entries) / sizeof(boot_trace_config_entries[0])
     == BOOT_TRACE_CONFIG_KNOB_COUNT) ? 1 : -1];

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

void boot_trace_config_populate(void)
{
    size_t i;
    char *base = (char *)&g_boot_trace_config;
    for (i = 0; i < BOOT_TRACE_CONFIG_KNOB_COUNT; i++) {
        const BootTraceConfigEntry *e = &boot_trace_config_entries[i];
        const char *v = boot_trace_config_lookup(e);
        *(const char **)(base + e->offset) = v ? v : e->dflt;
    }
}
