// Boot-trace frontend configuration (Phase-2 piece J).
//
// Every environment knob read by tools/boot_trace.c lives here: one
// BootTraceConfig struct holds the raw string value of each knob, populated
// once at startup from a single name->field table (boot_trace_config.c).
// Use sites keep their exact historical parse expressions (presence checks,
// atoi/atol/strtoul/strtoull/sscanf, empty-string handling); only the value
// source changes from an inline environment lookup to a struct field, so
// parse semantics are identical by construction.
//
// Read-timing proof (late/re-read sites): the historical code re-read a few
// knobs after startup -- lazy statics (WRWATCH/WRWATCH_MAX/FLASHLOG in
// the bus hooks; KEYSEQ/MBUSFRAME/MBUSAT/SENDLOG*/CHARGERAT/WATCHVAL*/
// DSP54_SNAPSHOT_FIDELITY in the run loop), per-hit WATCHBUF/WATCHBUFLEN,
// trigger-time REPROVISION, and the TRACE=sim SIMLOG presence check. The
// process environment is stable across all of these: the mutations in the
// native link are the TRACE=sim setenv("SIMLOG","1",1) (kept verbatim at
// its original site) and the pre-boot ROM6 identity hook's DSP54_COBBA_REG5/6
// publish (which runs after populate and after the hook's own reads of those
// names, so the snapshotted values are the pre-publish ones). SIMLOG itself
// is consumed by src/hw/sim/sim.c through
// the real lookup, so the kept setenv preserves that path exactly. Early
// population is therefore observationally identical for every knob.
//
// Release builds (-DDCT3_RELEASE) filter settings through the allowlist in
// boot_trace_config.c.
#ifndef BOOT_TRACE_CONFIG_H
#define BOOT_TRACE_CONFIG_H

#include <stddef.h>
#include <stdint.h>

/* One raw string slot per knob. Field name is the lowercased knob name. */
typedef struct BootTraceConfig {
    const char *bsi; /* BSI */
    const char *btemp; /* BTEMP */
    const char *call; /* CALL */
    const char *callafter; /* CALLAFTER */
    const char *callevery; /* CALLEVERY */
    const char *callfnlist; /* CALLFNLIST */
    const char *calllog; /* CALLLOG */
    const char *calllogn; /* CALLLOGN */
    const char *calln; /* CALLN */
    const char *callr0; /* CALLR0 */
    const char *callr0list; /* CALLR0LIST */
    const char *callr1; /* CALLR1 */
    const char *callr2; /* CALLR2 */
    const char *callr3; /* CALLR3 */
    const char *callsteps; /* CALLSTEPS */
    const char *ccverbose; /* CCVERBOSE */
    const char *cftrace; /* CFTRACE */
    const char *cftrace_after; /* CFTRACE_AFTER */
    const char *cftrace_cap; /* CFTRACE_CAP */
    const char *cftrace_until; /* CFTRACE_UNTIL */
    const char *charger; /* CHARGER */
    const char *chargerat; /* CHARGERAT */
    const char *dsp54_cobba_reg5; /* DSP54_COBBA_REG5 */
    const char *dsp54_cobba_reg6; /* DSP54_COBBA_REG6 */
    const char *dsp54_cosim; /* DSP54_COSIM */
    const char *dsp54_exec_toggle_at; /* DSP54_EXEC_TOGGLE_AT */
    const char *dsp54_lu_timeout_dump; /* DSP54_LU_TIMEOUT_DUMP */
    const char *dsp54_pcmcap; /* DSP54_PCMCAP */
    const char *dsp54_pcmin_file; /* DSP54_PCMIN_FILE */
    const char *dsp54_pcmin_local; /* DSP54_PCMIN_LOCAL */
    const char *dsp54_pcmin_fixture; /* DSP54_PCMIN_FIXTURE */
    const char *dsp54_pcmin_rate; /* DSP54_PCMIN_RATE */
    const char *dsp54_pcmin_return; /* DSP54_PCMIN_RETURN */
    const char *dsp54_pchistfile; /* DSP54_PCHISTFILE (provisional ROM6-decomp oracle) */
    const char *dsp54_rom6_rx_conjugate_after; /* DSP54_ROM6_RX_CONJUGATE_AFTER */
    const char *dsp54_rom6_rx_conjugate_until; /* DSP54_ROM6_RX_CONJUGATE_UNTIL */
    const char *dsp54_snapshot_fidelity; /* DSP54_SNAPSHOT_FIDELITY */
    const char *dsp54_sync_stats; /* DSP54_SYNC_STATS */
    const char *rf_cell_dbm_at; /* RF_CELL_DBM_AT */
    const char *dump; /* DUMP */
    const char *edges; /* EDGES */
    const char *edge_from; /* EDGE_FROM */
    const char *edge_to; /* EDGE_TO */
    const char *ee5110save; /* EE5110SAVE */
    const char *eeprom; /* EEPROM */
    const char *flashcksum_raw; /* FLASHCKSUM_RAW */
    const char *flashlog; /* FLASHLOG */
    const char *getstr; /* GETSTR */
    const char *getstrn; /* GETSTRN */
    const char *gsm_call_imsi; /* GSM_CALL_IMSI */
    const char *gsm_call_mo; /* GSM_CALL_MO */
    const char *gsm_call_mo_after; /* GSM_CALL_MO_AFTER */
    const char *gsm_call_mo_alert_frames; /* GSM_CALL_MO_ALERT_FRAMES */
    const char *gsm_call_mo_count; /* GSM_CALL_MO_COUNT */
    const char *gsm_call_mo_network_clear; /* GSM_CALL_MO_NETWORK_CLEAR */
    const char *gsm_call_mo_rearm_idle_steps; /* GSM_CALL_MO_REARM_IDLE_STEPS */
    const char *gsm_call_p1; /* GSM_CALL_P1 */
    const char *gsm_call_p1_after; /* GSM_CALL_P1_AFTER */
    const char *gsm_call_p1_count; /* GSM_CALL_P1_COUNT */
    const char *gsm_call_p1_rearm_idle_steps; /* GSM_CALL_P1_REARM_IDLE_STEPS */
    const char *gsm_heartbeat_steps; /* GSM_HEARTBEAT_STEPS */
    const char *gsm_link; /* GSM_LINK */
    const char *gsm_link_ca; /* GSM_LINK_CA */
    const char *gsm_link_cred_id; /* GSM_LINK_CRED_ID */
    const char *gsm_link_device_id; /* GSM_LINK_DEVICE_ID */
    const char *gsm_link_epoch; /* GSM_LINK_EPOCH */
    const char *gsm_link_host; /* GSM_LINK_HOST */
    const char *gsm_link_port; /* GSM_LINK_PORT */
    const char *gsm_link_secret_file; /* GSM_LINK_SECRET_FILE */
    const char *gsm_link_sni; /* GSM_LINK_SNI */
    const char *gsm_link_sms_db; /* GSM_LINK_SMS_DB (explicit private journal) */
    const char *gsm_mixed_chain; /* GSM_MIXED_CHAIN */
    const char *gsm_mo_auto; /* GSM_MO_AUTO */
    const char *gsm_mo_sms; /* GSM_MO_SMS */
    const char *gsm_mo_sms_after; /* GSM_MO_SMS_AFTER */
    const char *gsm_mo_sms_result; /* GSM_MO_SMS_RESULT */
    const char *gsm_mo_sms_rp_cause; /* GSM_MO_SMS_RP_CAUSE */
    const char *gsm_mo_sms_rp_error; /* GSM_MO_SMS_RP_ERROR */
    const char *gsm_mt_sms; /* GSM_MT_SMS */
    const char *gsm_mt_sms_after; /* GSM_MT_SMS_AFTER */
    const char *gsm_mt_sms_cp_iei; /* GSM_MT_SMS_CP_IEI */
    const char *gsm_mt_sms_from; /* GSM_MT_SMS_FROM */
    const char *gsm_mt_sms_imsi; /* GSM_MT_SMS_IMSI */
    const char *gsm_mt_sms_mr; /* GSM_MT_SMS_MR */
    const char *gsm_mt_sms_scts; /* GSM_MT_SMS_SCTS */
    const char *gsm_mt_sms_smsc; /* GSM_MT_SMS_SMSC */
    const char *gsm_mt_sms_text; /* GSM_MT_SMS_TEXT */
    const char *gsm_mt_sms_ti; /* GSM_MT_SMS_TI */
    const char *gsm_sms_loopback; /* GSM_SMS_LOOPBACK */
    const char *gsm_sms_loopback_delay_frames; /* GSM_SMS_LOOPBACK_DELAY_FRAMES */
    const char *gui; /* GUI */
    const char *gui_speaker_gain_db; /* GUI_SPEAKER_GAIN_DB */
    const char *guipwroff; /* GUIPWROFF */
    const char *guiquitat; /* GUIQUITAT */
    const char *incoming_at; /* INCOMING_AT */
    const char *incoming_page; /* INCOMING_PAGE */
    const char *intfire; /* INTFIRE */
    const char *intfire_after; /* INTFIRE_AFTER */
    const char *intfire_cap; /* INTFIRE_CAP */
    const char *irq2trace; /* IRQ2TRACE */
    const char *irq2trace_after; /* IRQ2TRACE_AFTER */
    const char *irqinject; /* IRQINJECT */
    const char *keyseq; /* KEYSEQ */
    const char *keypress; /* KEYPRESS */
    const char *keypressdur; /* KEYPRESSDUR */
    const char *keypressrc; /* KEYPRESSRC */
    const char *keyrelease; /* KEYRELEASE */
    const char *lcdout; /* LCDOUT */
    const char *mbusat; /* MBUSAT */
    const char *mbusbridge; /* MBUSBRIDGE */
    const char *mbusecho; /* MBUSECHO */
    const char *mbusframe; /* MBUSFRAME */
    const char *mbusgap; /* MBUSGAP */
    const char *mbuslog; /* MBUSLOG */
    const char *mbuspoll_cyc; /* MBUSPOLL_CYC */
    const char *mbusport; /* MBUSPORT */
    const char *mbuspty; /* MBUSPTY */
    const char *mbustnt; /* MBUSTNT */
    const char *memlog; /* MEMLOG */
    const char *memlogn; /* MEMLOGN */
    const char *memlogrd; /* MEMLOGRD */
    const char *model; /* MODEL */
    const char *pcmsink; /* PCMSINK */
    const char *poke; /* POKE */
    const char *pokeafter; /* POKEAFTER */
    const char *ppm; /* PPM */
    const char *ramdump; /* RAMDUMP */
    const char *ramdumpafter; /* RAMDUMPAFTER */
    const char *ramdumpat; /* RAMDUMPAT */
    const char *ramdumppc; /* RAMDUMPPC */
    const char *ramdumpstop; /* RAMDUMPSTOP */
    const char *ramdumpwatch; /* RAMDUMPWATCH */
    const char *ramwatch; /* RAMWATCH */
    const char *ramwatchcap; /* RAMWATCHCAP */
    const char *ramwatchfrom; /* RAMWATCHFROM */
    const char *ramwatchlen; /* RAMWATCHLEN */
    const char *replay; /* REPLAY */
    const char *replaydur; /* REPLAYDUR */
    const char *replayshot; /* REPLAYSHOT */
    const char *replay_after; /* REPLAY_AFTER */
    const char *replay_at; /* REPLAY_AT */
    const char *replay_outdir; /* REPLAY_OUTDIR */
    const char *replay_runs; /* REPLAY_RUNS */
    const char *reprovision; /* REPROVISION */
    const char *reprovision_at; /* REPROVISION_AT */
    const char *rom6_identity; /* ROM6_IDENTITY */
    const char *rom6_key_hi; /* ROM6_KEY_HI */
    const char *rom6_key_lo; /* ROM6_KEY_LO */
    const char *rom6_manifest; /* ROM6_MANIFEST */
    const char *sendlog; /* SENDLOG */
    const char *sendlog_after; /* SENDLOG_AFTER */
    const char *sendlog_bytes; /* SENDLOG_BYTES */
    const char *sendlog_max; /* SENDLOG_MAX */
    const char *sendlog_pc; /* SENDLOG_PC */
    const char *simlog; /* SIMLOG */
    const char *slideclose; /* SLIDECLOSE */
    const char *slideopen; /* SLIDEOPEN */
    const char *snapshot_at; /* SNAPSHOT_AT */
    const char *snapshot_cont; /* SNAPSHOT_CONT */
    const char *snapshot_in; /* SNAPSHOT_IN */
    const char *snapshot_out; /* SNAPSHOT_OUT */
    const char *snaptrace_every; /* SNAPTRACE_EVERY */
    const char *snaptrace_from; /* SNAPTRACE_FROM */
    const char *spinlimit; /* SPINLIMIT */
    const char *sread; /* SREAD */
    const char *sreadlen; /* SREADLEN */
    const char *swsim_in; /* SWSIM_IN */
    const char *gsm_bts_cipher; /* GSM_BTS_CIPHER */
    const char *gsm_bts_time; /* GSM_BTS_TIME */
    const char *swsim_out; /* SWSIM_OUT */
    const char *trace; /* TRACE */
    const char *traceafter; /* TRACEAFTER */
    const char *tracefrom; /* TRACEFROM */
    const char *tracen; /* TRACEN */
    const char *vbatt; /* VBATT */
    const char *verbose; /* VERBOSE */
    const char *watch; /* WATCH */
    const char *watchbuf; /* WATCHBUF */
    const char *watchbuflen; /* WATCHBUFLEN */
    const char *watchmax; /* WATCHMAX */
    const char *watchtail; /* WATCHTAIL */
    const char *watchval; /* WATCHVAL */
    const char *wrwatch; /* WRWATCH */
    const char *wrwatch_max; /* WRWATCH_MAX */
} BootTraceConfig;

typedef enum BootTraceConfigType {
    BOOT_TRACE_CONFIG_STR = 0, /* raw string; parsing stays at the use site */
} BootTraceConfigType;

typedef struct BootTraceConfigEntry {
    const char *name;      /* environment name */
    size_t offset;         /* offsetof(BootTraceConfig, field) */
    BootTraceConfigType type;
    const char *dflt;      /* NULL for every knob (absent == NULL) */
} BootTraceConfigEntry;

#define BOOT_TRACE_CONFIG_KNOB_COUNT 184

#define BOOT_TRACE_EXEC_TOGGLE_MAX 16u

typedef struct BootTraceExecToggle {
    uint64_t completed_step;
    int threaded;
} BootTraceExecToggle;

extern BootTraceConfig g_boot_trace_config;

/* Populate every field from the environment (one lookup per knob). Call
 * once at startup; forked children inherit the populated struct. */
void boot_trace_config_populate(void);
/* Read-only access to the table (tests + future pieces). */
const BootTraceConfigEntry *boot_trace_config_table(void);
int boot_trace_config_parse_rf_cell_dbm_at(const char *text,
                                            uint64_t *cycle_out,
                                            uint16_t *arfcn_out,
                                            int *dbm_out);
int boot_trace_config_parse_sendlog_pcs(const char *text, uint32_t pcs[3]);
int boot_trace_config_parse_u64_decimal(const char *text, uint64_t *value_out);
int boot_trace_config_parse_exec_toggles(const char *text,
                                         BootTraceExecToggle *out,
                                         size_t capacity,
                                         size_t *count_out);
int boot_trace_config_parse_rx_conjugation_window(
    const char *after_text, const char *until_text,
    uint64_t *after_cycle_out, uint64_t *until_cycle_out);
int boot_trace_config_parse_sendlog_bytes(const char *text, unsigned *bytes_out);
const BootTraceConfigEntry *boot_trace_config_find(const char *name);
const char *boot_trace_config_field(const BootTraceConfigEntry *e);

#endif /* BOOT_TRACE_CONFIG_H */
