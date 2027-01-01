// Native runner settings shared by the headless and SDL frontends.
// Capture the environment before machine setup. In particular, the ROM6
// identity service may subsequently publish new COBBA register values.
// A missing setting is NULL. An empty string remains present so each
// parser can distinguish it from an omitted value.
#ifndef BOOT_TRACE_CONFIG_H
#define BOOT_TRACE_CONFIG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* One raw string slot per knob. Field name is the lowercased knob name. */
typedef struct BootTraceConfig {
    const char *audio_accessory; /* AUDIO_ACCESSORY */
    const char *board; /* BOARD */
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
    const char *cftrace; /* CFTRACE */
    const char *cftrace_after; /* CFTRACE_AFTER */
    const char *cftrace_cap; /* CFTRACE_CAP */
    const char *cftrace_until; /* CFTRACE_UNTIL */
    const char *charger; /* CHARGER */
    const char *charger_boot; /* CHARGER_BOOT */
    const char *chargerat; /* CHARGERAT */
    const char *unchargerat; /* UNCHARGERAT */
    const char *rechargerat; /* RECHARGERAT */
    const char *battery_remove_at; /* BATTERY_REMOVE_AT */
    const char *power_on_after_ms; /* POWER_ON_AFTER_MS */
    const char *dsp54_cobba_reg5; /* DSP54_COBBA_REG5 */
    const char *dsp54_cobba_reg6; /* DSP54_COBBA_REG6 */
    const char *dsp54_cosim; /* DSP54_COSIM */
    const char *mu4_dir; /* MU4_DIR */
    const char *mu4_state; /* MU4_STATE */
    const char *mu4_msp430; /* MU4_MSP430 */
    const char *mu4_maskrom; /* MU4_MASKROM */
    const char *mu4_line_wav; /* MU4_LINE_WAV */
    const char *hle_cold_boot; /* HLE_COLD_BOOT */
    const char *dsp54_exec_toggle_at; /* DSP54_EXEC_TOGGLE_AT */
    const char *dsp54_lu_timeout_dump; /* DSP54_LU_TIMEOUT_DUMP */
    const char *dsp54_pcmcap; /* DSP54_PCMCAP */
    const char *dsp54_pcmin_file; /* DSP54_PCMIN_FILE */
    const char *dsp54_pcmin_local; /* DSP54_PCMIN_LOCAL */
    const char *dsp54_pcmin_fixture; /* DSP54_PCMIN_FIXTURE */
    const char *dsp54_pcmin_rate; /* DSP54_PCMIN_RATE */
    const char *dsp54_pcmin_start_rtc; /* DSP54_PCMIN_START_RTC */
    const char *dsp54_pcmin_timeline; /* DSP54_PCMIN_TIMELINE */
    const char *dsp54_pcmin_return; /* DSP54_PCMIN_RETURN */
    const char *dsp54_rom6_rx_conjugate_after; /* DSP54_ROM6_RX_CONJUGATE_AFTER */
    const char *dsp54_rom6_rx_conjugate_until; /* DSP54_ROM6_RX_CONJUGATE_UNTIL */
    const char *dsp54_snapshot_fidelity; /* DSP54_SNAPSHOT_FIDELITY */
    const char *dsp54_bench_mcu_cycles;
    const char *dsp54_sync_stats; /* DSP54_SYNC_STATS */
    const char *rf_cell_dbm_at; /* RF_CELL_DBM_AT */
    const char *rf_bts_phase_at; /* RF_BTS_PHASE_AT */
    const char *dump; /* DUMP */
    const char *edges; /* EDGES */
    const char *edge_from; /* EDGE_FROM */
    const char *edge_to; /* EDGE_TO */
    const char *ee5110save; /* EE5110SAVE */
    const char *eeprom; /* EEPROM */
    const char *flashcksum_raw; /* FLASHCKSUM_RAW */
    const char *flashlog; /* FLASHLOG */
    const char *flashport; /* FLASHPORT */
    const char *flashwait; /* FLASHWAIT */
    const char *flashchip; /* FLASHCHIP */
    const char *flashasic; /* FLASHASIC */
    const char *fubu; /* FUBU */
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
    const char *gsm_fax_out; /* GSM_FAX_OUT */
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
    const char *gsm_mo_sms_entry; /* GSM_MO_SMS_ENTRY */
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
    const char *gui_mcu_worker; /* DCT3_GUI_MCU_WORKER */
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
    const char *fbusport; /* FBUSPORT */
    const char *fbuspty; /* FBUSPTY */
    const char *fbusbridge; /* FBUSBRIDGE */
#ifdef DCT3_NME3
    const char *modem_port; /* MODEMPORT */
    const char *modem_pty; /* MODEMPTY */
#endif
    const char *irdaport; /* IRDAPORT */
    const char *irdapty; /* IRDAPTY */
    const char *mbusat; /* MBUSAT */
    const char *mbusbridge; /* MBUSBRIDGE */
    const char *mbusecho; /* MBUSECHO */
    const char *mbusframe; /* MBUSFRAME */
    const char *mbusgap; /* MBUSGAP */
    const char *mbuslog; /* MBUSLOG */
    const char *i2clog; /* I2CLOG */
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
#ifdef DCT3_NME3
    const char *hs_sim_in; /* HS_SIM_IN */
    const char *hs_sim_out; /* HS_SIM_OUT */
    const char *hs_sim_profile; /* HS_SIM_PROFILE */
    const char *hs_simpinon; /* HS_SIMPINON */
    const char *hs_simpin; /* HS_SIMPIN */
    const char *hs_simpuk; /* HS_SIMPUK */
#endif
    const char *sim_events; /* SIM_EVENTS */
    const char *sim_in; /* SIM_IN */
    const char *sim_out; /* SIM_OUT */
    const char *sim_profile; /* SIM_PROFILE */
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
    const char *bts_second_arfcn; /* BTS_SECOND_ARFCN */
    const char *bts_second_plmn; /* BTS_SECOND_PLMN */
    const char *gsm_bts_cipher; /* GSM_BTS_CIPHER */
    const char *replay_bts_rand; /* REPLAY_BTS_RAND */
    const char *gsm_bts_time; /* GSM_BTS_TIME */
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
    bool tick_diagnostics;
} BootTraceConfig;

typedef struct BootTraceConfigEntry {
    const char *name;
    size_t offset;
    bool release; /* Also accepted by DCT3_RELEASE. */
} BootTraceConfigEntry;

#ifdef DCT3_NME3
#define BOOT_TRACE_CONFIG_KNOB_COUNT 225
#else
#define BOOT_TRACE_CONFIG_KNOB_COUNT 217
#endif

/* One-shot input deadlines are absolute rtc_mono cycles. UINT64_MAX
 * leaves an edge unscheduled. The hold also supplies the replay default. */
typedef struct {
    uint64_t power_release;
    uint64_t slide_open;
    uint64_t slide_close;
    uint64_t key_down;
    uint64_t key_up;
    uint64_t hold;
    unsigned row, col;
} BootTraceInputs;

BootTraceInputs boot_trace_config_inputs(const BootTraceConfig *cfg, bool serial_keypad);

#define BOOT_TRACE_KEYSEQ_MAX 64u

typedef enum {
    BOOT_KEY_PRESS,
    BOOT_KEY_RELEASE,
    BOOT_ROLL_UP,
    BOOT_ROLL_DOWN,
#ifdef DCT3_NME3
    BOOT_IGNITION_ON,
    BOOT_IGNITION_OFF,
    BOOT_DIMMER,
    BOOT_CRADLE_LIFT,
    BOOT_CRADLE_REPLACE,
#endif
} BootTraceKeyAction;

typedef struct {
    uint64_t cycle;
    uint64_t release_cycle;
    BootTraceKeyAction action;
    bool power;  // pwr@cycle[:hold] uses the active model’s PWR line.
    uint8_t row;
    uint8_t col;
#ifdef DCT3_NME3
    uint8_t duty;
#endif
} BootTraceKeyEvent;

/* Read the first 64 valid entries in input order. Cycles use rtc_mono. */
size_t boot_trace_config_parse_keyseq(const char *text,
                                      BootTraceKeyEvent events[BOOT_TRACE_KEYSEQ_MAX]);

typedef struct {
    uint32_t from;
    long after, count;
    long irq2_after, irq2_count;
    unsigned edge_capacity;
    long edge_first, edge_last;
    bool strings;
    long string_limit;
} BootTracePcProbes;

BootTracePcProbes boot_trace_config_pc_probes(const BootTraceConfig *cfg);

/* Branch and interrupt delivery share the CFTRACE budget. INTFIRE
 * has its own budget. The upper step bound is inclusive, zero is open. */
typedef struct {
    bool enabled;
    long after, until;
    long remaining;
} BootTraceWindow;

typedef struct {
    BootTraceWindow flow, interrupts;
} BootTraceControlFlow;

BootTraceControlFlow boot_trace_config_control_flow(const BootTraceConfig *cfg);

#define BOOT_TRACE_POKE_MAX 64

typedef struct {
    uint32_t address[BOOT_TRACE_POKE_MAX];
    uint8_t value[BOOT_TRACE_POKE_MAX];
    unsigned count;
    long after;
    uint8_t irq_mask;
    long irq_period, irq_after;
} BootTraceOverrides;

const char *boot_trace_config_overrides(const BootTraceConfig *cfg, BootTraceOverrides *out);

#define BOOT_TRACE_CALL_LIST_MAX 32

/* Native CALL command. Deadlines are absolute instruction steps.
 * Each optional list overrides the corresponding scalar for its prefix. */
typedef struct {
    uint32_t function, args[4];
    uint32_t functions[BOOT_TRACE_CALL_LIST_MAX], r0[BOOT_TRACE_CALL_LIST_MAX];
    unsigned function_count, r0_count;
    long count, due, interval, window;
} BootTraceFirmwareCall;

bool boot_trace_config_firmware_call(const BootTraceConfig *cfg, BootTraceFirmwareCall *call);
long boot_trace_next_call(long due, long interval);

#define BOOT_TRACE_CALL_DWELL_STEPS UINT64_C(5000000)

typedef struct {
    bool enabled;
    unsigned count;
    uint64_t after;
    uint64_t rearm_steps;
} BootTraceCallSchedule;

typedef struct {
    BootTraceCallSchedule p1, mo;
    bool mixed;
    bool mo_options;
    bool network_clear;
    unsigned alert_frames;
    unsigned peer_alert_frames;
} BootTraceCalls;

BootTraceCalls boot_trace_config_calls(const BootTraceConfig *cfg, bool live_peer, bool gui_3310);
uint64_t boot_trace_call_rearm_step(uint64_t completed, uint64_t delay);

typedef enum {
    BOOT_PROVISION_OFF,
    BOOT_PROVISION_VERIFY,
    BOOT_PROVISION_WRITE,
    BOOT_PROVISION_UI_RESET,
    BOOT_PROVISION_INVALID
} BootTraceProvision;

typedef struct {
    BootTraceProvision provision;
    long provision_step;
    bool page_pending;
    bool page_nonempty;
    uint64_t page_cycle;
    uint64_t mbus_period;
} BootTraceHostCommands;

BootTraceHostCommands boot_trace_config_commands(const BootTraceConfig *cfg);

#define BOOT_TRACE_MBUS_FRAMES 8u
#define BOOT_TRACE_MBUS_BYTES 256u

typedef struct {
    uint8_t bytes[BOOT_TRACE_MBUS_BYTES];
    size_t length;
    long step;
} BootTraceMbusFrame;

typedef struct {
    BootTraceMbusFrame frames[BOOT_TRACE_MBUS_FRAMES];
    size_t count;
    long gap;
    bool log;
} BootTraceMbusScript;

/* Return the offending setting or NULL. A rejected script has no frames. */
const char *boot_trace_config_mbus(const BootTraceConfig *cfg, BootTraceMbusScript *script);

typedef struct {
    uint32_t pc;
    uint32_t r0;
    bool filter_r0;
    bool buffer;
    unsigned bytes;
    long limit;
    long tail;
} BootTraceWatch;

#define BOOT_TRACE_RAM_WATCH_BYTES 256u

typedef struct {
    uint32_t address;
    unsigned length;
    long after;
    long limit;
} BootTraceRamWatch;

BootTraceWatch boot_trace_config_watch(const BootTraceConfig *cfg);
BootTraceRamWatch boot_trace_config_ram_watch(const BootTraceConfig *cfg);

#define BOOT_TRACE_SENDLOG_MAX_BYTES 32u

typedef struct {
    uint32_t pc[3];
    long after;
    long remaining;
    unsigned bytes;
    bool enabled;
    bool invalid_pc;
    bool invalid_bytes;
} BootTraceSendLog;

BootTraceSendLog boot_trace_config_sendlog(const BootTraceConfig *cfg, uint32_t mmi_send);

#define BOOT_TRACE_EXEC_TOGGLE_MAX 16u

typedef struct BootTraceExecToggle {
    uint64_t completed_step;
    int threaded;
} BootTraceExecToggle;

#define BOOT_TRACE_RF_CELL_DBM_MAX 16u
typedef struct BootTraceRfCellDbmChange {
    uint64_t cycle;
    uint16_t arfcn;
    int dbm;
} BootTraceRfCellDbmChange;

extern BootTraceConfig g_boot_trace_config;

/* The backend reads its PC observers independently of the frontend. */
int boot_trace_config_tick_diagnostics_requested(void);

/* Populate every field from the environment (one lookup per knob). Call
 * once at startup; forked children inherit the populated struct. */
void boot_trace_config_populate(void);
/* Read-only access to the frontend settings. */
const BootTraceConfigEntry *boot_trace_config_table(void);
size_t boot_trace_config_parse_rf_cell_dbm_at(
    const char *text, BootTraceRfCellDbmChange *changes, size_t capacity);
int boot_trace_config_parse_rf_bts_phase_at(
    const char *text, uint64_t *cycle_out, uint32_t *phase_qs_out);
int boot_trace_config_parse_sendlog_pcs(const char *text, uint32_t pcs[3]);
int boot_trace_config_parse_u64_decimal(const char *text, uint64_t *value_out);
bool boot_trace_config_parse_fidelity(const char *text, uint64_t *step);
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
