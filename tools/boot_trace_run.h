/* Native run state, owned by the process entry point. The machine and
 * its persistent guest state have a separate lifetime from host observers,
 * files, scenario queues and GUI controls. */
#ifndef BOOT_TRACE_RUN_H
#define BOOT_TRACE_RUN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "boot_trace_config.h"
#include "boot_trace_io.h"
#include "boot_trace_registration.h"
#include "boot_trace_restart.h"
#include "boot_trace_serial.h"
#include "boot_trace_sync_stats.h"
#include "core/dct3_core.h"
#include "host/power_replay.h"
#include "gsm/l3/gsm_sms_loopback.h"
#include "harness/dsp_image_request.h"
#include "harness/harness.h"
#include "harness/mixed_chain.h"
#include "harness/mixed_chain_runner.h"
#include "harness/observation.h"
#include "harness/provenance/provenance.h"
#include "harness/provenance/replay_runner.h"
#include "harness/scenarios/gsm_call_adapter.h"
#include "harness/scenarios/gsm_live_peer.h"
#include "harness/scenarios/gsm_mo_call_adapter.h"
#include "harness/scenarios/gsm_mo_sms_adapter.h"
#include "harness/scenarios/gsm_mt_sms_adapter.h"
#include "host/fax.h"
#include "host/ppp.h"
#include "host/rlp.h"
#include "host/v110.h"
#include "machine/machine.h"
#include "services/rom6_identity.h"

#ifndef DCT3_RELEASE
#include "net/gsm_link_worker.h"
#include "flasher_port.h"
#endif
#include "gsm_live_peer_gui_queue.h"
#include "gsm_live_peer_script.h"
#include "mu4_native.h"
#include "native_report_queue.h"
#include "sim_host.h"

/* Run-scoped inputs. A new registration gets a fresh session on every boot. */
typedef struct {
    GsmMmNetworkTime time;
    const char *scan_arfcn;
    const char *scan_plmn;
    const char *replay_input;
    bool cipher;
} BootTraceCell;

enum BootPowerAction { POWER_PLUG, POWER_UNPLUG, POWER_REPLUG, POWER_REMOVE, POWER_ACTIONS };

typedef struct {
    uint64_t at[POWER_ACTIONS];
    uint64_t next;
    bool charger_wake;
    bool ignition_wake;
    PowerReplay replay;
#if defined(DCT3_SDL) && !defined(DCT3_RELEASE)
    FlasherPort *flasher;
#endif
} BootPowerEvents;

/* Small hand-off between a scenario observer and the DSP service. */
typedef struct {
    uint64_t cycle, step;
    uint8_t pending;
} BootTraceArmRequest;

typedef struct MixedMoSmsArmRequest {
    uint64_t cycle, step;
    SubscriberRegistration state;
    uint8_t serving;
    uint8_t pending;
} MixedMoSmsArmRequest;

typedef struct {
    uint32_t lr, r0, r1, r2, r5, r6;
    long step;
} BootTraceWatchHit;

typedef struct {
    uint32_t from, to, lr;
} BootTraceEdge;

typedef struct {
    uint32_t caller, input;
    bool wide;
} BootTraceString;

typedef enum {
    BT_STEP_READY,
    BT_STEP_SKIP,   /* Count this step and bypass the remaining work. */
    BT_STEP_RETRY,  /* Resume without adding to the instruction count. */
    BT_STEP_SAVED,  /* Exit after a successful snapshot. */
    BT_STEP_REBOOT,
    BT_STEP_STOP,
    BT_STEP_ERROR
} BootTraceStep;

typedef struct {
    long capacity, next, count;
} BootTraceRing;

typedef struct {
    struct BootTraceMemoryAccess *memory;
    struct BootTraceJump *jumps;
    BootTraceRing memlog, calllog;
} BootTraceHistory;

/* Previous values used for SIM and DSP transition records. */
typedef struct {
    unsigned mask;
    uint32_t gate_address;
    uint8_t verdict, uploaded, gate;
    uint64_t acks, cbacks;
    int irq4, selftest;
    uint16_t mdtail;
} BootTraceEvents;

typedef struct BootTraceRun {
    /* Board, input image and boot options. */
    Mu4Native *mu4;
#ifndef DCT3_RELEASE
    FlasherPort *flasher;
#endif
    ModelProfile board;
    Dsp54ImageRequest board_image;
    int board_modeled;
    int fubu;
    const char *path;
    const char *arm_boot_file;  /* NULL for the built-in MAD reset program. */
    long budget;
    BootTraceRfCellDbmChange rf_cell_dbm_changes[BOOT_TRACE_RF_CELL_DBM_MAX];
    size_t rf_cell_dbm_count;
    size_t rf_cell_dbm_next;
    uint64_t rf_bts_phase_cycle;
    uint32_t rf_bts_phase_qs;
    bool rf_bts_phase_pending;
    uint64_t rx_conjugate_after_cycle;
    uint64_t rx_conjugate_until_cycle;
    int rx_conjugate_pending;
    struct CosimConsole *console;  /* Process-owned rings, never part of a snapshot. */
    int gui_on;
    uint64_t gui_quit_at;
    int gui_quit_requested;
    bool gui_restart_replay;
    bool gui_audio_timeline;
    DCT3Core *c;
    const ModelProfile *prof;
    BootTraceHarness h;
    int replay_build_supported;
    ObservationRequest obs_req;  /* Resolved once at composition; no producer reads env per step */
    Rom6IdentityReport rom6_identity;
    uint8_t rom6_identity_resolved;
    uint8_t rom6_identity_cobba_available;

    /* Active peer, serial data and transport. */
    int gsm_live_peer_enabled;
    BootTraceCell cell;
    GsmLivePeer gsm_live_peer;
    RlpPeer csd_rlp;
    V110Peer csd_v110;
    V110Async csd_async;
    FaxPeer *csd_fax;
    const char *gsm_fax_out;
    PppPeer csd_ppp;
    uint32_t csd_generation;
    uint64_t csd_last_uplink;
    uint8_t roller_phase;
#ifndef DCT3_RELEASE
    GsmLinkWorker link_worker;  /* internet handset link (opt-in GSM_LINK) */
    int link_worker_up;
    int link_reg_state;       /* last published registration readiness */
    uint64_t link_machine_epoch;
#endif
    GsmLivePeerConfig gsm_live_peer_cfg;
    GsmLivePeerRadioPort gsm_live_peer_ports;
    char gsm_live_peer_imsi[GSM_LIVE_PEER_IMSI_MAX+1u];
    char gsm_live_peer_smsc[GSM_LIVE_PEER_NUMBER_MAX+2u];
    int gsm_live_peer_initialized;
    GsmLivePeerScript gsm_live_peer_script;
    /* Set when the domain service hook owns the live peer
     * (functional consumption on the tick thread; main only submits
     * requests and formats reports). */
    int gsm_live_peer_domain_owned;
    int pcm_input_domain_owned;
    bool pcm_input_active;
    bool pcm_fixture;
    BootTraceSyncStats *sync_stats;
    /* GUI actions cross main->worker as queued requests
     * (SPSC: main publishes tail, worker consumes head). */
    GsmLivePeerGuiQueue lp_gui_queue;
    /* Exclusive RTC bound from the last call service. Zero forces a poll. */
    uint64_t call_quiet_until;
    bool quiet_peer;
    SimHost sim_host;
    const char *snapshot_in_path;

    /* Mixed scenario and network-originated call. */
    GsmMixedChain gsm_mixed_chain;
    GsmMixedRunnerCtx mixed_ctx;
    int gsm_mixed_chain_enabled;
    GsmCallP1Adapter gsm_p1;
    char gsm_p1_imsi[16];
    int gsm_p1_enabled;
    unsigned gsm_p1_target;
    uint64_t gsm_p1_after;
    uint64_t gsm_p1_rearm_idle_steps;
    BootTraceMtCallState mt_call;

    /* Handset-originated call. */
    GsmMoCallP1Adapter gsm_mo;
    char gsm_mo_called_expected_buf[21];
    const char *gsm_mo_called_expected;
    int gsm_mo_enabled;
    int gsm_mo_network_clear;
    uint64_t gsm_mo_after;
    unsigned gsm_mo_alert_frames;
    unsigned gsm_mo_target;
    uint64_t gsm_mo_rearm_idle_steps;
    BootTraceMoCallState mo_call;

    /* SMS loopback and mobile-originated SMS. */
    int gsm_sms_loopback_enabled;
    uint64_t gsm_sms_loopback_delay_frames;
    GsmSmsLoopback gsm_sms_loopback;
    BootTraceLoopbackState loopback;
    GsmMoSmsAdapter gsm_mo_sms;
    GsmMoSmsConfig gsm_mo_sms_cfg;
    const char *gsm_mo_sms_fixture_text;
    uint64_t gsm_mo_sms_after;
    int gsm_mo_sms_enabled;
    BootTraceMoSmsState mo_sms;
    int mixed_mo_sms_domain_owned;
    NativeReportQueue mixed_native_reports;
    MixedMoSmsArmRequest mixed_mo_sms_arm;
    int mixed_p1_domain_owned;
    BootTraceArmRequest mixed_p1_arm;
    int mixed_mo_domain_owned;
    BootTraceArmRequest mixed_mo_arm;
    int mixed_mt_sms_domain_owned;
    BootTraceArmRequest mixed_mt_sms_arm;
    /* LA5: per-leg completion mirrors. The worker sets these when it
     * observes the release/complete predicate; main gates the release
     * blocks and the chain handoff on them plus a one-shot snapshot
     * sync instead of a per-step legacy barrier. */
    int mixed_mo_sms_complete;
    int mixed_p1_complete;
    int mixed_mo_complete;
    int mixed_mt_sms_complete;
    BootTraceMixedState mixed;

    /* Mobile-terminated SMS. */
    GsmMtSmsAdapter gsm_mt_sms;
    GsmMtSmsConfig gsm_mt_sms_cfg;
    uint8_t gsm_mt_sms_ud[160];
    char gsm_mt_sms_imsi[16];
    char gsm_mt_sms_from[32];
    char gsm_mt_sms_smsc[32];
    uint64_t gsm_mt_sms_after;
    int gsm_mt_sms_enabled;
    BootTraceMtSmsState mt_sms;
    /* MT SMS domain ownership (worker service; main queues and
     * reads the status mirror only). */
    int mt_sms_domain_owned;
    int mt_sms_arm_requested;
    struct {
        int pending;
        uint64_t step;
        int timeline, locked, frozen;
        unsigned serving;
        uint64_t master_cycle;
        char imsi[16];
    } mt_sms_arm_req;
    NativeD2mReport mt_sms_native_q[64];
    unsigned mt_sms_native_head, mt_sms_native_tail;
    int mt_sms_native_overflow;
    int mt_sms_mirror_state;
    int mt_sms_mirror_complete;
    int gsm_mt_sms_imsi_overridden;
    GsmMoAutoArm gsm_mo_auto_policy;
    GsmMoAutoArm gsm_mo_sms_auto_policy;
    int gsm_mo_knobs_present;
    int gsm_mo_other_harness;
    int gsm_mo_auto_disabled;
    int gsm_mo_auto;
    int gsm_mo_sms_auto;

    /* Execution, stop conditions and debug observations. */
    BootPowerEvents power_events;
    uint64_t prior_boot_cycles;
    int verbose_all;
    long steps;
    uint64_t gui_next_frame_cyc;
    long SPIN_LIMIT;
    BootTraceOverrides overrides;
    const char *reason;
    BootTraceWatch watch;
    BootTraceWatchHit *watch_tail;
    long watch_hits;
    BootTracePcProbes probes;
    BootTraceString string_call;
    long strings_left, pc_left;
    bool pc_triggered;
    unsigned irq2_seen;
    BootTraceEdge *edges;
    unsigned edge_next, edge_count;
    uint32_t prev_pc;
    BootTraceFirmwareCall call;
    long call_count, call_fire_step;
    BootTraceRamWatch ram_watch;
    uint8_t ram_watch_previous[BOOT_TRACE_RAM_WATCH_BYTES];
    long ram_watch_hits;
    BootTraceHistory history;
    const char *ramdump_path;
    long ramdump_at;
    uint32_t ramdump_pc;
    uint32_t ramdump_watch;
    long ramdump_after;
    int ramdump_stop;
    int ramdump_done;
    uint8_t ramdump_watch_pv;


    /* Scripted host inputs and replay. */
    BootTraceKeyEvent key_events[BOOT_TRACE_KEYSEQ_MAX];
    size_t key_event_count;
    uint64_t key_event_due;
    uint64_t roller_due;
    BootTraceInputs inputs;
    bool fidelity_pending;
    uint64_t fidelity_step;
    BootTraceHostCommands commands;
    BootTraceSendLog sendlog;
    BootTraceMbusScript mbus_script;
    size_t mbus_frame, mbus_byte;
    long mbus_last_step;
    bool mbus_announced;
    ProvenanceConfig prov_cfg;
    ProvenanceTimeline replay_tl;
    ProvenanceTimelineGates replay_gates;
    BootTraceEvents events;
    ProvenanceCheckpoint replay_ck;

    /* Harness and frontend connections. */
    HarnessConfig hc;
    void (*audio_sink)(Mad2*, int, int16_t);  /* frontend-owned HAL binding */
    BootTraceSerial serial;
    int mbus_fd;
    BootTraceRegistration registration;
    bool watchdog_reset;  /* Cause for the next handset build, including cable release. */
    int last_serving;  /* Retain the last observation over a GUI reboot. */
    uint64_t reg_last_reset_total;/* last diag.reset_total recorded in the ledger */
} BootTraceRun;

#endif
