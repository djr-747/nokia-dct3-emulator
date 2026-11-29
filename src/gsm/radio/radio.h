#ifndef GSM_RADIO_RADIO_H
#define GSM_RADIO_RADIO_H
/* Radio-cluster state types (refactor Phase 9.11a): the owned RX RF
 * front-end, handset, and observer state plus the request/state records
 * exchanged on narrowed call tuples. Extracted from the mad2 RF header;
 * the whole-state CobbaRfState seam stays there. TX-owned state lives in
 * radio_tx.h (Phase 9B-10), included below. Protocol-data only: no
 * logging, no environment, no hardware access. */
#include <stdint.h>
#include "gsm/radio/clocks.h"
#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_rx_assignment.h"
#include "gsm/bts/gsm_bts_agch.h"
#include "gsm/bts/gsm_bts_rach.h"
#include "gsm/bts/gsm_bts_sdcch_dl.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/radio/radio_tx.h"
#include "gsm/radio/radio_rx.h"
#include "gsm/radio/gsm_radio_tch_audio_state.h"
#include "gsm/radio/radio_capture.h"
#include "gsm/radio/radio_requests.h"
#include "gsm/radio/radio_p1.h"
#include "gsm/radio/radio_contract.h"
#include "gsm/radio/radio_acquisition.h"
#include "gsm/radio/radio_timing_map.h"

typedef struct CobbaHandset CobbaHandset;


typedef struct CobbaRfBtsConfig {
    uint8_t  plmn[3];
    uint16_t lac;
    uint16_t cid;
    uint16_t arfcn;
    uint8_t  bsic;
    uint8_t  ccch_conf;
    uint8_t  bs_ag_blks_res;
    uint8_t  bs_pa_mfrms;
    uint8_t  t3212;
    uint8_t  att;
    uint8_t  cell_options;
    uint8_t  cell_sel_par[2];
    uint8_t  ncc_permitted;
    uint8_t  rach[3];
    /* Frozen AGCH allocation used by a successful RACH transaction.  The
     * valid bit makes the historical zero-initialized fixture resolve to the
     * one native allocation (TN1/S0/TSC5/ARFCN1); explicit values are accepted
     * only when they repeat that exact frozen tuple. */
    uint8_t  agch_assignment_valid;
    uint8_t  agch_tn;
    uint8_t  agch_subslot;
    uint8_t  agch_tsc;
    uint16_t agch_arfcn;
    /* Edge-blessed lab carrier (0 = none; 1..124 = BTS_ARFCN override).
     * The application edge stamps this when it builds the install config;
     * validation accepts the frozen TN/subslot/TSC riding this carrier.
     * Never read the environment here — the protocol package stays env-free
     * (see gsm_bts_parse_carrier_override). */
    int      lab_carrier_override;
} CobbaRfBtsConfig;








#define RF_MAX_CELLS 32
#define RF_FIFO_WORDS 64










enum { RF_UA_RES_NONE, RF_UA_RES_PENDING, RF_UA_RES_ASSIGNMENT,
       RF_UA_RES_SABM, RF_UA_RES_FN, RF_UA_RES_DEADLINE, RF_UA_RES_ACCEPTED };





















struct CobbaRadio {
    /* PLUSSA/CRFU receiver window opens 56 QS after TS0 origin; HAGAR opens
     * at zero. Projected from ModelProfile.rf_topology at machine setup. */
    uint8_t legacy_rf_rx_window;
    /* Off-channel dwells hear noise instead of the exact-zero floor.
     * Projected from ModelProfile.rf_offchannel_noise at machine setup. */
    uint8_t rf_offchannel_noise;
    CobbaRfTxScheduler scheduler;
    CobbaRfTxTargetState target;
    CobbaRfTxAirEvent air[COBBA_RF_TX_AIR_EVENTS];
    unsigned air_count;
    CobbaRfTxEmissionLedger emissions;
    CobbaRfTxLaneCollector lanes;
    CobbaRfTxTrafficControl traffic;
    CobbaRfTxLogicalBlock facch_overlap_collect;
    CobbaRfTxLogicalBlock facch_overlap_schedule;
    CobbaRfTxCandidateStamp candidate_stamp;
    CobbaRfTxLogicalBlock speech_collect;
    CobbaRfTxLogicalBlock speech_schedule;
    uint64_t speech_generation;
    GsmUlCollector ul; GsmUlBlock target_decoded[COBBA_RF_TX_RECORDS];
    int ul_initialized; uint8_t target_decoded_valid;
    CobbaRfFacchRxState facch_rx, target_facch_rx;
    CobbaRfFacchRxState facch_overlap_rx;
    CobbaRfFacchRxState sacch_rx;
    CobbaRfTxTargetStamp target_decoded_target[COBBA_RF_TX_RECORDS];
    CobbaRfTchFsRxGroup tch_fs_rx_previous, tch_fs_rx_current;
    GsmTchF96Rx tch_f96_rx;
    uint64_t tch_f96_anchor;
    uint64_t tch_f96_frame_end;
    uint32_t tch_f96_generation;
    uint8_t tch_f96_frame[GSM_TCH_F96_INFO_BITS];
    CobbaRfNativeChannel native_channel;
    CobbaRfNativeChannelExt native_channel_ext;
    GsmBtsRxAssignment rx_assignment;
    CobbaRfTchFill tchfill;
    GsmRadioTchAudioState tch_audio;
    int16_t sacch_wave[4][336][2];
    int sacch_wave_valid;
    uint32_t sacch_wave_fn;
    unsigned sacch_wave_epoch;
    unsigned sacch_wave_kind;
    uint32_t sacch_wave_generation;
    int16_t agch_wave[4][RF_GMSK_WAVE_QS / 2u][2];
    int16_t agch_history_wave[4][RF_GMSK_WAVE_QS / 2u][2];
    int agch_wave_valid;
    int agch_history_valid;
    uint32_t agch_history_fn;
    unsigned agch_history_epoch;
    int16_t ua_wave[4][336][2];
    int16_t ua_history_wave[4][336][2];
    int ua_wave_valid;
    int ua_history_valid;
    uint32_t ua_history_fn;
    uint64_t ua_history_start_qs;
    uint64_t ua_history_end_qs;
    unsigned ua_history_epoch;
    unsigned ua_history_generation;
    unsigned ua_history_native_epoch;
    int16_t lu_wave[4][336][2];
    int16_t lu_history_wave[4][336][2];
    int lu_wave_valid;
    int lu_history_valid;
    uint32_t lu_history_fn;
    uint64_t lu_history_start_qs;
    uint64_t lu_history_end_qs;
    unsigned lu_history_epoch;
    unsigned lu_history_generation;
    unsigned lu_history_native_epoch;
    unsigned lu_trace_burst_mask;
    int16_t release_wave[4][336][2];
    int16_t release_history_wave[4][336][2];
    int release_wave_valid;
    int release_history_valid;
    uint32_t release_history_fn;
    uint64_t release_history_start_qs;
    uint64_t release_history_end_qs;
    unsigned release_history_epoch;
    unsigned release_history_generation;
    unsigned release_history_native_epoch;
    unsigned release_trace_burst_mask;
    int16_t disc_wave[4][336][2];
    int16_t disc_history_wave[4][336][2];
    int disc_wave_valid;
    int disc_history_valid;
    uint32_t disc_history_fn;
    uint64_t disc_history_start_qs;
    uint64_t disc_history_end_qs;
    unsigned disc_history_epoch;
    unsigned disc_history_generation;
    unsigned disc_history_native_epoch;
    unsigned disc_trace_burst_mask;
    int16_t page_wave[4][336][2];
    int page_wave_valid;
    int16_t page_history_wave[4][336][2];
    int page_history_valid;
    uint32_t page_history_fn;
    unsigned page_history_epoch;
    unsigned page_trace_burst_mask;
    int16_t ccch_wave[4][336][2];
    int16_t ccch_fs_wave[4][336][2];
    int16_t dummy_wave[4][336][2];
    unsigned dummy_epoch;
    int16_t assigned_idle_wave[4][336][2];
    uint64_t assigned_idle_cipher_frame;
    uint32_t assigned_idle_cipher_generation;
    unsigned assigned_idle_epoch;
    unsigned assigned_idle_tsc;
    int ccch_ready;
    /* TX trace/callback observer block lives in the per-machine observer
     * context (Phase 9.6s: CobbaObserverState tx_trace/tx_callback/
     * tx_first_callback); snapshotted scalar entries re-home in place,
     * the cfg pair moves unserialized. */
    /* Uplink observer staging + synth provenance live in the per-machine
     * observer context (Phase 9.6u: CobbaObserverState ul_observer pair
     * plus synth_provenance); snapshotted entries re-home in place. */
    /* P1 UL queue + stream + generation + capture block phase live in the
     * nested radio runtime (Phase 9.6l); V-list entries re-home in place,
     * the transient generation moves unserialized. */
    CobbaRfP1UlQueue p1_ul_queue;
    CobbaRfP1Stream p1_stream;
    uint64_t p1_generation;
    CobbaRfCaptureBlockPhase capture_block_phase;
    /* RACH/AGCH/UA trace switches, UA vector ledger, RACH prev-service
     * stamp, FIFO/P1 trace budgets, and bounded diagnostic trace rings
     * live in the per-machine observer context (Phase 9.6t:
     * CobbaObserverState); all transient, never serialized. */
    /* Functional acquisition state lives in the nested acquisition runtime
     * (Phase 9.6r: CobbaRadioAcquisition), persisted in the whole RF snapshot. */
    CobbaRadioAcquisition acquisition;
    /* Last SCH timing basis; survives acquisition-only retunes. */
    CobbaRfTimingMap timing_map;
    /* External-SCH provenance is an opt-in observer living in the per-machine
     * observer context (Phase 9.6r: CobbaObserverState.schprov_*);
     * transient, never serialized. */
    /* Capture pipeline control + P04 image buffer (Phase 9.6q); front-end
     * completion facts owned by this radio and preserved in RF snapshots. */
    int capture_release_anchor;
    int release_anchor_enabled;
    uint64_t capture_first_air_qs;
    int capture_first_air_valid;
    int capture_streaming;
    uint32_t capture_anchor_epoch;
    unsigned sch_sweep_n;
    uint32_t nreads, fn, bcch_fn, interval_reads, sync_advance, forced_fcch;
    /* Structured hold (...:struct_at): after struct_at tone reads, emit the
     * faithful GSM 51-multiframe TS0 schedule in read-clock terms (genuine
     * live-cell TS0 codewords; FCCH frames are burst+guard, SCH/BCCH frames
     * carry tone fill outside TS0, C/I frames render the scheduled baseline).
     * forced_reads counts held samples; forced_fn0 = air FN (%51==0)
     * latched on entry. */
    uint32_t forced_struct, forced_reads, forced_fn0;
    int bcch_fn_valid;
    uint16_t capture[RF_CAPTURE_WORDS];
    uint64_t capture_src_qs[RF_CAPTURE_WORDS];
    uint32_t capture_src_fn[RF_CAPTURE_WORDS];
    uint32_t capture_src_pos[RF_CAPTURE_WORDS];
    char capture_src_burst[RF_CAPTURE_WORDS];
    char capture_src_lane[RF_CAPTURE_WORDS];
    unsigned capture_count, capture_cursor;
    int capture_valid, capture_active;
    uint32_t capture_epoch, capture_block_generation;
    uint32_t capture_setup_arm_generation;
    /* Logical frame of the published finite image (the latch's frame
     * variable), unlike the lead-shifted per-word src tags. */
    uint64_t capture_frame;
    int capture_setup_pending, capture_token_valid;
    uint32_t capture_token_config_epoch, capture_token_assignment_generation;
    uint32_t capture_token_native_config_epoch;
    uint16_t capture_token_arfcn;
    uint8_t capture_token_channel_type, capture_token_bsic, capture_token_tn;
    uint8_t capture_token_subslot, capture_token_tsc;
    int capture_assigned_slot_carried;
    uint32_t capture_epoch_counter;
    /* Last image admitted to readout in this owner lifetime. Validity is
     * explicit; reset clears it and snapshots restore it with the image. */
    uint64_t capture_armed_air_qs;
    uint32_t capture_armed_epoch;
    uint8_t capture_armed_valid;
    /* Coast frontier: armed_epoch at the last valid->invalid flip. While
     * invalid with no newer arm, the latch coasts the previous slot's
     * origin; any DSP readout (paging/SI/resume) ends the coast. */
    uint32_t capture_coast_armed_epoch;
    CobbaRfCaptureImage capture_previous;
    int capture_pipeline_on;
    int capture_pipeline_swapped;
    int capture_replay;
    uint32_t last_sched_pos;
    char last_burst;
    /* Native cell environment: power-up presence, enable, and the
     * ARFCN/dBm scan table the channel selection reads (Phase 9.7f);
     * transient, never serialized. */
    int init, on, ncells;
    uint16_t cell_arfcn[RF_MAX_CELLS];
    int cell_dbm[RF_MAX_CELLS];
    /* Set when the cell table came from an explicit host list rather than
     * the installed-carrier default; transient, never serialized. */
    int cells_explicit;
};


struct CobbaHandset {
    uint16_t fifo[RF_FIFO_WORDS];
    /* Effective receiver channel used when each generated FIFO word was
     * produced; 0xFFFF means the source channel is unknown. */
    uint16_t fifo_src_arfcn[RF_FIFO_WORDS];
    uint64_t fifo_src_qs[RF_FIFO_WORDS];
    uint32_t fifo_src_fn[RF_FIFO_WORDS];
    uint32_t fifo_src_pos[RF_FIFO_WORDS];
    uint32_t fifo_src_block[RF_FIFO_WORDS];
    uint32_t fifo_src_capture_epoch[RF_FIFO_WORDS];
    uint32_t fifo_src_capture_index[RF_FIFO_WORDS];
    uint8_t fifo_src_from_capture[RF_FIFO_WORDS];
    /* Set only for buffered replay entries whose samples were already fed
     * to FCCH acquisition while hidden from P27. */
    uint8_t fifo_fcch_already_observed[RF_FIFO_WORDS];
    char fifo_src_burst[RF_FIFO_WORDS];
    char fifo_src_lane[RF_FIFO_WORDS];
    /* Explicit diagnostic input origin, independent of physical air/capture
     * coordinates. A zero provider identifies the ordinary hardware path. */
    uint32_t fifo_diagnostic_provider[RF_FIFO_WORDS];
    uint32_t fifo_diagnostic_window[RF_FIFO_WORDS];
    uint64_t fifo_diagnostic_offset[RF_FIFO_WORDS];
    unsigned fifo_head, fifo_count;
    uint32_t fifo_dropped, fifo_underruns;
    int fifo_clocked;
    int rx_enabled;
    int last_sample_from_fifo, last_sample_empty;
    int last_sample_prov_valid;
    uint64_t last_sample_src_qs;
    uint32_t last_sample_src_fn, last_sample_src_pos, last_sample_src_block;
    uint32_t last_sample_capture_epoch, last_sample_capture_index;
    int last_sample_from_capture;
    char last_sample_src_burst, last_sample_src_lane;
    unsigned last_sample_prov_index;
    uint32_t fifo_block_generation;
    /* Synthesizer tap: the ARFCN the RF PLL was last programmed to
     * (0xFFFF = never). `synthtap` (DSP54_RF_CHTAP=synth) makes it
     * authoritative; OFF (default) the bridge's cell tap still supplies
     * the channel. Plus carrier/assign policy knobs, the CHFORCE override,
     * synth event counters, and the capture setup swap image (Phase 9.7b);
     * transient, never serialized. */
    uint16_t synth_arfcn;
    /* Generic physical ADC amplitude gain. Zero valid flag preserves the
     * legacy unity path; programming never rewrites already queued words. */
    uint32_t rx_gain_q15;
    uint8_t rx_gain_valid;
    int synthtap;
    int synth_discriminator;
    int continuous_carrier;
    int no_sdcch_assign;
    unsigned sdcch_release_delay_frames;
    unsigned no_sdcch_suppressed;
    int chforce;
    unsigned nsynth, nsynthlog;
    CobbaRfCaptureImage capture_swap;
    int capture_shifted_drain;
    /* Sample-path configuration, parsed once in rf_lazy() (Phase 9.7c).
     * The sample path must not read process environment: libc walks are
     * both expensive and a timing Heisenbug under a bounded trace.
     * Transient, never serialized. */
    unsigned ctsi_sch_edge_qs;
    int noise_force;
    int sch_burst_q_set, sch_burst_q;
    int wavephase_set, wavephase, c1legacy_presync;
    int xcchmap_on, schsample_on;
    int force_si_valid, force_si;
    int schdc_i_set, schdc_q_set, schdc_i, schdc_q;
    int synclen, syncadv_set, syncadv;
    int schlead_set, schlead, bcchlead_set, bcchlead;
    int schleadstep_set, schleadstep, bcchleadstep_set, bcchleadstep;
    /* Serve-path source state: whether the FIFO-serve source was seeded
     * (Phase 9.7d); transient, never serialized. */
    int source_seeded;
};

struct CobbaObserverState {
    int schprov_on;
    unsigned schprov_max;
    unsigned schprov_n;
    unsigned schprov_corr_n;
    int schprov_last_valid;
    uint32_t schprov_last_encoded_fn;
    uint32_t schprov_last_decoded_fn;
    uint64_t schprov_last_air_qs;
    uint64_t schprov_last_master_qs;
    uint32_t schprov_last_lock_fn;
    uint64_t schprov_last_lock_read;
    /* TX trace/callback observer block (Phase 9.6s, quarantined from
     * CobbaRadio). Scalar entries are snapshotted (V-list re-homes in
     * place); the cfg pair is transient. */
    int tx_trace_init;
    int tx_trace_on;
    unsigned tx_trace_left;
    uint64_t tx_trace_seq;
    int tx_callback_seen;
    int tx_callback_reported;
    uint16_t tx_first_callback_addr;
    unsigned tx_first_callback_stage;
    uint64_t tx_first_callback_generation;
    RfTxTraceCfg tx_trace_cfg;
    int tx_trace_cfg_valid;
    /* RACH/AGCH/UA trace switches (Phase 9.6t, quarantined from CobbaRadio); transient, never serialized. */
    int rach_trace_on;
    unsigned rach_trace_left;
    int agch_trace_on;
    unsigned agch_trace_left;
    unsigned agch_trace_burst_mask;
    int ua_trace_on;
    unsigned ua_trace_left;
    unsigned ua_trace_burst_mask;
    /* UA vector ledger, RACH prev-service stamp, FIFO trace ring, and P1 stream trace budget (Phase 9.6t; quarantined from CobbaRadio, transient, never serialized). */
    uint32_t ua_vector_hash;
    unsigned ua_vector_words;
    unsigned ua_vector_windows;
    unsigned ua_vector_max_windows;
    uint64_t ua_vector_first_qs;
    uint64_t ua_vector_last_qs;
    uint32_t ua_vector_first_fn, ua_vector_first_pos;
    unsigned ua_vector_desc;
    int ua_vector_valid, ua_vector_misaligned;
    int ua_vectortrace_on;
    int ua_vector_armed;
    uint32_t ua_vector_token;
    uint32_t ua_vector_expected_hash;
    unsigned ua_vector_block_count, ua_vector_block_words;
    uint32_t ua_vector_block_generation;
    uint64_t ua_vector_block_first_qs;
    uint64_t ua_vector_block_last_qs;
    uint32_t ua_vector_block_fn, ua_vector_block_pos;
    char ua_vector_block_burst, ua_vector_block_lane;
    unsigned ua_vector_no_data, ua_vector_underrun;
    uint64_t rach_prev_service_s;
    int rach_prev_service_valid;
    unsigned fifo_trace_left, fifo_trace_total, fifo_trace_frame;
    unsigned fifo_trace_index;
    unsigned p1_stream_trace_left;
    /* Bounded FIFO-cursor, per-block serve-discriminator, and re-entry trace rings (Phase 9.6t; quarantined from CobbaRadio, transient, never serialized). */
    int fifocursortrace_on, fifocursortrace_full;
    unsigned fifocursortrace_n;
    int servetrace_on;
    uint32_t servetrace_lo, servetrace_hi;
    unsigned servetrace_n;
    int reentrytrace_on;
    uint32_t reentrytrace_lo[2], reentrytrace_hi[2];
    unsigned reentrytrace_n;
    /* Uplink observer staging and synth provenance (Phase 9.6u, quarantined from CobbaRadio); snapshotted entries re-home in place. */
    int ul_observer_pending;
    GsmUlBlock ul_observer_block;
    CobbaRfSynthProvenance synth_provenance;
    /* Capture-dump range, CCCH fill overrides, release/capture/FS test hooks, and source-contiguous gate (Phase 9.7d); env-parsed diagnostic injection, transient, never serialized. */
    const char *capdump_range;
    int capdump_any;
    uint32_t capdump_hi;
    uint32_t capdump_lo;
    unsigned ccch_fillbyte;
    unsigned ccch_fillfsbyte;
    int ccch_pos_shift;
    int norelease_test;
    int nocap_fs;
    int fill_fs;
    int source_contig_on;
    // Observer trace-window configuration (Phase 9.7d, relocated from CobbaRfState); transient, never serialized.
    CobbaRfObserverCfg observer_cfg;
    /* FIFO trace/provenance switches and FCCH-pair trace (Phase 9.7a); env-parsed diagnostic gates, transient, never serialized. */
    int fifotrace_on;
    int fifoprov_on, fifoprov_mode2, fifoprov_xcch, fifoprov_armed;
    int fcchpairtrace_on;
    /* Amplitude overrides (-1 off), sample source select (-1 noise source), deterministic transport stimulus, BCCH gate, and last UA outcome (Phase 9.7f); diagnostic injection, transient, never serialized. */
    int noise_dbm, fs_dbm, raw_amp, burst_amp;
    int tone_step;
    int transport_pattern;
    int transport_bcch;
    unsigned ua_result_reason;
};

#endif
