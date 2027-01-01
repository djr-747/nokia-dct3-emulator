#ifndef DCT3_DSP_BOOT_RADIO_H
#define DCT3_DSP_BOOT_RADIO_H

#include <stdbool.h>
#include <stdint.h>
#include "dsp/c54x/dsp54_bridge_timed_output.h"
#include "dsp/c54x/dsp54_rf_synth.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_ul.h"
#include "gsm/radio/gsm_radio_fcch_detector.h"
#include "gsm/radio/gsm_radio_tx_wave.h"
#include "gsm/radio/radio_api.h"
#include "machine/dsp_boot_mdi.h"
#include "machine/dsp_boot_rom4_candidate.h"
#include "machine/dsp_boot_rom4_scan_state.h"
#include "machine/dsp_boot_rom4_sch.h"

enum {
    DSP_BOOT_CBCH_LOGICAL = 0xa0u, DSP_BOOT_CBCH_TN = 3u, ROM4_CBCH = 2u,
    DSP_BOOT_RX_WORDS = 32,
    DSP_BOOT_SCH_CAPTURE_WORDS = 30 * DSP_BOOT_RX_WORDS,
    DSP_BOOT_ROM6_SCH_WORDS = 31 * DSP_BOOT_RX_WORDS,
    DSP_BOOT_ROM6_RSSI_FILTER_WORDS = 12 * (DSP_BOOT_RX_WORDS / 2),
    DSP_BOOT_BCCH_CAPTURE_WORDS = 26 * DSP_BOOT_RX_WORDS,
    DSP_BOOT_TCH_CAPTURE_WORDS = 20 * DSP_BOOT_RX_WORDS,
    DSP_BOOT_TCH_CAPTURE_LEAD_QS = 8,
    DSP_BOOT_TCH_CAPTURE_PREFIX = DSP_BOOT_RX_WORDS,
    DSP_BOOT_BCCH_BYTES = 23,
    DSP_BOOT_SWEEP_REPORT_ENTRIES = 40,
    DSP_BOOT_SWEEP_REPORT_BYTES = 2 + 4 * DSP_BOOT_SWEEP_REPORT_ENTRIES,
    DSP_BOOT_ROM6_SWEEP_CHANNELS = 548
};

typedef enum DspBootRadioOp {
    DSP_BOOT_RADIO_IDLE,
    DSP_BOOT_RADIO_OPEN,
    DSP_BOOT_RADIO_BLOCK,
    DSP_BOOT_RADIO_POWER_BLOCK,
    DSP_BOOT_RADIO_ROM4_MANUAL_BLOCK,
    DSP_BOOT_RADIO_ROM4_CANDIDATE_BLOCK,
    DSP_BOOT_RADIO_ROM4_NEIGHBOUR_SCH_BLOCK,
    DSP_BOOT_RADIO_ROM4_NEIGHBOUR_SCH_UNMODELED,
    DSP_BOOT_RADIO_ROM4_NEIGHBOUR_BCCH_BLOCK,
    DSP_BOOT_RADIO_ROM4_NEIGHBOUR_BCCH_UNMODELED,
    DSP_BOOT_RADIO_ROM6_POWER_BLOCK,
    DSP_BOOT_RADIO_FCCH_BLOCK,
    DSP_BOOT_RADIO_SCH_BLOCK,
    DSP_BOOT_RADIO_BCCH_BLOCK,
    DSP_BOOT_RADIO_RSSI_BLOCK,
    DSP_BOOT_RADIO_SETTLE_GAIN,
    DSP_BOOT_RADIO_CLOSE,
    DSP_BOOT_RADIO_SYNTH,
    DSP_BOOT_RADIO_P27_TX,
    DSP_BOOT_RADIO_TX_SLOT_END,
    DSP_BOOT_RADIO_CHANNEL_CONFIGURE,
    DSP_BOOT_RADIO_SDCCH_REQUEST,
    DSP_BOOT_RADIO_SACCH_REQUEST,
    DSP_BOOT_RADIO_XCCH_TX,
    DSP_BOOT_RADIO_TRAFFIC_XCCH_TX,
    DSP_BOOT_RADIO_ROM4_CAPTURE_SETUP,
    DSP_BOOT_RADIO_TRAFFIC_ARM,
    DSP_BOOT_RADIO_ROM4_TRAFFIC_BLOCK,
    DSP_BOOT_RADIO_ROM4_POST_SWEEP_BLOCK,
} DspBootRadioOp;

typedef enum DspBootSpeechBlock {
    DSP_BOOT_SPEECH_NONE,
    DSP_BOOT_SPEECH_ERASURE,
    DSP_BOOT_SPEECH_FRAME,
} DspBootSpeechBlock;

typedef struct DspBootRadioAction {
    uint64_t rtc;
    DspBootRadioOp op;
    DspRadioRxEffect effect;
    CobbaRfNativeChannelConfig dedicated;
    uint16_t capture_port4;
    bool rom4_capture_handoff;
    bool rom4_sch_lock;
    uint64_t traffic_channel_event_rtc;
    uint64_t tx_request_rtc;
    uint64_t tx_report_rtc;
    uint16_t tx_words[GSM_RADIO_TX_P27_WORDS];
    CobbaRfTxTiming xcch_timing;
    uint64_t xcch_generation;
    CobbaRfTxCandidateStamp xcch_stamp;
    uint32_t mode3_frame;
    uint16_t mode3_word;
    uint8_t mode3_window;
    uint32_t traffic_frame;
    uint16_t traffic_sample_offset;
    uint8_t traffic_lane;
    uint8_t traffic_steal_mask;
    uint8_t traffic_speech_tx;
    uint8_t traffic_f96_tx;
    uint8_t xcch_lanes[4][114];
    uint8_t csd_channel;
    uint8_t csd_missing;
    uint8_t csd_steal_mask;
    int8_t csd_soft[114];
    DspBootSpeechBlock speech_block;
    uint8_t speech[GSM_TCH_FS_CODEC_BYTES];
} DspBootRadioAction;

typedef struct DspBootFcchMetric {
    int16_t history[16];
    uint32_t terms[DSP_BOOT_FCCH_METRIC_BLOCKS][3];
    uint32_t sum[3];
    int16_t previous_i;
    int16_t previous_q;
    uint8_t head;
} DspBootFcchMetric;

typedef struct DspBootFcch {
    GsmRadioFcchDetector detector;
    GsmRadioFcchObservation observation;
    GsmRadioFcchObservation refinement;
    DspBootFcchMetric metric;
    uint64_t pending_qs;
    uint64_t peak_qs;
    uint64_t reference_qs;
    uint64_t search_qs;
    int16_t pending_i;
    uint16_t channel;
    uint16_t peak_score;
    uint8_t has_pending_i;
    uint8_t confirmed;
    uint8_t pilot_blocks;
    uint8_t refine_frames;
    uint8_t refine_windows;
    uint8_t refined;
} DspBootFcch;

typedef struct DspBootSch {
    uint64_t burst_qs;
    uint32_t local_frame;
    int16_t samples[DSP_BOOT_ROM6_SCH_WORDS];
    uint32_t frame;
    uint16_t count;
    uint16_t confidence_q15;
    uint8_t mdi_data[BOOT_MDI_SCH_DATA_SIZE];
    uint8_t bsic;
    uint8_t valid;
    uint8_t pending;
    uint8_t attempts;
} DspBootSch;

typedef struct DspBootBcch {
    uint64_t frame_rtc;
    uint32_t frame;
    int16_t samples[DSP_BOOT_BCCH_CAPTURE_WORDS];
    int8_t lanes[4][114];
    uint16_t count;
    uint16_t bit_errors;
    uint8_t data[DSP_BOOT_BCCH_BYTES];
    uint8_t bsic;
    uint8_t tsc;
    uint8_t logical;
    uint8_t lane;
    uint8_t lane_mask;
    uint8_t pending;
    uint8_t broadcast; /* 0 for logical, 1 for BCCH, ROM4_CBCH for the auxiliary slot */
} DspBootBcch;

typedef struct DspBootRom4NeighbourBcch {
    DspBootBcch block;
    uint64_t deadline;
    uint16_t arfcn;
    uint16_t timing;
    uint8_t phase;
    uint8_t incomplete;
    uint8_t resident_equalizer;
} DspBootRom4NeighbourBcch;

typedef struct DspBootServingRssi {
    DspBootRom4Power power;
    uint64_t report_rtc;
    int32_t sum;
    uint16_t observations;
    uint8_t blocks;
    uint8_t invalid;
    uint8_t pending;
    uint8_t level;
} DspBootServingRssi;

typedef struct DspBootRach {
    uint64_t arm_rtc;
    uint64_t request_rtc;
    uint64_t release_rtc;
    uint64_t slot_end_rtc;
    uint32_t frame;
    uint32_t report_frame;
    uint8_t ra;
    uint8_t armed_ra;
    uint8_t bsic;
    uint8_t report_pending;
} DspBootRach;

typedef struct DspBootRom6Hunt {
    GsmRadioFcchDetector detector;
    uint64_t pending_qs;
    uint64_t found_qs;
    uint16_t channel;
    uint16_t blocks;
    int16_t pending_i;
    uint8_t has_pending_i;
    uint8_t incomplete;
    uint8_t armed;
    uint8_t report_pending;
} DspBootRom6Hunt;

typedef struct DspBootRom6Serving {
    uint64_t frame_rtc;
    uint64_t report_rtc;
    uint64_t power_sum;
    uint64_t last_power_sum;
    int64_t probe_power;
    int32_t level_sum;
    int32_t last_level_sum;
    int32_t probe_dc[2];
    int16_t history[16];
    int16_t filtered[DSP_BOOT_ROM6_RSSI_FILTER_WORDS];
    uint32_t frame;
    uint16_t valid_blocks;
    uint16_t last_blocks;
    uint8_t windows;
    uint8_t last_windows;
    uint8_t observations;
    uint8_t last_observations;
    uint8_t blocks;
    uint8_t valid;
    uint8_t gain;
    uint8_t incomplete;
    uint8_t last_incomplete;
    uint8_t report_pending;
    uint8_t level;
} DspBootRom6Serving;

typedef struct DspBootRom6Follow {
    uint64_t origin_rtc;
    uint64_t found_qs[2];
    uint64_t last_qs;
    uint64_t fcch_multiframe_qs;
    uint64_t sch_compare_rtc;
    DspBootSch sch;
    DspBootBcch bcch;
    DspBootRom6Serving rssi;
    uint32_t manual_report_frame;
    uint16_t valid_blocks[2];
    uint8_t window;
    uint8_t transfer;
    uint8_t started;
    uint8_t incomplete;
    uint8_t sch_posted;
    uint8_t first_idle_page;
    uint8_t manual_serving;
    uint8_t manual_first_lane;
} DspBootRom6Follow;

typedef struct DspBootRom6Sweep {
    uint64_t frame_rtc;
    uint64_t manual_deadline;
    int64_t power;
    int16_t history[16];
    int32_t dc[2];
    int64_t gain_probe_power;
    int32_t channel_level_sum[DSP_BOOT_ROM6_SWEEP_CHANNELS];
    uint16_t index;
    uint8_t pass;
    uint8_t blocks;
    uint8_t samples;
    uint8_t gain;
    uint8_t phase;
    uint8_t incomplete;
    uint8_t report_count;
    uint8_t report_ready;
    uint8_t mode; /* Automatic and manual retain their saved values 0 and 1. */
    uint8_t manual_open;
} DspBootRom6Sweep;

typedef struct DspBootRom6Candidates {
    DspBootRom6Hunt hunt;
    uint64_t deadline;
    uint64_t open_rtc;
    uint32_t frame;
    uint32_t attempts;
    uint16_t channels[BOOT_MDI_ROM6_CANDIDATES];
    uint8_t cursor;
    uint8_t completion_pending;
    uint8_t phase;
} DspBootRom6Candidates;

typedef struct DspBootSdcchTx {
    uint64_t requested_frame_rtc;
    uint64_t deadline_rtc;
    uint64_t generation;
    uint8_t block[BOOT_MDI_XCCH_SIZE];
    uint8_t edge;
} DspBootSdcchTx;

typedef struct DspBootRom4BcchSetup {
    uint64_t deadline;
    uint8_t enabled;
} DspBootRom4BcchSetup;

typedef struct DspBootFacchRx {
    uint64_t frame_rtc;
    uint64_t report_rtc;
    uint32_t report_frame;
    int16_t samples[DSP_BOOT_TCH_CAPTURE_WORDS];
    int8_t lanes[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS];
    uint16_t words;
    uint8_t phase;
    uint8_t next_lane;
    uint8_t steal[GSM_FACCH_BURSTS];
    uint8_t invalid;
    uint8_t pending;
    uint8_t report[BOOT_MDI_XCCH_SIZE];
    uint8_t seen;
} DspBootFacchRx;

/* Resident CCCH status starts with a 90-frame budget at one check per two frames. */
enum { DSP_BOOT_ROM6_CCCH_QUALITY_MAX = 90 / 2 };

typedef struct DspBootRadio {
    uint64_t frame_origin;
    uint64_t rx_deadline;
    uint64_t window_close;
    uint64_t rom4_clock_rtc;
    uint32_t rom4_clock_frame;
    uint8_t rom6_ccch_quality;
    uint8_t rom6_status_gain;
    uint8_t paging_block; /* non-combined CCCH block, zero before setup */
    uint8_t paging_phase; /* multiframe index within the paging cycle */
    Dsp54RfCounter counter;
    Dsp54BridgeTimedOutput output;
    Dsp54Rom6SynthState synth;
    DspBootRom6Hunt rom6_hunt;
    DspBootRom6Follow rom6_follow;
    DspBootRach rom6_rach;
    CobbaRfNativeChannelConfig rom6_grant;
    uint8_t rom6_timing_advance;
    uint16_t cbch_arfcn; /* auxiliary receive channel from MDI 04, zero when disabled */
    Dsp54Rom6RxProfile rom6_profile;
    uint64_t rom6_sdcch_request_rtc;
    DspBootSdcchTx rom6_sdcch_tx;
    uint64_t rom6_sacch_request_rtc;
    DspBootSdcchTx rom6_sacch_tx;
    uint64_t rom6_xcch_generation;
    uint64_t rom6_release_rtc;
    uint64_t rom6_idle_entry_rtc;
    union {
        DspBootRom6Sweep rom6_sweep;
        int32_t rom4_dual_level_sum[DSP_BOOT_ROM4_GSM900_CHANNELS + 374];
    };
    DspBootRom6Candidates rom6_candidates;
    DspBootRom4Power rom4_power;
    DspBootRom4ManualSweep rom4_manual;
    DspBootRom4Candidates rom4_candidates;
    DspBootFcch rom4_fcch;
    DspBootSch rom4_sch;
    DspBootBcch rom4_bcch;
    DspBootServingRssi rom4_rssi;
    DspBootRach rom4_rach;
    CobbaRfNativeChannelConfig rom4_grant;
    uint64_t rom4_sdcch_request_rtc;
    DspBootSdcchTx rom4_sdcch_tx;
    int16_t rom4_channel_sum[DSP_BOOT_ROM4_GSM900_CHANNELS];
    uint16_t samples[DSP_BOOT_RX_WORDS];
    uint16_t frames;
    uint16_t rom4_measured_blocks;
    uint8_t open;
    uint8_t anchored;
    uint8_t started;
    uint8_t command;
    uint8_t rom6_window;
    uint8_t rom4_phase;
    uint8_t rom4_channels;
    uint8_t rom4_passes;
    uint8_t rom4_report_flags;
    uint8_t rom4_serving_mode;
    uint8_t cipher_active;
    uint8_t cipher_key[8];
    DspBootRom4NeighbourSch rom4_neighbour_sch;
    DspBootRom4NeighbourBcch rom4_neighbour_bcch;
    DspBootRom4BcchSetup rom4_bcch_setup;
    DspBootSdcchTx facch_tx;
    DspBootFacchRx facch_rx;
    DspBootSdcchTx facch_next;
} DspBootRadio;

/* ROM6 full-rate speech uses the resident traffic compare lattice. */
static inline bool dsp_boot_rom6_speech_traffic(const DspBootRadio *radio)
{
    return radio->rom6_follow.bcch.frame_rtc &&
           radio->rom6_grant.channel_type == 1u &&
           (radio->rom6_follow.bcch.logical & 0xf8u) == 0xc0u;
}

uint64_t dsp_boot_rom6_traffic_mdi_tick(const DspBootRadio *radio, uint64_t ready);

enum { DSP_BOOT_ROM4_NEIGHBOUR_BCCH_REPORT_BYTES = 10 + DSP_BOOT_BCCH_BYTES };

bool dsp_boot_rom4_neighbour_bcch_start(DspBootRadio *radio, uint64_t rtc,
                                       const DspBootRom4NeighbourRequest *request);
DspBootRadioAction dsp_boot_rom4_neighbour_bcch_advance(DspBootRadio *radio, uint64_t rtc);
void dsp_boot_rom4_neighbour_bcch_samples(DspBootRadio *radio, const uint16_t *samples);
bool dsp_boot_rom4_neighbour_bcch_valid(const DspBootRadio *radio, unsigned version);
bool dsp_boot_rom4_neighbour_bcch_report(const DspBootRadio *radio, uint8_t *report);
void dsp_boot_radio_rom4_traffic_samples(DspBootRadio *radio, const uint16_t *samples);
uint64_t dsp_boot_radio_speech_start(const DspBootRadio *radio, unsigned version, uint64_t rtc);
DspBootRadioAction dsp_boot_radio_speech_edge(const DspBootRadio *radio, unsigned version,
                                             uint64_t *deadline, uint8_t edge);
static inline uint64_t dsp_boot_radio_speech_due(uint64_t stage, uint64_t wave)
{
    return stage && (!wave || stage < wave) ? stage : wave;
}
DspBootRadioAction dsp_boot_radio_speech_advance(const DspBootRadio *radio, unsigned version,
                                                uint64_t *stage, uint64_t *wave, uint8_t *edge);
void dsp_boot_radio_cipher_uplink(const DspBootRadio *radio, unsigned version,
                                  uint64_t frame_rtc, uint8_t bits[GSM_UL_LANE_BITS]);
void dsp_boot_rom4_neighbour_bcch_posted(DspBootRadio *radio);

bool dsp_boot_radio_rom4_idle(const DspBootRadio *radio);
void dsp_boot_radio_rom4_bcch_setup(DspBootRadio *radio, uint64_t rtc, bool enabled);
bool dsp_boot_radio_rom4_manual_start(DspBootRadio *radio, uint64_t rtc, bool dcs);
void dsp_boot_radio_rom4_manual_samples(DspBootRadio *radio,
                                        const uint16_t samples[DSP_BOOT_RX_WORDS]);
bool dsp_boot_radio_rom4_manual_report(const DspBootRadio *radio,
                                       uint8_t report[DSP_BOOT_SWEEP_REPORT_BYTES]);
void dsp_boot_radio_rom4_manual_posted(DspBootRadio *radio);
void dsp_boot_radio_rom4_candidate_samples(DspBootRadio *radio, uint64_t rtc,
                                            const uint16_t samples[DSP_BOOT_RX_WORDS]);

void dsp_boot_radio_init(DspBootRadio *radio);
void dsp_boot_radio_hold(DspBootRadio *radio);
void dsp_boot_radio_rom6_stop(DspBootRadio *radio);
void dsp_boot_radio_anchor(DspBootRadio *radio, uint64_t now);
/* The ROM4 GSM900 sweep handles both a full scan and mode 0x10 with an
 * empty carrier list, retaining the request's report flags. */
void dsp_boot_radio_start(DspBootRadio *radio, unsigned version,
                          const DspBootSearch *search, uint64_t now);
uint16_t dsp_boot_radio_rom4_probe_report(const DspBootRadio *radio);
void dsp_boot_radio_rom4_probe_posted(DspBootRadio *radio, uint64_t rtc);
bool dsp_boot_radio_rom4_probe_notify(const DspBootRadio *radio);
void dsp_boot_radio_rom4_end_search(DspBootRadio *radio);
bool dsp_boot_radio_rom4_stop(DspBootRadio *radio, const DspBootSearch *replacement,
                              uint64_t now, DspBootRadioAction *action);
bool dsp_boot_radio_rom4_probe_active(const DspBootRadio *radio);
bool dsp_boot_radio_rom4_probe_busy(const DspBootRadio *radio);
uint64_t dsp_boot_radio_next(const DspBootRadio *radio);
DspBootRadioAction dsp_boot_radio_advance(DspBootRadio *radio, unsigned version,
                                         uint64_t now, const DspBootRfCalibration *rf,
                                         bool plussa_rx);
void dsp_boot_radio_accept_samples(DspBootRadio *radio, unsigned version,
                                   const uint16_t samples[DSP_BOOT_RX_WORDS]);
bool dsp_boot_radio_rom4_report_ready(const DspBootRadio *radio);
void dsp_boot_radio_rom4_report(const DspBootRadio *radio,
                                uint8_t report[DSP_BOOT_SWEEP_REPORT_BYTES]);
void dsp_boot_radio_rom4_report_posted(DspBootRadio *radio, uint64_t now);
bool dsp_boot_radio_rom4_selected(DspBootRadio *radio, const DspBootSearch *search,
                                  uint64_t now);
void dsp_boot_radio_fcch_samples(DspBootRadio *radio, uint64_t rtc,
                                 const uint16_t samples[DSP_BOOT_RX_WORDS],
                                 bool first_is_q);
void dsp_boot_radio_rom6_hunt_samples(DspBootRadio *radio, uint64_t rtc,
                                      const uint16_t samples[DSP_BOOT_RX_WORDS],
                                      bool first_is_q);
bool dsp_boot_radio_rom6_start_sweep(DspBootRadio *radio, uint64_t now, DspBootRom6SweepMode request);
void dsp_boot_radio_rom6_stop_serving_sweep(DspBootRadio *radio);
bool dsp_boot_radio_rom6_follow_after_failure(DspBootRadio *radio,
                                             const DspBootSearch *search, uint64_t now);
bool dsp_boot_radio_rom6_stop_exhausted_search(DspBootRadio *radio);
void dsp_boot_radio_rom6_power_samples(DspBootRadio *radio,
                                       const uint16_t samples[DSP_BOOT_RX_WORDS]);
enum { DSP_BOOT_ROM6_SWEEP_PAGE_COMMAND = 0x4b };
void dsp_boot_radio_rom6_sweep_page(DspBootRadio *radio, uint8_t operand, uint64_t now);
bool dsp_boot_radio_rom6_sweep_report(const DspBootRadio *radio, uint16_t command,
                                     uint8_t report[DSP_BOOT_SWEEP_REPORT_BYTES]);
void dsp_boot_radio_rom6_sweep_report_posted(DspBootRadio *radio, unsigned page);
bool dsp_boot_radio_rom6_set_candidates(DspBootRadio *radio, uint64_t now,
                                        const uint16_t channels[BOOT_MDI_ROM6_CANDIDATES]);
bool dsp_boot_radio_rom6_candidate_report(const DspBootRadio *radio, uint8_t report[10]);
void dsp_boot_radio_rom6_candidate_report_posted(DspBootRadio *radio);
void dsp_boot_radio_sch_samples(DspBootRadio *radio, uint64_t rtc,
                                const uint16_t samples[DSP_BOOT_RX_WORDS]);
void dsp_boot_radio_rom6_sch_samples(DspBootRadio *radio, uint64_t rtc,
                                     const uint16_t samples[DSP_BOOT_RX_WORDS]);
bool dsp_boot_radio_rom6_bcch_start(DspBootRadio *radio,
                                    const DspBootChannelConfig *config, uint64_t rtc);
bool dsp_boot_radio_rom6_ccch_probe(DspBootRadio *radio,
                                    const DspBootChannelConfig *config, uint64_t rtc,
                                    uint64_t *retry_rtc);
bool dsp_boot_radio_rom6_ccch_prepare(DspBootRadio *radio,
                                      const DspBootChannelConfig *config);
bool dsp_boot_radio_rom6_ccch_start(DspBootRadio *radio,
                                    const DspBootChannelConfig *config, uint64_t rtc,
                                    uint64_t *retry_rtc);
uint64_t dsp_boot_radio_rom6_next_idle_frame(const DspBootRadio *radio, uint64_t rtc);
bool dsp_boot_radio_rom6_access_ready(const DspBootRadio *radio);
bool dsp_boot_radio_rom6_access(DspBootRadio *radio, const DspBootAccess *access, uint64_t rtc);
bool dsp_boot_radio_rom6_sdcch_start(DspBootRadio *radio,
                                    const DspBootChannelConfig *config, uint64_t rtc);
bool dsp_boot_radio_rom6_traffic_start(DspBootRadio *radio,
                                      const DspBootChannelConfig *config, uint64_t rtc);
bool dsp_boot_radio_rom6_release(DspBootRadio *radio,
                                 const DspBootChannelConfig *config, uint64_t rtc);
bool dsp_boot_radio_cbch_refresh(DspBootRadio *radio, const DspBootCbchSetup *setup,
                                 unsigned version, uint64_t rtc);
bool dsp_boot_radio_rom6_idle_prepare(DspBootRadio *radio,
                                     const DspBootChannelConfig *config, uint64_t rtc);
void dsp_boot_radio_rom6_xcch_posted(DspBootRadio *radio);
void dsp_boot_radio_rom6_serving_samples(DspBootRadio *radio,
                                         const uint16_t samples[DSP_BOOT_RX_WORDS]);
void dsp_boot_radio_rom4_sch_posted(DspBootRadio *radio, uint64_t rtc);
bool dsp_boot_radio_rom4_channel_start(DspBootRadio *radio,
                                       const DspBootChannelConfig *config, uint64_t rtc);
bool dsp_boot_radio_rom4_access(DspBootRadio *radio, const DspBootAccess *access,
                                uint64_t rtc);
bool dsp_boot_radio_queue_xcch(DspBootRadio *radio, unsigned version, uint8_t logical,
                               const uint8_t block[BOOT_MDI_XCCH_SIZE], uint64_t rtc);
void dsp_boot_radio_bcch_samples(DspBootRadio *radio,
                                 const uint16_t samples[DSP_BOOT_RX_WORDS], bool plussa_rx);
void dsp_boot_radio_rom4_bcch_posted(DspBootRadio *radio, uint64_t rtc);
void dsp_boot_radio_rssi_samples(DspBootRadio *radio,
                                 const uint16_t samples[DSP_BOOT_RX_WORDS]);
bool dsp_boot_radio_valid(const DspBootRadio *radio, unsigned version);

#endif
