// Compile-gated native SDL2 GUI overlay for the DCT3 boot-trace frontend.
//
// This is a THIN, OPTIONAL overlay on tools/boot_trace.c — the SOLE native
// frontend. ALL boot/IO/harness/run-loop infrastructure stays in boot_trace.c;
// the GUI only mirrors the LCD framebuffer, renders a diag panel (and an
// optional caller-fed co-sim RF monitor), and injects keypad events using the
// EXISTING mad2 keypad idiom (kbd_norm_cols + irq_pending).
// It reimplements NOTHING from the core / mad2 / harness / models.
//
// Build modes:
//   DCT3_SDL undefined  -> every entry point is a static-inline NO-OP, so
//                          boot_trace.c compiles byte-identically with zero SDL
//                          dependency (the headless build/dct3_boot_trace).
//   DCT3_SDL defined    -> tools/gui_sdl.c provides the real implementations.
//
// The window stays alive (driven from boot_trace's post-loop wait) after a fault/
// halt so the crash/halt LCD + reason stay visible until the user closes it.

#ifndef DCT3_GUI_H
#define DCT3_GUI_H

#include <stddef.h>
#include <stdint.h>   // int16_t — gui_pcm_sink sample type

// Forward declarations — the real struct definitions come from the headers
// boot_trace.c already includes (mad2.h / model.h / dct3_core.h). gui_sdl.c
// includes those headers itself; here we only need the names for the prototypes.
struct Mad2;
struct Dct3Machine;
struct ARMCore;
struct ModelProfile;
struct GsmLinkWorker;

/*
 * Optional native co-sim observer boundary.  The RF panel and its observer
 * capture/FFT path are opt-in: set GUICOSIM=1.  With the knob omitted or 0,
 * the live-peer protocol boundary remains available while RF monitor work is
 * detached and the panel stays hidden.
 *
 * The GUI supplies bounded record buffers on entry, but the callback may
 * clear or replace the returned pointers and capacities.  A returned pointer
 * must identify `count` records that remain valid until the next snapshot
 * callback; the GUI copies at most its bounded batch into private storage
 * immediately.  A non-zero returned capacity must cover the count; zero is
 * an omitted capacity and the count remains authoritative.  The GUI never
 * retains a machine/RF pointer and never writes emulator state through this
 * interface. RX IQ records are paired complex samples; unpaired P27 reads
 * cross separately as gap records and never masquerade as complex samples.
 */
#define GUI_COSIM_ABI_VERSION       14u
#define GUI_COSIM_NUMBER_MAX        20u
#define GUI_COSIM_SMS_TEXT_MAX      160u
#define GUI_COSIM_STATE_NAME_MAX    31u
#define GUI_COSIM_REASON_NAME_MAX   47u
#define GUI_COSIM_PROGRESS_NAME_MAX 31u
#define GUI_COSIM_CLEAR_NAME_MAX    47u
#define GUI_COSIM_RX_BATCH_MAX      4096u
#define GUI_COSIM_RX_GAP_BATCH_MAX   256u
#define GUI_COSIM_TX_BATCH_MAX      32u
#define GUI_COSIM_TX_IQ_BATCH_MAX   4096u
/* These bit positions mirror CobbaRfSampleStatus, so a caller can preserve
 * source flags while pairing two component records. */
#define GUI_COSIM_RX_STATUS_PROVENANCE (1u << 0)
#define GUI_COSIM_RX_STATUS_FIFO     (1u << 1)
#define GUI_COSIM_RX_STATUS_CAPTURE  (1u << 2)
#define GUI_COSIM_RX_STATUS_ZERO     (1u << 3)
#define GUI_COSIM_RX_STATUS_RX_CLOSED (1u << 4)
#define GUI_COSIM_RX_STATUS_UNDERRUN (1u << 5)
#define GUI_COSIM_RX_STATUS_FIFO_DROP (1u << 6)
#define GUI_COSIM_RX_STATUS_GAP      (1u << 7)
#define GUI_COSIM_RX_STATUS_DIRECT   (1u << 8)

typedef enum GuiCosimRxSource {
    GUI_COSIM_RX_SOURCE_UNKNOWN = 0,
    GUI_COSIM_RX_SOURCE_FIFO = 1,
    GUI_COSIM_RX_SOURCE_CAPTURE = 2,
    GUI_COSIM_RX_SOURCE_DIRECT = 3
} GuiCosimRxSource;

typedef enum GuiCosimTxKind {
    GUI_COSIM_TX_KIND_UNKNOWN = 0,
    GUI_COSIM_TX_KIND_UPLINK_BURST = 1,
    GUI_COSIM_TX_KIND_RACH_BURST = 2
} GuiCosimTxKind;

typedef enum GuiCosimTxPayload {
    GUI_COSIM_TX_PAYLOAD_NONE = 0,
    GUI_COSIM_TX_PAYLOAD_PACKED_BITS = 1,
    GUI_COSIM_TX_PAYLOAD_RACH_BITS = 2
} GuiCosimTxPayload;

typedef enum GuiCosimAudioMode {
    GUI_COSIM_AUDIO_FISH = 0,
    GUI_COSIM_AUDIO_ECHO = 1
} GuiCosimAudioMode;

/* Caller-supplied protocol state.  The numeric fields are adapter-defined;
 * names are copied into the panel so the GUI does not need a backend header. */
typedef struct GuiCosimProtocolStatus {
    uint8_t state;
    uint8_t reason;
    uint8_t audio_mode;
    uint8_t request_pending;
    uint8_t protocol_complete;
    uint8_t physical_complete;
    uint8_t loopback_pending;
    uint8_t progress;
    uint8_t mt_call_clear_available;
    char state_name[GUI_COSIM_STATE_NAME_MAX + 1u];
    char reason_name[GUI_COSIM_REASON_NAME_MAX + 1u];
    char progress_name[GUI_COSIM_PROGRESS_NAME_MAX + 1u];
    char mt_call_clear_name[GUI_COSIM_CLEAR_NAME_MAX + 1u];
    char called_number[GUI_COSIM_NUMBER_MAX + 1u];
    char sms_sender[GUI_COSIM_NUMBER_MAX + 1u];
    char sms_recipient[GUI_COSIM_NUMBER_MAX + 1u];
} GuiCosimProtocolStatus;

typedef struct GuiCosimRxSample {
    uint64_t sequence;
    uint64_t source_qs;
    uint8_t source_qs_valid;
    uint32_t frame_fn;
    uint32_t frame_pos;
    uint32_t source_block;
    uint32_t capture_epoch;
    uint32_t capture_index;
    uint32_t fifo_dropped;
    uint32_t fifo_underruns;
    uint16_t arfcn;
    int16_t i;
    int16_t q;
    uint16_t status;
    uint8_t source;
    /* 1 for a pair identity sequence; 2 when sequence is the underlying
     * component sequence.  Zero follows the legacy paired-lane ('B') rule. */
    uint8_t sequence_step;
    char burst;
    char lane;
} GuiCosimRxSample;

/* One actual P27 read that could not be paired into IQ. Sequence is the
 * per-read observer ordinal; no source timestamp is implied. Providers that
 * supply typed gaps must use the same component ordinals for RX IQ (step 2,
 * or legacy step 0/lane B), never pair-identity numbering (step 1). */
typedef struct GuiCosimRxGap {
    uint64_t sequence;
    int16_t value;
    uint16_t status;
    uint8_t source;
    char lane;
} GuiCosimRxGap;

typedef struct GuiCosimTxEvent {
    uint64_t sequence;
    uint64_t start_qs;
    uint64_t end_qs;
    uint32_t frame_fn;
    uint32_t frame_pos;
    uint16_t arfcn;
    uint8_t timeslot;
    uint8_t lane;
    uint8_t kind;
    uint8_t payload;
    uint8_t timing_valid;
    uint8_t payload_valid;
    uint8_t bit_count;
    uint8_t channel_type;
    uint8_t ra;
} GuiCosimTxEvent;

typedef enum GuiCosimTxIqSource {
    GUI_COSIM_TX_IQ_SOURCE_UNKNOWN = 0,
    GUI_COSIM_TX_IQ_SOURCE_P27_RACH = 1,
    GUI_COSIM_TX_IQ_SOURCE_P39 = 2
} GuiCosimTxIqSource;

enum GuiCosimTxIqStatus {
    GUI_COSIM_TX_IQ_STATUS_ACTIVE = 1u << 0,
    GUI_COSIM_TX_IQ_STATUS_GUARD = 1u << 1
};

typedef struct GuiCosimTxIqSample {
    uint64_t sequence;
    uint64_t absolute_qs;
    uint64_t start_qs;
    uint64_t source_generation;
    uint32_t frame_fn;
    uint16_t arfcn;
    int16_t i;
    int16_t q;
    uint8_t timeslot;
    uint8_t lane;
    uint8_t source;
    uint8_t status;
} GuiCosimTxIqSample;

/* Frontend-only readout; no register value is used by RF or peer control. */
typedef struct GuiCosimDspStatus {
    uint16_t pc, xpc, sp, imr, ifr, ifr_known, st0, st1, pmst;
    uint8_t valid, idle;
} GuiCosimDspStatus;

typedef struct GuiCosimEventDspStatus {
    uint64_t next_wake, halt_rtc;
    uint16_t mdi_consumer, mdi_producer, short_event;
    uint16_t halt_short_word;
    uint8_t rom_version, mdi_posted, halted, halt_opcode, halt_length;
    uint8_t rom4_traffic_tx_power, rom4_traffic_tx_power_staged;
    uint8_t rom4_traffic_audio_enabled;
    char phase[24];
} GuiCosimEventDspStatus;

typedef struct GuiCosimSnapshot {
    uint32_t abi_version;
    uint64_t emulated_qs;
    uint32_t frame_fn;
    uint8_t timeslot;
    uint16_t arfcn;
    GuiCosimProtocolStatus protocol;
    GuiCosimDspStatus dsp;
    GuiCosimEventDspStatus event_dsp;
    uint8_t codec_mic_open;

    /* In/out record views.  Providers may preserve the GUI buffers or return
     * their own stable bounded arrays; see the lifetime contract above. */
    GuiCosimRxSample *rx_iq;
    size_t rx_iq_count;
    size_t rx_iq_capacity;
    const GuiCosimRxGap *rx_gaps;
    unsigned rx_gap_count;
    uint64_t rx_gap_dropped;
    uint64_t rx_received;
    uint64_t rx_pending;
    uint64_t rx_queue_dropped;
    uint64_t rx_source_gaps;
    uint64_t rx_source_edge_collapsed;
    uint64_t rx_pair_discontinuities;
    uint64_t rx_ring_dropped;
    uint64_t rx_fifo_dropped;
    uint64_t rx_underruns;
    uint64_t rx_closed;

    /* TX events describe submitted payloads.  TX IQ records describe the
     * exact P27/P39 samples consumed by the BTS receiver. */
    GuiCosimTxEvent *tx_events;
    size_t tx_event_count;
    size_t tx_event_capacity;
    uint64_t tx_dropped;

    GuiCosimTxIqSample *tx_iq;
    size_t tx_iq_count;
    size_t tx_iq_capacity;
    uint64_t tx_iq_received;
    uint64_t tx_iq_pending;
    uint64_t tx_iq_next_sequence;
    uint64_t tx_iq_ring_dropped;
    uint64_t tx_iq_active_samples;
    uint64_t tx_iq_guard_samples;
} GuiCosimSnapshot;

typedef enum GuiCosimActionCode {
    GUI_COSIM_ACTION_PANEL_SHOW = 1,
    GUI_COSIM_ACTION_PANEL_HIDE = 2,
    /* These two actions describe the general emulator pause level.  The RF
     * panel's visual freeze is local GUI state and emits no action. */
    GUI_COSIM_ACTION_PAUSE_INSPECT = 3,
    GUI_COSIM_ACTION_RESUME = 4,
    GUI_COSIM_ACTION_MONITOR_CLEAR = 5,
    GUI_COSIM_ACTION_CLEAR = GUI_COSIM_ACTION_MONITOR_CLEAR,
    GUI_COSIM_ACTION_MT_CALL_PAGE = 6,
    GUI_COSIM_ACTION_MT_CALL_CLEAR = 7,
    GUI_COSIM_ACTION_MT_SMS_SEND = 8,
    GUI_COSIM_ACTION_AUDIO_MODE = 9,
    GUI_COSIM_ACTION_SEND_SERVICE_SETTINGS = 10
} GuiCosimActionCode;

/* Fixed-size payload keeps the action boundary allocation-free and makes a
 * click safe to queue at the caller's emulation boundary.  SDL only emits
 * these records; the caller owns validation, queueing, and protocol state. */
typedef struct GuiCosimAction {
    GuiCosimActionCode code;
    GuiCosimAudioMode audio_mode;
    uint16_t sms_text_len;
    char called_number[GUI_COSIM_NUMBER_MAX + 1u];
    char sms_sender[GUI_COSIM_NUMBER_MAX + 1u];
    char sms_text[GUI_COSIM_SMS_TEXT_MAX + 1u];
} GuiCosimAction;

typedef int (*GuiCosimSnapshotFn)(void *opaque, GuiCosimSnapshot *out);
/* The action pointer is valid only during the callback.  A caller that needs
 * emulation-boundary delivery copies it into its own pending command queue. */
typedef void (*GuiCosimActionFn)(void *opaque, const GuiCosimAction *action);

typedef struct GuiCosimProvider {
    void *opaque;
    GuiCosimSnapshotFn snapshot;
    GuiCosimActionFn action;
} GuiCosimProvider;

/* Host presentation only. These levels and transport states never drive
 * handset, BTS or call progression, and are not part of a machine snapshot. */
typedef enum GuiInternetStatus {
    GUI_INTERNET_DISABLED = 0,
    GUI_INTERNET_OFFLINE,
    GUI_INTERNET_CONNECTING,
    GUI_INTERNET_AUTHENTICATING,
    GUI_INTERNET_REGISTERING,
    GUI_INTERNET_READY,
    GUI_INTERNET_CONFIG_ERROR
} GuiInternetStatus;

typedef enum GuiAudioOutput {
    GUI_AUDIO_HANDSET, GUI_AUDIO_HEADSET, GUI_AUDIO_HANDSFREE, GUI_AUDIO_STEREO
} GuiAudioOutput;

typedef struct GuiHostStatus {
    unsigned mic_peak, speaker_peak, external_peak, buzzer_peak, headphone_peak[2];
    uint8_t mic_enabled, speaker_enabled, mic_routed;
    GuiAudioOutput audio_output;
    GuiInternetStatus internet;
    char internet_extension[33]; /* authenticated relay assignment */
} GuiHostStatus;

// Per-frame input/control returned to the run loop. All fields are edge/level
// signals the loop acts on minimally (see boot_trace.c, DCT3_SDL-guarded block):
//   quit   — window closed / Esc: break the loop, then shut down.
//   paused — Space toggles; the loop spins on gui_frame() while paused.
//   reboot — R key, or a 30-second HOLD of the on-screen PWR button (our own hard
//            reset, distinct from the firmware's own power-off): the loop performs an
//            in-process warm reboot (reset core+mad2, re-run boot, keep flash) via
//            gui_reset(). Also honoured from the post-halt wait, so a 30s hold can
//            hard-reset a powered-off / frozen phone.
typedef struct {
    int quit;
    int paused;
    int reboot;
} GuiInput;

#ifdef DCT3_SDL

// Real overlay (tools/gui_sdl.c).
struct SimHost;
void     gui_sim_bind(struct SimHost *host);
int      gui_run_on_worker(int (*run)(int, char **), int argc, char **argv);
void     gui_init(const struct ModelProfile* prof, int music_board);
// Host-clock pacing reads only this MCU-owned guest timestamp.
void     gui_pace_frame(uint64_t guest_cycles);
GuiInput gui_frame(struct Dct3Machine* mach, struct ARMCore* cpu,
                   uint8_t* roller_phase, long long step, const char* halt_reason);
// Lightweight close-event probe for the emulator's busy path.  It pumps SDL
// events but only peeks for SDL_QUIT, leaving ordinary keypad/mouse events for
// gui_frame() so their emulated-time semantics stay unchanged.
int      gui_quit_pending(void);
// Reset per-boot overlay state (held keys, the boot power-hold one-shot, the PWR
// hold timer) so an in-process warm reboot starts clean. Called by boot_trace's
// run loop when it acts on gi.reboot.
void     gui_reset(void);
void     gui_buzzer_playback_attach(struct Mad2 *m);
void     gui_shutdown(void);
/* Install or replace the observer-only co-sim provider.  The provider is
 * copied by value; its opaque pointer remains owned by the caller.  Passing
 * NULL removes it and hides the optional RF panel. */
void     gui_cosim_set_provider(const GuiCosimProvider *provider);
void     gui_internet_status(GuiInternetStatus status);
void     gui_internet_extension(const char *extension);
void     gui_link_status_update(const struct GsmLinkWorker *worker, const char *requested);
// HAL PCM channel consumer: install as m->pcm_sink so the DSP codec earpiece
// samples (ch1) play out the host audio device opened in gui_init. ch0/other
// channels are ignored. Safe to call before the device opens (drops samples).
void     gui_pcm_sink(struct Mad2* m, int ch, int16_t sample);
void     gui_mu4_headphone_sample(void *opaque, uint64_t cycle, int16_t left, int16_t right);
void     gui_audio_set_observer(void (*observe)(struct Mad2*, int, int16_t));
#ifndef DCT3_RELEASE
int gui_timed_playback_available(int codec_capture_requested);
void gui_timed_playback_attach(struct Dct3Machine *mach);
void gui_timed_codec_sample(uint64_t cycle, uint32_t rate, int16_t sample);
void gui_timed_codec_frontier(uint64_t cycle);
#endif
// Host-observer classification for audio diagnostics.  The call adapter should
// mark only a verified AUDIO_LOOP/ACTIVE interval (1 on entry, 0 on exit);
// the GUI never infers activity from codec state or sample values.
void     gui_pcm_activity(int active);
// Optional SDL capture source (GUIMIC=1). Samples are resampled to the phone's
// codec rate before crossing the same EmuHost pcm_source seam used by fixtures.
int      gui_pcm_source_active(void);
int      gui_pcm_source(struct Mad2* m, int ch, uint64_t sample_cycle, int16_t* sample);
// Startup-cached nearby-speaker RF pickup level (0 disabled). The GUI owns
// environment parsing; the machine receives only this immutable value.
uint16_t gui_speaker_interference_strength(void);
// DIAGNOSTIC: if GUI_PCMTEST=<file> is set, play that raw codec-rate PCM capture
// through the consumption path with NO core running, and return 1 (caller exits).
// Returns 0 when GUI_PCMTEST is unset (normal boot). See gui_sdl.c.
int      gui_pcm_selftest(void);

#else

// NO-OP stubs: boot_trace.c compiles unchanged, no SDL linkage. The GUI=1 env
// path in boot_trace is itself DCT3_SDL-guarded, so these are never reached in
// the headless build — they exist only to keep the single source compiling.
static inline void gui_init(const struct ModelProfile* prof, int music_board) {
    (void)prof; (void)music_board;
}
static inline void gui_pace_frame(uint64_t guest_cycles) { (void)guest_cycles; }
static inline GuiInput gui_frame(struct Dct3Machine* mach, struct ARMCore* cpu,
                                 uint8_t* roller_phase, long long step,
                                 const char* halt_reason) {
    (void)mach; (void)cpu; (void)roller_phase; (void)step; (void)halt_reason;
    GuiInput gi = {0, 0, 0};
    return gi;
}
static inline int gui_quit_pending(void) { return 0; }
static inline void gui_reset(void) {}
static inline void gui_buzzer_playback_attach(struct Mad2 *m) { (void)m; }
static inline void gui_shutdown(void) {}
static inline void gui_cosim_set_provider(const GuiCosimProvider* provider) {
    (void)provider;
}
static inline void gui_internet_status(GuiInternetStatus status) { (void)status; }
static inline void gui_internet_extension(const char *extension) { (void)extension; }
static inline void gui_pcm_sink(struct Mad2* m, int ch, int16_t sample) {
    (void)m; (void)ch; (void)sample;
}
static inline void gui_pcm_activity(int active) { (void)active; }
static inline int gui_pcm_source_active(void) { return 0; }
static inline int gui_pcm_source(struct Mad2* m, int ch, uint64_t sample_cycle,
                                 int16_t* sample) {
    (void)m; (void)ch; (void)sample_cycle; (void)sample; return 0;
}
static inline int gui_pcm_selftest(void) { return 0; }
static inline uint16_t gui_speaker_interference_strength(void) { return 0u; }

#endif // DCT3_SDL

#endif // DCT3_GUI_H
