/* The native runner has one active handset. HAL audio callbacks receive
 * the handset and sample, with no separate host context. Keep their
 * counters and file buffers here, outside the machine snapshot. */
#include "boot_trace_pcm.h"
#include "boot_trace_run.h"
#include "gsm_live_peer_pcm.h"
#include "gui.h"
#include "host/audio.h"
#include "host/pcm_input.h"
#include "host/pcm_loopback.h"
#include "host/tch_audio_fixture.h"
#include "machine/dsp_domain.h"
#include "gsm/radio/gsm_radio_tch_audio.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static long g_pcmsink_n[2];
static int  g_pcmsink_pk;
static uint64_t g_pcmsink_nonzero[2];
static uint32_t g_pcmsink_hash[2];
static BootTracePcmWindow window;
static bool window_active;

static void pcmsink_count(Mad2* m, int ch, int16_t sample) {
    (void)m;
    if (ch == 0 || ch == 1) {
        uint16_t bits = (uint16_t)sample;
        if (!g_pcmsink_hash[ch]) g_pcmsink_hash[ch] = 2166136261u;
        g_pcmsink_n[ch]++;
        if (sample) ++g_pcmsink_nonzero[ch];
        g_pcmsink_hash[ch] ^= (uint8_t)bits;
        g_pcmsink_hash[ch] *= 16777619u;
        g_pcmsink_hash[ch] ^= (uint8_t)(bits >> 8);
        g_pcmsink_hash[ch] *= 16777619u;
    }
    if (ch == 1) {
        int a = sample < 0 ? -sample : sample;
        if (a > g_pcmsink_pk) g_pcmsink_pk = a;
        if (window_active) {
            if (!window.hash)
                window.hash = 2166136261u;
            ++window.samples;
            if (sample) ++window.nonzero;
            if (a > window.peak) window.peak = a;
            window.hash ^= (uint8_t)(uint16_t)sample;
            window.hash *= 16777619u;
            window.hash ^= (uint8_t)((uint16_t)sample >> 8);
            window.hash *= 16777619u;
        }
    }
}

void boot_trace_pcm_clear_window(void)
{
    window = (BootTracePcmWindow){0};
    window_active = false;
}

void boot_trace_pcm_start_window(void)
{
    window = (BootTracePcmWindow){ .hash = 2166136261u };
    window_active = true;
}

BootTracePcmWindow boot_trace_pcm_stop_window(void)
{
    window_active = false;
    return window;
}

BootTracePcmWindow boot_trace_pcm_window(void)
{
    return window;
}

enum {
    PCMIN_FIXTURE_VERSION = 2,
    PCMIN_FIXTURE_PREFIX = 1536,
    PCMIN_FIXTURE_TONE = 1792,
    PCMIN_FIXTURE_SUFFIX = 192,
    PCMIN_FIXTURE_PRBS_AMPLITUDE = 3000,
};
static struct {
    PcmLoopback tone;
    uint16_t prbs;
    uint64_t sample_index;
    uint64_t gate_denials;
    uint64_t underflows;
    uint64_t nonzero;
    uint64_t first_cycle;
    uint64_t last_cycle;
    uint32_t hash;
    int enabled;
    int bound;
} g_pcmin_fixture;

static struct {
    PcmInputAdapter adapter;
    int16_t *storage;
    size_t input_samples;
    uint64_t gate_denials;
    uint64_t start_rtc;
    uint64_t first_rtc;
    uint64_t last_rtc;
    uint32_t source_rate_hz;
    int enabled;
    int bound;
    int local;
    int timeline;
} g_pcmin_file;

static struct {
    uint64_t decoded;
    uint64_t returned;
    uint64_t return_failed;
    uint64_t non_silence;
    uint64_t first_source_generation;
    uint64_t last_source_generation;
    uint64_t first_return_sequence;
    uint64_t first_return_cycle;
    uint64_t first_return_output_sample;
    uint32_t first_burst_fn;
    uint32_t last_burst_fn;
    uint32_t codec_hash;
    uint64_t bit_errors;
    uint64_t tail_errors;
    uint64_t crc_errors;
} g_a1_tch;
static int g_a1_return_enabled = 1;

static uint32_t pcmin_fixture_hash_sample(uint32_t hash, int16_t sample)
{
    uint16_t value = (uint16_t)sample;
    hash ^= (uint8_t)value;
    hash *= 16777619u;
    hash ^= (uint8_t)(value >> 8);
    hash *= 16777619u;
    return hash;
}

static int pcmin_fixture_source(Mad2* m, int ch, uint64_t sample_cycle,
                                int16_t* sample)
{
    const uint64_t total = PCMIN_FIXTURE_PREFIX + PCMIN_FIXTURE_TONE +
                           PCMIN_FIXTURE_SUFFIX;
    int16_t value = 0;

    if (!m || ch != 1 || !sample || !g_pcmin_fixture.enabled)
        return 0;
    if (!gsm_live_peer_pcm_bts_tch_ready(m)) {
        ++g_pcmin_fixture.gate_denials;
        return 0;
    }
    if (g_pcmin_fixture.sample_index >= total) {
        ++g_pcmin_fixture.underflows;
        return 0;
    }
    if (g_pcmin_fixture.sample_index >= PCMIN_FIXTURE_PREFIX &&
        g_pcmin_fixture.sample_index <
            PCMIN_FIXTURE_PREFIX + PCMIN_FIXTURE_TONE) {
        if (!pcm_loopback_next(&g_pcmin_fixture.tone, &value, 1u,
                               1, 1, 1, NULL)) {
            ++g_pcmin_fixture.underflows;
            return 0;
        }
        /* A stationary sine is a poor speech-path discriminator: NSE-1's
         * native GSM-FR VAD correctly sends it through DTX/SID handling.
         * Add a deterministic wide-band component so the finite fixture
         * exercises ordinary speech frames while retaining the 440 Hz line
         * for spectral/latency measurements.  This remains a physical codec
         * sample; no encoded bits or DSP state are supplied by the host. */
        {
            uint16_t feedback = (uint16_t)((g_pcmin_fixture.prbs ^
                                            (g_pcmin_fixture.prbs >> 2) ^
                                            (g_pcmin_fixture.prbs >> 3) ^
                                            (g_pcmin_fixture.prbs >> 5)) & 1u);
            int32_t mixed;
            g_pcmin_fixture.prbs =
                (uint16_t)((g_pcmin_fixture.prbs >> 1) | (feedback << 15));
            mixed = (int32_t)value +
                    ((g_pcmin_fixture.prbs & 1u) ?
                         PCMIN_FIXTURE_PRBS_AMPLITUDE :
                        -PCMIN_FIXTURE_PRBS_AMPLITUDE);
            if (mixed > INT16_MAX) mixed = INT16_MAX;
            if (mixed < INT16_MIN) mixed = INT16_MIN;
            value = (int16_t)mixed;
        }
    }
    *sample = value;
    if (!g_pcmin_fixture.sample_index)
        g_pcmin_fixture.first_cycle = sample_cycle;
    g_pcmin_fixture.last_cycle = sample_cycle;
    if (value)
        ++g_pcmin_fixture.nonzero;
    g_pcmin_fixture.hash =
        pcmin_fixture_hash_sample(g_pcmin_fixture.hash, value);
    ++g_pcmin_fixture.sample_index;
    return 1;
}

static int pcmin_fixture_init(void)
{
    PcmLoopbackConfig config;

    memset(&g_pcmin_fixture, 0, sizeof g_pcmin_fixture);
    memset(&config, 0, sizeof config);
    config.sample_rate_hz = DCT3_CODEC_HZ;
    config.tone_hz = 440u;
    config.amplitude = 12000;
    config.frame_samples = 1u;
    config.source = PCM_LOOPBACK_SOURCE_TONE;
    config.enabled = 1u;
    if (!pcm_loopback_configure(&g_pcmin_fixture.tone, &config))
        return 0;
    g_pcmin_fixture.prbs = 0xace1u;
    g_pcmin_fixture.hash = 2166136261u;
    g_pcmin_fixture.enabled = 1;
    g_a1_tch.codec_hash = 2166136261u;
    return 1;
}

static int pcmin_file_next(uint64_t rtc, int16_t *sample)
{
    const uint64_t period = GSM_MCU_HZ / DCT3_CODEC_HZ;
    const int available = g_pcmin_file.timeline
        ? pcm_input_recording_sample(&g_pcmin_file.adapter,
                                     rtc / period - g_pcmin_file.start_rtc / period, sample)
        : pcm_input_next(&g_pcmin_file.adapter, sample);
    if (!available)
        return 0;
    if (!g_pcmin_file.first_rtc)
        g_pcmin_file.first_rtc = rtc;
    g_pcmin_file.last_rtc = rtc;
    return 1;
}

static int pcmin_file_source(Mad2 *m, int ch, uint64_t sample_cycle,
                             int16_t *sample)
{
    if (!m || ch != 1 || !sample || !g_pcmin_file.enabled)
        return 0;
    if (sample_cycle < g_pcmin_file.start_rtc)
        return DCT3_PCM_SOURCE_ABSENT;
    if (!gsm_live_peer_pcm_bts_tch_ready(m)) {
        ++g_pcmin_file.gate_denials;
        return 0;
    }
    return pcmin_file_next(sample_cycle, sample);
}

/* The call fixture follows the traffic assignment. Local file replay
 * supplies the analog input whenever the codec clocks an ADC frame. */
static int pcmin_file_pull_source(Mad2 *m, int ch, uint64_t sample_cycle,
                                  int16_t *sample)
{
    if (!m || ch != 1 || !sample || !g_pcmin_file.enabled ||
        sample_cycle < g_pcmin_file.start_rtc ||
        (!g_pcmin_file.local && !gsm_live_peer_pcm_bts_tch_ready(m)))
        return DCT3_PCM_SOURCE_ABSENT;
    return pcmin_file_next(sample_cycle, sample);
}

static int pcmin_file_bind_init(void)
{
    return g_pcmin_file.enabled;
}

static int pcmin_file_init(const BootTraceConfig *cfg, const char *path)
{
    FILE *file;
    long bytes;
    size_t samples;
    uint32_t source_rate = 48000u;
    const char *rate_env = cfg->dsp54_pcmin_rate;
    const char *start_env = cfg->dsp54_pcmin_start_rtc;
    const char *timeline_env = cfg->dsp54_pcmin_timeline;
    const int timeline = timeline_env && atoi(timeline_env) != 0;
    uint64_t start_rtc = 0;

    if (!path || !*path)
        return 0;
    if (rate_env && *rate_env)
        source_rate = (uint32_t)strtoul(rate_env, NULL, 0);
    if (timeline && source_rate != DCT3_CODEC_HZ) {
        provenance_err("[pcmin-file] DSP54_PCMIN_TIMELINE requires 8 kHz input\n");
        return 0;
    }
    if (start_env) {
        char *end;
        errno = 0;
        start_rtc = strtoull(start_env, &end, 0);
        if (!isdigit((unsigned char)start_env[0]) || *end || errno == ERANGE) {
            provenance_err("[pcmin-file] DSP54_PCMIN_START_RTC requires a guest clock value\n");
            return 0;
        }
    }
    file = fopen(path, "rb");
    if (!file) {
        provenance_err("[pcmin-file] cannot open %s: %s\n",
                path, strerror(errno));
        return 0;
    }
    if (fseek(file, 0, SEEK_END) != 0 || (bytes = ftell(file)) < 0 ||
        fseek(file, 0, SEEK_SET) != 0 || !bytes || (bytes & 1L)) {
        provenance_err("[pcmin-file] invalid raw S16LE file %s\n", path);
        fclose(file);
        return 0;
    }
    samples = (size_t)bytes / sizeof(int16_t);
    /* Bound a malformed/accidental input before allocating harness memory.
     * At 48 kHz this still admits more than five minutes of mono capture. */
    if (samples > 16000000u) {
        provenance_err("[pcmin-file] input too large: %zu samples\n", samples);
        fclose(file);
        return 0;
    }
    memset(&g_pcmin_file, 0, sizeof g_pcmin_file);
    g_pcmin_file.storage = calloc(samples + 4u, sizeof *g_pcmin_file.storage);
    if (!g_pcmin_file.storage ||
        fread(g_pcmin_file.storage + 4u, sizeof *g_pcmin_file.storage,
              samples, file) != samples) {
        provenance_err("[pcmin-file] cannot read %s\n", path);
        fclose(file);
        free(g_pcmin_file.storage);
        memset(&g_pcmin_file, 0, sizeof g_pcmin_file);
        return 0;
    }
    fclose(file);
    if (!pcm_input_configure(&g_pcmin_file.adapter,
                             g_pcmin_file.storage, samples + 4u,
                             source_rate, DCT3_CODEC_HZ, 0u) ||
        pcm_input_push(&g_pcmin_file.adapter,
                       g_pcmin_file.storage + 4u, samples) != samples) {
        provenance_err("[pcmin-file] resampler configuration failed\n");
        free(g_pcmin_file.storage);
        memset(&g_pcmin_file, 0, sizeof g_pcmin_file);
        return 0;
    }
    g_pcmin_file.input_samples = samples;
    g_pcmin_file.source_rate_hz = source_rate;
    g_pcmin_file.timeline = timeline;
    g_pcmin_file.start_rtc = start_rtc;
    g_pcmin_file.enabled = 1;
    const char *local = cfg->dsp54_pcmin_local;
    g_pcmin_file.local = local && atoi(local) != 0;
    g_a1_tch.codec_hash = 2166136261u;
    provenance_err("[pcmin-file] ready path=%s input=%zu rate=%u target=%u "
                   "format=S16LE-mono finite=1 start_rtc=%llu timeline=%d\n",
            path, samples, source_rate, DCT3_CODEC_HZ, (unsigned long long)start_rtc, timeline);
    return 1;
}

/* BTS-driven test fixtures follow the physical speech assignment. Native
 * microphone input uses the codec frame clock independently of the radio. */
void boot_trace_pcm_sync(Mad2 *machine, uint64_t rtc_mono)
{
    /* LB4: this sync runs once per DSP tick, but its outcome can only
     * change when an enable/bound flag or any PCM readiness field
     * changes. (The installed source needs no signature entry: only
     * this sync installs/clears it, always together with a bound
     * flag.) When the full signature is unchanged, every source sync
     * below is provably a no-op (bound+ready, or disabled+unbound),
     * so skip the calls. Any change re-runs the full sync once. */
    {
        static const Mad2 *sig_machine;
        static uint32_t sig_generation, sig_config_epoch;
        static uint32_t sig_bts_generation, sig_bts_epoch;
        static int sig_file_bound, sig_fixture_bound;
        static int sig_file_en, sig_fixture_en;
        static int sig_valid, sig_locked, sig_on, sig_bts_locked;
        static int sig_frozen, sig_valid_cache;
        static uint64_t sig_source_seq, sig_transaction_seq;
        static uint16_t sig_arfcn;
        static int sig_config_frozen, sig_channel_type, sig_tn;
        static int sig_subslot, sig_tsc, sig_bsic;
        const Dct3Machine *owner = machine_from_mad2(machine);
        const GsmBtsRxAssignment *asg = &owner->cobba_rf.radio.rx_assignment;
        if (sig_valid_cache && sig_machine == machine &&
            sig_generation == asg->generation &&
            sig_config_epoch == asg->config_epoch &&
            sig_bts_generation == owner->cobba_rf.bts.assignment_generation &&
            sig_bts_epoch == owner->cobba_rf.bts.epoch &&
            sig_file_bound == g_pcmin_file.bound &&
            sig_fixture_bound == g_pcmin_fixture.bound &&
            sig_file_en == g_pcmin_file.enabled &&
            sig_fixture_en == g_pcmin_fixture.enabled &&
            sig_valid == (asg->valid != 0) &&
            sig_locked == (asg->locked != 0) &&
            sig_config_frozen == (asg->config_frozen != 0) &&
            sig_channel_type == (int)asg->channel_type &&
            sig_source_seq == asg->source_seq &&
            sig_transaction_seq == asg->transaction_seq &&
            sig_tn == (int)asg->tn && sig_subslot == (int)asg->subslot &&
            sig_tsc == (int)asg->tsc && sig_arfcn == asg->arfcn &&
            sig_bsic == (int)asg->bsic &&
            sig_on == (owner->cobba_rf.bts_on != 0) &&
            sig_bts_locked == (owner->cobba_rf.bts_locked != 0) &&
            sig_frozen == (owner->cobba_rf.bts.frozen != 0))
            return;
        sig_machine = machine;
        sig_generation = asg->generation;
        sig_config_epoch = asg->config_epoch;
        sig_bts_generation = owner->cobba_rf.bts.assignment_generation;
        sig_bts_epoch = owner->cobba_rf.bts.epoch;
        sig_file_bound = g_pcmin_file.bound;
        sig_fixture_bound = g_pcmin_fixture.bound;
        sig_file_en = g_pcmin_file.enabled;
        sig_fixture_en = g_pcmin_fixture.enabled;
        sig_valid = asg->valid != 0;
        sig_locked = asg->locked != 0;
        sig_config_frozen = asg->config_frozen != 0;
        sig_channel_type = (int)asg->channel_type;
        sig_source_seq = asg->source_seq;
        sig_transaction_seq = asg->transaction_seq;
        sig_tn = (int)asg->tn;
        sig_subslot = (int)asg->subslot;
        sig_tsc = (int)asg->tsc;
        sig_arfcn = asg->arfcn;
        sig_bsic = (int)asg->bsic;
        sig_on = owner->cobba_rf.bts_on != 0;
        sig_bts_locked = owner->cobba_rf.bts_locked != 0;
        sig_frozen = owner->cobba_rf.bts.frozen != 0;
        sig_valid_cache = 1;
    }
    /* LB1: a disabled source with nothing bound is a no-op in the
     * sync (its only disabled-path effect is unbinding); skip the
     * call entirely on this per-tick path. */
    if (g_pcmin_file.enabled || g_pcmin_file.bound)
        gsm_live_peer_pcm_sync_named_at(
            machine, g_pcmin_file.enabled, &g_pcmin_file.bound,
            pcmin_file_bind_init, pcmin_file_source, "pcmin-file", rtc_mono);
    if (g_pcmin_fixture.enabled || g_pcmin_fixture.bound)
        gsm_live_peer_pcm_sync_named_at(
            machine, g_pcmin_fixture.enabled, &g_pcmin_fixture.bound,
            pcmin_fixture_init, pcmin_fixture_source, "pcmin-fixture", rtc_mono);
}

static void a1_tch_frame_consume(Mad2 *m,
                                 const GsmBtsTchFsUlFrame *frame)
{
    if (!frame)
        return;
    if (!g_a1_tch.codec_hash)
        g_a1_tch.codec_hash = 2166136261u;
    if (!g_a1_tch.decoded) {
        g_a1_tch.first_source_generation = frame->source_generation;
        g_a1_tch.first_burst_fn = frame->burst_fn[0];
    }
    ++g_a1_tch.decoded;
    g_a1_tch.last_source_generation = frame->source_generation;
    g_a1_tch.last_burst_fn = frame->burst_fn[GSM_TCH_FS_BURSTS - 1u];
    g_a1_tch.bit_errors += frame->decode.bit_errors;
    g_a1_tch.tail_errors += frame->decode.tail_errors;
    g_a1_tch.crc_errors += frame->decode.crc_errors;
    if (memcmp(frame->codec, gsm_tch_fs_silence_frame,
               sizeof frame->codec) != 0)
        ++g_a1_tch.non_silence;
    for (unsigned i = 0; i < sizeof frame->codec; ++i) {
        g_a1_tch.codec_hash ^= frame->codec[i];
        g_a1_tch.codec_hash *= 16777619u;
    }

    /* The observer ring is the sole dequeue owner.  A live-peer echo may
     * therefore receive this already-dequeued, RF-decoded GSM-FR frame here;
     * the TCH filler only re-encodes these exact codec bytes and never drains
     * the ring a second time. */
    if (m) {
        Dct3Machine *machine = machine_from_mad2(m);
        uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
        uint32_t group;

        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(machine ? &(machine->cobba_rf) : NULL);
        if (machine && gsm_radio_tch_audio_echo_accept(
                &machine->cobba_rf.radio, frame, codec, &group) &&
            cobba_rf_tchfill_set_codec_frame(
                &cobba_owner2, codec, frame->tsc))
            gsm_radio_tch_audio_mark_group(&machine->cobba_rf.radio, group);
    }

    /* The deterministic fixture's controlled return stays entirely in the
     * radio codec domain: BTS-decoded GSM-FR parameters are channel-coded
     * again and presented by the existing physical DL TCH bearer. */
    if (g_pcmin_fixture.enabled && g_pcmin_fixture.bound &&
        g_a1_return_enabled) {
        CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(machine_from_mad2(m)->cobba_rf));
        if (cobba_rf_tchfill_set_codec_frame(&cobba_owner, frame->codec, frame->tsc)) {
            if (!g_a1_tch.returned) {
                g_a1_tch.first_return_sequence = frame->seq;
                g_a1_tch.first_return_cycle = m ? m->rtc_mono : 0u;
                g_a1_tch.first_return_output_sample =
                    (uint64_t)g_pcmsink_n[1];
            }
            ++g_a1_tch.returned;
        } else {
            ++g_a1_tch.return_failed;
        }
    }
}

static void boot_trace_codec_pcm_consume(void *opaque, Dct3Machine *mach,
                                        uint64_t sample_cycle,
                                        uint32_t sample_rate_hz,
                                        int16_t sample)
{
    BootTraceRun *run = opaque;
    if (mach && run && run->audio_sink)
        emu_audio_mix_codec_frame(&mach->mad2, sample_cycle, sample_rate_hz, sample);
}

void boot_trace_pcm_attach(BootTraceRun *run)
{
    dsp_domain_set_codec_pcm_consumer(&run->h.mach, boot_trace_codec_pcm_consume, run);
}

void boot_trace_drain_tch_pending(Dct3Machine *mach)
{
    GsmBtsTchFsUlFrame frame;
    unsigned budget = 16u;
    while (budget-- && cobba_rf_tx_ul_take_tch_fs(&mach->cobba_rf.bts, &frame) > 0)
        a1_tch_frame_consume(&mach->mad2, &frame);
}

static void boot_trace_pcm_after_tick(void *opaque, Dct3Machine *mach,
                                       uint64_t rtc, uint64_t steps)
{
    (void)opaque; (void)steps;
    boot_trace_pcm_sync(&mach->mad2, rtc);
}

/* Called after GUI/snapshot/reset setup, before issuing any new ticks. */
int boot_trace_pcm_bind_domain(BootTraceRun *run, bool main_service)
{
    if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SERVICE_CONFIGURATION) != 0) return 0;
    const int native = run->h.mach.dsp_composition == DSP_COMPOSITION_C54X;
    const DspOps *dsp = machine_active_dsp(&run->h.mach);
    const int event_backend = !native && dsp && dsp->inspect_event;
    const int codec_backend = native || event_backend;
    const int gui_mic = gui_pcm_source_active();
    const int local_file = codec_backend && g_pcmin_file.enabled && g_pcmin_file.local;
    const int local_mic = codec_backend && gui_mic && !g_pcmin_file.enabled && !g_pcmin_fixture.enabled;
    run->pcm_input_active = (g_pcmin_file.enabled && !local_file && !event_backend) ||
        g_pcmin_fixture.enabled;
    /* The other main-thread scenarios keep their original drain order. */
    run->pcm_input_domain_owned = native && !g_pcmin_fixture.enabled && !main_service;
    if (!codec_backend) return 1;
    Mad2 *m = &run->h.mach.mad2;
    /* The event codec pulls on the machine thread. The file adapter checks
     * TCH readiness at each sample when local-file mode is off. */
    const int pull_file = (event_backend || run->pcm_input_domain_owned) && g_pcmin_file.enabled;
    if (local_mic || local_file || pull_file) {
        if (native && !dsp_domain_set_after_tick_service(&run->h.mach, NULL, run))
            return 0;
        emu_set_pcm_source(m, local_mic ? gui_pcm_source : pcmin_file_pull_source);
        return 1;
    }
    emu_clear_audio_input(m, gui_pcm_source);
    emu_clear_audio_input(m, pcmin_file_pull_source);
    return !native || dsp_domain_set_after_tick_service(&run->h.mach,
        run->pcm_input_domain_owned && run->pcm_input_active
            ? boot_trace_pcm_after_tick : NULL, run);
}

bool boot_trace_pcm_configure(BootTraceRun *run, const BootTraceConfig *cfg)
{
    if (cfg->pcmsink || run->gsm_mo_enabled) {
        run->audio_sink = pcmsink_count;
        emu_set_audio_sink(&run->h.mach.mad2, run->audio_sink);
        gui_buzzer_playback_attach(&run->h.mach.mad2);
    }
    // DSP54_PCMIN_FIXTURE=1: prepare a finite, deterministic codec-ADC source.
    // The answer-key edge binds it below, before NSE-1's short post-CONNECT
    // encoder window but without seizing BDRR0 during ordinary alerting.
    if (cfg->dsp54_pcmin_fixture && !pcmin_fixture_init()) {
        provenance_err("[pcmin-fixture] configuration failed\n");
        return false;
    }
    if (cfg->dsp54_pcmin_fixture && cfg->dsp54_pcmin_file) {
        provenance_err("[pcmin] DSP54_PCMIN_FIXTURE and DSP54_PCMIN_FILE are mutually exclusive\n");
        return false;
    }
    if (cfg->dsp54_pcmin_file &&
        !pcmin_file_init(cfg, cfg->dsp54_pcmin_file))
        return false;
    if (cfg->dsp54_pcmin_return)
        g_a1_return_enabled = atoi(cfg->dsp54_pcmin_return) != 0;
    run->pcm_fixture = g_pcmin_fixture.enabled;
    return true;
}

#ifdef DCT3_SDL
void boot_trace_pcm_attach_gui(BootTraceRun *run, const BootTraceConfig *cfg)
{
    gui_audio_set_observer((cfg->pcmsink || run->gsm_mo_enabled)
        ? pcmsink_count : NULL);
    run->audio_sink = gui_pcm_sink;
    emu_set_audio_sink(&run->h.mach.mad2, run->audio_sink);
    gui_buzzer_playback_attach(&run->h.mach.mad2);
}
#endif

void boot_trace_pcm_rearm_fixture(BootTraceRun *run)
{
    if (g_pcmin_fixture.enabled) {
        gsm_live_peer_pcm_sync_named(
            &run->h.mach.mad2, 0, &g_pcmin_fixture.bound,
            pcmin_fixture_init, pcmin_fixture_source,
            "pcmin-fixture");
        (void)pcmin_fixture_init();
    }
}

void boot_trace_pcm_report_sink(const BootTraceRun *run)
{
    if (run->audio_sink == pcmsink_count)
        provenance_out("\n[pcmsink] ch1=%ld samples nonzero=%llu peak=%d hash=%08X "
               "ch0=%ld nonzero=%llu hash=%08X (rate %.0f Hz)\n",
               g_pcmsink_n[1],
               (unsigned long long)g_pcmsink_nonzero[1],
               g_pcmsink_pk, g_pcmsink_hash[1], g_pcmsink_n[0],
               (unsigned long long)g_pcmsink_nonzero[0],
               g_pcmsink_hash[0],
               run->h.mach.mad2.pcm_rate ? run->h.mach.mad2.pcm_rate : 0.0);
}

void boot_trace_pcm_report_input(BootTraceRun *run)
{
    if (g_pcmin_fixture.enabled)
        provenance_out("\n[pcmin-fixture] version=%u rate=%u prefix=%u tone_prbs=%u "
               "suffix=%u tone_hz=440 tone_amplitude=12000 prbs_amplitude=%u "
               "bound=%d supplied=%llu "
               "nonzero=%llu first_cycle=%llu last_cycle=%llu "
               "gate_denials=%llu underflows=%llu hash=%08X\n",
               PCMIN_FIXTURE_VERSION, DCT3_CODEC_HZ,
               PCMIN_FIXTURE_PREFIX, PCMIN_FIXTURE_TONE,
               PCMIN_FIXTURE_SUFFIX, PCMIN_FIXTURE_PRBS_AMPLITUDE,
               g_pcmin_fixture.bound,
               (unsigned long long)g_pcmin_fixture.sample_index,
               (unsigned long long)g_pcmin_fixture.nonzero,
               (unsigned long long)g_pcmin_fixture.first_cycle,
               (unsigned long long)g_pcmin_fixture.last_cycle,
               (unsigned long long)g_pcmin_fixture.gate_denials,
               (unsigned long long)g_pcmin_fixture.underflows,
               g_pcmin_fixture.hash);

    /* F4b: A1 facts are worker-produced when the domain owns the
     * peer; park the worker for a consistent end-of-run read. */
    if (run->gsm_live_peer_domain_owned)
        (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SHUTDOWN);
    if (g_a1_tch.decoded)
        provenance_out("\n[a1-tch] decoded=%llu return_enabled=%d returned=%llu "
               "return_failed=%llu "
               "non_silence=%llu codec_hash=%08X source_gen=%llu..%llu "
               "burst_fn=%u..%u first_return_seq=%llu "
               "first_return_cycle=%llu first_return_output_sample=%llu "
               "errors=%llu/%llu/%llu\n",
               (unsigned long long)g_a1_tch.decoded,
               g_a1_return_enabled,
               (unsigned long long)g_a1_tch.returned,
               (unsigned long long)g_a1_tch.return_failed,
               (unsigned long long)g_a1_tch.non_silence,
               g_a1_tch.codec_hash,
               (unsigned long long)g_a1_tch.first_source_generation,
               (unsigned long long)g_a1_tch.last_source_generation,
               g_a1_tch.first_burst_fn, g_a1_tch.last_burst_fn,
               (unsigned long long)g_a1_tch.first_return_sequence,
               (unsigned long long)g_a1_tch.first_return_cycle,
               (unsigned long long)g_a1_tch.first_return_output_sample,
               (unsigned long long)g_a1_tch.bit_errors,
               (unsigned long long)g_a1_tch.tail_errors,
               (unsigned long long)g_a1_tch.crc_errors);

    if (g_pcmin_file.enabled) {
        PcmInputMetrics metrics;
        pcm_input_metrics(&g_pcmin_file.adapter, &metrics);
        provenance_out("\n[pcmin-file] input=%zu source_rate=%u target_rate=%u "
               "output=%llu nonzero=%llu peak=%u hash=%08X "
               "underflow=%llu overflow_drop=%llu latency_drop=%llu "
               "gate_denials=%llu first_rtc=%llu last_rtc=%llu\n",
               g_pcmin_file.input_samples, g_pcmin_file.source_rate_hz,
               DCT3_CODEC_HZ,
               (unsigned long long)metrics.output_samples,
               (unsigned long long)metrics.nonzero_samples,
               metrics.peak, metrics.hash,
               (unsigned long long)metrics.underflows,
               (unsigned long long)metrics.overflow_drops,
               (unsigned long long)metrics.latency_drops,
               (unsigned long long)g_pcmin_file.gate_denials,
               (unsigned long long)g_pcmin_file.first_rtc,
               (unsigned long long)g_pcmin_file.last_rtc);
    }
}

void boot_trace_pcm_reset_bindings(void)
{
    g_pcmin_file.bound = 0;
    g_pcmin_fixture.bound = 0;
}

void boot_trace_pcm_close(void)
{
    free(g_pcmin_file.storage);
    memset(&g_pcmin_file, 0, sizeof g_pcmin_file);
}
