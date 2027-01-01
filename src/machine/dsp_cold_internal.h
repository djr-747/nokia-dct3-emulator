#ifndef DCT3_DSP_COLD_INTERNAL_H
#define DCT3_DSP_COLD_INTERNAL_H

#include "machine/machine.h"
#include "machine/dsp_boot_tone.h"
#include "machine/dsp_boot_csd.h"
#include "machine/dsp_cold_phase.h"
#include "machine/dsp_rom4_gain.h"
#include "machine/dsp_domain_worker.h"
#include "machine/dsp_rom6_voice_capture.h"
#include "machine/rom6_sound_meter_session.h"
#include "machine/dsp_rom6_voice_playback.h"
#include "machine/dsp_rom6_voice_template.h"
#include "dsp/host/dsp_services.h"
#include "dsp/c54x/dsp54_accif.h"
#include "../../third_party/gsm610/dct3_gsm_fr.h"

enum {
    DSP_SHORT_EVENT = 0x6d,
    DSP_SHORT_COMMAND = 0x6e,
    DSP_SHORT_IDLE_ACK = 0x0008,
    DSP_SHORT_HOST_PAYLOAD_STATUS = 0x4f,
    DSP_ROM6_SHORT_SERVICE_FLAGS = 0x45,
    DSP_ROM6_SHORT_AUDIO_MUTE = 0x003e,
    DSP_ROM6_SHORT_AUDIO_ENABLE = 0x013e,
    DSP_ROM4_SHORT_PROBE_COMPLETE = 0x0087,
    DSP_SHORT_CHANNEL_CHANGED = 0x0089,
    DSP_SHORT_CANDIDATES_COMPLETE = 0x008f,
    DSP_SHORT_DEDICATED_CHANGED = 0x0189,
    DSP_SHORT_TEMPERATURE_REQUEST = 0x0099,
    ROM6_CCCH_OVERLAY_BLOCK = 9,
    WARM_REQUEST = 0x71,
    WARM_REPLY = 0x72,
    WARM_DEST = 0x7b,
    WARM_ENTRY = 0x7c,
    WARM_REMAINING = 0x7d,
    WARM_SOURCE = 0x7e,
    WARM_CAPACITY = 0x7f,
    ROM4_AUDIO_CONTROL = 0x5e,
    ROM4_AUDIO_ROUTE_VOLUME = 0x5f,
    ROM6_CODEC_ROUTE = 0x5d,
    ROM6_CODEC_LOCAL_PLAYBACK = 0x20,
    ROM6_CODEC_MICROPHONE = 0x80
};

enum {
    ROM6_BOOTSTRAP_BLOCK,
    ROM6_RESIDENT_BLOCK,
    ROM6_STARTUP_OVERLAY,
    ROM6_DEFERRED_OVERLAY,
    ROM6_OVERLAY_READY,
    ROM6_BOOT_BLOCK_COUNT,
};

enum { DSP_FRAME_RTC = 60000, ROM4_BOOT_BLOCK_COUNT = 4 };

enum { SPEECH_QUEUE_BLOCKS = 3 };
_Static_assert(GSM_FR_FRAME_BYTES == GSM_TCH_FS_CODEC_BYTES, "match radio codec framing");

typedef struct DspBootSpeech {
    GsmFrDecoder decoder;
    uint64_t next_frame;
    uint64_t play_at;
    int16_t pcm[SPEECH_QUEUE_BLOCKS][GSM_FR_PCM_SAMPLES];
    uint16_t sample;
    uint8_t head;
    uint8_t count;
    uint8_t playing;
} DspBootSpeech;

typedef struct DspBootSpeechTx {
    GsmFrEncoder encoder;
    uint64_t deadline;
    int16_t pcm[GSM_FR_PCM_SAMPLES];
    uint8_t frame[GSM_FR_FRAME_BYTES];
    uint8_t previous[GSM_FR_FRAME_BYTES];
    uint8_t pending[SPEECH_QUEUE_BLOCKS][GSM_FR_FRAME_BYTES];
    uint16_t samples;
    uint8_t head;
    uint8_t count;
    uint8_t edge;
} DspBootSpeechTx;

/* Only an attached peer needs shift and de-framing state. The mode
 * itself is kept in PA36, including across a disconnected checkpoint. */
typedef struct {
    struct DspIrda *wire;
    uint64_t rx_due, tx_due, report_due;
    unsigned length;
    bool collecting, escaped, pending;
    uint8_t bytes[DSP_BOOT_SWEEP_REPORT_BYTES + 2];
} DspColdIrda;

typedef struct ColdBoot {
    DspEventWorker *worker;
    Dct3Machine *owner;
    DspRfObservers rf_observers;
    DspBootTone tone;
    DspBootSpeech speech;
    DspBootSpeechTx speech_tx;
    DspRom4SpeechGain rom4_gain;
    uint64_t speech_wave_due;
    DspBootCsdRx csd_rx;
    DspBootCsdTx csd_tx;
    DspRom6VoiceRecording voice;
    DspRom6VoiceTemplate voice_template;
    DspRom6VoicePlayback voice_playback;
    DspRom6VoiceTransport voice_transport;
    DspRom6VoiceRecognition voice_recognition;
    DspRom6VoiceBanks voice_banks;
    DspRom6VoiceScoring voice_scoring;
    DspBootAuxControl aux_control;
    DspBootAuxParameters aux_parameters;
    DspBootRom6TxControl rom6_tx_control;
    uint16_t rom6_short_service_flags;
    DspRom6SoundMeterSession sound_meter;
    DspBootCbchSetup cbch_setup;
    DspBootCbchPage cbch_page;
    DspBootRom6AuxSetup rom6_aux_setup;
    DspBootToneCommand tone_command;
    DspBootRom4CandidateTone candidate_tone;
    ColdState state;
    uint32_t alias;
    uint16_t version;
    uint16_t rom4_trailer[2];
    bool rom4_plussa_rx;
    bool hint;
    bool mdi_consumed;
    uint16_t mdi_from;
    uint16_t mdi_to;
    bool mdi_reply;
    bool resident_bus_quiet;
    DspBootRadioAction radio;
    uint16_t mdi_reply_word;
    uint8_t mdi_reply_size;
    uint8_t mdi_reply_op;
    uint8_t mdi_reply_data[DSP_BOOT_SWEEP_REPORT_BYTES];
    uint64_t mu4_powerup_due;
    uint8_t mu4_startup_phase;
    Mu4FbusKeys mu4_keys;
    Dsp54Mu4Controller mu4_controller;
    struct DspFbus *fbus;
    DspColdIrda irda;
    bool irda_vr1_on;
} ColdBoot;

static inline bool dsp_cold_sir(const ColdBoot *boot)
{
    return (boot->state.mdi.parallel.latch[DSP54_ACCIF_CONTROL - 0x30] & DSP54_ACCIF_SIR) != 0;
}

static inline bool dsp_boot_traffic_logical(uint8_t logical)
{
    return (logical & 0xf8u) == 0xc0u || dsp_boot_csd_channel(logical);
}

static inline uint8_t dsp_cold_traffic_channel(const ColdBoot *boot)
{
    const DspBootRadio *radio = &boot->state.receiver;
    return boot->version == 4 ? radio->rom4_bcch.logical
                              : radio->rom6_follow.bcch.logical;
}

static inline uint64_t dsp_cold_traffic_tx_due(const ColdBoot *boot)
{
    if (dsp_boot_csd_channel(dsp_cold_traffic_channel(boot)))
        return dsp_boot_radio_speech_due(boot->csd_tx.stage, boot->csd_tx.wave);
    return dsp_boot_radio_speech_due(boot->speech_tx.deadline, boot->speech_wave_due);
}

int dsp_cold_csd_mdi(ColdBoot *boot, uint8_t channel, uint64_t now);
void dsp_cold_advance_radio(ColdBoot *boot, uint64_t rtc);
void dsp_cold_sound_meter_start(ColdBoot *boot, uint64_t ack);
bool dsp_cold_sound_meter_consume_stop(ColdBoot *boot);
uint64_t dsp_cold_sound_meter_deadline(const ColdBoot *boot, uint64_t next);
void dsp_cold_csd_capture(ColdBoot *boot, uint64_t now);

bool dsp_cold_speech_mic_open(const ColdBoot *boot, uint64_t rtc);

bool dsp_cold_post_mdi_reply(ColdBoot *boot, uint8_t op, const uint8_t *data,
                             uint8_t length);
bool dsp_cold_post_short_event(ColdBoot *boot, uint16_t value);
bool dsp_cold_rach_report(ColdBoot *boot, DspBootRach *rach);
bool dsp_cold_rom4_probe_report(ColdBoot *boot, uint64_t now);
void dsp_cold_rom4_report(ColdBoot *boot, uint64_t now);
void dsp_cold_rom6_serving_report(ColdBoot *boot, uint64_t now);
bool dsp_cold_mu4_key(void *context, const DspHostServices *svc, uint8_t raw, bool down);
bool dsp_cold_mu4_attach(void *context, struct Mu4Board *board);
bool dsp_cold_serial_control(ColdBoot *boot, uint64_t due);
void dsp_cold_serial_receive(ColdBoot *boot, uint64_t now);
uint64_t dsp_cold_serial_deadline(const ColdBoot *boot);
void dsp_cold_irda_power(void *context, bool on);
bool dsp_cold_irda_attach(void *context, struct DspIrda *wire);
void dsp_cold_irda_off(ColdBoot *boot);
bool dsp_cold_irda_take(ColdBoot *boot, uint64_t now);
uint64_t dsp_cold_irda_deadline(const DspColdIrda *ir);
void dsp_cold_irda_receive(ColdBoot *boot, uint64_t now);
bool dsp_cold_fbus_attach(void *context, struct DspFbus *bus);
bool dsp_cold_fbus_take(uint16_t *shared);
bool dsp_cold_rs232_take(ColdBoot *boot, uint64_t now);
void dsp_cold_fbus_transmit(ColdBoot *boot, unsigned head, uint64_t now);
uint64_t dsp_cold_fbus_deadline(const ColdBoot *boot);
void dsp_cold_fbus_receive(ColdBoot *boot, uint64_t now);
bool dsp_cold_mu4_jack(const void *context, Mu4Jack jack, bool *inserted);
bool dsp_cold_mu4_set_jack(void *context, Mu4Jack jack, bool inserted);
bool dsp_cold_mu4_request(ColdBoot *boot, uint64_t rtc);
bool dsp_cold_mu4_retire_ack(ColdBoot *boot, uint64_t rtc);
void dsp_cold_mu4_receive(ColdBoot *boot, uint64_t rtc);
uint64_t dsp_cold_mu4_deadline(const ColdBoot *boot);
struct DspTransportMsg;
void dsp_cold_receive_rom4_scan(ColdBoot *boot, const struct DspTransportMsg *message);
void dsp_cold_schedule_mdi(ColdState *state, uint64_t now, bool new_post);
void dsp_cold_retire_mdi_send(ColdBoot *boot, uint64_t rtc, bool traffic);

const struct GsmRadioTxIqObserver *dsp_cold_rf_tx_iq_observer(const void *context);
uint8_t dsp_cold_cobba_pdata(const void *context);
uint16_t dsp_cold_cobba_audio_control(const void *context);
void dsp_cold_inspect_event(const void *context, DspEventStatus *status);
uint64_t dsp_cold_next_deadline(const ColdBoot *boot);
bool dsp_cold_observe_d2m_word(const void *context, uint32_t address, uint16_t *out);
int dsp_cold_read(void *context, const DspHostServices *svc, uint32_t address,
                  int size, uint32_t ram_value, uint32_t *out);
int dsp_cold_write(void *context, const DspHostServices *svc, uint32_t address,
                   int size, uint32_t value);

void dsp_cold_submit(ColdBoot *boot, const DspHostServices *svc, ColdEventKind kind,
                       uint64_t rtc, ColdEvent event);

size_t cold_snapshot_size(void *context);
bool cold_snapshot_accepts_size(void *context, size_t size);
int cold_snapshot_save(void *context, void *out, size_t size);
int cold_snapshot_prepare(void *context, const void *in, size_t size,
                           const DspHostServices *svc, DspSnapshotRestore *out);
int cold_snapshot_load(void *context, const void *in, size_t size,
                        const DspHostServices *svc);

#endif
