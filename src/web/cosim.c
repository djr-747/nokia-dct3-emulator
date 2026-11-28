/* In-browser radio peer for C54x execution. */
#include "web/cosim.h"
#ifdef DCT3_WEB_COSIM
#include "harness/scenarios/gsm_live_peer_machine.h"
#include "harness/p1_stream.h"
#include "machine/dsp_domain.h"
#include "host/audio.h"
#include <emscripten.h>
#include <stdio.h>
#include <stdlib.h>

void web_cosim_set_serial(const uint8_t *serial) {
    /* The ROM reads its serial from COBBA on first port access. Install the
     * identity of the final flash/EEPROM image before the first instruction. */
    if (serial) {
        uint16_t reg5, reg6;
        char value[8];
        rom6_cobba_regs(serial, &reg5, &reg6);
        snprintf(value, sizeof value, "0x%X", reg5);
        setenv("DSP54_COBBA_REG5", value, 1);
        snprintf(value, sizeof value, "0x%X", reg6);
        setenv("DSP54_COBBA_REG6", value, 1);
    } else {
        unsetenv("DSP54_COBBA_REG5");
        unsetenv("DSP54_COBBA_REG6");
    }
}

void web_cosim_configure(void) {
    web_cosim_set_serial(NULL);
    setenv("DSP54_COSIM", "1", 1);
    setenv("DSP54_C16_INTRINSIC", "1", 0);
#ifdef __EMSCRIPTEN_PTHREADS__
    setenv("DSP54_EXEC", "threaded", 0);
    setenv("DSP54_THREAD_SCHED", "parallel", 0);
    setenv("DSP54_THREAD_WINDOW", "64", 0);
#endif
}

static GsmLivePeer g_web_peer;

static void web_peer_tick(void *opaque, Dct3Machine *machine, uint64_t rtc,
                          uint64_t steps) {
    GsmLivePeer *peer = opaque;
    CobbaRfState *rf = &machine->cobba_rf;
    (void)rtc;
    (void)steps;
    if (cobba_rf_p1_has_work(&rf->bts, &rf->radio)) {
        CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
        CobbaRfP1Event event;
        for (unsigned i = 0; i < 16 && cobba_rf_p1_stream_pop(&owner, &event) > 0; ++i)
            gsm_live_peer_service_p1(peer, &event);
    }
    gsm_live_peer_poll(peer, 1u);
    GsmBtsTchFsUlFrame frame;
    for (unsigned i = 0; i < 16 && cobba_rf_tx_ul_take_tch_fs(&rf->bts, &frame) > 0; ++i) {
        /* The browser peer plays its downlink fixture; retire completed uplink frames. */
    }
}

#ifdef __EMSCRIPTEN_PTHREADS__
static void web_codec_frame(void *ctx, Dct3Machine *machine, uint64_t cycle,
                            uint32_t rate, int16_t sample) {
    (void)ctx;
    emu_audio_mix_codec_frame(&machine->mad2, cycle, rate, sample);
}
#endif

int web_peer_init(Dct3Machine *machine) {
    GsmLivePeerConfig config = {0};
    GsmLivePeerRadioPort ports;
    char imsi[GSM_LIVE_PEER_IMSI_MAX + 1], smsc[GSM_LIVE_PEER_NUMBER_MAX + 2];
    if (!gsm_live_peer_configure_machine(&config, &ports, machine, imsi, sizeof imsi,
                                         smsc, sizeof smsc))
        return 0;
    config.mo_call_alert_dwell_frames = 1;
    if (!gsm_live_peer_init(&g_web_peer, &config))
        return 0;
#ifdef __EMSCRIPTEN_PTHREADS__
    dsp_domain_set_codec_pcm_consumer(machine, web_codec_frame, NULL);
#endif
    dsp_domain_set_service(machine, web_peer_tick, &g_web_peer);
    return 1;
}

int web_peer_incoming_call(const char *number) {
    GsmLivePeerMtCallRequest request = { .caller_number = number };
    return gsm_live_peer_request_mt_call(&g_web_peer, &request);
}

/* Reports the BTS speech bearer after the handset has answered. */
EMSCRIPTEN_KEEPALIVE
int dct3_web_call_connected(void) { return g_web_peer.audio_connected; }
#endif
