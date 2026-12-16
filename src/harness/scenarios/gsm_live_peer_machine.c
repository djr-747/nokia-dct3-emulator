#include "harness/scenarios/gsm_live_peer_machine.h"
#include "host/tch_audio_fixture.h"
#include "hw/sim/sim.h"
#include <string.h>

void gsm_live_peer_test_auth(GsmBtsRegistrationAuth *auth, const uint8_t challenge[16])
{
    /* Network fixture provisioned independently of the mounted SIM. The
     * handset must supply its own response and session key via the SIM. */
    static const uint8_t test_ki[16] = {
        0x71, 0x30, 0x66, 0xdf, 0x13, 0x91, 0x1b, 0x59,
        0x39, 0x17, 0xb2, 0x4d, 0xe2, 0xa8, 0x29, 0x36,
    };
    uint8_t vector[12];
    *auth = (GsmBtsRegistrationAuth){.enabled = 1u};
    memcpy(auth->rand, challenge, sizeof auth->rand);
    sim_auth_vector(test_ki, auth->rand, vector);
    memcpy(auth->sres, vector, sizeof auth->sres);
    memcpy(auth->kc, vector + sizeof auth->sres, sizeof auth->kc);
}

int gsm_live_peer_configure_machine(GsmLivePeerConfig *config,
                                    GsmLivePeerRadioPort *ports,
                                    Dct3Machine *machine,
                                    char *imsi, size_t imsi_cap,
                                    char *smsc, size_t smsc_cap)
{
    if (!config || !ports || !machine || !imsi || !smsc ||
        imsi_cap < 16 || !smsc_cap || !tch_audio_fixture_init())
        return 0;
    *ports = (GsmLivePeerRadioPort){
        .opaque_owner = &machine->cobba_rf,
        .bts = &machine->cobba_rf.bts,
        .radio = &machine->cobba_rf.radio,
        .handset = &machine->cobba_rf.handset,
        .observer = &machine->cobba_rf.observer,
        .bts_on = &machine->cobba_rf.bts_on,
        .bts_phase_qs = &machine->cobba_rf.bts_phase_qs,
        .ctsi_oracle = &machine->cobba_rf.ctsi_oracle,
        .ctsi_bcch_sch = &machine->cobba_rf.ctsi_bcch_sch,
        .log_on = &machine->cobba_rf.log_on,
        .lcg = &machine->cobba_rf.lcg
    };
    mad2_sim_current_imsi(&machine->mad2, imsi);
    if (!tch_audio_fixture_live_peer_identity(imsi, imsi, imsi_cap, smsc,
                                          smsc_cap))
        return 0;
    config->ports = ports;
    config->imsi = imsi;
    config->smsc = smsc;
    config->fish_frames = tch_audio_fixture_frames();
    config->fish_frame_count = tch_audio_fixture_frame_count();
    return config->fish_frames && config->fish_frame_count != 0u;
}
