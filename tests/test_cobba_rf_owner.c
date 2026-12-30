/* Independent emulators must never borrow each other's radio pointers. */
#include "mad2/cobba.h"
#include "dsp/host/dsp_services.h"

#include <assert.h>
#include <pthread.h>
#include <stdio.h>

static void check_owner(CobbaRfState *rf)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    assert(owner.state == rf);
    assert(owner.bts == &rf->bts && owner.radio == &rf->radio);
    assert(owner.handset == &rf->handset && owner.observer == &rf->observer);
    assert(owner.bts_on == &rf->bts_on && owner.bts_phase_qs == &rf->bts_phase_qs);
    assert(owner.ctsi_oracle == &rf->ctsi_oracle && owner.ctsi_bcch_sch == &rf->ctsi_bcch_sch);
    assert(owner.log_on == &rf->log_on && owner.lcg == &rf->lcg);
    assert(owner.bts_locked == &rf->bts_locked && owner.bts_emit_qs == &rf->bts_emit_qs);
    assert(owner.ctsi_sync_pending == &rf->ctsi_sync_pending);
    assert(owner.ctsi_release_resync == &rf->ctsi_release_resync);
    assert(owner.rf_master_service_dirty == &rf->rf_master_service_dirty);
    assert(owner.rf_master_service_qs == &rf->rf_master_service_qs);
    assert(owner.rf_master_service_valid == &rf->rf_master_service_valid);
    assert(owner.bts_lock_fn == &rf->bts_lock_fn && owner.bts_lock_read == &rf->bts_lock_read);
    assert(owner.transport_seq == &rf->transport_seq);
    assert(owner.transport_last_seq == &rf->transport_last_seq);
    assert(owner.lastch == &rf->lastch && owner.nlog == &rf->nlog);
    assert(owner.phase == &rf->phase && owner.parity == &rf->parity);
    assert(!owner.p1_floor && !owner.native_floor && !owner.source_floor);
    assert(!owner.producer_observer);
}

static void check_binding(CobbaRfState *a, CobbaRfState *b)
{
    DspRadioPort port = { .rf_synth_model = 1, .dsp_image_id = 2, .dsp_image_error = 3,
                          .dsp_image_protocol = 4, .rf_topology = 5 };
    DspRadioPort other = {0};
    assert(!dsp_radio_bound(NULL) && !dsp_radio_bound(&other));
    assert(!dsp_radio_same_binding(&port, &other));
    assert(!cobba_rf_owner_from_radio(NULL).state);
    cobba_rf_bind_radio(&port, a);
    assert(dsp_radio_bound(&port) && !dsp_radio_same_binding(&port, NULL));
    assert(cobba_rf_owner_from_radio(&port).state == a);
    cobba_rf_bind_radio(&other, a);
    assert(dsp_radio_same_binding(&port, &other));
    cobba_rf_bind_radio(&port, b);
    assert(!dsp_radio_same_binding(&port, &other));
    assert(cobba_rf_owner_from_radio(&port).state == b);
    cobba_rf_bind_radio(&port, NULL);
    assert(!dsp_radio_bound(&port) && !cobba_rf_owner_from_radio(&port).state);
    assert(port.rf_synth_model == 1 && port.dsp_image_id == 2 &&
           port.dsp_image_error == 3 && port.dsp_image_protocol == 4 &&
           port.rf_topology == 5);
}

static void check_carrier(CobbaRfState *rf)
{
    DspRadioPort port = {0};
    DspRadioCarrier sample = {2, 12};
    assert(!dsp_radio_read_carrier(NULL, &sample));
    assert(!dsp_radio_read_carrier(&port, &sample));
    assert(sample.arfcn == 2 && sample.margin_db == 12);
    DspRadioReceiver rx;
    assert(!dsp_radio_read_receiver(&port, &rx));
    cobba_rf_bind_radio(&port, rf);
    assert(!dsp_radio_read_carrier(&port, NULL));
    assert(!dsp_radio_read_receiver(&port, NULL));
    rf->handset.synth_arfcn = 600;
    rf->handset.rx_gain_valid = 1;
    rf->handset.rx_gain_q15 = 8192;
    assert(dsp_radio_read_receiver(&port, &rx));
    assert(rx.channel == 600 && rx.gain_valid && rx.gain_q15 == 8192);
    assert(!rx.legacy_rf_rx_window);
    rf->radio.legacy_rf_rx_window = 1;
    assert(dsp_radio_read_receiver(&port, &rx) && rx.legacy_rf_rx_window);
    rf->radio.legacy_rf_rx_window = 0;
    assert(!rf->radio.init);

    rf->radio.fn = 49;
    rf->radio.nreads = 7;
    rf->handset.synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
    assert(dsp_radio_read_carrier(&port, &sample));
    assert(sample.arfcn == COBBA_RF_ARFCN_UNTUNED && !sample.margin_db);

    rf->handset.synth_arfcn = 1;
    rf->observer.noise_dbm = -110;
    rf->radio.ncells = 3;
    rf->radio.cell_arfcn[0] = 2;
    rf->radio.cell_arfcn[1] = rf->radio.cell_arfcn[2] = 1;
    rf->radio.cell_dbm[2] = -40;
    for (int power = -120; power <= 0; ++power) {
        rf->radio.cell_dbm[1] = power;
        assert(dsp_radio_read_carrier(&port, &sample));
        assert(sample.arfcn == 1);
        assert(sample.margin_db == (power > -110 ? (unsigned)(power + 110) : 0));
    }
    rf->handset.synth_arfcn = 3;
    assert(dsp_radio_read_carrier(&port, &sample));
    assert(sample.arfcn == 3 && !sample.margin_db);
    rf->handset.synth_arfcn = 1;
    rf->radio.ncells = RF_MAX_CELLS + 1;
    assert(dsp_radio_read_carrier(&port, &sample) && !sample.margin_db);
    rf->radio.ncells = -1;
    assert(dsp_radio_read_carrier(&port, &sample) && !sample.margin_db);
    assert(rf->radio.fn == 49 && rf->radio.nreads == 7);
}

static void *switch_radios(void *arg)
{
    CobbaRfState *phones = arg;
    /* Exercise repeated lookups and changes of handset on each thread. */
    for (unsigned i = 0; i < 50000u; ++i) {
        CobbaRfState *rf = &phones[i & 1u];
        check_owner(rf);
        check_owner(rf);
    }
    return NULL;
}

int main(void)
{
    enum { WORKERS = 4 };
    static CobbaRfState phones[WORKERS][2];
    pthread_t workers[WORKERS];
    for (unsigned i = 0; i < WORKERS; ++i)
        assert(pthread_create(&workers[i], NULL, switch_radios, phones[i]) == 0);
    for (unsigned i = 0; i < WORKERS; ++i)
        assert(pthread_join(workers[i], NULL) == 0);

    check_owner(&phones[0][0]);
    CobbaRfOwner empty = cobba_rf_owner_from_state(NULL);
    assert(!empty.state && !empty.bts && !empty.radio && !empty.handset);
    check_owner(&phones[0][0]);
    check_binding(&phones[0][0], &phones[0][1]);
    check_carrier(&phones[0][0]);
    puts("COBBA independent RF owners and read-only carrier measurements PASS");
    return 0;
}
