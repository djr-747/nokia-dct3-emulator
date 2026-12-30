#include "mad2/cobba.h"
#include "models/model.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

/* FCCH burst framing: the structured hold's F frames are a 592-read tone
 * burst followed by an exact-zero guard/idle tail — not full-frame tone.
 * Flat hold tone carried no energy variation for the resident hunt
 * peak-tracker, so its correlator never fired.  The burst waveform itself
 * is bit-identical to the pure-tone stimulus; only the guard changes.
 * SCH/BCCH hold frames keep their waveform + tone-fill shape. */

#define FCCH_FRAME_READS 5000u
#define FCCH_BURST_READS 592u
#define FCCH_TS0_READS 625u

static CobbaRfState g_struct_rf;
static CobbaRfState g_pure_rf;

static void fixture_rf(CobbaRfState *st)
{
    cobba_rf_state_init(st);
    /* Manual fixture: skip env parsing so the shape pin is hermetic. */
    st->radio.init = 1;
    st->radio.on = 1;
    st->radio.acquisition.rpf = 5000;
    st->radio.acquisition.fcch_on = 1;
    st->radio.acquisition.fcch_len = 592;
    st->radio.acquisition.fcch_step = 2;
    st->observer.noise_dbm = -110;
    st->observer.fs_dbm = -40;
    st->observer.raw_amp = -1;
    st->observer.burst_amp = -1;
    st->observer.tone_step = 1;
    st->radio.ncells = 1;
    st->radio.cell_arfcn[0] = 586u;
    st->radio.cell_dbm[0] = -60;
    /* Installed but unlocked lab cell on a dormant-tune receiver: the
     * pre-lock lab-cell tone hold is live, so the guard pin below also
     * proves the framed guard wins over that refill. */
    st->bts_on = 1;
    st->bts_locked = 0;
    st->bts.frozen = 1;
    st->bts.epoch = 1u;
    st->bts.cfg.arfcn = 586u;
    st->bts.cfg.bsic = 0x21u;
    st->handset.synth_arfcn = 0xFFFFu;
    st->handset.rx_enabled = 1;
}

static uint16_t read_sample(CobbaRfState *st, uint16_t arfcn)
{
    CobbaRfOwner owner = cobba_rf_owner_from_state(st);
    return cobba_rf_sample(&owner, arfcn);
}

static uint64_t read_energy(CobbaRfState *st, uint16_t arfcn, unsigned n)
{
    uint64_t energy = 0u;
    unsigned i;

    for (i = 0u; i < n; i++) {
        int16_t sample = (int16_t)read_sample(st, arfcn);
        energy += (uint64_t)((int32_t)sample * (int32_t)sample);
    }
    return energy;
}

static void read_zeros(CobbaRfState *st, uint16_t arfcn, unsigned n)
{
    unsigned i;

    for (i = 0u; i < n; i++)
        assert(read_sample(st, arfcn) == 0u);
}

static void record_sample(void *opaque, const CobbaRfProducerDecision *event)
{
    *(uint16_t *)opaque = event->sample;
}

static int16_t read_iq_word(CobbaRfOwner *owner, int mode, unsigned component)
{
    /* Lane names describe the selected component before sign inversion. */
    static const char *const order[] = {
        "IQ", "QI", "IQ", "IQ", "IQ", "QI", "QI", "QI"
    };
    CobbaRfSampleObserverContext context;
    uint16_t produced = 0;
    cobba_rf_sample_observer_context_init(&context, NULL, NULL);
    cobba_rf_sample_observer_set_producer(&context, record_sample, &produced);
    CobbaRfSampleResult word = cobba_rf_sample_result(owner, 586u, &context);
    assert(word.source == COBBA_RF_SAMPLE_SOURCE_DIRECT);
    assert(word.lane == order[mode][component & 1u]);
    assert(produced == word.value);
    return (int16_t)word.value;
}

/* Hunt-phase tone presentation: the diagnostic IQ modes permute/sign the
 * (I,Q) axes of the port-0x27 tone serialization with the same mapping as
 * the SCH branch. Mode 0 is the historical even=I/odd=Q order. Negated
 * modes apply the sign before the Q15 amplitude scaling, so they match a
 * post-scaling negation to within 1 LSB (floor asymmetry); the pure swap
 * (mode 1) is bit-exact. */
static void read_tone_window(CobbaRfState *st, int mode, int16_t *out)
{
    CobbaRfOwner owner;
    unsigned i;

    fixture_rf(st);
    st->radio.acquisition.iqmode = mode;
    owner = cobba_rf_owner_from_state(st);
    cobba_rf_inject_fcch(&owner, 100000u, 0u);
    for (i = 0u; i < 32u; i++)
        out[i] = read_iq_word(&owner, mode, i);
}

static void check_tone_presentation(void)
{
    CobbaRfState rf;
    int16_t ref[32], cur[32];
    unsigned i;
    int mode;

    read_tone_window(&rf, 0, ref);
    /* Ground the reference order: phase starts at 0, so the first pair is
     * (cos peak, sin zero) = (I max, Q zero). */
    assert(ref[1] == 0);
    assert(ref[0] > 0);

    for (mode = 1; mode < 8; mode++) {
        uint64_t e_ref = 0u, e_cur = 0u;
        read_tone_window(&rf, mode, cur);
        for (i = 0u; i < 32u; i += 2u) {
            int32_t ie = (int32_t)ref[i], qo = (int32_t)ref[i + 1u];
            int32_t ee, oo;
            switch (mode) {
            case 1: ee = qo; oo = ie; break;
            case 2: ee = -ie; oo = qo; break;
            case 3: ee = ie; oo = -qo; break;
            case 4: ee = -ie; oo = -qo; break;
            case 5: ee = -qo; oo = -ie; break;
            case 6: ee = qo; oo = -ie; break;
            default: ee = -qo; oo = ie; break; /* 7 */
            }
            if (mode == 1) {
                assert((int32_t)cur[i] == ee);
                assert((int32_t)cur[i + 1u] == oo);
            } else {
                int32_t ce = (int32_t)cur[i], co = (int32_t)cur[i + 1u];
                int32_t de = ce - ee, do_ = co - oo;
                if (de < 0) de = -de;
                if (do_ < 0) do_ = -do_;
                assert(de <= 1);
                assert(do_ <= 1);
                assert((ee == 0) ? (ce == 0)
                                 : ((ee > 0) == (ce > 0)));
                assert((oo == 0) ? (co == 0)
                                 : ((oo > 0) == (co > 0)));
            }
            e_ref += (uint64_t)(ie * ie) + (uint64_t)(qo * qo);
            e_cur += (uint64_t)((int32_t)cur[i] * cur[i]) +
                     (uint64_t)((int32_t)cur[i + 1u] * cur[i + 1u]);
        }
        /* Presentation preserves energy (2% covers the 1-LSB scaling
         * quantization): power scans are presentation-invariant. */
        {
            uint64_t hi = e_ref > e_cur ? e_ref : e_cur;
            uint64_t lo = e_ref > e_cur ? e_cur : e_ref;
            assert((hi - lo) * 50u <= e_ref);
            assert(e_cur > 0u);
        }
    }

    printf("tone iq presentation 0..7 pinned\n");
}

/* Hunt-phase SCH placement: the SCHBURSTQ origin also positions the
 * pre-sync (unarmed) burst in the structured air the hunt consumes.  The
 * default stays at origin 0 with the legacy 592 window; an explicit origin
 * shifts the identical waveform by exactly that many reads, carries the
 * full 672 shaped burst, and holds the leading margin at exact zero
 * (winning over the pre-lock tone hold, like the framed FCCH guard). */

#define SCH_TS0_READS 625u
#define SCH_LEGACY_WINDOW 592u

static void read_sch_ts0(CobbaRfState *st, int q_set, unsigned q, int mode, int16_t *out)
{
    unsigned i;
    CobbaRfOwner owner;

    fixture_rf(st);
    st->radio.acquisition.iqmode = mode;
    st->handset.sch_burst_q_set = q_set;
    st->handset.sch_burst_q = q;
    owner = cobba_rf_owner_from_state(st);
    cobba_rf_inject_fcch(&owner, 100000u, 1u);
    read_sample(st, 586u); /* pre-hold tone read */
    for (i = 0u; i < FCCH_FRAME_READS; i++)
        read_sample(st, 586u); /* held F frame */
    assert(st->radio.last_burst == 'F');
    assert(!st->radio.acquisition.sch_capture_armed);
    for (i = 0u; i < SCH_TS0_READS; i++)
        out[i] = i >= q && i - q < SCH_LEGACY_WINDOW
            ? read_iq_word(&owner, mode, i - q) : (int16_t)read_sample(st, 586u);
    assert(st->radio.last_burst == 'S');
}

static void check_sch_placement_q(unsigned q)
{
    CobbaRfState rf_dflt, rf_q;
    int16_t dflt[SCH_TS0_READS], cur[SCH_TS0_READS];
    unsigned i;
    uint64_t e = 0u;

    read_sch_ts0(&rf_dflt, 0, 0u, 0, dflt);
    read_sch_ts0(&rf_q, 1, q, 0, cur);

    /* Leading margin is exact-zero air, not the pre-lock tone refill. */
    for (i = 0u; i < q; i++)
        assert(cur[i] == 0);
    /* The shifted waveform is sample-identical to the default burst. */
    for (i = 0u; i + q < SCH_TS0_READS && i < SCH_LEGACY_WINDOW; i++)
        assert(cur[i + q] == dflt[i]);
    /* The carried burst still has energy past the guard. */
    for (i = q; i < SCH_TS0_READS; i++)
        e += (uint64_t)((int32_t)cur[i] * cur[i]);
    assert(e > 0u);
    /* Default origin is unchanged: burst energy from the first read. */
    e = 0u;
    for (i = 0u; i < 64u; i++)
        e += (uint64_t)((int32_t)dflt[i] * dflt[i]);
    assert(e > 0u);
}

static void check_sch_placement(void)
{
    /* ETS position and the proven post-sync origin. */
    check_sch_placement_q(44u);
    check_sch_placement_q(56u);
    /* An odd diagnostic shift flips air parity relative to waveform
     * parity. The sample and first-producer latch must still agree. */
    check_sch_placement_q(1u);
    int16_t samples[SCH_TS0_READS];
    for (int mode = 1; mode < 8; ++mode)
        read_sch_ts0(&g_struct_rf, 1, 1u, mode, samples);
}

static void check_sch_offset_limits(void)
{
    static const uint32_t gains[] = {0u, 1u, 32768u, UINT32_MAX};
    CobbaRfState *st = &g_struct_rf;
    for (unsigned n = 0; n < sizeof gains / sizeof *gains; ++n) {
        fixture_rf(st);
        st->bts_emit_qs = FCCH_FRAME_READS; /* start of the SCH frame */
        st->radio.acquisition.sch_capture_armed = 1;
        st->handset.schdc_i_set = st->handset.schdc_q_set = 1;
        st->handset.schdc_i = INT32_MAX;
        st->handset.schdc_q = INT32_MIN;
        CobbaRfOwner owner = cobba_rf_owner_from_state(st);
        cobba_rf_receiver_gain_set(&owner, gains[n]);
        for (unsigned pos = 0; pos < SCH_LEGACY_WINDOW; ++pos) {
            int16_t word = (int16_t)cobba_rf_sample(&owner, 586u);
            assert(st->radio.last_burst == 'S');
            int expected = pos & 1u ? INT16_MIN : INT16_MAX;
            assert(word == (gains[n] ? expected : 0));
        }
    }
}

/* The DC measurement can precede the first synthesizer command. A live
 * base station still advances in time while the handset hears only noise. */
static void test_before_first_tune(void)
{
    CobbaRfState *st = &g_struct_rf;
    ModelProfile profile = { .rf_synth_model = RF_SYNTH_NSK,
                             .rf_adc_full_scale_dbm = -40 };
    fixture_rf(st);
    st->handset.chforce = -1;
    CobbaRfOwner owner = cobba_rf_owner_from_state(st);
    /* The legacy lab source and explicit test channel remain selectable. */
    assert(cobba_rf_sample_source_arfcn(&owner, UINT16_MAX) == 586u);
    cobba_rf_apply_model_profile(st, &profile);
    st->handset.chforce = 600;
    assert(cobba_rf_sample_source_arfcn(&owner, 586u) == 600u);
    st->handset.chforce = -1;
    assert(cobba_rf_sample_source_arfcn(&owner, 586u) == COBBA_RF_ARFCN_UNTUNED);
    assert(cobba_rf_sample_source_arfcn(&owner, UINT16_MAX) == COBBA_RF_ARFCN_UNTUNED);
    st->bts.clock.qs = 32u;
    cobba_rf_clock_block(&owner, UINT16_MAX, 32u);
    assert(st->handset.synth_arfcn == UINT16_MAX);
    assert(st->bts_emit_qs == 32u);
    assert(st->handset.fifo_count == 32u);
    unsigned nonzero = 0u;
    for (unsigned i = 0; i < 32u; ++i) {
        CobbaRfSampleResult word = cobba_rf_sample_result(&owner, 586u, NULL);
        assert(word.source == COBBA_RF_SAMPLE_SOURCE_FIFO);
        assert(word.source_arfcn == COBBA_RF_ARFCN_UNTUNED);
        assert(word.source_qs == i);
        int value = (int16_t)word.value;
        assert(value >= -10 && value <= 10);  /* -110 dBm at -40 dBm full scale */
        nonzero += value != 0;
    }
    assert(nonzero > 0u);
    cobba_rf_receiver_tune(&owner, 586u);
    assert(cobba_rf_sample_source_arfcn(&owner, 586u) == 586u);
    st->bts.clock.qs += 32u;
    cobba_rf_clock_block(&owner, 586u, 32u);
    assert(read_energy(st, 586u, 32u) > 32u * 10u * 10u);
    assert(cobba_rf_sample_source_arfcn(&owner, UINT16_MAX) == 586u);
}

int main(void)
{
    test_before_first_tune();
    /* Structured hold: 1 pure-tone read, then the 51-multiframe schedule. */
    fixture_rf(&g_struct_rf);
    CobbaRfOwner struct_owner = cobba_rf_owner_from_state(&g_struct_rf);
    cobba_rf_inject_fcch(&struct_owner, 100000u, 1u);

    /* Pure-tone reference: identical stimulus, never structured. */
    fixture_rf(&g_pure_rf);
    CobbaRfOwner pure_owner = cobba_rf_owner_from_state(&g_pure_rf);
    cobba_rf_inject_fcch(&pure_owner, 100000u, 0u);

    /* The pre-hold tone read and the full F burst are sample-identical
     * across both runs: framing preserves the burst waveform exactly. */
    unsigned i;
    for (i = 0u; i < 1u + FCCH_BURST_READS; i++) {
        uint16_t s = read_sample(&g_struct_rf, 586u);
        uint16_t p = read_sample(&g_pure_rf, 586u);
        assert(s == p);
    }
    /* The burst carries energy (a tone null or two may read exact zero,
     * but the window as a whole must not). */
    fixture_rf(&g_struct_rf);
    CobbaRfOwner struct_owner2 = cobba_rf_owner_from_state(&g_struct_rf);
    cobba_rf_inject_fcch(&struct_owner2, 100000u, 1u);
    read_sample(&g_struct_rf, 586u);
    assert(read_energy(&g_struct_rf, 586u, FCCH_BURST_READS) > 0u);
    assert(g_struct_rf.radio.last_burst == 'F');

    /* Guard + idle tail of the F frame is exact-zero air. */
    read_zeros(&g_struct_rf, 586u, FCCH_FRAME_READS - FCCH_BURST_READS);
    assert(g_struct_rf.radio.last_burst == 'F');

    /* The positionally matched pure-tone reads still carry energy: the
     * guard pin above is a real shape change, not a dead source. */
    assert(read_energy(&g_pure_rf, 586u,
                       FCCH_FRAME_READS - FCCH_BURST_READS) > 0u);

    /* SCH hold frame keeps waveform + tone fill (untouched path). */
    assert(read_energy(&g_struct_rf, 586u, FCCH_TS0_READS) > 0u);
    assert(read_energy(&g_struct_rf, 586u,
                       FCCH_FRAME_READS - FCCH_TS0_READS) > 0u);

    /* Four BCCH hold frames keep waveform + tone fill (untouched path). */
    for (i = 0u; i < 4u; i++) {
        assert(read_energy(&g_struct_rf, 586u, FCCH_TS0_READS) > 0u);
        assert(read_energy(&g_struct_rf, 586u,
                           FCCH_FRAME_READS - FCCH_TS0_READS) > 0u);
    }

    /* Frames 6..9 are CCCH/baseline air under the 51-multiframe: the hold
     * leaves them to the scheduled baseline (here the documented pre-lock
     * lab-cell tone on a dormant-tune receiver), keeping the 'C' label. */
    for (i = 0u; i < 4u; i++) {
        assert(read_energy(&g_struct_rf, 586u, FCCH_FRAME_READS) > 0u);
        assert(g_struct_rf.radio.last_burst == 'C');
    }

    /* The next F frame (offset 10) repeats the burst+guard shape. */
    assert(read_energy(&g_struct_rf, 586u, FCCH_BURST_READS) > 0u);
    read_zeros(&g_struct_rf, 586u, FCCH_FRAME_READS - FCCH_BURST_READS);
    assert(g_struct_rf.radio.last_burst == 'F');

    /* The offset-11 S frame keeps waveform + tone fill. */
    assert(read_energy(&g_struct_rf, 586u, FCCH_TS0_READS) > 0u);
    assert(read_energy(&g_struct_rf, 586u,
                       FCCH_FRAME_READS - FCCH_TS0_READS) > 0u);

    printf("fcch burst framing shape pinned\n");

    check_tone_presentation();
    check_sch_placement();
    check_sch_offset_limits();
    return 0;
}
