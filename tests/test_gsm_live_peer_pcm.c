#include "machine/machine.h"
#include "gsm_live_peer_pcm.h"

#include <assert.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>

static unsigned init_calls;

static int fixture_init(void)
{
    ++init_calls;
    return 1;
}

static int fixture_source(Mad2 *machine, int channel, uint64_t sample_cycle,
                          int16_t *sample)
{
    (void)machine;
    (void)sample_cycle;
    (void)channel;
    (void)sample;
    return 1;
}

static void install_valid_tch(Dct3Machine *machine)
{
    GsmBtsRxAssignment *assignment;

    memset(machine, 0, sizeof *machine);
    machine->cobba_rf.bts_on = 1;
    machine->cobba_rf.bts_locked = 1;
    machine->cobba_rf.bts.frozen = 1;
    machine->cobba_rf.bts.epoch = 11u;
    assignment = &machine->cobba_rf.radio.rx_assignment;
    assignment->generation = 7u;
    assignment->config_epoch = 11u;
    assignment->native_config_epoch = 0u;
    assignment->source_seq = 3u; assignment->transaction_seq = 4u;
    assignment->arfcn = 1u; assignment->bsic = 5u; assignment->tsc = 5u;
    machine->cobba_rf.bts.assignment_generation = 7u;
    assignment->valid = 1u;
    assignment->locked = 1u;
    assignment->config_frozen = 1u;
    assignment->channel_type = 1u;
    assignment->tn = 2u;
    assignment->subslot = 0u;
}

static void test_disabled_path_does_no_work(void)
{
    Dct3Machine machine;
    int bound = 0;

    init_calls = 0u;
    gsm_live_peer_pcm_sync(NULL, 0, &bound, NULL, NULL);
    assert(!bound && init_calls == 0u);
    install_valid_tch(&machine);
    init_calls = 0u;
    gsm_live_peer_pcm_sync(&machine.mad2, 0, &bound, NULL, NULL);
    assert(!bound && !machine.mad2.pcm_source && init_calls == 0u);
}

static void test_bts_tch_gate_and_detach(void)
{
    Dct3Machine machine;
    int bound = 0;

    install_valid_tch(&machine);
    machine.cobba_rf.radio.rx_assignment.valid = 0u;
    init_calls = 0u;
    assert(!gsm_live_peer_pcm_bts_tch_ready(&machine.mad2));
    gsm_live_peer_pcm_sync(&machine.mad2, 1, &bound,
                           fixture_init, fixture_source);
    assert(!bound && !machine.mad2.pcm_source && init_calls == 0u);

    machine.cobba_rf.radio.rx_assignment.valid = 1u;
    init_calls = 0u;
    assert(gsm_live_peer_pcm_bts_tch_ready(&machine.mad2));
    gsm_live_peer_pcm_sync(&machine.mad2, 1, &bound,
                           fixture_init, fixture_source);
    assert(bound && machine.mad2.pcm_source == fixture_source);
    assert(init_calls == 1u);

    machine.cobba_rf.radio.native_channel.tn++;
    gsm_live_peer_pcm_sync(&machine.mad2, 1, &bound,
                           fixture_init, fixture_source);
    assert(bound && machine.mad2.pcm_source == fixture_source);

    machine.cobba_rf.bts.assignment_generation++;
    gsm_live_peer_pcm_sync(&machine.mad2, 1, &bound,
                           fixture_init, fixture_source);
    assert(!bound && !machine.mad2.pcm_source);
    machine.cobba_rf.bts.assignment_generation--;
    machine.cobba_rf.radio.rx_assignment.locked = 0u;
    gsm_live_peer_pcm_sync(&machine.mad2, 1, &bound,
                           fixture_init, fixture_source);
    assert(!bound && !machine.mad2.pcm_source);

    machine.cobba_rf.radio.rx_assignment.locked = 1u;
    machine.cobba_rf.bts_locked = 0;
    assert(!gsm_live_peer_pcm_bts_tch_ready(&machine.mad2));
    gsm_live_peer_pcm_sync(&machine.mad2, 1, &bound,
                           fixture_init, fixture_source);
    assert(!bound && !machine.mad2.pcm_source);

    /* A firmware-side event can claim ACTIVE while the physical TCH is gone;
     * that state alone must never recreate the host source. */
    machine.cobba_rf.bts_locked = 1;
    machine.mad2.pcm_source = NULL;
    init_calls = 0u;
    gsm_live_peer_pcm_sync(&machine.mad2, 1, &bound,
                           fixture_init, fixture_source);
    assert(bound && machine.mad2.pcm_source == fixture_source);
    assert(init_calls == 1u);
}

static void test_captured_binding_clock(void)
{
    Dct3Machine machine;
    int bound = 0, fds[2];
    char text[256];
    install_valid_tch(&machine);
    machine.mad2.rtc_mono = 999999u; /* Main has advanced beyond the grant. */
    assert(pipe(fds) == 0);
    fflush(stdout);
    int saved = dup(STDOUT_FILENO);
    assert(saved >= 0 && dup2(fds[1], STDOUT_FILENO) >= 0);
    close(fds[1]);
    gsm_live_peer_pcm_sync_named_at(&machine.mad2, 1, &bound,
        fixture_init, fixture_source, "captured-pcm", 1234u);
    fflush(stdout);
    assert(dup2(saved, STDOUT_FILENO) >= 0);
    close(saved);
    ssize_t n = read(fds[0], text, sizeof text - 1u);
    assert(n > 0); text[n] = '\0'; close(fds[0]);
    assert(bound && machine.mad2.pcm_source == fixture_source);
    assert(strstr(text, "cycle=1234\n") && !strstr(text, "999999"));
}

/* Review fix 1: the readiness cache keys the 64-bit sequences at
 * full width. A live sequence of 0x100000000 must not alias a later
 * cleared (zero) sequence onto the cached ready verdict. */
static void test_sequence_key_full_width(void)
{
    Dct3Machine machine;

    install_valid_tch(&machine);
    machine.cobba_rf.radio.rx_assignment.source_seq = 0x100000000ull;
    assert(gsm_live_peer_pcm_bts_tch_ready(&machine.mad2) == 1);
    machine.cobba_rf.radio.rx_assignment.source_seq = 0u;
    assert(gsm_live_peer_pcm_bts_tch_ready(&machine.mad2) == 0);
    machine.cobba_rf.radio.rx_assignment.source_seq = 3u;
    machine.cobba_rf.radio.rx_assignment.transaction_seq = 0x100000000ull;
    assert(gsm_live_peer_pcm_bts_tch_ready(&machine.mad2) == 1);
    machine.cobba_rf.radio.rx_assignment.transaction_seq = 0u;
    assert(gsm_live_peer_pcm_bts_tch_ready(&machine.mad2) == 0);
}

int main(void)
{
    test_disabled_path_does_no_work();
    test_bts_tch_gate_and_detach();
    test_captured_binding_clock();
    test_sequence_key_full_width();
    return 0;
}
