#include "gsm_live_peer_gui_queue.h"
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

typedef struct DelayedConsumer {
    GsmLivePeerGuiQueue queue;
    unsigned stage;
} DelayedConsumer;

static void wait_stage(DelayedConsumer *p, unsigned stage)
{
    for (unsigned n = 0; n < 10000u; ++n) {
        if (__atomic_load_n(&p->stage, __ATOMIC_ACQUIRE) == stage) return;
        usleep(1000);
    }
    assert(!"queue test timed out");
}

static void *delayed_consumer(void *opaque)
{
    DelayedConsumer *p = opaque;
    GuiCosimAction action;
    wait_stage(p, 1u);
    /* Host time advanced while the consumer was stopped; guest time did
     * not. Repeated reads before the request's deadline cannot consume it. */
    assert(!gsm_live_peer_gui_queue_take_due(&p->queue, 50u, &action));
    assert(!gsm_live_peer_gui_queue_take_due(&p->queue, 99u, &action));
    __atomic_store_n(&p->stage, 2u, __ATOMIC_RELEASE);
    wait_stage(p, 3u);
    assert(gsm_live_peer_gui_queue_take_due(&p->queue, 100u, &action));
    assert(action.code == GUI_COSIM_ACTION_MT_CALL_PAGE);
    assert(!strcmp(action.called_number, "+61412345678"));
    assert(!gsm_live_peer_gui_queue_take_due(&p->queue, 100u, &action));
    assert(gsm_live_peer_gui_queue_take_due(&p->queue, 101u, &action));
    assert(action.code == GUI_COSIM_ACTION_MT_SMS_SEND);
    assert(action.sms_text_len == 5u && !strcmp(action.sms_text, "hello"));
    assert(!gsm_live_peer_gui_queue_take_due(&p->queue, 101u, &action));
    return NULL;
}

int main(void)
{
    DelayedConsumer p = {0};
    GuiCosimAction action = {.code = GUI_COSIM_ACTION_MT_CALL_PAGE}, out;
    pthread_t consumer;
    strcpy(action.called_number, "+61412345678");
    assert(pthread_create(&consumer, NULL, delayed_consumer, &p) == 0);
    assert(gsm_live_peer_gui_queue_push(&p.queue, &action, 100u));
    memset(&action, 0, sizeof action); /* Producer storage is no longer live. */
    __atomic_store_n(&p.stage, 1u, __ATOMIC_RELEASE);
    wait_stage(&p, 2u);
    action.code = GUI_COSIM_ACTION_MT_SMS_SEND;
    action.sms_text_len = 5u;
    strcpy(action.sms_text, "hello");
    assert(gsm_live_peer_gui_queue_push(&p.queue, &action, 101u));
    __atomic_store_n(&p.stage, 3u, __ATOMIC_RELEASE);
    assert(pthread_join(consumer, NULL) == 0);

    /* Full and wrapped queues retain every accepted request in FIFO order. */
    for (unsigned round = 0; round < 3u; ++round) {
        for (unsigned n = 0; n < GSM_LIVE_PEER_GUI_QUEUE_CAP; ++n) {
            action.sms_text_len = n;
            assert(gsm_live_peer_gui_queue_push(&p.queue, &action, 200u + n));
        }
        assert(!gsm_live_peer_gui_queue_push(&p.queue, &action, 1000u));
        for (unsigned n = 0; n < GSM_LIVE_PEER_GUI_QUEUE_CAP; ++n) {
            assert(!gsm_live_peer_gui_queue_take_due(&p.queue, 199u + n, &out));
            assert(gsm_live_peer_gui_queue_take_due(&p.queue, 200u + n, &out));
            assert(out.sms_text_len == n);
        }
    }
    assert(p.queue.overflow == 3u);
    assert(gsm_live_peer_gui_queue_push(&p.queue, &action, 1000u));
    gsm_live_peer_gui_queue_reset(&p.queue); /* Joined lifecycle boundary. */
    assert(!gsm_live_peer_gui_queue_take_due(&p.queue, 1000u, &out));
    action.code = GUI_COSIM_ACTION_AUDIO_MODE;
    assert(gsm_live_peer_gui_queue_push(&p.queue, &action, 1u));
    assert(gsm_live_peer_gui_queue_take_due(&p.queue, 1u, &out));
    assert(out.code == GUI_COSIM_ACTION_AUDIO_MODE && p.queue.overflow == 3u);
    puts("live-peer GUI queue: PASS");
    return 0;
}
