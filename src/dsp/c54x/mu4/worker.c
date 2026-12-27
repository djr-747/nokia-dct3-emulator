#define _GNU_SOURCE
#include "worker.h"
#include "../dsp54_accif.h"

#include <pthread.h>
#include <stdlib.h>

/* Only queue elapsed handset time. Join the firmware controller on each
 * board tick. Publish the HLE's state before any input,
 * in-flight serial exchange or already scheduled reply can observe it.
 * The queue length and timestamps, never host thread progress, decide
 * which service boundaries run together. */
enum { WINDOW_MS = 4 }; /* shorter than the HLE reply delay */
struct Mu4Worker {
    pthread_t thread;
    pthread_mutex_t lock;
    pthread_cond_t work, finished;
    bool stop;
    unsigned issued, completed;
    uint64_t interval;
    uint64_t ticks[WINDOW_MS];
    Dsp54Mu4Controller controller;
};

static void *run_board(void *opaque)
{
    Mu4Worker *w = opaque;
#ifdef __linux__
    (void)pthread_setname_np(pthread_self(), "dct3-mu4");
#endif
    pthread_mutex_lock(&w->lock);
    for (;;) {
        while (!w->stop && w->completed == w->issued)
            pthread_cond_wait(&w->work, &w->lock);
        if (w->stop)
            break;
        uint64_t rtc = w->ticks[w->completed];
        pthread_mutex_unlock(&w->lock);

        mu4_board_advance(w->controller.board, rtc);
        dsp54_mu4_controller_service(&w->controller, rtc);

        pthread_mutex_lock(&w->lock);
        if (++w->completed == w->issued)
            pthread_cond_signal(&w->finished);
    }
    pthread_mutex_unlock(&w->lock);
    return NULL;
}

Mu4Worker *mu4_worker_create(uint32_t interval)
{
    Mu4Worker *w = calloc(1, sizeof *w);
    if (!w)
        return NULL;
    w->interval = interval;
    if (pthread_mutex_init(&w->lock, NULL))
        goto failed;
    if (pthread_cond_init(&w->work, NULL))
        goto free_lock;
    if (pthread_cond_init(&w->finished, NULL))
        goto free_work;
    if (!pthread_create(&w->thread, NULL, run_board, w))
        return w;
    pthread_cond_destroy(&w->finished);
free_work:
    pthread_cond_destroy(&w->work);
free_lock:
    pthread_mutex_destroy(&w->lock);
failed:
    free(w);
    return NULL;
}

void mu4_worker_sync(Mu4Worker *w, Dsp54Mu4Controller *controller)
{
    if (!w || !w->issued)
        return;
    pthread_mutex_lock(&w->lock);
    while (w->completed != w->issued)
        pthread_cond_wait(&w->finished, &w->lock);
    if (controller)
        *controller = w->controller;
    mu4_board_set_issued_due(w->controller.board, 0);
    w->issued = w->completed = 0;
    pthread_mutex_unlock(&w->lock);
}

bool mu4_worker_schedule(Mu4Worker *w, Dsp54Mu4Controller *controller, uint64_t now)
{
    unsigned window = mu4_board_has_u301(controller->board) ? 1u : WINDOW_MS;
    if (w->issued && (w->issued == window || now - w->ticks[0] >= window * w->interval))
        mu4_worker_sync(w, controller);
    if (controller->count && controller->reply_due <= now)
        return false;
    if (now >= mu4_board_next_service(controller->board)) {
        pthread_mutex_lock(&w->lock);
        if (!w->issued)
            w->controller = *controller;
        w->ticks[w->issued++] = now;
        mu4_board_set_issued_due(controller->board, now + w->interval);
        pthread_cond_signal(&w->work);
        pthread_mutex_unlock(&w->lock);
    }
    return w->issued != 0;
}

void mu4_worker_destroy(Mu4Worker *w)
{
    if (!w)
        return;
    mu4_worker_sync(w, NULL);
    pthread_mutex_lock(&w->lock);
    w->stop = true;
    pthread_cond_signal(&w->work);
    pthread_mutex_unlock(&w->lock);
    pthread_join(w->thread, NULL);
    pthread_cond_destroy(&w->finished);
    pthread_cond_destroy(&w->work);
    pthread_mutex_destroy(&w->lock);
    free(w);
}
