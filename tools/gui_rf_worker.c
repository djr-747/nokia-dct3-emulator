#include "gui_rf_worker.h"
#include <SDL.h>
#include <stdlib.h>

struct GuiRfWorker {
    SDL_Thread *thread;
    SDL_mutex *mutex;
    SDL_cond *ready;
    int stop, active;
    unsigned input_head, input_count, output_head, output_count;
    uint64_t input_dropped, output_dropped;
    GuiRfFftJob input[GUI_RF_WORKER_DEPTH];
    GuiRfFftResult output[GUI_RF_WORKER_DEPTH];
};

static int worker_run(void *opaque)
{
    GuiRfWorker *w = opaque;
    GuiRfFftJob job;
    GuiRfFftResult result;
    double re[GUI_RF_FFT_N], im[GUI_RF_FFT_N];
    SDL_LockMutex(w->mutex);
    for (;;) {
        while (!w->stop && !w->input_count)
            SDL_CondWait(w->ready, w->mutex);
        if (w->stop) {
            SDL_UnlockMutex(w->mutex);
            break;
        }
        job = w->input[w->input_head];
        w->input_head = (w->input_head + 1u) % GUI_RF_WORKER_DEPTH;
        --w->input_count;
        w->active = 1;
        SDL_UnlockMutex(w->mutex);
        /* Transform owns only this thread's workspace. */
        for (unsigned n = 0; n < job.count; ++n) {
            re[n] = job.i[n]; im[n] = job.q[n];
        }
        (void)gui_rf_fft_power(re, im, job.count, result.db);
        result.stamp = job.stamp;
        result.count = job.count;
        SDL_LockMutex(w->mutex);
        if (w->output_count == GUI_RF_WORKER_DEPTH) {
            w->output_head = (w->output_head + 1u) % GUI_RF_WORKER_DEPTH;
            --w->output_count;
            ++w->output_dropped;
        }
        w->output[(w->output_head + w->output_count) % GUI_RF_WORKER_DEPTH] = result;
        ++w->output_count;
        w->active = 0;
    }
    return 0;
}

GuiRfWorker *gui_rf_worker_create(void)
{
    GuiRfWorker *w = calloc(1, sizeof *w);
    if (!w) return NULL;
    w->mutex = SDL_CreateMutex();
    w->ready = SDL_CreateCond();
    if (w->mutex && w->ready)
        w->thread = SDL_CreateThreadWithStackSize(worker_run, "rf-fft", 256u * 1024u, w);
    if (!w->thread) {
        gui_rf_worker_destroy(w);
        return NULL;
    }
    return w;
}

void gui_rf_worker_destroy(GuiRfWorker *w)
{
    if (!w) return;
    if (w->thread) {
        SDL_LockMutex(w->mutex);
        w->stop = 1;
        SDL_CondSignal(w->ready);
        SDL_UnlockMutex(w->mutex);
        SDL_WaitThread(w->thread, NULL);
    }
    if (w->ready) SDL_DestroyCond(w->ready);
    if (w->mutex) SDL_DestroyMutex(w->mutex);
    free(w);
}

int gui_rf_worker_submit(GuiRfWorker *w, const GuiRfFftJob *job)
{
    if (!w || !job || job->count < GUI_RF_FFT_MIN_SAMPLES ||
        job->count > GUI_RF_FFT_N || SDL_TryLockMutex(w->mutex) != 0)
        return 0;
    if (w->input_count == GUI_RF_WORKER_DEPTH) {
        w->input_head = (w->input_head + 1u) % GUI_RF_WORKER_DEPTH;
        --w->input_count;
        ++w->input_dropped;
    }
    w->input[(w->input_head + w->input_count) % GUI_RF_WORKER_DEPTH] = *job;
    ++w->input_count;
    SDL_CondSignal(w->ready);
    SDL_UnlockMutex(w->mutex);
    return 1;
}

int gui_rf_worker_take(GuiRfWorker *w, GuiRfFftResult *result,
                       uint64_t *input_dropped, uint64_t *output_dropped)
{
    int available;
    if (!w || !result || SDL_TryLockMutex(w->mutex) != 0)
        return 0;
    if (input_dropped) *input_dropped = w->input_dropped;
    if (output_dropped) *output_dropped = w->output_dropped;
    available = w->output_count != 0;
    if (available) {
        *result = w->output[w->output_head];
        w->output_head = (w->output_head + 1u) % GUI_RF_WORKER_DEPTH;
        --w->output_count;
    }
    SDL_UnlockMutex(w->mutex);
    return available;
}

int gui_rf_worker_idle(GuiRfWorker *w)
{
    int idle;
    if (!w) return 1;
    if (SDL_TryLockMutex(w->mutex) != 0) return 0;
    idle = !w->input_count && !w->output_count && !w->active;
    SDL_UnlockMutex(w->mutex);
    return idle;
}
