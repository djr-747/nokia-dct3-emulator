/* Private SDL worker. Only the owner thread applies samples to a machine. */
#ifndef DCT3_GUI_HOST_MONITOR_H
#define DCT3_GUI_HOST_MONITOR_H

#include "gui_host_inputs.h"

typedef struct {
    SDL_Thread *thread;
    SDL_sem *stop;
    unsigned enabled;
    SDL_SpinLock lock;
    SDL_atomic_t ready;
    GuiHostInputs pending;
} GuiHostMonitor;

static int SDLCALL gui_host_monitor_worker(void *opaque)
{
    GuiHostMonitor *monitor = opaque;
    do {
        GuiHostInputs inputs = gui_host_inputs_live(monitor->enabled);
        SDL_AtomicLock(&monitor->lock);
        monitor->pending = inputs;
        SDL_AtomicSet(&monitor->ready, 1);
        SDL_AtomicUnlock(&monitor->lock);
    } while (SDL_SemWaitTimeout(monitor->stop, 2000) == SDL_MUTEX_TIMEDOUT);
    return 0;
}

static bool gui_host_monitor_take(GuiHostMonitor *monitor, GuiHostInputs *inputs)
{
    if (!monitor->thread || !SDL_AtomicGet(&monitor->ready))
        return false;
    SDL_AtomicLock(&monitor->lock);
    *inputs = monitor->pending;
    SDL_AtomicSet(&monitor->ready, 0);
    SDL_AtomicUnlock(&monitor->lock);
    return true;
}

static bool gui_host_monitor_set(GuiHostMonitor *monitor, unsigned enabled)
{
    if (enabled == monitor->enabled)
        return true;
    if (monitor->thread) {
        SDL_SemPost(monitor->stop);
        SDL_WaitThread(monitor->thread, NULL);
        SDL_DestroySemaphore(monitor->stop);
    }
    *monitor = (GuiHostMonitor){.enabled = enabled};
    if (!enabled)
        return true;
    monitor->stop = SDL_CreateSemaphore(0);
    if (monitor->stop)
        monitor->thread = SDL_CreateThread(gui_host_monitor_worker, "dct3-sensors", monitor);
    if (monitor->thread)
        return true;
    fprintf(stderr, "GUI: cannot start host sensors (%s)\n", SDL_GetError());
    if (monitor->stop)
        SDL_DestroySemaphore(monitor->stop);
    *monitor = (GuiHostMonitor){0};
    return false;
}

#endif
