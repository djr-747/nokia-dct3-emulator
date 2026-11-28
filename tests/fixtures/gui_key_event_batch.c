/* Host-only SDL fixture. Batch one key click (keyboard or physical Navi
 * mouse hit) or focus-loss release, then quit; never touch emulator state. */
#define _GNU_SOURCE
#include <SDL.h>
#include <dlfcn.h>
#include <stdio.h>
#include <string.h>
#ifndef BATCH_SOURCE
#define BATCH_SOURCE 0
#endif

int SDL_PollEvent(SDL_Event *event)
{
    static int (*real_poll)(SDL_Event *);
    static unsigned polls, phase;
    if (!real_poll)
        real_poll = dlsym(RTLD_NEXT, "SDL_PollEvent");
    if (!event) return real_poll(event);
    ++polls;
    if (polls >= 20u && phase < 2u) {
        memset(event, 0, sizeof *event);
        if (BATCH_SOURCE == 1) {
            event->type = phase ? SDL_MOUSEBUTTONUP : SDL_MOUSEBUTTONDOWN;
            event->button.button = SDL_BUTTON_LEFT;
            /* Center of the pinned 3310 shell's physical Navi key. */
            event->button.x = 147;
            event->button.y = 355;
        } else if (BATCH_SOURCE == 2 && phase) {
            event->type = SDL_WINDOWEVENT;
            event->window.event = SDL_WINDOWEVENT_FOCUS_LOST;
        } else {
            event->type = phase ? SDL_KEYUP : SDL_KEYDOWN;
            event->key.state = phase ? SDL_RELEASED : SDL_PRESSED;
            event->key.keysym.sym = SDLK_RETURN;
            event->key.keysym.scancode = SDL_SCANCODE_RETURN;
        }
        fprintf(stderr, "[batch-input] phase=%u poll=%u\n", phase, polls);
        ++phase;
        return 1;
    }
    if (phase == 2u && polls >= 24u) {
        memset(event, 0, sizeof *event);
        event->type = SDL_QUIT;
        ++phase;
        return 1;
    }
    return real_poll(event);
}
