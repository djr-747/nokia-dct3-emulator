/* Host-only SDL fixture. Batch one key click (keyboard or physical Navi
 * mouse hit), focus-loss release or 5510 chords, then quit. */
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
    // QWERTY shell. Click plus, release Shift before each punctuation
    // button, then press keypad plus. Coordinates use the 75% SDL shell.
    enum { PLUS, STAR, SHIFT, KP_PLUS };
    static const struct { int button, down; } npm5[] = {
        {PLUS,1}, {PLUS,0},
        {SHIFT,1}, {PLUS,1}, {SHIFT,0}, {PLUS,0},
        {SHIFT,1}, {STAR,1}, {SHIFT,0}, {STAR,0},
        {KP_PLUS,1}, {KP_PLUS,0},
    };
    const unsigned count = BATCH_SOURCE == 3 ? sizeof npm5 / sizeof *npm5 : 2;
    if (BATCH_SOURCE == 3 && polls >= 20u && phase < count) {
        const int button = npm5[phase].button, down = npm5[phase].down;
        memset(event, 0, sizeof *event);
        if (button == SHIFT || button == KP_PLUS) {
            event->type = down ? SDL_KEYDOWN : SDL_KEYUP;
            event->key.state = down ? SDL_PRESSED : SDL_RELEASED;
            event->key.keysym.sym = button == SHIFT ? SDLK_LSHIFT : SDLK_KP_PLUS;
            event->key.keysym.scancode = button == SHIFT ? SDL_SCANCODE_LSHIFT : SDL_SCANCODE_KP_PLUS;
        } else {
            event->type = down ? SDL_MOUSEBUTTONDOWN : SDL_MOUSEBUTTONUP;
            event->button.button = SDL_BUTTON_LEFT;
            event->button.x = button == STAR ? 101 : 384;
            event->button.y = button == STAR ? 158 : 161;
        }
        ++phase;
        return 1;
    }
    if (BATCH_SOURCE != 3 && polls >= 20u && phase < 2u) {
        memset(event, 0, sizeof *event);
        if (BATCH_SOURCE == 1) {
            event->type = phase ? SDL_MOUSEBUTTONUP : SDL_MOUSEBUTTONDOWN;
            event->button.button = SDL_BUTTON_LEFT;
            /* Center of the pinned 3310 shell's physical Navi key. */
            event->button.x = 143;
            event->button.y = 368;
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
    if (phase == count && polls >= 24u) {
        memset(event, 0, sizeof *event);
        event->type = SDL_QUIT;
        ++phase;
        return 1;
    }
    return real_poll(event);
}
