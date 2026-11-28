/* Ordinary SDL input only: reset once, then close the rebuilt window. */
#define _GNU_SOURCE
#include <SDL.h>
#include <dlfcn.h>
#include <stdio.h>
#include <string.h>

int SDL_PollEvent(SDL_Event *event)
{
    static int (*real_poll)(SDL_Event *);
    static unsigned polls;
    if (!real_poll) real_poll = dlsym(RTLD_NEXT, "SDL_PollEvent");
    if (!event) return real_poll(event);
    ++polls;
    if (polls == 12u || polls == 15u) {
        memset(event, 0, sizeof *event);
        event->type = polls == 12u ? SDL_KEYDOWN : SDL_KEYUP;
        event->key.state = polls == 12u ? SDL_PRESSED : SDL_RELEASED;
        event->key.keysym.sym = SDLK_r;
        event->key.keysym.scancode = SDL_SCANCODE_R;
        fprintf(stderr, "[threaded-boundary-input] reset-%s\n",
                polls == 12u ? "down" : "up");
        return 1;
    }
    if (polls == 40u) {
        memset(event, 0, sizeof *event);
        event->type = SDL_QUIT;
        return 1;
    }
    return real_poll(event);
}
