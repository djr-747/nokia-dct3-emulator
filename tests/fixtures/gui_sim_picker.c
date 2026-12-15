/* Exercise the real SDL tray entirely through host input. Linux test only. */
#define _GNU_SOURCE
#include <SDL.h>
#include <dlfcn.h>
#include <stdio.h>
#include <string.h>

typedef struct { int x, y; const char *text; } Action;
#define COPY_AS(s) {45, 124, NULL}, {0, 0, s}, {SDLK_RETURN, 0, NULL}
static const Action actions[] = {
    {SDLK_F9, 0, NULL},
    COPY_AS("Z-original"),
    {216, 174, NULL}, COPY_AS("A-Optus"),
    {130, 174, NULL}, COPY_AS("B-Telstra"),
    {45, 93, NULL},                /* remove */
    {45, 229, NULL},               /* first saved card */
    {195, 93, NULL},               /* save */
    COPY_AS("C-copy"),
    {195, 320, NULL},              /* second page */
    {45, 229, NULL},               /* Z-original */
    COPY_AS("D-original"),
    {SDLK_ESCAPE, 0, NULL}
};

int SDL_PollEvent(SDL_Event *event)
{
    static int (*real_poll)(SDL_Event *);
    static unsigned polls, index;
    if (!real_poll) real_poll = dlsym(RTLD_NEXT, "SDL_PollEvent");
    SDL_Window *window = SDL_GetWindowFromID(1);
    if (!event || !window || ++polls < 12) return real_poll(event);
    memset(event, 0, sizeof *event);
    if (index == SDL_arraysize(actions)) {
        ++index;
        fprintf(stderr, "[tray-input] finished\n");
        event->type = SDL_QUIT;
        return 1;
    }
    if (index > SDL_arraysize(actions)) return real_poll(event);
    const Action *a = actions + index++;
    if (a->text) {
        event->type = SDL_TEXTINPUT;
        SDL_strlcpy(event->text.text, a->text, sizeof event->text.text);
    } else if (a->y) {
        int width;
        SDL_GetWindowSize(window, &width, NULL);
        event->type = SDL_MOUSEBUTTONDOWN;
        event->button.button = SDL_BUTTON_LEFT;
        event->button.x = width - 268 + a->x;
        event->button.y = a->y;
    } else {
        event->type = SDL_KEYDOWN;
        event->key.state = SDL_PRESSED;
        event->key.keysym.sym = a->x;
        if (a->x == SDLK_F9) event->key.keysym.mod = KMOD_SHIFT;
    }
    return 1;
}
