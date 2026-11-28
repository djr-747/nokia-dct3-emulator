/* Normal SDL control input: enter caller, PAGE, hide panel, answer handset.
 * No firmware, peer, DSP, API or RAM access. Default 3310 shell geometry. */
#define _GNU_SOURCE
#include <SDL.h>
#include <dlfcn.h>
#include <stdio.h>
#include <string.h>

static void gui_mt_key(SDL_Event *e, SDL_Keycode key, SDL_Scancode scan,
                       int down)
{
    e->type = down ? SDL_KEYDOWN : SDL_KEYUP;
    e->key.state = down ? SDL_PRESSED : SDL_RELEASED;
    e->key.keysym.sym = key;
    e->key.keysym.scancode = scan;
}

static void gui_mt_click(SDL_Event *e, int x, int y, int down)
{
    e->type = down ? SDL_MOUSEBUTTONDOWN : SDL_MOUSEBUTTONUP;
    e->button.button = SDL_BUTTON_LEFT;
    e->button.state = down ? SDL_PRESSED : SDL_RELEASED;
    e->button.clicks = 1;
    e->button.x = x;
    e->button.y = y;
}

int SDL_PollEvent(SDL_Event *event)
{
    static int (*real_poll)(SDL_Event *);
    static unsigned polls, phase;
    static const unsigned due[] = {1200,1201,1205,1209,1210,1214,1215,2310,2316};
    static const char *const names[] = {
        "caller-field-down", "caller-field-up", "caller-text",
        "PAGE-down", "PAGE-up", "F6-hide-down", "F6-hide-up",
        "handset-F1-down", "handset-F1-up"
    };
    if (!real_poll) real_poll = dlsym(RTLD_NEXT, "SDL_PollEvent");
    if (!event) return real_poll(event);
    ++polls;
    if (phase < sizeof due / sizeof due[0] && polls >= due[phase]) {
        memset(event, 0, sizeof *event);
        if (phase == 0) {
            SDL_Window *window = SDL_GetWindowFromID(1);
            int w = 0, h = 0;
            if (window) SDL_GetWindowSize(window, &w, &h);
            fprintf(stderr, "[sdl-gui-mt] window=%dx%d expected-field=600,600 PAGE=850,598\n", w, h);
            if (w < 886 || h < 611) {
                fprintf(stderr, "[sdl-gui-mt] geometry mismatch; normal SDL_QUIT\n");
                event->type = SDL_QUIT;
                phase = sizeof due / sizeof due[0];
                return 1;
            }
        }
        switch (phase) {
        case 0: case 1: gui_mt_click(event, 600, 600, phase == 0); break;
        case 2:
            event->type = SDL_TEXTINPUT;
            strcpy(event->text.text, "+61412345678");
            break;
        case 3: case 4: gui_mt_click(event, 850, 598, phase == 3); break;
        case 5: case 6:
            gui_mt_key(event, SDLK_F6, SDL_SCANCODE_F6, phase == 5);
            break;
        default:
            gui_mt_key(event, SDLK_F1, SDL_SCANCODE_F1, phase == 7);
            break;
        }
        fprintf(stderr, "[sdl-keys] phase=%u poll=%u input=%s\n", phase, polls, names[phase]);
        ++phase;
        return 1;
    }
    return real_poll(event);
}
