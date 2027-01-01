/* Test-only SDL mouse events. Trigger one click per boot milestone from
 * the bounded test log. No access to the emulator's internal state. */
#define _GNU_SOURCE
#include <SDL.h>
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int SDL_PollEvent(SDL_Event *event)
{
    static const struct { const char *marker; int y; } clicks[] = {
        {"[gui] GUIPWROFF:", 430},             /* switch ignition on */
        {"REG-BTS stage=COMPLETE ", 430},     /* park, keep the radio on */
        {"=== stopped: POWER-OFF ", 430},     /* restart with ignition */
        {"REG-BTS stage=COMPLETE ", 500},     /* lift the handset */
    };
    static int (*poll)(SDL_Event *);
    static unsigned index;
    static int down;
    static FILE *log;
    if (!poll) poll = dlsym(RTLD_NEXT, "SDL_PollEvent");
    if (!poll) abort();
    if (!event || index >= sizeof clicks / sizeof *clicks) return poll(event);
    if (!log) {
        const char *path = getenv("GUI_6090_INPUT_LOG");
        if (!path || !(log = fopen(path, "r"))) abort();
    }
    if (!down) {
        char line[1024];
        fflush(stdout);
        clearerr(log);
        do {
            if (!fgets(line, sizeof line, log)) return poll(event);
        } while (strncmp(line, clicks[index].marker, strlen(clicks[index].marker)));
        fprintf(stderr, "[vehicle-click] %u\n", index);
    }
    memset(event, 0, sizeof *event);
    down = !down;
    event->type = down ? SDL_MOUSEBUTTONDOWN : SDL_MOUSEBUTTONUP;
    event->button.button = SDL_BUTTON_LEFT;
    event->button.state = down ? SDL_PRESSED : SDL_RELEASED;
    event->button.x = 450;
    event->button.y = clicks[index].y;
    if (!down) ++index;
    return 1;
}
