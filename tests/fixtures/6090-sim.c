/* Drive the public SDL input path. Do not read or modify emulator state. */
#define _GNU_SOURCE
#include <SDL.h>
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    int x, y;
    const char *name;
} Input;

int SDL_PollEvent(SDL_Event *e)
{
    static const Input clicks[] = {
        {760, 15, NULL},                 /* SIM management */
        {801, 42, NULL},                 /* handset reader */
        {823, 173, NULL},                /* new Optus */
        {655, 93, NULL},                 /* remove */
        {655, 125, NULL}, {0, 0, "handset"}, {655, 125, NULL},
        {660, 41, NULL},                 /* radio reader */
        {730, 174, NULL},                /* new Telstra */
        {655, 125, NULL}, {0, 0, "radio"}, {655, 125, NULL},
        {801, 42, NULL},                 /* handset */
        {655, 93, NULL},                 /* insert saved handset card */
        {760, 15, NULL},                 /* close */
        {450, 430, NULL},                /* ignition */
        {760, 15, NULL},                 /* return to the live reader panel */
    };
    static int (*poll)(SDL_Event *);
    static unsigned index, waiting;
    static int up, armed;
    if (!poll) poll = dlsym(RTLD_NEXT, "SDL_PollEvent");
    if (!poll) abort();
    if (!e || index >= sizeof clicks / sizeof *clicks) return poll(e);
    if (!armed) {
        const char *path = getenv("GUI_6090_INPUT_LOG");
        fflush(stdout);
        FILE *log = path ? fopen(path, "r") : NULL;
        if (!log) abort();
        char line[1024];
        const char *marker = index ? "REG-BTS stage=COMPLETE " : "[gui] GUIPWROFF:";
        while (fgets(line, sizeof line, log)) {
            if (!strncmp(line, marker, strlen(marker))) {
                armed = 1;
                break;
            }
        }
        fclose(log);
        if (!armed) return poll(e);
    }
    if (waiting) { --waiting; return 0; }
    const Input *click = clicks + index;
    memset(e, 0, sizeof *e);
    if (click->name) {
        e->type = SDL_TEXTINPUT;
        snprintf(e->text.text, sizeof e->text.text, "%s", click->name);
    } else {
        e->type = up ? SDL_MOUSEBUTTONUP : SDL_MOUSEBUTTONDOWN;
        e->button.button = SDL_BUTTON_LEFT;
        e->button.state = up ? SDL_RELEASED : SDL_PRESSED;
        e->button.x = click->x;
        e->button.y = click->y;
        up = !up;
        if (up) return 1;
    }
    if (click->x == 450) armed = 0;
    fprintf(stderr, "[tray-input] %u\n", index++);
    waiting = 1;
    return 1;
}
