/* Test-only ordinary SDL input, controlled by a private FIFO. Commands:
 * D dials 700002; A presses F1; R presses F12; Q closes the window.
 * The coordinator uses only BTS registration and remote network milestones.
 * No MCU/DSP pointers, handset RAM or call-adapter access. Never linked into
 * production. The fixture owns no extra thread. */
#define _GNU_SOURCE
#include <SDL.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

/* Some stdbuf implementations replace LD_PRELOAD. The fixture supplies its
 * own line buffering so coordinators can launch the emulator directly. */
__attribute__((constructor)) static void input_line_buffering(void)
{
    setvbuf(stdout,NULL,_IOLBF,0);
}

static uint64_t input_now(void)
{
    struct timespec time;
    if (clock_gettime(CLOCK_MONOTONIC, &time)) return 0;
    return (uint64_t)time.tv_sec*1000000000u+(uint64_t)time.tv_nsec;
}

static int input_key(SDL_Event *event, SDL_Keycode key, int down)
{
    memset(event,0,sizeof *event);
    event->type=down ? SDL_KEYDOWN : SDL_KEYUP;
    event->key.state=down ? SDL_PRESSED : SDL_RELEASED;
    event->key.keysym.sym=key;
    /* No unresolved SDL calls: LD_PRELOAD also reaches gdb/storage Python,
     * neither of which links SDL. Only the emulator calls this fixture. */
    event->key.keysym.scancode=key==SDLK_0 ? SDL_SCANCODE_0 : key==SDLK_1 ? SDL_SCANCODE_1 :
                              key==SDLK_8 ? SDL_SCANCODE_8 :
                              key==SDLK_F12 ? SDL_SCANCODE_F12 : SDL_SCANCODE_F1;
    fprintf(stderr,"[sdl-network-key] host=%d state=%s\n",(int)key,down ? "down" : "up");
    return 1;
}

int SDL_PollEvent(SDL_Event *event)
{
    /* gui_sdl.c intentionally flips the keyboard's digit rows spatially:
     * host 1 -> phone 7, host 8 -> phone 2. This spells phone 700002. */
    static const SDL_Keycode dial[]={SDLK_1,SDLK_0,SDLK_0,SDLK_0,SDLK_0,SDLK_8,SDLK_F1};
    static int (*real_poll)(SDL_Event *);
    static int initialized,fd=-1,held;
    static unsigned index,count;
    static char command;
    static uint64_t next_poll,next_edge;
    if (!real_poll) real_poll=dlsym(RTLD_NEXT,"SDL_PollEvent");
    if (!event) return real_poll ? real_poll(event) : 0;
    if (!initialized) {
        const char *path=getenv("DCT3_NETWORK_INPUT_FIFO");
        struct stat details;
        initialized=1;
        if (path && path[0]=='/') fd=open(path,O_RDONLY|O_NONBLOCK|O_CLOEXEC|O_NOFOLLOW);
        if (fd>=0 && (fstat(fd,&details) || !S_ISFIFO(details.st_mode) ||
                      details.st_uid!=getuid() || (details.st_mode&0077))) {
            close(fd); fd=-1;
        }
    }
    if (fd<0 || !real_poll) goto failed;
    uint64_t now=input_now();
    if (count && now>=next_edge) {
        SDL_Keycode key=command=='D' ? dial[index] : command=='R' ? SDLK_F12 : SDLK_F1;
        held=!held;
        next_edge=now+(command=='A' && held ? 400000000u : 200000000u);
        if (!held && ++index==count) count=0;
        return input_key(event,key,held);
    }
    if (!count && now>=next_poll) {
        ssize_t n;
        next_poll=now+100000000u; /* At most ten nonblocking reads/sec. */
        n=read(fd,&command,1);
        if (n==1 && command=='Q') {
            memset(event,0,sizeof *event); event->type=SDL_QUIT;
            fprintf(stderr,"[sdl-network-key] normal window close\n");
            return 1;
        }
        if (n==1 && (command=='D' || command=='A' || command=='R')) {
            count=command=='D' ? sizeof dial/sizeof dial[0] : 1u;
            index=0; held=0; next_edge=now;
        } else if (n==1 || (n<0 && errno!=EAGAIN && errno!=EINTR)) goto failed;
    }
    return real_poll(event);
failed:
    fprintf(stderr,"[sdl-network-key] private FIFO or command unavailable\n");
    memset(event,0,sizeof *event); event->type=SDL_QUIT; return 1;
}
