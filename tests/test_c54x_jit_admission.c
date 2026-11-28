#include "calypso_c54x.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

static C54xState state, before_state;
static uint16_t api[0x2000];
static volatile unsigned quiet_queries;
static unsigned failures, force_fbwatch;
extern char *__real_getenv(const char *);
char *__wrap_getenv(const char *name)
{
    if (!strcmp(name, "CALYPSO_ORPHAN") || !strcmp(name, "CALYPSO_FBWATCH")) {
        ++quiet_queries;
        return force_fbwatch && !strcmp(name, "CALYPSO_FBWATCH") ? "1" : NULL;
    }
    return __real_getenv(name);
}

static void edge(void *opaque, int space, int access, uint32_t address, uint16_t value)
{
    (void)opaque; (void)space; (void)access; (void)address; (void)value;
    ++failures;
}

static void seed(void)
{
    memset(&state, 0, sizeof state);
    state.api_ram = api;
    state.running = true;
    state.st1 = ST1_INTM;
    state.pc = 0x1000;
    state.prog[0x1000] = 0xF495;
}

int main(int argc, char **argv)
{
    static const char *names[] = {"repeat", "arming", "repeat count", "delay",
        "stopped", "idle", "edge observer", "PC barrier", "effectful fetch"};
    if (argc > 1) {
        force_fbwatch = 1;
        seed(); c54x_run(&state, 0); before_state = state;
        int executed = 0;
        int result = c54x_jit_try_block(&state, &executed, 1, 0);
        if (result || executed || memcmp(&state, &before_state, sizeof state)) {
            fprintf(stderr, "FAIL observer quiet guard: result=%d executed=%d\n", result, executed);
            return 1;
        }
        return 0;
    }
    seed();
    c54x_run(&state, 0); /* Resolve process diagnostic policy without an instruction. */
    for (unsigned kind = 0; kind < sizeof names / sizeof *names; ++kind) {
        seed();
        switch (kind) {
        case 0: state.rpt_active = true; break;
        case 1: state.rpt_arming = true; break;
        case 2: state.rpt_count = 1; break;
        case 3: state.delay_slots = 1; break;
        case 4: state.running = false; break;
        case 5: state.idle = true; break;
        case 6: state.edge_hook = edge; break;
        case 7: state.pc = 0x25D2; break;
        case 8: state.c542 = true; break;
        }
        before_state = state;
        quiet_queries = 0;
        int executed = 0;
        int result = c54x_jit_try_block(&state, &executed, 1, 0);
        if (result || executed || quiet_queries || memcmp(&state, &before_state, sizeof state)) {
            fprintf(stderr, "FAIL admission %s: result=%d executed=%d quiet_queries=%u\n",
                    names[kind], result, executed, quiet_queries);
            ++failures;
        }
    }
    seed(); quiet_queries = 0; force_fbwatch = 0;
    int executed = 0;
    int result = c54x_jit_try_block(&state, &executed, 1, 0);
    if (result != 1 || executed != 1 || state.pc != 0x1001) {
        fprintf(stderr, "FAIL eligible admission: result=%d executed=%d pc=%04X quiet_queries=%u\n",
                result, executed, state.pc, quiet_queries);
        ++failures;
    }
    pid_t child = fork();
    if (child == 0) { execl(argv[0], argv[0], "watch", (char *)NULL); _exit(127); }
    int status = 0;
    if (child < 0 || waitpid(child, &status, 0) != child || !WIFEXITED(status) || WEXITSTATUS(status)) {
        fprintf(stderr, "FAIL observer quiet guard child\n");
        ++failures;
    }
    printf("c54x admission: %s (9 no-effect/no-query declines, eligible quiet check retained)\n",
           failures ? "FAIL" : "PASS");
    return failures != 0;
}
