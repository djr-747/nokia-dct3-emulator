/* T2: per-instance Nokia port hooks. Two C54x cores in one process,
 * stepped alternately, must route PORTR/PORTW to their OWN hosts via
 * c54x_set_port_hooks — never to the other instance and never to the
 * legacy global pair while instance hooks are installed. A third core
 * without instance hooks proves the global fallback still works. */
#include "calypso_c54x.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern uint16_t (*nokia_port_read_hook)(uint16_t pa, uint16_t pc);
extern void (*nokia_port_write_hook)(uint16_t pa, uint16_t val, uint16_t pc);

static int fails;
#define CHECK(tag, cond) do { if (!(cond)) { \
    printf("FAIL port-hooks %s\n", tag); ++fails; } } while (0)

typedef struct Host {
    uint16_t read_value;
    unsigned reads;
    unsigned writes;
    uint16_t last_write_val;
    uint16_t last_write_pa;
} Host;

static uint16_t host_read(void *op, uint16_t pa, uint16_t pc)
{
    Host *h = op;
    (void)pc;
    ++h->reads;
    return (uint16_t)(h->read_value + pa);
}
static void host_write(void *op, uint16_t pa, uint16_t val, uint16_t pc)
{
    Host *h = op;
    (void)pc;
    ++h->writes;
    h->last_write_pa = pa;
    h->last_write_val = val;
}

static unsigned g_global_reads, g_global_writes;
static uint16_t global_read(uint16_t pa, uint16_t pc)
{
    (void)pc;
    ++g_global_reads;
    return (uint16_t)(0xC000 + pa);
}
static void global_write(uint16_t pa, uint16_t val, uint16_t pc)
{
    (void)pa; (void)val; (void)pc;
    ++g_global_writes;
}

static uint16_t api_a[0x2000], api_b[0x2000], api_c[0x2000];

static void seed(C54xState *s, uint16_t *api)
{
    memset(s, 0, sizeof *s);
    memset(api, 0, 0x2000 * sizeof *api);
    s->api_ram = api;
    s->running = true;
    s->sp = 0x2000;
    s->bk = 64;
    s->pc = 0x1000;
    s->ar[2] = 0x0040;
    s->prog[0x1000] = 0x7482; /* PORTR PA, *AR2 */
    s->prog[0x1001] = 0x0021; /* PA = 0x21 */
    s->prog[0x1002] = 0x7582; /* PORTW *AR2, PA */
    s->prog[0x1003] = 0x0022; /* PA = 0x22 */
    s->prog[0x1004] = 0xF495; /* NOP */
}

int main(void)
{
    static C54xState sa, sb, sc;
    Host ha = {0xAA00, 0, 0, 0, 0};
    Host hb = {0xBB00, 0, 0, 0, 0};

    unsetenv("DSP54_JIT");   /* interpreter arm, like the lockstep tests */
    nokia_port_read_hook = global_read;
    nokia_port_write_hook = global_write;

    seed(&sa, api_a);
    seed(&sb, api_b);
    seed(&sc, api_c);
    c54x_set_port_hooks(&sa, host_read, host_write, &ha);
    c54x_set_port_hooks(&sb, host_read, host_write, &hb);
    /* sc: no instance hooks -> legacy global fallback */

    /* Interleave instruction by instruction. */
    CHECK("A PORTR ran", c54x_run(&sa, 1) == 1);
    CHECK("B PORTR ran", c54x_run(&sb, 1) == 1);
    CHECK("C PORTR ran", c54x_run(&sc, 1) == 1);
    CHECK("A got own value", sa.data[0x40] == 0xAA21);
    CHECK("B got own value", sb.data[0x40] == 0xBB21);
    CHECK("C got global value", sc.data[0x40] == 0xC021);
    CHECK("A PORTW ran", c54x_run(&sa, 1) == 1);
    CHECK("B PORTW ran", c54x_run(&sb, 1) == 1);
    CHECK("C PORTW ran", c54x_run(&sc, 1) == 1);
    CHECK("A host saw own write", ha.writes == 1 && ha.last_write_pa == 0x22 &&
          ha.last_write_val == 0xAA21);
    CHECK("B host saw own write", hb.writes == 1 && hb.last_write_pa == 0x22 &&
          hb.last_write_val == 0xBB21);
    CHECK("A reads once", ha.reads == 1);
    CHECK("B reads once", hb.reads == 1);
    /* The global pair served ONLY the hook-less third core. */
    CHECK("global reads only for C", g_global_reads == 1);
    CHECK("global writes only for C", g_global_writes == 1);

    if (fails) {
        printf("c54x_port_hooks: %d FAIL\n", fails);
        return 1;
    }
    puts("c54x_port_hooks: two-instance routing + global fallback PASS");
    return 0;
}
