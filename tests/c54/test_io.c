#include <assert.h>
#include "c54.h"

typedef struct {
    uint64_t event;
    unsigned reads, writes;
    uint16_t value, extra;
} Device;

static void output(void *context, C54 *cpu, uint16_t port, uint16_t value)
{
    Device *device = context;
    assert(port == 9 && value == 6);
    assert(cpu->pc == 1 && cpu->cycles == 1);
    ++device->writes;
    c54_end_grant(cpu, device->event);
}

static uint16_t input(void *context, C54 *cpu, uint16_t port)
{
    Device *device = context;
    assert(port == 0x27 && cpu->pc == 4 && cpu->cycles == 4);
    ++device->reads;
    c54_wait(cpu, device->extra);
    return device->value;
}

int main(void)
{
    const uint16_t code[] = {
        0xe806, 0x75f8, 0x0008, 0x0009, /* A = 6, PORTW AL, 9 */
        0x74f8, 0x0010, 0x0027,         /* PORTR 0x27, AR0 */
        0xf495
    };
    Device first = { .value = 0x72, .event = UINT64_MAX };
    Device second = { .value = 0x35, .event = 3, .extra = 4 };
    C54Bus bus = { .fetch = { .words = code, .count = 8 },
                   .read_io = input, .write_io = output, .context = &first };
    C54Bus other = bus;
    other.context = &second;
    C54 a, b;
    c54_reset(&a, &bus, 0);
    c54_reset(&b, &other, 0);

    /* Consecutive 7/2 grants supply 3 clocks, then 4. */
    assert(c54_run_until(&a, 3) == C54_STOP_DEADLINE);
    assert(a.pc == 4 && a.retired == 1 && a.remaining == 1);
    assert(first.writes == 1 && !first.reads && !second.writes);
    assert(c54_run_until(&b, 15) == C54_STOP_EVENT);
    assert(b.cycles == 3 && b.remaining == 1 && b.retired == 1);
    assert(c54_run_until(&a, 7) == C54_STOP_DEADLINE);
    assert(a.ar[0] == 0x72 && a.retired == 3 && !a.remaining);
    assert(first.writes == 1 && first.reads == 1);

    assert(c54_run_until(&b, 5) == C54_STOP_DEADLINE);
    assert(b.ar[0] == 0x35 && b.remaining == 6 && b.retired == 2);
    assert(c54_run_to_boundary(&b, 5) == C54_STOP_DEADLINE);
    assert(b.remaining == 6 && b.cycles == 5);
    assert(c54_step(&b) == C54_STOP_DEADLINE);
    assert(b.cycles == 11 && b.retired == 3 && b.pc == 7);
    assert(second.reads == 1 && second.writes == 1);

    /* A deadline can also be moved to the very clock of the write. */
    second = (Device){ .event = 1 };
    c54_reset(&b, &other, 0);
    assert(c54_run_until(&b, 6) == C54_STOP_EVENT);
    assert(b.cycles == 1 && b.remaining == 3 && b.pc == 4);
    assert(c54_run_to_boundary(&b, 2) == C54_STOP_DEADLINE);
    assert(b.cycles == 4 && b.retired == 2 && second.writes == 1);
    c54_reset(&b, &other, 0);
    assert(c54_run_to_boundary(&b, 9) == C54_STOP_EVENT);
    assert(b.cycles == 4 && b.retired == 2 && second.writes == 2);
    return 0;
}
