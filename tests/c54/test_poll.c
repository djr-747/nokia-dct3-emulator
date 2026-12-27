#include <assert.h>
#include <stddef.h>
#include <string.h>
#include "c54.h"

typedef struct {
    C54 cpu;
    C54Bus bus;
    uint16_t code[6], a[256], b[256];
} Fixture;

static void prepare(Fixture *f, unsigned reg, unsigned dst, unsigned sign,
                    unsigned page, uint16_t pc, uint64_t clock)
{
    memset(f, 0, sizeof *f);
    f->code[0] = 0x0880 | (dst << 8) | reg;
    f->code[1] = 0xfa45 | (dst << 3);
    f->code[2] = pc;
    f->code[3] = 0x10f8 | (dst << 8);
    f->code[4] = 0x358;
    f->code[5] = 0xf495;
    f->bus.fetch = (C54Fetch){ .words = f->code, .first = (page << 16) | pc, .count = 6 };
    f->bus.read[2] = f->a;
    f->bus.read[3] = f->b;
    f->a[0x31] = f->b[0x58] = 0xfeab;
    C54 *c = &f->cpu;
    c54_reset(c, &f->bus, pc);
    c->xpc = page;
    c->target = 0xa5a5;
    c->target_page = 7;
    c->cycles = clock;
    c->sp = 0x17e0;
    c->ar[reg] = 0x231;
    c->acc[dst] = sign ? -341 : 0xfeab;
    c->acc[!dst] = -INT64_C(0x302010097);
    c->st0 = C54_TC | C54_OVA | C54_OVB;
    c->st1 = C54_CPL | (sign ? C54_SXM : 0);
    c->bio = 1;
    c->imr = 4;
}

static void compare(const C54 *a, const C54 *b)
{
    assert(!memcmp(a, b, offsetof(C54, limit)));
    assert(a->limit == b->limit && a->bus == b->bus);
    assert(a->direct_sp == b->direct_sp);
    for (unsigned i = 0; i < 2; ++i) {
        const C54Sample *x = a->history + i, *y = b->history + i;
        assert(x->acc[0] == y->acc[0] && x->acc[1] == y->acc[1]);
        assert(x->tag == y->tag && x->st0 == y->st0 && x->bio == y->bio);
    }
}

static void split(unsigned reg, unsigned dst, unsigned sign, unsigned page,
                  uint16_t pc, uint64_t clock)
{
    Fixture f;
    prepare(&f, reg, dst, sign, page, pc, clock);
    C54 begin = f.cpu;
    for (unsigned prefix = 0; prefix < 6; ++prefix) {
        if (prefix)
            assert(c54_run_until(&begin, clock + prefix) == C54_STOP_DEADLINE);
        assert(c54_in_stable_poll(&begin));
        C54 scalar = begin;
        for (unsigned budget = 1; budget <= 1152; ++budget) {
            uint64_t end = clock + prefix + budget;
            /* A one-clock deadline cannot admit a six-clock turn. */
            assert(c54_run_until(&scalar, end) == C54_STOP_DEADLINE);
            if (budget > 26 && budget % 53 && budget != 1152)
                continue;
            C54 batch = begin;
            assert(c54_run_until(&batch, end) == C54_STOP_DEADLINE);
            compare(&scalar, &batch);
        }
    }
}

static void check_inputs(void)
{
    Fixture f;
    prepare(&f, 3, 0, 1, 0, 0x710, 0);
    C54 *c = &f.cpu;
    assert(c54_in_stable_poll(c));
    for (unsigned i = 0; i < 5; ++i) {
        f.code[i] ^= 0x10;
        assert(!c54_in_stable_poll(c));
        f.code[i] ^= 0x10;
    }
    f.bus.fetch.count = 4;
    assert(!c54_in_stable_poll(c));
    f.bus.fetch.count = 6;
    f.bus.read[3] = NULL;
    assert(!c54_in_stable_poll(c));
    f.bus.read[3] = f.b;
    c->acc[0]++;
    assert(!c54_in_stable_poll(c));
    c->acc[0]--;
    c->st1 |= C54_BRAF;
    assert(!c54_in_stable_poll(c));
    c->st1 &= ~C54_BRAF;
    c->ifr = 4;
    assert(!c54_in_stable_poll(c));
    c->ifr = 0;
    assert(c54_run_until(c, 98) == C54_STOP_DEADLINE);
    assert(c->delay == 2 && c->remaining == 2 && c54_in_stable_poll(c));
    c->target_page = 1;
    assert(!c54_in_stable_poll(c));
    c->target_page = 0;
    /* A producer update between grants must reach the pending LD. */
    f.b[0x58]++;
    assert(!c54_in_stable_poll(c));
    assert(c54_run_until(c, 108) == C54_STOP_DEADLINE);
    assert(c->pc == 0x715 && !c->delay && c->acc[0] == -340);
}

static void long_deadline(void)
{
    Fixture f;
    prepare(&f, 7, 1, 1, 19, 0x12a1, 0);
    C54 *c = &f.cpu;
    /* UINT64_MAX = 6n + 3. The branch issued and owes one clock. */
    assert(c54_run_until(c, UINT64_MAX) == C54_STOP_DEADLINE);
    assert(c->retired == UINT64_MAX / 6 * 3 + 1);
    assert(c->pc == 0x12a4 && c->delay == 2 && c->remaining == 1);
    assert(c->cycles == UINT64_MAX && c->acc[1] == 0);
}

int main(void)
{
    for (unsigned reg = 0; reg < 8; ++reg)
        for (unsigned dst = 0; dst < 2; ++dst)
            for (unsigned sign = 0; sign < 2; ++sign) {
                split(reg, dst, sign, 0, 0x100 + 5 * reg, 5);
                split(reg, dst, sign, 1, 0xfffb, UINT32_MAX - 12u);
                split(reg, dst, sign, 64, 0, UINT64_MAX - 1157);
            }
    check_inputs();
    long_deadline();
    return 0;
}
