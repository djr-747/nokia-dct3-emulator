#include "calypso_c54x.h"
#include "calypso_c54x_native.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(name, test) do { if (!(test)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, name); ++fails; } } while (0)
static C54xNativeCache cache;
static C54xState state, oracle;
static C54xJitBlock block;
static struct Fixture {
    unsigned before, retired, semantics, stop_before, stop_after;
    int stop_result, clear, reenter, legacy, change_next;
    unsigned nested_depth;
    uintptr_t return_pc;
    uint16_t last_op;
} fixture;

static int before(void *opaque, const C54xJitBlock *source, unsigned index)
{
    CHECK("frame argument", opaque == &fixture);
    CHECK("immutable source", source != &block && source->pc == block.pc);
    CHECK("ordered index", index == fixture.before);
    fixture.return_pc = (uintptr_t)__builtin_return_address(0);
    fixture.before++;
    if (index >= block.len || source->recs[index].op != block.recs[index].op ||
        source->recs[index].op2 != block.recs[index].op2)
        return 0;
    if (fixture.change_next && index == 0) block.recs[1].op = 0x1086;
    if (fixture.clear) { fixture.clear = 0; c54x_native_clear(&cache); }
    if (fixture.reenter) {
        int untouched = 117;
        fixture.reenter = 0;
        /* The actual bindings are supplied below through a stable copy. */
        extern C54xNativeBindings native_bindings;
        CHECK("busy slot falls back", !c54x_native_run(&cache, &block, &state,
            &fixture, 1, &native_bindings, fixture.legacy, &untouched));
        CHECK("busy result untouched", untouched == 117);
    }
    if (fixture.nested_depth) {
        struct Fixture saved = fixture;
        C54xJitBlock saved_block = block;
        unsigned depth = fixture.nested_depth;
        memset(&fixture, 0, sizeof fixture);
        fixture.nested_depth = depth - 1;
        block.pc = (uint16_t)(block.pc + C54X_NATIVE_SETS);
        extern C54xNativeBindings native_bindings;
        int result = 117;
        int entered = c54x_native_run(&cache, &block, &state, &fixture, 1,
                                       &native_bindings, 0, &result);
        CHECK("nested collision admission", entered == (depth > 1));
        CHECK("nested collision result", result == (depth > 1 ? 1 : 117));
        block = saved_block;
        fixture = saved;
    }
    return fixture.stop_before != fixture.before;
}

static int retire(void *opaque, int consumed)
{
    CHECK("retire frame", opaque == &fixture);
    CHECK("retire consumed", consumed == 1);
    ++fixture.retired;
    return fixture.stop_after == fixture.retired ? fixture.stop_result : 1;
}

static int semantic(C54xState *s, uint16_t op, int consumed)
{
    CHECK("semantic arguments", s == &state && consumed == 1);
    fixture.semantics++;
    fixture.last_op = op;
    return op == 0x1086 ? -7 : 1;
}

C54xNativeBindings native_bindings = {
    .before = before, .retire = retire,
    .semantic = {[C54X_KLASS_CASE1] = semantic},
};

static void seed(unsigned klass, uint16_t op, unsigned len)
{
    memset(&fixture, 0, sizeof fixture);
    memset(&block, 0, sizeof block);
    block.valid = 1;
    block.pc = 0x1000;
    block.len = (uint8_t)len;
    for (unsigned i = 0; i < len; ++i)
        block.recs[i] = (C54xJitRec){.op = op, .klass = (uint8_t)klass};
}

static int run(unsigned count)
{
    int result = 91;
    CHECK("native entry ran", c54x_native_run(&cache, &block, &state,
        &fixture, count, &native_bindings, fixture.legacy, &result));
    return result;
}

static void check_rx(void)
{
    uintptr_t address = (uintptr_t)cache.slots[0].memory;
    CHECK("generated return address", fixture.return_pc >= address &&
        fixture.return_pc < address + cache.slots[0].size);
    FILE *maps = fopen("/proc/self/maps", "r");
    CHECK("maps open", maps != NULL);
    char line[1024], permissions[8];
    int found = 0;
    if (!maps) return;
    while (fgets(line, sizeof line, maps)) {
        unsigned long lo, hi;
        if (sscanf(line, "%lx-%lx %7s", &lo, &hi, permissions) == 3 &&
            address >= lo && address < hi) {
            found = 1;
            CHECK("code RX without W", permissions[0] == 'r' &&
                permissions[1] == '-' && permissions[2] == 'x');
        }
    }
    fclose(maps);
    CHECK("code mapping found", found);
}

static void control_cases(void)
{
    seed(C54X_KLASS_CASE1, 0x1085, 32);
    CHECK("full block", run(32) == 1 && fixture.retired == 32 && fixture.semantics == 32);
    check_rx();
    for (unsigned n = 1; n <= 32; ++n) {
        memset(&fixture, 0, sizeof fixture);
        CHECK("budget cut", run(n) == 1 && fixture.retired == n && fixture.before == n);
    }
    memset(&fixture, 0, sizeof fixture);
    fixture.stop_before = 3;
    CHECK("guard cut", run(32) == 0 && fixture.retired == 2 && fixture.before == 3);
    for (int result = -1; result <= 0; ++result) {
        memset(&fixture, 0, sizeof fixture);
        fixture.stop_after = 4; fixture.stop_result = result;
        CHECK("retirement cut", run(32) == result && fixture.retired == 4);
    }
    seed(C54X_KLASS_CASE1, 0x1086, 1);
    CHECK("negative handler normalized", run(1) == -1 && !fixture.retired);
    seed(C54X_KLASS_CASE1, 0x1085, 4);
    fixture.reenter = 1;
    CHECK("reentry outer completes", run(4) == 1 && fixture.retired == 4);
    memset(&fixture, 0, sizeof fixture);
    fixture.clear = 1;
    CHECK("deferred clear completes", run(4) == 1 && fixture.retired == 4);
    CHECK("deferred mapping released", !cache.slots[0].memory);
    seed(C54X_KLASS_CASE1, 0x1085, 4);
    fixture.change_next = 1;
    CHECK("changed source partial deopt", run(4) == 0 && fixture.retired == 1);
    CHECK("stale mapping discarded", !cache.slots[0].memory);
    memset(&fixture, 0, sizeof fixture);
    CHECK("changed source recompiled", run(4) == -1 && fixture.retired == 1 &&
        fixture.last_op == 0x1086);
    c54x_native_clear(&cache);
    seed(C54X_KLASS_CASE1, 0x1085, 1);
    CHECK("head source initial", run(1) == 1);
    seed(C54X_KLASS_CASE1, 0x1086, 1);
    CHECK("head source stale deopt", run(1) == 0 && !fixture.retired);
    memset(&fixture, 0, sizeof fixture);
    CHECK("head source recompiled", run(1) == -1 && !fixture.retired);
    c54x_native_clear(&cache);
    seed(C54X_KLASS_NOP, 0xF495, 1);
    CHECK("NOP native", run(1) == 1 && fixture.retired == 1 && !fixture.semantics);
    unsigned before_count = fixture.before;
    int result = 123;
    CHECK("zero budget declines", !c54x_native_run(&cache, &block, &state,
        &fixture, 0, &native_bindings, 0, &result));
    block.recs[0].klass = C54X_KLASS_CASE2;
    block.recs[0].op = 0x2085;
    c54x_native_clear(&cache);
    CHECK("missing handler declines", !c54x_native_run(&cache, &block, &state,
        &fixture, 1, &native_bindings, 0, &result));
    CHECK("decline no effects", result == 123 && fixture.before == before_count);
    uint8_t bytes[128]; memset(bytes, 0xA5, sizeof bytes);
    seed(C54X_KLASS_MAX, 0xF586, 1);
    CHECK("bounded emitter fails closed", c54x_native_emit(bytes, 32, &block, &native_bindings, 0) == 0);
    for (unsigned i = 32; i < sizeof bytes; ++i) CHECK("emitter bound", bytes[i] == 0xA5);
    c54x_native_clear(&cache);
}

static uint64_t random_bits(uint64_t *x)
{
    *x ^= *x << 13; *x ^= *x >> 7; *x ^= *x << 17;
    return *x;
}

static void arithmetic_cases(void)
{
    const uint64_t edge[] = {0, 1, UINT64_MAX, 0x7FFFFFFFFF, 0x8000000000,
        0xFFFFFFFFFF, 0x10000000000, 0x8000000000000000ULL};
    uint64_t rng = 0x52A613E7;
    memset(&oracle, 0, sizeof oracle);
    oracle.running = true;
    oracle.st1 = ST1_INTM;
    for (unsigned variant = 0; variant < 8; ++variant) {
        c54x_native_clear(&cache);
        unsigned kind = variant & 3u;
        uint16_t op = (uint16_t)(0xF486u | ((kind & 1u) << 8) | (kind >> 1));
        seed(kind < 2 ? C54X_KLASS_MAX : C54X_KLASS_MIN, op, 1);
        for (unsigned n = 0; n < 4096; ++n) {
            oracle.pc = 0x1000; oracle.prog[0x1000] = op;
            oracle.a = (int64_t)(n < 64 ? edge[n / 8] : random_bits(&rng));
            oracle.b = (int64_t)(n < 64 ? edge[n % 8] : random_bits(&rng));
            oracle.st0 = (uint16_t)random_bits(&rng);
            state.a = oracle.a; state.b = oracle.b; state.st0 = oracle.st0;
            int equal40 = ((uint64_t)state.a & 0xFFFFFFFFFFULL) ==
                          ((uint64_t)state.b & 0xFFFFFFFFFFULL);
            memset(&fixture, 0, sizeof fixture);
            fixture.legacy = variant >= 4;
            CHECK("native arithmetic completed", run(1) == 1);
            CHECK("interpreter arithmetic", c54x_run(&oracle, 1) == 1);
            /* The optional legacy mode differs only at a normalized tie. */
            if (fixture.legacy && equal40) oracle.st0 &= ~ST0_C;
            CHECK("arithmetic parity", state.a == oracle.a && state.b == oracle.b && state.st0 == oracle.st0);
        }
    }
    c54x_native_clear(&cache);
    puts("native MAX/MIN: 32768 interpreter comparisons (including legacy ties)");
}

#include "test_c54x_native_guard.h"
#include "test_c54x_native_cache.h"

int main(void)
{
#if defined(__linux__) && defined(__x86_64__) && defined(__LP64__) && !defined(__EMSCRIPTEN__)
    control_cases();
    arithmetic_cases();
    generated_guard_cases();
    cache_retention_cases();
    printf("c54x native: %s\n", fails ? "FAIL" : "PASS");
    return fails != 0;
#else
    puts("c54x native: unavailable on this host; records retained");
    return 0;
#endif
}
