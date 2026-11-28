/* Colliding heads must retain code independently of the cheap record cache.
 * These checks inspect semantic keys as mmap may reuse a released address. */
static int cache_alternate_semantic(C54xState *s, uint16_t op, int consumed)
{
    CHECK("alternate semantic arguments", s == &state && op == 0x1085 && consumed == 1);
    return -7;
}

static void cache_retention_cases(void)
{
    c54x_native_clear(&cache);
    seed(C54X_KLASS_CASE1, 0x1085, 1);
    CHECK("initial binding executes", run(1) == 1);
    void *original = cache.slots[0].memory;
    C54xNativeBindings alternate = native_bindings;
    alternate.semantic[C54X_KLASS_CASE1] = cache_alternate_semantic;
    memset(&fixture, 0, sizeof fixture);
    int result = 117;
    CHECK("changed binding executes correct handler", c54x_native_run(&cache, &block,
        &state, &fixture, 1, &alternate, 0, &result) && result == -1 && !fixture.retired);
    memset(&fixture, 0, sizeof fixture);
    CHECK("original binding returns to retained handler", run(1) == 1 && fixture.retired == 1);
    CHECK("original binding retains mapping", cache.slots[0].memory == original);
    c54x_native_clear(&cache);
    const unsigned ways = C54X_NATIVE_WAYS;
    for (unsigned i = 0; i < ways; ++i) {
        seed(C54X_KLASS_CASE1, 0x1085, 1);
        block.pc = (uint16_t)(0x1000u + i * C54X_NATIVE_SETS);
        CHECK("colliding head compiles", run(1) == 1);
    }
    for (unsigned i = 0; i < ways; ++i)
        CHECK("colliding head retained", cache.slots[i].entry &&
            cache.slots[i].source.pc == 0x1000u + i * C54X_NATIVE_SETS);
    void *first = cache.slots[0].memory;
    seed(C54X_KLASS_CASE1, 0x1085, 1);
    CHECK("hot head executes", run(1) == 1);
    CHECK("hot head reuses mapping", cache.slots[0].memory == first);
    seed(C54X_KLASS_CASE1, 0x1085, 1);
    block.pc = (uint16_t)(0x1000u + ways * C54X_NATIVE_SETS);
    CHECK("fifth collision executes", run(1) == 1);
    CHECK("MRU head preserved", cache.slots[0].source.pc == 0x1000u &&
        cache.slots[0].memory == first);
    CHECK("oldest inactive replaced", cache.slots[1].source.pc == block.pc);
    for (unsigned i = 2; i < ways; ++i)
        CHECK("other colliding heads preserved", cache.slots[i].source.pc ==
            0x1000u + i * C54X_NATIVE_SETS);
    c54x_native_clear(&cache);
    seed(C54X_KLASS_CASE1, 0x1085, 1);
    fixture.nested_depth = ways;
    CHECK("nested colliding outer completes", run(1) == 1 && fixture.retired == 1);
    for (unsigned i = 0; i < ways; ++i)
        CHECK("nested mapping lifetime", !cache.slots[i].busy &&
            cache.slots[i].source.pc == 0x1000u + i * C54X_NATIVE_SETS);
    seed(C54X_KLASS_CASE1, 0x1085, 1);
    block.pc = (uint16_t)(0x1000u + C54X_NATIVE_SETS - 1u);
    CHECK("last set executes", run(1) == 1);
    CHECK("last set populated", cache.slots[C54X_NATIVE_SLOTS - ways].entry != NULL);
    c54x_native_clear(&cache);
    for (unsigned i = 0; i < C54X_NATIVE_SLOTS; ++i)
        CHECK("clear covers every way", !cache.slots[i].entry && !cache.slots[i].memory);
    CHECK("clear resets recency", cache.clock == 0);
    puts("native cache: binding isolation, colliding-head retention, LRU, busy-way exhaustion, full clear");
}
