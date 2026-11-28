#include "calypso_c54x_native.h"
#include <string.h>

#if defined(__linux__) && defined(__x86_64__) && defined(__LP64__) && !defined(__EMSCRIPTEN__)
#include <sys/mman.h>
#include <unistd.h>

static void release_slot(C54xNativeSlot *slot)
{
    if (slot->memory) munmap(slot->memory, slot->size);
    memset(slot, 0, sizeof *slot);
}

static int same_tag(const C54xJitBlock *a, const C54xJitBlock *b)
{
    if (!a->valid || !b->valid || a->pc != b->pc || a->xpc != b->xpc ||
        a->page1 != b->page1 || a->ovly != b->ovly || a->len != b->len)
        return 0;
    /* Each emitted instruction validates its immutable source at use.
     * A rejection discards the mapping below. Scanning cached metadata for
     * instructions beyond this grant duplicates work without authorizing
     * execution of any actual program word. */
    return 1;
}

static int same_bindings(const C54xNativeBindings *a,
                          const C54xNativeBindings *b)
{
    if (a->before != b->before || a->retire != b->retire ||
        a->fast_before != b->fast_before || a->legacy_maxmin != b->legacy_maxmin)
        return 0;
    for (unsigned i = 0; i <= C54X_KLASS_XC; ++i)
        if (a->semantic[i] != b->semantic[i]) return 0;
    return 1;
}

static C54xNativeSlot *select_slot(C54xNativeCache *cache,
                                    const C54xJitBlock *block,
                                    const C54xNativeBindings *bindings, int legacy)
{
    unsigned base = (block->pc & (C54X_NATIVE_SETS - 1u)) * C54X_NATIVE_WAYS;
    C54xNativeSlot *victim = NULL;
    for (unsigned way = 0; way < C54X_NATIVE_WAYS; ++way) {
        C54xNativeSlot *slot = &cache->slots[base + way];
        if (slot->entry && slot->legacy_maxmin == legacy &&
            same_tag(&slot->source, block) && same_bindings(&slot->bindings, bindings))
            return slot; /* A matching active entry still declines below. */
        if (slot->busy) continue;
        /* Prefer the first empty way, otherwise the least recently used
         * inactive mapping. Busy immutable sources must stay at their address. */
        if (!victim || (victim->entry &&
                        (!slot->entry || slot->last_used < victim->last_used)))
            victim = slot;
    }
    return victim;
}

static int compile_slot(C54xNativeSlot *slot, const C54xJitBlock *block,
                          const C54xNativeBindings *bindings, int legacy)
{
    uint8_t code[32768];
    size_t used = c54x_native_emit(code, sizeof code, block, bindings, legacy);
    long page = sysconf(_SC_PAGESIZE);
    if (!used || page <= 0) return 0;
    size_t size = ((used + (size_t)page - 1u) / (size_t)page) * (size_t)page;
    void *memory = mmap(NULL, size, PROT_READ | PROT_WRITE,
                        MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (memory == MAP_FAILED) return 0;
    memcpy(memory, code, used);
    if (mprotect(memory, size, PROT_READ | PROT_EXEC) != 0) {
        munmap(memory, size);
        return 0;
    }
    slot->memory = memory;
    slot->size = size;
    slot->entry = (C54xNativeEntry)memory;
    slot->source = *block;
    slot->bindings = *bindings;
    slot->legacy_maxmin = legacy;
    return 1;
}

/* Keep cache policy out of the owner's instruction loop under LTO. */
__attribute__((noinline))
int c54x_native_run(C54xNativeCache *cache, const C54xJitBlock *block,
                     struct C54xState *state, void *frame, unsigned count,
                     const C54xNativeBindings *bindings, int legacy, int *result)
{
    if (!cache || !block || !block->valid || !state || !frame || !bindings ||
        !bindings->before || !bindings->retire || !result || !count ||
        !block->len || block->len > C54X_JIT_BLOCK_MAX) return 0;
    legacy = !!legacy;
    C54xNativeSlot *slot = select_slot(cache, block, bindings, legacy);
    if (!slot || slot->busy) return 0;
    if (!slot->entry || slot->legacy_maxmin != legacy ||
        !same_tag(&slot->source, block) || !same_bindings(&slot->bindings, bindings)) {
        release_slot(slot);
        if (!compile_slot(slot, block, bindings, legacy)) return 0;
    }
    slot->last_used = ++cache->clock;
    slot->busy++;
    *result = slot->entry(frame, state, count, &slot->source);
    slot->busy--;
    if (*result == C54X_NATIVE_STALE) {
        *result = 0;
        slot->discard = 1;
    }
    if (slot->discard) release_slot(slot);
    return 1;
}

void c54x_native_clear(C54xNativeCache *cache)
{
    if (!cache) return;
    for (unsigned i = 0; i < C54X_NATIVE_SLOTS; ++i) {
        C54xNativeSlot *slot = &cache->slots[i];
        if (slot->busy) slot->discard = 1;
        else release_slot(slot);
    }
    cache->clock = 0;
}
#else
int c54x_native_run(C54xNativeCache *cache, const C54xJitBlock *block,
                     struct C54xState *state, void *frame, unsigned count,
                     const C54xNativeBindings *bindings, int legacy, int *result)
{
    (void)cache; (void)block; (void)state; (void)frame; (void)count;
    (void)bindings; (void)legacy; (void)result;
    return 0;
}
void c54x_native_clear(C54xNativeCache *cache) { (void)cache; }
#endif
