#include "c54.h"
#include "memory.h"
#include "condition.h"
#include "interrupt.h"
#include "poll.h"
#include "generated/decode.inc"

void c54_reset(C54 *cpu, const C54Bus *bus, uint16_t pc)
{
    *cpu = (C54){ .pc = pc, .bus = bus };
}

void c54_interrupt(C54 *cpu, uint16_t lines)
{
    cpu->ifr |= lines;
    arbitrate(cpu);
}

void c54_nmi(C54 *cpu)
{
    cpu->nmi = 1;
    arbitrate(cpu);
}

void c54_stall(C54 *cpu, uint64_t clocks)
{
    uint64_t room = UINT64_MAX - cpu->cycles;
    cpu->cycles += clocks > room ? room : clocks;
}

/* Keep the extension rules constant at each generated issue site. */
#if defined(__GNUC__) || defined(__clang__)
#define C54_FETCH_INLINE static inline __attribute__((always_inline))
#else
#define C54_FETCH_INLINE static inline
#endif

C54_FETCH_INLINE bool fetch_word(const C54 *cpu, uint16_t pc, uint16_t *value)
{
    const C54Fetch *span = &cpu->bus->fetch;
    uint32_t address = ((uint32_t)cpu->xpc << 16) | pc;
    uint32_t offset = address - span->first;
    if (offset >= span->count) {
        if (!cpu->bus->map_fetch)
            return false;
        cpu->bus->map_fetch(cpu->bus->context, address);
        offset = address - span->first;
        if (offset >= span->count)
            return false;
    }
    *value = span->words[offset];
    return true;
}

/* Fetch the whole instruction before address updates or bus writes. A zero
 * length means an extension was unmapped. The issue site supplies constant
 * flags, so ordinary one-word instructions need no extension checks. */
C54_FETCH_INLINE unsigned fetch_extensions(const C54 *cpu, unsigned flags,
                                        uint16_t *extra, uint16_t *literal)
{
    unsigned words = 1;
    if (flags & D_ADDRESS) {
        if (!fetch_word(cpu, (uint16_t)(cpu->pc + words), extra))
            return 0;
        ++words;
    }
    if (flags & D_LITERAL) {
        if (cpu->repeat_cached)
            *literal = cpu->repeat_literal;
        else if (!fetch_word(cpu, (uint16_t)(cpu->pc + words), literal))
            return 0;
        ++words;
    }
    return words;
}
#undef C54_FETCH_INLINE

/* The opcode has already made its changes. Only charge outstanding clocks
 * on subsequent calls, even if the instruction words have since changed. */
static inline void finish(C54 *cpu, unsigned clocks, uint64_t deadline)
{
    uint64_t available = deadline - cpu->cycles;
    if (clocks > available) {
        cpu->remaining = (uint32_t)(clocks - available);
        cpu->cycles = deadline;
    } else {
        cpu->cycles += clocks;
        cpu->remaining = 0;
        if (cpu->entering)
            cpu->entering = 0;
        else
            ++cpu->retired;
    }
}

int c54_in_stable_poll(const C54 *cpu)
{
    int64_t reload;
    return poll_match(cpu, &reload) != 0;
}

C54Stop c54_run_until(C54 *cpu, uint64_t deadline)
{
    if (deadline <= cpu->cycles)
        return C54_STOP_DEADLINE;
    cpu->limit = deadline;
    if (cpu->remaining)
        finish(cpu, cpu->remaining, deadline);
    if (!cpu->idle && deadline - cpu->cycles >= 6)
        poll_advance(cpu, deadline - cpu->cycles);
    while (cpu->cycles < cpu->limit) {
        if ((cpu->ifr & cpu->imr) || cpu->nmi || cpu->idle) {
            arbitrate(cpu);
            if (cpu->entering) {
                finish(cpu, cpu->remaining, cpu->limit);
                continue;
            }
            if (cpu->idle) {
                cpu->cycles = cpu->limit;
                break;
            }
        }
        uint32_t repeat = cpu->repeat;
        uint16_t word;
        if (cpu->repeat_cached)
            word = cpu->repeat_word;
        else if (!fetch_word(cpu, cpu->pc, &word))
            return C54_STOP_UNMAPPED;
        const unsigned d = (word >> 8) & 1u;
        const unsigned s = (word >> 9) & 1u;
        const uint16_t direct_sp = cpu->sp;
        uint16_t extra = 0, literal = 0, next;
        unsigned op, flags, words, cost, delay;
        C54Sample current;

        /* Each generated case goes straight to a handler. Its break joins
         * the shared retirement path at the end of this switch. */
#define ISSUE(handler, mode) do {                                               \
            op = D_##handler;                                                   \
            flags = (mode);                                                     \
            words = fetch_extensions(cpu, flags, &extra, &literal);             \
            if (!words) return C54_STOP_UNMAPPED;                               \
            next = (uint16_t)(cpu->pc + words);                                 \
            cost = cpu->repeat_cached ? 1 : words;                              \
            delay = cpu->delay;                                                 \
            current = (C54Sample){                                              \
                .acc = { cpu->acc[0], cpu->acc[1] }, .tag = cpu->cycles + 1u,   \
                .st0 = cpu->st0, .bio = cpu->bio,                               \
            };                                                                  \
            goto issue_##handler;                                               \
        } while (0)
        switch (word >> 8) {
#include "generated/dispatch.inc"
#undef ISSUE
        default:
        unsupported:
            return C54_STOP_UNSUPPORTED;
#include "ops/transfer.inc"
#include "ops/multiply.inc"
#include "ops/repeat.inc"
#include "ops/branch.inc"
#include "ops/addsub.inc"
#include "ops/move.inc"
#include "ops/call.inc"
#include "ops/io.inc"
#include "ops/system.inc"
#include "ops/program.inc"
#include "ops/logic.inc"
#include "ops/shifted.inc"
#include "ops/accumulator.inc"
#include "ops/dual.inc"
#include "ops/parallel.inc"
        }
        cpu->history[cpu->cycles & 1u] = current;
        cpu->direct_sp = direct_sp;
        if (cpu->intm_guard)
            --cpu->intm_guard;
        if (cpu->xc && op != D_XC)
            cpu->xc = words < cpu->xc ? cpu->xc - words : 0;
        if (delay) {
            if (words < delay)
                cpu->delay = (uint8_t)(delay - words);
            else {
                cpu->delay = 0;
                cpu->xpc = cpu->target_page;
                next = cpu->target;
            }
        }
        /* A repeated instruction keeps its opcode and optional literal.
         * Address modification and device accesses still run on every issue. */
        if (repeat) {
            if (repeat > 1 && !(flags & (D_ADDRESS | D_ONCE))) {
                cpu->repeat = repeat - 1;
                cpu->repeat_word = word;
                cpu->repeat_literal = literal;
                cpu->repeat_cached = 1;
                next = cpu->pc;
            } else {
                cpu->repeat = 0;
                cpu->repeat_cached = 0;
            }
        }
        /* REA names the final word, which can be an extension. */
        if ((cpu->st1 & C54_BRAF) && (uint16_t)(next - 1) == cpu->rea &&
            !cpu->repeat_cached) {
            if (cpu->brc--)
                next = cpu->rsa;
            else
                cpu->st1 &= ~C54_BRAF;
        }
        cpu->pc = next;
        cost += cpu->remaining;
        if (cost == 1 && cpu->cycles < cpu->limit) {
            ++cpu->cycles;
            ++cpu->retired;
        } else {
            finish(cpu, cost, cpu->limit);
        }
    }
    return cpu->limit < deadline ? C54_STOP_EVENT : C54_STOP_DEADLINE;
}

C54Stop c54_run_to_boundary(C54 *cpu, uint64_t deadline)
{
    if (deadline <= cpu->cycles)
        return C54_STOP_DEADLINE;
    C54Stop reason = c54_run_until(cpu, deadline);
    if (cpu->remaining)
        finish(cpu, cpu->remaining, UINT64_MAX);
    return reason;
}

C54Stop c54_step(C54 *cpu)
{
    const uint64_t start = cpu->retired;
    C54Stop reason = C54_STOP_DEADLINE;
    while (cpu->cycles < UINT64_MAX && cpu->retired == start) {
        reason = c54_run_to_boundary(cpu, cpu->cycles + 1);
        if (reason != C54_STOP_DEADLINE || cpu->idle)
            break;
    }
    return reason;
}
