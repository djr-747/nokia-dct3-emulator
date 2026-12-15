#ifndef GSM_LIVE_PEER_GUI_QUEUE_H
#define GSM_LIVE_PEER_GUI_QUEUE_H

#include "gui.h"
#include <stdbool.h>
#include <stdint.h>

/* Main -> domain requests. The main thread is the sole producer and the
 * executing domain is the sole consumer. Host publication must not admit
 * an action before the worker reaches its captured guest submission time. */
#define GSM_LIVE_PEER_GUI_QUEUE_CAP 64u
typedef struct GsmLivePeerGuiQueue {
    struct {
        GuiCosimAction action;
        uint64_t cycle;
    } slots[GSM_LIVE_PEER_GUI_QUEUE_CAP];
    uint64_t head, tail;
    unsigned overflow;
} GsmLivePeerGuiQueue;

/* Lifecycle operation: caller must have stopped/parked the domain. Pending
 * requests belong to the old guest timeline and must not cross a rebuild. */
static inline void gsm_live_peer_gui_queue_reset(GsmLivePeerGuiQueue *q)
{
    q->head = q->tail = 0u;
}

static inline int gsm_live_peer_gui_queue_push(GsmLivePeerGuiQueue *q,
                                  const GuiCosimAction *action, uint64_t cycle)
{
    uint64_t tail = __atomic_load_n(&q->tail, __ATOMIC_RELAXED);
    uint64_t head = __atomic_load_n(&q->head, __ATOMIC_ACQUIRE);
    if (tail - head >= GSM_LIVE_PEER_GUI_QUEUE_CAP) {
        ++q->overflow;
        return 0;
    }
    q->slots[tail % GSM_LIVE_PEER_GUI_QUEUE_CAP].action = *action;
    q->slots[tail % GSM_LIVE_PEER_GUI_QUEUE_CAP].cycle = cycle;
    __atomic_store_n(&q->tail, tail + 1u, __ATOMIC_RELEASE);
    return 1;
}

static inline int gsm_live_peer_gui_queue_take_due(GsmLivePeerGuiQueue *q,
                                       uint64_t cycle, GuiCosimAction *action)
{
    uint64_t head = __atomic_load_n(&q->head, __ATOMIC_RELAXED);
    uint64_t tail = __atomic_load_n(&q->tail, __ATOMIC_ACQUIRE);
    if (head == tail || q->slots[head % GSM_LIVE_PEER_GUI_QUEUE_CAP].cycle > cycle)
        return 0;
    *action = q->slots[head % GSM_LIVE_PEER_GUI_QUEUE_CAP].action;
    __atomic_store_n(&q->head, head + 1u, __ATOMIC_RELEASE);
    return 1;
}

static inline bool gsm_live_peer_gui_queue_due(const GsmLivePeerGuiQueue *q,
                                               uint64_t cycle)
{
    uint64_t head = __atomic_load_n(&q->head, __ATOMIC_RELAXED);
    uint64_t tail = __atomic_load_n(&q->tail, __ATOMIC_ACQUIRE);
    return head != tail && q->slots[head % GSM_LIVE_PEER_GUI_QUEUE_CAP].cycle <= cycle;
}

#endif
