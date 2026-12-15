#pragma once

#include "board.h"

/* The worker owns one board. Other builds use the inline clock. */
#ifdef DCT3_MU4_WORKER
struct Dsp54Mu4Controller;
typedef struct Mu4Worker Mu4Worker;
Mu4Worker *mu4_worker_create(uint32_t interval);
void mu4_worker_destroy(Mu4Worker *worker);
Mu4Worker *mu4_board_worker(const Mu4Board *board);
void mu4_board_set_issued_due(Mu4Board *board, uint64_t due);
void mu4_worker_sync(Mu4Worker *worker, struct Dsp54Mu4Controller *controller);
bool mu4_worker_schedule(Mu4Worker *worker, struct Dsp54Mu4Controller *controller,
                         uint64_t now);
#endif
