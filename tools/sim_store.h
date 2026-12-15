/* POSIX adapter for portable cards. Firmware and the library never see paths. */
#ifndef DCT3_SIM_STORE_H
#define DCT3_SIM_STORE_H
#include "lib/gsm_sim/gsm_sim.h"

enum { SIM_PATH_SIZE = 1024, SIM_NAME_SIZE = 128, SIM_LIST_MAX = 256 };
typedef struct {
    char path[SIM_PATH_SIZE];    /* empty until a card has a native backing file */
    uint64_t stamp;              /* refuse to overwrite a file changed elsewhere */
    uint32_t saved_writes;
    int imported;
} SimStore;
typedef struct {
    char name[SIM_LIST_MAX][SIM_NAME_SIZE];
    unsigned count;
    int truncated;
} SimFileList;

const char *sim_store_root(void);
const char *sim_store_error(void);
int sim_store_list(SimFileList *list);
int sim_store_path(char out[SIM_PATH_SIZE], const char *name, int create);
int sim_store_read(SimStore *store, SimCard *card, const char *path);
int sim_store_new(SimStore *store, SimCard *card, const char *profile);
int sim_store_dirty(const SimStore *store, const SimCard *card);
/* NULL updates only the mounted file if it still matches our last read.
 * A path creates a new file exclusively. Only success rebinds the store. */
int sim_store_write(SimStore *store, const SimCard *card, const char *path);

#endif
