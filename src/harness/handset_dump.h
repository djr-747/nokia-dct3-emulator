#ifndef DCT3_HARNESS_HANDSET_DUMP_H
#define DCT3_HARNESS_HANDSET_DUMP_H

#include <stddef.h>
#include "models/model.h"

#define HANDSET_FLASH_SUFFIX ".fls"
#define HANDSET_NVRAM_SUFFIX "-nvram.bin"

typedef enum {
    HANDSET_DUMP_FAILED,
    HANDSET_DUMP_FLASH_ONLY,
    HANDSET_DUMP_FLASH_AND_NVRAM,
    HANDSET_DUMP_NVRAM_FAILED
} HandsetDumpResult;

/* Export flash and its optional settings partition. Each file is replaced
 * independently. NVRAM_FAILED means the full flash was already committed.
 * On failure errno describes the failed operation. Serial EEPROM is separate. */
HandsetDumpResult handset_dump(const char *prefix, const MemMap *map,
                               const uint8_t *memory, size_t size);

#endif
