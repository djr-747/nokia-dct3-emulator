#define _POSIX_C_SOURCE 200809L
#include "harness/handset_dump.h"
#include "harness/staged_file.h"

#include <errno.h>
#include <limits.h>

static int save_region(const char *prefix, const char *suffix,
                       const uint8_t *data, size_t size)
{
    char path[PATH_MAX];
    int n = snprintf(path, sizeof path, "%s%s", prefix, suffix);
    if (n < 0 || (size_t)n >= sizeof path) {
        errno = ENAMETOOLONG;
        return -1;
    }
    StagedFile file;
    FILE *f = staged_file_begin(&file, path);
    if (!f) return -1;
    return staged_file_finish(&file, fwrite(data, 1, size, f) == size);
}

HandsetDumpResult handset_dump(const char *prefix, const MemMap *map,
                               const uint8_t *memory, size_t size)
{
    if (!prefix || !*prefix || !map || !memory || !map->flash_base || !map->flash_size) {
        errno = EINVAL;
        return HANDSET_DUMP_FAILED;
    }
    const uint64_t end = (uint64_t)map->flash_base + map->flash_size;
    const bool settings = map->eeprom_base || map->eeprom_size;
    if (end > size || (settings && (!map->eeprom_size ||
        map->eeprom_base < map->flash_base ||
        (uint64_t)map->eeprom_base + map->eeprom_size > end))) {
        errno = EINVAL;
        return HANDSET_DUMP_FAILED;
    }

    if (save_region(prefix, HANDSET_FLASH_SUFFIX,
                    memory + map->flash_base, map->flash_size) != 0)
        return HANDSET_DUMP_FAILED;
    if (!settings) return HANDSET_DUMP_FLASH_ONLY;
    if (save_region(prefix, HANDSET_NVRAM_SUFFIX,
                    memory + map->eeprom_base, map->eeprom_size) != 0)
        return HANDSET_DUMP_NVRAM_FAILED;
    return HANDSET_DUMP_FLASH_AND_NVRAM;
}
