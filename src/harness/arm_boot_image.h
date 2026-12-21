/* Host-side MAD reset page selection. The CPU never opens files. */
#ifndef DCT3_ARM_BOOT_IMAGE_H
#define DCT3_ARM_BOOT_IMAGE_H

#include "core/dct3_core.h"
#include <errno.h>
#include <stdio.h>

#define DCT3_ARM_BOOT_PATH "firmware/bootrom/bootrom.bin"

/* Call at cold start with the overlay off. Always reset the selection
 * first so removing the file between sessions cannot leave a stale page. */
static inline bool dct3_load_arm_boot_rom(DCT3Core *core, const char *path) {
    if (!dct3_set_arm_boot_rom(core, NULL, 0)) return false;
    FILE *file = fopen(path, "rb");
    if (!file && errno == ENOENT) return false;
    if (file) {
        uint8_t page[DCT3_ARM_BOOT_BYTES + 1];
        size_t n = fread(page, 1, sizeof page, file);
        bool complete = !ferror(file) && n == DCT3_ARM_BOOT_BYTES;
        fclose(file);
        if (complete) {
            /* Blank dumps cannot execute a reset sequence. */
            size_t i = 0;
            while (i < n && page[i] == page[0]) ++i;
            if (i < n) return dct3_set_arm_boot_rom(core, page, n);
        }
    }
    fprintf(stderr, "[arm-boot] expected a readable, nonblank 256-byte page at %s, using built-in program\n", path);
    return false;
}

#endif
