#ifndef BOOT_TRACE_IMAGE_H
#define BOOT_TRACE_IMAGE_H

#include "boot_trace_run.h"

int boot_trace_disassemble_file(const char *path, uint32_t address, int count, int thumb);
int boot_trace_load_image(BootTraceRun *run, const BootTraceConfig *cfg, long *image_size);
/* Called after any cable download and before machine construction. */
void boot_trace_finish_image(BootTraceRun *run, long image_size);
/* Re-resolve the installed firmware on every cold and warm boot. */
void boot_trace_resolve_firmware(BootTraceRun *run);

#endif
