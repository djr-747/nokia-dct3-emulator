#ifndef DCT3_HARNESS_STAGED_FILE_H
#define DCT3_HARNESS_STAGED_FILE_H

#include <stdbool.h>
#include <stdio.h>

/* Native single-file replacement. The caller keeps the destination string
 * alive until finish and writes through the returned stream. A successful
 * begin must be paired with finish, including after a short write. */
typedef struct StagedFile {
    const char *destination;
    char *temporary;
    FILE *stream;
} StagedFile;

FILE *staged_file_begin(StagedFile *file, const char *destination);
/* Close and discard on incomplete output. Otherwise flush, sync, close and
 * rename. Return zero only after the file is in place, or -1 with errno. */
int staged_file_finish(StagedFile *file, bool complete);

/* Finish a set of related files. Flush, sync and close every active
 * stream before replacing any destination. Each rename is atomic on its
 * own. A later rename failure cannot undo an earlier rename. Put the
 * primary output last. Zero-initialized optional entries are skipped. */
int staged_file_finish_set(StagedFile *files, size_t count, bool complete);

#endif
