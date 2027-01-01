#ifndef LINK_TEST_TMPDIR_H
#define LINK_TEST_TMPDIR_H

#include <stdio.h>
#include <stdlib.h>

/* Leave room for database and sidecar names in the 256-byte path buffers.
 * mkdtemp creates a private directory for each concurrent worker fixture. */
enum { LINK_TEST_DIR_SIZE = 224 };

static inline char *link_test_tmpdir(char dir[LINK_TEST_DIR_SIZE], const char *name)
{
    const char *root = getenv("TMPDIR");
    int n = snprintf(dir, LINK_TEST_DIR_SIZE, "%s/dct3-%s-XXXXXX",
                     root && *root ? root : ".", name);
    if (n < 0 || n >= LINK_TEST_DIR_SIZE) return NULL;
    return mkdtemp(dir);
}

#endif
