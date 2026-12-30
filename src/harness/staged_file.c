#define _POSIX_C_SOURCE 200809L
#include "harness/staged_file.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

FILE *staged_file_begin(StagedFile *file, const char *destination)
{
    *file = (StagedFile){0};
    if (!destination || !*destination) {
        errno = EINVAL;
        return NULL;
    }
    /* A rename must never replace a device, a pipe or a symbolic link.
     * Also respect a read-only file even if its directory is writable. */
    struct stat st;
    if (lstat(destination, &st) == 0) {
        if (!S_ISREG(st.st_mode)) {
            errno = EINVAL;
            return NULL;
        }
        if (access(destination, W_OK) != 0)
            return NULL;
    } else if (errno != ENOENT) {
        return NULL;
    }

    /* Use the same directory without extending a possibly long basename.
     * mkstemp keeps the unpublished handset data private. */
    static const char pattern[] = ".dct3-save-XXXXXX";
    const char *slash = strrchr(destination, '/');
    size_t prefix = slash ? (size_t)(slash - destination) + 1 : 0;
    char *tmp = malloc(prefix + sizeof pattern);
    if (!tmp)
        return NULL;
    memcpy(tmp, destination, prefix);
    memcpy(tmp + prefix, pattern, sizeof pattern);
    int fd = mkstemp(tmp);
    FILE *stream = fd >= 0 && fcntl(fd, F_SETFD, FD_CLOEXEC) == 0
        ? fdopen(fd, "wb") : NULL;
    if (!stream) {
        int error = errno;
        if (fd >= 0) {
            close(fd);
            unlink(tmp);
        }
        free(tmp);
        errno = error;
        return NULL;
    }
    *file = (StagedFile){destination, tmp, stream};
    return stream;
}

int staged_file_finish_set(StagedFile *files, size_t count, bool complete)
{
    int error = 0;
    for (size_t i = 0; i < count; ++i) {
        FILE *stream = files[i].stream;
        if (!stream)
            continue;
        if (!error) {
            if (!complete || ferror(stream))
                error = ferror(stream) && errno ? errno : EIO;
            else if (fflush(stream) != 0 || fsync(fileno(stream)) != 0)
                error = errno;
        }
        if (fclose(stream) != 0 && !error)
            error = errno;
    }
    for (size_t i = 0; i < count; ++i) {
        StagedFile *file = &files[i];
        if (!file->temporary)
            continue;
        if (!error && rename(file->temporary, file->destination) != 0)
            error = errno;
        if (error)
            unlink(file->temporary);
        free(file->temporary);
        *file = (StagedFile){0};
    }
    if (error) {
        errno = error;
        return -1;
    }
    return 0;
}

int staged_file_finish(StagedFile *file, bool complete)
{
    return staged_file_finish_set(file, 1, complete);
}
