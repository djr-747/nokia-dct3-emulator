#define _POSIX_C_SOURCE 200809L
#include "sim_store.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

const char *sim_store_root(void)
{
    const char *root = getenv("SIM_DIR");
    return root && *root ? root : "firmware/sim";
}

const char *sim_store_error(void)
{
    switch (errno) {
    case ESTALE: return "Card changed on disk";
    case EPERM:  return "Use Save As for this card";
    case EINVAL: return "Invalid card or filename";
    case EFBIG:  return "SIM image is too large";
    case EEXIST: return "Name already in use";
    default: return strerror(errno);
    }
}

static int fail(int reason)
{
    errno = reason;
    return 0;
}

static int copy_path(char out[SIM_PATH_SIZE], const char *path)
{
    if (!path || !*path)
        return fail(EINVAL);
    size_t n = strlen(path);
    if (n >= SIM_PATH_SIZE)
        return fail(ENAMETOOLONG);
    memmove(out, path, n + 1);
    return 1;
}

int sim_store_path(char out[SIM_PATH_SIZE], const char *name, int create)
{
    if (!name || !*name || *name == '.' || strlen(name) >= SIM_NAME_SIZE ||
        strpbrk(name, "/\\\n\r"))
        return fail(EINVAL);
    const char *root = sim_store_root();
    if (create && mkdir(root, 0700) && errno != EEXIST)
        return 0;
    if (snprintf(out, SIM_PATH_SIZE, "%s/%s", root, name) >= SIM_PATH_SIZE)
        return fail(ENAMETOOLONG);
    return 1;
}

static int by_name(const void *a, const void *b)
{
    return strcmp(a, b);
}

int sim_store_list(SimFileList *list)
{
    list->count = 0;
    list->truncated = 0;
    DIR *dir = opendir(sim_store_root());
    if (!dir)
        return errno == ENOENT;
    struct dirent *entry;
    while ((entry = readdir(dir))) {
        const char *name = entry->d_name, *ext = strrchr(name, '.');
        struct stat info;
        if (!ext || name[0] == '.' || (strcasecmp(ext, ".d3sim") &&
            strcasecmp(ext, ".swiccfs") && strcasecmp(ext, ".swsim")) ||
            fstatat(dirfd(dir), name, &info, AT_SYMLINK_NOFOLLOW) || !S_ISREG(info.st_mode))
            continue;
        if (list->count == SIM_LIST_MAX || strlen(name) >= SIM_NAME_SIZE) {
            list->truncated = 1;
            continue;
        }
        memcpy(list->name[list->count++], name, strlen(name) + 1);
    }
    closedir(dir);
    qsort(list->name, list->count, sizeof list->name[0], by_name);
    return 1;
}

static uint64_t fingerprint(const uint8_t *p, size_t n)
{
    uint64_t h = UINT64_C(14695981039346656037);
    while (n--)
        h = (h ^ *p++) * UINT64_C(1099511628211);
    return h;
}

int sim_store_read(SimStore *store, SimCard *card, const char *path)
{
    SimStore next = {0};
    if (!copy_path(next.path, path))
        return 0;
    int fd = open(path, O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        return 0;
    struct stat info;
    uint8_t image[SIM_IMPORT_MAX + 1];
    size_t n = 0;
    int error = 0;
    if (fstat(fd, &info))
        error = errno;
    else if (!S_ISREG(info.st_mode))
        error = EINVAL;
    else if (info.st_size > SIM_IMPORT_MAX)
        error = EFBIG;
    while (!error && n < sizeof image) {
        ssize_t got = read(fd, image + n, sizeof image - n);
        if (got < 0 && errno == EINTR)
            continue;
        if (got <= 0) {
            if (got < 0)
                error = errno;
            break;
        }
        n += (size_t)got;
    }
    close(fd);
    if (error)
        return fail(error);
    if (n > SIM_IMPORT_MAX)
        return fail(EFBIG);
    if (!sim_load(card, image, n))
        return fail(EINVAL);
    next.stamp = fingerprint(image, n);
    if (memcmp(image, "D3SIM", 5)) {
        next.imported = 1;
        next.path[0] = 0;
    }
    *store = next;
    return 1;
}

int sim_store_new(SimStore *store, SimCard *card, const char *profile)
{
    SimProfile kind = SIM_PROFILE_DEFAULT;
    if (profile && !strcasecmp(profile, "telstra"))
        kind = SIM_PROFILE_TELSTRA;
    else if (profile && !strcasecmp(profile, "optus"))
        kind = SIM_PROFILE_OPTUS;
    else if (!profile || strcasecmp(profile, "default"))
        return fail(EINVAL);
    if (!sim_init(card, kind))
        return fail(EINVAL);
    *store = (SimStore){0};
    return 1;
}

int sim_store_dirty(const SimStore *store, const SimCard *card)
{
    return store->saved_writes != card->writes;
}

/* A writer which opened the previous inode may have been overtaken
 * by another save. Hold the lock until rename and re-read by name after
 * acquiring it. The old backing file must still match the mounted bytes. */
static int save_current(const SimStore *store, const char *tmp)
{
    int fd = open(store->path, O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        return errno == ENOENT ? ESTALE : errno;
    SimCard original;
    SimStore disk;
    int error = 0;
    if (flock(fd, LOCK_EX | LOCK_NB))
        error = errno;
    else if (!sim_store_read(&disk, &original, store->path) || disk.imported ||
             store->stamp != disk.stamp)
        error = ESTALE;
    else if (rename(tmp, store->path))
        error = errno;
    close(fd);
    return error;
}

int sim_store_write(SimStore *store, const SimCard *card, const char *path)
{
    SimStore next = {0};
    int save = !path;
    if (save) {
        if (!store->path[0] || store->imported)
            return fail(EPERM);
        path = store->path;
    }
    if (!copy_path(next.path, path))
        return 0;
    uint8_t image[SIM_IMAGE_MAX];
    size_t n = sim_save(card, image, sizeof image);
    if (!n)
        return fail(EINVAL);
    char tmp[SIM_PATH_SIZE + 16];
    snprintf(tmp, sizeof tmp, "%s.tmp.XXXXXX", path);
    int fd = mkstemp(tmp);
    if (fd < 0)
        return 0;
    size_t at = 0;
    int error = 0;
    while (at < n) {
        ssize_t done = write(fd, image + at, n - at);
        if (done < 0 && errno == EINTR)
            continue;
        if (done <= 0) {
            error = done < 0 ? errno : EIO;
            break;
        }
        at += (size_t)done;
    }
    if (!error && fsync(fd))
        error = errno;
    if (close(fd) && !error)
        error = errno;
    if (!error) {
        if (save)
            error = save_current(store, tmp);
        else if (link(tmp, path))
            error = errno;
    }
    if (error || !save)
        unlink(tmp);
    if (error)
        return fail(error);
    next.stamp = fingerprint(image, n);
    next.saved_writes = card->writes;
    *store = next;
    return 1;
}
