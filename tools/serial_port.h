/* Physical and virtual service UARTs can be opened by more than one
 * process. Reserve each emulator endpoint before changing its speed. */
#pragma once

#include <errno.h>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

static inline int serial_port_claim(const char *path)
{
    int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd >= 0 && flock(fd, LOCK_EX | LOCK_NB)) {
        int error = errno;
        close(fd);
        errno = error;
        return -1;
    }
    return fd;
}
