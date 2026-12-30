/* Physical and virtual service UARTs can be opened by more than one
 * process. Reserve each emulator endpoint before changing its speed. */
#pragma once

#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdlib.h>
#include <sys/file.h>
#include <termios.h>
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

/* Decoded octets on either AccIF route are eight data bits with no
 * parity and one stop bit. Preserve the original settings once. */
static inline bool serial_port_raw(int fd, speed_t rate, struct termios *saved)
{
    struct termios t;
    if (tcgetattr(fd, &t))
        return false;
    if (saved)
        *saved = t;
    cfmakeraw(&t);
    t.c_iflag &= ~(IXON | IXOFF | IXANY);
    t.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
#ifdef CRTSCTS
    t.c_cflag &= ~CRTSCTS;
#endif
    t.c_cflag |= CLOCAL | CREAD | CS8;
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    if (cfsetispeed(&t, rate) || cfsetospeed(&t, rate) ||
        tcsetattr(fd, TCSANOW, &t))
        return false;
    return true;
}

/* The owner closes both descriptors, including on partial failure.
 * Keep the slave open so the peer can disconnect and reconnect. */
static inline const char *serial_port_pty(int *fd, int *slave)
{
    *fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (*fd < 0 || grantpt(*fd) || unlockpt(*fd))
        return NULL;
    const char *name = ptsname(*fd);
    if (!name)
        return NULL;
    *slave = open(name, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    return *slave < 0 ? NULL : name;
}
