/* A raw SIR endpoint. A virtual peer exchanges already pulse-decoded
 * octets, including all preamble, delimiters, quoting and checksums. */
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#if !defined(_XOPEN_SOURCE) && !defined(__APPLE__)
#define _XOPEN_SOURCE 600
#endif
#include "irda_bridge.h"
#include "serial_port.h"
#include "dsp/host/dsp_irda.h"
#include "machine/machine.h"
#include "machine/dsp_domain.h"

#include <stdio.h>
#include <string.h>

struct IrdaBridge {
    int fd, slave;
    struct termios saved;
    bool restore;
    unsigned baud;
    DspIrda wire;
};

static bool open_bridge(IrdaBridge *bridge, const char *port)
{
    const char *name = port;
    if (port)
        bridge->fd = serial_port_claim(port);
    else
        name = serial_port_pty(&bridge->fd, &bridge->slave);
    if (!name || bridge->fd < 0 || !serial_port_raw(bridge->fd, B9600, &bridge->saved))
        return false;
    bridge->restore = true;
    fprintf(stderr, "[irda] %s=%s SIR 8N1\n", port ? "port" : "peer", name);
    return true;
}

bool irda_bridge_attach(IrdaBridge **slot, Dct3Machine *machine,
                        const char *port, const char *pty)
{
    const bool create = pty && !strcmp(pty, "1");
    if ((pty && !create && strcmp(pty, "0")) || (port && (!*port || create))) {
        fprintf(stderr, "[irda] use IRDAPORT=device or IRDAPTY=1\n");
        return false;
    }
    if (!port && !create)
        return true;
    const DspOps *dsp = machine_irda_dsp(machine);
    if (!dsp || dsp_domain_sync(machine) != 0) {
        fprintf(stderr, "[irda] requires an equipped handset and a supported DSP image\n");
        return false;
    }
    IrdaBridge *b = *slot;
    if (!b) {
        b = calloc(1, sizeof *b);
        if (!b)
            return false;
        b->fd = b->slave = -1;
        if (!open_bridge(b, port)) {
            fprintf(stderr, "[irda] cannot open %s: %s\n", port ? port : "PTY", strerror(errno));
            irda_bridge_close(b);
            return false;
        }
        *slot = b;
    } else {
        /* The runner has joined the old DSP worker. Keep the endpoint,
         * but no characters or negotiated speed, across a warm boot. */
        if (tcflush(b->fd, TCIOFLUSH) || !serial_port_raw(b->fd, B9600, NULL))
            return false;
        b->baud = 0;
    }
    irda_init(&b->wire);
    if (!dsp->irda_attach(machine_dsp_ctx(&machine->mad2, dsp), &b->wire)) {
        fprintf(stderr, "[irda] the selected DSP image has no optical port\n");
        return false;
    }
    return true;
}

static bool set_rate(IrdaBridge *b, unsigned baud)
{
    speed_t rate;
    switch (baud) {
    case 0: case 9600: rate = B9600; break;
    case 19200: rate = B19200; break;
    case 38400: rate = B38400; break;
    case 57600: rate = B57600; break;
    case 115200: rate = B115200; break;
    default: return false;
    }
    if (!serial_port_raw(b->fd, rate, NULL))
        return false;
    b->baud = baud;
    fprintf(stderr, "[irda] baud=%u\n", baud);
    return true;
}

static bool retry(void)
{
    return errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK;
}

bool irda_bridge_poll(IrdaBridge *b, uint64_t rtc)
{
    DspIrda *wire = &b->wire;
    if (atomic_load(&wire->overrun))
        return false;

    /* A short write releases only the completed characters. While the
     * tty is busy the DSP clock and the rest of the handset keep going. */
    uint8_t bytes[512];
    const unsigned out = atomic_load_explicit(&wire->tx.out, memory_order_relaxed);
    const unsigned in = atomic_load_explicit(&wire->tx.in, memory_order_acquire);
    unsigned ready = 0;
    while (ready != in - out && ready < sizeof bytes) {
        const unsigned i = (out + ready) % IRDA_CAPACITY;
        if (wire->tx.time[i] > rtc)
            break;
        bytes[ready++] = wire->tx.data[i];
    }
    if (ready) {
        const ssize_t n = write(b->fd, bytes, ready);
        if (n < 0)
            return retry();
        atomic_store_explicit(&wire->tx.out, out + (unsigned)n, memory_order_release);
        if ((unsigned)n < ready)
            return true;
    }

    const unsigned baud = atomic_load(&wire->baud);
    if (baud != b->baud && !set_rate(b, baud))
        return false;
    const unsigned free = IRDA_CAPACITY -
        (atomic_load(&wire->rx.in) - atomic_load(&wire->rx.out));
    if (!free)
        return true;
    const ssize_t n = read(b->fd, bytes, free < sizeof bytes ? free : sizeof bytes);
    if (n < 0)
        return retry();
    /* Drain a dormant transceiver too. Bytes sent in the dark must not
     * be seen by a later discovery attempt. */
    if (n && baud && !irda_input(wire, rtc, bytes, (size_t)n))
        return !atomic_load(&wire->baud);
    return true;
}

void irda_bridge_close(IrdaBridge *bridge)
{
    if (!bridge)
        return;
    if (bridge->restore)
        tcsetattr(bridge->fd, TCSANOW, &bridge->saved);
    if (bridge->slave >= 0)
        close(bridge->slave);
    if (bridge->fd >= 0)
        close(bridge->fd);
    free(bridge);
}
