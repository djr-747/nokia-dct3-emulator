/* Full-duplex service UART. The peer receives only phone TX, never a
 * local echo. Framing on RX arbitrates the shared wire with MU4. */
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#if !defined(_XOPEN_SOURCE) && !defined(__APPLE__)
#define _XOPEN_SOURCE 600
#endif
#include "fbus_bridge.h"
#include "serial_port.h"
#include "dsp/host/dsp_fbus.h"
#include "gsm/radio/clocks.h"
#include "machine/machine.h"
#include "machine/dsp_domain.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

struct FbusBridge {
    int fd, slave;
    struct termios saved;
    bool restore, warned;
    unsigned received, expected, sent;
    uint64_t last_byte, rx_available, tx_retry;
    DspFbus wire;
};

static bool configure(FbusBridge *bridge)
{
    struct termios t;
    if (tcgetattr(bridge->fd, &t))
        return false;
    bridge->saved = t;
    cfmakeraw(&t);
    t.c_iflag &= ~(IXON | IXOFF | IXANY);
    t.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
#ifdef CRTSCTS
    t.c_cflag &= ~CRTSCTS;
#endif
    t.c_cflag |= CLOCAL | CREAD | CS8;
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    if (cfsetispeed(&t, B115200) || cfsetospeed(&t, B115200) ||
        tcsetattr(bridge->fd, TCSANOW, &t))
        return false;
    bridge->restore = true;
    return true;
}

static bool open_bridge(FbusBridge *bridge, const char *port, bool pty)
{
    char device[32], peer[32];
    const char *name = port;
    if (port) {
        bridge->fd = serial_port_claim(port);
        if (bridge->fd < 0)
            return false;
    } else if (!pty) {
        for (unsigned i = 0; i < 8; i += 2) {
            snprintf(device, sizeof device, "/dev/tnt%u", i);
            bridge->fd = serial_port_claim(device);
            if (bridge->fd >= 0) {
                snprintf(peer, sizeof peer, "/dev/tnt%u", i + 1u);
                name = peer;
                break;
            }
        }
    }
    if (bridge->fd < 0) {
        bridge->fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (bridge->fd < 0 || grantpt(bridge->fd) || unlockpt(bridge->fd))
            return false;
        name = ptsname(bridge->fd);
        if (!name)
            return false;
        /* Keep early TX available until a tool opens the slave. */
        bridge->slave = open(name, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (bridge->slave < 0)
            return false;
    }
    if (!configure(bridge))
        return false;
    fprintf(stderr, "[fbus-bridge] %s=%s 115200 8N1\n", port ? "port" : "peer", name);
    return true;
}

static bool enabled(const char *setting)
{
    return setting && !strcmp(setting, "1");
}

bool fbus_bridge_attach(FbusBridge **slot, Dct3Machine *machine,
                        const char *port, const char *pty, const char *automatic)
{
    if ((pty && !enabled(pty) && strcmp(pty, "0")) ||
        (automatic && !enabled(automatic) && strcmp(automatic, "0")) ||
        (port && (!*port || enabled(pty)))) {
        fprintf(stderr, "[fbus-bridge] use FBUSPORT=device, FBUSPTY=1 or FBUSBRIDGE=1\n");
        return false;
    }
    if (!port && !enabled(pty) && !enabled(automatic))
        return true;
    const DspOps *dsp = machine_active_dsp(machine);
    if (!dsp || !dsp->fbus_attach || !model_defaults_to_rom6(machine->mad2.model) ||
        dsp_domain_sync(machine) != 0) {
        fprintf(stderr, "[fbus-bridge] requires ROM6 co-simulation or HLE v2\n");
        return false;
    }
    FbusBridge *b = *slot;
    if (!b) {
        b = calloc(1, sizeof *b);
        if (!b)
            return false;
        b->fd = b->slave = -1;
        if (!open_bridge(b, port, enabled(pty))) {
            fprintf(stderr, "[fbus-bridge] cannot open %s: %s\n",
                    port ? port : "service UART", strerror(errno));
            fbus_bridge_close(b);
            return false;
        }
        *slot = b;
    } else {
        /* The old backend has joined. No stale data crosses a reboot. */
        if (tcflush(b->fd, TCIOFLUSH))
            return false;
        b->received = b->expected = b->sent = 0;
        b->last_byte = b->rx_available = b->tx_retry = 0;
        memset(&b->wire, 0, sizeof b->wire);
        fprintf(stderr, "[fbus-bridge] warm reboot, UART retained\n");
    }
    atomic_init(&b->wire.rx_in, 0);
    atomic_init(&b->wire.rx_out, 0);
    atomic_init(&b->wire.tx_in, 0);
    atomic_init(&b->wire.tx_out, 0);
    atomic_init(&b->wire.overflow, false);
    atomic_init(&b->wire.rx_enabled, false);
    return dsp->fbus_attach(machine_dsp_ctx(&machine->mad2, dsp), &b->wire);
}

static bool input_byte(FbusBridge *b, uint8_t byte, uint64_t rtc)
{
    DspFbus *wire = &b->wire;
    const unsigned in = atomic_load_explicit(&wire->rx_in, memory_order_relaxed);
    const unsigned ticks = (10u * GSM_MCU_HZ + FBUS_BAUD - 1u) / FBUS_BAUD;
    if (b->received && rtc - b->last_byte > GSM_MCU_HZ / 10u)
        b->received = 0;
    b->last_byte = rtc;
    if (!b->received && byte != 0x1e) {
        /* Sync characters align the first FBUS word and take wire time.
         * They are not part of the frame delivered to the MCU. */
        if (byte == 0x55)
            b->rx_available = (rtc > b->rx_available ? rtc : b->rx_available) + ticks;
        return true;
    }
    if (in - atomic_load_explicit(&wire->rx_out, memory_order_acquire) >= FBUS_RX_FRAMES)
        return false;
    FbusInput *frame = &wire->rx[in % FBUS_RX_FRAMES];
    frame->bytes[b->received++] = byte;
    if (b->received == FBUS_HEADER) {
        const unsigned body = fbus_body_size(frame->bytes);
        if (body > FBUS_MAX_BODY) {
            b->received = 0;
            return true;
        }
        b->expected = fbus_wire_size(body);
    }
    if (b->received >= FBUS_HEADER && b->received == b->expected) {
        frame->start = rtc > b->rx_available ? rtc : b->rx_available;
        frame->size = b->received;
        b->rx_available = frame->start + (uint64_t)frame->size * ticks;
        b->received = 0;
        atomic_store_explicit(&wire->rx_in, in + 1u, memory_order_release);
    }
    return true;
}

bool fbus_bridge_poll(FbusBridge *b, uint64_t rtc)
{
    uint8_t data[512];
    DspFbus *wire = &b->wire;
    /* Leave excess complete frames in the tty until there is room. Even
     * a partially buffered frame can finish with the very next byte. */
    const unsigned pending = atomic_load(&wire->rx_in) - atomic_load(&wire->rx_out);
    const unsigned free_frames = FBUS_RX_FRAMES - pending;
    const unsigned limit = free_frames ? 1u + (free_frames - 1u) * fbus_wire_size(0) : 0;
    const bool listening = atomic_load(&wire->rx_enabled);
    ssize_t n = limit ? read(b->fd, data, limit < sizeof data ? limit : sizeof data) : 0;
    if (n < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK)
        return false;
    if (!listening)
        b->received = b->expected = 0;
    for (ssize_t i = 0; listening && i < n; ++i)
        if (!input_byte(b, data[i], rtc))
            return false;

    if (atomic_load(&wire->overflow))
        return false;
    if (b->tx_retry > rtc)
        return true;
    const unsigned in = atomic_load_explicit(&wire->tx_in, memory_order_acquire);
    const unsigned out = atomic_load_explicit(&wire->tx_out, memory_order_relaxed);
    unsigned used = 0;
    for (unsigned i = out; i != in && used < sizeof data; ++i) {
        const FbusOutput *tx = &wire->tx[i % FBUS_TX_WORDS];
        if (tx->due > rtc)
            break;
        data[used++] = (uint8_t)(tx->word >> 8);
        data[used++] = (uint8_t)tx->word;
    }
    if (used) {
        /* A tty0tty driver can spend wire time on a refused write when
         * the peer is closed. Probe with a single word after backpressure
         * instead of re-sending the entire backlog on every poll. */
        const unsigned bytes = b->tx_retry ? 2u : used;
        n = write(b->fd, data + b->sent, bytes - b->sent);
        if (n < 0 && errno == EINTR)
            return true;
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
            return false;
        if (n <= 0) {
            b->tx_retry = rtc + GSM_MCU_HZ / 100u;
            if (rtc - wire->tx[out % FBUS_TX_WORDS].due >= GSM_MCU_HZ / 4u) {
                /* The UART has no hardware flow control. A disconnected
                 * listener must not stop the handset or its MU4 peer. */
                if (!b->warned)
                    fprintf(stderr, "[fbus-bridge] peer stalled, discarding expired TX bytes\n");
                b->warned = true;
                b->sent = 0;
                atomic_store_explicit(&wire->tx_out, out + used / 2u, memory_order_release);
            }
            return true;
        }
        b->tx_retry = 0;
        b->warned = false;
        b->sent += (unsigned)n;
        atomic_store_explicit(&wire->tx_out, out + b->sent / 2u, memory_order_release);
        b->sent &= 1u;
    }
    return true;
}

void fbus_bridge_close(FbusBridge *bridge)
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
