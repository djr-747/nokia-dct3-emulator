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
    const KeypadState *x80;
    DspFbus wire;
};

static bool open_bridge(FbusBridge *bridge, const char *port, bool pty, bool rs232)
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
        name = serial_port_pty(&bridge->fd, &bridge->slave);
        if (!name)
            return false;
    }
    if (!serial_port_raw(bridge->fd, rs232 ? B19200 : B115200, &bridge->saved))
        return false;
    bridge->restore = true;
    fprintf(stderr, "[%s] %s=%s %u 8N1\n", rs232 ? "modem" : "fbus-bridge",
            port ? "port" : "peer", name, rs232 ? RS232_BAUD : FBUS_BAUD);
    return true;
}

static bool enabled(const char *setting)
{
    return setting && !strcmp(setting, "1");
}

bool fbus_bridge_attach(FbusBridge **slot, Dct3Machine *machine,
                        const char *port, const char *pty, const char *automatic,
                        const char *modem_port, const char *modem_pty)
{
    const bool rs232 = modem_port || enabled(modem_pty);
    if ((modem_pty && !enabled(modem_pty) && strcmp(modem_pty, "0")) ||
        (modem_port && (!*modem_port || enabled(modem_pty))) ||
        (rs232 && (port || (pty && strcmp(pty, "0")) || (automatic && strcmp(automatic, "0"))))) {
        fprintf(stderr, "[modem] choose one X80 endpoint, MODEMPORT=device or MODEMPTY=1, without FBUS\n");
        return false;
    }
    if (rs232) {
        port = modem_port;
        pty = modem_pty;
    }
    if ((pty && !enabled(pty) && strcmp(pty, "0")) ||
        (automatic && !enabled(automatic) && strcmp(automatic, "0")) ||
        (port && (!*port || enabled(pty)))) {
        fprintf(stderr, "[fbus-bridge] use FBUSPORT=device, FBUSPTY=1 or FBUSBRIDGE=1\n");
        return false;
    }
    if (!port && !enabled(pty) && !enabled(automatic))
        return true;
    const DspOps *dsp = machine_active_dsp(machine);
    const ModelProfile *model = machine->mad2.model;
    const bool fitted = rs232 ? (model && model->asic.has_rs232) : model_defaults_to_rom6(model);
    if (!dsp || !dsp->fbus_attach || !fitted || dsp_domain_sync(machine) != 0) {
        fprintf(stderr, "%s\n", rs232 ? "[modem] requires an RS-232 equipped board and serial DSP" :
                "[fbus-bridge] requires ROM6 co-simulation or HLE v2");
        return false;
    }
    FbusBridge *b = *slot;
    if (!b) {
        b = calloc(1, sizeof *b);
        if (!b)
            return false;
        b->fd = b->slave = -1;
        if (!open_bridge(b, port, enabled(pty), rs232)) {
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
    b->wire.rs232 = rs232;
    b->x80 = rs232 ? &machine->mad2.keypad : NULL;
    if (!dsp->fbus_attach(machine_dsp_ctx(&machine->mad2, dsp), &b->wire)) {
        fprintf(stderr, "[fbus-bridge] selected DSP does not support this serial route\n");
        return false;
    }
    /* A connected DTE holds DTR and RTS asserted. N650 inverts the
     * signals on the way to D600. PWR is a separate active-high pin. */
    if (rs232)
        machine->mad2.keypad.direct_low = 0x06u;
    return true;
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
    unsigned limit = free_frames ? 1u + (free_frames - 1u) * fbus_wire_size(0) : 0u;
    if (b->x80) {
        /* GM8B_07 Col0 drives X80 CTS through the inverting N650.
         * Model the DTE with one 16-character transmit FIFO. Leave
         * the rest in the tty until this burst has left the shifter
         * and the phone is ready for another. */
        const bool clear_to_send = !(b->x80->row_sig & 1u);
        limit = !pending && clear_to_send ? 16u : 0u;
    }
    const bool listening = atomic_load(&wire->rx_enabled);
    ssize_t n = limit ? read(b->fd, data, limit < sizeof data ? limit : sizeof data) : 0;
    if (n < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK)
        return false;
    if (!listening)
        b->received = b->expected = 0;
    else if (wire->rs232 && n > 0) {
        const unsigned in = atomic_load_explicit(&wire->rx_in, memory_order_relaxed);
        FbusInput *span = &wire->rx[in % FBUS_RX_FRAMES];
        memcpy(span->bytes, data, (size_t)n);
        span->size = (unsigned)n;
        span->start = rtc;
        atomic_store_explicit(&wire->rx_in, in + 1u, memory_order_release);
    } else {
        for (ssize_t i = 0; i < n; ++i)
            if (!input_byte(b, data[i], rtc))
                return false;
    }

    if (atomic_load(&wire->overflow))
        return false;
    if (b->tx_retry > rtc)
        return true;
    const unsigned in = atomic_load_explicit(&wire->tx_in, memory_order_acquire);
    const unsigned out = atomic_load_explicit(&wire->tx_out, memory_order_relaxed);
    const unsigned width = wire->rs232 ? 1u : 2u;
    unsigned used = 0;
    for (unsigned i = out; i != in && used < sizeof data; ++i) {
        const FbusOutput *tx = &wire->tx[i % FBUS_TX_WORDS];
        if (tx->due > rtc)
            break;
        if (width == 2u)
            data[used++] = (uint8_t)(tx->word >> 8);
        data[used++] = (uint8_t)tx->word;
    }
    if (used) {
        /* A tty0tty driver can spend wire time on a refused write when
         * the peer is closed. Probe with a single word after backpressure
         * instead of re-sending the entire backlog on every poll. */
        const unsigned bytes = b->tx_retry ? width : used;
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
                atomic_store_explicit(&wire->tx_out, out + used / width, memory_order_release);
            }
            return true;
        }
        b->tx_retry = 0;
        b->warned = false;
        b->sent += (unsigned)n;
        atomic_store_explicit(&wire->tx_out, out + b->sent / width, memory_order_release);
        b->sent %= width;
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
