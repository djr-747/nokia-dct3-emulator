/* D3FP version 1. An opt-in IPv4 loopback cable. Only the emulation thread
 * touches guest memory, at a joined frontend boundary. A connection carries
 * a sequence of cold starts. Releasing the socket leaves the handset parked
 * for the next command, so an ordinary boot cannot change a verified backup.
 * RUN or a GUI reboot returns control to the handset.
 */
#include "flasher_port.h"
#include "flasher_bus.h"
#include "hw/ccont/ccont.h"
#include "models/model.h"
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

enum { FRAME = 16, REQUEST_MAX = 32768, REPLY_MAX = 4 + 4104 * 32 };
enum { HELLO = 1, RESET = 2, LOAD = 3, RUN = 4 };
struct FlasherPort {
    int server, client, held, dirty, run, external_vpp, greeted;
    uint8_t asic;
    const char *model;
    char waiting[32], connected[32];
    struct timespec last;
    uint64_t wait_epoch;
    int watchdog_reset, reported;
    uint8_t in[FRAME + REQUEST_MAX], out[FRAME + 16 + REPLY_MAX];
    size_t have, want, pos, length;
    FlasherBus *bus;
    FlasherReport report;
    DisplayState saved;
    int saved_valid;
};

static int nonblock(int fd) {
    int flags = fcntl(fd, F_GETFL, 0);
    return flags >= 0 && fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0 &&
           fcntl(fd, F_SETFD, FD_CLOEXEC) == 0;
}
static void drop(FlasherPort *p) {
    if (p->client >= 0) close(p->client);
    p->client = -1;
    p->greeted = 0;
    flasher_bus_close(p->bus);
    p->bus = NULL;
    p->have = p->pos = p->length = 0;
    p->want = FRAME;
}
void flasher_port_close(FlasherPort *p) {
    if (!p) return;
    drop(p);
    if (p->server >= 0) close(p->server);
    free(p);
}
FlasherPort *flasher_port_open(const char *number, const char *model, uint8_t asic,
                              int external_vpp, int hold) {
    if (!number || !*number || !model || !asic || strlen(number) > 5 ||
        strspn(number, "0123456789") != strlen(number)) return NULL;
    long n = strtol(number, NULL, 10);
    if (n < 1024 || n > 65535) return NULL;
    FlasherPort *p = calloc(1, sizeof *p);
    if (!p) return NULL;
    p->server = socket(AF_INET, SOCK_STREAM, 0);
    p->client = -1;
    p->want = FRAME;
    p->held = hold;
    p->model = model;
    snprintf(p->waiting, sizeof p->waiting, "D3FP idle emu:%ld", n);
    snprintf(p->connected, sizeof p->connected, "D3FP busy emu:%ld", n);
    p->asic = asic;
    p->external_vpp = external_vpp;
    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons((uint16_t)n);
    int yes = 1;
    if (p->server < 0 || !nonblock(p->server) ||
        setsockopt(p->server, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes) ||
        bind(p->server, (const struct sockaddr *)&addr, sizeof addr) ||
        listen(p->server, 1)) {
        flasher_port_close(p);
        return NULL;
    }
    fprintf(stderr, "[flasher] D3FP/1 emu:%ld loopback  %s  %s\n",
            n, model, hold ? "waiting before boot" : "running");
    return p;
}
int flasher_port_held(const FlasherPort *p) { return p && p->held; }
const char *flasher_port_status(const FlasherPort *p) {
    return p->client >= 0 ? p->connected : p->waiting;
}
static uint32_t get32(const uint8_t *s) {
    uint32_t x;
    memcpy(&x, s, 4);
    return ntohl(x);
}
static void put32(uint8_t *s, uint32_t x) {
    x = htonl(x);
    memcpy(s, &x, 4);
}
static void respond(FlasherPort *p, uint32_t code, uint32_t size) {
    memcpy(p->out, "D3FR", 4);
    put32(p->out + 4, code);
    put32(p->out + 8, size);
    put32(p->out + 12, 1);
    p->length = FRAME + size;
    p->pos = p->have = 0;
    p->want = FRAME;
}
static void fail(FlasherPort *p, const char *message) {
    flasher_bus_close(p->bus);
    p->bus = NULL;
    size_t n = strlen(message);
    memcpy(p->out + FRAME, message, n);
    respond(p, 1, (uint32_t)n);
}
static const char *service_stop(FlasherPort *p) {
    const char *reason = flasher_bus_error(p->bus);
    if (reason && !p->reported) {
        p->reported = 1;
        if (p->report.watchdog_reset) p->watchdog_reset = 1;
        fprintf(stderr, "[flasher] %s at MCU cycle %u\n", reason, p->report.stopped);
    }
    return reason;
}

static void service_failure(FlasherPort *p, const char *fallback) {
    const char *reason = service_stop(p);
    fail(p, reason ? reason : fallback);
}

static uint64_t cable_cycles(struct timespec time) {
    return (uint64_t)time.tv_sec * DCT3_ARM_HZ +
           (uint64_t)time.tv_nsec * DCT3_ARM_HZ / 1000000000u;
}

static void execute(FlasherPort *p, FlashState *chip, uint8_t *ram, uint64_t cycle,
                    DisplayState *display) {
    uint32_t cmd = get32(p->in + 4), n = get32(p->in + 8), count = get32(p->in + 12);
    uint8_t *out = p->out + FRAME;
    const uint8_t *input = p->in + FRAME;
    if (!p->greeted && cmd != HELLO) { drop(p); return; }
    if (cmd == HELLO && !n && !count) {
        int len = snprintf((char *)out, 128u, "D3FP/1 %s %02X %04X%04X %u %s",
                    p->model, p->asic, chip->geo.id_manufacturer, chip->geo.id_device,
                    chip->geo.size, p->held ? "parked" : "running");
        if (len < 0 || len >= 128) { drop(p); return; }
        p->greeted = 1;
        respond(p, 0, (uint32_t)len);
        return;
    }
    if (cmd == RUN && !n && !count) {
        p->run = 1;
        respond(p, 0, 0);
        return;
    }
    FlashGeometry *g = &chip->geo;
    if (g->base != 0x200000u || !g->size || g->size > 0x400000u) {
        fail(p, "Unsupported NOR geometry"); return;
    }
    FlasherReport *r = &p->report;
    if (cmd == RESET && !count && n == 958 && !memcmp(input + 4, "DCT3", 4)) {
        flash_advance_to(chip, ram, 0xffffffu, cycle);
        if (chip->busy || chip->suspended || chip->suspended_erase.valid) {
            fail(p, "Handset flash is busy"); return;
        }
        flasher_bus_close(p->bus);
        if (strcmp(p->model, "8210")) display = NULL;
        p->reported = 0;
        p->bus = flasher_bus_open(chip, ram + g->base, p->asic, p->external_vpp, display);
        if (!p->bus || !flasher_bus_boot(p->bus, model_by_name(p->model), input, n, r)) {
            service_failure(p, "ROM or secondary failed"); return;
        }
        struct timespec ready;
        clock_gettime(CLOCK_MONOTONIC, &ready);
        p->wait_epoch = cable_cycles(ready);
        if (display && !p->saved_valid) {
            p->saved = *display;
            p->saved_valid = 1;
        }
        if (!p->held) fprintf(stderr, "[flasher] handset parked, send RUN to resume\n");
        p->held = 1;
        put32(out, r->ack);
        put32(out + 4, r->accepted);
        put32(out + 8, r->received);
        put32(out + 12, r->ready);
        memcpy(out + 16, r->id, r->id_size);
        respond(p, 0, 16 + (uint32_t)r->id_size);
        return;
    }
    if (cmd == LOAD && p->bus && p->held && n >= 22 && count <= REPLY_MAX) {
        int reader = count >= 4108 && (count - 4u) % 4104u == 0 &&
                     ((n == 1542 && !memcmp(input + 14, "DR33", 4)) ||
                      (n > 1542 && n <= 4102 && !memcmp(input + 14, "DR34", 4)));
        int writer = n >= 4096 + 16 + 4128 + 6 && count == 24 &&
                     !memcmp(input + 6, "C3OP", 4) && !memcmp(input + 4098, "C3B1", 4);
        if (writer) {
            /* The original cable has one fixed pin contract and no way
             * to express alternate address maps or select new writers. */
            uint32_t id = ((uint32_t)g->id_manufacturer << 16) | g->id_device;
            const Dct3FlashPart *part = dct3_flash_part(id);
            if (!part || part->size != g->size || !part->d3fp1_writer || g->direct_a21) {
                fail(p, "No D3FP/1 writer for this NOR or address map"); return;
            }
        }
        if ((!reader && !writer) || !flasher_bus_load(p->bus, input, n, out + 16, count, r)) {
            service_failure(p, "RAM transfer or execution failed"); return;
        }
        const uint8_t *image = flasher_bus_array(p->bus);
        if (reader && (r->program_words || r->erases || memcmp(image, ram + g->base, g->size))) {
            fail(p, "Unexpected write during read"); return;
        }
        if (writer && (r->program_words || r->erases)) {
            if (p->external_vpp || memcmp(out + 16, "C3R1", 4) || get32(out + 28)) {
                fail(p, "NOR command failed, changes discarded"); return;
            }
            memcpy(ram + g->base, image, g->size);
            p->dirty = 1;
            fprintf(stderr, "[flasher] NOR completed %u erases, %u programmed words\n",
                    r->erases, r->program_words);
        }
        put32(out, r->sent);
        put32(out + 4, r->finished);
        put32(out + 8, r->program_words);
        put32(out + 12, r->erases);
        flasher_bus_close(p->bus);
        p->bus = NULL;
        respond(p, 0, 16 + count);
        return;
    }
    fail(p, "Unknown request or missing ROM exchange");
}

/* The parked CPU must never resume an instruction from before watchdog
 * expiry, even when no changes to the NOR array have been accepted. */
int flasher_port_take_watchdog(FlasherPort *p) {
    if (!p || !p->watchdog_reset) return 0;
    p->watchdog_reset = 0;
    return 1;
}

int flasher_port_release_idle(FlasherPort *p) {
    if (!p || p->client >= 0) return 0;
    p->dirty = p->held = p->saved_valid = 0;
    return 1;
}
enum FlasherAction flasher_port_step(FlasherPort *p, FlashState *chip, uint8_t *ram,
                                     uint64_t cycle, DisplayState *display) {
    if (!p) return FLASHER_CONTINUE;
    int connected = p->client >= 0;
    struct pollfd fd = { connected ? p->client : p->server, p->length ? POLLOUT : POLLIN, 0 };
    int rc = poll(&fd, 1, p->held ? 8 : 0);
    if (rc < 0 && errno != EINTR) return FLASHER_FAILED;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    /* Only a live secondary executes between the identification and
     * loader requests. The parked handset has its own stopped clock.
     * Keep any reset for the next request, never send an unsolicited frame. */
    if (p->bus && !p->reported && !flasher_bus_wait(p->bus, cable_cycles(ts) - p->wait_epoch))
        service_stop(p);
    if (rc > 0 && !connected) {
        int c = accept(p->server, NULL, NULL);
        if (c >= 0) {
            int yes = 1;
            if (!nonblock(c)) { close(c); return FLASHER_FAILED; }
            setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof yes);
#ifdef SO_NOSIGPIPE
            setsockopt(c, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof yes);
#endif
            p->client = c;
            p->last = ts;
        }
    } else if (rc > 0) {
        ssize_t n;
        if (p->length) {
            int flags = 0;
#ifdef MSG_NOSIGNAL
            flags |= MSG_NOSIGNAL;
#endif
            n = send(p->client, p->out + p->pos, p->length - p->pos, flags);
            if (n > 0) {
                p->pos += (size_t)n;
                if (p->pos == p->length) p->length = p->pos = 0;
            }
        } else {
            n = recv(p->client, p->in + p->have, p->want - p->have, 0);
            if (n > 0) {
                p->have += (size_t)n;
                if (p->have == FRAME) {
                    uint32_t bytes = get32(p->in + 8);
                    if (memcmp(p->in, "D3FP", 4) || bytes > REQUEST_MAX) { drop(p); goto done; }
                    p->want = FRAME + bytes;
                }
                if (p->have == p->want) execute(p, chip, ram, cycle, display);
            }
        }
        if (!n || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) drop(p);
        if (n > 0) p->last = ts;
    } else if (connected && ts.tv_sec - p->last.tv_sec >= 60) drop(p);
done:
    if (p->run && !p->length) {
        p->run = p->held = 0;
        drop(p);
        int changed = p->dirty;
        if (!changed && display && p->saved_valid) {
            uint64_t generation = display->data_writes;
            *display = p->saved;
            display->data_writes = generation + 1;
        }
        p->saved_valid = 0;
        p->dirty = 0;
        if (p->watchdog_reset) return FLASHER_REBOOT;
        fprintf(stderr, "[flasher] %s\n", changed ? "reboot from programmed NOR" : "handset resumed");
        return changed ? FLASHER_REBOOT : FLASHER_CONTINUE;
    }
    if (p->watchdog_reset && !p->held && !p->length) return FLASHER_REBOOT;
    return p->held ? FLASHER_HOLD : FLASHER_CONTINUE;
}
