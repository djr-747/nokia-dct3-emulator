#define _GNU_SOURCE
#include "net/gsm_link_storage.h"

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <signal.h>
#include <spawn.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

static void put_len(char *out, unsigned n)
{
    out[0] = (char)(n >> 24); out[1] = (char)(n >> 16);
    out[2] = (char)(n >> 8); out[3] = (char)n;
}

static unsigned get_len(const uint8_t *in)
{
    return ((unsigned)in[0] << 24) | ((unsigned)in[1] << 16) |
        ((unsigned)in[2] << 8) | in[3];
}

static void fail(GsmLinkStorage *s)
{
    if (!s || s->failed) return;
    s->failed = 1; s->ready = 0;
    if (s->fd >= 0) { close(s->fd); s->fd = -1; }
    for (uint64_t i = s->taken; i < s->submitted; ++i) {
        unsigned k = (unsigned)(i % GSM_LINK_STORAGE_CREDITS);
        int n;
        if (s->jobs[k].state == 3u) continue;
        n = snprintf(s->jobs[k].data, sizeof s->jobs[k].data,
            "{\"v\":1,\"id\":\"%" PRIu64 "\",\"ok\":false,"
            "\"code\":\"temporary-failure\",\"retryable\":true}", s->jobs[k].id);
        s->jobs[k].len = (unsigned)n;
        s->jobs[k].state = 3u;
    }
}

static int token(const char *json, unsigned len, uint64_t *value)
{
    char text[24], version[8], ok[8];
    unsigned type;
    uint64_t n = 0u;
    if (gsm_link_storage_json_get(json, len, "v", version, sizeof version, &type) != 1 ||
        type != GSM_LINK_STORAGE_PRIMITIVE || strcmp(version, "1") ||
        gsm_link_storage_json_get(json, len, "ok", ok, sizeof ok, &type) != 1 ||
        type != GSM_LINK_STORAGE_PRIMITIVE || (strcmp(ok, "true") && strcmp(ok, "false")) ||
        gsm_link_storage_json_get(json, len, "id", text, sizeof text, &type) != 1 ||
        type != GSM_LINK_STORAGE_STRING || !text[0] || (text[0] == '0' && text[1])) return 0;
    for (unsigned i = 0; text[i]; ++i) {
        unsigned digit;
        if (text[i] < '0' || text[i] > '9') return 0;
        digit = (unsigned)(text[i] - '0');
        if (n > (UINT64_MAX - digit) / 10u) return 0;
        n = n * 10u + digit;
    }
    *value = n;
    return 1;
}

static int adopt(GsmLinkStorage *s, const char *json, unsigned len)
{
    uint64_t id;
    if (!token(json, len, &id)) return 0;
    if (!s->ready) {
        char schema[8], mode[16], ok[8]; unsigned type;
        if (id || gsm_link_storage_json_get(json,len,"schema",schema,sizeof schema,&type) != 1 ||
            type != GSM_LINK_STORAGE_PRIMITIVE || strcmp(schema,"1") ||
            gsm_link_storage_json_get(json,len,"mode",mode,sizeof mode,&type) != 1 ||
            type != GSM_LINK_STORAGE_STRING || strcmp(mode,s->client ? "client" : "relay") ||
            gsm_link_storage_json_get(json,len,"ok",ok,sizeof ok,&type) != 1 || strcmp(ok,"true")) return 0;
        s->ready = 1;
        return 1;
    }
    if (!id) return 0;
    for (uint64_t i = s->taken; i < s->sent; ++i) {
        unsigned k = (unsigned)(i % GSM_LINK_STORAGE_CREDITS);
        if (s->jobs[k].id != id) continue;
        if (s->jobs[k].state != 2u) return 0;
        memcpy(s->jobs[k].data, json, len);
        s->jobs[k].data[len] = 0;
        s->jobs[k].len = len;
        s->jobs[k].state = 3u;
        return 1;
    }
    return 0;
}

int gsm_link_storage_start(GsmLinkStorage *s, const GsmLinkStorageConfig *cfg)
{
    int ends[2] = {-1,-1}, rc;
    posix_spawn_file_actions_t actions;
    char *argv[10];
#ifdef __APPLE__
    char *environment[] = {"PATH=/usr/bin:/bin", "LC_ALL=C",
        "PYTHONUTF8=1", "PYTHONNOUSERSITE=1", NULL};
#else
    char *environment[] = {"PATH=/usr/bin:/bin", "LC_ALL=C.UTF-8",
        "PYTHONNOUSERSITE=1", NULL};
#endif
    const char *python;
    if (!s || s->started || !cfg || !cfg->worker_path || !*cfg->worker_path ||
        !cfg->database_path || !*cfg->database_path ||
        (cfg->client && (!cfg->device_id || !*cfg->device_id)) ||
        (!cfg->client && cfg->device_id)) return -1;
    memset(s, 0, sizeof *s); s->fd = -1; s->client = !!cfg->client;
#ifdef __APPLE__
    /* Resolve Homebrew's Python using the parent's PATH before starting the
     * worker with a minimal environment. An explicit interpreter still wins. */
    python = cfg->python ? cfg->python : "python3";
#else
    python = cfg->python ? cfg->python : "/usr/bin/python3";
#endif
#ifdef __APPLE__
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, ends)) return -1;
    if (fcntl(ends[0], F_SETFD, FD_CLOEXEC) < 0 ||
        fcntl(ends[1], F_SETFD, FD_CLOEXEC) < 0) {
        close(ends[0]);
        close(ends[1]);
        return -1;
    }
#else
    if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, ends)) return -1;
#endif
    /* Keep dup2 sources distinct from standard descriptors, even if the
     * embedding application started with stdin or stdout closed. */
    for (unsigned i = 0; i < 2u; ++i) {
        if (ends[i] < 3) {
            int copy = fcntl(ends[i], F_DUPFD_CLOEXEC, 3);
            if (copy < 0) { close(ends[0]); close(ends[1]); return -1; }
            close(ends[i]); ends[i] = copy;
        }
    }
    rc = posix_spawn_file_actions_init(&actions);
    if (rc) { close(ends[0]); close(ends[1]); return -1; }
    rc = posix_spawn_file_actions_adddup2(&actions, ends[1], STDIN_FILENO);
    if (!rc) rc = posix_spawn_file_actions_adddup2(&actions, ends[1], STDOUT_FILENO);
    if (!rc) rc = posix_spawn_file_actions_addclose(&actions, ends[0]);
    if (!rc) rc = posix_spawn_file_actions_addclose(&actions, ends[1]);
    argv[0] = (char *)python; argv[1] = (char *)cfg->worker_path;
    argv[2] = "--database"; argv[3] = (char *)cfg->database_path;
    argv[4] = "--mode"; argv[5] = cfg->client ? "client" : "relay";
    argv[6] = cfg->client ? "--device-id" : NULL;
    argv[7] = cfg->client ? (char *)cfg->device_id : NULL; argv[8] = NULL;
    if (!rc) {
#ifdef __APPLE__
        rc = posix_spawnp(&s->child, python, &actions, NULL, argv, environment);
#else
        rc = posix_spawn(&s->child, python, &actions, NULL, argv, environment);
#endif
    }
    posix_spawn_file_actions_destroy(&actions);
    close(ends[1]);
    if (rc) { close(ends[0]); s->child = 0; return -1; }
    s->fd = ends[0]; s->started = 1;
    return 0;
}

int gsm_link_storage_request(GsmLinkStorage *s, const char *method,
    const char *args, unsigned args_len, uint64_t *id)
{
    unsigned k;
    int n;
    uint64_t next;
    if (!s || !s->started || s->failed || !method || !*method || !id ||
        strnlen(method, 33u) > 32u ||
        !gsm_link_storage_json_valid(args, args_len)) return -1;
    for (unsigned i = 0; method[i]; ++i)
        if (!((method[i] >= 'a' && method[i] <= 'z') || method[i] == '_')) return -1;
    if (!s->ready || s->submitted - s->taken >= GSM_LINK_STORAGE_CREDITS) return 0;
    if (s->next_id == UINT64_MAX) { fail(s); return -1; }
    next = s->next_id + 1u;
    k = (unsigned)(s->submitted % GSM_LINK_STORAGE_CREDITS);
    n = snprintf(s->jobs[k].data + 4u, GSM_LINK_STORAGE_RECORD_MAX + 1u,
        "{\"v\":1,\"id\":\"%" PRIu64 "\",\"method\":\"%s\",\"args\":%.*s}",
        next, method, (int)args_len, args);
    if (n < 1 || n > (int)GSM_LINK_STORAGE_RECORD_MAX) return -1;
    put_len(s->jobs[k].data, (unsigned)n);
    s->jobs[k].id = next; s->jobs[k].len = (unsigned)n + 4u;
    s->jobs[k].written = 0u; s->jobs[k].state = 1u;
    s->next_id = *id = next;
    ++s->submitted;
    return 1;
}

void gsm_link_storage_poll(GsmLinkStorage *s)
{
    unsigned budget = 8u;
    if (!s || !s->started || s->failed) return;
    while (s->ready && s->sent < s->submitted && budget--) {
        unsigned k = (unsigned)(s->sent % GSM_LINK_STORAGE_CREDITS);
        ssize_t n = send(s->fd, s->jobs[k].data + s->jobs[k].written,
            s->jobs[k].len - s->jobs[k].written, MSG_DONTWAIT | MSG_NOSIGNAL);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
        if (n <= 0) { fail(s); return; }
        s->jobs[k].written += (unsigned)n;
        if (s->jobs[k].written == s->jobs[k].len) {
            s->jobs[k].state = 2u; ++s->sent;
        }
    }
    budget = 8u;
    while (budget--) {
        unsigned want = 4u;
        ssize_t n;
        if (s->in_len >= 4u) {
            unsigned len = get_len(s->in);
            if (!len || len > GSM_LINK_STORAGE_RECORD_MAX) { fail(s); return; }
            want += len;
        }
        n = recv(s->fd, s->in + s->in_len, want - s->in_len, MSG_DONTWAIT);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
        if (n <= 0) { fail(s); return; }
        s->in_len += (unsigned)n;
        if (s->in_len > 4u && s->in_len == want) {
            if (!adopt(s, (const char *)s->in + 4u, want - 4u)) { fail(s); return; }
            s->in_len = 0u;
        }
    }
    if (s->child > 0) {
        int status;
        pid_t pid = waitpid(s->child, &status, WNOHANG);
        if (pid == s->child || (pid < 0 && errno == ECHILD)) { s->child = 0; fail(s); }
    }
}

int gsm_link_storage_take(GsmLinkStorage *s, GsmLinkStorageReply *reply)
{
    unsigned k;
    if (!s || !reply || s->taken == s->submitted) return 0;
    k = (unsigned)(s->taken % GSM_LINK_STORAGE_CREDITS);
    if (s->jobs[k].state != 3u) return 0;
    reply->id = s->jobs[k].id; reply->len = s->jobs[k].len;
    memcpy(reply->json, s->jobs[k].data, reply->len + 1u);
    memset(&s->jobs[k], 0, sizeof s->jobs[k]); ++s->taken;
    return 1;
}

void gsm_link_storage_stop(GsmLinkStorage *s)
{
    if (!s || !s->started) return;
    if (s->fd >= 0) { close(s->fd); s->fd = -1; }
    if (s->child > 0) {
        int status;
        pid_t child = s->child;
        struct timespec nap = {0, 10000000};
        pid_t done = waitpid(child, &status, WNOHANG);
        if (done == child || (done < 0 && errno == ECHILD)) {
            s->child = 0;
            fail(s); s->started = 0;
            return;
        }
        kill(child, SIGTERM);
        for (unsigned i = 0; i < 100u; ++i) {
            pid_t done = waitpid(child, &status, WNOHANG);
            if (done == child || (done < 0 && errno == ECHILD)) { s->child = 0; break; }
            nanosleep(&nap, NULL);
        }
        if (s->child > 0) {
            kill(child, SIGKILL);
            while (waitpid(child, &status, 0) < 0 && errno == EINTR) {}
            s->child = 0;
        }
    }
    fail(s); s->started = 0;
}
