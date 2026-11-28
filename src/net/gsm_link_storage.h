/* Native-only private storage IPC. No machine, firmware or DSP references.
 *
 * Startup/shutdown belong to the composition lifecycle. While running, one
 * network owner pumps a bounded nonblocking local stream. The SQLite process
 * may block on disk; no emulator or media thread waits for a commit. A request
 * consumes one credit until its reply is explicitly taken. These live objects
 * and their file descriptors must never enter a machine snapshot.
 */
#ifndef GSM_LINK_STORAGE_H
#define GSM_LINK_STORAGE_H

#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

#define GSM_LINK_STORAGE_RECORD_MAX 4096u
#define GSM_LINK_STORAGE_CREDITS 16u

typedef struct GsmLinkStorageConfig {
    const char *python; /* NULL selects /usr/bin/python3; no shell is used. */
    const char *worker_path;
    const char *database_path;
    const char *device_id; /* required in client mode, absent in relay mode */
    int client;
} GsmLinkStorageConfig;

typedef struct GsmLinkStorageReply {
    uint64_t id;
    unsigned len;
    char json[GSM_LINK_STORAGE_RECORD_MAX + 1u];
} GsmLinkStorageReply;

typedef struct GsmLinkStorage {
    int fd;
    pid_t child;
    int started, ready, failed, client;
    uint64_t next_id, submitted, sent, taken;
    unsigned in_len;
    uint8_t in[GSM_LINK_STORAGE_RECORD_MAX + 4u];
    struct {
        uint64_t id;
        unsigned len, written;
        unsigned state; /* 0 free, 1 queued, 2 sent, 3 complete */
        char data[GSM_LINK_STORAGE_RECORD_MAX + 5u];
    } jobs[GSM_LINK_STORAGE_CREDITS];
} GsmLinkStorage;

/* Zero-initialize before first start; an already-started owner is rejected. */
int gsm_link_storage_start(GsmLinkStorage *storage, const GsmLinkStorageConfig *config);
/* Returns 1 on admission, 0 on backpressure/not-ready, -1 on invalid/failure.
 * The caller retains semantic work until admission. args is an ASCII JSON
 * object, never a shell fragment. IDs are minted only after actual admission. */
int gsm_link_storage_request(GsmLinkStorage *storage, const char *method,
    const char *args, unsigned args_len, uint64_t *id);
void gsm_link_storage_poll(GsmLinkStorage *storage);
int gsm_link_storage_take(GsmLinkStorage *storage, GsmLinkStorageReply *reply);
/* Lifecycle only: terminate/reap the storage process after its network owner
 * is stopped. Any unconfirmed operation remains recoverable in the journal. */
void gsm_link_storage_stop(GsmLinkStorage *storage);

/* Read one field from the private worker's bounded ASCII JSON object.
 * Strings are copied without their quotes; objects/arrays retain JSON syntax.
 * Escapes are intentionally excluded from this fixed metadata/base64 protocol.
 * Returns 1 present, 0 absent, -1 malformed/insufficient output capacity. */
enum GsmLinkStorageJsonType {
    GSM_LINK_STORAGE_OBJECT = 1, GSM_LINK_STORAGE_ARRAY = 2,
    GSM_LINK_STORAGE_STRING = 3, GSM_LINK_STORAGE_PRIMITIVE = 4
};
int gsm_link_storage_json_get(const char *json, unsigned len, const char *key,
    char *value, unsigned capacity, unsigned *type);
int gsm_link_storage_json_item(const char *json, unsigned len, unsigned index,
    char *value, unsigned capacity, unsigned *type);
int gsm_link_storage_json_valid(const char *json, unsigned len);

#endif
