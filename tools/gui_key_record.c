#include "gui_key_record.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static int find_active(const GuiKeyRecorder *record, int slot)
{
    unsigned i;
    for (i = 0; i < record->active_count; ++i)
        if (record->active[i].slot == slot) return (int)i;
    return -1;
}

static void fail_record(GuiKeyRecorder *record)
{
    if (!record->failed)
        fprintf(stderr, "GUIKEYRECORD: write failed; recording disabled\n");
    record->failed = 1;
    record->enabled = 0;
}

static void write_json_string(FILE *file, const char *text)
{
    const unsigned char *p = (const unsigned char *)(text ? text : "");
    while (*p) {
        if (*p == '"' || *p == '\\') fputc('\\', file);
        if (*p >= 0x20) fputc(*p, file);
        ++p;
    }
}

/* One REPLAY-consumable object.  Shared by the streaming file writer and the
 * ring dump so both outputs stay byte-identical at the object level. */
static GuiKeyRecorder *g_timeline_target;

/* Network milestone object.  Field names and vocab deliberately avoid the
 * "key" substring anywhere: boot_trace's REPLAY scanner finds records with
 * strstr(p, "\"key\""), so these objects are never entered as key events. */
static void emit_net(FILE *file, uint64_t cycle, const char *leg,
                     const char *event)
{
    fputs("  {\"cycle\":", file);
    fprintf(file, "%llu,\"net\":\"", (unsigned long long)cycle);
    write_json_string(file, leg);
    fputs("\",\"event\":\"", file);
    write_json_string(file, event);
    fputs("\"}", file);
}

static void emit_object(FILE *file, const char *name, uint64_t down_cycle,
                        uint64_t up_cycle, int row, int col, int matrix)
{
    uint64_t hold = up_cycle >= down_cycle ? up_cycle - down_cycle : 0;
    if (hold == 0) hold = 1;
    fputs("  {\"key\":\"", file);
    write_json_string(file, name);
    fprintf(file, "\",\"cycle\":%llu,\"hold\":%llu,\"up\":%llu",
            (unsigned long long)down_cycle,
            (unsigned long long)hold,
            (unsigned long long)up_cycle);
    if (matrix)
        fprintf(file, ",\"row\":%d,\"col\":%d", row, col);
    fputc('}', file);
}

static void ring_push(GuiKeyRecorder *record, const GuiKeyRecordActive *key,
                      uint64_t up_cycle)
{
    GuiKeyRecordEntry *slot;
    if (record->ring_count < GUI_KEY_RECORD_RING_MAX) {
        slot = &record->ring[(record->ring_start + record->ring_count) %
                             GUI_KEY_RECORD_RING_MAX];
        ++record->ring_count;
    } else {
        slot = &record->ring[record->ring_start];
        record->ring_start = (record->ring_start + 1u) % GUI_KEY_RECORD_RING_MAX;
    }
    slot->down_cycle = key->down_cycle;
    slot->up_cycle = up_cycle;
    slot->row = key->row;
    slot->col = key->col;
    slot->matrix = key->matrix;
    memcpy(slot->name, key->name, sizeof(slot->name));
}

static void emit(GuiKeyRecorder *record, const GuiKeyRecordActive *key,
                 uint64_t up_cycle)
{
    /* Keep the closing bracket on disk at all times.  A completed edge can
     * therefore be parsed even if the process dies before gui_shutdown(). */
    if (fseek(record->file, -2L, SEEK_END) != 0) {
        fail_record(record);
        return;
    }
    if (!record->first && fputs(",\n", record->file) < 0) {
        fail_record(record);
        return;
    }
    emit_object(record->file, key->name, key->down_cycle, up_cycle,
                key->row, key->col, key->matrix);
    /* fflush after every completed record: the file survives a hard crash. */
    if (fputs("\n]\n", record->file) == EOF || fflush(record->file) != 0)
        fail_record(record);
    else
        record->first = 0;
}

static void emit_ready(GuiKeyRecorder *record)
{
    while (record->active_count && record->active[0].released) {
        /* The ring is always on, independent of file mode. */
        ring_push(record, &record->active[0], record->active[0].up_cycle);
        if (record->enabled) {
            emit(record, &record->active[0], record->active[0].up_cycle);
            if (!record->enabled) break;
        }
        if (record->active_count > 1u)
            memmove(&record->active[0], &record->active[1],
                    (record->active_count - 1u) * sizeof(record->active[0]));
        --record->active_count;
    }
}

int gui_key_record_open(GuiKeyRecorder *record, const char *path)
{
    if (!record) return 0;
    memset(record, 0, sizeof(*record));
    if (!path || !*path) return 0;
    record->file = fopen(path, "w");
    if (!record->file) {
        fprintf(stderr, "GUIKEYRECORD: cannot open '%s': %s\n", path, strerror(errno));
        return 0;
    }
    if (fputs("[\n]\n", record->file) < 0 || fflush(record->file) != 0) {
        fclose(record->file);
        record->file = NULL;
        fprintf(stderr, "GUIKEYRECORD: cannot initialize '%s'\n", path);
        return 0;
    }
    record->first = 1;
    record->enabled = 1;
    return 1;
}

void gui_key_record_edge(GuiKeyRecorder *record, int slot, const char *name,
                         int down, uint64_t cycle, int row, int col, int matrix)
{
    GuiKeyRecordActive *key;
    int index;
    if (!record) return;
    record->last_cycle = cycle;
    index = find_active(record, slot);
    if (down) {
        if (index >= 0) return;
        if (record->active_count >= GUI_KEY_RECORD_MAX) {
            fprintf(stderr, "GUIKEYRECORD: too many held keys; edge ignored\n");
            return;
        }
        key = &record->active[record->active_count++];
        key->slot = slot;
        key->released = 0;
        key->down_cycle = cycle;
        key->row = row; key->col = col; key->matrix = matrix;
        snprintf(key->name, sizeof(key->name), "%s", name ? name : "?");
        return;
    }
    if (index < 0) return;
    key = &record->active[index];
    key->released = 1;
    key->up_cycle = cycle;
    emit_ready(record);
}

void gui_key_record_flush(GuiKeyRecorder *record, uint64_t cycle)
{
    unsigned i;
    if (!record) return;
    record->last_cycle = cycle;
    for (i = 0; i < record->active_count; ++i) {
        record->active[i].released = 1;
        record->active[i].up_cycle = cycle;
    }
    emit_ready(record);
}

void gui_key_record_close(GuiKeyRecorder *record, uint64_t cycle)
{
    if (!record || !record->file) return;
    gui_key_record_flush(record, cycle);
    if (!record->failed) fflush(record->file);
    fclose(record->file);
    record->file = NULL;
    record->enabled = 0;
}

void gui_key_record_net(GuiKeyRecorder *record, uint64_t cycle,
                        const char *leg, const char *event)
{
    GuiKeyRecordNet *slot;
    if (!record || !leg || !event) return;
    if (record->net_count < GUI_KEY_RECORD_NET_MAX) {
        slot = &record->net[(record->net_start + record->net_count) %
                            GUI_KEY_RECORD_NET_MAX];
        ++record->net_count;
    } else {
        slot = &record->net[record->net_start];
        record->net_start = (record->net_start + 1u) % GUI_KEY_RECORD_NET_MAX;
    }
    slot->cycle = cycle;
    snprintf(slot->leg, sizeof(slot->leg), "%s", leg);
    snprintf(slot->event, sizeof(slot->event), "%s", event);
}

void gui_key_record_publish(GuiKeyRecorder *record)
{
    g_timeline_target = record;
}

void dct3_mt_timeline_note(const char *leg, const char *event)
{
    if (!g_timeline_target || !leg || !event) return;
    gui_key_record_net(g_timeline_target, g_timeline_target->last_cycle,
                       leg, event);
}

typedef struct {
    uint64_t cycle;
    unsigned kind; /* 0 = key, 1 = net; keys first on a cycle tie */
    unsigned seq;  /* insertion order: keeps the sort stable */
    unsigned idx;  /* ring/active/net index */
    unsigned held; /* key only: 1 = still held at dump time */
} DumpItem;

static int dump_item_less(const void *pa, const void *pb)
{
    const DumpItem *a = (const DumpItem *)pa;
    const DumpItem *b = (const DumpItem *)pb;
    if (a->cycle != b->cycle) return a->cycle < b->cycle ? -1 : 1;
    if (a->kind != b->kind) return a->kind < b->kind ? -1 : 1;
    if (a->seq != b->seq) return a->seq < b->seq ? -1 : 1;
    return 0;
}

int gui_key_record_dump(const GuiKeyRecorder *record, const char *path)
{
    return gui_key_record_dump_at(record, path,
                                  record ? record->last_cycle : 0);
}

int gui_key_record_dump_at(const GuiKeyRecorder *record, const char *path,
                           uint64_t cycle)
{
    FILE *file;
    unsigned i, n = 0;
    DumpItem *items;
    if (!record || !path || !*path) return -1;
    file = fopen(path, "w");
    if (!file) {
        fprintf(stderr, "GUIKEYDUMP: cannot open '%s': %s\n", path, strerror(errno));
        return -1;
    }
    fputs("[\n", file);
    if (record->net_count == 0 && record->active_count == 0) {
        /* Legacy fast path: keys only, ring order, byte-identical output. */
        for (i = 0; i < record->ring_count; ++i) {
            const GuiKeyRecordEntry *e =
                &record->ring[(record->ring_start + i) % GUI_KEY_RECORD_RING_MAX];
            if (i) fputs(",\n", file);
            emit_object(file, e->name, e->down_cycle, e->up_cycle,
                        e->row, e->col, e->matrix);
            fputc('\n', file);
        }
    } else {
        items = (DumpItem *)malloc((size_t)(record->ring_count +
                                            record->active_count +
                                            record->net_count) *
                                   sizeof(*items));
        if (!items) {
            fclose(file);
            fprintf(stderr, "GUIKEYDUMP: out of memory for '%s'\n", path);
            return -1;
        }
        for (i = 0; i < record->ring_count; ++i) {
            const GuiKeyRecordEntry *e =
                &record->ring[(record->ring_start + i) % GUI_KEY_RECORD_RING_MAX];
            items[n].cycle = e->down_cycle;
            items[n].kind = 0; items[n].seq = n; items[n].idx = i;
            items[n].held = 0; ++n;
        }
        for (i = 0; i < record->active_count; ++i) {
            items[n].cycle = record->active[i].down_cycle;
            items[n].kind = 0; items[n].seq = n; items[n].idx = i;
            items[n].held = 1; ++n;
        }
        for (i = 0; i < record->net_count; ++i) {
            const GuiKeyRecordNet *e =
                &record->net[(record->net_start + i) % GUI_KEY_RECORD_NET_MAX];
            items[n].cycle = e->cycle;
            items[n].kind = 1; items[n].seq = n; items[n].idx = i;
            items[n].held = 0; ++n;
        }
        qsort(items, n, sizeof(*items), dump_item_less);
        for (i = 0; i < n; ++i) {
            if (i) fputs(",\n", file);
            if (items[i].kind == 0) {
                if (items[i].held) {
                    const GuiKeyRecordActive *k =
                        &record->active[items[i].idx];
                    /* Released-but-unflushed keeps its edge; still-held
                     * keys close at the dump cycle. */
                    uint64_t up = k->released ? k->up_cycle : cycle;
                    emit_object(file, k->name, k->down_cycle, up,
                                k->row, k->col, k->matrix);
                } else {
                    const GuiKeyRecordEntry *e =
                        &record->ring[(record->ring_start + items[i].idx) %
                                      GUI_KEY_RECORD_RING_MAX];
                    emit_object(file, e->name, e->down_cycle, e->up_cycle,
                                e->row, e->col, e->matrix);
                }
            } else {
                const GuiKeyRecordNet *e =
                    &record->net[(record->net_start + items[i].idx) %
                                 GUI_KEY_RECORD_NET_MAX];
                emit_net(file, e->cycle, e->leg, e->event);
            }
            fputc('\n', file);
        }
        free(items);
    }
    fputs("]\n", file);
    if (ferror(file)) {
        fclose(file);
        fprintf(stderr, "GUIKEYDUMP: write failed for '%s'\n", path);
        return -1;
    }
    if (fclose(file) != 0) {
        fprintf(stderr, "GUIKEYDUMP: close failed for '%s': %s\n", path,
                strerror(errno));
        return -1;
    }
    return (int)(record->ring_count + record->active_count + record->net_count);
}

void gui_key_record_dump_path(char *out, size_t cap)
{
    const char *pre = getenv("GUIKEYDUMP");
    time_t now;
    struct tm *tm;
    if (!out || cap == 0) return;
    if (!pre || !*pre) pre = "build/gui_keys";
    now = time(NULL);
    tm = localtime(&now);
    if (!tm)
        snprintf(out, cap, "%s_unknown.json", pre);
    else
        snprintf(out, cap, "%s_%04d%02d%02d_%02d%02d%02d.json", pre,
                 tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday,
                 tm->tm_hour, tm->tm_min, tm->tm_sec);
}
