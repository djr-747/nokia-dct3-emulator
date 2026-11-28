#ifndef DCT3_GUI_KEY_RECORD_H
#define DCT3_GUI_KEY_RECORD_H

#include <stdint.h>
#include <stdio.h>

/* GUIKEYRECORD keeps only currently held keys in memory.  The emitted objects
 * are directly consumable by boot_trace's REPLAY parser.
 *
 * The completed-press ring is ALWAYS ON (no env var): keys are sparse, so
 * retaining the last 1024 is cheap, and the GUI's Dump-keys button can then
 * write post-hoc REPLAY-compatible JSON without pre-arming. */
#define GUI_KEY_RECORD_MAX 32
#define GUI_KEY_RECORD_NAME_MAX 16
#define GUI_KEY_RECORD_RING_MAX 1024
/* Network-milestone ring: MT SMS / MT+MO call legs share the key timeline.
 * Leg/event vocab carries no "key" substring, so boot_trace's REPLAY scanner
 * (a strstr for "key") skips net objects without breaking key replay. */
#define GUI_KEY_RECORD_NET_MAX 1024
#define GUI_KEY_RECORD_LEG_MAX 12
#define GUI_KEY_RECORD_EVENT_MAX 24

typedef struct {
    int slot;
    int released;
    uint64_t down_cycle;
    uint64_t up_cycle;
    int row, col, matrix;
    char name[GUI_KEY_RECORD_NAME_MAX];
} GuiKeyRecordActive;

typedef struct {
    uint64_t down_cycle;
    uint64_t up_cycle;
    int row, col, matrix;
    char name[GUI_KEY_RECORD_NAME_MAX];
} GuiKeyRecordEntry;

typedef struct {
    uint64_t cycle;
    char leg[GUI_KEY_RECORD_LEG_MAX];
    char event[GUI_KEY_RECORD_EVENT_MAX];
} GuiKeyRecordNet;

typedef struct {
    FILE *file;
    uint64_t last_cycle;
    unsigned active_count;
    int first;
    int enabled;
    int failed;
    GuiKeyRecordActive active[GUI_KEY_RECORD_MAX];
    unsigned ring_start;
    unsigned ring_count;
    GuiKeyRecordEntry ring[GUI_KEY_RECORD_RING_MAX];
    unsigned net_start;
    unsigned net_count;
    GuiKeyRecordNet net[GUI_KEY_RECORD_NET_MAX];
} GuiKeyRecorder;

int gui_key_record_open(GuiKeyRecorder *record, const char *path);
void gui_key_record_edge(GuiKeyRecorder *record, int slot, const char *name,
                         int down, uint64_t cycle, int row, int col, int matrix);
void gui_key_record_flush(GuiKeyRecorder *record, uint64_t cycle);
void gui_key_record_close(GuiKeyRecorder *record, uint64_t cycle);
/* Cycle-stamped network milestone (MT SMS / call legs).  SDL-free. */
void gui_key_record_net(GuiKeyRecorder *record, uint64_t cycle,
                        const char *leg, const char *event);
/* Publish the timeline target for adapter tap notes (GUI frontend owns the
 * instance; NULL unpublishes).  Notes with no published target are dropped. */
void gui_key_record_publish(GuiKeyRecorder *record);
/* Adapter tap hook (strong def here; adapters declare it weak so headless
 * builds without this TU run the taps as no-ops).  Stamps with the published
 * recorder's last_cycle: the adapters have no emulator-cycle domain, so a
 * note lands at the current frame/edge cycle (sub-frame skew by design). */
void dct3_mt_timeline_note(const char *leg, const char *event);
/* Write the completed-press ring to path as REPLAY-compatible JSON.
 * Returns the entry count, or -1 on error. */
int gui_key_record_dump(const GuiKeyRecorder *record, const char *path);
/* Merged timeline dump: ring keys + net milestones in cycle order, plus
 * still-held keys with up_cycle=cycle.  Key objects stay byte-identical to
 * the streaming writer; net objects are {"cycle","net","event"} triplets the
 * REPLAY scanner skips.  Returns the total object count, or -1 on error. */
int gui_key_record_dump_at(const GuiKeyRecorder *record, const char *path,
                           uint64_t cycle);
/* Timestamped default dump path: <GUIKEYDUMP|build/gui_keys>_YYYYMMDD_HHMMSS.json */
void gui_key_record_dump_path(char *out, size_t cap);

#endif
