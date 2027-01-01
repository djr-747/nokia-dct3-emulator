#include "sim_host.h"
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef DCT3_NME3
#include <sys/stat.h>

/* Existing cards can be hard links. Compare parent directories as well
 * because two spellings of an output can name the same future file. */
static bool same_node(const char *a, const char *b)
{
    struct stat x, y;
    return !stat(a, &x) && !stat(b, &y) && x.st_dev == y.st_dev && x.st_ino == y.st_ino;
}

static bool same_path(const char *a, const char *b)
{
    if (!a || !b || !*a || !*b)
        return false;
    if (!strcmp(a, b) || same_node(a, b))
        return true;
    const char *x = strrchr(a, '/'), *y = strrchr(b, '/');
    if (strcmp(x ? x + 1 : a, y ? y + 1 : b))
        return false;
    char left[SIM_PATH_SIZE] = ".", right[SIM_PATH_SIZE] = ".";
    if ((x && x - a >= SIM_PATH_SIZE - 1) || (y && y - b >= SIM_PATH_SIZE - 1))
        return true;
    if (x) memcpy(left, a, (size_t)(x - a) + 1);
    if (y) memcpy(right, b, (size_t)(y - b) + 1);
    return same_node(left, right);
}

static bool other_reader(const SimHost *h, bool handset, const char *path)
{
    const char *out = handset ? h->output : h->handset_output;
    const SimStore *other = handset ? &h->store : &h->handset_store;
    return same_path(out, path) || same_path(other->path, path);
}
#endif

const char *sim_host_error(void)
{
    if (errno == ENXIO) return "Create or load a card first";
    if (errno == EXDEV) return "File used by other reader";
    if (errno == EBUSY) return "Save before switching";
    if (errno == ENODEV) return "Physical SIM reader";
    return sim_store_error();
}

static int upcoming(SimHost *h, const char *cursor)
{
    if (!cursor) {
        h->events = NULL;
        h->next = LONG_MAX;
        return 1;
    }
    char *end;
    errno = 0;
    long step = strtol(cursor, &end, 10);
    if (*cursor < '0' || *cursor > '9' || errno || step < h->next ||
        *end != ':' || !end[1] || step == LONG_MAX) {
        fprintf(stderr, "[sim] SIM_EVENTS requires ordered STEP:action entries\n");
        return 0;
    }
    h->next = step;
    h->events = end + 1;
    return 1;
}

int sim_host_start(SimHost *h, Dct3Machine *m, const char *profile,
                   const char *input, const char *output, const char *events,
                   const char *checkpoint)
{
    *h = (SimHost){.output = output};
    SimState *slot = &m->mad2.sim;
    if (slot->reader && (profile || input || output || events || checkpoint)) {
        fprintf(stderr, "[sim] physical reader cannot load or save virtual cards or snapshots\n");
        return 0;
    }
    if ((input && profile) || (checkpoint && (input || profile)) ||
        (output && !*output)) {
        fprintf(stderr, "[sim] choose one of SIM_IN, SIM_PROFILE or SNAPSHOT_IN"
                        " and a nonempty SIM_OUT path\n");
        return 0;
    }
    if (!upcoming(h, events))
        return 0;
    if (!input && !profile)
        return 1;
    SimCard candidate;
    if (input ? !sim_store_read(&h->store, &candidate, input)
              : !sim_store_new(&h->store, &candidate, profile)) {
        fprintf(stderr, "[sim] %s failed: %s\n", input ? "SIM_IN" : "SIM_PROFILE",
                sim_host_error());
        return 0;
    }
    if (profile) /* Apply explicit cold-boot PIN policy only to a new card. */
        memcpy(candidate.media.codes, slot->card.media.codes, sizeof candidate.media.codes);
    if (!machine_mount_sim(m, &candidate, 0))
        return 0;
    printf("[sim] %s %s (fresh session%s)\n", input ? "SIM_IN" : "SIM_PROFILE",
           input ? input : profile, h->store.imported ? ", read-only source" : "");
    return 1;
}

#ifdef DCT3_NME3
int sim_host_handset_start(SimHost *h, Dct3Machine *m,
                           const SimHandsetConfig *config, const char *checkpoint)
{
    const char *profile = config->profile, *input = config->input, *output = config->output;
    const char *enable = config->pin_enabled;
    if (!profile && (enable || config->pin || config->puk)) {
        fprintf(stderr, "[sim] handset PIN settings need a new HS_SIM_PROFILE\n");
        return 0;
    }
    if (!input && !profile && !output)
        return 1;
    if (!m->mad2.model || m->mad2.model->lcd.controller != LCD_RTE2HJ ||
        (input && profile) || (checkpoint && (input || profile)) ||
        (output && !*output)) {
        fprintf(stderr, "[sim] choose at most one of HS_SIM_IN, HS_SIM_PROFILE or "
                        "SNAPSHOT_IN on the 6090 and a nonempty HS_SIM_OUT path\n");
        return 0;
    }
    if (other_reader(h, true, output) || other_reader(h, true, input)) {
        fprintf(stderr, "[sim] use separate card files for radio and handset\n");
        return 0;
    }
    h->handset_output = output;
    if (!input && !profile)
        return 1;
    SimCard candidate;
    if (input ? !sim_store_read(&h->handset_store, &candidate, input)
              : !sim_store_new(&h->handset_store, &candidate, profile)) {
        fprintf(stderr, "[sim] %s failed: %s\n", input ? "HS_SIM_IN" : "HS_SIM_PROFILE",
                sim_host_error());
        return 0;
    }
    if (profile && ((enable && strcmp(enable, "0") && strcmp(enable, "1")) ||
                    !sim_set_code(&candidate, 0, config->pin, config->puk,
                                  enable && !strcmp(enable, "1")))) {
        fprintf(stderr, "[sim] expected HS_SIMPINON=0 or 1, 4-8 PIN digits and 8 PUK digits\n");
        return 0;
    }
    if (!machine_mount_handset_sim(m, &candidate, 0)) {
        fprintf(stderr, "[sim] failed to mount the handset SIM before boot\n");
        return 0;
    }
    printf("[sim] %s %s (handset reader)\n", input ? "HS_SIM_IN" : "HS_SIM_PROFILE",
           input ? input : profile);
    return 1;
}
#endif

SimHostSlot sim_host_slot(SimHost *h, const Dct3Machine *m, bool handset)
{
    if (handset) {
#ifdef DCT3_NME3
        if (m->mad2.model && m->mad2.model->sim_reader_order) {
            const Rte2hjReader *r = &m->mad2.mbus.handset.reader;
            return (SimHostSlot){&h->handset_store, &r->card, r->insert_cyc,
                                 r->apdus, r->present, false};
        }
#endif
        return (SimHostSlot){0};
    }
    const SimState *r = &m->mad2.sim;
    return (SimHostSlot){&h->store, &r->card, r->insert_cyc, r->apdus, r->present, !!r->reader};
}

int sim_host_present(Dct3Machine *m, bool handset, bool present)
{
    if (handset) {
#ifdef DCT3_NME3
        if (machine_handset_sim_present(m, present))
            return 1;
#endif
        errno = ENXIO;
        return 0;
    }
    if (m->mad2.sim.reader) {
        errno = ENODEV;
        return 0;
    }
    mad2_sim_set_present(&m->mad2, present);
    return 1;
}

int sim_host_write(SimHost *h, const Dct3Machine *m, bool handset, const char *path)
{
    SimHostSlot slot = sim_host_slot(h, m, handset);
    if (slot.physical || !sim_image_size(slot.card)) {
        errno = slot.physical ? ENODEV : ENXIO;
        return 0;
    }
#ifdef DCT3_NME3
    if (other_reader(h, handset, path ? path : slot.store->path)) {
        errno = EXDEV;
        return 0;
    }
#endif
    return sim_store_write(slot.store, slot.card, path);
}

int sim_host_change_reader(SimHost *h, Dct3Machine *m, bool handset, int load, const char *source)
{
    SimHostSlot slot = sim_host_slot(h, m, handset);
    if (slot.physical || !slot.store) {
        errno = slot.physical ? ENODEV : ENXIO;
        return 0;
    }
    if (sim_store_dirty(slot.store, slot.card)) {
        errno = EBUSY;
        return 0;
    }
#ifdef DCT3_NME3
    if (load && other_reader(h, handset, source)) {
        errno = EXDEV;
        return 0;
    }
#endif
    SimStore next;
    SimCard candidate;
    if (load ? !sim_store_read(&next, &candidate, source)
             : !sim_store_new(&next, &candidate, source))
        return 0;
#ifdef DCT3_NME3
    int ok = handset ? machine_mount_handset_sim(m, &candidate, 1)
                     : machine_mount_sim(m, &candidate, 1);
#else
    int ok = machine_mount_sim(m, &candidate, 1);
#endif
    if (!ok) {
        errno = EINVAL;
        return 0;
    }
    *slot.store = next;
    return 1;
}

int sim_host_change(SimHost *h, Dct3Machine *m, int load, const char *source)
{
    return sim_host_change_reader(h, m, false, load, source);
}

static int apply(SimHost *h, Dct3Machine *m, bool handset, const char *s)
{
    if (!strcmp(s, "remove") || !strcmp(s, "insert"))
        return sim_host_present(m, handset, *s == 'i');
    if (!strncmp(s, "load=", 5))
        return sim_host_change_reader(h, m, handset, 1, s + 5);
    if (!strncmp(s, "new=", 4))
        return sim_host_change_reader(h, m, handset, 0, s + 4);
    if (!strncmp(s, "save-as=", 8))
        return sim_host_write(h, m, handset, s + 8);
    if (!strcmp(s, "save"))
        return sim_host_write(h, m, handset, NULL);
    errno = EINVAL;
    return 0;
}

int sim_host_event(SimHost *h, Dct3Machine *m, long step)
{
    while (h->events && step >= h->next) {
        size_t n = strcspn(h->events, ";");
        char action[SIM_PATH_SIZE + sizeof "handset-save-as="];
        if (!n || n >= sizeof action) {
            fprintf(stderr, "[sim] SIM_EVENTS bad entry at %ld\n", h->next);
            return 0;
        }
        memcpy(action, h->events, n);
        action[n] = 0;
        const bool handset = !strncmp(action, "handset-", 8);
        if (handset && !sim_host_slot(h, m, true).store) {
            fprintf(stderr, "[sim] no handset reader at step %ld\n", h->next);
            return 0;
        }
        if (!apply(h, m, handset, action + (handset ? 8 : 0))) {
            fprintf(stderr, "[sim] event %ld %s failed: %s\n", h->next, action, sim_host_error());
            return 0;
        }
        const SimHostSlot st = sim_host_slot(h, m, handset);
        printf("[sim] event step=%ld cycle=%llu %s present=%u insert=%llu apdus=%llu\n",
               step, (unsigned long long)m->mad2.rtc_mono, action, st.present,
               (unsigned long long)st.insert_cyc, (unsigned long long)st.apdus);
        if (!upcoming(h, h->events[n] ? h->events + n + 1 : NULL))
            return 0;
    }
    return 1;
}

int sim_host_finish(SimHost *h, const Dct3Machine *m)
{
    if (h->events) {
        fprintf(stderr, "[sim] unreached SIM_EVENTS step %ld\n", h->next);
        return 0;
    }
#ifdef DCT3_NME3
    if (h->handset_output) {
        const Rte2hjReader *r = &m->mad2.mbus.handset.reader;
        const char *path = h->handset_output;
        const char *copy = strcmp(h->handset_store.path, path) ? path : NULL;
        if (!sim_host_write(h, m, true, copy)) {
            fprintf(stderr, "[sim] HS_SIM_OUT failed: %s\n", sim_host_error());
            return 0;
        }
        printf("[sim] HS_SIM_OUT %s (%zu bytes)\n", path, sim_image_size(&r->card));
    }
#endif
    if (!h->output)
        return 1;
    const SimCard *card = &m->mad2.sim.card;
    // Writing back to the selected file is Save. Everything else is
    // Save As, even if a swap left the original input at the output path.
    const char *copy = strcmp(h->store.path, h->output) ? h->output : NULL;
    if (!sim_host_write(h, m, false, copy)) {
        fprintf(stderr, "[sim] SIM_OUT failed: %s\n", sim_host_error());
        return 0;
    }
    printf("[sim] SIM_OUT %s (%zu bytes)\n", h->output, sim_image_size(card));
    return 1;
}
