#include "sim_host.h"
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const char *sim_host_error(void)
{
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

int sim_host_change(SimHost *h, Dct3Machine *m, int load, const char *source)
{
    if (m->mad2.sim.reader) {
        errno = ENODEV;
        return 0;
    }
    if (sim_store_dirty(&h->store, &m->mad2.sim.card)) {
        errno = EBUSY;
        return 0;
    }
    SimStore next;
    SimCard candidate;
    if (load ? !sim_store_read(&next, &candidate, source)
             : !sim_store_new(&next, &candidate, source))
        return 0;
    if (!machine_mount_sim(m, &candidate, 1))
        return 0;
    h->store = next;
    return 1;
}

static int apply(SimHost *h, Dct3Machine *m, const char *s)
{
    if (!strcmp(s, "remove") || !strcmp(s, "insert")) {
        mad2_sim_set_present(&m->mad2, *s == 'i');
        return 1;
    }
    if (!strncmp(s, "load=", 5))
        return sim_host_change(h, m, 1, s + 5);
    if (!strncmp(s, "new=", 4))
        return sim_host_change(h, m, 0, s + 4);
    if (!strncmp(s, "save-as=", 8))
        return sim_store_write(&h->store, &m->mad2.sim.card, s + 8);
    if (!strcmp(s, "save"))
        return sim_store_write(&h->store, &m->mad2.sim.card, NULL);
    errno = EINVAL;
    return 0;
}

int sim_host_event(SimHost *h, Dct3Machine *m, long step)
{
    while (h->events && step >= h->next) {
        size_t n = strcspn(h->events, ";");
        char action[SIM_PATH_SIZE + 9];
        if (!n || n >= sizeof action) {
            fprintf(stderr, "[sim] SIM_EVENTS bad entry at %ld\n", h->next);
            return 0;
        }
        memcpy(action, h->events, n);
        action[n] = 0;
        if (!apply(h, m, action)) {
            fprintf(stderr, "[sim] event %ld %s failed: %s\n", h->next, action, sim_host_error());
            return 0;
        }
        const SimState *st = &m->mad2.sim;
        printf("[sim] event step=%ld cycle=%llu %s present=%u insert=%llu apdus=%llu\n",
               step, (unsigned long long)m->mad2.rtc_mono, action, st->present,
               (unsigned long long)st->insert_cyc, (unsigned long long)st->apdus);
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
    if (!h->output)
        return 1;
    const SimCard *card = &m->mad2.sim.card;
    // Writing back to the selected file is Save. Everything else is
    // Save As, even if a swap left the original input at the output path.
    const char *copy = strcmp(h->store.path, h->output) ? h->output : NULL;
    if (!sim_store_write(&h->store, card, copy)) {
        fprintf(stderr, "[sim] SIM_OUT failed: %s\n", sim_host_error());
        return 0;
    }
    printf("[sim] SIM_OUT %s (%zu bytes)\n", h->output, sim_image_size(card));
    return 1;
}
