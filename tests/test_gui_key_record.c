#include "../tools/gui_key_record.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* Scratch templates: never hardcode /tmp — the surrounding tmpfs is
 * quota-capped and flakes data writes with EIO. Makefile exports
 * TMPDIR=repo tmp/ (roomy, gitignored); fall back to "." like
 * test_dsp_drom_select.c. Assertions below are unchanged. */
static void keyrec_tmp_template(char *out, size_t cap, const char *leaf)
{
    const char *tmpdir = getenv("TMPDIR");
    if (!tmpdir || !*tmpdir) tmpdir = ".";
    snprintf(out, cap, "%s/%s-XXXXXX", tmpdir, leaf);
}

static char *read_file(const char *path)
{
    FILE *file = fopen(path, "rb");
    long size;
    char *text;
    size_t got;
    assert(file);
    assert(fseek(file, 0, SEEK_END) == 0);
    size = ftell(file);
    assert(size >= 0);
    assert(fseek(file, 0, SEEK_SET) == 0);
    text = (char *)malloc((size_t)size + 1u);
    assert(text);
    got = fread(text, 1, (size_t)size, file);
    assert(got == (size_t)size);
    text[got] = 0;
    fclose(file);
    return text;
}

static const char *skip_ws(const char *p)
{
    while (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t') ++p;
    return p;
}

static void expect_char(const char **p, char c)
{
    *p = skip_ws(*p);
    assert(**p == c);
    ++*p;
}

static void parse_string(const char **p, char *out, size_t cap)
{
    size_t n = 0;
    *p = skip_ws(*p);
    assert(*(*p)++ == '"');
    while (**p && **p != '"') {
        char c = *(*p)++;
        if (c == '\\') c = *(*p)++;
        assert(c >= 0x20);
        if (n + 1 < cap) out[n++] = c;
    }
    assert(*(*p)++ == '"');
    out[n] = 0;
}

static uint64_t parse_u64(const char **p)
{
    uint64_t value = 0;
    int digits = 0;
    *p = skip_ws(*p);
    while (**p >= '0' && **p <= '9') {
        value = value * 10u + (unsigned)(*(*p)++ - '0');
        digits = 1;
    }
    assert(digits);
    return value;
}

static void expect_field(const char **p, const char *name)
{
    char field[16];
    parse_string(p, field, sizeof(field));
    assert(strcmp(field, name) == 0);
    expect_char(p, ':');
}

/* This follows the subset consumed by boot_trace's REPLAY scanner: key,
 * cycle/hold, and explicit row/col overrides.  It validates structure and
 * relationships instead of merely searching for expected substrings. */
static unsigned parse_replay_array(const char *text)
{
    const char *p = text;
    unsigned count = 0;
    expect_char(&p, '[');
    p = skip_ws(p);
    while (*p != ']') {
        char key[16];
        uint64_t cycle, hold, up;
        expect_char(&p, '{');
        expect_field(&p, "key"); parse_string(&p, key, sizeof(key));
        expect_char(&p, ','); expect_field(&p, "cycle"); cycle = parse_u64(&p);
        expect_char(&p, ','); expect_field(&p, "hold"); hold = parse_u64(&p);
        expect_char(&p, ','); expect_field(&p, "up"); up = parse_u64(&p);
        assert(hold == (up > cycle ? up - cycle : 1));
        assert(hold != 0);
        p = skip_ws(p);
        if (strcmp(key, "SL") == 0) {
            uint64_t row, col;
            assert(cycle == 100 && hold == 40 && up == 140);
            expect_char(&p, ','); expect_field(&p, "row"); row = parse_u64(&p);
            expect_char(&p, ','); expect_field(&p, "col"); col = parse_u64(&p);
            assert(row == 4 && col == 3);
        } else {
            assert(strcmp(key, "PWR") == 0);
            assert(cycle == 200 && hold == 50 && up == 250);
        }
        expect_char(&p, '}');
        ++count;
        p = skip_ws(p);
        if (*p == ',') ++p;
        p = skip_ws(p);
    }
    ++p;
    assert(*skip_ws(p) == 0);
    return count;
}

static unsigned count_substr(const char *text, const char *needle)
{
    unsigned n = 0;
    size_t len = strlen(needle);
    const char *p = text;
    while ((p = strstr(p, needle)) != NULL) {
        ++n;
        p += len;
    }
    return n;
}

static uint64_t first_cycle(const char *text)
{
    const char *p = strstr(text, "\"cycle\":");
    assert(p);
    p += strlen("\"cycle\":");
    return parse_u64(&p);
}

/* Follows boot_trace's REPLAY scanner: walk strstr(p, "\"key\"") hits and
 * read the deadline from the enclosing braces.  Objects without a "key"
 * field (net milestones) are never entered. */
static unsigned parse_replay_scan(const char *text, char names[][16],
                                  uint64_t *cycles, uint64_t *ups,
                                  unsigned cap)
{
    const char *p = text;
    unsigned count = 0;
    const char *hit;
    while ((hit = strstr(p, "\"key\"")) != NULL) {
        const char *rec_start = hit, *rec_end, *q;
        char kname[16] = {0};
        int kn = 0;
        uint64_t cycle = 0, up = 0;
        while (rec_start > text && *rec_start != '{') --rec_start;
        rec_end = strchr(hit, '}');
        assert(rec_end);
        q = strchr(hit, ':');
        assert(q && q < rec_end);
        ++q;
        while (*q == ' ' || *q == '\t') ++q;
        assert(*q == '"');
        ++q;
        while (*q && *q != '"' && kn + 1 < (int)sizeof kname)
            kname[kn++] = *q++;
        kname[kn] = 0;
        q = strstr(rec_start, "\"cycle\":");
        assert(q && q < rec_end);
        q += strlen("\"cycle\":");
        cycle = parse_u64(&q);
        q = strstr(rec_start, "\"up\":");
        assert(q && q < rec_end);
        q += strlen("\"up\":");
        up = parse_u64(&q);
        assert(count < cap);
        strcpy(names[count], kname);
        cycles[count] = cycle;
        ups[count] = up;
        ++count;
        p = rec_end;
    }
    return count;
}

int main(void)
{
    char path[512];
    GuiKeyRecorder record;
    keyrec_tmp_template(path, sizeof path, "dct3-gui-key-record");
    char *text;
    int fd = mkstemp(path);
    assert(fd >= 0);
    close(fd);
    unlink(path);

    assert(!gui_key_record_open(&record, NULL));
    gui_key_record_edge(&record, 1, "ignored", 1, 4, 0, 0, 1);
    assert(gui_key_record_open(&record, path));
    text = read_file(path);
    assert(parse_replay_array(text) == 0);
    free(text);
    gui_key_record_edge(&record, 1, "SL", 1, 100, 4, 3, 1);
    gui_key_record_edge(&record, 1, "SL", 1, 101, 4, 3, 1);
    gui_key_record_edge(&record, 1, "SL", 0, 140, 4, 3, 1);
    /* The release edge flushes a complete, closed array before shutdown. */
    text = read_file(path);
    assert(parse_replay_array(text) == 1);
    free(text);
    gui_key_record_edge(&record, 2, "PWR", 1, 200, 0, 0, 0);
    gui_key_record_flush(&record, 250);
    gui_key_record_close(&record, 300);

    text = read_file(path);
    assert(parse_replay_array(text) == 2);
    free(text);
    unlink(path);

    /* Ring-only mode: no file armed, but completed presses are retained and
     * dump to REPLAY-compatible JSON (record -> dump -> parse back). */
    {
        char dpath[512];
        GuiKeyRecorder ring, empty;
        keyrec_tmp_template(dpath, sizeof dpath, "dct3-gui-key-dump");
        char dpp[256];
        int dfd = mkstemp(dpath);
        assert(dfd >= 0);
        close(dfd);
        assert(!gui_key_record_open(&empty, NULL));
        assert(gui_key_record_dump(&empty, dpath) == 0);
        text = read_file(dpath);
        assert(parse_replay_array(text) == 0);
        free(text);
        assert(!gui_key_record_open(&ring, NULL));
        gui_key_record_edge(&ring, 1, "SL", 1, 100, 4, 3, 1);
        gui_key_record_edge(&ring, 1, "SL", 0, 140, 4, 3, 1);
        gui_key_record_edge(&ring, 2, "PWR", 1, 200, 0, 0, 0);
        gui_key_record_flush(&ring, 250);
        assert(gui_key_record_dump(&ring, dpath) == 2);
        text = read_file(dpath);
        assert(parse_replay_array(text) == 2);
        free(text);
        unlink(dpath);
        gui_key_record_dump_path(dpp, sizeof dpp);
        assert(dpp[0] && strstr(dpp, ".json"));
        assert(gui_key_record_dump(&ring, NULL) < 0);
        assert(gui_key_record_dump(NULL, dpath) < 0);
    }

    /* Ring wraparound: only the last 1024 presses survive, oldest first. */
    {
        char wpath[512];
        keyrec_tmp_template(wpath, sizeof wpath, "dct3-gui-key-wrap");
        GuiKeyRecorder wrap;
        unsigned i, total = GUI_KEY_RECORD_RING_MAX + 10u;
        int wfd = mkstemp(wpath);
        assert(wfd >= 0);
        close(wfd);
        assert(!gui_key_record_open(&wrap, NULL));
        for (i = 0; i < total; ++i) {
            uint64_t down = 1000u + (uint64_t)i * 10u;
            gui_key_record_edge(&wrap, 7, "9", 1, down, 2, 1, 1);
            gui_key_record_edge(&wrap, 7, "9", 0, down + 5u, 2, 1, 1);
        }
        assert(gui_key_record_dump(&wrap, wpath) == (int)GUI_KEY_RECORD_RING_MAX);
        text = read_file(wpath);
        assert(count_substr(text, "\"key\":") == GUI_KEY_RECORD_RING_MAX);
        assert(first_cycle(text) == 1000u + 10u * 10u);
        free(text);
        unlink(wpath);
    }

    /* Mixed timeline: ring keys + net milestones + a still-held key merge
     * in cycle order; key objects stay byte-identical and the REPLAY
     * scanner sees exactly the keys. */
    {
        char mpath[512];
        keyrec_tmp_template(mpath, sizeof mpath, "dct3-gui-key-mixed");
        GuiKeyRecorder mixed;
        char names[8][16];
        uint64_t cycles[8], ups[8];
        const char *o_sl, *o_setup, *o_page, *o_pwr, *o_conn, *o_held;
        int mfd = mkstemp(mpath);
        assert(mfd >= 0);
        close(mfd);
        assert(!gui_key_record_open(&mixed, NULL));
        gui_key_record_edge(&mixed, 1, "SL", 1, 100, 4, 3, 1);
        gui_key_record_edge(&mixed, 1, "SL", 0, 140, 4, 3, 1);
        gui_key_record_net(&mixed, 150, "mt-sms", "page");
        /* Adapter-tap path: the hook stamps the published last_cycle (140
         * here, from the SL release edge); unpublished notes are dropped. */
        gui_key_record_publish(&mixed);
        dct3_mt_timeline_note("mt-call", "setup");
        gui_key_record_publish(NULL);
        dct3_mt_timeline_note("mt-call", "setup-dropped");
        gui_key_record_edge(&mixed, 2, "PWR", 1, 200, 0, 0, 0);
        gui_key_record_net(&mixed, 225, "mo-call", "connect");
        gui_key_record_flush(&mixed, 250);
        gui_key_record_edge(&mixed, 7, "9", 1, 280, 2, 1, 1);
        assert(gui_key_record_dump_at(&mixed, mpath, 300) == 6);
        text = read_file(mpath);
        /* Byte-identical key objects, exact net objects. */
        assert(strstr(text,
                      "{\"key\":\"SL\",\"cycle\":100,\"hold\":40,\"up\":140,"
                      "\"row\":4,\"col\":3}") != NULL);
        assert(strstr(text, "{\"cycle\":150,\"net\":\"mt-sms\","
                            "\"event\":\"page\"}") != NULL);
        assert(strstr(text, "{\"cycle\":140,\"net\":\"mt-call\","
                            "\"event\":\"setup\"}") != NULL);
        assert(strstr(text, "setup-dropped") == NULL);
        assert(strstr(text, "{\"key\":\"9\",\"cycle\":280,\"hold\":20,"
                            "\"up\":300,\"row\":2,\"col\":1}") != NULL);
        assert(count_substr(text, "\"key\":") == 3);
        assert(count_substr(text, "\"net\":") == 3);
        /* Chronological merge order. */
        o_sl = strstr(text, "\"SL\"");
        o_setup = strstr(text, "\"setup\"");
        o_page = strstr(text, "\"page\"");
        o_pwr = strstr(text, "\"PWR\"");
        o_conn = strstr(text, "\"connect\"");
        o_held = strstr(text, "\"9\"");
        assert(o_sl && o_setup && o_page && o_pwr && o_conn && o_held);
        assert(o_sl < o_setup && o_setup < o_page && o_page < o_pwr &&
               o_pwr < o_conn && o_conn < o_held);
        /* The REPLAY scanner replays exactly the keys, net skipped. */
        assert(parse_replay_scan(text, names, cycles, ups, 8) == 3);
        assert(strcmp(names[0], "SL") == 0 && cycles[0] == 100 &&
               ups[0] == 140);
        assert(strcmp(names[1], "PWR") == 0 && cycles[1] == 200 &&
               ups[1] == 250);
        assert(strcmp(names[2], "9") == 0 && cycles[2] == 280 &&
               ups[2] == 300);
        free(text);
        /* Legacy dump() wrapper: held key closes at last_cycle (280). */
        assert(gui_key_record_dump(&mixed, mpath) == 6);
        text = read_file(mpath);
        assert(strstr(text, "{\"key\":\"9\",\"cycle\":280,\"hold\":1,"
                            "\"up\":280,\"row\":2,\"col\":1}") != NULL);
        free(text);
        unlink(mpath);
    }

    /* Net ring wraparound: only the last 1024 milestones survive. */
    {
        char npath[512];
        keyrec_tmp_template(npath, sizeof npath, "dct3-gui-key-netwrap");
        GuiKeyRecorder netwrap;
        unsigned i, total = GUI_KEY_RECORD_NET_MAX + 5u;
        int nfd = mkstemp(npath);
        assert(nfd >= 0);
        close(nfd);
        assert(!gui_key_record_open(&netwrap, NULL));
        for (i = 0; i < total; ++i)
            gui_key_record_net(&netwrap, i, "mt-sms", "page");
        assert(gui_key_record_dump(&netwrap, npath) ==
               (int)GUI_KEY_RECORD_NET_MAX);
        text = read_file(npath);
        assert(count_substr(text, "\"net\":") == GUI_KEY_RECORD_NET_MAX);
        assert(first_cycle(text) == 5u);
        free(text);
        unlink(npath);
    }

    puts("gui key recorder tests passed");
    return 0;
}
