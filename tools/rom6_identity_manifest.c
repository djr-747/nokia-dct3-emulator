// rom6_identity_manifest — see rom6_identity_manifest.h.

#include "rom6_identity_manifest.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

uint64_t rom6_manifest_hash(const uint8_t* blk, size_t len) {
    // FNV-1a 64 (same constants as mach_fnv1a in src/harness/snapshot.c).
    uint64_t h = 1469598103934665603ull;
    size_t i;
    for (i = 0; i < len; ++i) {
        h ^= blk[i];
        h *= 1099511628211ull;
    }
    return h;
}

static const char* manifest_dir(const char* dir) {
    return (dir && *dir) ? dir : ROM6_MANIFEST_DIR_DEFAULT;
}

// "<dir>/<16hex>". Returns 1 with `out` set, 0 when the path would truncate.
static int entry_path(char* out, size_t cap, const char* dir, uint64_t key) {
    int n = snprintf(out, cap, "%s/%016llx", manifest_dir(dir),
                     (unsigned long long)key);
    return n > 0 && (size_t)n < cap;
}

static int hex_val(int c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// Strict parse of "HH HHHHHHHH" (algo + COBBA). Forgiving about WHICH values
// they hold — the service's single-key verify is authoritative — but any
// shape deviation is corrupt (MISS), never a partial read.
static int parse_entry(const char* s, uint8_t* algo, uint8_t cobba[4]) {
    int i, v;
    uint8_t a = 0, c[4] = { 0, 0, 0, 0 };
    for (i = 0; i < 2; ++i) {
        if ((v = hex_val(s[i])) < 0) return 0;
        a = (uint8_t)((a << 4) | v);
    }
    if (s[2] != ' ') return 0;
    for (i = 0; i < 8; ++i) {
        if ((v = hex_val(s[3 + i])) < 0) return 0;
        c[i / 2] = (uint8_t)((c[i / 2] << 4) | v);
    }
    if (s[11] != '\n' && s[11] != '\0') return 0;
    *algo = a;
    memcpy(cobba, c, 4);
    return 1;
}

int rom6_manifest_lookup(const char* dir, uint64_t key, uint8_t* algo,
                         uint8_t cobba[4]) {
    char path[512], buf[32];
    FILE* f;
    size_t n;
    uint8_t a;
    uint8_t c[4];
    if (!algo || !cobba) return 0;
    if (!entry_path(path, sizeof path, dir, key)) return 0;
    f = fopen(path, "rb");
    if (!f) return 0;   // MISS (absent is the common case)
    n = fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
    if (n < 12) return 0;
    buf[n] = '\0';
    if (!parse_entry(buf, &a, c)) return 0;   // corrupt entry: MISS, re-search
    *algo = a;
    memcpy(cobba, c, 4);
    return 1;
}

// mkdir -p over `dir` (every failure is silently best-effort: the later
// fopen fails and the store becomes a quiet no-op).
static void mkdir_p(const char* dir) {
    char tmp[448];
    size_t i, n;
    dir = manifest_dir(dir);
    n = strlen(dir);
    if (n == 0 || n >= sizeof tmp) return;
    memcpy(tmp, dir, n + 1);
    for (i = 1; i <= n; ++i) {
        if (tmp[i] == '/' || tmp[i] == '\0') {
            char save = tmp[i];
            tmp[i] = '\0';
            if (tmp[0] != '\0') mkdir(tmp, 0777);
            tmp[i] = save;
        }
    }
}

void rom6_manifest_store(const char* dir, uint64_t key, uint8_t algo,
                         const uint8_t cobba[4]) {
    char final_path[512], tmp_path[512];
    FILE* f;
    int n;
    if (!cobba) return;
    dir = manifest_dir(dir);
    if (!entry_path(final_path, sizeof final_path, dir, key)) return;
    mkdir_p(dir);
    n = snprintf(tmp_path, sizeof tmp_path, "%s/.%016llx.%ld.tmp", dir,
                 (unsigned long long)key, (long)getpid());
    if (n <= 0 || (size_t)n >= sizeof tmp_path) return;
    f = fopen(tmp_path, "wb");
    if (!f) return;
    fprintf(f, "%02X %02X%02X%02X%02X\n", algo, cobba[0], cobba[1], cobba[2],
            cobba[3]);
    if (fclose(f) != 0) {
        unlink(tmp_path);
        return;
    }
    if (rename(tmp_path, final_path) != 0) unlink(tmp_path);
}
