// rom6_identity_manifest — file cache for the pre-boot ROM6 identity search.
//
// A flash image's recovered identity is re-derived once, then reused on every
// later run. Key = FNV-1a-64 over the 0x38 identity-block bytes AS FOUND
// (pre-bake: the edge hashes before the flow can rewrite records); value =
// the winning COBBA serial + algo. Only the SEARCH path is cached (the ~33s
// full-keyspace scan); the virgin/bake path already skips the search and the
// modeled-key fast path needs no help, so neither consults the cache.
//
// Hash choice: no C SHA-256 implementation exists in-tree (SHA appears only in
// host Python tooling via hashlib), so this reuses the codebase's FNV-1a
// convention (same 64-bit constants as mach_fnv1a in src/harness/snapshot.c).
// Collisions are harmless by construction: a HIT is never trusted blindly —
// the service re-verifies the cached key against the live block (strict+FAID)
// and falls through to the full search on any mismatch.
//
// Layout: one file per key, "<dir>/<16 lowercase hex>", content "HH HHHHHHHH\n"
// (algo byte, COBBA serial). Stores write a pid-suffixed tmp file and rename
// it into place, so readers never see a torn entry. Any lookup failure
// (missing file, short read, bad syntax) is a MISS: the caller searches.
// Any store failure is silent: the cache only ever saves time, it never
// gates the boot.
//
// Edge module (frontends): this is the ONLY identity unit that touches the
// filesystem. services/rom6_identity.* stays pure compute — it receives the
// cached key as a config input and reports the winning key back out.
#ifndef DCT3_ROM6_IDENTITY_MANIFEST_H
#define DCT3_ROM6_IDENTITY_MANIFEST_H

#include <stddef.h>
#include <stdint.h>

// Default manifest directory, resolved against the emulator's working
// directory (the repo root — the same convention as build/lcd.pgm).
// Gitignored roomy scratch; never /tmp (host EIO). ROM6_MANIFEST overrides.
#define ROM6_MANIFEST_DIR_DEFAULT "tmp/rom6-identity-manifest"

// FNV-1a 64 over `len` block bytes. `blk` must be non-NULL.
uint64_t rom6_manifest_hash(const uint8_t* blk, size_t len);

// Look up the cached (algo, COBBA) for `key`. Returns 1 with `*algo`/`cobba`
// set on a parseable hit, 0 on miss/corrupt/unreadable. `dir` NULL/empty
// means the default directory.
int rom6_manifest_lookup(const char* dir, uint64_t key, uint8_t* algo,
                         uint8_t cobba[4]);

// Store (algo, COBBA) under `key` (mkdir -p + atomic rename). Best-effort:
// every failure mode returns quietly. `dir` NULL/empty means default.
void rom6_manifest_store(const char* dir, uint64_t key, uint8_t algo,
                         const uint8_t cobba[4]);

#endif // DCT3_ROM6_IDENTITY_MANIFEST_H
