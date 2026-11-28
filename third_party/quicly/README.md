# Vendored: quicly QUIC stack

QUIC transport for the Internet handset-link network worker
(`src/net/`). Used with the picotls OpenSSL binding; 0-RTT is off by
default (never offer resumption).

- **Upstream:** https://github.com/h2o/quicly
- **Commit:** `e3aa7e94d31118765e712c67af638e4299fee557`
  (see `QUICLY_COMMIT.txt`)
- **License:** MIT (see `LICENSE`)
- **Vendored files:** `include/` and `lib/` in full (the whole stack:
  15 TUs). Excluded: `examples/`, `t/`, `fuzz/`, `misc/`, CMake/Xcode
  scaffolding, `deps/` (empty submodule stubs upstream), probe `.d`
  files. No generated headers required.

## Local changes

Two dead-code includes removed from `lib/quicly.c` (upstream needs
generated `*-probes.h` / `quicly-tracer.h` files that only exist when
built with dtrace/tracer support, which this project never enables):
the `#if QUICLY_USE_DTRACE` / `#include "quicly-probes.h"` block and
the `#if QUICLY_USE_TRACER` / `#include "quicly-tracer.h"` block.
Nothing else differs from upstream; to re-verify, diff against
`QUICLY_COMMIT.txt` and confirm these are the only hunks. Do not fork
the stack otherwise; worker glue lives in `src/net/`.
