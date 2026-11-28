# Vendored: picotls TLS (OpenSSL binding only)

TLS 1.3 for quicly, backing the Internet handset-link network worker.
Only the OpenSSL binding is vendored; all other crypto backends are
excluded. Certificate verification uses the OpenSSL X.509 store via
`ptls_openssl_init_verify_certificate`.

- **Upstream:** https://github.com/h2o/picotls
- **Commit:** `e999a3d9980843905b6c3b0f519c8a59fa45efdb`
  (see `PICOTLS_COMMIT.txt`)
- **License:** MIT (DeNA Co., Ltd., Kazuho Oku). Upstream ships no
  separate `LICENSE` file; the MIT text is in upstream `README.md`
  ("licensed under the MIT license") and in every source header.
  `lib/openssl.c` links OpenSSL (Apache-2.0); see
  `third_party/openssl/README.md`.
- **Vendored files:** `include/` in full, plus this `lib/` subset:
  `picotls.c`, `openssl.c`, `asn1.c`, `pembase64.c`, `hpke.c`
  (required: live ECH path in `picotls.c` calls
  `ptls_hpke_setup_base_s`; KEM/cipher come from the OpenSSL backend
  via function pointers, no extra backend needed) and the lib-local
  headers they need (`chacha20poly1305.h`, `libaegis.h`,
  `quiclb-impl.h`). Excluded: all other crypto bindings (`mbedtls`,
  `cifra`, `fusion`, `uecc`, `minicrypto`, `hpke`, `ffx`,
  `certificate_compression`, `ptlsbcrypt`), tests, fuzz, CMake/Xcode
  scaffolding. `wincompat.h` includes are `_WINDOWS`-guarded and not
  needed on Linux; `picotls-probes.h` is `PICOTLS_USE_DTRACE`-guarded
  (default off).

## Local changes

- `lib/wincompat.h` added from upstream `picotlsvs/picotls/wincompat.h`
  (same commit; Windows-only header, needed so every quoted include
  resolves in-tree).
- One dead-code include removed from `lib/picotls.c`: the
  `#if PICOTLS_USE_DTRACE` / `#include "picotls-probes.h"` block
  (upstream generates that header with dtrace, which this project
  never enables). Nothing else differs from upstream; to re-verify,
  diff against `PICOTLS_COMMIT.txt` and confirm this is the only hunk.
  Do not fork the binding otherwise; worker glue lives in `src/net/`.
