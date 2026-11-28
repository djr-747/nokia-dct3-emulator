# Vendored: jsmn JSON tokenizer

Minimal JSON tokenizer used by the Internet handset-link wire codec for
strict, bounded message validation (duplicate keys, depth limits, field
types, UTF-8 are enforced by our own pass over jsmn tokens, not by the
tokenizer itself).

- **Upstream:** https://github.com/zserge/jsmn
- **Tag:** `v1.1.0` (commit `fdcef3ebf886...`, see `JSMN_COMMIT.txt`)
- **License:** MIT (see `LICENSE`). Single header, vendored unmodified.
- **Vendored files:** `jsmn.h` only (the whole library).

## Local changes

None. Do not fork the header; all strictness lives in
`src/net/gsm_link_wire.c`.
