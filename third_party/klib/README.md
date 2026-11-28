# Vendored: klib `khash.h`

Hash table backing quicly (`lib/quicly.c` includes `khash.h`). It is
the only klib header the QUIC stack uses.

- **Upstream:** https://github.com/attractivechaos/klib
- **Commit:** `97a0fcb790b43b9e5da8994f4671021fec036f19`
  (see `KLIB_COMMIT.txt`). NOTE: the session goal text cited
  `97a0b2bb18`; the on-disk checkout at `/tmp/vend/klib` (which the
  proven smoke build used) is `97a0fcb79`, so that is what is vendored
  and verified here.
- **License:** MIT (see `LICENSE`; renamed from upstream
  `LICENSE.txt`, content identical).
- **Vendored files:** `khash.h` only.

## Local changes

Filename normalization only (`LICENSE.txt` -> `LICENSE`).
