# OpenSSL build dependency

Public native builds use an operator-installed OpenSSL development package.
Linux discovers compiler/linker flags with `pkg-config libcrypto`; macOS uses
Homebrew's `openssl@3` prefix. No prebuilt SDK package or runtime library is
distributed in this repository.

Install `libssl-dev` and `pkg-config` on Debian/Ubuntu, or `openssl@3` and
`pkg-config` with Homebrew. Compiler/linker overrides can select another local
development installation; do not commit it into the source tree.

OpenSSL 3 is licensed under Apache-2.0. The linked release's first-party
licensing must account for this dependency. Upstream licence and source:
https://openssl-library.org/source/license/ and https://github.com/openssl/openssl.
