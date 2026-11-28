# Native release build environment

The Linux release build uses Ubuntu 26.04 amd64, GCC 15.2.0 (Ubuntu
15.2.0-16ubuntu1), GDB 17.1, SDL2 2.32.10 and OpenSSL
3.5.5 (`libssl3t64` version `3.5.5-1ubuntu3.7`). Ordinary users can install
the development dependencies listed in the README and run `make gui`.
No development checkout or bundled OpenSSL SDK is required.

The release host has no passwordless system package installation. Its build
therefore uses the matching Ubuntu `libssl-dev` package extracted into ignored
`build/host-openssl-dev`, together with the installed system crypto library.
This is a documented alternative to installing that package, not a bundled
dependency distributed in this repository.

To reproduce that dependency layout on the same Ubuntu package version:

```sh
mkdir -p build/host-pkgconfig
cd build
apt-get download libssl-dev=3.5.5-1ubuntu3.7
echo 'd1cf6cafb141490b7020e392964b1f901835d60cb88c3a68ef0f95ef5e930de4  libssl-dev_3.5.5-1ubuntu3.7_amd64.deb' | sha256sum -c -
dpkg-deb -x libssl-dev_3.5.5-1ubuntu3.7_amd64.deb host-openssl-dev
ln -s /usr/lib/x86_64-linux-gnu/libcrypto.so.3 host-openssl-dev/usr/lib/x86_64-linux-gnu/libcrypto.so.3
cd ..
```

Verify `dpkg-query -W libssl3t64:amd64` reports that exact runtime version.
Write `build/host-pkgconfig/libcrypto.pc` with the following contents, replacing
`/absolute/checkout` with the current checkout's absolute path:

```text
prefix=/absolute/checkout/build/host-openssl-dev/usr
libdir=${prefix}/lib/x86_64-linux-gnu
includedir=${prefix}/include
Name: OpenSSL-libcrypto
Description: Matching Ubuntu headers and installed system runtime
Version: 3.5.5
Libs: -Lbuild/host-openssl-dev/usr/lib/x86_64-linux-gnu -lcrypto
Cflags: -Ibuild/host-openssl-dev/usr/include -Ibuild/host-openssl-dev/usr/include/x86_64-linux-gnu
```

Build from the checkout root with
`PKG_CONFIG_PATH="$PWD/build/host-pkgconfig" make -j2 NATIVE_LTO=-flto=1 gui`.
For the training driver, export that `PKG_CONFIG_PATH` and
`MAKEFLAGS=NATIVE_LTO=-flto=1` into its bounded command. Serial LTO limits
compiler memory use; the remaining normal compiler settings are unchanged.
The relative compile/link flags remain the same after checkout relocation.
The absolute pkg-config metadata lets qualification hash the actual headers
and shared library. No absolute RPATH is added: the executable requests
`libcrypto.so.3` from the operating system's ordinary library loader.

On the release host the installed crypto library's SHA-256 is
`5385f0436ac2e284ba8c5fb1488874057c29c04be72dea32add832694f381e28`.
Qualification binds the complete header inventory and this library. Counts
from these settings do not automatically qualify a different dependency
layout, compiler, build or host. Follow [the PGO recipe](../PGO.md) for the
separate training and functional qualification steps.

Linux compile/link validation of this setup is complete. A build is not
evidence of handset functionality, realtime speed, stock system-package
installation, or macOS execution; those results must be reported separately.
