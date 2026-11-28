# TMS320C54x interpreter

The interpreter originates from `bbaranoff/qemu`,
`hw/arm/calypso/calypso_c54x.{c,h}`, under GPL-2.0-or-later. Original SPDX and
copyright notices remain in the sources. This project extends decoding,
arithmetic, interrupt, timing, observation and host integration support.

Real DSP execution uses this interpreter in native builds and optional web
co-simulation builds. The default high-level web DSP backend is a separate
implementation. The old claim that this directory could never be part of a
distributed build is obsolete.

No DSP mask-ROM program or data image is included. Supply matching images at
runtime; an interpreter source release does not grant firmware rights.

The owner's OpenSSL exception does not amend upstream copyright holders'
permissions. Native combined-build licensing is being finalized in the release
audit; see the repository licence and dependency notices before redistribution.
