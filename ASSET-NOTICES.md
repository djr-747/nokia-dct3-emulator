# Asset notices

The README screenshots are project captures of the emulator running Nokia
handset firmware. They show the handset UI and the emulator controls. Rights
in the original handset UI remain with their respective holders.

The phone-shell PNGs under `web/shells/` and Android launcher WEBPs are retained
unchanged at the project owner's explicit direction. They match the previously
published project assets at revision
`2b4c10ffd6b22a2d021c7f515f27ceb2fb6c78cd`.

Their original image source/licence was not separately established during this
release audit. Retaining their content hashes is not a new licence grant or a
claim that the provenance has been independently cleared. No replacement art,
image edits or attribution stripping is part of this release.

The Gradle wrapper JAR matches Gradle's official 9.0.0/9.1.0 wrapper checksum;
the configured Gradle distribution is separately pinned to 9.5.0. Its Apache
licence is retained inside the archive and in `android/gradle/wrapper/LICENSE`.

Public audio probes are newly generated mathematical signals under the
project's GPLv2 terms. They contain no recordings or imported conformance
vectors. See `tests/fixtures/gsm-fr-audio/README.md` and `provenance.json`.

The I²C EEPROM userdata templates in `src/models/eeprom_blobs.c` are retained
at the owner's direction as device defaults. Earlier public releases included
them under `src/mad2/ext_eeprom_blobs.c`. Four payloads match that release;
the 5110 template includes later device-state corrections. The release policy
pins each decoded array separately. This retention does not grant new rights
to third-party data or permit unrelated handset dumps in the repository.

The generated `web/dct3.wasm` contains emulator code and those same compiled-in
I²C userdata templates. Publication rebuilds JavaScript and WASM twice from
fresh object directories, requires byte-identical outputs, and checks the
complete userdata payloads in initialized WASM memory. The content policy pins
the resulting artifact and the individually verified version-text matches.
The module smoke test checks that no handset or DSP image files are bundled.
Source and dependency licences apply; see `LICENSE` and the retained notices
under `third_party/`.

The 5210 profile also carries 140 bytes of factory audio record defaults for
flash-backed store-A fields `0301`/`0302`, added at the owner's request to
initialize erased audio settings during boot. These are same-model calibration
userdata, excluding identity, executable code and the surrounding EEPROM image.
The record-pair SHA-256 is
`f57b4b73a10cd0fc4804cbf5a0939c458da283497487f6da64a1b9be197ce728`.
Populated calibration data is preserved. This does not authorize distributing
handset firmware or complete flash-backed EEPROM images.
