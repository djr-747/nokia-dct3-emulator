#!/usr/bin/env python3
"""Prepare a Nokia 5510 music library from local MU4 service firmware."""

import argparse
import hashlib
import os
import struct
import subprocess
import sys
from pathlib import Path

from extract_5510_mu4 import (DESTINATION, FACTORY, FACTORY_HASHES, HASHES, INITDISK,
                              ROOT, SECTION_FILES, factory_revision, install_images, pack_initdata, prepare_factory,
                              read_verified, release_images, unpack_initdata, verify_bytes)
from mu4_demo import create_demo, lse_track, save_new, seed_tracks


ASSETS = ROOT / "assets/5510"
# Playback order, ID3 title and artist, TLEN in ms and digest of the MPEG frames.
SONGS = (
    ("01-she-dreams-in-blue.mp3", "She Dreams In Blue", "Josh Woodward", 317288,
     "0d1c8310b8bdef13ee837d119d76e24df51db597b3225d1cba98dfcd52e76343"),
    ("02-cipher.mp3", "Cipher", "Kevin MacLeod", 231262,
     "9e4236cda14da5509c1f9d5ee83717dc90809cd60fe21746f554194bd71c62b2"),
    ("03-fixing-my-brain.mp3", "Fixing My Brain", "Brad Sucks", 237907,
     "23fad1e00629e0645a751fe0f42dea2bb9e6419071147332f3a8cff27558ade1"),
    ("04-electrodoodle.mp3", "Electrodoodle", "Kevin MacLeod", 166060,
     "ad383b3b5395021900ee3f392662ee6d60dd2978f5e473687c771866b72f37d4"),
)
SAVES = {"library": "music-nand.pages.bin", "mix": "four-tracks.pages.bin",
         "demo": "stereo-demo-fat12.pages.bin"}


def read_song(name, digest):
    audio = (ASSETS / name).read_bytes()
    if hashlib.sha256(audio).hexdigest() != digest:
        raise ValueError(f"audio verification failed for {name}")
    return audio


def tracks():
    for i, (name, title, artist, ms, digest) in enumerate(SONGS, 1):
        audio = read_song(name, digest)
        yield f"SONG{i:04d}".encode(), lse_track(audio, title.encode(), artist.encode(), str(ms).encode())


def installed_files(directory, revision):
    for name in (INITDISK, "InitData.bin", *SECTION_FILES.values(), FACTORY):
        path = (directory.parent if name == INITDISK else directory) / name
        if path.exists() or path.is_symlink():
            yield path, name if name == INITDISK else f"{revision}/{name}"


def optional_images(directory):
    """Match the native launcher's per-revision and shared ROM lookup."""
    locations = [directory]
    if directory.name in FACTORY_HASHES:
        locations.append(directory.parent)
    for name in ("U301_MSP430.bin", "maskrom.bin"):
        for location in locations:
            path = location / name
            if path.exists():
                yield path, name
                break


def detect_revision(directory):
    if directory.name in FACTORY_HASHES:
        return directory.name
    # Earlier launchers accepted a prepared directory with any basename.
    seed = directory / FACTORY
    if seed.is_file() and seed.stat().st_size in {
            HASHES[f"{r}/{FACTORY}"]["bytes"] for r in FACTORY_HASHES}:
        return factory_revision(seed.read_bytes())
    return "R061"


def service_images(directory, revision, source=None, *, verify=False):
    """Use a verified boot/seed pair, or prepare it from local service files."""
    root = directory.parent
    installed = {path.name: read_verified(path, key)
                 for path, key in installed_files(directory, revision)}
    ready = "ResidentBoot.bin" in installed and FACTORY in installed
    if source is None and ready:
        return installed[FACTORY]
    if source is None and not verify:
        # An untouched service pair can also be left in the canonical tree.
        for folder in (root, root / "flash"):
            if (folder / f"InitData_{revision}.a00").is_file():
                source = folder
                break
    if source is not None:
        pending = release_images(source, revision)
    elif "InitData.bin" in installed and (INITDISK in installed or FACTORY in installed):
        sections = unpack_initdata(installed["InitData.bin"])
        pending = {f"{revision}/{k}": v for k, v in sections.items()}
    elif INITDISK in installed and all(name in installed for name in SECTION_FILES.values()):
        pending = {f"{revision}/InitData.bin": pack_initdata(installed, revision)}
    else:
        pending = {}
    if not pending or (verify and not ready):
        raise ValueError(f"missing {revision} music firmware in {directory}. Supply initdisk_R060.a00 "
                         f"and InitData_{revision}.a00 with ./run 5510 music /path/to/flash "
                         f"--release {revision} or use MU4_DIR= for phone-only mode")
    if verify:
        for name, payload in pending.items():
            verify_bytes(name, payload)
        return installed[FACTORY]
    if directory.name != revision:
        raise ValueError(f"place the service files in a directory named {revision}")
    install_images(root, pending)
    return prepare_factory(root, revision)


def state_path(directory, mode):
    base = os.environ.get("XDG_STATE_HOME") or Path.home() / ".local/state"
    return Path(base) / "nokia-dct3-emu" / "5510" / directory.name / SAVES[mode]


def provision(directory, factory, mode):
    """Only seed absent saves. A used NAND is expected to differ from the seed."""
    output = state_path(directory, mode)
    if output.is_symlink() or (output.exists() and (not output.is_file() or not output.stat().st_size)):
        raise ValueError(f"refusing to replace invalid save {output}")
    if not output.exists():
        output.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        if mode == "demo":
            create_demo(directory, output)
        else:
            save_new(output, seed_tracks(factory, tracks()), allow_existing=True)
        print(f"5510 initialized {output}", file=sys.stderr)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, nargs="?", help="DSP Repair Tool flash directory")
    parser.add_argument("--release", choices=FACTORY_HASHES, help="MU4 revision (default R061)")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--verify", action="store_true", help="check installed firmware and songs without writing")
    modes.add_argument("--mix", dest="mode", action="store_const", const="mix",
                       help="use a separate four-song save and preserve the main library")
    modes.add_argument("--demo", dest="mode", action="store_const", const="demo",
                       help="use a separate two-second stereo fixture")
    modes.add_argument("--firmware-only", action="store_true", help="prepare only the local service files")
    parser.add_argument("--print-state", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    directory = Path(os.environ.get("MU4_DIR") or DESTINATION / (args.release or "R061"))
    try:
        if directory.name in ("", ".."):
            directory = directory.resolve()
        revision = args.release or detect_revision(directory)
        if directory.name in FACTORY_HASHES and directory.name != revision:
            parser.error("MU4_DIR and --release select different revisions")
        factory = service_images(directory, revision, args.source, verify=args.verify)
        if args.verify:
            for audio, _, _, _, digest in SONGS:
                read_song(audio, digest)
            verified = list(installed_files(directory, revision))
            for path, name in optional_images(directory):
                read_verified(path, name)
                verified.append((path, name))
            for _, name in verified:
                print(f"{HASHES[name]['sha1']}  {HASHES[name]['sha256']}  {name}")
            print(f"5510 {revision} SHA-1 and SHA-256 verified, {len(SONGS)} songs verified")
        elif not args.firmware_only:
            save = provision(directory, factory, args.mode or "library")
            if args.print_state:
                print(save)
            else:
                print(f"5510 {revision} music storage ready at {save}")
                print("Press Ctrl+F10 in the GUI, then open Music > Music player.")
    except (OSError, ValueError, struct.error, subprocess.CalledProcessError) as exc:
        parser.exit(1, f"5510 music setup failed: {exc}\n")


if __name__ == "__main__":
    main()
