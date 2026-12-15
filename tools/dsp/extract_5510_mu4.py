#!/usr/bin/env python3
"""Extract and verify local Nokia 5510 MU4 music DSP service images."""

import argparse
import hashlib
import json
import operator
import os
import struct
import subprocess
import sys
import tempfile
from functools import reduce
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
DESTINATION = ROOT / "firmware/5510/NPM-5/dsp/mu4"
INSTALLER = ROOT / "build/mu4_factory_nand"
HASHES = json.loads(Path(__file__).with_name("mu4_hashes.json").read_text())
SECTION_FILES = {
    0xAA55: "ResidentBoot.bin",
    0xAA22: "MCUSI16.BIN",
    0xAA44: "MP3SI16.BIN",
    0xAABB: "AACSI16.BIN",
    0xAA88: "RERSI16.BIN",
    0xAA99: "RELSI16.BIN",
    0xAADD: "USBSI16.BIN",
}
INITDISK = "InitDisk_R060.bin"
FACTORY = "FactoryNAND.pages.bin"
FACTORY_HASHES = {r: HASHES[f"{r}/{FACTORY}"]["sha256"] for r in ("R060", "R061")}


def fingerprints(data):
    return {"bytes": len(data), "sha1": hashlib.sha1(data).hexdigest(),
            "sha256": hashlib.sha256(data).hexdigest()}


def verify_bytes(name, data):
    """Only immutable inputs and empty factory seeds have stock digests."""
    if fingerprints(data) != HASHES[name]:
        raise ValueError(f"{name} failed stock SHA-1 / SHA-256 verification")
    return data


def factory_revision(data):
    actual = fingerprints(data)
    for revision in FACTORY_HASHES:
        if actual == HASHES[f"{revision}/{FACTORY}"]:
            return revision
    raise ValueError(f"expected an unmodified R060 or R061 {FACTORY}")


def read_verified(path, name):
    if not path.is_file() or path.stat().st_size != HASHES[name]["bytes"]:
        raise ValueError(f"{path} is missing or has the wrong size for {name}")
    return verify_bytes(name, path.read_bytes())


def read_a00(path):
    return bytes.fromhex(read_verified(path, path.name).decode("ascii"))


def unpack_initdata(image):
    sections = {}
    offset = 0
    for expected_marker, filename in SECTION_FILES.items():
        marker, size = struct.unpack_from(">HI", image, offset)
        end = offset + 6 + size
        payload = image[offset + 6:end]
        checksum, trailer = struct.unpack_from(">HH", image, end)
        if marker != expected_marker or trailer != 0x8888 or checksum != reduce(operator.xor, payload, 0):
            raise ValueError(f"Invalid InitData section at {offset:#x}")
        sections[filename] = payload
        offset = end + 4
    if offset != len(image):
        raise ValueError("Unexpected bytes after the last InitData section")
    return sections


def pack_initdata(sections, revision):
    """Recover the exact service stream from the seven verified stock sections."""
    image = bytearray()
    for marker, name in SECTION_FILES.items():
        data = sections[name]
        image += struct.pack(">HI", marker, len(data))
        image += data
        image += struct.pack(">HH", reduce(operator.xor, data, 0), 0x8888)
    return verify_bytes(f"{revision}/InitData.bin", bytes(image))


def release_images(source, revision):
    disk = read_a00(source / "initdisk_R060.a00")
    data = read_a00(source / f"InitData_{revision}.a00")
    return {INITDISK: disk, f"{revision}/InitData.bin": data,
            **{f"{revision}/{name}": payload for name, payload in unpack_initdata(data).items()}}


def install_images(destination, images):
    """Check the complete input set before installing any missing file."""
    missing = []
    for name, data in images.items():
        verify_bytes(name, data)
        path = destination / name
        if path.exists() or path.is_symlink():
            read_verified(path, name)
        else:
            missing.append(name)
    for name in missing:
        path = destination / name
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=path.parent) as temp:
            temp.write(images[name])
            temp.flush()
            os.fsync(temp.fileno())
            try:
                os.link(temp.name, path)
            except FileExistsError:
                read_verified(path, name)


def prepare_factory(destination, revision):
    """Run the original InitDisk installer once and verify the sparse result."""
    folder = destination / revision
    path = folder / FACTORY
    key = f"{revision}/{FACTORY}"
    if not path.exists() and not path.is_symlink():
        read_verified(destination / INITDISK, INITDISK)
        read_verified(folder / "InitData.bin", f"{revision}/InitData.bin")
        print(f"Running the stock 5510 installer for {revision}. This can take a minute.",
              file=sys.stderr, flush=True)
        with tempfile.TemporaryDirectory(prefix="nand-", dir=folder) as temp:
            if not INSTALLER.is_file():
                subprocess.run(["make", "-s", "build/mu4_factory_nand"], cwd=ROOT, check=True,
                               env=dict(os.environ, TMPDIR=str(Path(temp).resolve())),
                               stdout=sys.stderr)
            staging = Path(temp) / path.name
            # The standalone interpreter also logs GSM mailbox accesses on
            # this music board. Retain a diagnostic on installer failure only.
            result = subprocess.run([INSTALLER, destination / INITDISK, folder / "InitData.bin", staging],
                                    stdout=sys.stderr, stderr=subprocess.PIPE, text=True)
            if result.returncode:
                raise ValueError(f"InitDisk failed ({result.returncode})\n{result.stderr[-1024:]}")
            read_verified(staging, key)
            try:
                path.hardlink_to(staging)
            except FileExistsError:
                pass
    return read_verified(path, key)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="flash directory of the 5510 DSP Repair Tool")
    parser.add_argument("--output", type=Path, default=DESTINATION, help="destination firmware directory")
    parser.add_argument("--factory-nand", action="store_true", help="execute InitDisk and verify both sparse NAND seeds")
    args = parser.parse_args()
    try:
        images = {}
        for revision in FACTORY_HASHES:
            images.update(release_images(args.source, revision))
        install_images(args.output, images)
        if args.factory_nand:
            for revision in FACTORY_HASHES:
                images[f"{revision}/{FACTORY}"] = prepare_factory(args.output, revision)
        for name in images:
            print(f"{HASHES[name]['sha1']}  {HASHES[name]['sha256']}  {name}")
    except (OSError, ValueError, struct.error, subprocess.CalledProcessError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    main()
