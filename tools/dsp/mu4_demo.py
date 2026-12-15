#!/usr/bin/env python3
"""Seed an independent 5510 demo NAND with a locally synthesized stereo track."""

import argparse
import ctypes as ct
import math
import os
from pathlib import Path
import struct
import tempfile

from extract_5510_mu4 import factory_revision


PAGE = 512
RECORD = struct.Struct("<I528s")  # physical page number, data and 16 spare bytes
RATE = 44100


def stereo_mp3():
    """Make two seconds of 330 Hz left and 550 Hz right at 96 kbit/s."""
    samples = 2 * RATE
    pcm = (ct.c_int16 * (samples * 2))()
    for i in range(samples):
        t = 2 * math.pi * i / RATE
        pcm[i * 2] = round(5000 * math.sin(330 * t))
        pcm[i * 2 + 1] = round(5000 * math.sin(550 * t))
    return encode_mp3([(pcm, samples)], RATE, 96)


def encode_mp3(chunks, sample_rate, kbps):
    """Encode interleaved signed 16-bit stereo blocks at the MU4 playback rate."""
    try:
        lame = ct.CDLL("libmp3lame.so.0")
    except OSError as error:
        raise ValueError("encoding a track requires libmp3lame.so.0") from error
    lame.lame_init.restype = ct.c_void_p
    encoder = ct.c_void_p(lame.lame_init())
    if not encoder:
        raise ValueError("MP3 encoder initialization failed")

    def encode(function, *args):
        result = function(encoder, *args)
        if result < 0:
            raise ValueError(f"{function.__name__} returned {result}")
        return result

    try:
        encode(lame.lame_set_in_samplerate, sample_rate)
        encode(lame.lame_set_out_samplerate, RATE)
        encode(lame.lame_set_num_channels, 2)
        encode(lame.lame_set_mode, 0)  # stereo
        encode(lame.lame_set_brate, kbps)
        encode(lame.lame_set_bWriteVbrTag, 0)
        encode(lame.lame_init_params)
        result = bytearray()
        data = ct.create_string_buffer(7200)
        for pcm, frames in chunks:
            # LAME's bound is 1.25 * nsamples + 7200. Allow for upsampling.
            needed = math.ceil(frames * 1.25 * max(1, RATE / sample_rate)) + 7200
            if len(data) < needed:
                data = ct.create_string_buffer(needed)
            n = encode(lame.lame_encode_buffer_interleaved, pcm, frames, data, len(data))
            result.extend(data[:n])
        n = encode(lame.lame_encode_flush, data, len(data))
        result.extend(data[:n])
        return bytes(result)
    finally:
        lame.lame_close(encoder)


def demo_track():
    return lse_track(stereo_mp3(), b"Stereo Test", b"MU4 Fixture", bytes(5))


def lse_track(audio, title, artist, duration):
    # NPM-5 reads a 384-byte ID3v2.3 tag followed by a 512-byte LSE header.
    # The Nokryptia layout encapsulates the unmodified MPEG audio frames.
    tag = bytearray(b"ID3\x03\0\0\0\0\x02\x76")
    for name, text in ((b"TIT2", title), (b"TPE1", artist), (b"TLEN", duration)):
        tag += struct.pack(">4sIHB", name, len(text) + 1, 0, 0) + text
    if len(tag) > 384:
        raise ValueError("track metadata exceeds the NPM-5 tag area")
    header = bytearray(PAGE)
    header[:19] = b"LockStream Embedded"
    struct.pack_into("<III", header, 20, 100, 512, 0)
    struct.pack_into("<II", header, 32, 2, 512)
    struct.pack_into("<III", header, 104, 2, 19, 128)
    return bytes(tag.ljust(384, b"\0") + header) + audio


def seed_image(factory, track):
    """Allocate one file on the visible music volume of a known empty seed."""
    if not 0 < len(track) <= 1024 * 1024:
        raise ValueError("invalid demo track")
    return seed_tracks(factory, [(b"TUNETEST", track)])


def seed_tracks(factory, tracks):
    """Write (eight-byte basename, LSE data) pairs to a fresh factory volume."""
    factory_revision(factory)
    pages = {index: bytearray(data) for index, data in RECORD.iter_unpack(factory)}
    # Physical page zero holds manufacturer data. Logical sector zero is page 1.
    boot = 1 + struct.unpack_from("<I", pages[1], 446 + 8)[0]
    _, per_cluster, reserved, copies, entries, sectors, _, fat_size = struct.unpack_from(
        "<HBHBHHBH", pages[boot], 11)
    fat = boot + reserved
    root = fat + copies * fat_size
    data = root + (entries * 32 + PAGE - 1) // PAGE
    # R060/R061 say FAT16 in the label but have only 3894 data clusters.
    # U101 follows packed FAT12 links. A 16-bit entry cuts playback short
    # at the first 16 KiB boundary. Both factory tables start with FF FF FF.
    sectors = sectors or struct.unpack_from("<I", pages[boot], 32)[0]
    available = (sectors - (data - boot)) // per_cluster
    if available >= 4085:
        raise ValueError("expected a FAT12 music volume")
    # Packed links can straddle two sectors (e.g. cluster 341). Work on
    # contiguous FAT bytes and leave the 16 spare bytes per page intact.
    fat_sectors = ((available + 2) * 3 + 2 * PAGE - 1) // (2 * PAGE)
    table = bytearray().join(pages[fat + i][:PAGE] for i in range(fat_sectors))
    cluster = 2
    names = set()
    for index, (name, track) in enumerate(tracks):
        if len(name) != 8 or name in names or not track:
            raise ValueError("invalid music entry")
        names.add(name)
        count = (len(track) + PAGE - 1) // PAGE
        clusters = (count + per_cluster - 1) // per_cluster
        end = cluster + clusters
        # Leave space for the track list generated by U101 at startup.
        if index + 1 >= entries or end >= available + 2:
            raise ValueError(f"music volume full at track {index + 1}")
        sector, offset = divmod(index * 32, PAGE)
        entry = pages[root + sector]
        if any(entry[offset:offset + 32]):
            raise ValueError("occupied music directory")
        entry[offset:offset + 12] = name + b"LSE\x20"
        struct.pack_into("<HHHI", entry, offset + 22, 0, 0x21, cluster, len(track))
        start = data + (cluster - 2) * per_cluster
        for i in range(count):
            page = pages.setdefault(start + i, bytearray(b"\xff" * (PAGE + 16)))
            page[:PAGE] = track[i * PAGE:(i + 1) * PAGE].ljust(PAGE, b"\0")
        while cluster < end:
            offset = cluster * 3 // 2
            shift = 4 * (cluster & 1)
            link = 0xfff if cluster + 1 == end else cluster + 1
            pair = struct.unpack_from("<H", table, offset)[0]
            if pair & (0xfff << shift):
                raise ValueError("music cluster already allocated")
            struct.pack_into("<H", table, offset, pair | (link << shift))
            cluster += 1
    if not names:
        raise ValueError("no music files")
    for copy in range(copies):
        for i in range(fat_sectors):
            pages[fat + copy * fat_size + i][:PAGE] = table[i * PAGE:(i + 1) * PAGE]
    return b"".join(RECORD.pack(i, pages[i]) for i in sorted(pages))


def create_demo(directory, output):
    if output.is_symlink():
        raise ValueError(f"refusing a symlink for the demo NAND at {output}")
    if output.exists():
        if not output.is_file() or not output.stat().st_size:
            raise ValueError(f"invalid demo NAND at {output}")
        return
    image = seed_image((directory / "FactoryNAND.pages.bin").read_bytes(), demo_track())
    save_new(output, image, allow_existing=True)


def save_new(output, image, *, allow_existing=False):
    # A second launcher can only see a complete image. Never replace a save.
    with tempfile.NamedTemporaryFile(dir=output.parent) as temp:
        temp.write(image)
        temp.flush()
        os.fsync(temp.fileno())
        try:
            os.link(temp.name, output)
        except FileExistsError:
            if not allow_existing:
                raise
            if not output.is_file() or output.is_symlink() or not output.stat().st_size:
                raise


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    try:
        create_demo(args.directory, args.output)
    except (ValueError, OSError) as error:
        parser.error(str(error))
