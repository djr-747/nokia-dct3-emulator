#!/usr/bin/env python3
"""Make a new Nokia 5510 NAND from local music in playback order."""

import argparse
import ctypes as ct
from pathlib import Path

from extract_5510_mu4 import DESTINATION
from mu4_demo import encode_mp3, lse_track, save_new, seed_tracks


class SoundInfo(ct.Structure):
    """The SF_INFO output of libsndfile's sf_open."""
    _fields_ = [("frames", ct.c_int64), ("rate", ct.c_int), ("channels", ct.c_int),
                ("format", ct.c_int), ("sections", ct.c_int), ("seekable", ct.c_int)]


def open_library():
    try:
        lib = ct.CDLL("libsndfile.so.1")
    except OSError as error:
        raise ValueError("importing audio requires libsndfile.so.1") from error
    lib.sf_open.argtypes = [ct.c_char_p, ct.c_int, ct.POINTER(SoundInfo)]
    lib.sf_open.restype = ct.c_void_p
    lib.sf_readf_short.argtypes = [ct.c_void_p, ct.POINTER(ct.c_short), ct.c_int64]
    lib.sf_readf_short.restype = ct.c_int64
    lib.sf_error.argtypes = [ct.c_void_p]
    lib.sf_close.argtypes = [ct.c_void_p]
    lib.sf_get_string.argtypes = [ct.c_void_p, ct.c_int]
    lib.sf_get_string.restype = ct.c_char_p
    return lib


def read_track(lib, path):
    """Stream the decoder into LAME. Only the compressed track stays in memory."""
    if not path.is_file():
        raise ValueError(f"not a regular audio file: {path}")
    info = SoundInfo()
    stream = lib.sf_open(bytes(path), 0x10, ct.byref(info))  # SFM_READ
    if not stream:
        raise ValueError(f"cannot decode {path} with libsndfile")
    try:
        if info.channels not in (1, 2) or not 8000 <= info.rate <= 192000:
            raise ValueError(f"expected mono or stereo audio between 8 and 192 kHz: {path}")
        # An explicit "Artist - Title" filename takes priority over embedded tags.
        artist, sep, title = path.stem.partition(" - ")
        if not sep:
            title = (lib.sf_get_string(stream, 1) or b"").decode("utf8", "replace") or path.stem
            artist = (lib.sf_get_string(stream, 4) or b"").decode("utf8", "replace")
        title = " ".join(title.split()) or path.stem
        artist = " ".join(artist.split())
        frames = 0

        def blocks():
            nonlocal frames
            pcm = (ct.c_short * (8192 * 2))()
            while True:
                count = lib.sf_readf_short(stream, pcm, 8192)
                if count < 0 or lib.sf_error(stream):
                    raise ValueError(f"audio read failed: {path}")
                if not count:
                    break
                # Even a single 128 kbit/s track must fit the 64 MiB NAND.
                frames += count
                if frames * 16000 > info.rate * (64 << 20):
                    raise ValueError(f"track exceeds NAND capacity: {path}")
                if info.channels == 1:
                    channel = pcm[:count]
                    pcm[:count * 2:2] = channel
                    pcm[1:count * 2:2] = channel
                yield pcm, count
            if not frames:
                raise ValueError(f"empty track: {path}")

        mp3 = encode_mp3(blocks(), info.rate, 128)
        duration = round(frames * 1000 / info.rate)
        print(f"{duration // 60000}:{duration // 1000 % 60:02d}  {artist}  {title}", flush=True)
        return lse_track(mp3, title.encode("latin1", "replace")[:100],
                         artist.encode("latin1", "replace")[:100], str(duration).encode("ascii"))
    finally:
        lib.sf_close(stream)


def create_music(directory, output, sources):
    if output.exists() or output.is_symlink():
        raise ValueError(f"choose a new NAND file, already exists: {output}")
    lib = open_library()
    tracks = ((f"SONG{i:04d}".encode("ascii"), read_track(lib, path))
              for i, path in enumerate(sources, 1))
    image = seed_tracks((directory / "FactoryNAND.pages.bin").read_bytes(), tracks)
    save_new(output, image)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--release", choices=("R060", "R061"), default="R061")
    parser.add_argument("output", type=Path, help="new persistent NAND file")
    parser.add_argument("songs", nargs="+", type=Path, help="audio files, e.g. MP3, WAV, FLAC or Ogg")
    args = parser.parse_args()
    try:
        create_music(DESTINATION / args.release, args.output, args.songs)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    print(f"Created {args.output} for {args.release}")
