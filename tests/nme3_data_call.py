"""X80 data call through the local BTS, RLP, PPP and the built-in WAP gateway."""
import os
import select
import struct
import time


def ppp_frame(body):
    # RFC 1662 async HDLC, default ACCM, no header compression.
    packet = b"\xff\x03" + body
    crc = 0xffff
    for octet in packet:
        crc ^= octet
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    wire = bytearray(b"\x7e")
    for octet in packet + struct.pack("<H", crc ^ 0xffff):
        if octet < 32 or octet in (0x7d, 0x7e):
            wire.extend([0x7d, octet ^ 0x20])
        else:
            wire.append(octet)
    wire.append(0x7e)
    return bytes(wire)


def checksum(data):
    padded = data + b"\0" * (len(data) % 2)
    value = sum(word for (word,) in struct.iter_unpack("!H", padded))
    while value > 0xffff:
        value = (value >> 16) + (value & 0xffff)
    return value ^ 0xffff


def ip_packet(content, reply=False):
    # Connectionless WSP over UDP. The gateway is entirely local.
    source, target = bytes([10, 6, 6, 2]), bytes([10, 6, 6, 1])
    sport, dport = 46090, 9200
    if reply:
        source, target = target, source
        sport, dport = dport, sport
    length = 8 + len(content)
    addr = source + target
    udp = struct.pack("!HHHH", sport, dport, length, 0) + content
    check = checksum(addr + struct.pack("!HH", 17, length) + udp)
    udp = udp[:6] + struct.pack("!H", check or 0xffff) + udp[8:]
    header = struct.pack("!BBHHHBBH", 0x45, 0, 20 + length, 0, 0, 64, 17, 0) + addr
    return b"\x00\x21" + header[:10] + struct.pack("!H", checksum(header)) + addr + udp


def transfer(fd, requests, replies):
    tx = b"".join(ppp_frame(part) for part in requests)
    expected = b"".join(ppp_frame(part) for part in replies)
    if os.write(fd, tx) != len(tx):
        raise AssertionError("short PPP write")
    limit = time.monotonic() + 20
    received = b""
    while len(received) < len(expected) and time.monotonic() < limit:
        if select.select([fd], [], [], 0.2)[0]:
            received += os.read(fd, 512)
    if received != expected:
        raise AssertionError(f"PPP {tx.hex()} returned {received.hex()}, expected {expected.hex()}")


def negotiate_and_fetch(fd):
    h = bytes.fromhex
    # Configure both ends, request an IP address, accept the offered address.
    transfer(fd, [h("c021 01 2a 0004")], [h("c021 02 2a 0004"), h("c021 01 01 0004")])
    transfer(fd, [h("c021 02 01 0004"), h("8021 01 2b 000a 0306 00000000")],
             [h("8021 03 2b 000a 0306 0a060602"), h("8021 01 02 000a 0306 0a060601")])
    transfer(fd, [h("8021 02 02 000a 0306 0a060601"), h("8021 01 2c 000a 0306 0a060602")],
             [h("8021 02 2c 000a 0306 0a060602")])
    transfer(fd, [h("c021 09 2d 0008 00000000")], [h("c021 0a 2d 0008 00000000")])

    # Check the whole response including transaction ID, WML deck, UDP and
    # IPv4 checksums, and PPP FCS across multiple RLP and MDI records.
    uri = b"http://example.test/"
    get = bytes([0x7d, 0x40, len(uri)]) + uri
    lines = [b"Hello from the", b"emulated network.", b"RLP + PPP + WSP", b"all the way down."]
    deck = h("01 04 6a 00 7f 67 60 03") + b"\0\x26\x03".join(lines) + h("00 01 01 01")
    transfer(fd, [ip_packet(get)], [ip_packet(h("7d 04 20 01 94") + deck, reply=True)])
    transfer(fd, [h("c021 05 2e 0004")], [h("c021 06 2e 0004")])
