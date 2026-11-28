"""Independent binary test vectors, never production SMS conversion logic."""
import copy
from pathlib import Path


def septets(values):
    packed = bytearray((len(values) * 7 + 7) // 8)
    for index, value in enumerate(values):
        for bit in range(7):
            if value & (1 << bit):
                at = index * 7 + bit
                packed[at // 8] |= 1 << (at % 8)
    return bytes(packed)


def vectors():
    # DA=12345, no VP (therefore the relay's 72h default), PID=0.
    address = bytes.fromhex("05 81 21 43 f5")
    texts = ["Nokia Ω 你好".encode("utf-16-be"),
             bytes.fromhex("05 00 03 7a 02 01") + "first Ω ".encode("utf-16-be"),
             bytes.fromhex("05 00 03 7a 02 02") + "second 你好".encode("utf-16-be")]
    result = [bytes([0x01 if i == 0 else 0x41, 0x40 + i]) + address +
              bytes([0, 8, len(text)]) + text for i, text in enumerate(texts)]
    extension = [0x41, 0x1b, 0x65, 0x1b, 0x14]  # A, euro, circumflex.
    result.append(bytes([1, 0x43]) + address + bytes([0, 0, len(extension)]) + septets(extension))
    return result


def inbox_vectors():
    address = bytes.fromhex("05 81 21 43 f5")
    result = []
    for index in range(4):
        text = list(f"Inbox {index + 1}".encode("ascii"))
        result.append(bytes([1, 0x60 + index]) + address +
                      bytes([0, 0, len(text)]) + septets(text))
    return result


def inbox_recovery_keys():
    # Two UI journeys: acknowledge popup, return home, Menu-2-2 Inbox,
    # read the selected message, Options/Erase, then confirm. No RAM inputs.
    first = ("menu", "c", "c", "c", "c", "menu", "2", "2",
             "menu", "menu", "menu", "menu", "c")
    # The first erase leaves Inbox open. The next No-space notification is
    # deferred until we return home: exit, acknowledge it, dismiss the received
    # message notification, then reopen Menu-2-2. Waiting alone cannot show it.
    second = ("menu", "c", "c", "c", "c", "menu", "c", "c", "menu", "2", "2",
              "menu", "menu", "menu", "menu", "c")
    return [dict(key=key, cycle=start + index * 20_000_000, hold=650_000)
            for start, keys in ((800_000_000, first), (1_800_000_000, second))
            for index, key in enumerate(keys)]


def delivery_report_keys():
    # Menu2 Messages,7 Settings,3 Common,1 Delivery reports, select Yes.
    # Native qualification must verify these UI choices and the real SRR bit.
    keys = ("c", "menu", "2", "7", "3", "1", "up", "menu", "c", "c", "c", "c")
    return [dict(key=key, cycle=200_000_000 + index * 20_000_000, hold=650_000)
            for index, key in enumerate(keys)]


def inbox_readback_keys():
    # Dismiss notifications, open Menu2-2, and read three inbox entries.
    # This is a fixed user replay; no private state chooses any action.
    keys = ("c", "c", "c", "c", "menu", "2", "2", "menu",
            "c", "down", "menu", "c", "down", "menu")
    return [dict(key=key, cycle=800_000_000 + index * 30_000_000, hold=650_000)
            for index, key in enumerate(keys)]


def sms_sim_with_capacity(image, records):
    """A real smaller, blank EF_SMS; never alter a running handset's state."""
    if type(records) is not int or not 1 <= records <= 255:
        raise ValueError("invalid SIM SMS capacity")
    result = copy.deepcopy(image)
    matches = []

    def visit(node):
        if isinstance(node, dict):
            if node.get("id") == "6F3C":
                matches.append(node)
            for value in node.values():
                visit(value)
        elif isinstance(node, list):
            for value in node:
                visit(value)

    visit(result)
    if len(matches) != 1:
        raise ValueError("SIM fixture needs exactly one EF_SMS")
    sms = matches[0]
    contents = sms.get("contents", [])
    if (sms.get("type") != "file_ef_linear-fixed" or sms.get("rcrd_size") != 176 or
            not isinstance(contents, list) or len(contents) < records):
        raise ValueError("invalid SIM EF_SMS geometry")
    for record in contents:
        if record.get("type") != "hex" or bytes.fromhex(record["contents"]) != b"\0" + b"\xff" * 175:
            raise ValueError("SIM fixture must contain only blank SMS records")
    sms["contents"] = contents[:records]
    return result


def write_vectors(directory, values=None):
    paths = []
    for index, value in enumerate(vectors() if values is None else values):
        path = Path(directory) / f"submit-{index}.tpdu"
        with path.open("xb") as stream:
            stream.write(value)
        path.chmod(0o600)
        paths.append(path)
    return paths


def assert_deliver_preserved(submit, deliver):
    """Check the relay conversion independently, including exact UDH/UD bits.

    These fixed vectors have a known numeric source extension 700001. The
    service-centre timestamp varies, so it is checked for shape, not equality.
    No text is decoded/re-encoded to perform the payload comparison.
    """
    if len(deliver) < 16 or deliver[0] & 3 or deliver[1:6] != bytes.fromhex("06 81 07 00 10"):
        raise ValueError("SMS-DELIVER source or framing changed")
    if deliver[0] & 0x40 != submit[0] & 0x40:
        raise ValueError("SMS-DELIVER UDHI changed")
    if deliver[6:8] != submit[7:9] or deliver[15:] != submit[9:]:
        raise ValueError("SMS-DELIVER PID/DCS/UDL/UD changed")
    for octet in deliver[8:14]:
        if octet & 15 > 9 or octet >> 4 > 9:
            raise ValueError("SMS-DELIVER SCTS is malformed")
