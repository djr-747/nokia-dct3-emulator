"""Run with python3 -B. Check expansion and coverage outside the CPU."""
import importlib.util
from pathlib import Path
import re
import subprocess
import sys

CORE = Path(__file__).resolve().parents[2] / "src/lib/c54"
spec = importlib.util.spec_from_file_location("decode", CORE / "isa/generate_decode.py")
decode = importlib.util.module_from_spec(spec)
spec.loader.exec_module(decode)


def rejects(*rows):
    try:
        decode.expand(rows)
    except ValueError:
        return
    raise AssertionError(f"accepted invalid encodings {rows}")


def main():
    rejects(("A", 0xff00, 0x5000), ("B", 0xffff, 0x5031))
    rejects(("A", 0, 1))
    rejects(("A", 0x10000, 0))
    rejects(("A", 0xffff, 0, 4))
    slots = decode.expand(decode.ENCODINGS)
    assert len(slots) == 65536
    assert decode.ONCE <= {row[0] for row in decode.ENCODINGS}
    assert slots[0xf495] == "NOP"
    assert slots[0xf48e] == "EXP"
    assert slots[0xf073] == "B | D_LITERAL | D_ONCE"
    for high, op in ((0xfc, "RC"), (0xfd, "XC"), (0xfe, "RC"), (0xff, "XC")):
        assert all(slots[high << 8 | k] == op + " | D_ONCE" for k in range(256))
    assert all(slots[k] == "LD_K" for k in range(0xe800, 0xea00))
    for k in range(256):
        address = " | D_ADDRESS" if k >= 0xe0 else ""
        assert slots[0x7600 | k] == "ST_LK" + address + " | D_LITERAL"
        assert slots[0x1000 | k] == "LD" + address

    for word in range(0x9c00, 0xa000):
        assert bool(slots[word]) == ((word & 7) >= 2)

    assert decode.OUTPUT.read_text(encoding="ascii") == decode.render()
    assert decode.DISPATCH.read_text(encoding="ascii") == decode.dispatch()
    if len(sys.argv) > 1:
        # Compare every compiled branch and extension rule with the catalog.
        compiled = subprocess.check_output([sys.argv[1]]).splitlines()
        assert len(compiled) == len(slots)
        ops = list(dict.fromkeys(row[0] for row in decode.ENCODINGS))
        ids = {op: i << 3 for i, op in enumerate(ops, start=1)}
        ids.update(D_ADDRESS=1, D_LITERAL=2, D_ONCE=4)
        for word, entry in enumerate(slots):
            expected = sum(ids[item] for item in entry.split(" | ")) if entry else 0
            assert int(compiled[word]) == expected, (hex(word), entry, compiled[word])
    cases = {name for p in (CORE / "ops").glob("*.inc")
             for name in re.findall(r"^issue_(\w+):", p.read_text(), re.M)}
    ids = {row[0] for row in decode.ENCODINGS}
    assert cases == ids, (cases - ids, ids - cases)
    print(f"{len(ids)} handlers, {sum(bool(x) for x in slots)} first words")


if __name__ == "__main__":
    main()
