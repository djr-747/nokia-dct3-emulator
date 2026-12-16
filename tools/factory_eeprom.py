#!/usr/bin/env python3
"""Install or select verified, model-specific handset factory EEPROMs."""
import argparse
import hashlib
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "tools/factory_eeprom.json"


def catalog(path=MANIFEST):
    models = json.loads(path.read_text())["models"]
    for model, pin in models.items():
        if (not re.fullmatch(r"[0-9]{4}i?", model)
                or not re.fullmatch(r"[A-Z0-9]+-[A-Z0-9]+", pin["product"])
                or pin["storage"] not in ("i2c", "flash")
                or not 0 < pin["bytes"] <= 0x400000
                or not all(re.fullmatch(r"[a-f0-9]{64}", pin[k])
                           for k in ("sha256", "flash_sha256", "previous_sha256"))):
            raise ValueError(f"Invalid factory pin for {model}")
    return models


def destination(root, model, pin):
    return root / "firmware" / model / pin["product"] / "nvram/factory-default.bin"


def checked(path, pin):
    if path.is_symlink() or not path.is_file() or path.stat().st_size != pin["bytes"]:
        raise ValueError(f"Missing or incorrect factory image size at {path}")
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != pin["sha256"]:
        raise ValueError(f"Factory image digest mismatch at {path}")
    return data


def select(root, model, pin, firmware):
    # Explicit images and EEPROM overrides are handled before this by ./run.
    # Public source builds can use a local image without any sidecars.
    path = destination(root, model, pin)
    if pin["storage"] != "flash" or not (path.exists() or path.is_symlink()):
        return None
    checked(path, pin)
    if hashlib.sha256(firmware.read_bytes()).hexdigest() != pin["flash_sha256"]:
        raise ValueError(f"Wrong firmware for {model} v{pin['version']} factory EEPROM")
    return path


def install(root, models, folder):
    # Validate the whole selection before creating a single new file.
    pending = {}
    for model, pin in models.items():
        path = destination(root, model, pin)
        if path.exists() or path.is_symlink():
            checked(path, pin)
            continue
        src = folder / f"{model}.eeprom.bin"
        if not src.exists():
            src = folder / f"{model}.bin"
        pending[path] = checked(src, pin)
    for path, data in pending.items():
        path.parent.mkdir(exist_ok=True, parents=True)
        with path.open("xb") as out:
            out.write(data)
    return len(pending)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--select", nargs=2, metavar=("MODEL", "FIRMWARE"))
    group.add_argument("--check", action="store_true", help="verify installed EEPROMs")
    group.add_argument("--install", type=Path, metavar="DIR",
                       help="import verified MODEL.eeprom.bin or MODEL.bin into the canonical tree")
    parser.add_argument("--storage", choices=("i2c", "flash"))
    args = parser.parse_args()
    models = catalog()
    if args.select:
        model, fw = args.select
        if model in models:
            path = select(ROOT, model, models[model], Path(fw))
            if path:
                print(path.relative_to(ROOT))
        return
    if args.storage:
        models = {m: p for m, p in models.items() if p["storage"] == args.storage}
    if args.install:
        print("New factory images installed", install(ROOT, models, args.install))
    for model, pin in models.items():
        checked(destination(ROOT, model, pin), pin)
    print("Verified factory EEPROMs", len(models))


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyError, ValueError) as exc:
        raise SystemExit(f"factory_eeprom: {exc}") from exc
