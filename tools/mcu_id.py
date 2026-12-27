"""MCU tag and symbol fingerprint. Keep in step with src/models/mcu_id.h."""
import re
from typing import NamedTuple

FLASH_BASE = 0x200000
TAG_SIZE = 32
_TAG = re.compile(rb"V  ?(\d{1,2}\.\d{2})\n(\d\d-(?:\d\d|[A-Za-z]{3})-\d\d)\n([A-Z0-9-]{3,10})\n")


# Nokia TYPE code -> marketing model number. Ground truth from the existing
# firmware/ library (the naming convention we already use), plus a few archive-only
# types not present locally.
TYPE_MODEL = {
    "NAM-1": "3610", "NAM-2": "2100", "NHM-2": "3410", "NHM-3": "6250", "NHM-5": "3310",
    "NHM-6": "3330", "NHM-9": "3350", "NPE-3": "6210", "NPM-5": "5510",
    "NSB-1": "5190", "NSB-3": "6190", "NSB-6": "8890", "NSB-7": "8290",
    "NSE-1": "5110", "NSE-2": "5110i", "NSE-3": "6110", "NSE-5": "7110",
    "NSE-6": "8810", "NSE-8": "3210", "NSK-1": "5130", "NSK-3": "6130",
    "NSM-1": "6150", "NSM-2": "8850", "NSM-3": "8210", "NSM-3D": "8250",
    "NSM-4": "8855", "NSM-5": "5210", "NME-3": "6090",
    "NPB-1": "3390", "NPB-1BB": "3395",
    # archive-only (no local .fls yet)
    "NHM-7": "6510", "NHM-10": "3650",
    # Communicators: CMT (MAD2 phone engine) firmware — the PDA/Symbian side is separate
    "RAE-2": "9110", "RAE-3": "9210", "RAE-5": "9210i",
}


class McuId(NamedTuple):
    offset: int
    version: str
    date: str
    type: str


def read_mcu_id(image):
    """Return the MCU identification in a flat CPU-order flash, or None."""
    if not image or len(image) < 0x40:
        return None
    word = int.from_bytes(image[0x3c:0x40], "big") - FLASH_BASE
    if word & 3 or not 0x40 <= word <= len(image) - 4:
        return None
    offset = int.from_bytes(image[word:word + 4], "big") - FLASH_BASE
    if not 0x40 <= offset <= len(image) - TAG_SIZE:
        return None
    match = _TAG.match(image, offset, offset + TAG_SIZE)
    if not match:
        return None
    return McuId(offset, *(s.decode("ascii") for s in match.groups()))


def fw_build_id(image):
    """FNV-1a of the raw tag, independent of language pack and settings."""
    mcu = read_mcu_id(image)
    if not mcu:
        return 0
    value = 0x811c9dc5
    for byte in image[mcu.offset:mcu.offset + TAG_SIZE]:
        value = ((value ^ byte) * 0x01000193) & 0xffffffff
    return value or 1
