#!/usr/bin/env python3
"""Private bounded storage IPC for the relay (not a network-facing service).

stdin/stdout carry four-byte big-endian length + UTF-8 JSON records, at most
4096 bytes. The C owner limits outstanding requests and uses nonblocking pipes;
this worker may block on SQLite or pipe backpressure without blocking media.
Every request has an opaque decimal-string id, a method and an args object.
The initial id=0 response is emitted only after private durable storage opens.
"""
from __future__ import annotations

import argparse
import base64
import binascii
import json
from pathlib import Path
import re
import sqlite3
import struct
import sys

from gsm_link_sms_store import SmsStore, StoreError
from gsm_link_sms_journal import SmsJournal

MAX_RECORD = 4096
REQUEST_ID = re.compile(r"[1-9][0-9]{0,19}\Z")
RELAY_METHODS = {
    "submit": ({"sender", "recipient", "sender_extension", "recipient_extension", "op_id", "tpdu_base64"}, {"validity_ms", "daily_max"}),
    "fetch": ({"recipient", "lease_owner"}, {"cursor"}),
    "result": ({"recipient", "message_id", "attempt_id", "outcome"}, {"rp_cause"}),
    "query": ({"sender", "op_id"}, set()),
    "memory_available": ({"recipient", "op_id"}, {"daily_max"}),
    "maintain": (set(), set()),
}
CLIENT_METHODS = {
    "mo_prepare": ({"local_id", "tpdu_base64"}, {"operation_kind"}),
    "mo_result": ({"op_id", "outcome"}, {"reason"}),
    "mo_complete": ({"op_id"}, set()),
    "mo_pending": (set(), {"after_local_id", "limit"}),
    "mo_close": ({"local_id"}, set()),
    "mt_prepare": ({"message_id", "attempt_id", "tpdu_base64"}, set()),
    "mt_air_start": ({"message_id", "attempt_id"}, set()),
    "mt_result": ({"message_id", "attempt_id", "outcome"}, {"rp_cause"}),
    "mt_confirm": ({"message_id", "attempt_id", "server_state"}, set()),
    "mt_pending": (set(), {"after_message_id", "limit"}),
}


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate key")
        result[key] = value
    return result


def _read_exact(stream, size, *, eof_ok=False):
    data = bytearray()
    while len(data) < size:
        block = stream.read(size - len(data))
        if not block:
            if eof_ok and not data:
                return None
            raise ValueError("truncated record")
        data.extend(block)
    return bytes(data)


def read_record(stream):
    prefix = _read_exact(stream, 4, eof_ok=True)
    if prefix is None:
        return None
    size = struct.unpack("!I", prefix)[0]
    if not 1 <= size <= MAX_RECORD:
        raise ValueError("invalid record length")
    body = _read_exact(stream, size)
    return json.loads(body.decode("utf-8"), object_pairs_hook=_unique_object,
                      parse_constant=lambda value: (_ for _ in ()).throw(ValueError("nonfinite JSON")))


def write_record(stream, record):
    body = json.dumps(record, separators=(",", ":"), ensure_ascii=True, allow_nan=False).encode("utf-8")
    if not 1 <= len(body) <= MAX_RECORD:
        raise ValueError("oversize reply")
    stream.write(struct.pack("!I", len(body)) + body)
    stream.flush()


def dispatch(store, request):
    if (not isinstance(request, dict) or set(request) != {"v", "id", "method", "args"} or
            type(request["v"]) is not int or request["v"] != 1 or
            not isinstance(request["id"], str) or not REQUEST_ID.fullmatch(request["id"]) or
            int(request["id"]) > 2**64 - 1):
        raise ValueError("invalid request envelope")
    reply = {"v": 1, "id": request["id"]}
    try:
        method, args = request["method"], request["args"]
        methods = CLIENT_METHODS if isinstance(store, SmsJournal) else RELAY_METHODS
        if not isinstance(method, str) or method not in methods or not isinstance(args, dict):
            raise StoreError("protocol-error")
        required, optional = methods[method]
        if not required <= set(args) or not set(args) <= required | optional:
            raise StoreError("protocol-error")
        args = args.copy()
        if method in ("submit", "mo_prepare", "mt_prepare"):
            encoded = args.pop("tpdu_base64")
            if not isinstance(encoded, str) or len(encoded) > 428:
                raise StoreError("protocol-error")
            try:
                tpdu = base64.b64decode(encoded, validate=True)
            except (binascii.Error, ValueError) as error:
                raise StoreError("protocol-error") from error
            if base64.b64encode(tpdu).decode("ascii") != encoded:
                raise StoreError("protocol-error")
            args["tpdu"] = tpdu
        result = getattr(store, method)(**args)
        reply.update(ok=True, result=result)
    except StoreError as error:
        reply.update(ok=False, code=error.code, retryable=error.retryable)
    return reply


def serve(store, source, destination):
    mode = "client" if isinstance(store, SmsJournal) else "relay"
    write_record(destination, {"v": 1, "id": "0", "ok": True, "schema": 1, "mode": mode})
    while (request := read_record(source)) is not None:
        write_record(destination, dispatch(store, request))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--database", required=True, type=Path)
    parser.add_argument("--mode", choices=("relay", "client"), default="relay")
    parser.add_argument("--device-id", help="required for a client journal; immutable profile device ID")
    args = parser.parse_args()
    if (args.mode == "client") != bool(args.device_id):
        parser.error("--device-id is required only with --mode client")
    store = None
    try:
        store = SmsJournal(args.database, args.device_id) if args.mode == "client" else SmsStore(args.database)
        serve(store, sys.stdin.buffer, sys.stdout.buffer)
    except (OSError, StoreError, sqlite3.Error, ValueError, RecursionError, TypeError):
        # No SQL text, SMS payload, database path or credentials in diagnostics.
        print("link storage: unavailable or invalid local protocol", file=sys.stderr)
        return 2
    finally:
        if store is not None:
            store.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
