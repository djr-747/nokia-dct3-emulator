"""Durable SMSC report metadata. TPDU construction stays in the C relay codec.

SUBMIT bytes have already been validated by that owner. Only SRR/MR/DA header
metadata is retained here; text and private handset state are never decoded.
"""
import base64
import hashlib
import secrets
import sqlite3


def request(tpdu):
    if tpdu[0] & 0x23 != 0x21:
        return None
    if len(tpdu) < 5:
        raise ValueError("invalid report metadata")
    digits, toa = tpdu[2:4]
    count = (digits + 1) // 2
    address = tpdu[2:4 + count]
    if (not 1 <= digits <= 20 or not toa & 0x80 or toa & 0x70 == 0x50 or
            len(address) != count + 2):
        raise ValueError("invalid report address")
    for index in range(digits):
        if (address[2 + index // 2] >> (4 * (index & 1))) & 15 > 9:
            raise ValueError("invalid report digits")
    if digits & 1 and address[-1] >> 4 != 15:
        raise ValueError("invalid report filler")
    return tpdu[1], address


def install(db, version):
    columns = ""
    if version < 3:
        columns = """
            ALTER TABLE messages ADD COLUMN kind TEXT NOT NULL DEFAULT 'submit';
            ALTER TABLE messages ADD COLUMN report_ref INTEGER NOT NULL DEFAULT 0;
            ALTER TABLE messages ADD COLUMN report_address BLOB;
            ALTER TABLE messages ADD COLUMN report_status INTEGER NOT NULL DEFAULT 0;
            ALTER TABLE messages ADD COLUMN report_submitted_ms INTEGER NOT NULL DEFAULT 0;
            ALTER TABLE messages ADD COLUMN report_discharge_ms INTEGER NOT NULL DEFAULT 0;
            ALTER TABLE messages ADD COLUMN report_origin TEXT NOT NULL DEFAULT '';
        """
    db.executescript("BEGIN IMMEDIATE;" + columns + """
        CREATE TABLE IF NOT EXISTS report_slots (
            original_id TEXT NOT NULL REFERENCES messages(message_id) ON DELETE CASCADE,
            positive INTEGER NOT NULL CHECK(positive IN (0,1)),
            recipient TEXT NOT NULL, report_id TEXT NOT NULL DEFAULT '',
            PRIMARY KEY(original_id,positive));
        CREATE INDEX IF NOT EXISTS report_reservations ON report_slots(report_id,recipient);
        PRAGMA user_version=3;
        COMMIT;
    """)


def reservations(db, recipient=None):
    query = "SELECT count(*) FROM report_slots WHERE report_id=''"
    args = ()
    if recipient is not None:
        query += " AND recipient=?"
        args = (recipient,)
    return db.execute(query, args).fetchone()[0]


def capacity(db, sender, recipient, requested):
    def pending(device=None):
        query = "SELECT count(*) FROM messages WHERE state IN ('waiting','delivering')"
        args = ()
        if device is not None:
            query += " AND recipient=?"
            args = (device,)
        return db.execute(query, args).fetchone()[0] + reservations(db, device)
    reserve = 2 if requested else 0
    return (pending() + 1 + reserve <= 256 and
            pending(recipient) + 1 + (reserve if sender == recipient else 0) <= 100 and
            (not reserve or sender == recipient or pending(sender) + reserve <= 100))


def reserve(db, row):
    if row["report_address"] is not None:
        db.executemany("INSERT INTO report_slots(original_id,positive,recipient) VALUES(?,?,?)",
                       [(row["message_id"], positive, row["sender"]) for positive in (0, 1)])


def settle(db, row, now, ttl, dedup, *, event_ms=None):
    if row["kind"] != "submit" or row["report_address"] is None:
        return
    codes = {"handset-acked": 0, "failed": 0x40, "expired": 0x46, "uncertain": 1}
    if row["state"] not in codes:
        return
    positive = int(row["state"] == "handset-acked")
    slot = db.execute("SELECT report_id FROM report_slots WHERE original_id=? AND positive=?",
                      (row["message_id"], positive)).fetchone()
    if slot is None:
        raise sqlite3.IntegrityError("missing report reservation")
    if not slot["report_id"]:
        message_id, operation = secrets.token_hex(16), secrets.token_hex(16)
        status = codes[row["state"]]
        discharged = now if event_ms is None else event_ms
        digest = hashlib.sha256(row["message_id"].encode() + bytes([status, row["report_ref"]]) +
                                row["report_address"] + str(discharged).encode()).hexdigest()
        # This is an SMSC report to the original submitter. The sender column
        # retains that submitter's ownership; kind prevents a forged SUBMIT or
        # a sender QUERY from acquiring the internal report operation.
        db.execute("""INSERT INTO messages(message_id,sender,recipient,sender_extension,recipient_extension,
            op_id,content_sha256,tpdu,state,submitted_utc_ms,expires_utc_ms,updated_utc_ms,dedup_until_ms,
            kind,report_ref,report_address,report_status,report_submitted_ms,report_discharge_ms,report_origin)
            VALUES(?,?,?,?,?,?,?,NULL,'waiting',?,?,?,?,'status-report',?,?,?,?,?,?)""",
            (message_id, row["sender"], row["sender"], row["sender_extension"], row["sender_extension"],
             operation, digest, now, now + ttl, now, now + dedup, row["report_ref"], row["report_address"],
             status, row["submitted_utc_ms"], discharged, row["message_id"]))
        db.execute("UPDATE report_slots SET report_id=? WHERE original_id=? AND positive=?",
                   (message_id, row["message_id"], positive))
    # A definite failed reception cannot become positive. An expired/ambiguous
    # in-flight attempt may still produce a genuine late RP-ACK: reserve it.
    may_ack = (row["state"] in ("expired", "uncertain") and row["attempt_id"] and
               row["attempt_outcome"] in ("", "uncertain"))
    if positive or not may_ack:
        db.execute("DELETE FROM report_slots WHERE original_id=? AND positive=? AND report_id=''",
                   (row["message_id"], 1 - positive))


def record(row):
    return {"report_ref": row["report_ref"], "report_status": row["report_status"],
            "report_submitted_ms": row["report_submitted_ms"],
            "report_discharge_ms": row["report_discharge_ms"],
            "report_address_base64": base64.b64encode(row["report_address"]).decode("ascii")}
