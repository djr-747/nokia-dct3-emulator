"""Durable relay SMS records. Only the storage worker calls this module.

Authentication, TPDU validation/conversion and radio protocol belong to their
existing C owners. This store receives authenticated immutable device IDs and
validated SUBMIT bytes; it never knows handset memory or DSP state.
"""
from __future__ import annotations

from contextlib import contextmanager
import base64
import fcntl
import hashlib
import os
from pathlib import Path
import re
import secrets
import sqlite3
import stat
import time
import gsm_link_sms_reports as sms_reports

TTL_MS = 72 * 60 * 60 * 1000
DEDUP_MS = 7 * 24 * 60 * 60 * 1000
LEASE_MS = 30_000
RETRY_MS = 60_000
MEMORY_FULL_RETRY_MS = 5 * 60_000
IDENTITY = re.compile(r"[A-Za-z0-9_-]{1,128}\Z")
OP_ID = re.compile(r"[0-9a-f]{32}\Z")
EXTENSION = re.compile(r"[0-9]{1,20}\Z")
PENDING = ("waiting", "delivering")
TERMINAL = ("handset-acked", "failed", "expired", "uncertain")


def memory_full_failure(outcome, rp_cause):
    # A genuine MT RP error22 proves non-acceptance, not permanent loss.
    # Other MT RP errors remain terminal; ambiguous delivery is separate.
    return outcome == "failed" and rp_cause == 22


class StoreError(Exception):
    """Only this code/retryability pair may cross the worker boundary."""

    def __init__(self, code: str, retryable: bool = False):
        super().__init__(code)
        self.code, self.retryable = code, retryable


def _text(value, pattern):
    if not isinstance(value, str) or not pattern.fullmatch(value):
        raise StoreError("protocol-error")
    return value


def _integer(value, minimum, maximum):
    if type(value) is not int or not minimum <= value <= maximum:
        raise StoreError("protocol-error")
    return value


def _private_file(path: Path):
    """Open a private regular file without following a final symlink."""
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_CLOEXEC, 0o600)
    details = os.fstat(fd)
    if (not stat.S_ISREG(details.st_mode) or details.st_uid != os.getuid() or
            details.st_nlink != 1 or details.st_mode & 0o077):
        os.close(fd)
        raise StoreError("unsafe-storage")
    return fd


def private_database(path: Path, application_id: int):
    path = Path(path).absolute()
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    parent = path.parent.lstat()
    if (not stat.S_ISDIR(parent.st_mode) or parent.st_uid != os.getuid() or
            parent.st_mode & 0o077):
        raise StoreError("unsafe-storage")
    lock_fd = _private_file(path.with_name(path.name + ".lock"))
    try:
        try:
            fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise StoreError("storage-in-use", True) from error
        fd = _private_file(path)
        os.fsync(fd)
        os.close(fd)
        parent_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC)
        try:
            os.fsync(parent_fd)
        finally:
            os.close(parent_fd)
        for suffix in ("-wal", "-shm", "-journal"):
            sidecar = path.with_name(path.name + suffix)
            if sidecar.exists() or sidecar.is_symlink():
                fd = _private_file(sidecar)
                os.close(fd)
        db = sqlite3.connect(path, timeout=1.0, isolation_level=None)
        db.row_factory = sqlite3.Row
        actual_id = db.execute("PRAGMA application_id").fetchone()[0]
        has_tables = db.execute("SELECT count(*) FROM sqlite_master WHERE type='table'").fetchone()[0]
        if actual_id != application_id and (actual_id != 0 or has_tables):
            raise StoreError("unsupported-storage")
        db.execute(f"PRAGMA application_id={application_id}")
        db.execute("PRAGMA trusted_schema=OFF")
        db.execute("PRAGMA foreign_keys=ON")
        if db.execute("PRAGMA journal_mode=WAL").fetchone()[0] != "wal":
            raise StoreError("durability-unavailable")
        db.execute("PRAGMA synchronous=FULL")
        if db.execute("PRAGMA synchronous").fetchone()[0] != 2:
            raise StoreError("durability-unavailable")
        db.execute("PRAGMA cache_size=-1024")
        # Bound disk use, including tombstones; full storage fails admission.
        page_size = db.execute("PRAGMA page_size").fetchone()[0]
        db.execute(f"PRAGMA max_page_count={256 * 1024 * 1024 // page_size}")
        return db, lock_fd
    except BaseException:
        if "db" in locals():
            db.close()
        os.close(lock_fd)
        raise


class SmsStore:
    def __init__(self, path: Path, *, clock=None):
        self.clock = clock or (lambda: time.time_ns() // 1_000_000)
        self.db, self.lock_fd = private_database(path, 0x4433534D)
        try:
            version = self.db.execute("PRAGMA user_version").fetchone()[0]
            if version not in (0, 1, 2, 3):
                raise StoreError("unsupported-storage")
            self.db.executescript("""
                BEGIN IMMEDIATE;
                CREATE TABLE IF NOT EXISTS clock_state (
                    id INTEGER PRIMARY KEY CHECK(id=1), last_utc_ms INTEGER NOT NULL);
                INSERT OR IGNORE INTO clock_state VALUES(1,0);
                CREATE TABLE IF NOT EXISTS messages (
                    seq INTEGER PRIMARY KEY AUTOINCREMENT,
                    message_id TEXT NOT NULL UNIQUE,
                    sender TEXT NOT NULL, recipient TEXT NOT NULL,
                    sender_extension TEXT NOT NULL, recipient_extension TEXT NOT NULL,
                    op_id TEXT NOT NULL, content_sha256 TEXT NOT NULL,
                    tpdu BLOB, state TEXT NOT NULL
                      CHECK(state IN ('waiting','delivering','handset-acked','failed','expired','uncertain')),
                    submitted_utc_ms INTEGER NOT NULL, expires_utc_ms INTEGER NOT NULL,
                    updated_utc_ms INTEGER NOT NULL, dedup_until_ms INTEGER NOT NULL,
                    attempt_id TEXT NOT NULL DEFAULT '', lease_owner TEXT NOT NULL DEFAULT '',
                    attempt_outcome TEXT NOT NULL DEFAULT '',
                    lease_until_ms INTEGER NOT NULL DEFAULT 0, attempts INTEGER NOT NULL DEFAULT 0,
                    next_attempt_ms INTEGER NOT NULL DEFAULT 0,
                    uncertain_count INTEGER NOT NULL DEFAULT 0, rp_cause INTEGER NOT NULL DEFAULT 0,
                    UNIQUE(sender,op_id));
                CREATE INDEX IF NOT EXISTS recipient_pending ON messages(recipient,state,seq);
                CREATE INDEX IF NOT EXISTS sender_rate ON messages(sender,submitted_utc_ms);
                CREATE INDEX IF NOT EXISTS expiry ON messages(state,expires_utc_ms);
                CREATE INDEX IF NOT EXISTS dedup_expiry ON messages(dedup_until_ms);
                CREATE TABLE IF NOT EXISTS memory_notices (
                    seq INTEGER PRIMARY KEY AUTOINCREMENT,
                    recipient TEXT NOT NULL,op_id TEXT NOT NULL,
                    created_utc_ms INTEGER NOT NULL,dedup_until_ms INTEGER NOT NULL,
                    UNIQUE(recipient,op_id));
                CREATE INDEX IF NOT EXISTS memory_notice_rate ON memory_notices(recipient,created_utc_ms);
                CREATE INDEX IF NOT EXISTS memory_notice_expiry ON memory_notices(dedup_until_ms);
                COMMIT;
            """)
            sms_reports.install(self.db, version)
            self.last_utc = self.db.execute("SELECT last_utc_ms FROM clock_state WHERE id=1").fetchone()[0]
            self._now()
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.db is not None:
            self.db.close()
            self.db = None
        if self.lock_fd is not None:
            os.close(self.lock_fd)
            self.lock_fd = None

    def _now(self):
        current = _integer(self.clock(), 1, 9_000_000_000_000_000)
        if current + 5000 < self.last_utc:
            raise StoreError("clock-discontinuity", True)
        self.last_utc = max(current, self.last_utc)
        return self.last_utc

    @contextmanager
    def _transaction(self):
        now = self._now()
        try:
            self.db.execute("BEGIN IMMEDIATE")
            self._expire(now)
            yield now
            self.db.execute("UPDATE clock_state SET last_utc_ms=? WHERE id=1", (now,))
            self.db.execute("COMMIT")
        except BaseException as error:
            if self.db.in_transaction:
                self.db.execute("ROLLBACK")
            if isinstance(error, sqlite3.Error):
                raise StoreError("temporary-failure", True) from error
            raise

    def _expire(self, now):
        reports = list(self.db.execute("""SELECT * FROM messages WHERE kind='submit' AND report_address IS NOT NULL
            AND state IN ('waiting','delivering') AND expires_utc_ms<=?""", (now,)))
        self.db.execute("""UPDATE messages SET state='expired', tpdu=NULL,
            updated_utc_ms=? WHERE state IN ('waiting','delivering') AND expires_utc_ms<=?""", (now, now))
        for row in reports:
            sms_reports.settle(self.db, dict(row, state="expired"), now, TTL_MS, DEDUP_MS,
                               event_ms=row["expires_utc_ms"])
        # Bounded cleanup; a quiet server can accumulate expired tombstones.
        self.db.execute("""DELETE FROM messages WHERE seq IN
            (SELECT seq FROM messages WHERE dedup_until_ms<=?
             AND state NOT IN ('waiting','delivering') ORDER BY dedup_until_ms LIMIT 512)""", (now,))
        self.db.execute("""DELETE FROM memory_notices WHERE seq IN
            (SELECT seq FROM memory_notices WHERE dedup_until_ms<=?
             ORDER BY dedup_until_ms LIMIT 512)""", (now,))

    def _check_rate(self, device, now, daily_max):
        # Both operation kinds consume the same authenticated admission budget.
        for interval, maximum in ((60_000, 20), (86_400_000, daily_max)):
            messages = self.db.execute("SELECT count(*) FROM messages WHERE kind='submit' AND sender=? AND submitted_utc_ms>?",
                                       (device, now - interval)).fetchone()[0]
            notices = self.db.execute("SELECT count(*) FROM memory_notices WHERE recipient=? AND created_utc_ms>?",
                                      (device, now - interval)).fetchone()[0]
            if messages + notices >= maximum:
                raise StoreError("rate-limited", True)

    @staticmethod
    def _record(row, content=False):
        result = {key: row[key] for key in (
            "message_id", "sender", "recipient", "sender_extension", "recipient_extension",
            "op_id", "state", "submitted_utc_ms", "expires_utc_ms", "attempt_id",
            "attempts", "uncertain_count", "rp_cause", "kind")}
        result["sequence"] = row["seq"]
        if content:
            if row["kind"] == "status-report":
                result.update(sms_reports.record(row))
            else:
                result["tpdu_base64"] = base64.b64encode(row["tpdu"]).decode("ascii")
        return result

    def submit(self, *, sender, recipient, sender_extension, recipient_extension,
               op_id, tpdu, validity_ms=None, daily_max=1000):
        sender = _text(sender, IDENTITY)
        if recipient is not None:
            recipient = _text(recipient, IDENTITY)
        sender_extension = _text(sender_extension, EXTENSION)
        recipient_extension = _text(recipient_extension, EXTENSION)
        op_id = _text(op_id, OP_ID)
        if not isinstance(tpdu, bytes) or not 1 <= len(tpdu) <= 320:
            raise StoreError("protocol-error")
        try:
            report = sms_reports.request(tpdu)
        except ValueError as error:
            raise StoreError("protocol-error") from error
        ttl = TTL_MS if validity_ms is None else min(TTL_MS, _integer(validity_ms, 1, 2**63 - 1))
        daily_max = _integer(daily_max, 1, 1000)
        identity = hashlib.sha256(sender_extension.encode() + b"\0" +
                                  recipient_extension.encode() + b"\0" + tpdu).hexdigest()
        result = None
        with self._transaction() as now:
            if self.db.execute("SELECT 1 FROM memory_notices WHERE recipient=? AND op_id=?",
                               (sender, op_id)).fetchone():
                raise StoreError("protocol-error")
            known = self.db.execute("SELECT * FROM messages WHERE sender=? AND op_id=?", (sender, op_id)).fetchone()
            if known is not None:
                if known["kind"] != "submit" or known["content_sha256"] != identity:
                    raise StoreError("protocol-error")
                result = self._record(known)
            else:
                if recipient is None:
                    raise StoreError("unavailable")
                self._check_rate(sender, now, daily_max)
                if not sms_reports.capacity(self.db, sender, recipient, report is not None):
                    raise StoreError("temporary-failure", True)
                mid = secrets.token_hex(16)
                self.db.execute("""INSERT INTO messages(message_id,sender,recipient,sender_extension,
                    recipient_extension,op_id,content_sha256,tpdu,state,submitted_utc_ms,
                    expires_utc_ms,updated_utc_ms,dedup_until_ms)
                    VALUES(?,?,?,?,?,?,?,?,'waiting',?,?,?,?)""",
                    (mid, sender, recipient, sender_extension, recipient_extension, op_id, identity,
                     tpdu, now, now + ttl, now, now + DEDUP_MS))
                result = self._record(self.db.execute("SELECT * FROM messages WHERE message_id=?", (mid,)).fetchone())
                if report is not None:
                    self.db.execute("UPDATE messages SET report_ref=?,report_address=? WHERE message_id=?",
                                    (*report, mid))
                    sms_reports.reserve(self.db, self.db.execute("SELECT * FROM messages WHERE message_id=?", (mid,)).fetchone())
        # Exiting the transaction performs the durable COMMIT before returning.
        return result

    def memory_available(self, *, recipient, op_id, daily_max=1000):
        """Commit a decoded RP-SMMA notice before allowing its RP response.

        The authenticated recipient is supplied by the relay, never selected by
        a client payload. This operation permits another delivery attempt; it
        cannot acknowledge an SMS or change its original validity.
        """
        recipient, op_id = _text(recipient, IDENTITY), _text(op_id, OP_ID)
        daily_max = _integer(daily_max, 1, 1000)
        with self._transaction() as now:
            if self.db.execute("SELECT 1 FROM messages WHERE sender=? AND op_id=?",
                               (recipient, op_id)).fetchone():
                raise StoreError("protocol-error")
            known = self.db.execute("SELECT 1 FROM memory_notices WHERE recipient=? AND op_id=?",
                                    (recipient, op_id)).fetchone()
            if known is None:
                self._check_rate(recipient, now, daily_max)
                self.db.execute("""INSERT INTO memory_notices(recipient,op_id,created_utc_ms,dedup_until_ms)
                    VALUES(?,?,?,?)""", (recipient, op_id, now, now + DEDUP_MS))
                # Deduplicate BEFORE changing gates. A retransmitted old notice
                # must not undo the backoff of a later memory-full attempt.
                self.db.execute("""UPDATE messages SET next_attempt_ms=?,updated_utc_ms=?
                    WHERE recipient=? AND state='waiting' AND attempt_outcome='failed'
                    AND rp_cause=22""", (now, now, recipient))
        return {"recipient": recipient, "op_id": op_id, "state": "accepted"}

    def fetch(self, *, recipient, lease_owner, cursor=0):
        recipient, lease_owner = _text(recipient, IDENTITY), _text(lease_owner, OP_ID)
        _integer(cursor, 0, 2**63 - 1)
        result = None
        with self._transaction() as now:
            # An advanced cursor cannot strand an unacknowledged earlier record.
            # Serialize delivery per recipient; durable acknowledgement advances it.
            row = self.db.execute("""SELECT * FROM messages WHERE recipient=?
                AND state IN ('waiting','delivering') ORDER BY seq LIMIT 1""", (recipient,)).fetchone()
            if row is not None and row["next_attempt_ms"] <= now:
                if (row["state"] != "delivering" or row["lease_owner"] != lease_owner or
                        row["lease_until_ms"] <= now):
                    self.db.execute("""UPDATE messages SET state='delivering',attempt_id=?,attempt_outcome='',
                        lease_owner=?,lease_until_ms=?,attempts=attempts+1,updated_utc_ms=? WHERE seq=?""",
                        (secrets.token_hex(16), lease_owner, min(now + LEASE_MS, row["expires_utc_ms"]), now, row["seq"]))
                    row = self.db.execute("SELECT * FROM messages WHERE seq=?", (row["seq"],)).fetchone()
                result = self._record(row, content=True)
                result["remaining_ms"] = row["expires_utc_ms"] - now
        return result

    def result(self, *, recipient, message_id, attempt_id, outcome, rp_cause=0):
        recipient = _text(recipient, IDENTITY)
        message_id, attempt_id = _text(message_id, OP_ID), _text(attempt_id, OP_ID)
        _integer(rp_cause, 0, 127)
        if outcome not in ("handset-acked", "failed", "deferred", "uncertain"):
            raise StoreError("protocol-error")
        if outcome == "handset-acked" and rp_cause:
            raise StoreError("protocol-error")
        result = None
        with self._transaction() as now:
            row = self.db.execute("SELECT * FROM messages WHERE message_id=? AND recipient=?",
                                  (message_id, recipient)).fetchone()
            if row is None:
                raise StoreError("unavailable")
            if row["attempt_id"] != attempt_id:
                raise StoreError("stale-generation")
            late_ack = (outcome == "handset-acked" and row["attempt_outcome"] in ("", "uncertain") and
                        (row["state"] in ("delivering", "expired", "uncertain") or
                         (row["state"] == "waiting" and row["attempt_outcome"] == "uncertain")))
            if row["attempt_outcome"] == outcome:
                if row["rp_cause"] != rp_cause:
                    raise StoreError("protocol-error")
                pass  # Durable result retry, including DEFER/uncertainty.
            elif row["state"] == "expired" and outcome != "handset-acked":
                # Keep a late negative fact without restarting an expired
                # delivery or permitting a contradictory later positive.
                if row["attempt_outcome"] not in ("", "uncertain"):
                    raise StoreError("protocol-error")
                self.db.execute("""UPDATE messages SET attempt_outcome=?,rp_cause=?,updated_utc_ms=?
                    WHERE seq=?""", (outcome, rp_cause, now, row["seq"]))
                row = self.db.execute("SELECT * FROM messages WHERE seq=?", (row["seq"],)).fetchone()
            elif row["state"] in TERMINAL and not late_ack:
                raise StoreError("protocol-error")
            else:
                if row["state"] not in ("delivering", "expired") and not late_ack:
                    raise StoreError("protocol-error")
                uncertain = row["uncertain_count"] + (outcome == "uncertain")
                memory_full = memory_full_failure(outcome, rp_cause)
                state = "waiting" if (outcome == "deferred" or memory_full or
                                      (outcome == "uncertain" and uncertain <= 1)) else outcome
                delay = MEMORY_FULL_RETRY_MS if memory_full else RETRY_MS
                self.db.execute("""UPDATE messages SET state=?,tpdu=CASE WHEN ?='waiting' THEN tpdu ELSE NULL END,
                    updated_utc_ms=?,next_attempt_ms=?,uncertain_count=?,rp_cause=?,attempt_outcome=? WHERE seq=?""",
                    (state, state, now, now + delay if state == "waiting" else 0,
                     uncertain, rp_cause, outcome, row["seq"]))
                row = self.db.execute("SELECT * FROM messages WHERE seq=?", (row["seq"],)).fetchone()
            sms_reports.settle(self.db, row, now, TTL_MS, DEDUP_MS)
            result = self._record(row)
        return result

    def query(self, *, sender, op_id):
        sender, op_id = _text(sender, IDENTITY), _text(op_id, OP_ID)
        result = None
        with self._transaction():
            row = self.db.execute("SELECT * FROM messages WHERE kind='submit' AND sender=? AND op_id=?", (sender, op_id)).fetchone()
            if row is not None:
                result = self._record(row)
        return result

    def maintain(self):
        with self._transaction():
            pending = self.db.execute("SELECT count(*) FROM messages WHERE state IN ('waiting','delivering')").fetchone()[0]
        return {"pending": pending}
