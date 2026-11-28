"""Durable client SMS facts, outside machine snapshots and emulator threads."""
from __future__ import annotations

from contextlib import contextmanager
import base64
import hashlib
import os
from pathlib import Path
import secrets
import sqlite3
import time

from gsm_link_sms_store import (
    DEDUP_MS, IDENTITY, OP_ID, StoreError, _integer, _text,
    memory_full_failure, private_database,
)


class SmsJournal:
    def __init__(self, path: Path, device_id: str, *, clock=None):
        self.identity = _text(device_id, IDENTITY)
        self.clock = clock or (lambda: time.time_ns() // 1_000_000)
        self.db, self.lock_fd = private_database(path, 0x44334A52)
        try:
            version = self.db.execute("PRAGMA user_version").fetchone()[0]
            if version not in (0, 1, 2, 3):
                raise StoreError("unsupported-storage")
            self.db.executescript("""
                BEGIN IMMEDIATE;
                CREATE TABLE IF NOT EXISTS identity (
                    id INTEGER PRIMARY KEY CHECK(id=1),device_id TEXT NOT NULL,last_utc_ms INTEGER NOT NULL);
                CREATE TABLE IF NOT EXISTS mo (
                    local_id TEXT PRIMARY KEY,op_id TEXT NOT NULL UNIQUE,
                    operation_kind TEXT NOT NULL DEFAULT 'submit'
                      CHECK(operation_kind IN ('submit','memory-available')),
                    content_sha256 TEXT NOT NULL,tpdu BLOB,state TEXT NOT NULL,
                    reason TEXT NOT NULL DEFAULT '',air_complete INTEGER NOT NULL DEFAULT 0,
                    route_closed INTEGER NOT NULL DEFAULT 0,
                    created_ms INTEGER NOT NULL,updated_ms INTEGER NOT NULL);
                CREATE INDEX IF NOT EXISTS mo_pending ON mo(state,created_ms);
                CREATE TABLE IF NOT EXISTS mt (
                    message_id TEXT PRIMARY KEY,attempt_id TEXT NOT NULL,
                    content_sha256 TEXT NOT NULL,tpdu BLOB,phase TEXT NOT NULL,
                    radio_outcome TEXT NOT NULL DEFAULT '',server_state TEXT NOT NULL DEFAULT '',
                    rp_cause INTEGER NOT NULL DEFAULT 0,uncertain_count INTEGER NOT NULL DEFAULT 0,
                    created_ms INTEGER NOT NULL,updated_ms INTEGER NOT NULL);
                CREATE INDEX IF NOT EXISTS mt_pending ON mt(phase,created_ms);
                COMMIT;
            """)
            if version == 1:
                self.db.executescript("""
                    BEGIN IMMEDIATE;
                    ALTER TABLE mo ADD COLUMN route_closed INTEGER NOT NULL DEFAULT 0;
                    PRAGMA user_version=2;
                    COMMIT;
                """)
            if version in (1, 2):
                self.db.executescript("""
                    BEGIN IMMEDIATE;
                    ALTER TABLE mo ADD COLUMN operation_kind TEXT NOT NULL DEFAULT 'submit'
                      CHECK(operation_kind IN ('submit','memory-available'));
                    PRAGMA user_version=3;
                    COMMIT;
                """)
            elif version == 0:
                self.db.execute("PRAGMA user_version=3")
            row = self.db.execute("SELECT * FROM identity WHERE id=1").fetchone()
            if row is not None and row["device_id"] != self.identity:
                raise StoreError("wrong-identity")
            self.last_utc = row["last_utc_ms"] if row else 0
            with self._transaction() as now:
                if row is None:
                    self.db.execute("INSERT INTO identity VALUES(1,?,?)", (self.identity, now))
                # A new process cannot infer whether an unfinished radio
                # exchange reached the handset. Preserve uncertainty explicitly.
                self.db.execute("""UPDATE mt SET phase='outcome-pending',radio_outcome='uncertain',
                    uncertain_count=uncertain_count+1,updated_ms=? WHERE phase='air-started'""", (now,))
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

    @contextmanager
    def _transaction(self):
        now = _integer(self.clock(), 1, 9_000_000_000_000_000)
        if now + 5000 < self.last_utc:
            raise StoreError("clock-discontinuity", True)
        self.last_utc = now = max(now, self.last_utc)
        try:
            self.db.execute("BEGIN IMMEDIATE")
            self.db.execute("""DELETE FROM mo WHERE local_id IN
                (SELECT local_id FROM mo WHERE (air_complete=1 OR route_closed=1)
                 AND state IN ('accepted','rejected','uncertain')
                 AND updated_ms<=? LIMIT 512)""", (now - DEDUP_MS,))
            self.db.execute("""DELETE FROM mt WHERE message_id IN
                (SELECT message_id FROM mt WHERE phase='server-confirmed' AND updated_ms<=? LIMIT 512)""", (now - DEDUP_MS,))
            yield now
            self.db.execute("UPDATE identity SET last_utc_ms=? WHERE id=1", (now,))
            self.db.execute("COMMIT")
        except BaseException as error:
            if self.db.in_transaction:
                self.db.execute("ROLLBACK")
            if isinstance(error, sqlite3.Error):
                raise StoreError("temporary-failure", True) from error
            raise

    @staticmethod
    def _payload(tpdu):
        if not isinstance(tpdu, bytes) or not 1 <= len(tpdu) <= 320:
            raise StoreError("protocol-error")
        return hashlib.sha256(tpdu).hexdigest()

    @staticmethod
    def _mo(row, content=False, *, now=None):
        result = {key: row[key] for key in ("local_id", "op_id", "operation_kind", "state", "reason", "air_complete", "route_closed", "created_ms")}
        if content and row["tpdu"] is not None:
            result["tpdu_base64"] = base64.b64encode(row["tpdu"]).decode("ascii")
        if now is not None:
            result["replay_remaining_ms"] = max(0, row["created_ms"] + DEDUP_MS - now)
        return result

    @staticmethod
    def _mt(row):
        return {key: row[key] for key in ("message_id", "attempt_id", "phase", "radio_outcome",
                                         "server_state", "rp_cause", "uncertain_count")}

    def mo_prepare(self, *, local_id, tpdu, operation_kind="submit"):
        local_id = _text(local_id, OP_ID)
        if operation_kind not in ("submit", "memory-available"):
            raise StoreError("protocol-error")
        digest = self._payload(tpdu)
        if operation_kind == "memory-available" and (len(tpdu) != 2 or tpdu[0] != 6):
            raise StoreError("protocol-error")
        with self._transaction() as now:
            row = self.db.execute("SELECT * FROM mo WHERE local_id=?", (local_id,)).fetchone()
            if row is None:
                if self.db.execute("""SELECT count(*) FROM mo WHERE
                    (state IN ('prepared','uncertain') AND reason!='expired') OR
                    (air_complete=0 AND route_closed=0)""").fetchone()[0] >= 256:
                    raise StoreError("rate-limited", True)
                self.db.execute("""INSERT INTO mo(local_id,op_id,operation_kind,content_sha256,tpdu,state,created_ms,updated_ms)
                    VALUES(?,?,?,?,?,'prepared',?,?)""", (local_id, secrets.token_hex(16), operation_kind, digest, tpdu, now, now))
                row = self.db.execute("SELECT * FROM mo WHERE local_id=?", (local_id,)).fetchone()
            elif row["content_sha256"] != digest or row["operation_kind"] != operation_kind:
                raise StoreError("protocol-error")
            elif row["state"] == "prepared" and row["created_ms"] <= now - DEDUP_MS:
                self.db.execute("UPDATE mo SET state='uncertain',reason='expired',updated_ms=? WHERE local_id=?", (now, local_id))
                row = self.db.execute("SELECT * FROM mo WHERE local_id=?", (local_id,)).fetchone()
            result = self._mo(row, now=now)
        return result

    def mo_result(self, *, op_id, outcome, reason=""):
        op_id = _text(op_id, OP_ID)
        if outcome not in ("accepted", "rejected", "uncertain") or reason not in (
                "", "unavailable", "unsupported", "rate-limited", "temporary-failure", "expired", "protocol-error"):
            raise StoreError("protocol-error")
        with self._transaction() as now:
            row = self.db.execute("SELECT * FROM mo WHERE op_id=?", (op_id,)).fetchone()
            if row is None:
                raise StoreError("unavailable")
            if row["state"] not in ("prepared", "uncertain", outcome):
                raise StoreError("protocol-error")
            self.db.execute("""UPDATE mo SET state=?,reason=?,updated_ms=?,
                tpdu=CASE WHEN ? IN ('accepted','rejected') THEN NULL ELSE tpdu END
                WHERE op_id=?""", (outcome, reason, now, outcome, op_id))
            result = self._mo(self.db.execute("SELECT * FROM mo WHERE op_id=?", (op_id,)).fetchone())
        return result

    def mo_complete(self, *, op_id):
        op_id = _text(op_id, OP_ID)
        with self._transaction() as now:
            row = self.db.execute("SELECT * FROM mo WHERE op_id=?", (op_id,)).fetchone()
            if row is None or row["state"] not in ("accepted", "rejected"):
                raise StoreError("protocol-error")
            self.db.execute("UPDATE mo SET air_complete=1,tpdu=NULL,updated_ms=? WHERE op_id=?", (now, op_id))
            result = self._mo(self.db.execute("SELECT * FROM mo WHERE op_id=?", (op_id,)).fetchone())
        return result

    def mo_close(self, *, local_id):
        """End the local radio route without inventing any RP/air completion.

        A restarted controller reconciles the stable server operation even
        though its former BTS transaction no longer exists.
        """
        local_id = _text(local_id, OP_ID)
        with self._transaction() as now:
            row = self.db.execute("SELECT * FROM mo WHERE local_id=?", (local_id,)).fetchone()
            if row is None:
                raise StoreError("unavailable")
            self.db.execute("UPDATE mo SET route_closed=1,updated_ms=? WHERE local_id=?", (now, local_id))
            result = self._mo(self.db.execute("SELECT * FROM mo WHERE local_id=?", (local_id,)).fetchone())
        return result

    def mo_pending(self, *, after_local_id="", limit=4):
        _integer(limit, 1, 4)
        if after_local_id:
            _text(after_local_id, OP_ID)
        with self._transaction() as now:
            self.db.execute("""UPDATE mo SET state='uncertain',reason='expired',updated_ms=?
                WHERE state='prepared' AND created_ms<=?""", (now, now - DEDUP_MS))
            # Four maximum-sized TPDUs plus metadata fit one 4096-byte reply.
            result = [self._mo(row, content=True, now=now) for row in self.db.execute("""
                SELECT * FROM mo WHERE local_id>? AND air_complete=0 AND
                ((state IN ('prepared','uncertain') AND reason!='expired') OR
                 (state IN ('accepted','rejected') AND route_closed=0))
                ORDER BY local_id LIMIT ?""", (after_local_id, limit))]
        return result

    def mt_prepare(self, *, message_id, attempt_id, tpdu):
        message_id, attempt_id = _text(message_id, OP_ID), _text(attempt_id, OP_ID)
        digest = self._payload(tpdu)
        with self._transaction() as now:
            row = self.db.execute("SELECT * FROM mt WHERE message_id=?", (message_id,)).fetchone()
            if row is None:
                self.db.execute("""INSERT INTO mt(message_id,attempt_id,content_sha256,tpdu,phase,created_ms,updated_ms)
                    VALUES(?,?,?,?,'received',?,?)""", (message_id, attempt_id, digest, tpdu, now, now))
            else:
                if row["content_sha256"] != digest:
                    raise StoreError("protocol-error")
                if row["phase"] == "air-started" and row["attempt_id"] != attempt_id:
                    raise StoreError("stale-generation")
                if row["phase"] == "retry-permitted" and row["attempt_id"] != attempt_id:
                    self.db.execute("""UPDATE mt SET phase='received',radio_outcome='',server_state='',rp_cause=0
                        WHERE message_id=?""", (message_id,))
                elif row["phase"] == "server-confirmed" and row["attempt_id"] != attempt_id:
                    # Preserve the real radio fact, but an old server confirmation
                    # cannot complete a newly issued attempt after server restore.
                    self.db.execute("UPDATE mt SET phase='outcome-pending',server_state='' WHERE message_id=?",
                                    (message_id,))
                self.db.execute("""UPDATE mt SET attempt_id=?,updated_ms=?,
                    tpdu=CASE WHEN phase='received' THEN ? ELSE tpdu END WHERE message_id=?""",
                    (attempt_id, now, tpdu, message_id))
            result = self._mt(self.db.execute("SELECT * FROM mt WHERE message_id=?", (message_id,)).fetchone())
        return result

    def mt_air_start(self, *, message_id, attempt_id):
        message_id, attempt_id = _text(message_id, OP_ID), _text(attempt_id, OP_ID)
        with self._transaction() as now:
            row = self.db.execute("SELECT * FROM mt WHERE message_id=?", (message_id,)).fetchone()
            if row is None or row["attempt_id"] != attempt_id:
                raise StoreError("stale-generation")
            if row["phase"] not in ("received", "air-started") or row["radio_outcome"]:
                raise StoreError("protocol-error")
            self.db.execute("UPDATE mt SET phase='air-started',updated_ms=? WHERE message_id=?", (now, message_id))
            result = self._mt(self.db.execute("SELECT * FROM mt WHERE message_id=?", (message_id,)).fetchone())
        return result

    def mt_result(self, *, message_id, attempt_id, outcome, rp_cause=0):
        message_id, attempt_id = _text(message_id, OP_ID), _text(attempt_id, OP_ID)
        _integer(rp_cause, 0, 127)
        if outcome not in ("handset-acked", "failed", "deferred", "uncertain"):
            raise StoreError("protocol-error")
        if outcome == "handset-acked" and rp_cause:
            raise StoreError("protocol-error")
        with self._transaction() as now:
            row = self.db.execute("SELECT * FROM mt WHERE message_id=?", (message_id,)).fetchone()
            if row is None or row["attempt_id"] != attempt_id:
                raise StoreError("stale-generation")
            if row["radio_outcome"] == outcome:
                if row["rp_cause"] != rp_cause:
                    raise StoreError("protocol-error")
                return self._mt(row)
            late_ack = (outcome == "handset-acked" and row["radio_outcome"] == "uncertain" and
                        row["phase"] in ("retry-permitted", "server-confirmed"))
            if ((row["phase"] not in ("received", "air-started", "outcome-pending") and not late_ack) or
                    (row["radio_outcome"] and row["radio_outcome"] != "uncertain") or
                    ((outcome in ("handset-acked", "uncertain") or memory_full_failure(outcome, rp_cause)) and
                     row["phase"] == "received")):
                raise StoreError("protocol-error")
            self.db.execute("""UPDATE mt SET phase='outcome-pending',radio_outcome=?,server_state='',rp_cause=?,updated_ms=?,
                uncertain_count=uncertain_count+CASE WHEN ?='uncertain' THEN 1 ELSE 0 END
                WHERE message_id=?""", (outcome, rp_cause, now, outcome, message_id))
            result = self._mt(self.db.execute("SELECT * FROM mt WHERE message_id=?", (message_id,)).fetchone())
        return result

    def mt_confirm(self, *, message_id, attempt_id, server_state):
        message_id, attempt_id = _text(message_id, OP_ID), _text(attempt_id, OP_ID)
        if server_state not in ("waiting", "handset-acked", "failed", "expired", "uncertain"):
            raise StoreError("protocol-error")
        with self._transaction() as now:
            row = self.db.execute("SELECT * FROM mt WHERE message_id=?", (message_id,)).fetchone()
            if row is None or row["attempt_id"] != attempt_id:
                raise StoreError("stale-generation")
            if not row["radio_outcome"] or (server_state == "handset-acked" and row["radio_outcome"] != "handset-acked"):
                raise StoreError("protocol-error")
            if (server_state == "waiting" and row["radio_outcome"] not in ("deferred", "uncertain") and
                    not memory_full_failure(row["radio_outcome"], row["rp_cause"])):
                raise StoreError("protocol-error")
            if server_state == "waiting" and row["uncertain_count"] >= 2:
                raise StoreError("protocol-error")
            phase = "retry-permitted" if server_state == "waiting" else "server-confirmed"
            self.db.execute("""UPDATE mt SET phase=?,server_state=?,
                tpdu=CASE WHEN ?='server-confirmed' THEN NULL ELSE tpdu END,
                updated_ms=? WHERE message_id=?""", (phase, server_state, phase, now, message_id))
            result = self._mt(self.db.execute("SELECT * FROM mt WHERE message_id=?", (message_id,)).fetchone())
        return result

    def mt_pending(self, *, after_message_id="", limit=8):
        _integer(limit, 1, 8)
        if after_message_id:
            _text(after_message_id, OP_ID)
        with self._transaction():
            result = [self._mt(row) for row in self.db.execute(
                "SELECT * FROM mt WHERE phase='outcome-pending' AND message_id>? ORDER BY message_id LIMIT ?",
                (after_message_id, limit))]
        return result
