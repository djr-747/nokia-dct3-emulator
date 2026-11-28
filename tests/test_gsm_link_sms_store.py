#!/usr/bin/env python3
"""Durable SMS acceptance, identity fencing and offline queue regression tests."""
import base64
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from gsm_link_sms_store import DEDUP_MS, LEASE_MS, RETRY_MS, TTL_MS, SmsStore, StoreError


class StoreTests(unittest.TestCase):
    def setUp(self):
        self.work = tempfile.TemporaryDirectory()
        self.path = Path(self.work.name) / "sms.sqlite"
        self.now = 1_795_500_000_000
        self.store = SmsStore(self.path, clock=lambda: self.now)
        self.serial = 0

    def tearDown(self):
        self.store.close()
        self.work.cleanup()

    def submit(self, **changes):
        self.serial += 1
        request = dict(sender="device-a", recipient="device-b", sender_extension="700001",
                       recipient_extension="700002", op_id=f"{self.serial:032x}", tpdu=b"\x01\x05fixture")
        request.update(changes)
        return self.store.submit(**request)

    def fetch(self, **changes):
        request = dict(recipient="device-b", lease_owner="a" * 32)
        request.update(changes)
        return self.store.fetch(**request)

    def result(self, record, outcome="handset-acked", **changes):
        request = dict(recipient="device-b", message_id=record["message_id"],
                       attempt_id=record["attempt_id"], outcome=outcome)
        request.update(changes)
        return self.store.result(**request)

    def restart(self):
        self.store.close()
        self.store = SmsStore(self.path, clock=lambda: self.now)

    def test_offline_three_days_and_reconnect(self):
        accepted = self.submit()
        self.assertEqual(accepted["state"], "waiting")
        self.assertEqual(accepted["expires_utc_ms"] - accepted["submitted_utc_ms"], TTL_MS)
        self.now += TTL_MS - 1000
        self.restart()
        delivered = self.fetch()
        self.assertEqual(delivered["message_id"], accepted["message_id"])
        self.assertEqual(delivered["submitted_utc_ms"], accepted["submitted_utc_ms"])
        self.assertEqual(base64.b64decode(delivered["tpdu_base64"]), b"\x01\x05fixture")
        self.assertEqual(self.result(delivered)["state"], "handset-acked")
        self.restart()
        self.assertIsNone(self.fetch())
        state = self.store.query(sender="device-a", op_id=accepted["op_id"])
        self.assertEqual(state["state"], "handset-acked")
        self.assertIsNone(self.store.db.execute("SELECT tpdu FROM messages").fetchone()[0])

    def test_expiry_and_shorter_validity(self):
        for validity in (None, 300_000, 7 * 86_400_000):
            accepted = self.submit(validity_ms=validity)
            self.assertEqual(accepted["expires_utc_ms"] - self.now,
                             TTL_MS if validity is None else min(validity, TTL_MS))
            self.now = accepted["expires_utc_ms"]
            self.assertIsNone(self.fetch())
            state = self.store.query(sender="device-a", op_id=accepted["op_id"])
            self.assertEqual(state["state"], "expired")
            self.assertIsNone(self.store.db.execute("SELECT tpdu FROM messages WHERE op_id=?",
                                                   (accepted["op_id"],)).fetchone()[0])

    def test_fetch_remaining_budget_decreases_on_the_same_leased_attempt(self):
        self.submit(validity_ms=60_000)
        first = self.fetch()
        self.assertEqual(first["remaining_ms"], 60_000)
        self.now += 10_000
        again = self.fetch()
        self.assertEqual(again["attempt_id"], first["attempt_id"])
        self.assertEqual(again["remaining_ms"], 50_000)
        self.now += 49_999
        self.assertEqual(self.fetch()["remaining_ms"], 1)
        self.now += 1
        self.assertIsNone(self.fetch())

    def test_outcome_replay_is_bound_to_the_cause_and_positive_result_is_cause_free(self):
        self.submit(); claim = self.fetch()
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.result(claim, rp_cause=22)
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.result(claim, "failed", rp_cause=128)
        first = self.result(claim, "deferred", rp_cause=22)
        self.assertEqual(self.result(claim, "deferred", rp_cause=22), first)
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.result(claim, "deferred", rp_cause=111)

    def test_shorter_daily_policy_does_not_reject_acceptance_replay(self):
        first = self.submit(daily_max=1)
        self.assertEqual(self.submit(op_id=first["op_id"], daily_max=1)["message_id"], first["message_id"])
        with self.assertRaisesRegex(StoreError, "rate-limited"):
            self.submit(daily_max=1)

    def test_sender_scoped_dedup_full_content_and_original_recipient(self):
        accepted = self.submit(op_id="1" * 32)
        replay = self.submit(op_id="1" * 32, recipient="new-device-same-number")
        self.assertEqual(replay["message_id"], accepted["message_id"])
        self.assertEqual(replay["recipient"], "device-b")
        replay = self.submit(op_id="1" * 32, recipient=None)
        self.assertEqual(replay["message_id"], accepted["message_id"])
        with self.assertRaisesRegex(StoreError, "unavailable"):
            self.submit(recipient=None)
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.submit(op_id="1" * 32, tpdu=b"\x01\x05changed")
        other = self.submit(op_id="1" * 32, sender="device-c", sender_extension="700003")
        self.assertNotEqual(other["message_id"], accepted["message_id"])
        self.assertIsNone(self.store.query(sender="stranger", op_id="1" * 32))

    def test_receiving_identity_is_not_reassignable_by_number_or_slot(self):
        accepted = self.submit()
        self.restart()
        self.assertIsNone(self.fetch(recipient="new-device-same-number"))
        record = self.fetch()
        with self.assertRaisesRegex(StoreError, "unavailable"):
            self.result(record, recipient="new-device-same-number")
        self.assertEqual(record["message_id"], accepted["message_id"])

    def test_cursor_cannot_skip_unacked_record_and_new_session_fences_old_attempt(self):
        first = self.submit()
        second = self.submit()
        claim = self.fetch()
        again = self.fetch(cursor=2**63 - 1)
        self.assertEqual(again["message_id"], first["message_id"])
        self.assertEqual(again["attempt_id"], claim["attempt_id"])
        self.assertEqual(again["attempts"], 1)
        new_session = self.fetch(lease_owner="b" * 32)
        self.assertEqual(new_session["message_id"], first["message_id"])
        self.assertNotEqual(new_session["attempt_id"], claim["attempt_id"])
        with self.assertRaisesRegex(StoreError, "stale-generation"):
            self.result(claim)
        self.result(new_session)
        self.assertEqual(self.fetch()["message_id"], second["message_id"])

    def test_defer_retries_are_idempotent_and_ack_facts_are_separate(self):
        self.submit()
        claim = self.fetch()
        first = self.result(claim, "deferred", rp_cause=22)
        self.assertEqual(first["state"], "waiting")
        self.assertEqual(self.result(claim, "deferred", rp_cause=22), first)
        self.assertIsNone(self.fetch())
        self.now += RETRY_MS
        retry = self.fetch()
        self.assertNotEqual(retry["attempt_id"], claim["attempt_id"])
        result = self.result(retry)
        self.assertEqual(result["state"], "handset-acked")
        self.assertEqual(self.result(retry), result)
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.result(retry, "failed")

    def test_ambiguous_air_delivery_has_only_one_automatic_retry(self):
        self.submit()
        first = self.fetch()
        state = self.result(first, "uncertain")
        self.assertEqual((state["state"], state["uncertain_count"]), ("waiting", 1))
        self.assertEqual(self.result(first, "uncertain"), state)
        self.now += RETRY_MS
        second = self.fetch()
        state = self.result(second, "uncertain")
        self.assertEqual((state["state"], state["uncertain_count"]), ("uncertain", 2))
        self.assertIsNone(self.fetch())

    def test_memory_full_keeps_content_and_order_across_restart(self):
        accepted = self.submit()
        following = self.submit()
        first = self.fetch()
        outcome = self.result(first, "failed", rp_cause=22)
        self.assertEqual(outcome["state"], "waiting")
        deadline = self.store.db.execute("SELECT next_attempt_ms FROM messages WHERE message_id=?",
                                         (first["message_id"],)).fetchone()[0]
        self.assertGreaterEqual(deadline - self.now, 60_000)
        self.assertEqual(self.result(first, "failed", rp_cause=22), outcome)
        self.assertEqual(self.store.db.execute("SELECT tpdu FROM messages WHERE message_id=?",
                                              (first["message_id"],)).fetchone()[0], b"\x01\x05fixture")
        self.restart()
        self.assertIsNone(self.fetch(lease_owner="b" * 32))
        self.now = deadline - 1
        self.assertIsNone(self.fetch())
        self.now += 1
        retry = self.fetch()
        self.assertEqual(retry["message_id"], accepted["message_id"])
        self.assertNotEqual(retry["attempt_id"], first["attempt_id"])
        self.assertEqual(retry["expires_utc_ms"], accepted["expires_utc_ms"])
        self.assertEqual(base64.b64decode(retry["tpdu_base64"]), b"\x01\x05fixture")
        with self.assertRaisesRegex(StoreError, "stale-generation"):
            self.result(first)
        self.assertEqual(self.result(retry)["state"], "handset-acked")
        self.assertEqual(self.fetch()["message_id"], following["message_id"])

    def test_memory_full_expires_at_original_validity_and_does_not_become_delivery(self):
        accepted = self.submit(validity_ms=30_000)
        first = self.fetch()
        self.result(first, "failed", rp_cause=22)
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.result(first)
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.result(first, "failed", rp_cause=95)
        self.now += 30_000
        self.restart()
        self.assertIsNone(self.fetch())
        result = self.store.query(sender="device-a", op_id=accepted["op_id"])
        self.assertEqual((result["state"], result["expires_utc_ms"]),
                         ("expired", accepted["expires_utc_ms"]))
        self.assertIsNone(self.store.db.execute("SELECT tpdu FROM messages").fetchone()[0])

    def test_memory_full_commit_failure_cannot_authorize_retry(self):
        self.submit(); first = self.fetch()
        self.store.db.execute("CREATE TRIGGER no_retry BEFORE UPDATE ON messages "
                              "WHEN NEW.state='waiting' BEGIN SELECT RAISE(ABORT,'full'); END")
        with self.assertRaisesRegex(StoreError, "temporary-failure"):
            self.result(first, "failed", rp_cause=22)
        self.assertEqual(self.fetch()["attempt_id"], first["attempt_id"])
        self.assertEqual(self.store.db.execute("SELECT state,attempt_outcome,tpdu IS NULL FROM messages").fetchone()[:],
                         ("delivering", "", 0))
        self.store.db.execute("DROP TRIGGER no_retry")
        self.assertEqual(self.result(first, "failed", rp_cause=22)["state"], "waiting")

    def test_permanent_rp_failure_stays_terminal(self):
        self.submit(); first = self.fetch()
        self.assertEqual(self.result(first, "failed", rp_cause=95)["state"], "failed")
        self.now += RETRY_MS * 10
        self.assertIsNone(self.fetch())
        self.assertIsNone(self.store.db.execute("SELECT tpdu FROM messages").fetchone()[0])

    def test_memory_notice_unblocks_only_its_recipients_real_memory_full_retry(self):
        accepted = self.submit()
        first = self.fetch()
        self.result(first, "failed", rp_cause=22)
        other = self.submit(recipient="device-c", recipient_extension="700003")
        other_claim = self.fetch(recipient="device-c")
        self.result(other_claim, "failed", recipient="device-c", rp_cause=22)
        self.assertIsNone(self.fetch())
        notice = self.store.memory_available(recipient="device-b", op_id="e" * 32)
        self.assertEqual(notice, {"recipient": "device-b", "op_id": "e" * 32, "state": "accepted"})
        self.restart()
        retry = self.fetch()
        self.assertEqual((retry["message_id"], retry["expires_utc_ms"], retry["state"]),
                         (accepted["message_id"], accepted["expires_utc_ms"], "delivering"))
        self.assertNotEqual(retry["attempt_id"], first["attempt_id"])
        self.assertEqual(base64.b64decode(retry["tpdu_base64"]), b"\x01\x05fixture")
        self.assertIsNone(self.fetch(recipient="device-c"))
        self.assertEqual(self.store.query(sender="device-a", op_id=other["op_id"])["state"], "waiting")
        self.assertEqual(self.result(retry)["state"], "handset-acked")

    def test_memory_notice_replay_cannot_reopen_a_later_memory_full_gate(self):
        self.submit(); first = self.fetch()
        self.result(first, "failed", rp_cause=22)
        notice = self.store.memory_available(recipient="device-b", op_id="e" * 32)
        second = self.fetch()
        self.result(second, "failed", rp_cause=22)
        deadline = self.store.db.execute("SELECT next_attempt_ms FROM messages").fetchone()[0]
        self.now += 1000
        self.restart()
        self.assertEqual(self.store.memory_available(recipient="device-b", op_id="e" * 32), notice)
        self.assertIsNone(self.fetch())
        self.assertEqual(self.store.db.execute("SELECT next_attempt_ms FROM messages").fetchone()[0], deadline)
        self.store.memory_available(recipient="device-b", op_id="f" * 32)
        third = self.fetch()
        self.assertEqual(third["attempts"], 3)
        with self.assertRaisesRegex(StoreError, "stale-generation"):
            self.result(second)

    def test_memory_notice_is_not_delivery_and_cannot_reopen_other_retry_outcomes(self):
        for outcome, cause in (("deferred", 22), ("uncertain", 0), ("failed", 95)):
            with self.subTest(outcome=outcome):
                accepted = self.submit(recipient="device-" + outcome, validity_ms=20_000)
                claim = self.fetch(recipient="device-" + outcome)
                before = self.result(claim, outcome, recipient="device-" + outcome, rp_cause=cause)
                self.store.memory_available(recipient="device-" + outcome, op_id="e" * 32)
                self.assertIsNone(self.fetch(recipient="device-" + outcome))
                self.assertEqual(self.store.query(sender="device-a", op_id=accepted["op_id"]), before)
        expired = self.submit(validity_ms=1000)
        first = self.fetch(); self.result(first, "failed", rp_cause=22)
        self.now += 1000
        self.store.memory_available(recipient="device-b", op_id="f" * 32)
        self.assertIsNone(self.fetch())
        self.assertEqual(self.store.query(sender="device-a", op_id=expired["op_id"])["state"], "expired")

    def test_memory_notice_and_retry_gate_commit_together_before_acceptance(self):
        self.submit(); claim = self.fetch()
        self.result(claim, "failed", rp_cause=22)
        before = self.store.db.execute("SELECT next_attempt_ms FROM messages").fetchone()[0]
        for trigger in (
            "CREATE TRIGGER fail_notice BEFORE INSERT ON memory_notices BEGIN SELECT RAISE(ABORT,'full'); END",
            "CREATE TRIGGER fail_notice BEFORE UPDATE ON messages BEGIN SELECT RAISE(ABORT,'full'); END",
        ):
            self.store.db.execute(trigger)
            with self.assertRaisesRegex(StoreError, "temporary-failure"):
                self.store.memory_available(recipient="device-b", op_id="e" * 32)
            self.assertEqual(self.store.db.execute("SELECT count(*) FROM memory_notices").fetchone()[0], 0)
            self.assertEqual(self.store.db.execute("SELECT next_attempt_ms FROM messages").fetchone()[0], before)
            self.assertIsNone(self.fetch())
            self.store.db.execute("DROP TRIGGER fail_notice")
        self.store.memory_available(recipient="device-b", op_id="e" * 32)
        self.assertNotEqual(self.fetch()["attempt_id"], claim["attempt_id"])

    def test_memory_notice_operation_ids_are_immutable_across_operation_kinds(self):
        submitted = self.submit(sender="device-b", sender_extension="700002")
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.store.memory_available(recipient="device-b", op_id=submitted["op_id"])
        self.store.memory_available(recipient="device-b", op_id="e" * 32)
        self.restart()
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.submit(sender="device-b", sender_extension="700002", op_id="e" * 32)
        # An operation ID is scoped to the authenticated immutable identity.
        self.assertEqual(self.store.memory_available(recipient="device-c", op_id="e" * 32)["state"], "accepted")

    def test_memory_notices_share_admission_quota_and_expire_without_replay_refresh(self):
        self.submit(sender="device-b", sender_extension="700002")
        notice = self.store.memory_available(recipient="device-b", op_id="e" * 32)
        for serial in range(18):
            self.store.memory_available(recipient="device-b", op_id=f"{serial + 100:032x}")
        self.restart()
        self.assertEqual(self.store.memory_available(recipient="device-b", op_id="e" * 32), notice)
        with self.assertRaisesRegex(StoreError, "rate-limited"):
            self.store.memory_available(recipient="device-b", op_id="f" * 32)
        with self.assertRaisesRegex(StoreError, "rate-limited"):
            self.submit(sender="device-b", sender_extension="700002")
        self.now += DEDUP_MS - 1
        self.store.memory_available(recipient="device-b", op_id="e" * 32)
        self.now += 1
        self.store.maintain()
        self.assertEqual(self.store.db.execute("SELECT count(*) FROM memory_notices").fetchone()[0], 0)

    def test_memory_notice_schema_migrates_version_one_without_changing_pending_messages(self):
        accepted = self.submit(); claim = self.fetch()
        self.result(claim, "failed", rp_cause=22)
        before = tuple(self.store.db.execute("SELECT * FROM messages").fetchone())
        self.store.db.execute("DROP TABLE report_slots")
        for column in ("kind", "report_ref", "report_address", "report_status", "report_submitted_ms",
                       "report_discharge_ms", "report_origin"):
            self.store.db.execute("ALTER TABLE messages DROP COLUMN " + column)
        self.store.db.execute("DROP TABLE memory_notices")
        self.store.db.execute("PRAGMA user_version=1")
        self.restart()
        self.assertEqual(self.store.db.execute("PRAGMA user_version").fetchone()[0], 3)
        self.assertEqual(tuple(self.store.db.execute("SELECT * FROM messages").fetchone()), before)
        self.store.memory_available(recipient="device-b", op_id="e" * 32)
        self.assertEqual(self.fetch()["message_id"], accepted["message_id"])
        self.store.db.execute("PRAGMA user_version=4")
        self.store.close()
        with self.assertRaisesRegex(StoreError, "unsupported-storage"):
            SmsStore(self.path, clock=lambda: self.now)

    def test_late_real_ack_resolves_uncertainty_only_for_the_same_attempt(self):
        self.submit(); first = self.fetch()
        self.result(first, "uncertain")
        self.assertEqual(self.result(first)["state"], "handset-acked")
        self.submit(); first = self.fetch()
        self.result(first, "uncertain")
        self.now += RETRY_MS
        second = self.fetch()
        with self.assertRaisesRegex(StoreError, "stale-generation"):
            self.result(first)
        self.result(second, "uncertain")
        self.assertEqual(self.result(second)["state"], "handset-acked")

    def test_lost_reply_after_real_process_exit_replays_committed_acceptance(self):
        self.store.close()
        script = """
import os,sys
sys.path.insert(0, sys.argv[1])
from gsm_link_sms_store import SmsStore
s=SmsStore(sys.argv[2], clock=lambda:1795500000000)
s.submit(sender='device-a',recipient='device-b',sender_extension='700001',
         recipient_extension='700002',op_id='c'*32,tpdu=b'valid fixture')
os._exit(0)
"""
        subprocess.run([sys.executable, "-c", script, str(ROOT / "tools"), str(self.path)],
                       check=True, timeout=10)
        self.store = SmsStore(self.path, clock=lambda: self.now)
        original = self.store.query(sender="device-a", op_id="c" * 32)
        replay = self.submit(op_id="c" * 32, tpdu=b"valid fixture")
        self.assertEqual(original["message_id"], replay["message_id"])
        self.assertEqual(self.store.db.execute("SELECT count(*) FROM messages").fetchone()[0], 1)

    def test_failed_commit_cannot_return_accepted(self):
        self.store.db.execute("CREATE TRIGGER no_space BEFORE INSERT ON messages BEGIN SELECT RAISE(ABORT,'full'); END")
        with self.assertRaisesRegex(StoreError, "temporary-failure"):
            self.submit()
        self.assertEqual(self.store.db.execute("SELECT count(*) FROM messages").fetchone()[0], 0)
        self.store.db.execute("DROP TRIGGER no_space")
        self.assertEqual(self.submit()["state"], "waiting")

    def test_quotas_persist_and_duplicates_do_not_consume_quota(self):
        first = self.submit()
        for _ in range(19):
            self.submit()
        self.restart()
        self.assertEqual(self.submit(op_id=first["op_id"])["message_id"], first["message_id"])
        with self.assertRaisesRegex(StoreError, "rate-limited"):
            self.submit()
        self.now += 60_001
        self.assertEqual(self.submit()["state"], "waiting")

    def test_lease_timeout_and_late_positive_air_acknowledgement(self):
        accepted = self.submit(validity_ms=LEASE_MS + 1000)
        first = self.fetch()
        self.now += LEASE_MS
        second = self.fetch()
        self.assertNotEqual(second["attempt_id"], first["attempt_id"])
        self.now = accepted["expires_utc_ms"] + 1
        # The radio attempt began before expiry. A real positive RP-ACK can
        # arrive late; preserve that fact without starting another delivery.
        self.assertEqual(self.result(second)["state"], "handset-acked")
        self.assertIsNone(self.fetch())

    def test_storage_permissions_exclusive_owner_and_clock_rollback(self):
        self.assertEqual(self.store.db.execute("PRAGMA journal_mode").fetchone()[0], "wal")
        self.assertEqual(self.store.db.execute("PRAGMA synchronous").fetchone()[0], 2)
        self.submit()
        for path in self.path.parent.iterdir():
            self.assertEqual(path.stat().st_mode & 0o077, 0)
        with self.assertRaisesRegex(StoreError, "storage-in-use"):
            SmsStore(self.path)
        self.now -= 10_000
        with self.assertRaisesRegex(StoreError, "clock-discontinuity"):
            self.fetch()
        self.store.close()
        with self.assertRaisesRegex(StoreError, "clock-discontinuity"):
            SmsStore(self.path, clock=lambda: self.now)

    def test_seven_day_tombstone_and_no_read_or_cp_ack_shortcut(self):
        accepted = self.submit()
        claim = self.fetch()
        for invalid in ("read", "cp-acked", "accepted", "connected"):
            with self.assertRaisesRegex(StoreError, "protocol-error"):
                self.result(claim, invalid)
        self.result(claim)
        self.now += DEDUP_MS - 1
        self.restart()
        self.assertIsNotNone(self.store.query(sender="device-a", op_id=accepted["op_id"]))
        self.now += 1
        self.store.maintain()
        self.assertIsNone(self.store.query(sender="device-a", op_id=accepted["op_id"]))


if __name__ == "__main__":
    unittest.main()
