#!/usr/bin/env python3
"""Client SMS durability and radio/server acknowledgement separation."""
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from gsm_link_sms_journal import SmsJournal
from gsm_link_sms_store import DEDUP_MS, SmsStore, StoreError


class JournalTests(unittest.TestCase):
    def setUp(self):
        self.work = tempfile.TemporaryDirectory()
        self.path = Path(self.work.name) / "client.sqlite"
        self.now = 1_795_500_000_000
        self.journal = SmsJournal(self.path, "device-a", clock=lambda: self.now)
        self.mid, self.aid = "1" * 32, "a" * 32

    def tearDown(self):
        self.journal.close()
        self.work.cleanup()

    def restart(self):
        self.journal.close()
        self.journal = SmsJournal(self.path, "device-a", clock=lambda: self.now)

    def prepare_mt(self, **changes):
        args = dict(message_id=self.mid, attempt_id=self.aid, tpdu=b"raw DELIVER fixture")
        args.update(changes)
        return self.journal.mt_prepare(**args)

    def start_air(self):
        return self.journal.mt_air_start(message_id=self.mid, attempt_id=self.aid)

    def observed(self, outcome="handset-acked"):
        return self.journal.mt_result(message_id=self.mid, attempt_id=self.aid, outcome=outcome)

    def confirm(self, state="handset-acked"):
        return self.journal.mt_confirm(message_id=self.mid, attempt_id=self.aid, server_state=state)

    def test_mo_operation_is_stable_across_restart_and_air_completion_waits_for_result(self):
        prepared = self.journal.mo_prepare(local_id="0" * 32, tpdu=b"SUBMIT")
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.journal.mo_complete(op_id=prepared["op_id"])
        self.restart()
        retry = self.journal.mo_prepare(local_id="0" * 32, tpdu=b"SUBMIT")
        self.assertEqual(prepared, retry)
        self.assertEqual(self.journal.mo_pending()[0]["op_id"], prepared["op_id"])
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.journal.mo_prepare(local_id="0" * 32, tpdu=b"different")
        self.journal.mo_result(op_id=prepared["op_id"], outcome="accepted")
        self.restart()
        pending = self.journal.mo_pending()
        self.assertEqual((pending[0]["op_id"], pending[0]["state"]), (prepared["op_id"], "accepted"))
        self.assertNotIn("tpdu_base64", pending[0])
        finished = self.journal.mo_complete(op_id=prepared["op_id"])
        self.assertEqual(finished["air_complete"], 1)
        self.assertEqual(self.journal.mo_pending(), [])
        self.assertIsNone(self.journal.db.execute("SELECT tpdu FROM mo").fetchone()[0])
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.journal.mo_result(op_id=prepared["op_id"], outcome="rejected")

    def test_old_prepared_submit_cannot_escape_dedup_horizon(self):
        first = self.journal.mo_prepare(local_id="0" * 32, tpdu=b"SUBMIT")
        self.now += DEDUP_MS
        self.assertEqual(self.journal.mo_pending(), [])
        result = self.journal.mo_prepare(local_id="0" * 32, tpdu=b"SUBMIT")
        self.assertEqual((result["op_id"], result["state"], result["reason"]),
                         (first["op_id"], "uncertain", "expired"))

    def test_orphaned_radio_route_closes_without_fabricating_completion(self):
        prepared = self.journal.mo_prepare(local_id="0" * 32, tpdu=b"SUBMIT")
        closed = self.journal.mo_close(local_id=prepared["local_id"])
        self.assertEqual((closed["route_closed"], closed["air_complete"]), (1, 0))
        self.restart()
        self.assertEqual(self.journal.mo_pending()[0]["op_id"], prepared["op_id"])
        self.journal.mo_result(op_id=prepared["op_id"], outcome="uncertain", reason="temporary-failure")
        self.assertEqual(self.journal.mo_pending()[0]["state"], "uncertain")
        self.journal.mo_result(op_id=prepared["op_id"], outcome="accepted")
        self.assertEqual(self.journal.mo_pending(), [])
        row = self.journal.db.execute("SELECT * FROM mo").fetchone()
        self.assertEqual((row["route_closed"], row["air_complete"]), (1, 0))
        self.assertIsNone(row["tpdu"])

    def test_recovery_cursor_covers_every_pending_operation(self):
        ids = [f"{index:032x}" for index in range(11)]
        for local_id in reversed(ids):
            self.journal.mo_prepare(local_id=local_id, tpdu=b"x" * 320)
        found, cursor = [], ""
        while batch := self.journal.mo_pending(after_local_id=cursor):
            found.extend(row["local_id"] for row in batch)
            cursor = batch[-1]["local_id"]
        self.assertEqual(found, ids)
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.journal.mo_pending(after_local_id="bad cursor")

    def test_v1_migration_preserves_operation_and_genuine_radio_fact(self):
        prepared = self.journal.mo_prepare(local_id="0" * 32, tpdu=b"SUBMIT")
        self.prepare_mt(); self.start_air(); self.observed()
        self.journal.db.executescript("ALTER TABLE mo DROP COLUMN operation_kind; "
                                     "ALTER TABLE mo DROP COLUMN route_closed; PRAGMA user_version=1;")
        self.restart()
        self.assertEqual(self.journal.db.execute("PRAGMA user_version").fetchone()[0], 3)
        recovered = self.journal.mo_pending()[0]
        self.assertEqual((recovered["op_id"], recovered["route_closed"]), (prepared["op_id"], 0))
        self.assertEqual(self.journal.mt_pending()[0]["radio_outcome"], "handset-acked")

    def test_memory_notice_kind_payload_and_operation_survive_recovery(self):
        args = dict(local_id="e" * 32, tpdu=b"\x06\xa7", operation_kind="memory-available")
        prepared = self.journal.mo_prepare(**args)
        self.assertEqual(prepared["operation_kind"], "memory-available")
        self.restart()
        self.assertEqual(self.journal.mo_prepare(**args), prepared)
        recovered = self.journal.mo_pending()[0]
        self.assertEqual((recovered["op_id"], recovered["operation_kind"], recovered["tpdu_base64"]),
                         (prepared["op_id"], "memory-available", "Bqc="))
        for changed in (dict(args, operation_kind="submit"), dict(args, tpdu=b"\x06\xa8")):
            with self.assertRaisesRegex(StoreError, "protocol-error"):
                self.journal.mo_prepare(**changed)
        self.journal.mo_result(op_id=prepared["op_id"], outcome="accepted")
        self.restart()
        self.assertEqual(self.journal.mo_pending()[0]["operation_kind"], "memory-available")
        self.assertEqual(self.journal.mo_complete(op_id=prepared["op_id"])["air_complete"], 1)
        self.assertEqual(self.journal.mo_pending(), [])

    def test_memory_notice_rejects_malformed_rpdu_and_unknown_operation_kind(self):
        for payload in (b"\x06", b"\x06\0\0", b"\x07\0", b"\x86\0", b"SUBMIT"):
            with self.assertRaisesRegex(StoreError, "protocol-error"):
                self.journal.mo_prepare(local_id="e" * 32, tpdu=payload, operation_kind="memory-available")
        for kind in (None, True, "private-inbox-empty", ""):
            with self.assertRaisesRegex(StoreError, "protocol-error"):
                self.journal.mo_prepare(local_id="e" * 32, tpdu=b"\x06\0", operation_kind=kind)
        self.assertEqual(self.journal.mo_pending(), [])

    def test_v2_migration_preserves_submit_kind_operation_and_radio_fact(self):
        prepared = self.journal.mo_prepare(local_id="0" * 32, tpdu=b"SUBMIT")
        self.prepare_mt(); self.start_air(); self.observed()
        self.journal.db.executescript("ALTER TABLE mo DROP COLUMN operation_kind; PRAGMA user_version=2;")
        self.restart()
        recovered = self.journal.mo_pending()[0]
        self.assertEqual((recovered["op_id"], recovered["operation_kind"]), (prepared["op_id"], "submit"))
        self.assertEqual(self.journal.mt_pending()[0]["radio_outcome"], "handset-acked")

    def test_positive_radio_outcome_cannot_carry_an_error_cause(self):
        self.prepare_mt(); self.start_air()
        for cause in (22, 128, 255):
            with self.assertRaisesRegex(StoreError, "protocol-error"):
                self.journal.mt_result(message_id=self.mid, attempt_id=self.aid,
                                       outcome="handset-acked", rp_cause=cause)
        self.assertEqual(self.journal.mt_pending(), [])
        negative = self.journal.mt_result(message_id=self.mid, attempt_id=self.aid,
                                          outcome="deferred", rp_cause=22)
        self.assertEqual((negative["radio_outcome"], negative["rp_cause"]), ("deferred", 22))

    def test_receiver_requires_committed_air_start_and_genuine_result_before_confirmation(self):
        self.assertEqual(self.prepare_mt()["phase"], "received")
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.observed()
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.confirm()
        self.assertEqual(self.start_air()["phase"], "air-started")
        self.assertEqual(self.prepare_mt()["phase"], "air-started")
        self.assertEqual(self.journal.mt_pending(), [])
        observed = self.observed()
        self.assertEqual(observed["phase"], "outcome-pending")
        self.assertEqual(self.journal.mt_pending(), [observed])
        self.assertIsNotNone(self.journal.db.execute("SELECT tpdu FROM mt").fetchone()[0])
        confirmed = self.confirm()
        self.assertEqual(confirmed["phase"], "server-confirmed")
        self.assertIsNone(self.journal.db.execute("SELECT tpdu FROM mt").fetchone()[0])

    def test_positive_radio_fact_survives_lost_server_reply_without_second_delivery(self):
        self.prepare_mt(); self.start_air(); self.observed()
        self.restart()
        record = self.prepare_mt(attempt_id="b" * 32)
        self.assertEqual((record["phase"], record["radio_outcome"]), ("outcome-pending", "handset-acked"))
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.journal.mt_air_start(message_id=self.mid, attempt_id="b" * 32)
        self.journal.mt_confirm(message_id=self.mid, attempt_id="b" * 32, server_state="handset-acked")
        self.restart()
        repeated = self.prepare_mt(attempt_id="c" * 32)
        self.assertEqual(repeated["radio_outcome"], "handset-acked")
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.prepare_mt(attempt_id="c" * 32, tpdu=b"changed content same ID")

    def test_crash_during_air_exchange_is_uncertain_and_retry_needs_server_permission(self):
        self.prepare_mt(); self.start_air(); self.restart()
        record = self.prepare_mt()
        self.assertEqual((record["radio_outcome"], record["uncertain_count"]), ("uncertain", 1))
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.start_air()
        self.confirm("waiting")
        self.aid = "b" * 32
        self.assertEqual(self.prepare_mt()["phase"], "received")
        self.start_air(); self.restart()
        self.assertEqual(self.prepare_mt()["uncertain_count"], 2)
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.confirm("waiting")
        self.assertEqual(self.confirm("uncertain")["phase"], "server-confirmed")

    def test_failed_air_start_commit_cannot_authorize_payload(self):
        self.prepare_mt()
        self.journal.db.execute("CREATE TRIGGER full_storage BEFORE UPDATE ON mt BEGIN SELECT RAISE(ABORT,'full'); END")
        with self.assertRaisesRegex(StoreError, "temporary-failure"):
            self.start_air()
        self.journal.db.execute("DROP TRIGGER full_storage")
        self.assertEqual(self.prepare_mt()["phase"], "received")

    def test_memory_full_needs_air_start_and_server_permission_for_a_new_attempt(self):
        self.prepare_mt()
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.journal.mt_result(message_id=self.mid, attempt_id=self.aid,
                                   outcome="failed", rp_cause=22)
        self.start_air()
        self.journal.mt_result(message_id=self.mid, attempt_id=self.aid,
                               outcome="failed", rp_cause=22)
        permitted = self.confirm("waiting")
        self.assertEqual((permitted["phase"], permitted["radio_outcome"], permitted["rp_cause"]),
                         ("retry-permitted", "failed", 22))
        self.restart()
        self.assertEqual(self.prepare_mt()["phase"], "retry-permitted")
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.start_air()
        old_attempt = self.aid
        self.aid = "b" * 32
        retry = self.prepare_mt()
        self.assertEqual((retry["phase"], retry["radio_outcome"], retry["rp_cause"]), ("received", "", 0))
        with self.assertRaisesRegex(StoreError, "stale-generation"):
            self.journal.mt_result(message_id=self.mid, attempt_id=old_attempt, outcome="handset-acked")
        self.start_air(); self.observed(); self.confirm()
        self.assertIsNone(self.journal.db.execute("SELECT tpdu FROM mt").fetchone()[0])

    def test_server_cannot_authorize_retry_of_a_permanent_rp_failure(self):
        self.prepare_mt(); self.start_air()
        self.journal.mt_result(message_id=self.mid, attempt_id=self.aid, outcome="failed", rp_cause=95)
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.confirm("waiting")
        self.assertEqual(self.confirm("failed")["phase"], "server-confirmed")

    def test_late_real_positive_result_can_resolve_crash_uncertainty(self):
        self.prepare_mt(); self.start_air(); self.restart()
        self.assertEqual(self.observed()["radio_outcome"], "handset-acked")
        self.assertEqual(self.confirm()["server_state"], "handset-acked")

    def test_late_positive_fact_survives_prior_uncertainty_confirmation(self):
        self.prepare_mt(); self.start_air(); self.observed("uncertain")
        self.confirm("waiting")
        self.assertEqual(self.observed()["radio_outcome"], "handset-acked")
        self.assertEqual(self.journal.mt_pending()[0]["server_state"], "")
        self.assertEqual(self.confirm()["server_state"], "handset-acked")

    def test_confirmed_radio_fact_needs_new_server_confirmation_after_attempt_change(self):
        self.prepare_mt(); self.start_air(); self.observed(); self.confirm()
        self.assertIsNone(self.journal.db.execute("SELECT tpdu FROM mt").fetchone()[0])
        rebound = self.prepare_mt(attempt_id="b" * 32)
        self.assertEqual((rebound["phase"], rebound["radio_outcome"], rebound["server_state"]),
                         ("outcome-pending", "handset-acked", ""))
        self.restart()
        self.assertEqual(self.journal.mt_pending()[0]["attempt_id"], "b" * 32)

    def test_stale_attempt_cannot_supply_an_outcome(self):
        self.prepare_mt(); self.start_air()
        with self.assertRaisesRegex(StoreError, "stale-generation"):
            self.prepare_mt(attempt_id="b" * 32)
        self.assertEqual(self.journal.db.execute("SELECT attempt_id FROM mt").fetchone()[0], self.aid)
        # A new process records the interrupted exchange as uncertain before
        # it can reconcile a new server attempt. It cannot silently rebind a
        # currently authorized radio exchange to a different attempt.
        self.restart()
        self.prepare_mt(attempt_id="b" * 32)
        with self.assertRaisesRegex(StoreError, "stale-generation"):
            self.observed()

    def test_repeated_outcome_must_retain_the_original_cause(self):
        self.prepare_mt(); self.start_air()
        first = self.journal.mt_result(message_id=self.mid, attempt_id=self.aid,
                                       outcome="deferred", rp_cause=22)
        self.assertEqual(self.journal.mt_result(message_id=self.mid, attempt_id=self.aid,
                                               outcome="deferred", rp_cause=22), first)
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.journal.mt_result(message_id=self.mid, attempt_id=self.aid,
                                   outcome="deferred", rp_cause=111)

    def test_wrong_profile_or_database_kind_is_refused(self):
        self.journal.close()
        with self.assertRaisesRegex(StoreError, "wrong-identity"):
            SmsJournal(self.path, "different-device")
        with self.assertRaisesRegex(StoreError, "unsupported-storage"):
            SmsStore(self.path)

    def test_maximum_recovery_batch_fits_ipc_and_keeps_unreconciled_facts(self):
        from gsm_link_storage_worker import write_record
        import io
        for index in range(8):
            self.journal.mo_prepare(local_id=f"{index:032x}", tpdu=b"x" * 320)
        records = self.journal.mo_pending()
        self.assertEqual(len(records), 4)
        stream = io.BytesIO()
        write_record(stream, dict(v=1, id="1", ok=True, result=records))
        self.now += 2 * DEDUP_MS
        self.journal.mo_pending()
        # Unreconciled outcomes cannot be deleted to make recovery look clean.
        self.assertEqual(self.journal.db.execute("SELECT count(*) FROM mo").fetchone()[0], 8)


if __name__ == "__main__":
    unittest.main()
