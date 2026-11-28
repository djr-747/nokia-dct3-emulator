"""Requested SMSC reports: durable facts, bounded capacity and no recursion."""
import base64
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from gsm_link_sms_store import DEDUP_MS, RETRY_MS, TTL_MS, SmsStore, StoreError
from gsm_link_sms_reports import reservations


class ReportTests(unittest.TestCase):
    def setUp(self):
        self.work = tempfile.TemporaryDirectory()
        self.path = Path(self.work.name) / "sms.sqlite"
        self.now = 1795500000000
        self.store = SmsStore(self.path, clock=lambda: self.now)
        self.serial = 0

    def tearDown(self):
        self.store.close()
        self.work.cleanup()

    def submit(self, requested=True, **changes):
        self.serial += 1
        args = dict(sender="device-a", recipient="device-b", sender_extension="700001",
                    recipient_extension="12345", op_id=f"{self.serial:032x}",
                    tpdu=bytes([0x21 if requested else 1, 0x5a, 5, 0x91, 0x21, 0x43, 0xf5,
                                0, 0, 1, 0x41]))
        args.update(changes)
        return self.store.submit(**args)

    def fetch(self, who="device-b"):
        return self.store.fetch(recipient=who, lease_owner="a" * 32)

    def result(self, claim, outcome="handset-acked", cause=0):
        return self.store.result(recipient=claim["recipient"], message_id=claim["message_id"],
                                 attempt_id=claim["attempt_id"], outcome=outcome, rp_cause=cause)

    def restart(self):
        self.store.close()
        self.store = SmsStore(self.path, clock=lambda: self.now)

    def test_positive_report_requires_real_recipient_fact_and_has_its_own_receipt(self):
        original = self.submit()
        self.assertEqual(reservations(self.store.db), 2)
        self.assertIsNone(self.fetch("device-a"))
        delivery = self.fetch()
        self.assertIsNone(self.fetch("device-a"))  # Delivery admission is not a receipt.
        self.now += 1234
        self.result(delivery)
        self.assertEqual(reservations(self.store.db), 0)
        self.restart()
        report = self.fetch("device-a")
        self.assertEqual((report["kind"], report["state"], report["report_status"], report["report_ref"]),
                         ("status-report", "delivering", 0, 0x5a))
        self.assertEqual(base64.b64decode(report["report_address_base64"]), b"\x05\x91\x21\x43\xf5")
        self.assertEqual((report["report_submitted_ms"], report["report_discharge_ms"]),
                         (original["submitted_utc_ms"], self.now))
        self.assertNotIn("tpdu_base64", report)  # Report metadata, no retained user text.
        self.assertEqual(self.store.db.execute("SELECT tpdu FROM messages WHERE kind='submit'").fetchone()[0], None)
        self.result(delivery)  # Duplicate original receipt cannot create another report.
        self.assertEqual(self.fetch("device-a")["message_id"], report["message_id"])
        self.assertEqual(self.result(report)["state"], "handset-acked")
        self.restart()
        self.assertIsNone(self.fetch("device-a"))
        self.assertEqual(self.store.db.execute("SELECT count(*) FROM messages").fetchone()[0], 2)
        self.assertEqual(self.store.db.execute("SELECT count(*) FROM report_slots").fetchone()[0], 1)

    def test_unrequested_and_nonterminal_outcomes_do_not_make_reports(self):
        self.submit(False); first = self.fetch(); self.result(first)
        self.assertIsNone(self.fetch("device-a"))
        self.submit(); first = self.fetch()
        self.result(first, "failed", 22)
        self.assertIsNone(self.fetch("device-a"))
        self.store.memory_available(recipient="device-b", op_id="e" * 32)
        second = self.fetch(); self.result(second, "deferred")
        self.assertIsNone(self.fetch("device-a"))
        self.now += RETRY_MS
        third = self.fetch(); self.result(third, "uncertain")
        self.assertIsNone(self.fetch("device-a"))
        self.assertEqual(reservations(self.store.db), 2)

    def test_terminal_error_and_original_expiry_are_stable_report_facts(self):
        original = self.submit(validity_ms=1000)
        self.now += 1001
        self.store.maintain()
        report = self.fetch("device-a")
        self.assertEqual((report["report_status"], report["report_discharge_ms"], report["remaining_ms"]),
                         (0x46, original["expires_utc_ms"], TTL_MS))
        self.assertEqual(reservations(self.store.db), 0)
        self.result(report)
        self.submit(); claim = self.fetch(); self.result(claim, "failed", 95)
        report = self.fetch("device-a")
        self.assertEqual(report["report_status"], 0x40)
        self.assertEqual(reservations(self.store.db), 0)

    def test_late_ack_adds_a_new_immutable_report_after_expiry(self):
        original = self.submit(validity_ms=1000); delivery = self.fetch()
        self.now += 1000; self.store.maintain()
        expired = self.fetch("device-a")
        self.assertEqual(expired["report_status"], 0x46)
        self.assertEqual(reservations(self.store.db), 1)
        self.now += 5000; self.result(delivery)
        self.assertEqual(self.fetch("device-a"), dict(expired, remaining_ms=expired["remaining_ms"] - 5000))
        self.result(expired)
        positive = self.fetch("device-a")
        self.assertNotEqual(positive["message_id"], expired["message_id"])
        self.assertEqual((positive["report_status"], positive["report_submitted_ms"]), (0, original["submitted_utc_ms"]))
        self.assertEqual(reservations(self.store.db), 0)

    def test_late_negative_is_retained_and_prevents_a_contradictory_ack(self):
        self.submit(validity_ms=1000); delivery = self.fetch()
        self.now += 1000
        self.assertEqual(self.result(delivery, "failed", 22)["state"], "expired")
        self.assertEqual(reservations(self.store.db), 0)
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.result(delivery)
        for changed in ("uncertain", "deferred"):
            with self.assertRaisesRegex(StoreError, "protocol-error"):
                self.result(delivery, changed)
        self.assertEqual(self.fetch("device-a")["report_status"], 0x46)

    def test_bounded_ambiguity_and_late_positive_are_separate_reports(self):
        self.submit(); first = self.fetch(); self.result(first, "uncertain")
        self.now += RETRY_MS; second = self.fetch(); self.result(second, "uncertain")
        uncertain = self.fetch("device-a")
        self.assertEqual(uncertain["report_status"], 1)
        self.result(uncertain)
        self.result(second)
        self.assertEqual(self.fetch("device-a")["report_status"], 0)

    def test_commit_failure_cannot_settle_receipt_without_its_report(self):
        self.submit(); delivery = self.fetch()
        self.store.db.execute("CREATE TRIGGER no_report BEFORE INSERT ON messages "
                              "WHEN NEW.kind='status-report' BEGIN SELECT RAISE(ABORT,'full'); END")
        with self.assertRaisesRegex(StoreError, "temporary-failure"):
            self.result(delivery)
        self.assertEqual(self.fetch()["state"], "delivering")
        self.assertEqual(reservations(self.store.db), 2)
        self.assertIsNone(self.fetch("device-a"))
        self.store.db.execute("DROP TRIGGER no_report")
        self.result(delivery)
        self.assertEqual(self.fetch("device-a")["report_status"], 0)

    def test_sender_operation_namespace_and_report_delivery_retry_do_not_recurse(self):
        original = self.submit(); self.result(self.fetch()); report = self.fetch("device-a")
        operation = self.store.db.execute("SELECT op_id FROM messages WHERE kind='status-report'").fetchone()[0]
        self.assertIsNone(self.store.query(sender="device-a", op_id=operation))
        with self.assertRaisesRegex(StoreError, "protocol-error"):
            self.submit(op_id=operation)
        self.assertEqual(self.store.query(sender="device-a", op_id=original["op_id"])["kind"], "submit")
        self.result(report, "deferred")
        self.now += RETRY_MS; self.restart(); again = self.fetch("device-a")
        self.assertEqual(again["message_id"], report["message_id"])
        self.assertNotEqual(again["attempt_id"], report["attempt_id"])
        self.assertEqual(again["report_discharge_ms"], report["report_discharge_ms"])
        with self.assertRaisesRegex(StoreError, "stale-generation"):
            self.result(report)
        self.result(again)
        self.assertEqual(self.store.db.execute("SELECT count(*) FROM messages").fetchone()[0], 2)

    def test_report_reservations_bound_admission(self):
        for index in range(33):
            if index and index % 19 == 0:
                self.now += 60001
            self.submit(recipient="device-a", recipient_extension="700001")
        # 33 ordinary self messages + 66 reserved reports = 99 of 100 slots.
        with self.assertRaisesRegex(StoreError, "temporary-failure"):
            self.submit(recipient="device-a", recipient_extension="700001")
        self.assertEqual(self.submit(False, recipient="device-a", recipient_extension="700001")["state"], "waiting")
        first = self.fetch("device-a"); self.result(first)
        second = self.fetch("device-a"); self.result(second)
        self.now += 60001
        self.assertEqual(self.submit(recipient="device-a", recipient_extension="700001")["state"], "waiting")

    def test_internal_reports_do_not_consume_authenticated_submission_rate(self):
        for _ in range(19):
            self.submit()
        self.result(self.fetch())  # Report20 is internal, not a twentieth user submission.
        self.restart()
        self.assertEqual(self.submit()["state"], "waiting")
        with self.assertRaisesRegex(StoreError, "rate-limited"):
            self.submit()

    def test_version_two_migration_preserves_message_and_notice_facts(self):
        original = self.submit(False); delivery = self.fetch(); self.result(delivery, "failed", 22)
        self.store.memory_available(recipient="device-b", op_id="e" * 32)
        second = self.fetch(); self.result(second, "failed", 22)
        self.store.db.execute("DROP TABLE report_slots")
        for column in ("kind", "report_ref", "report_address", "report_status", "report_submitted_ms",
                       "report_discharge_ms", "report_origin"):
            self.store.db.execute("ALTER TABLE messages DROP COLUMN " + column)
        self.store.db.execute("PRAGMA user_version=2")
        self.restart()
        self.assertEqual(self.store.db.execute("PRAGMA user_version").fetchone()[0], 3)
        self.assertEqual(self.store.query(sender="device-a", op_id=original["op_id"])["state"], "waiting")
        self.store.memory_available(recipient="device-b", op_id="e" * 32)
        self.assertIsNone(self.fetch())  # Old notice still cannot reopen a later RP22.
        self.assertEqual(reservations(self.store.db), 0)


if __name__ == "__main__":
    unittest.main()
