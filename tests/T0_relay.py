"""Negative tests for the relay itself. Never change real progress."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import bootstrap as app


class HandoffTest(unittest.TestCase):
    def setUp(self):
        self.cards = app.parse_cards((app.ROOT / "tasks/TASK_BREAKDOWN.md").read_text(encoding="utf-8"))
        self.card = self.cards["T0"]
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.runs = Path(self.tmp.name)
        self.folder = self.runs / "T0"
        self.folder.mkdir()
        self.summary = self.folder / "SUMMARY.md"
        self.summary.write_text(app.summary_template(self.card), encoding="utf-8")
        self.evidence = self.folder / self.card.evidence

    def test_next(self):
        self.assertEqual(app.current(self.cards, set()), "T0")
        self.assertEqual(app.current(self.cards, {"T0"}), "T1")
        self.assertIsNone(app.current(self.cards, set(self.cards)))

    def test_order_and_dependencies(self):
        for done, key in [(set(), "T1"), ({"T0"}, "T0"), ({"T0"}, "X3"), (set(), "T999")]:
            with self.assertRaises(ValueError):
                app.eligible(self.cards, done, key)
        app.eligible(self.cards, {"T0"}, "X1")

    def test_missing_suite(self):
        with self.assertRaises(ValueError):
            app.check_suites(self.cards, {"T0", "T1"}, ["T0_contract", "T1_scenes_backup"])

    def test_empty_or_skipped_tests(self):
        path = self.runs / "suite.xml"
        for case in ["", '<testcase name="x" status="notrun"/>',
                     '<testcase name="x" status="run"><skipped/></testcase>',
                     '<testcase name="x" status="run"><failure/></testcase>']:
            path.write_text("<testsuite>" + case + "</testsuite>", encoding="utf-8")
            with self.assertRaises(ValueError):
                app.tested(path)

    def test_draft_is_not_proof(self):
        for content in ("", "  \n", "some data"):
            self.evidence.write_text(content, encoding="utf-8")
            with self.assertRaises(ValueError):
                app.validate_files(self.card, self.folder)
        self.assertFalse(app.completed(self.cards, self.runs))

    def test_empty_or_malformed_csv(self):
        card = self.cards["T1"]
        self.summary.write_text(app.summary_template(card).replace("<填写实测>", "ok"),
                                encoding="utf-8")
        evidence = self.folder / card.evidence
        for content in ("a,b", "a,b\n1", "a,b\n,", "single"):
            evidence.write_text(content, encoding="utf-8")
            with self.assertRaises(ValueError):
                app.validate_files(card, self.folder)
        evidence.write_text("a,b\n1,2\n", encoding="utf-8")
        app.validate_files(card, self.folder)

    def test_receipt_integrity(self):
        self.summary.write_text(app.summary_template(self.card).replace("<填写实测>", "result"),
                                encoding="utf-8")
        self.evidence.write_bytes(b"1\r\n2\r\n")
        data = {"task": "T0", "passed": True, "tests": [self.card.test],
                "sha256": app.validate_files(self.card, self.folder)}
        (self.folder / "report.json").write_text(json.dumps(data), encoding="utf-8")
        self.evidence.write_bytes(b"1\n2\n")
        self.assertEqual(app.completed(self.cards, self.runs), {"T0"})
        self.evidence.write_bytes(b"changed")
        with self.assertRaises(ValueError):
            app.completed(self.cards, self.runs)


if __name__ == "__main__":
    unittest.main(verbosity=2)
