"""Offline checks of the X1 bibliography, page anchors and comparison matrix."""
import csv
from datetime import date
from pathlib import Path
import re
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import delivery
import literature


class LiteratureTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with literature.SOURCES.open(encoding="utf-8", newline="") as stream:
            cls.rows = list(csv.DictReader(stream))
        cls.report = literature.REPORT.read_text(encoding="utf-8")

    def test_coverage(self):
        # Independent of CSV ordering. Page counts refer to these editions.
        editions = {
            "SE(2) NavMesh": ("2607.01454v1", 20),
            "dRVG": ("2609.31412v1", 8),
            "DGT-Map": ("2609.30461v2", 8),
            "SPARTA": ("dong25a.pdf", 18),
            "SPARS2": ("spars2.pdf", 6),
            "Bridge Test": ("icra03.pdf", 7),
            "FAR Planner": ("2110.09460v3", 8),
            "GBPlanner": ("333916528_", 8),
        }
        literature.validate(self.rows)
        self.assertCountEqual([row["work"] for row in self.rows], editions.keys())
        matrix = [line.split("|")[1:-1] for line in self.report.splitlines() if line.startswith("| ")]
        self.assertEqual([cell.strip() for cell in matrix[0]],
                         ["工作", "转向", "代价", "运动学", "单任务", "在线更新"])
        self.assertCountEqual([cells[0].strip() for cells in matrix[1:]], editions.keys())
        for cells in matrix[1:]:
            self.assertEqual(len(cells), 6)
            self.assertTrue(all(cell.strip() for cell in cells))
        for row in self.rows:
            with self.subTest(work=row["work"]):
                token, length = editions[row["work"]]
                self.assertIn(token, row["pdf_url"])
                self.assertEqual(int(row["pdf_pages"]), length)
                self.assertGreaterEqual(date.fromisoformat(row["checked_on"]).year, int(row["year"]))
                self.assertIn(row["checked_on"], self.report)
                self.assertIn(row["nav_goal_rev"], self.report)
                if row["work"] == "GBPlanner":
                    self.assertEqual(row["pdf_sha256"], "未取得原始字节")
                else:
                    self.assertRegex(row["pdf_sha256"], r"^[0-9a-f]{64}$")
                if not row["code_status"].startswith("未核实"):
                    self.assertRegex(row["code_url"], r"/(tree|blob)/[a-f0-9]{40}(/|$)")

    def test_traceability(self):
        self.assertEqual(literature.render(self.report, self.rows), self.report)
        delivery.links(literature.REPORT, self.report)
        changed = re.sub(r"#page=\d+", "#page=0", self.report, count=1)
        self.assertNotEqual(literature.render(changed, self.rows), changed)

    def test_bad_sources(self):
        for name, value in [
            ("work", self.rows[1]["work"]), ("record_url", self.rows[1]["record_url"]),
            ("pdf_url", self.rows[1]["pdf_url"]), ("pdf_url", "https://"),
            ("evidence_at", ""), ("limit_at", "0 图1"), ("limit_at", "3–2 §III"),
            ("evidence_at", "1 图1 / 2–21 §IV"), ("evidence_at", "4"),
            ("evidence_at", "1 不详"), ("limit_at", "3 §"), ("limitation", " "), ("hypothesis", ""),
        ]:
            with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                literature.validate([dict(self.rows[0], **{name: value}), *self.rows[1:]])
        with self.assertRaises(ValueError):
            literature.validate(self.rows[:-1])


if __name__ == "__main__":
    unittest.main()
