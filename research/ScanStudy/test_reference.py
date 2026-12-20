import csv
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
import reference


class Reference(unittest.TestCase):
    def setUp(self):
        with (ROOT / "examples/synthetic-reference.csv").open(
            encoding="utf-8", newline=""
        ) as f:
            self.rows = list(csv.DictReader(f))

    def test_results(self):
        r = reference.summarize(self.rows)
        self.assertEqual(
            (
                r["windows"],
                r["paired_hits"],
                r["assessable_target_windows"],
                r["assessable_empty_controls"],
            ),
            (7, 2, 3, 2),
        )
        self.assertEqual(r["counts"]["missed"], 1)
        self.assertEqual(r["counts"]["false_positive"], 1)
        self.assertAlmostEqual(r["mean_absolute_range_error_m"], 0.045)
        self.assertAlmostEqual(r["mean_absolute_bearing_error_deg"], 1.5)

    def test_no_pairs(self):
        r = reference.summarize(self.rows[2:])
        self.assertIsNone(r["mean_absolute_range_error_m"])
        self.assertEqual(r["counts"]["outside_plane"], 1)
        self.assertEqual(r["counts"]["unresolved"], 1)

    def test_duplicate_or_mixed(self):
        for key, value in (
            ("view_id", "A0"),
            ("evidence_id", "W0"),
            ("setup_id", "B"),
            ("source", "field"),
            ("platform", "ugv_proxy"),
            ("meas_range_m", "nan"),
            ("permission_id", ""),
        ):
            with self.subTest(key=key), self.assertRaises(ValueError):
                reference.summarize([self.rows[0], {**self.rows[1], key: value}])

    def test_identifier_and_permission_checks(self):
        for key, value in (
            ("view_id", "A0 "),
            ("evidence_id", " W0"),
            ("permission_id", "unrelated"),
        ):
            with self.subTest(key=key), self.assertRaises(ValueError):
                reference.summarize([self.rows[0], {**self.rows[1], key: value}])

    def test_invalid_optional_reference_on_miss(self):
        for field, value in (
            ("ref_range_m", "-5"),
            ("ref_bearing_deg", "nan"),
            ("ref_bearing_deg", "181"),
        ):
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                reference.summarize([{**self.rows[2], field: value}])
        with self.assertRaisesRegex(ValueError, "Matched hits"):
            reference.summarize([{**self.rows[0], "ref_range_m": ""}])

    def test_miss_with_zero(self):
        with self.assertRaises(ValueError):
            reference.summarize([{**self.rows[2], "meas_range_m": "0"}])


if __name__ == "__main__":
    unittest.main()
