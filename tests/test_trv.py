import importlib.util
from pathlib import Path
import sys
import unittest

spec = importlib.util.spec_from_file_location("trv", Path(__file__).resolve().parents[1] / "trv.py")
trv = importlib.util.module_from_spec(spec)
sys.modules["trv"] = trv
spec.loader.exec_module(trv)


class TrvTests(unittest.TestCase):
    def test_a_matched_pair_holds_the_valve_whatever_the_trv_wants(self):
        valve = trv.Trv(on=True, target=20, opening=17, closing=83)
        self.assertEqual([valve.position(t) for t in (18, 19.9, 20, 22)], [17, 17, 17, 17])

    def test_an_opening_degree_alone_only_applies_while_calling_for_heat(self):
        valve = trv.Trv(on=True, target=20, opening=40)
        self.assertEqual([valve.position(t) for t in (19, 19.9, 20, 19.9, 19.8)], [40, 40, 0, 0, 40])

    def test_off_uses_the_closing_degree(self):
        self.assertEqual(trv.Trv(on=False, target=20, opening=40, closing=100).position(10), 0)
        self.assertEqual(trv.Trv(on=False, target=20, opening=100, closing=0).position(10), 100)


if __name__ == "__main__":
    unittest.main()
