"""The provider's junction approach length uses the planner's prediction horizon: JunctionEvents.PredictionHorizonS
(bridge/map_lane_provider) is the MPPI Config's horizon steps times dt (apps/learn/mppi/planner.py).

Run: py -3 -m unittest tests.python.test_provider_horizon -v   (or pixi run test-python)

검증 수준: 통합 시험  [planner](../../apps/learn/mppi/planner.py)
"""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[2]


class ProviderHorizon(unittest.TestCase):
    def test_matches_mppi_config(self):
        """지도 제공 범위가 MPPI 예측 시간과 일치"""
        planner = (ROOT / "apps/learn/mppi/planner.py").read_text(encoding="utf-8")
        steps = int(re.search(r"^\s+horizon:\s*int\s*=\s*(\d+)", planner, re.M).group(1))
        dt = float(re.search(r"^\s+dt:\s*float\s*=\s*([0-9.]+)", planner, re.M).group(1))
        provider = (ROOT / "bridge/map_lane_provider/JunctionEvents.cs").read_text(encoding="utf-8")
        horizon = float(re.search(r"PredictionHorizonS\s*=\s*([0-9.]+)", provider).group(1))
        self.assertAlmostEqual(horizon, steps * dt, places=6)


if __name__ == "__main__":
    unittest.main()
