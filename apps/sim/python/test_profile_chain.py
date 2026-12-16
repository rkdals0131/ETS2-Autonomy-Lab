"""profile_chain.py's aggregation on hand-made records (expected values worked out by hand).

  py -3 -m unittest -v test_profile_chain      (in apps/sim/python)

검증 수준: 구성요소 시험  [profile_chain](profile_chain.py)
"""
import json
import tempfile
import unittest
from pathlib import Path

import profile_chain as PC


METRICS = {"wall_s": 10.0, "provider_start_ms": 3500.0,
           "cost_ms": {"control_with_acc": 5000.0, "lateral": 3000.0, "lcc_mpc": 2000.0, "junction_turns": 500.0, "acc_mpc": 1000.0,
                       "traffic": 1000.0, "planner": 500.0, "provider": 250.0, "ego_on_graph": 250.0, "logs": 2000.0},
           "phase_ms": {"graph_load": 100.0, "reset": 4000.0, "scene": 1500.0, "policy_first": 800.0, "samples": 300.0},
           "policy": {"calls": 20, "ms": 1200.0, "max_ms": 900.0}}


class Concurrency(unittest.TestCase):
    def test_overlaps(self):
        # (0,10) shares 5..10 with (5,15): 5 s alone + 5 s with two = 15 run-seconds over 10 s.
        """실행 구간이 겹치는 시간에 비례해 평균 동시 실행 수 계산"""
        self.assertEqual(PC.mean_concurrency([(0, 10), (5, 15), (20, 30)]), [1.5, 1.5, 1.0])

    def test_batch_line(self):
        """배치 로그에서 실행 시간과 조건 추출"""
        times = [{"start": 0, "end": 10, "wall_s": 10, "gzip_s": 0.2}, {"start": 5, "end": 15, "wall_s": 10, "gzip_s": 0.2},
                 {"start": 20, "end": 30, "wall_s": 10, "gzip_s": 0.2}]
        self.assertEqual(PC.batch_line(times), "3 runs in 30.0 s wall, run 10.0 s mean (10.0 max), 1.33 running at once on average, gzip 0.6 s")


class Phases(unittest.TestCase):
    def test_new_metrics(self):
        """초기화와 정책 및 제어 시간을 각각 집계"""
        p = {k: v for k, _, _, v in PC.run_phases(METRICS, process_s=15.0)}
        self.assertAlmostEqual(p["lateral_rest"], 0.5)      # 3.0 - 2.0 - 0.5
        self.assertAlmostEqual(p["control_rest"], 1.0)      # 5.0 - 3.0 - 1.0
        self.assertAlmostEqual(p["logs_rest"], 0.5)         # 2.0 - 1.5 (scenes hold the policy calls)
        self.assertAlmostEqual(p["loop_rest"], 1.0)         # 10 - (5 + 1 + 0.5 + 0.25 + 0.25 + 2)
        self.assertAlmostEqual(p["reset_rest"], 0.5)        # 4.0 - 3.5
        self.assertAlmostEqual(p["outside"], 0.6)           # 15 - (10 + 0.1 + 4.0 + 0.3)
        self.assertAlmostEqual(p["policy_first"], 0.8)
        self.assertAlmostEqual(p["policy"], 1.2)

    def test_old_metrics(self):
        """세부 시간이 없는 이전 형식의 소요 시간 계산"""
        old = {k: v for k, v in METRICS.items() if k != "phase_ms"}
        p = {k: v for k, _, _, v in PC.run_phases(old, process_s=15.0)}
        self.assertIsNone(p["reset"])
        self.assertAlmostEqual(p["logs_rest"], 0.8)         # 2.0 - 1.2: no scene time, the policy wait only
        self.assertAlmostEqual(p["policy_first"], 0.9)      # the slowest call stands in for the first
        self.assertAlmostEqual(p["outside"], 5.0)           # 15 - 10


class Records(unittest.TestCase):
    def test_policy_timing_last_line(self):
        """정책이 마지막으로 출력한 시간을 사용"""
        text = 'handovers: {"time": 2}\npolicy timing: {"calls": 3}\npolicy timing: {"calls": 5, "forward": 0.5}\n'
        self.assertEqual(PC.policy_timing(text), {"calls": 5, "forward": 0.5})
        self.assertIsNone(PC.policy_timing("handovers: {}\n"))

    def test_load_runs_and_report(self):
        """주행 기록을 모아 조건별 실행 병목 비교"""
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            for name, (s, e) in {"a": (0.0, 15.0), "b": (5.0, 20.0)}.items():
                (d / name).mkdir()
                (d / name / "metrics.json").write_text(json.dumps(METRICS))
                (d / name / "policy.log").write_text('policy timing: {"calls": 20, "net": 10, "forward": 0.03, "startup": 4.0}\n')
                with open(d / "run_times.jsonl", "a") as f:
                    f.write(json.dumps({"name": name, "start": s, "end": e, "wall_s": e - s}) + "\n")
            rows = PC.load_runs(d)
            self.assertEqual([r["concurrency"] for r in rows], [5 / 3, 5 / 3])   # 15 s alone or not + 10 s shared, over 15 s
            text = PC.runs_report(rows, "t")
            # Two runs of 15 s: process 30 s; the LCC MPC 2 s each = 4 s, 13.3 %; forward 0.06 s over 20 net calls = 3 ms.
            self.assertIn("| process (sim_city start to exit) | 2 | 30.0 | 15.00 | 100.0 |", text)
            self.assertIn("LCC MPC | 2 | 4.0 | 2.00 | 13.3 |", text)
            self.assertIn("| forward | 0.1 | 3.00 |", text)


if __name__ == "__main__":
    unittest.main()
