#!/usr/bin/env python3
import json
import subprocess
import tempfile
import unittest
from pathlib import Path


REPORT = Path(__file__).resolve().parents[1] / "map_quality_report.py"


class FalseLoopQualityGateTest(unittest.TestCase):
    def test_rejects_converged_graph_with_high_loop_residual(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            pgm = root / "map.pgm"
            pgm.write_bytes(b"P5\n20 20\n255\n" + bytes([254]) * 400)
            scans = [
                {"id": 0, "optimized_pose": [0.0, 0.0, 0.0]},
                {"id": 1, "optimized_pose": [1.0, 0.0, 0.0]},
                {"id": 2, "optimized_pose": [2.0, 0.0, 0.0]},
            ]
            constraints = [
                {"category": "sequential", "source_id": 0, "target_id": 1,
                 "relative_pose": [1.0, 0.0, 0.0]},
                {"category": "sequential", "source_id": 1, "target_id": 2,
                 "relative_pose": [1.0, 0.0, 0.0]},
                {"category": "loop_closure", "source_id": 0, "target_id": 2,
                 "relative_pose": [3.0, 0.0, 0.0]},
            ]
            graph = {
                "format": "dora-karto-posegraph",
                "source_tag": "slam_toolbox-2.6.9",
                "payload": {
                    "scans": scans,
                    "constraints": constraints,
                    "solver": {
                        "loop_closure_count": 1, "iterations": 2,
                        "final_cost": 0.01, "residual_blocks": 3,
                        "status": "converged", "loop_candidate_checks": 1,
                        "loop_fine_checks": 1, "loop_rejections": 0,
                    },
                },
            }
            graph_path = root / "map.posegraph.dora"
            graph_path.write_text(json.dumps(graph), encoding="utf-8")
            result = subprocess.run(
                ["python3", str(REPORT), "--pgm", str(pgm),
                 "--graph", str(graph_path), "--strict"],
                check=False, capture_output=True, text=True)
            self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
            self.assertIn("loop constraint residual is high", result.stdout)

    def test_rejects_loops_when_optimizer_did_not_run(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            pgm = root / "map.pgm"
            pgm.write_bytes(b"P5\n20 20\n255\n" + bytes([254]) * 400)
            scans = [
                {"id": index, "optimized_pose": [2.0 * index / 59.0, 0.0, 0.0]}
                for index in range(60)
            ]
            constraints = [
                {"category": "sequential"} for _ in range(59)
            ] + [{"category": "loop_closure"}]
            graph = {
                "format": "dora-karto-posegraph",
                "source_tag": "slam_toolbox-2.6.9",
                "payload": {
                    "scans": scans,
                    "constraints": constraints,
                    "solver": {
                        "loop_closure_count": 1,
                        "iterations": 0,
                        "final_cost": 0.0,
                        "residual_blocks": 0,
                        "status": "not_run",
                        "loop_candidate_checks": 1,
                        "loop_fine_checks": 1,
                        "loop_rejections": 0,
                    },
                },
            }
            graph_path = root / "map.posegraph.dora"
            graph_path.write_text(json.dumps(graph), encoding="utf-8")
            result = subprocess.run(
                ["python3", str(REPORT), "--pgm", str(pgm),
                 "--graph", str(graph_path), "--strict"],
                check=False, capture_output=True, text=True)
            self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
            self.assertIn("loop optimizer did not run", result.stdout)

    def test_rejects_promoted_loops_without_native_validation(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            pgm = root / "map.pgm"
            pgm.write_bytes(b"P5\n20 20\n255\n" + bytes([254]) * 400)

            scans = []
            for index in range(397):
                progress = index / 396.0
                x = 4.0 * min(progress * 2.0, 2.0 - progress * 2.0)
                scans.append({
                    "id": index,
                    "optimized_pose": [x, 0.0, 0.0],
                })
            constraints = [
                {"category": "sequential"} for _ in range(396)
            ] + [
                {"category": "loop_closure"} for _ in range(315)
            ]
            graph = {
                "format": "dora-karto-posegraph",
                "source_tag": "slam_toolbox-2.6.9",
                "payload": {
                    "scans": scans,
                    "constraints": constraints,
                    "solver": {
                        "loop_closure_count": 315,
                        "iterations": 2,
                        "final_cost": 157.1446,
                        "residual_blocks": 711,
                        "status": "converged",
                        "loop_candidate_checks": 0,
                        "loop_fine_checks": 0,
                        "loop_rejections": 0,
                    },
                },
            }
            graph_path = root / "map.posegraph.dora"
            graph_path.write_text(json.dumps(graph), encoding="utf-8")

            result = subprocess.run(
                ["python3", str(REPORT), "--pgm", str(pgm),
                 "--graph", str(graph_path), "--strict"],
                check=False, capture_output=True, text=True)

            self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
            self.assertIn("quality: WEAK", result.stdout)
            self.assertIn("native loop validation", result.stdout)
            self.assertIn("loop closure ratio", result.stdout)


if __name__ == "__main__":
    unittest.main()
