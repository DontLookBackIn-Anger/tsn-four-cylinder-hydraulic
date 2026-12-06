#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
run_benchmark.py —— 一键运行 Python 多场景对照实验并汇总对比表
"""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "python_sim"))
from four_cylinder import config_from_dict, run  # noqa: E402


def main():
    scenarios_data = json.loads((ROOT / "configs" / "scenarios.json").read_text(encoding="utf-8"))
    summary = []
    out_dir = ROOT / "sample_results"
    out_dir.mkdir(parents=True, exist_ok=True)

    for sc in scenarios_data["scenarios"]:
        cfg = config_from_dict(sc["params"])
        rows, metrics = run(cfg)
        summary.append({"id": sc["id"], "name": sc["name"], **metrics})

    (out_dir / "benchmark_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(f"{'场景':<26} {'最大同步误差(mm)':>16} {'末端同步误差(mm)':>16} {'逐缸RMSE(mm)':>14} {'P99时延(ms)':>12}")
    print("-" * 90)
    for item in summary:
        print(
            f"{item['name']:<24} {item['max_sync_error_mm']:>16.4f} {item['end_sync_error_mm']:>16.4f} "
            f"{item['position_rmse_all_mm']:>14.4f} {item['e2e_delay_p99_ms']:>12.4f}"
        )


if __name__ == "__main__":
    main()
