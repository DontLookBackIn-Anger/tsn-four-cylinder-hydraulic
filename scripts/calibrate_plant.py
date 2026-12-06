#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
calibrate_plant.py —— 四液压缸物理参数辨识与台架实测标定工具

职责：
  1. 读取真实液压试验台实测位移 CSV（若未指定，则自动生成一组含未知参数偏差与传感器噪声的
     "模拟台架实测数据" `sample_results/bench_measured.csv` 用于闭环标定演示）；
  2. 采用无导数坐标模式搜索 (Pattern Search / Nonlinear Least Squares) 对关键物理参数
     [visc, spool_tau, base_load, load_imbalance, coupling_stiffness] 进行联合辨识；
  3. 输出标定前后 RMSE 对比报告 `configs/calibrated_plant.json` 及可直接被 OMNeT++
     引用的参数覆盖文件 `simulations/calibrated_plant.ini`。
"""

import argparse
import csv
import json
import math
import random
import sys
from pathlib import Path
from typing import Dict, List, Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "python_sim"))
from four_cylinder import Config, run  # noqa: E402


PARAM_SPECS = [
    ("visc", 2000.0, 8000.0, 400.0),
    ("spool_tau", 0.010, 0.060, 0.004),
    ("base_load", 1000.0, 2600.0, 150.0),
    ("load_imbalance", 0.05, 0.50, 0.04),
    ("coupling_stiffness", 6000.0, 30000.0, 2000.0),
]


def generate_synthetic_bench_csv(out_csv: Path) -> Dict[str, float]:
    """模拟一台存在真实参数偏差与 ±0.05mm 测量噪声的液压试验台"""
    true_params = {
        "visc": 5100.0,
        "spool_tau": 0.032,
        "base_load": 1950.0,
        "load_imbalance": 0.28,
        "coupling_stiffness": 12500.0,
    }
    cfg = Config(**true_params, duration_s=4.0, seed=101)
    rows, _ = run(cfg)
    rng = random.Random(2026)
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["time_s", "x1_mm", "x2_mm", "x3_mm", "x4_mm"])
        w.writeheader()
        for r in rows:
            w.writerow({
                "time_s": r["time_s"],
                "x1_mm": round(r["x1_mm"] + rng.gauss(0.0, 0.04), 5),
                "x2_mm": round(r["x2_mm"] + rng.gauss(0.0, 0.04), 5),
                "x3_mm": round(r["x3_mm"] + rng.gauss(0.0, 0.04), 5),
                "x4_mm": round(r["x4_mm"] + rng.gauss(0.0, 0.04), 5),
            })
    return true_params


def load_measured(csv_path: Path) -> List[Dict[str, float]]:
    rows = []
    with csv_path.open("r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append({k: float(v) for k, v in r.items()})
    return rows


def eval_rmse(params: Dict[str, float], measured: List[Dict[str, float]], duration_s: float) -> float:
    cfg = Config(**params, duration_s=duration_s, seed=42)
    sim_rows, _ = run(cfg)
    n = min(len(sim_rows), len(measured))
    sq = 0.0
    for k in range(n):
        for i in range(1, 5):
            diff = sim_rows[k][f"x{i}_mm"] - measured[k][f"x{i}_mm"]
            sq += diff * diff
    return math.sqrt(sq / (4 * n))


def calibrate(measured: List[Dict[str, float]]) -> Tuple[Dict[str, float], float, float]:
    duration_s = measured[-1]["time_s"]
    current = {
        "visc": 4200.0,
        "spool_tau": 0.025,
        "base_load": 1600.0,
        "load_imbalance": 0.20,
        "coupling_stiffness": 16000.0,
    }
    initial_rmse = eval_rmse(current, measured, duration_s)
    best_rmse = initial_rmse
    steps = {name: s for name, _, _, s in PARAM_SPECS}
    bounds = {name: (lo, hi) for name, lo, hi, _ in PARAM_SPECS}

    for _round in range(6):
        improved = False
        for name, _, _, _ in PARAM_SPECS:
            lo, hi = bounds[name]
            step = steps[name]
            for direction in (-1.0, 1.0):
                cand = dict(current)
                cand[name] = max(lo, min(hi, current[name] + direction * step))
                if abs(cand[name] - current[name]) < 1e-9:
                    continue
                score = eval_rmse(cand, measured, duration_s)
                if score < best_rmse - 1e-5:
                    best_rmse = score
                    current = cand
                    improved = True
                    break
        if not improved:
            for k in steps:
                steps[k] *= 0.5

    return current, initial_rmse, best_rmse


def write_calibrated_ini(params: Dict[str, float], initial_rmse: float, final_rmse: float, ini_path: Path):
    lines = [
        "# =====================================================================",
        "# 自动生成文件：由 scripts/calibrate_plant.py 参数辨识标定生成",
        f"# 标定前拟合 RMSE: {initial_rmse:.4f} mm -> 标定后 RMSE: {final_rmse:.4f} mm",
        "# =====================================================================",
        f"*.hydraulicPlant.visc = {params['visc']:.2f}",
        f"*.hydraulicPlant.spoolTau = {params['spool_tau']:.5f}",
        f"*.hydraulicPlant.baseLoad = {params['base_load']:.2f}",
        f"*.hydraulicPlant.loadImbalance = {params['load_imbalance']:.4f}",
        f"*.hydraulicPlant.couplingStiffness = {params['coupling_stiffness']:.2f}",
        "",
    ]
    ini_path.write_text("\n".join(lines), encoding="utf-8")


def main():
    ap = argparse.ArgumentParser(description="Hydraulic four-cylinder parameter identification & calibration")
    ap.add_argument("--measured", default=None, help="Path to bench measured CSV")
    args = ap.parse_args()

    bench_csv = Path(args.measured) if args.measured else (ROOT / "sample_results" / "bench_measured.csv")
    ground_truth = None
    if not args.measured:
        ground_truth = generate_synthetic_bench_csv(bench_csv)

    measured = load_measured(bench_csv)
    calibrated, rmse_before, rmse_after = calibrate(measured)
    improvement_pct = (1.0 - rmse_after / max(1e-9, rmse_before)) * 100.0

    try:
        measured_rel = str(bench_csv.resolve().relative_to(ROOT))
    except ValueError:
        measured_rel = str(bench_csv)
    report = {
        "measured_csv": measured_rel,
        "rmse_before_mm": round(rmse_before, 4),
        "rmse_after_mm": round(rmse_after, 4),
        "improvement_pct": round(improvement_pct, 2),
        "calibrated_params": {k: round(v, 5) for k, v in calibrated.items()},
        "synthetic_ground_truth": ground_truth,
    }
    (ROOT / "configs" / "calibrated_plant.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    write_calibrated_ini(calibrated, rmse_before, rmse_after, ROOT / "simulations" / "calibrated_plant.ini")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
