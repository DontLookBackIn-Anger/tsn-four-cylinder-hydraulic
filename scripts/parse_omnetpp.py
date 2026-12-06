#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
parse_omnetpp.py —— 解析 OMNeT++ .sca / .vec 结果文件为标准 JSON 结构
"""

import glob
import json
import os
import re
from pathlib import Path
from typing import Any, Dict, List


def parse_sca(sca_path: str) -> Dict[str, Any]:
    scalars: Dict[str, Dict[str, float]] = {}
    meta: Dict[str, str] = {}
    with open(sca_path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if line.startswith("attr "):
                parts = line.split(None, 2)
                if len(parts) == 3:
                    meta[parts[1]] = parts[2].strip('"')
            elif line.startswith("scalar "):
                parts = line.split()
                if len(parts) >= 4:
                    mod = parts[1]
                    name = parts[2]
                    try:
                        val = float(parts[3])
                    except ValueError:
                        continue
                    scalars.setdefault(mod, {})[name] = val

    plant = {}
    e2e_p99_list, e2e_mean_list, dv_list, rmse_list = [], [], [], []
    tx_total, rx_total, lost_total = 0, 0, 0
    servo_max_offset_list = []

    for mod, kv in scalars.items():
        if mod.endswith(".hydraulicPlant"):
            plant = kv
        elif ".hydNode" in mod and ".app[0]" in mod:
            if "controlE2E_us.p99" in kv:
                e2e_p99_list.append(kv["controlE2E_us.p99"])
            if "controlE2E_us.mean" in kv:
                e2e_mean_list.append(kv["controlE2E_us.mean"])
            if "deadlineViolations" in kv:
                dv_list.append(kv["deadlineViolations"])
            if "controlQuality.rmse" in kv:
                rmse_list.append(kv["controlQuality.rmse"])
            tx_total += int(kv.get("sensorTx", 0))
            rx_total += int(kv.get("controlRx", 0))
            lost_total += int(kv.get("injectedLosses", 0))
        elif ".controllerNode" in mod and ".app[0]" in mod:
            tx_total += int(kv.get("cmdTx", 0)) + int(kv.get("syncTx", 0))
            rx_total += int(kv.get("sensorRx", 0)) + int(kv.get("syncRx", 0))
        elif "clockServo" in mod:
            if "servoMaxAbsOffsetUs" in kv:
                servo_max_offset_list.append(kv["servoMaxAbsOffsetUs"])

    return {
        "config": meta.get("configname", Path(sca_path).stem),
        "file": os.path.basename(sca_path),
        "max_sync_error_mm": round(plant.get("maxSyncErrorMm", 0.0), 4),
        "end_sync_error_mm": round(plant.get("endSyncErrorMm", 0.0), 4),
        "position_rmse_all_mm": round(plant.get("positionRmseAllMm", 0.0), 4),
        "position_rmse_mean_mm": round(plant.get("positionRmseMeanMm", 0.0), 4),
        "final_supply_pressure_mpa": round(plant.get("finalSupplyPressureMpa", 0.0), 4),
        "max_pitch_deg": round(plant.get("maxPitchDeg", 0.0), 4),
        "max_roll_deg": round(plant.get("maxRollDeg", 0.0), 4),
        "model_is_dual_chamber": bool(plant.get("modelIsDualChamber", 0)),
        "enable_rigid_3dof": bool(plant.get("enableRigid3Dof", 0)),
        "e2e_latency_mean_us": round(sum(e2e_mean_list) / len(e2e_mean_list), 2) if e2e_mean_list else 0.0,
        "e2e_latency_p99_us": round(max(e2e_p99_list), 2) if e2e_p99_list else 0.0,
        "deadline_violations": int(sum(dv_list)),
        "packets_sent": tx_total,
        "packets_received": rx_total,
        "packets_lost": lost_total,
        "gptp_max_offset_us": round(max(servo_max_offset_list), 3) if servo_max_offset_list else None,
    }


def parse_vec_timeseries(vec_path: str, max_points: int = 400) -> Dict[str, Any]:
    """解析 .vec 文件中的位移、同步误差、供油压力、各缸压力与阀指令序列"""
    vec_map: Dict[int, str] = {}
    series: Dict[str, List[List[float]]] = {}

    with open(vec_path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith("vector "):
                parts = line.split()
                if len(parts) >= 4:
                    vid = int(parts[1])
                    mod = parts[2]
                    name = parts[3]
                    key = None
                    if mod.endswith(".hydraulicPlant"):
                        if "syncErrorMm" in name:
                            key = "sync_error_mm"
                        elif "supplyPressureMpa" in name:
                            key = "supply_pressure_mpa"
                        elif "referenceMm" in name:
                            key = "reference_mm"
                        elif "pitchDeg" in name:
                            key = "pitch_deg"
                        elif "rollDeg" in name:
                            key = "roll_deg"
                    else:
                        m = re.search(r"hydNode(\d+)\.app\[0\]", mod)
                        if m:
                            idx = m.group(1)
                            if "position" in name:
                                key = f"x{idx}_mm"
                            elif "pressure" in name:
                                key = f"pressure{idx}_mpa"
                            elif "valve" in name:
                                key = f"valve{idx}"
                            elif "e2eLatency" in name:
                                key = f"e2e{idx}_us"
                    if key:
                        vec_map[vid] = key
                        series.setdefault(key, [])
            elif line and line[0].isdigit():
                parts = line.split()
                if len(parts) >= 4:
                    vid = int(parts[0])
                    if vid in vec_map:
                        t = float(parts[2])
                        v = float(parts[3])
                        series[vec_map[vid]].append([round(t, 5), round(v, 5)])

    # 均匀降采样以适配前端流畅渲染
    for k, pts in series.items():
        if len(pts) > max_points:
            step = max(1, len(pts) // max_points)
            series[k] = pts[::step]
            if pts[-1] != series[k][-1]:
                series[k].append(pts[-1])
    return series


def summarize_results_dir(results_dir: str) -> List[Dict[str, Any]]:
    rows = []
    for p in sorted(glob.glob(os.path.join(results_dir, "*.sca"))):
        rows.append(parse_sca(p))
    return rows


if __name__ == "__main__":
    import sys
    rdir = sys.argv[1] if len(sys.argv) > 1 else "simulations/results"
    print(json.dumps(summarize_results_dir(rdir), ensure_ascii=False, indent=2))
