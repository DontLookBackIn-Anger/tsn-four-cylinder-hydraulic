#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
four_cylinder.py —— 基于 TSN 的四液压缸分布式同步控制快速仿真引擎（纯标准库）

兼容《应用插件设计报告 V0.1》附录 A/B 的全部默认参数与命令行接口，并全面扩展：
  - 双保真度物理模型：reduced（单差压降阶） & dual_chamber（双腔非对称压力 pA/pB）
  - 可选三自由度刚性承载平台几何耦合（升降 / 俯仰 / 横滚）与伺服阀死区
  - 5 种分布式同步控制算法：independent_pid / master_slave / cross_coupled / adjacent_coupled / sliding_mode_sync
  - 复合故障注入：负载不均衡突增 / 随机丢包 / 传感器偏置与噪声 / 伺服阀卡滞
  - 完整指标输出：区分逐缸跟踪 RMSE 与平均位置跟踪 RMSE，统计最大/末端同步误差、平台姿态角、报文与时延统计
"""

import argparse
import csv
import heapq
import json
import math
import random
from dataclasses import dataclass, asdict, fields
from pathlib import Path
from typing import Dict, List, Tuple


@dataclass
class Config:
    # 仿真时间与步长（对齐 V0.1 默认值）
    duration_s: float = 8.0
    dt_s: float = 0.001
    control_period_s: float = 0.010

    # 替代网络参数（快速仿真模式）
    network_delay_ms: float = 3.0
    jitter_ms: float = 0.5
    loss_prob: float = 0.0
    compute_time_ms: float = 0.05

    # 控制算法参数
    control_algorithm: str = "cross_coupled"  # independent_pid | master_slave | cross_coupled | adjacent_coupled | sliding_mode_sync
    sync_gain: float = 0.65
    kp: float = 7.0
    ki: float = 0.9
    kd: float = 0.18
    feedforward: float = 0.22
    smc_lambda: float = 8.0
    smc_eta: float = 0.30
    smc_phi: float = 0.004

    # 液压物理模型参数
    model_mode: str = "reduced"  # reduced | dual_chamber
    enable_rigid_3dof: bool = False
    area: float = 0.003
    area_rod: float = 0.0021
    mass: float = 170.0
    beta: float = 7e8
    volume: float = 0.003
    stroke: float = 0.10
    qmax: float = 0.00024
    visc: float = 4200.0
    leak: float = 2e-12
    nominal_ps: float = 1.3e7
    min_ps: float = 7.0e6
    tank_pressure: float = 0.2e6
    spool_tau: float = 0.025
    base_load: float = 1600.0
    coupling_stiffness: float = 16000.0
    valve_deadzone: float = 0.0
    platform_half_length: float = 1.0
    platform_half_width: float = 0.8
    pitch_stiffness: float = 28000.0
    roll_stiffness: float = 24000.0

    # 目标轨迹
    target_pos_mm: float = 60.0
    ramp_start_s: float = 0.4
    ramp_rate_mms: float = 20.0

    # 扰动与故障注入
    load_imbalance: float = 0.20
    fault_time_s: float = 4.0
    sensor_noise_std_mm: float = 0.0
    sensor_bias_cyl: int = 1          # 0-based (1 = 缸2)
    sensor_bias_mm: float = 0.0
    sensor_bias_time_s: float = -1.0
    valve_stuck_cyl: int = 0          # 0-based (0 = 缸1)
    valve_stuck_time_s: float = -1.0
    valve_stuck_duration_s: float = 0.0

    seed: int = 42


class HydraulicPlant:
    """四液压缸耦合动力学对象（支持 reduced 与 dual_chamber + 3DOF 平台耦合）"""

    SX = (-1.0, 1.0, -1.0, 1.0)
    SY = (-1.0, -1.0, 1.0, 1.0)

    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.x = [0.0] * 4
        self.v = [0.0] * 4
        self.dp = [0.0] * 4
        self.pA = [0.0] * 4
        self.pB = [0.0] * 4
        self.spool = [0.0] * 4
        self.u = [0.0] * 4
        if cfg.model_mode == "dual_chamber":
            for i in range(4):
                self.pB[i] = 2.0e6
                self.pA[i] = (cfg.area_rod * self.pB[i] + cfg.base_load) / cfg.area
                self.dp[i] = (cfg.area * self.pA[i] - cfg.area_rod * self.pB[i]) / cfg.area

    def pitch_roll_deg(self) -> Tuple[float, float]:
        Lx = max(0.1, self.cfg.platform_half_length)
        Ly = max(0.1, self.cfg.platform_half_width)
        pitch_rad = ((self.x[1] + self.x[3]) - (self.x[0] + self.x[2])) / (4.0 * Lx)
        roll_rad = ((self.x[2] + self.x[3]) - (self.x[0] + self.x[1])) / (4.0 * Ly)
        return math.degrees(pitch_rad), math.degrees(roll_rad)

    def _coupling_force(self, i: int, mean_x: float, pitch_rad: float, roll_rad: float) -> float:
        c = self.cfg
        if c.enable_rigid_3dof:
            Lx = max(0.1, c.platform_half_length)
            Ly = max(0.1, c.platform_half_width)
            z_plane = mean_x + self.SX[i] * Lx * pitch_rad + self.SY[i] * Ly * roll_rad
            moment = (c.pitch_stiffness * pitch_rad * self.SX[i]) / (4.0 * Lx) + \
                     (c.roll_stiffness * roll_rad * self.SY[i]) / (4.0 * Ly)
            return c.coupling_stiffness * (self.x[i] - z_plane) + moment
        return c.coupling_stiffness * (self.x[i] - mean_x)

    def step(self, dt: float, t: float, imbalance: float) -> float:
        c = self.cfg
        demand = sum(abs(s) for s in self.spool)
        ps = max(c.min_ps, c.nominal_ps * (1.0 - 0.035 * demand))
        mean_x = sum(self.x) / 4.0
        Lx = max(0.1, c.platform_half_length)
        Ly = max(0.1, c.platform_half_width)
        pitch_rad = ((self.x[1] + self.x[3]) - (self.x[0] + self.x[2])) / (4.0 * Lx)
        roll_rad = ((self.x[2] + self.x[3]) - (self.x[0] + self.x[1])) / (4.0 * Ly)

        if c.model_mode == "dual_chamber":
            v_dead_a = c.volume * 0.5
            v_dead_b = c.volume * 0.5
            for i in range(4):
                self.spool[i] = max(-1.0, min(1.0, self.spool[i] + dt * (self.u[i] - self.spool[i]) / c.spool_tau))
                sp = 0.0 if (c.valve_deadzone > 0.0 and abs(self.spool[i]) < c.valve_deadzone) else self.spool[i]
                pAi = max(c.tank_pressure, min(ps, self.pA[i]))
                pBi = max(c.tank_pressure, min(ps, self.pB[i]))
                if sp >= 0.0:
                    qA = c.qmax * sp * math.sqrt(max(0.0, ps - pAi) / c.nominal_ps)
                    qB = -c.qmax * sp * math.sqrt(max(0.0, pBi - c.tank_pressure) / c.nominal_ps)
                else:
                    qA = c.qmax * sp * math.sqrt(max(0.0, pAi - c.tank_pressure) / c.nominal_ps)
                    qB = -c.qmax * sp * math.sqrt(max(0.0, ps - pBi) / c.nominal_ps)
                q_leak = c.leak * (pAi - pBi)
                vA = v_dead_a + c.area * max(0.0, min(c.stroke, self.x[i]))
                vB = v_dead_b + c.area_rod * max(0.0, min(c.stroke, c.stroke - self.x[i]))
                self.pA[i] = max(c.tank_pressure, min(ps, pAi + dt * (c.beta / vA) * (qA - c.area * self.v[i] - q_leak)))
                self.pB[i] = max(c.tank_pressure, min(ps, pBi + dt * (c.beta / vB) * (qB + c.area_rod * self.v[i] + q_leak)))
                self.dp[i] = (c.area * self.pA[i] - c.area_rod * self.pB[i]) / c.area

                asym = 1.0 + imbalance * (i - 1.5) / 1.5
                grav_load = c.base_load * asym
                coupling = self._coupling_force(i, mean_x, pitch_rad, roll_rad)
                hyd_force = c.area * self.pA[i] - c.area_rod * self.pB[i]
                acc = (hyd_force - c.visc * self.v[i] - grav_load - coupling) / c.mass
                self.v[i] = max(-0.16, min(0.16, self.v[i] + dt * acc))
                self.x[i] = max(0.0, min(c.stroke, self.x[i] + dt * self.v[i]))
                if self.x[i] in (0.0, c.stroke):
                    self.v[i] = 0.0
        else:
            for i in range(4):
                self.spool[i] = max(-1.0, min(1.0, self.spool[i] + dt * (self.u[i] - self.spool[i]) / c.spool_tau))
                sp = 0.0 if (c.valve_deadzone > 0.0 and abs(self.spool[i]) < c.valve_deadzone) else self.spool[i]
                q = c.qmax * sp * math.sqrt(max(0.0, ps - abs(self.dp[i])) / c.nominal_ps) - c.leak * self.dp[i]
                pdot = (c.beta / c.volume) * (q - c.area * self.v[i])
                self.dp[i] = max(-ps, min(ps, self.dp[i] + dt * pdot))
                asym = 1.0 + imbalance * (i - 1.5) / 1.5
                grav_load = c.base_load * asym
                coupling = self._coupling_force(i, mean_x, pitch_rad, roll_rad)
                acc = (c.area * self.dp[i] - c.visc * self.v[i] - grav_load - coupling) / c.mass
                self.v[i] = max(-0.16, min(0.16, self.v[i] + dt * acc))
                self.x[i] = max(0.0, min(c.stroke, self.x[i] + dt * self.v[i]))
                if self.x[i] in (0.0, c.stroke):
                    self.v[i] = 0.0
        return ps


def reference_m(cfg: Config, t: float) -> float:
    if t <= cfg.ramp_start_s:
        return 0.0
    return min(cfg.target_pos_mm / 1000.0, (t - cfg.ramp_start_s) * (cfg.ramp_rate_mms / 1000.0))


def run(cfg: Config) -> Tuple[List[Dict], Dict]:
    rng = random.Random(cfg.seed)
    plant = HydraulicPlant(cfg)
    events = []
    order = 0

    sensed = [0.0] * 4
    integrals = [0.0] * 4
    prior_errors = [0.0] * 4
    last_measure_time = [-1e9] * 4

    results = []
    packet_sent = 0
    packet_lost = 0
    packet_received = 0
    stale_dropped = 0
    e2e_delays_ms: List[float] = []
    max_pitch_deg = 0.0
    max_roll_deg = 0.0

    def enqueue(at: float, kind: str, index: int, value: float, born: float):
        nonlocal order
        order += 1
        heapq.heappush(events, (at, order, kind, index, value, born))

    period_steps = max(1, round(cfg.control_period_s / cfg.dt_s))
    log_steps = max(1, round(0.02 / cfg.dt_s))
    nsteps = round(cfg.duration_s / cfg.dt_s)

    for k in range(nsteps + 1):
        t = k * cfg.dt_s

        while events and events[0][0] <= t + 1e-10:
            at, _, kind, i, value, born = heapq.heappop(events)
            packet_received += 1
            if kind == "feedback":
                sensed[i] = value
                last_measure_time[i] = born
            else:
                e2e_delays_ms.append((at - born) * 1000.0)
                stuck = (
                    i == cfg.valve_stuck_cyl
                    and cfg.valve_stuck_time_s >= 0.0
                    and cfg.valve_stuck_time_s <= t < cfg.valve_stuck_time_s + cfg.valve_stuck_duration_s
                )
                if t - born <= 2.0 * cfg.control_period_s:
                    if not stuck:
                        plant.u[i] = value
                else:
                    stale_dropped += 1

        if k % period_steps == 0:
            # 1. 传感器采样并发送反馈报文
            for i in range(4):
                packet_sent += 1
                if rng.random() >= cfg.loss_prob:
                    meas = plant.x[i]
                    if cfg.sensor_noise_std_mm > 0.0:
                        meas += rng.gauss(0.0, cfg.sensor_noise_std_mm / 1000.0)
                    if i == cfg.sensor_bias_cyl and cfg.sensor_bias_time_s >= 0.0 and t >= cfg.sensor_bias_time_s:
                        meas += cfg.sensor_bias_mm / 1000.0
                    delay = max(0.0, (cfg.network_delay_ms + rng.uniform(-cfg.jitter_ms, cfg.jitter_ms)) / 1000.0)
                    enqueue(t + delay, "feedback", i, meas, t)
                else:
                    packet_lost += 1

            # 2. 分布式同步控制计算
            ref = reference_m(cfg, t)
            mean_seen = sum(sensed) / 4.0
            for i in range(4):
                age = t - last_measure_time[i]
                if age > 3.0 * cfg.control_period_s:
                    continue
                e = ref - sensed[i]
                integrals[i] = max(-0.03, min(0.03, integrals[i] + e * cfg.control_period_s))
                derivative = (e - prior_errors[i]) / cfg.control_period_s
                prior_errors[i] = e

                algo = cfg.control_algorithm
                if algo == "independent_pid":
                    sync_term = 0.0
                elif algo == "master_slave":
                    sync_term = 0.0 if i == 0 else cfg.sync_gain * (sensed[0] - sensed[i])
                elif algo == "adjacent_coupled":
                    adj_mean = 0.5 * (sensed[(i - 1) % 4] + sensed[(i + 1) % 4])
                    sync_term = cfg.sync_gain * (adj_mean - sensed[i])
                elif algo == "sliding_mode_sync":
                    e_sync = mean_seen - sensed[i]
                    s_surf = e + 1.5 * e_sync + derivative / max(1.0, cfg.smc_lambda)
                    sat_s = max(-1.0, min(1.0, s_surf / max(1e-5, cfg.smc_phi)))
                    sync_term = cfg.sync_gain * e_sync + cfg.smc_eta * sat_s
                else:
                    # cross_coupled (default)
                    sync_term = cfg.sync_gain * (mean_seen - sensed[i])

                u = max(-1.0, min(1.0, cfg.feedforward + cfg.kp * e + cfg.ki * integrals[i] + cfg.kd * derivative + sync_term))
                packet_sent += 1
                if rng.random() >= cfg.loss_prob:
                    delay = max(
                        0.0,
                        (cfg.network_delay_ms + cfg.compute_time_ms + rng.uniform(-cfg.jitter_ms, cfg.jitter_ms)) / 1000.0,
                    )
                    enqueue(t + delay, "command", i, u, last_measure_time[i])
                else:
                    packet_lost += 1

        imb = cfg.load_imbalance * (2.0 if (cfg.fault_time_s >= 0.0 and t >= cfg.fault_time_s) else 1.0)
        ps = plant.step(cfg.dt_s, t, imb)

        pitch_deg, roll_deg = plant.pitch_roll_deg()
        max_pitch_deg = max(max_pitch_deg, abs(pitch_deg))
        max_roll_deg = max(max_roll_deg, abs(roll_deg))

        if k % log_steps == 0:
            ref = reference_m(cfg, t)
            sync_err_mm = (max(plant.x) - min(plant.x)) * 1000.0
            results.append(
                dict(
                    time_s=round(t, 5),
                    reference_mm=round(ref * 1000.0, 5),
                    **{f"x{i + 1}_mm": round(x * 1000.0, 5) for i, x in enumerate(plant.x)},
                    sync_error_mm=round(sync_err_mm, 5),
                    supply_pressure_mpa=round(ps / 1e6, 5),
                    **{f"pressure{i + 1}_mpa": round(p / 1e6, 5) for i, p in enumerate(plant.dp)},
                    **{f"valve{i + 1}": round(u, 5) for i, u in enumerate(plant.u)},
                    pitch_deg=round(pitch_deg, 5),
                    roll_deg=round(roll_deg, 5),
                )
            )

    # 严格区分「平均位置跟踪 RMSE」与「逐缸总体跟踪 RMSE」（报告 4.2 节）
    rmse_mean = math.sqrt(
        sum((r["reference_mm"] - sum(r[f"x{i + 1}_mm"] for i in range(4)) / 4.0) ** 2 for r in results) / len(results)
    )
    rmse_all = math.sqrt(
        sum((r["reference_mm"] - r[f"x{i + 1}_mm"]) ** 2 for r in results for i in range(4)) / (4 * len(results))
    )

    e2e_sorted = sorted(e2e_delays_ms)
    e2e_mean = sum(e2e_sorted) / len(e2e_sorted) if e2e_sorted else 0.0
    e2e_p99 = e2e_sorted[int(0.99 * (len(e2e_sorted) - 1))] if e2e_sorted else 0.0

    metrics = dict(
        engine="python_surrogate",
        model_mode=cfg.model_mode,
        control_algorithm=cfg.control_algorithm,
        max_sync_error_mm=round(max(r["sync_error_mm"] for r in results), 4),
        end_sync_error_mm=round(results[-1]["sync_error_mm"], 4),
        position_rmse_mm=round(rmse_mean, 4),
        position_rmse_mean_mm=round(rmse_mean, 4),
        position_rmse_all_mm=round(rmse_all, 4),
        max_pitch_deg=round(max_pitch_deg, 4),
        max_roll_deg=round(max_roll_deg, 4),
        e2e_delay_mean_ms=round(e2e_mean, 4),
        e2e_delay_p99_ms=round(e2e_p99, 4),
        packets_sent=packet_sent,
        packets_received=packet_received,
        packets_lost=packet_lost,
        stale_dropped=stale_dropped,
    )
    return results, metrics


def config_from_dict(data: Dict) -> Config:
    valid_keys = {f.name for f in fields(Config)}
    filtered = {k: v for k, v in data.items() if k in valid_keys}
    return Config(**filtered)


def main():
    ap = argparse.ArgumentParser(description="Four-cylinder TSN hydraulic sync control simulator")
    ap.add_argument("--config", default=None, help="Path to JSON config file")
    ap.add_argument("--output", default="results", help="Output directory")
    args = ap.parse_args()

    data = json.loads(Path(args.config).read_text(encoding="utf-8")) if args.config else {}
    cfg = config_from_dict(data)
    rows, metrics = run(cfg)

    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    with (out / "trace.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    (out / "metrics.json").write_text(
        json.dumps({"config": asdict(cfg), "metrics": metrics}, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(json.dumps(metrics, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
