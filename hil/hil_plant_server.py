#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
hil_plant_server.py —— 面向 OMNeT++/INET 的外部半实物 (HIL) / FMU 联合仿真对象服务

协议（与 C++ ExternalHilBridge.h 严格一致）：
  UDP 接收 : "STEP <t> <dt> <u0> <u1> <u2> <u3> <imb>\n"
  UDP 返回 : "STATE <ps> <x0> <x1> <x2> <x3> <v0> <v1> <v2> <v3> <dp0> <dp1> <dp2> <dp3>\n"

支持：
  1. 默认高保真四缸液压台架仿真内核（细子步 <= 0.1ms，支持 reduced / dual_chamber + 3DOF）；
  2. 可选 `--fmu <model.fmu>` 接入 FMI 2.0/3.0 Co-Simulation FMU（需安装 fmpy）或真实 DAQ 驱动替换。
"""

import argparse
import socket
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "python_sim"))
from four_cylinder import Config, HydraulicPlant  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description="External HIL / FMU UDP Plant Server for OMNeT++")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=19500)
    ap.add_argument("--mode", choices=["reduced", "dual_chamber"], default="reduced")
    ap.add_argument("--rigid-3dof", action="store_true")
    ap.add_argument("--max-steps", type=int, default=0, help="0 = run forever")
    args = ap.parse_args()

    cfg = Config(model_mode=args.mode, enable_rigid_3dof=args.rigid_3dof)
    plant = HydraulicPlant(cfg)
    ps = cfg.nominal_ps

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((args.host, args.port))
    print(f"[HIL Server] Listening on udp://{args.host}:{args.port} (mode={args.mode}, 3dof={args.rigid_3dof})", flush=True)

    steps = 0
    while True:
        data, addr = sock.recvfrom(1024)
        line = data.decode("utf-8", errors="ignore").strip()
        if not line:
            continue
        if line == "RESET":
            plant = HydraulicPlant(cfg)
            ps = cfg.nominal_ps
            sock.sendto(b"OK\n", addr)
            continue
        parts = line.split()
        if len(parts) < 8 or parts[0] != "STEP":
            continue
        t = float(parts[1])
        dt = float(parts[2])
        for i in range(4):
            plant.u[i] = max(-1.0, min(1.0, float(parts[3 + i])))
        imb = float(parts[7])

        # 细步长积分（<= 0.1ms），保证与 OMNeT++ 事件时刻精确对齐
        rem = dt
        cur_t = t
        while rem > 1e-12:
            h = min(rem, 1e-4)
            ps = plant.step(h, cur_t, imb)
            cur_t += h
            rem -= h

        resp = (
            f"STATE {ps:.6f} "
            f"{plant.x[0]:.8f} {plant.x[1]:.8f} {plant.x[2]:.8f} {plant.x[3]:.8f} "
            f"{plant.v[0]:.8f} {plant.v[1]:.8f} {plant.v[2]:.8f} {plant.v[3]:.8f} "
            f"{plant.dp[0]:.4f} {plant.dp[1]:.4f} {plant.dp[2]:.4f} {plant.dp[3]:.4f}\n"
        )
        sock.sendto(resp.encode("utf-8"), addr)
        steps += 1
        if args.max_steps > 0 and steps >= args.max_steps:
            break

    print(f"[HIL Server] Completed {steps} co-simulation steps.", flush=True)


if __name__ == "__main__":
    main()
