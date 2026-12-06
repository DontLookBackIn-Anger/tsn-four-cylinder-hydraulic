#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
app.py —— TSN-HYD4 Lab 双引擎仿真工作台后端 (FastAPI)

支持：
  1. 真实 OMNeT++ 6.5.0 + INET 4.7.0 TSN 协议级仿真作业管理（异步启动、日志流、结果解析）
  2. 独立 Python 快速仿真引擎（实时参数调优与多算法对比）
  3. 七页面中文 Web 仿真工作台静态资源托管
"""

import glob
import json
import os
import re
import subprocess
import sys
import threading
import time
import uuid
from collections import OrderedDict
from pathlib import Path
from typing import Any, Dict, List, Optional

from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, HTMLResponse
from pydantic import BaseModel

BACKEND_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = BACKEND_DIR.parent.parent
SIM_DIR = PROJECT_ROOT / "simulations"
RESULTS_DIR = SIM_DIR / "results"
FRONTEND_HTML = PROJECT_ROOT / "web" / "frontend" / "index.html"

OMNETPP_ROOT = Path(os.environ.get("OMNETPP_ROOT", os.path.expanduser("~/omnetpp-6.5.0")))
INET_PROJ = Path(os.environ.get("INET_PROJ", os.path.expanduser("~/inet-4.7.0")))
LIB_FILE = PROJECT_ROOT / "src" / "libtsn-four-cylinder-hydraulic.so"

sys.path.insert(0, str(PROJECT_ROOT / "python_sim"))
sys.path.insert(0, str(PROJECT_ROOT / "scripts"))
from four_cylinder import config_from_dict, run as run_python_sim  # noqa: E402
from parse_omnetpp import parse_sca, parse_vec_timeseries, summarize_results_dir  # noqa: E402

app = FastAPI(title="TSN-HYD4 Lab API", version="1.0.0")
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)

JOBS: "OrderedDict[str, Dict[str, Any]]" = OrderedDict()
JOBS_LOCK = threading.Lock()


class OmnetRunRequest(BaseModel):
    config: str = "ExpD_Tsn8021Qbv"
    simtime: str = "8s"
    seed: Optional[str] = "0"
    max_retries: int = 2


class PythonRunRequest(BaseModel):
    params: Dict[str, Any] = {}


def scan_omnetpp_configs() -> List[Dict[str, Any]]:
    ini_path = SIM_DIR / "omnetpp.ini"
    configs = []
    if not ini_path.exists():
        return configs
    current = None
    for raw in ini_path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        m = re.match(r"^\[Config\s+([^\]]+)\]$", line)
        if m:
            if current:
                configs.append(current)
            name = m.group(1).strip()
            sca_matches = glob.glob(str(RESULTS_DIR / f"{name}-#*.sca"))
            current = {
                "name": name,
                "description": "",
                "has_result": len(sca_matches) > 0,
            }
        elif current and line.startswith("description"):
            parts = line.split("=", 1)
            if len(parts) == 2:
                current["description"] = parts[1].strip().strip('"')
    if current:
        configs.append(current)
    return configs


def _run_omnet_job(job_id: str, req: OmnetRunRequest):
    opp_run = str(OMNETPP_ROOT / "bin" / "opp_run")
    ned_path = f"{SIM_DIR}:{PROJECT_ROOT / 'src'}:{INET_PROJ / 'src'}"
    cmd = [
        opp_run,
        "-u", "Cmdenv",
        "-c", req.config,
        "-n", ned_path,
        "-l", str(INET_PROJ / "src" / "INET"),
        "-l", str(LIB_FILE),
        f"--sim-time-limit={req.simtime}",
        "--result-dir=results",
    ]
    if req.seed is not None and str(req.seed).strip() != "":
        cmd.append(f"--seed-set={req.seed}")

    env = os.environ.copy()
    env["PATH"] = f"{OMNETPP_ROOT / 'bin'}:{env.get('PATH', '')}"
    ld_paths = [str(OMNETPP_ROOT / "lib"), str(INET_PROJ / "src"), str(PROJECT_ROOT / "src")]
    if env.get("LD_LIBRARY_PATH"):
        ld_paths.append(env["LD_LIBRARY_PATH"])
    env["LD_LIBRARY_PATH"] = ":".join(ld_paths)

    with JOBS_LOCK:
        JOBS[job_id]["status"] = "running"
        JOBS[job_id]["started_at"] = time.time()

    last_rc = -1
    for attempt in range(1, max(1, req.max_retries) + 1):
        with JOBS_LOCK:
            JOBS[job_id]["attempt"] = attempt
            JOBS[job_id]["logs"].append(f"[Attempt {attempt}] Running: {' '.join(cmd)}")

        proc = subprocess.Popen(
            cmd,
            cwd=str(SIM_DIR),
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        assert proc.stdout is not None
        for line in proc.stdout:
            with JOBS_LOCK:
                JOBS[job_id]["logs"].append(line.rstrip("\n"))
                if len(JOBS[job_id]["logs"]) > 400:
                    JOBS[job_id]["logs"] = JOBS[job_id]["logs"][-400:]
        proc.wait()
        last_rc = proc.returncode
        if last_rc == 0:
            break

    with JOBS_LOCK:
        JOBS[job_id]["returncode"] = last_rc
        JOBS[job_id]["finished_at"] = time.time()
        JOBS[job_id]["status"] = "done" if last_rc == 0 else "failed"


@app.get("/", response_class=HTMLResponse)
def serve_index():
    if FRONTEND_HTML.exists():
        return FileResponse(str(FRONTEND_HTML))
    return HTMLResponse("<h1>TSN-HYD4 Lab Frontend not found</h1>", status_code=404)


@app.get("/api/health")
def health():
    return {
        "status": "ok",
        "project": "tsn-four-cylinder-hydraulic",
        "omnetpp_lib_ready": LIB_FILE.exists(),
        "omnetpp_configs": len(scan_omnetpp_configs()),
        "omnetpp_results": len(glob.glob(str(RESULTS_DIR / "*.sca"))),
    }


@app.get("/api/omnetpp/configs")
def list_omnetpp_configs():
    return {"configs": scan_omnetpp_configs()}


@app.post("/api/omnetpp/run")
def start_omnetpp_run(req: OmnetRunRequest):
    if not LIB_FILE.exists():
        raise HTTPException(status_code=400, detail="OMNeT++ shared library not compiled yet. Run `make MODE=release`.")
    valid = {c["name"] for c in scan_omnetpp_configs()}
    if req.config not in valid:
        raise HTTPException(status_code=404, detail=f"Unknown config: {req.config}")

    job_id = str(uuid.uuid4())[:8]
    with JOBS_LOCK:
        JOBS[job_id] = {
            "id": job_id,
            "config": req.config,
            "simtime": req.simtime,
            "status": "queued",
            "attempt": 0,
            "returncode": None,
            "started_at": None,
            "finished_at": None,
            "logs": [],
        }
        while len(JOBS) > 30:
            JOBS.popitem(last=False)

    t = threading.Thread(target=_run_omnet_job, args=(job_id, req), daemon=True)
    t.start()
    return {"job_id": job_id, "status": "queued"}


@app.get("/api/omnetpp/jobs")
def list_jobs():
    with JOBS_LOCK:
        return {"jobs": [{k: v for k, v in j.items() if k != "logs"} for j in reversed(JOBS.values())]}


@app.get("/api/omnetpp/jobs/{job_id}")
def get_job(job_id: str):
    with JOBS_LOCK:
        if job_id not in JOBS:
            raise HTTPException(status_code=404, detail="Job not found")
        return JOBS[job_id]


@app.get("/api/omnetpp/results")
def list_omnetpp_results():
    return {"results": summarize_results_dir(str(RESULTS_DIR))}


@app.get("/api/omnetpp/results/{config_name}")
def get_omnetpp_result(config_name: str):
    scas = sorted(glob.glob(str(RESULTS_DIR / f"{config_name}-#*.sca")))
    vecs = sorted(glob.glob(str(RESULTS_DIR / f"{config_name}-#*.vec")))
    if not scas:
        raise HTTPException(status_code=404, detail=f"No .sca results found for {config_name}")
    metrics = parse_sca(scas[-1])
    timeseries = parse_vec_timeseries(vecs[-1]) if vecs else {}
    return {"config": config_name, "metrics": metrics, "timeseries": timeseries}


@app.get("/api/python/scenarios")
def get_python_scenarios():
    p = PROJECT_ROOT / "configs" / "scenarios.json"
    return json.loads(p.read_text(encoding="utf-8"))


@app.post("/api/python/run")
def execute_python_sim(req: PythonRunRequest):
    cfg = config_from_dict(req.params)
    rows, metrics = run_python_sim(cfg)
    return {"metrics": metrics, "trace": rows}


@app.post("/api/m06/schedule")
def run_m06_scheduler(compute_us: float = 50.0, deadline_us: float = 500.0, gcl_cycle_us: float = 1000.0):
    from m06_scheduler import ScheduleSpec, solve_schedule, write_omnetpp_schedule_ini
    spec = ScheduleSpec(compute_time_us=compute_us, deadline_us=deadline_us, gcl_cycle_us=gcl_cycle_us)
    report = solve_schedule(spec)
    write_omnetpp_schedule_ini(report, SIM_DIR / "m06_auto_schedule.ini")
    return report


@app.post("/api/calibrate")
def run_plant_calibration():
    from calibrate_plant import calibrate, generate_synthetic_bench_csv, load_measured, write_calibrated_ini
    bench_csv = PROJECT_ROOT / "sample_results" / "bench_measured.csv"
    gt = generate_synthetic_bench_csv(bench_csv)
    measured = load_measured(bench_csv)
    params, rmse_before, rmse_after = calibrate(measured)
    write_calibrated_ini(params, rmse_before, rmse_after, SIM_DIR / "calibrated_plant.ini")
    return {
        "rmse_before_mm": round(rmse_before, 4),
        "rmse_after_mm": round(rmse_after, 4),
        "improvement_pct": round((1.0 - rmse_after / max(1e-9, rmse_before)) * 100.0, 2),
        "calibrated_params": params,
        "synthetic_ground_truth": gt,
    }
