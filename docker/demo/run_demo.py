#!/usr/bin/env python3
"""Run the navigation episodes of Table I (IROS 2024 paper) headless and compare with the paper."""
import csv
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import yaml

WS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DEMO = os.path.join(WS, "docker", "demo")
SCENARIOS = os.environ.get("SCENARIO_DIR", "/opt/scenarios")
METHODS = os.environ.get("METHODS", "mppi_h").split(",")
FIELDS = os.environ.get("FIELDS", "cylinder_garden,maze").split(",")
EPISODES = int(os.environ.get("EPISODES", "1"))
FIRST = int(os.environ.get("FIRST_EPISODE", "0"))
RTF = float(os.environ.get("RTF", "0.5"))
PAPER_PARAMS = os.environ.get("PAPER_PARAMS", "0") == "1"  # MPPI-H with the values printed in the paper
LIMIT = 120.0  # s of simulated time, authors' agenda_small.yaml
TIRE_RADIUS = 0.2  # m
WHEELS = ("fl", "fr", "rl", "rr")

METRICS = ("cost", "calc_ms", "steer_rate", "wheel_acc", "length_m", "time_s", "success_pct")
# Table I of the paper, same order as METRICS
PAPER = {
    "cylinder_garden": {
        "mppi_3d_a": (3241.7, 24.1, 4.5, 5.03, 51.9, 36.4, 76), "mppi_3d_b": (1900.5, 23.0, 3.1, 3.36, 46.0, 41.3, 89),
        "mppi_4d": (1455.8, 27.6, 3.6, 4.08, 40.8, 38.4, 100), "mppi_h": (2425.4, 26.6, 4.0, 4.98, 42.6, 31.2, 99)},
    "maze": {
        "mppi_3d_a": (10030.4, 19.7, 6.0, 6.02, 72.1, 49.6, 33), "mppi_3d_b": (3918.8, 19.9, 3.6, 3.77, 64.8, 55.9, 58),
        "mppi_4d": (2452.3, 24.0, 5.0, 4.85, 55.2, 52.1, 98), "mppi_h": (2887.6, 21.0, 3.5, 4.02, 55.3, 44.8, 96)},
}


def make_world(field, out):
    """Copy the upstream world with a slower real-time update rate; physics step and world are unchanged."""
    source = os.path.join(WS, "src/simulation/gazebo/world_handler/world", field + ".world")
    with open(source) as stream:
        text = stream.read()
    text, count = re.subn(r"<real_time_update_rate>[^<]*<", "<real_time_update_rate>%g<" % (1000.0 * RTF), text)
    if count != 1:
        raise RuntimeError("unexpected physics block in " + source)
    path = os.path.join(out, field + ".world")
    with open(path, "w") as stream:
        stream.write(text)
    return path


def paper_params(field, out):
    """mppi_h.yaml with the paper's values: lambda 250 (Table II), switching thresholds 0.3 (eq. 19), and mode 1 as in
    Table I: MPPI-3D(a) in Cylinder Garden, MPPI-3D(b) in Maze (the variance of the released file)."""
    with open(os.path.join(WS, "src/control/mppi_h/config/mppi_h.yaml")) as stream:
        config = yaml.safe_load(stream)
    config["mode_selector"].update(yaw_error_threshold=0.3, dist_error_threshold=0.3)
    config["controller"]["mode1"].update(param_lambda=250.0)
    if field == "cylinder_garden":
        config["controller"]["mode1"].update(name="[mode 1] mppi_3d_a", sigma=[1.0, 1.0, 0.78])
    config["controller"]["mode2"].update(param_lambda=250.0)
    path = os.path.join(out, "mppi_h_paper_%s.yaml" % field)
    with open(path, "w") as stream:
        yaml.safe_dump(config, stream)
    return path


def stop(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(40)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


def run_episode(method, field, episode, world, out):
    name = "%s_%s_%04d" % (field, method, episode)
    base = os.path.join(out, name)
    scenario = os.path.join(SCENARIOS, "episode_%04d.yaml" % episode)
    if os.path.exists(base + ".json"):
        os.remove(base + ".json")
    launch = ["roslaunch", os.path.join(DEMO, "headless.launch"), "workspace:=" + WS, "field:=" + field,
              "world_file:=" + world, "local_planner:=" + method]
    if PAPER_PARAMS:
        launch.append("mppi_h_param_path:=" + paper_params(field, out))
    start = time.time()
    with open(base + ".log", "w") as log:
        sim = subprocess.Popen(launch, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        node = None
        try:
            time.sleep(8)
            node = subprocess.Popen([sys.executable, os.path.join(DEMO, "episode_node.py"), scenario, base + ".csv",
                                     base + ".json", str(LIMIT)], stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True)
            node.wait(60 + (LIMIT + 20) / RTF * 2)
        except subprocess.TimeoutExpired:
            print("[demo] %s: wall-clock limit" % name)
        finally:
            if node is not None:
                stop(node)
            stop(sim)
    if not os.path.exists(base + ".json"):
        return {"name": name, "status": "no_result", "goals": 0, "ok": False, "touched": {}, "wall": time.time() - start}
    with open(base + ".json") as stream:
        result = json.load(stream)
    result.update(measure(base + ".csv"), name=name, ok=result["status"] == "all_goals", wall=time.time() - start)
    return result


def measure(path):
    with open(path) as stream:
        rows = list(csv.DictReader(stream))
    col = {k: np.array([float(r[k]) for r in rows]) for k in rows[0] if k != "mode"}
    dt = np.diff(col["stamp"])
    keep = dt > 1e-6
    steer = [np.abs((np.diff(col["cmd_steer_" + w]) + np.pi) % (2 * np.pi) - np.pi)[keep] / dt[keep] for w in WHEELS]
    wheel = [np.abs(np.diff(col["cmd_rotor_" + w]))[keep] * TIRE_RADIUS / dt[keep] for w in WHEELS]
    return {
        "cost": float(col["state_cost"].mean()), "calc_ms": float(col["calc_time_ms"].mean()),
        "steer_rate": float(np.mean(steer)), "wheel_acc": float(np.mean(wheel)),
        "length_m": float(np.hypot(np.diff(col["global_x"]), np.diff(col["global_y"])).sum()),
        "time_s": float(col["stamp"][-1] - col["stamp"][0]), "period_ms": float(1000 * np.median(dt)),
        "period_p95_ms": float(1000 * np.percentile(dt, 95)),
        "mode_4d_pct": 100.0 * float(np.mean(["4d" in r["mode"] for r in rows])),
    }


def summarize(results):
    table = {}
    for field in FIELDS:
        for method in METHODS:
            runs = results[field, method]
            good = [r for r in runs if r["ok"]]
            row = {k: float(np.mean([r[k] for r in good])) if good else float("nan") for k in METRICS[:-1]}
            row["success_pct"] = 100.0 * len(good) / len(runs)
            row["touch"] = sum(bool(r["touched"]) for r in runs)
            table[field, method] = row
            print("[demo] %-15s %-9s ours : " % (field, method)
                  + " ".join("%s=%.1f" % (k, row[k]) for k in METRICS)
                  + "  (%d/%d episodes, %d with obstacle contact)" % (len(good), len(runs), row["touch"]))
            print("[demo] %-15s %-9s paper: " % (field, method)
                  + " ".join("%s=%.1f" % kv for kv in zip(METRICS, PAPER[field][method])))
    return table


def check(table):
    """Pass criteria fixed before the first run; the ones that need missing methods are skipped."""
    ok = True
    for field in FIELDS:
        def get(method, key, where=field):
            return table[where, method][key]
        tests = []
        if "mppi_h" in METHODS:
            ref = PAPER[field]["mppi_h"][METRICS.index("time_s")]
            tests.append(("P1 MPPI-H success >= 90 %", get("mppi_h", "success_pct") >= 90))
            tests.append(("P2 MPPI-H time within 20 % of paper", abs(get("mppi_h", "time_s") / ref - 1) <= 0.2))
            if {"mppi_4d", "mppi_3d_b"} <= set(METHODS):
                tests.append(("P3 MPPI-H faster than MPPI-4D and MPPI-3D(b)",
                              get("mppi_h", "time_s") < min(get("mppi_4d", "time_s"), get("mppi_3d_b", "time_s"))))
        if {"mppi_4d", "mppi_3d_a"} <= set(METHODS):
            tests.append(("P4 MPPI-4D success >= MPPI-3D(a) and shorter path",
                          get("mppi_4d", "success_pct") >= get("mppi_3d_a", "success_pct")
                          and get("mppi_4d", "length_m") < get("mppi_3d_a", "length_m")))
        for name, passed in tests:
            print("[demo] %-15s %-52s %s" % (field, name, "ok" if passed else "NOT MET"))
            ok = ok and passed
    return ok


def main():
    out = os.environ.get("OUT_DIR") or tempfile.mkdtemp(prefix="mppi_demo_")
    os.makedirs(out, exist_ok=True)
    os.environ.setdefault("ROS_LOG_DIR", tempfile.mkdtemp(prefix="ros_log_"))
    print("[demo] methods=%s fields=%s episodes=%d..%d RTF=%g results in %s"
          % (METHODS, FIELDS, FIRST, FIRST + EPISODES - 1, RTF, out))
    results = {}
    for episode in range(FIRST, FIRST + EPISODES):
        for field in FIELDS:
            world = make_world(field, out)
            for method in METHODS:
                res = run_episode(method, field, episode, world, out)
                results.setdefault((field, method), []).append(res)
                print("[demo] " + " ".join("%s=%s" % (k, "%.1f" % v if isinstance(v, float) else v)
                                           for k, v in sorted(res.items()) if k != "name") + " " + res["name"])
    passed = check(summarize(results))
    print("[demo] RESULT: %s" % ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
