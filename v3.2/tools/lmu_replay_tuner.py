#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LMU_Data 离线回放与 A/B 调参分析器 (v3.0)
- 支持读取 .jsonl.gz 或 .jsonl 录制文件；
- 默认离线批量分析模式：统计 1/2/3 级预抱死占比、前/后轮锁死、失控掏空次数、Re-bite 次数与四马达分位数；
- 支持 --compare params_a.json params_b.json 一键 A/B 对比；
- 支持 --live-hw 实时将离线录制帧输出到 Xbox 手柄四马达，不开游戏即可调参。
"""

import argparse
import gzip
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from LMUXboxHaptics import (
    DEFAULT_PARAMS,
    TelemetryFrame,
    XboxControllerDriver,
    XboxHapticsEngine,
)


def load_recording(path):
    opener = gzip.open if path.endswith(".gz") else open
    frames = []
    with opener(path, "rt", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                frames.append(json.loads(line))
    return frames


def percentile(vals, p):
    if not vals:
        return 0.0
    s = sorted(vals)
    idx = min(len(s) - 1, max(0, int(round((len(s) - 1) * p))))
    return s[idx]


def analyze_recording(raw_frames, params, live_hw=False, speed_scale=1.0):
    eng = XboxHapticsEngine()
    driver = XboxControllerDriver() if live_hw else None
    if driver:
        driver.init_in_worker_thread()

    stages = {0: 0, 1: 0, 2: 0, 3: 0}
    front_locks = 0
    rear_locks = 0
    loss_events = 0
    rebite_events = 0
    prev_dd = "IN_CONTROL"
    prev_rebite_active = False

    lm_list, rm_list, lt_list, rt_list = [], [], [], []
    prev_t = None

    try:
        for idx, d in enumerate(raw_frames):
            f = TelemetryFrame.from_dict(d)
            t = float(d.get("t_wall", f.elapsed_time if f.elapsed_time > 0 else idx * 0.01))
            dt = 0.01 if prev_t is None else max(0.002, min(0.05, t - prev_t))
            prev_t = t

            lm, rm, lt, rt = eng.compute(f, params, t, dt)
            stages[eng.brake_stage] = stages.get(eng.brake_stage, 0) + 1
            if eng.full_lock_level > 0.01:
                front_locks += 1
            if eng.rear_full_lock_level > 0.01 or eng.rear_pre_lock_level > 0.01:
                rear_locks += 1
            if eng.dd_state == "LOST_GRIP" and prev_dd != "LOST_GRIP":
                loss_events += 1
            prev_dd = eng.dd_state

            rb_now = (t < eng.rebite_until)
            if rb_now and not prev_rebite_active:
                rebite_events += 1
            prev_rebite_active = rb_now

            lm_list.append(lm)
            rm_list.append(rm)
            lt_list.append(lt)
            rt_list.append(rt)

            if driver:
                driver.set_vibration(lm, rm, lt, rt, in_game_driving=True)
                time.sleep(dt / max(0.2, speed_scale))
    finally:
        if driver:
            driver.close()

    total = max(1, len(raw_frames))
    return {
        "frames": len(raw_frames),
        "stage_pct": {k: round(v / total * 100.0, 2) for k, v in stages.items()},
        "front_full_lock_frames": front_locks,
        "rear_lock_frames": rear_locks,
        "dd_loss_events": loss_events,
        "dd_rebite_events": rebite_events,
        "p95_motors": {
            "LM": round(percentile(lm_list, 0.95), 3),
            "RM": round(percentile(rm_list, 0.95), 3),
            "LT": round(percentile(lt_list, 0.95), 3),
            "RT": round(percentile(rt_list, 0.95), 3),
        },
    }


def main():
    parser = argparse.ArgumentParser(description="LMU 离线遥测回放与 A/B 调参分析器")
    parser.add_argument("recording", help="录制文件路径 (.jsonl.gz 或 .jsonl)")
    parser.add_argument("--params", default="", help="单个参数 JSON 文件路径")
    parser.add_argument("--compare", nargs=2, metavar=("PARAMS_A", "PARAMS_B"), help="A/B 对比两套参数 JSON")
    parser.add_argument("--live-hw", action="store_true", help="实时驱动 Xbox 手柄四马达回放")
    parser.add_argument("--speed", type=float, default=1.0, help="实时回放倍速 (默认 1.0)")
    args = parser.parse_args()

    frames = load_recording(args.recording)
    print(f"已加载录制文件: {args.recording} ({len(frames)} 帧)")

    if args.compare:
        pa = dict(DEFAULT_PARAMS)
        pb = dict(DEFAULT_PARAMS)
        with open(args.compare[0], "r", encoding="utf-8") as f:
            pa.update(json.load(f))
        with open(args.compare[1], "r", encoding="utf-8") as f:
            pb.update(json.load(f))
        res_a = analyze_recording(frames, pa)
        res_b = analyze_recording(frames, pb)
        print("\n=== 方案 A 结果 ===")
        print(json.dumps(res_a, indent=2, ensure_ascii=False))
        print("\n=== 方案 B 结果 ===")
        print(json.dumps(res_b, indent=2, ensure_ascii=False))
    else:
        p = dict(DEFAULT_PARAMS)
        if args.params:
            with open(args.params, "r", encoding="utf-8") as f:
                p.update(json.load(f))
        res = analyze_recording(frames, p, live_hw=args.live_hw, speed_scale=args.speed)
        print("\n=== 离线回放分析报告 ===")
        print(json.dumps(res, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
