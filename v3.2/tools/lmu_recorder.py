#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LMU_Data 遥测录制与坐标系核对工具 (v3.0)
- 零第三方依赖，复用 LMUXboxHaptics.LmuSharedMemoryReader；
- 监听 LMU_Data_Event 以 ~100Hz 录制为紧凑 .jsonl.gz 文件；
- 录制结束自动打印实车统计与坐标系核对摘要（ax/vx/左右轮荷相关性、FFB/转向柱扭矩极值、最大滑移与侧滑角）。
"""

import argparse
import gzip
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from LMUXboxHaptics import LmuSharedMemoryReader, TelemetryFrame


def summarize_frames(frames):
    if not frames:
        return "未采集到有效驾驶帧。"
    max_spd_kmh = max(f["speed_mps"] * 3.6 for f in frames)
    max_ffb = max(abs(f.get("ffb_torque", 0.0)) for f in frames)
    max_steer_t = max(abs(f.get("steering_shaft_torque", 0.0)) for f in frames)
    grips = [w["grip"] for f in frames for w in f["wheels"] if w["grip"] > 0.01]
    min_grip = min(grips) if grips else 0.0
    max_grip = max(grips) if grips else 0.0

    # 校验 ax 与 (load_R - load_L) 的符号相关性，辅助确认左手/右手坐标系
    same_sign = 0
    opp_sign = 0
    max_slip_ang = 0.0
    for f in frames:
        if f["speed_mps"] > 8.0:
            ang = math.degrees(math.atan2(abs(f["vx"]), max(3.5, abs(f["vz"]))))
            if ang > max_slip_ang:
                max_slip_ang = ang
        ws = f["wheels"]
        load_l = ws[0]["load"] + ws[2]["load"]
        load_r = ws[1]["load"] + ws[3]["load"]
        if abs(f["ax"]) > 3.0 and (load_l + load_r) > 1000.0:
            diff = load_r - load_l
            if diff * f["ax"] > 0:
                same_sign += 1
            elif diff * f["ax"] < 0:
                opp_sign += 1

    lines = [
        f"有效驾驶帧数: {len(frames)}",
        f"车辆 / 赛道: {frames[-1].get('car_name')} / {frames[-1].get('track_name')}",
        f"最高车速: {max_spd_kmh:.1f} km/h | 最大侧滑角: {max_slip_ang:.1f}°",
        f"FFBTorque 峰值: {max_ffb:.3f} | mSteeringShaftTorque 峰值: {max_steer_t:.2f} Nm",
        f"mGripFract 分布: min={min_grip:.3f}, max={max_grip:.3f} (样本数={len(grips)})",
        f"坐标系核对 [ax vs (load_R - load_L)]: 同号={same_sign}, 异号={opp_sign}",
    ]
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description="录制《勒芒终极版》LMU_Data 遥测为 .jsonl.gz")
    parser.add_argument("-o", "--output", default="", help="输出文件路径（默认自动按时间戳命名）")
    parser.add_argument("-d", "--duration", type=float, default=60.0, help="最大录制时长（秒，默认 60s，可随时 Ctrl+C 结束）")
    args = parser.parse_args()

    out_path = args.output
    if not out_path:
        os.makedirs("recordings", exist_ok=True)
        out_path = os.path.join("recordings", f"lmu_rec_{time.strftime('%Y%m%d_%H%M%S')}.jsonl.gz")

    reader = LmuSharedMemoryReader()
    print(f"等待《勒芒终极版》进赛道驾驶... 输出文件: {out_path} (按 Ctrl+C 停止)")
    recorded = []
    last_et = -1.0
    t_start = time.perf_counter()

    try:
        while (time.perf_counter() - t_start) < args.duration:
            frame = reader.read_frame(wait_ms=10)
            if frame and frame.connected and frame.driving and not frame.paused:
                if frame.elapsed_time != last_et:
                    last_et = frame.elapsed_time
                    d = frame.to_dict()
                    d["t_wall"] = round(time.perf_counter() - t_start, 4)
                    recorded.append(d)
                    if len(recorded) % 200 == 0:
                        print(f"已录制 {len(recorded)} 帧 ({frame.car_name} @ {frame.speed_mps*3.6:.0f} km/h)")
            else:
                time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        reader.disconnect()

    if recorded:
        with gzip.open(out_path, "wt", encoding="utf-8") as gz:
            for item in recorded:
                gz.write(json.dumps(item, ensure_ascii=False) + "\n")
        print(f"\n录制完成，已保存至: {out_path}")
    print("\n=== 实车遥测与坐标系核对摘要 ===")
    print(summarize_frames(recorded))


if __name__ == "__main__":
    main()
