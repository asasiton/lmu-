#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
《勒芒终极版》Xbox 手柄专属四马达脉冲扳机力反馈程序 (v3.1 全连续对数线性预抱死 + 速度归一化防误掏空版)
移植并深度改进自 zonda-xu/LMUDualSenseHaptics 开源项目

v3.0 全面架构升级（严格对齐 LMU 官方 SharedMemoryInterface.hpp 与 InternalsPlugin.hpp）：
1. 模块 0（共享内存协议与字段修复）：
   - 修正 track_name (SCORING_OFFSET+0 / v+96)、steer (v+404)、filtered_steer (v+436)、
     clutch (v+412)、abs_active (v+746)、tc_active (v+747) 偏移与语义；
   - 新增 generic.FFBTorque (68, f32)、mSteeringShaftTorque (v+452, f64)、mFilteredBrake (v+428, f64)；
   - 事件名修正为 LMU_Data_Event，SNAPSHOT_SIZE 对齐 324824，采用只读无死锁一致性切片读取与物理帧微分去重。
2. 模块 A（重刹线性三级预抱死 + 后轮/降挡锁死 + ABS 弹脚）：
   - 瞬态主动松刹 120ms 复位窗（修复循迹刹车误屏蔽）；
   - 350ms 降挡监控窗 + rear_pre_lock_sens / downshift_lock_boost，后轮 7.5→17Hz 与前轮 9→26Hz 清晰分辨；
   - 3 级抱死施密特滞回（进 100% / 退 82%）+ 悬空轮/倒车过滤 + 温和 ABS 高频弹脚质感。
3. 模块 B（模拟直驱方向盘三态滞回 + Re-bite 回控脉冲 + 轮荷重心压载）：
   - IN_CONTROL（含极限前 +12% 峰值咬地加成）→ CLIFF_TRANSITION（陡崖泄力 tau=25ms）→ LOST_GRIP（清空掏空）；
   - 救车回控滞回（回落至 68% 且收敛，tau=70ms）+ 55ms 受载外侧握把 Re-bite 咬地顿挫；
   - 优先使用 mTireLoad 左右轮荷差计算弯道重心压载，区分路肩 (surface=5, 32Hz) 与草地/砂石 (2/3/4, 11Hz)。
4. 模块 D（200Hz 稳定节拍 + 线程安全 SharedState + COM 线程亲和性）：
   - winmm.dll timeBeginPeriod(1) 精准 5ms (200Hz) 调度；
   - 后台线程零 Tk 调用、MTA 线程统一重扫、热路径 XInput 降频与蓝牙 HID 8ms 突变优先下发。
"""

import ctypes
from ctypes import wintypes
import json
import math
import os
import struct
import sys
import threading
import time

try:
    import tkinter as tk
    from tkinter import ttk, messagebox
    HAS_TKINTER = True
except ImportError:
    tk = None
    ttk = None
    messagebox = None
    HAS_TKINTER = False

# ==============================================================================
# 第一部分：勒芒终极版共享内存结构与常量定义（100% 对齐官方 SharedMemoryInterface.hpp）
# ==============================================================================

SNAPSHOT_SIZE = 324824
VEHICLE_SIZE = 1888
WHEEL_SIZE = 260
TELEMETRY_OFFSET = 128464
SCORING_OFFSET = 1632
SCORING_VEHICLE_OFFSET = SCORING_OFFSET + 560
SCORING_VEHICLE_SIZE = 584

FILE_MAP_READ = 0x0004
SYNCHRONIZE = 0x00100000

CONFIG_DIR = os.path.join(
    os.environ.get("LOCALAPPDATA", os.path.expanduser("~")),
    "LMUXboxHaptics",
)
CONFIG_PATH = os.path.join(CONFIG_DIR, "profile_xbox_v30.json")
LEGACY_CONFIG_NAMES = (
    "profile_xbox_v29.json",
    "profile_xbox_v28.json",
    "profile_xbox_v27.json",
    "profile_xbox_v26.json",
    "profile_xbox_v25.json",
    "profile_xbox_f125.json",
)
INHERITABLE_GAIN_KEYS = (
    "master_gain",
    "pre_lock_gain",
    "lock_gain",
    "rear_lock_gain",
    "rt_trigger_cap",
    "oversteer_gain",
    "rear_spin_grip_gain",
    "chassis_gain",
    "road_gain",
    "kerb_gain",
    "shift_gain",
    "grip_gain",
    "redline_gain",
)


class WheelData:
    """单个车轮的物理遥测数据（严格对齐 rF2 / LMU TelemWheelV01 260 字节结构）"""
    __slots__ = (
        "rotation", "susp_deflection", "ride_height", "brake_pressure",
        "tire_load", "grip_fract", "lat_patch_vel", "ground_vel",
        "patch_vel", "surface_type", "static_radius_m",
    )

    def __init__(self, rotation=0.0, susp_deflection=0.0, ride_height=0.0,
                 brake_pressure=0.0, tire_load=0.0, grip_fract=1.0,
                 lat_patch_vel=0.0, ground_vel=0.0, patch_vel=0.0,
                 surface_type=0, static_radius_m=0.335):
        self.rotation = rotation                # rad/s (offset 40)
        self.susp_deflection = susp_deflection  # m (offset 0)
        self.ride_height = ride_height          # m (offset 8)
        self.brake_pressure = brake_pressure    # 0..1 (offset 32)
        self.tire_load = tire_load              # N (offset 104)
        self.grip_fract = grip_fract            # 0..1 (offset 112)
        self.lat_patch_vel = lat_patch_vel      # m/s (offset 48)
        self.ground_vel = ground_vel            # m/s (offset 72)
        self.patch_vel = patch_vel              # m/s (offset 56)
        self.surface_type = surface_type        # uint8 (offset 176: 5=rumblestrip, 2/3/4=grass/dirt/gravel)
        self.static_radius_m = static_radius_m  # m (offset 179, cm / 100)


class TelemetryFrame:
    """单帧车辆遥测状态数据（v3.0 补齐官方 SDK 高价值字段）"""
    def __init__(self):
        self.connected = False
        self.driving = False
        self.paused = False
        self.car_name = "未连接"
        self.track_name = "等待游戏运行"
        self.speed_mps = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.ax = 0.0
        self.ay = 0.0
        self.az = 0.0
        self.steer = 0.0                # mUnfilteredSteering (v + 404)
        self.filtered_steer = 0.0       # mFilteredSteering (v + 436)
        self.throttle = 0.0             # mUnfilteredThrottle (v + 388)
        self.brake = 0.0                # mUnfilteredBrake (v + 396)
        self.filtered_brake = 0.0       # mFilteredBrake (v + 428)
        self.clutch = 0.0               # mUnfilteredClutch (v + 412)
        self.ffb_torque = 0.0           # generic.FFBTorque (offset 68, f32)
        self.steering_shaft_torque = 0.0  # mSteeringShaftTorque (v + 452, f64)
        self.gear = 0
        self.rpm = 0.0
        self.max_rpm = 8000.0
        self.abs_active = False         # b[v + 746] != 0
        self.tc_active = False          # b[v + 747] != 0
        self.last_impact_et = 0.0
        self.last_impact_mag = 0.0
        self.elapsed_time = 0.0
        self.version = 0
        self.wheels = [WheelData() for _ in range(4)]

    def to_dict(self):
        return {
            "connected": self.connected,
            "driving": self.driving,
            "paused": self.paused,
            "car_name": self.car_name,
            "track_name": self.track_name,
            "speed_mps": round(self.speed_mps, 4),
            "vx": round(self.vx, 4),
            "vy": round(self.vy, 4),
            "vz": round(self.vz, 4),
            "ax": round(self.ax, 4),
            "ay": round(self.ay, 4),
            "az": round(self.az, 4),
            "steer": round(self.steer, 4),
            "filtered_steer": round(self.filtered_steer, 4),
            "throttle": round(self.throttle, 4),
            "brake": round(self.brake, 4),
            "filtered_brake": round(self.filtered_brake, 4),
            "clutch": round(self.clutch, 4),
            "ffb_torque": round(self.ffb_torque, 4),
            "steering_shaft_torque": round(self.steering_shaft_torque, 4),
            "gear": self.gear,
            "rpm": round(self.rpm, 1),
            "max_rpm": round(self.max_rpm, 1),
            "abs_active": self.abs_active,
            "tc_active": self.tc_active,
            "last_impact_et": round(self.last_impact_et, 4),
            "last_impact_mag": round(self.last_impact_mag, 2),
            "elapsed_time": round(self.elapsed_time, 5),
            "wheels": [
                {
                    "rot": round(w.rotation, 4),
                    "susp": round(w.susp_deflection, 5),
                    "ride": round(w.ride_height, 5),
                    "bp": round(w.brake_pressure, 4),
                    "load": round(w.tire_load, 2),
                    "grip": round(w.grip_fract, 4),
                    "lat_p": round(w.lat_patch_vel, 4),
                    "g_vel": round(w.ground_vel, 4),
                    "p_vel": round(w.patch_vel, 4),
                    "surf": w.surface_type,
                    "rad": round(w.static_radius_m, 4),
                }
                for w in self.wheels
            ],
        }

    @classmethod
    def from_dict(cls, d):
        f = cls()
        f.connected = bool(d.get("connected", True))
        f.driving = bool(d.get("driving", True))
        f.paused = bool(d.get("paused", False))
        f.car_name = str(d.get("car_name", "ReplayCar"))
        f.track_name = str(d.get("track_name", "ReplayTrack"))
        for attr in (
            "speed_mps", "vx", "vy", "vz", "ax", "ay", "az",
            "steer", "filtered_steer", "throttle", "brake", "filtered_brake",
            "clutch", "ffb_torque", "steering_shaft_torque",
            "rpm", "max_rpm", "last_impact_et", "last_impact_mag", "elapsed_time",
        ):
            if attr in d:
                setattr(f, attr, float(d[attr]))
        f.gear = int(d.get("gear", 1))
        f.abs_active = bool(d.get("abs_active", False))
        f.tc_active = bool(d.get("tc_active", False))
        ws = d.get("wheels", [])
        if len(ws) == 4:
            for i, wd in enumerate(ws):
                f.wheels[i] = WheelData(
                    rotation=float(wd.get("rot", 0.0)),
                    susp_deflection=float(wd.get("susp", 0.0)),
                    ride_height=float(wd.get("ride", 0.0)),
                    brake_pressure=float(wd.get("bp", 0.0)),
                    tire_load=float(wd.get("load", 0.0)),
                    grip_fract=float(wd.get("grip", 1.0)),
                    lat_patch_vel=float(wd.get("lat_p", 0.0)),
                    ground_vel=float(wd.get("g_vel", 0.0)),
                    patch_vel=float(wd.get("p_vel", 0.0)),
                    surface_type=int(wd.get("surf", 0)),
                    static_radius_m=float(wd.get("rad", 0.335)),
                )
        return f


# ==============================================================================
# 第二部分：无死锁一致性切片共享内存读取器（对齐 LMU_Data + LMU_Data_Event）
# ==============================================================================

class LmuSharedMemoryReader:
    """
    直接读取勒芒终极版内置共享内存 LMU_Data（v3.0 无死锁只读一致性切片版）：
    - 使用官方事件名 LMU_Data_Event (SYNCHRONIZE)；
    - 仅以只读方式映射 LMU_SharedMemoryLockData (8B)，检查 busy == 0 -> 拷贝约 2.7KB 核心切片
      -> 复核 busy == 0 且 mElapsedTime 一致（最多重试 3 次），彻底避免跨帧撕裂与写锁死锁风险。
    """

    def __init__(self):
        self.is_windows = (sys.platform == "win32")
        self.kernel32 = None
        if self.is_windows:
            self.kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
            self._setup_win32_signatures()

        self.data_map = None
        self.data_ptr = None
        self.lock_map = None
        self.lock_ptr = None
        self.update_event = None

        # 轻量切片缓冲（总计 < 3KB，避免每帧拷贝 324KB）
        self._buf_generic = bytearray(76)
        self._buf_scoring_hdr = bytearray(124)
        self._buf_telem_hdr = bytearray(4)
        self._buf_veh = bytearray(VEHICLE_SIZE)
        self._buf_sveh = bytearray(SCORING_VEHICLE_SIZE)
        self._buf_lock = bytearray(8)
        self._cached_scoring_idx = -1
        self.torn_retries = 0

    def _setup_win32_signatures(self):
        k32 = self.kernel32
        k32.OpenFileMappingW.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.LPCWSTR]
        k32.OpenFileMappingW.restype = wintypes.HANDLE

        k32.MapViewOfFile.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD, wintypes.DWORD, ctypes.c_size_t]
        k32.MapViewOfFile.restype = ctypes.c_void_p

        k32.OpenEventW.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.LPCWSTR]
        k32.OpenEventW.restype = wintypes.HANDLE

        k32.WaitForSingleObject.argtypes = [wintypes.HANDLE, wintypes.DWORD]
        k32.WaitForSingleObject.restype = wintypes.DWORD

        k32.UnmapViewOfFile.argtypes = [ctypes.c_void_p]
        k32.UnmapViewOfFile.restype = wintypes.BOOL

        k32.CloseHandle.argtypes = [wintypes.HANDLE]
        k32.CloseHandle.restype = wintypes.BOOL

    def connect(self):
        if not self.is_windows:
            return False
        if self.data_ptr:
            return True
        try:
            self.data_map = self.kernel32.OpenFileMappingW(FILE_MAP_READ, False, "LMU_Data")
            if not self.data_map:
                self.disconnect()
                return False

            self.data_ptr = self.kernel32.MapViewOfFile(self.data_map, FILE_MAP_READ, 0, 0, SNAPSHOT_SIZE)
            if not self.data_ptr:
                self.disconnect()
                return False

            # 仅只读映射锁标志页，严禁写入 busy=1，彻底杜绝异常退出锁死游戏
            self.lock_map = self.kernel32.OpenFileMappingW(FILE_MAP_READ, False, "LMU_SharedMemoryLockData")
            if self.lock_map:
                self.lock_ptr = self.kernel32.MapViewOfFile(self.lock_map, FILE_MAP_READ, 0, 0, 8)

            # 官方同步事件名：LMU_Data_Event
            self.update_event = self.kernel32.OpenEventW(SYNCHRONIZE, False, "LMU_Data_Event")
            self._cached_scoring_idx = -1
            return True
        except Exception:
            self.disconnect()
            return False

    def disconnect(self):
        if not self.is_windows or not self.kernel32:
            return
        for ptr in (self.data_ptr, self.lock_ptr):
            if ptr:
                try:
                    self.kernel32.UnmapViewOfFile(ptr)
                except Exception:
                    pass
        for h in (self.data_map, self.lock_map, self.update_event):
            if h:
                try:
                    self.kernel32.CloseHandle(h)
                except Exception:
                    pass
        self.data_ptr = None
        self.lock_ptr = None
        self.data_map = None
        self.lock_map = None
        self.update_event = None
        self._cached_scoring_idx = -1

    def _copy_slice(self, dst_ba, src_offset, size):
        ctypes.memmove((ctypes.c_char * size).from_buffer(dst_ba), self.data_ptr + src_offset, size)

    def _is_writer_busy(self) -> bool:
        if not self.lock_ptr:
            return False
        ctypes.memmove((ctypes.c_char * 8).from_buffer(self._buf_lock), self.lock_ptr, 8)
        return self._buf_lock[0] != 0

    def read_frame(self, wait_ms: int = 2):
        """无死锁一致性切片读取最新一帧遥测数据"""
        if not self.data_ptr and not self.connect():
            return None

        try:
            if self.update_event and wait_ms > 0:
                self.kernel32.WaitForSingleObject(self.update_event, wait_ms)

            for attempt in range(3):
                if self._is_writer_busy():
                    self.torn_retries += 1
                    continue

                self._copy_slice(self._buf_generic, 0, 76)
                version = self._read_i32(self._buf_generic, 64)
                if version <= 0:
                    return None

                self._copy_slice(self._buf_telem_hdr, TELEMETRY_OFFSET, 4)
                count = self._buf_telem_hdr[0]
                index = self._buf_telem_hdr[1]
                active = (self._buf_telem_hdr[2] == 1)

                if not active or count == 0 or count > 104 or index >= count:
                    frame = TelemetryFrame()
                    frame.connected = True
                    frame.driving = False
                    frame.version = version
                    return frame

                v_off = TELEMETRY_OFFSET + 4 + index * VEHICLE_SIZE
                self._copy_slice(self._buf_veh, v_off, VEHICLE_SIZE)
                et_before = self._read_f64(self._buf_veh, 12)

                self._copy_slice(self._buf_scoring_hdr, SCORING_OFFSET, 124)
                scount = self._read_i32(self._buf_scoring_hdr, 104)
                if scount < 0 or scount > 104:
                    return None

                slot = self._read_i32(self._buf_veh, 0)
                found_scoring = False
                # 优先命中缓存的评分槽位，避免线性扫 104 车
                if 0 <= self._cached_scoring_idx < scount:
                    q_off = SCORING_VEHICLE_OFFSET + self._cached_scoring_idx * SCORING_VEHICLE_SIZE
                    self._copy_slice(self._buf_sveh, q_off, SCORING_VEHICLE_SIZE)
                    if self._read_i32(self._buf_sveh, 0) == slot and self._buf_sveh[196] == 1:
                        found_scoring = True

                if not found_scoring:
                    for i in range(scount):
                        q_off = SCORING_VEHICLE_OFFSET + i * SCORING_VEHICLE_SIZE
                        self._copy_slice(self._buf_sveh, q_off, SCORING_VEHICLE_SIZE)
                        if self._read_i32(self._buf_sveh, 0) == slot and self._buf_sveh[196] == 1:
                            self._cached_scoring_idx = i
                            found_scoring = True
                            break

                if not found_scoring:
                    return None

                # 读取后复核 busy==0 且 mElapsedTime 未发生跳变，确保无跨帧撕裂
                et_check_buf = bytearray(8)
                self._copy_slice(et_check_buf, v_off + 12, 8)
                et_after = self._read_f64(et_check_buf, 0)
                if self._is_writer_busy() or et_after != et_before:
                    self.torn_retries += 1
                    continue

                return self._parse_slices(
                    self._buf_generic, self._buf_scoring_hdr, self._buf_veh, self._buf_sveh, version
                )
            return None
        except Exception:
            self.disconnect()
            return None

    @staticmethod
    def _read_i32(b, offset):
        return struct.unpack_from("<i", b, offset)[0]

    @staticmethod
    def _read_f32(b, offset):
        val = struct.unpack_from("<f", b, offset)[0]
        return val if math.isfinite(val) else 0.0

    @staticmethod
    def _read_f64(b, offset):
        val = struct.unpack_from("<d", b, offset)[0]
        return val if math.isfinite(val) else 0.0

    @staticmethod
    def _read_str(b, offset, length):
        raw = bytes(b[offset:offset + length])
        zero_idx = raw.find(b"\x00")
        if zero_idx >= 0:
            raw = raw[:zero_idx]
        return raw.decode("utf-8", errors="ignore").strip()

    def _parse_slices(self, gen_b, shdr_b, veh_b, sveh_b, version):
        """按官方 SharedMemoryInterface.hpp / InternalsPlugin.hpp 精确偏移解析"""
        paused = (shdr_b[108] == 9)
        in_realtime = (shdr_b[115] == 1)
        player_controlled = (struct.unpack_from("<b", sveh_b, 197)[0] == 0)
        in_garage = (sveh_b[507] == 1)
        driving = bool(in_realtime and player_controlled and not in_garage and not paused)

        source_time = self._read_f64(veh_b, 12)
        model = self._read_str(veh_b, 796, 30)
        if not model:
            model = self._read_str(veh_b, 32, 64)

        # 修复 1：track_name 读取 ScoringInfoV01.mTrackName (SCORING_OFFSET + 0, 64B)，回退 TelemInfoV01.mTrackName (v + 96)
        track = self._read_str(shdr_b, 0, 64)
        if not track:
            track = self._read_str(veh_b, 96, 64)

        vx = self._read_f64(veh_b, 184)
        vy = self._read_f64(veh_b, 192)
        vz = self._read_f64(veh_b, 200)
        speed = math.sqrt(vx * vx + vy * vy + vz * vz)

        frame = TelemetryFrame()
        frame.connected = True
        frame.driving = driving
        frame.paused = paused
        frame.car_name = model or "未知车辆"
        frame.track_name = track or "未知赛道"
        frame.speed_mps = speed
        frame.vx, frame.vy, frame.vz = vx, vy, vz
        frame.ax = self._read_f64(veh_b, 208)
        frame.ay = self._read_f64(veh_b, 216)
        frame.az = self._read_f64(veh_b, 224)

        # 修复 2 & 3：精准映射 steer (v+404)、filtered_steer (v+436)、clutch (v+412)、filtered_brake (v+428)
        frame.throttle = max(0.0, min(1.0, self._read_f64(veh_b, 388)))
        frame.brake = max(0.0, min(1.0, self._read_f64(veh_b, 396)))
        frame.steer = max(-1.0, min(1.0, self._read_f64(veh_b, 404)))
        frame.clutch = max(0.0, min(1.0, self._read_f64(veh_b, 412)))
        frame.filtered_brake = max(0.0, min(1.0, self._read_f64(veh_b, 428)))
        frame.filtered_steer = max(-1.0, min(1.0, self._read_f64(veh_b, 436)))

        # 新增高价值物理字段：generic.FFBTorque (68, f32) 与 mSteeringShaftTorque (v+452, f64)
        frame.ffb_torque = self._read_f32(gen_b, 68)
        frame.steering_shaft_torque = self._read_f64(veh_b, 452)

        frame.gear = self._read_i32(veh_b, 352)
        frame.rpm = self._read_f64(veh_b, 356)
        frame.max_rpm = max(1000.0, self._read_f64(veh_b, 532))
        frame.last_impact_et = self._read_f64(veh_b, 552)
        frame.last_impact_mag = self._read_f64(veh_b, 560)
        frame.elapsed_time = source_time
        frame.version = version

        # 修复 4：仅读取真实激活位 mABSActive (v+746) 与 mTCActive (v+747)，彻底移除 mABSMax / mTCMax 误判
        frame.abs_active = (veh_b[746] != 0)
        frame.tc_active = (veh_b[747] != 0)

        for i in range(4):
            q = 848 + i * WHEEL_SIZE
            susp = self._read_f64(veh_b, q + 0)
            ride = self._read_f64(veh_b, q + 8)
            b_press = self._read_f64(veh_b, q + 32)
            rot = self._read_f64(veh_b, q + 40)
            lat_p = self._read_f64(veh_b, q + 48)
            p_vel = self._read_f64(veh_b, q + 56)
            g_vel = self._read_f64(veh_b, q + 72)
            load = self._read_f64(veh_b, q + 104)
            grip = self._read_f64(veh_b, q + 112)
            surf = veh_b[q + 176] if (q + 176) < VEHICLE_SIZE else 0
            rad_cm = veh_b[q + 179] if (q + 179) < VEHICLE_SIZE else 0
            rad_m = (rad_cm / 100.0) if (22 <= rad_cm <= 48) else 0.335
            frame.wheels[i] = WheelData(
                rotation=rot,
                susp_deflection=susp,
                ride_height=ride,
                brake_pressure=b_press,
                tire_load=load,
                grip_fract=grip,
                lat_patch_vel=lat_p,
                ground_vel=g_vel,
                patch_vel=p_vel,
                surface_type=surf,
                static_radius_m=rad_m,
            )

        return frame


# ==============================================================================
# 第三部分：四通道底层四马达脉冲扳机直驱引擎（v3.0 COM 线程安全 + 突变优先下发）
# ==============================================================================

class GUID(ctypes.Structure):
    _fields_ = [
        ("Data1", wintypes.DWORD),
        ("Data2", wintypes.WORD),
        ("Data3", wintypes.WORD),
        ("Data4", ctypes.c_ubyte * 8),
    ]

    @classmethod
    def from_parts(cls, d1, d2, d3, *d4):
        return cls(d1, d2, d3, (ctypes.c_ubyte * 8)(*d4))


IID_IGamepadStatics = GUID.from_parts(0x8BBCE529, 0xD49C, 0x39E9, 0x95, 0x60, 0xE4, 0x7D, 0xDE, 0x96, 0xB7, 0xC8)
IID_IGamepadStatics2 = GUID.from_parts(0x42676DC5, 0x0856, 0x47C4, 0x92, 0x13, 0xB3, 0x95, 0x50, 0x4C, 0x3A, 0x3C)
IID_IRawGameControllerStatics = GUID.from_parts(0xEB8D0792, 0xE95A, 0x4B19, 0xAF, 0xC7, 0x0A, 0x59, 0xF8, 0xBF, 0x75, 0x9E)
IID_IGameController = GUID.from_parts(0x1BAF6522, 0x5F64, 0x42C5, 0x82, 0x67, 0xB9, 0xFE, 0x22, 0x15, 0xBF, 0xBD)
IID_IGameInput_v0 = GUID.from_parts(0x11BE2A7E, 0x4254, 0x445A, 0x9C, 0x09, 0xFF, 0xC4, 0x0F, 0x00, 0x69, 0x18)
GUID_DEVINTERFACE_HID = GUID.from_parts(0x4D1E55B2, 0xF16F, 0x11CF, 0x88, 0xCB, 0x00, 0x11, 0x11, 0x00, 0x00, 0x30)

GAMEINPUT_ENABLE_BACKGROUND_INPUT = 0x00000040

DIGCF_PRESENT = 0x00000002
DIGCF_DEVICEINTERFACE = 0x00000010
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
FILE_SHARE_READ = 0x00000001
FILE_SHARE_WRITE = 0x00000002
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value


class SP_DEVICE_INTERFACE_DATA(ctypes.Structure):
    _fields_ = [
        ("cbSize", wintypes.DWORD),
        ("InterfaceClassGuid", GUID),
        ("Flags", wintypes.DWORD),
        ("Reserved", ctypes.c_size_t),
    ]


class HIDD_ATTRIBUTES(ctypes.Structure):
    _fields_ = [
        ("Size", wintypes.ULONG),
        ("VendorID", wintypes.USHORT),
        ("ProductID", wintypes.USHORT),
        ("VersionNumber", wintypes.USHORT),
    ]


class HIDP_CAPS(ctypes.Structure):
    _fields_ = [
        ("Usage", wintypes.USHORT),
        ("UsagePage", wintypes.USHORT),
        ("InputReportByteLength", wintypes.USHORT),
        ("OutputReportByteLength", wintypes.USHORT),
        ("FeatureReportByteLength", wintypes.USHORT),
        ("Reserved", wintypes.USHORT * 17),
        ("NumberLinkCollectionNodes", wintypes.USHORT),
        ("NumberInputButtonCaps", wintypes.USHORT),
        ("NumberInputValueCaps", wintypes.USHORT),
        ("NumberInputDataIndices", wintypes.USHORT),
        ("NumberOutputButtonCaps", wintypes.USHORT),
        ("NumberOutputValueCaps", wintypes.USHORT),
        ("NumberOutputDataIndices", wintypes.USHORT),
        ("NumberFeatureButtonCaps", wintypes.USHORT),
        ("NumberFeatureValueCaps", wintypes.USHORT),
        ("NumberFeatureDataIndices", wintypes.USHORT),
    ]


class WGI_GamepadVibration(ctypes.Structure):
    _fields_ = [
        ("LeftMotor", ctypes.c_double),
        ("RightMotor", ctypes.c_double),
        ("LeftTrigger", ctypes.c_double),
        ("RightTrigger", ctypes.c_double),
    ]


class WGI_GamepadReading(ctypes.Structure):
    _fields_ = [
        ("Timestamp", ctypes.c_uint64),
        ("Buttons", ctypes.c_uint32),
        ("_pad", ctypes.c_uint32),
        ("LeftTrigger", ctypes.c_double),
        ("RightTrigger", ctypes.c_double),
        ("LeftThumbstickX", ctypes.c_double),
        ("LeftThumbstickY", ctypes.c_double),
        ("RightThumbstickX", ctypes.c_double),
        ("RightThumbstickY", ctypes.c_double),
    ]


class GameInputRumbleParams(ctypes.Structure):
    _fields_ = [
        ("lowFrequency", ctypes.c_float),
        ("highFrequency", ctypes.c_float),
        ("leftTrigger", ctypes.c_float),
        ("rightTrigger", ctypes.c_float),
    ]


class GameInputGamepadState(ctypes.Structure):
    _fields_ = [
        ("buttons", ctypes.c_uint32),
        ("leftTrigger", ctypes.c_float),
        ("rightTrigger", ctypes.c_float),
        ("leftThumbstickX", ctypes.c_float),
        ("leftThumbstickY", ctypes.c_float),
        ("rightThumbstickX", ctypes.c_float),
        ("rightThumbstickY", ctypes.c_float),
    ]


class XINPUT_VIBRATION(ctypes.Structure):
    _fields_ = [
        ("wLeftMotorSpeed", ctypes.c_ushort),
        ("wRightMotorSpeed", ctypes.c_ushort),
    ]


class XINPUT_GAMEPAD(ctypes.Structure):
    _fields_ = [
        ("wButtons", ctypes.c_ushort),
        ("bLeftTrigger", ctypes.c_ubyte),
        ("bRightTrigger", ctypes.c_ubyte),
        ("sThumbLX", ctypes.c_short),
        ("sThumbLY", ctypes.c_short),
        ("sThumbRX", ctypes.c_short),
        ("sThumbRY", ctypes.c_short),
    ]


class XINPUT_STATE(ctypes.Structure):
    _fields_ = [
        ("dwPacketNumber", wintypes.DWORD),
        ("Gamepad", XINPUT_GAMEPAD),
    ]


def build_xbox_bt_hid_report_03(lm: float, rm: float, lt: float, rt: float,
                                duration_10ms: int = 35, delay_10ms: int = 0, repeat: int = 0) -> bytes:
    b_lt = max(0, min(100, int(round(lt * 100.0))))
    b_rt = max(0, min(100, int(round(rt * 100.0))))
    b_lm = max(0, min(100, int(round(lm * 100.0))))
    b_rm = max(0, min(100, int(round(rm * 100.0))))
    if b_lt == 0 and b_rt == 0 and b_lm == 0 and b_rm == 0:
        return bytes([0x03, 0x0F, 0, 0, 0, 0, 0, 0, 0])
    return bytes([
        0x03,
        0x0F,
        b_lt,
        b_rt,
        b_lm,
        b_rm,
        max(1, min(255, int(duration_10ms))),
        max(0, min(255, int(delay_10ms))),
        max(0, min(255, int(repeat))),
    ])


def _com_call(obj_ptr, slot_index, restype, *argtypes):
    vtbl_ptr = ctypes.cast(obj_ptr, ctypes.POINTER(ctypes.c_void_p))[0]
    func_addr = ctypes.cast(vtbl_ptr, ctypes.POINTER(ctypes.c_void_p))[slot_index]
    proto = ctypes.WINFUNCTYPE(restype, ctypes.c_void_p, *argtypes)
    return proto(func_addr)


class XboxBluetoothHidBackend:
    """Windows 原生蓝牙 HID 0x03 四马达直驱后端（v3.0 支持 8ms 突变优先下发）"""

    def __init__(self):
        self.is_windows = (sys.platform == "win32")
        self._setupapi = None
        self._hid = None
        self._kernel32 = None
        self._devices = []
        self._last_scan = 0.0
        self._last_write = 0.0
        self._last_pkt = None
        self._last_vals = (0.0, 0.0, 0.0, 0.0)
        self.diag = "未扫描"

        if self.is_windows:
            self._init_dlls()

    def _init_dlls(self):
        try:
            sa = ctypes.WinDLL("setupapi.dll", use_last_error=True)
            hid = ctypes.WinDLL("hid.dll", use_last_error=True)
            k32 = ctypes.WinDLL("kernel32.dll", use_last_error=True)

            sa.SetupDiGetClassDevsW.argtypes = [ctypes.POINTER(GUID), wintypes.LPCWSTR, wintypes.HWND, wintypes.DWORD]
            sa.SetupDiGetClassDevsW.restype = ctypes.c_void_p
            sa.SetupDiEnumDeviceInterfaces.argtypes = [
                ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(GUID),
                wintypes.DWORD, ctypes.POINTER(SP_DEVICE_INTERFACE_DATA)
            ]
            sa.SetupDiEnumDeviceInterfaces.restype = wintypes.BOOL
            sa.SetupDiGetDeviceInterfaceDetailW.argtypes = [
                ctypes.c_void_p, ctypes.POINTER(SP_DEVICE_INTERFACE_DATA),
                ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p
            ]
            sa.SetupDiGetDeviceInterfaceDetailW.restype = wintypes.BOOL
            sa.SetupDiDestroyDeviceInfoList.argtypes = [ctypes.c_void_p]
            sa.SetupDiDestroyDeviceInfoList.restype = wintypes.BOOL

            hid.HidD_GetAttributes.argtypes = [wintypes.HANDLE, ctypes.POINTER(HIDD_ATTRIBUTES)]
            hid.HidD_GetAttributes.restype = wintypes.BOOL
            hid.HidD_GetPreparsedData.argtypes = [wintypes.HANDLE, ctypes.POINTER(ctypes.c_void_p)]
            hid.HidD_GetPreparsedData.restype = wintypes.BOOL
            hid.HidD_FreePreparsedData.argtypes = [ctypes.c_void_p]
            hid.HidD_FreePreparsedData.restype = wintypes.BOOL
            hid.HidP_GetCaps.argtypes = [ctypes.c_void_p, ctypes.POINTER(HIDP_CAPS)]
            hid.HidP_GetCaps.restype = ctypes.c_long
            hid.HidD_SetOutputReport.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.ULONG]
            hid.HidD_SetOutputReport.restype = wintypes.BOOL

            k32.CreateFileW.argtypes = [
                wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
                ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE
            ]
            k32.CreateFileW.restype = wintypes.HANDLE
            k32.WriteFile.argtypes = [
                wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
                ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p
            ]
            k32.WriteFile.restype = wintypes.BOOL
            k32.CloseHandle.argtypes = [wintypes.HANDLE]
            k32.CloseHandle.restype = wintypes.BOOL

            self._setupapi = sa
            self._hid = hid
            self._kernel32 = k32
        except Exception as e:
            self.diag = f"HID加载失败:{e}"

    def close(self):
        if not self._kernel32:
            return
        for h, _, _, _ in self._devices:
            try:
                self._kernel32.CloseHandle(h)
            except Exception:
                pass
        self._devices = []

    def scan(self):
        if not self._setupapi or not self._hid or not self._kernel32:
            return
        self.close()
        found = []
        seen_ids = []
        dev_info = self._setupapi.SetupDiGetClassDevsW(
            ctypes.byref(GUID_DEVINTERFACE_HID), None, None, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE
        )
        if not dev_info or dev_info == INVALID_HANDLE_VALUE:
            self.diag = "HID枚举失败"
            return

        try:
            idx = 0
            detail_cb = 8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6
            while True:
                iface = SP_DEVICE_INTERFACE_DATA()
                iface.cbSize = ctypes.sizeof(SP_DEVICE_INTERFACE_DATA)
                if not self._setupapi.SetupDiEnumDeviceInterfaces(
                    dev_info, None, ctypes.byref(GUID_DEVINTERFACE_HID), idx, ctypes.byref(iface)
                ):
                    break
                idx += 1

                req = wintypes.DWORD(0)
                self._setupapi.SetupDiGetDeviceInterfaceDetailW(
                    dev_info, ctypes.byref(iface), None, 0, ctypes.byref(req), None
                )
                if req.value <= detail_cb:
                    continue

                buf = ctypes.create_string_buffer(req.value)
                ctypes.memmove(buf, ctypes.byref(wintypes.DWORD(detail_cb)), 4)
                if not self._setupapi.SetupDiGetDeviceInterfaceDetailW(
                    dev_info, ctypes.byref(iface), buf, req.value, None, None
                ):
                    continue

                path = ctypes.wstring_at(ctypes.addressof(buf) + 4)
                h = self._kernel32.CreateFileW(
                    path,
                    GENERIC_READ | GENERIC_WRITE,
                    FILE_SHARE_READ | FILE_SHARE_WRITE,
                    None,
                    OPEN_EXISTING,
                    0,
                    None,
                )
                if h == INVALID_HANDLE_VALUE or not h:
                    continue

                attrs = HIDD_ATTRIBUTES()
                attrs.Size = ctypes.sizeof(HIDD_ATTRIBUTES)
                ok_attr = self._hid.HidD_GetAttributes(h, ctypes.byref(attrs))
                ppd = ctypes.c_void_p(0)
                caps = HIDP_CAPS()
                ok_caps = False
                if self._hid.HidD_GetPreparsedData(h, ctypes.byref(ppd)) and ppd.value:
                    if self._hid.HidP_GetCaps(ppd, ctypes.byref(caps)) >= 0:
                        ok_caps = True
                    self._hid.HidD_FreePreparsedData(ppd)

                if ok_attr and ok_caps:
                    is_gamepad = (caps.UsagePage == 0x01 and caps.Usage in (0x04, 0x05))
                    if caps.OutputReportByteLength == 9 and (attrs.VendorID == 0x045E or is_gamepad):
                        found.append((h, attrs.VendorID, attrs.ProductID, caps.OutputReportByteLength))
                        seen_ids.append(f"{attrs.VendorID:04X}:{attrs.ProductID:04X}")
                        continue
                    elif attrs.VendorID == 0x045E and is_gamepad:
                        seen_ids.append(f"{attrs.VendorID:04X}:{attrs.ProductID:04X}(out={caps.OutputReportByteLength})")

                self._kernel32.CloseHandle(h)
        finally:
            self._setupapi.SetupDiDestroyDeviceInfoList(dev_info)

        self._devices = found
        if found:
            self.diag = f"蓝牙HID已就绪({','.join(seen_ids)})"
        elif seen_ids:
            self.diag = f"有线/接收器({','.join(seen_ids)})"
        else:
            self.diag = "未发现蓝牙HID"

    def write(self, lm: float, rm: float, lt: float, rt: float, force: bool = False) -> bool:
        if not self.is_windows or not self._kernel32:
            return False

        now = time.perf_counter()
        if not self._devices and (now - self._last_scan > 1.5):
            self._last_scan = now
            self.scan()
        if not self._devices:
            return False

        pkt = build_xbox_bt_hid_report_03(lm, rm, lt, rt)
        is_zero = (pkt[2] == 0 and pkt[3] == 0 and pkt[4] == 0 and pkt[5] == 0)
        max_delta = max(
            abs(lm - self._last_vals[0]),
            abs(rm - self._last_vals[1]),
            abs(lt - self._last_vals[2]),
            abs(rt - self._last_vals[3]),
        )
        # 突变优先下发：归零/松刹静音/失控掏空 (|delta|>0.35) 允许缩短至 8ms，常规节流 18ms
        min_interval = 0.008 if (is_zero or max_delta > 0.35) else 0.018
        if not force and not is_zero and self._last_pkt == pkt and (now - self._last_write < 0.12):
            return True
        if not force and (now - self._last_write < min_interval):
            return True

        buf = (ctypes.c_ubyte * len(pkt))(*pkt)
        written = wintypes.DWORD(0)
        ok_any = False
        alive = []
        last_err = 0

        for dev in self._devices:
            h, vid, pid, out_len = dev
            ok = bool(self._kernel32.WriteFile(h, buf, len(pkt), ctypes.byref(written), None))
            if not ok:
                last_err = ctypes.get_last_error()
                ok = bool(self._hid.HidD_SetOutputReport(h, buf, len(pkt)))
                if not ok:
                    last_err = ctypes.get_last_error()
            if ok:
                ok_any = True
                alive.append(dev)
            else:
                try:
                    self._kernel32.CloseHandle(h)
                except Exception:
                    pass

        self._devices = alive
        if ok_any:
            self._last_write = now
            self._last_pkt = pkt
            self._last_vals = (lm, rm, lt, rt)
            return True
        else:
            self.diag = f"蓝牙HID失败(err={last_err})"
            return False


class XboxControllerDriver:
    """四通道自适应 Xbox 四马达脉冲扳机驱动器（v3.0 线程亲和性安全 + XInput 热路径降频）"""

    def __init__(self):
        self.is_windows = (sys.platform == "win32")
        self.mode = "正在初始化四马达引擎..."
        self.diag_text = "等待后台驱动线程初始化..."
        self.connected = False
        self.trigger_motor_active = False
        self.active_backend = "NONE"
        self.preferred_backend = "AUTO"
        self.hw_lt = 0.0
        self.hw_rt = 0.0
        self.active_slots = []

        self._lock = threading.Lock()
        self._worker_initialized = False
        self._rescan_requested = False
        self._last_xinput_poll = 0.0
        self._xinput = None
        self._hid_bt = XboxBluetoothHidBackend()

        self._combase = None
        self._wgi_cookie = ctypes.c_void_p(0)
        self._pad_statics = ctypes.c_void_p(0)
        self._pad_statics2 = ctypes.c_void_p(0)
        self._raw_statics = ctypes.c_void_p(0)
        self._wgi_gamepads = []
        self._last_wgi_scan = 0.0
        self._wgi_diag = "未初始化"

        self._gameinput_dll = None
        self._gameinput = ctypes.c_void_p(0)
        self._gi_cached_device = ctypes.c_void_p(0)
        self._gi_diag = "未初始化"

        if self.is_windows:
            self._init_xinput()

    def init_in_worker_thread(self):
        if not self.is_windows or self._worker_initialized:
            return
        self._worker_initialized = True
        self._hid_bt.scan()
        self._init_gameinput_com()
        self._init_wgi_com()
        self._refresh_diag_text()

    def request_rescan(self):
        """由 UI 线程安全置位，交由已初始化 MTA COM 的工作线程执行重扫"""
        self._rescan_requested = True

    def _run_pending_rescan(self):
        if not self._rescan_requested:
            return
        self._rescan_requested = False
        self._last_wgi_scan = 0.0
        self._hid_bt._last_scan = 0.0
        self._hid_bt.scan()
        self._scan_wgi_gamepads()
        self._refresh_diag_text()

    def _refresh_diag_text(self):
        slots = ",".join(str(s) for s in self.active_slots) if self.active_slots else "无"
        self.diag_text = f"HID:{self._hid_bt.diag} | GI:{self._gi_diag} | WGI:{self._wgi_diag} | XInput:[{slots}]"

    def _init_xinput(self):
        for name in ("xinput1_4.dll", "xinput1_3.dll", "xinput9_1_0.dll"):
            try:
                dll = ctypes.WinDLL(name)
                dll.XInputSetState.argtypes = [wintypes.DWORD, ctypes.POINTER(XINPUT_VIBRATION)]
                dll.XInputSetState.restype = wintypes.DWORD
                dll.XInputGetState.argtypes = [wintypes.DWORD, ctypes.POINTER(XINPUT_STATE)]
                dll.XInputGetState.restype = wintypes.DWORD
                self._xinput = dll
                break
            except Exception:
                continue

    def _init_wgi_com(self):
        try:
            cb = ctypes.WinDLL("combase.dll")
            cb.RoInitialize.argtypes = [ctypes.c_int]
            cb.RoInitialize.restype = ctypes.c_long
            cb.CoIncrementMTAUsage.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
            cb.CoIncrementMTAUsage.restype = ctypes.c_long
            cb.WindowsCreateString.argtypes = [wintypes.LPCWSTR, ctypes.c_uint32, ctypes.POINTER(ctypes.c_void_p)]
            cb.WindowsCreateString.restype = ctypes.c_long
            cb.WindowsDeleteString.argtypes = [ctypes.c_void_p]
            cb.WindowsDeleteString.restype = ctypes.c_long
            cb.RoGetActivationFactory.argtypes = [ctypes.c_void_p, ctypes.POINTER(GUID), ctypes.POINTER(ctypes.c_void_p)]
            cb.RoGetActivationFactory.restype = ctypes.c_long

            hr_ro = cb.RoInitialize(1)
            cb.CoIncrementMTAUsage(ctypes.byref(self._wgi_cookie))

            hstr_pad = ctypes.c_void_p(0)
            cls_pad = "Windows.Gaming.Input.Gamepad"
            hr_f = -1
            if cb.WindowsCreateString(cls_pad, len(cls_pad), ctypes.byref(hstr_pad)) >= 0 and hstr_pad.value:
                hr_f = cb.RoGetActivationFactory(hstr_pad, ctypes.byref(IID_IGamepadStatics), ctypes.byref(self._pad_statics))
                cb.WindowsDeleteString(hstr_pad)

            if self._pad_statics.value:
                qi = _com_call(self._pad_statics, 0, ctypes.c_long, ctypes.POINTER(GUID), ctypes.POINTER(ctypes.c_void_p))
                qi(self._pad_statics, ctypes.byref(IID_IGamepadStatics2), ctypes.byref(self._pad_statics2))

            hstr_raw = ctypes.c_void_p(0)
            cls_raw = "Windows.Gaming.Input.RawGameController"
            if cb.WindowsCreateString(cls_raw, len(cls_raw), ctypes.byref(hstr_raw)) >= 0 and hstr_raw.value:
                cb.RoGetActivationFactory(hstr_raw, ctypes.byref(IID_IRawGameControllerStatics), ctypes.byref(self._raw_statics))
                cb.WindowsDeleteString(hstr_raw)

            self._combase = cb
            if not self._pad_statics.value:
                self._wgi_diag = f"工厂失败(0x{hr_f & 0xFFFFFFFF:08X})"
            else:
                self._wgi_diag = f"工厂就绪(ro=0x{hr_ro & 0xFFFFFFFF:08X})"
                self._scan_wgi_gamepads()
        except Exception as e:
            self._combase = None
            self._wgi_diag = f"异常:{e}"

    def _scan_wgi_gamepads(self):
        if not self._combase:
            return
        found = []
        hr_pads = 0
        raw_count = 0

        if self._pad_statics.value:
            try:
                vec = ctypes.c_void_p(0)
                get_pads = _com_call(self._pad_statics, 10, ctypes.c_long, ctypes.POINTER(ctypes.c_void_p))
                hr_pads = get_pads(self._pad_statics, ctypes.byref(vec))
                if hr_pads >= 0 and vec.value:
                    count = ctypes.c_uint32(0)
                    get_size = _com_call(vec, 7, ctypes.c_long, ctypes.POINTER(ctypes.c_uint32))
                    get_at = _com_call(vec, 6, ctypes.c_long, ctypes.c_uint32, ctypes.POINTER(ctypes.c_void_p))
                    if get_size(vec, ctypes.byref(count)) >= 0:
                        for i in range(count.value):
                            pad = ctypes.c_void_p(0)
                            if get_at(vec, i, ctypes.byref(pad)) >= 0 and pad.value:
                                found.append(pad)
                    rel = _com_call(vec, 2, ctypes.c_ulong)
                    rel(vec)
            except Exception as e:
                self._wgi_diag = f"枚举异常:{e}"
                return

        if not found and self._raw_statics.value and self._pad_statics2.value:
            try:
                raw_vec = ctypes.c_void_p(0)
                get_raws = _com_call(self._raw_statics, 10, ctypes.c_long, ctypes.POINTER(ctypes.c_void_p))
                if get_raws(self._raw_statics, ctypes.byref(raw_vec)) >= 0 and raw_vec.value:
                    count = ctypes.c_uint32(0)
                    get_size = _com_call(raw_vec, 7, ctypes.c_long, ctypes.POINTER(ctypes.c_uint32))
                    get_at = _com_call(raw_vec, 6, ctypes.c_long, ctypes.c_uint32, ctypes.POINTER(ctypes.c_void_p))
                    from_gc = _com_call(self._pad_statics2, 6, ctypes.c_long, ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p))
                    if get_size(raw_vec, ctypes.byref(count)) >= 0:
                        raw_count = count.value
                        for i in range(count.value):
                            raw_ctrl = ctypes.c_void_p(0)
                            if get_at(raw_vec, i, ctypes.byref(raw_ctrl)) >= 0 and raw_ctrl.value:
                                gc = ctypes.c_void_p(0)
                                qi = _com_call(raw_ctrl, 0, ctypes.c_long, ctypes.POINTER(GUID), ctypes.POINTER(ctypes.c_void_p))
                                if qi(raw_ctrl, ctypes.byref(IID_IGameController), ctypes.byref(gc)) >= 0 and gc.value:
                                    pad = ctypes.c_void_p(0)
                                    if from_gc(self._pad_statics2, gc, ctypes.byref(pad)) >= 0 and pad.value:
                                        found.append(pad)
                                    rel_gc = _com_call(gc, 2, ctypes.c_ulong)
                                    rel_gc(gc)
                                rel_raw = _com_call(raw_ctrl, 2, ctypes.c_ulong)
                                rel_raw(raw_ctrl)
                    rel_vec = _com_call(raw_vec, 2, ctypes.c_ulong)
                    rel_vec(raw_vec)
            except Exception:
                pass

        if found:
            for old_pad in self._wgi_gamepads:
                try:
                    rel = _com_call(old_pad, 2, ctypes.c_ulong)
                    rel(old_pad)
                except Exception:
                    pass
            self._wgi_gamepads = found
            self._wgi_diag = f"就绪(手柄={len(found)})"
        else:
            self._wgi_diag = f"空(pads=0,raw={raw_count},hr=0x{hr_pads & 0xFFFFFFFF:08X})"

    def _init_gameinput_com(self):
        for dll_name in ("GameInput.dll", "GameInputRedist.dll"):
            try:
                dll = ctypes.WinDLL(dll_name)
                dll.GameInputCreate.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
                dll.GameInputCreate.restype = ctypes.c_long
                gi_raw = ctypes.c_void_p(0)
                hr = dll.GameInputCreate(ctypes.byref(gi_raw))
                if hr >= 0 and gi_raw.value:
                    gi_v0 = ctypes.c_void_p(0)
                    qi = _com_call(gi_raw, 0, ctypes.c_long, ctypes.POINTER(GUID), ctypes.POINTER(ctypes.c_void_p))
                    hr_qi = qi(gi_raw, ctypes.byref(IID_IGameInput_v0), ctypes.byref(gi_v0))
                    rel_raw = _com_call(gi_raw, 2, ctypes.c_ulong)
                    rel_raw(gi_raw)
                    if hr_qi >= 0 and gi_v0.value:
                        self._gameinput_dll = dll
                        self._gameinput = gi_v0
                        try:
                            set_policy = _com_call(gi_v0, 21, None, ctypes.c_uint32)
                            set_policy(gi_v0, GAMEINPUT_ENABLE_BACKGROUND_INPUT)
                            self._gi_diag = f"{dll_name} v0后台模式就绪"
                        except Exception:
                            self._gi_diag = f"{dll_name} v0就绪"
                        break
                    else:
                        self._gi_diag = f"{dll_name}非v0(0x{hr_qi & 0xFFFFFFFF:08X})"
                else:
                    self._gi_diag = f"{dll_name}失败(0x{hr & 0xFFFFFFFF:08X})"
            except Exception:
                continue
        if self._gi_diag == "未初始化":
            self._gi_diag = "未安装GameInput"

    def _write_gameinput_vibration(self, lm: float, rm: float, lt: float, rt: float) -> bool:
        if not self._gameinput.value:
            return False
        try:
            reading = ctypes.c_void_p(0)
            get_reading = _com_call(
                self._gameinput, 4, ctypes.c_long,
                ctypes.c_uint32, ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p)
            )
            hr = get_reading(self._gameinput, 0x00040000, None, ctypes.byref(reading))
            if hr >= 0 and reading.value:
                gstate = GameInputGamepadState()
                get_state = _com_call(reading, 18, ctypes.c_bool, ctypes.POINTER(GameInputGamepadState))
                if get_state(reading, ctypes.byref(gstate)):
                    if gstate.leftTrigger > self.hw_lt:
                        self.hw_lt = float(gstate.leftTrigger)
                    if gstate.rightTrigger > self.hw_rt:
                        self.hw_rt = float(gstate.rightTrigger)

                device = ctypes.c_void_p(0)
                get_dev = _com_call(reading, 6, None, ctypes.POINTER(ctypes.c_void_p))
                get_dev(reading, ctypes.byref(device))
                if device.value:
                    if self._gi_cached_device.value and self._gi_cached_device.value != device.value:
                        try:
                            rel_old = _com_call(self._gi_cached_device, 2, ctypes.c_ulong)
                            rel_old(self._gi_cached_device)
                        except Exception:
                            pass
                    self._gi_cached_device = device
                rel_read = _com_call(reading, 2, ctypes.c_ulong)
                rel_read(reading)

            if self._gi_cached_device.value:
                params = GameInputRumbleParams(float(lm), float(rm), float(lt), float(rt))
                set_rumble = _com_call(self._gi_cached_device, 10, None, ctypes.POINTER(GameInputRumbleParams))
                set_rumble(self._gi_cached_device, ctypes.byref(params))
                self._gi_diag = "后台四马达运行中(v0+0x40)"
                return True
            else:
                self._gi_diag = f"等待按键激活(hr=0x{hr & 0xFFFFFFFF:08X})"
                return False
        except Exception as e:
            self._gi_diag = f"异常:{e}"
            return False

    def _write_wgi_vibration(self, lm: float, rm: float, lt: float, rt: float) -> bool:
        if not self._combase:
            return False

        now = time.perf_counter()
        if not self._wgi_gamepads and (now - self._last_wgi_scan > 0.35):
            self._last_wgi_scan = now
            self._scan_wgi_gamepads()

        if not self._wgi_gamepads:
            return False

        vib = WGI_GamepadVibration(lm, rm, lt, rt)
        reading = WGI_GamepadReading()
        success_any = False
        valid_pads = []
        last_hr = 0

        for pad in self._wgi_gamepads:
            try:
                get_reading = _com_call(pad, 8, ctypes.c_long, ctypes.POINTER(WGI_GamepadReading))
                hr_r = get_reading(pad, ctypes.byref(reading))
                if hr_r >= 0:
                    if reading.LeftTrigger > self.hw_lt:
                        self.hw_lt = reading.LeftTrigger
                    if reading.RightTrigger > self.hw_rt:
                        self.hw_rt = reading.RightTrigger

                put_vib = _com_call(pad, 7, ctypes.c_long, WGI_GamepadVibration)
                hr = put_vib(pad, vib)
                last_hr = hr
                if hr >= 0:
                    success_any = True
                    valid_pads.append(pad)
            except Exception as e:
                self._wgi_diag = f"写入异常:{e}"
                continue

        self._wgi_gamepads = valid_pads
        if success_any:
            self._wgi_diag = f"运行中(手柄={len(valid_pads)},需前台焦点)"
        else:
            self._wgi_diag = f"失败(0x{last_hr & 0xFFFFFFFF:08X})"
        return success_any

    def set_vibration(self, left_motor, right_motor, left_trigger, right_trigger,
                      pure_trigger_only=False, in_game_driving=False):
        lm = max(0.0, min(1.0, float(left_motor)))
        rm = max(0.0, min(1.0, float(right_motor)))
        lt = max(0.0, min(1.0, float(left_trigger)))
        rt = max(0.0, min(1.0, float(right_trigger)))

        if not self.is_windows:
            self.connected = False
            self.mode = "当前非 Windows 环境（演示模拟模式）"
            return False

        with self._lock:
            self._run_pending_rescan()
            self.hw_lt = 0.0
            self.hw_rt = 0.0

            # 热路径降开销：HID/GI 激活且正在游戏中驾驶时，XInput 仅按 5Hz 心跳轮询
            now = time.perf_counter()
            need_xinput_poll = (
                (not in_game_driving)
                or (self.active_backend not in ("HID", "GI"))
                or (now - self._last_xinput_poll >= 0.20)
            )
            if self._xinput is not None and need_xinput_poll:
                self._last_xinput_poll = now
                active_xinput = []
                state = XINPUT_STATE()
                for user_idx in range(4):
                    if self._xinput.XInputGetState(user_idx, ctypes.byref(state)) == 0:
                        active_xinput.append(user_idx + 1)
                        cur_lt = state.Gamepad.bLeftTrigger / 255.0
                        cur_rt = state.Gamepad.bRightTrigger / 255.0
                        if cur_lt > self.hw_lt:
                            self.hw_lt = cur_lt
                        if cur_rt > self.hw_rt:
                            self.hw_rt = cur_rt
                self.active_slots = active_xinput
            else:
                active_xinput = self.active_slots

            if self.preferred_backend == "HID":
                order = ("HID", "GI", "WGI")
            elif self.preferred_backend == "GAMEINPUT":
                order = ("GI", "HID", "WGI")
            elif self.preferred_backend == "WGI":
                order = ("WGI", "GI", "HID")
            else:
                order = ("HID", "GI", "WGI")

            ok_backend = None
            for ch in order:
                if ch == "HID" and self._hid_bt.write(lm, rm, lt, rt):
                    ok_backend = "HID"
                    break
                elif ch == "GI" and self._write_gameinput_vibration(lm, rm, lt, rt):
                    ok_backend = "GI"
                    break
                elif ch == "WGI" and self._write_wgi_vibration(lm, rm, lt, rt):
                    ok_backend = "WGI"
                    break

            self._refresh_diag_text()

            if ok_backend is not None:
                self.connected = True
                self.trigger_motor_active = True
                self.active_backend = ok_backend
                names = {
                    "HID": "蓝牙 HID 0x03 硬件直驱（支持全屏后台震动）",
                    "GI": "GameInput 后台四马达直驱（支持全屏后台震动）",
                    "WGI": "WGI 前台四马达（切回游戏会静音，建议用 GameInput 或蓝牙）",
                }
                self.mode = f"已激活 {names[ok_backend]}"
                return True

            self.trigger_motor_active = False
            self.active_backend = "XINPUT" if active_xinput else "NONE"

            if self._xinput is not None and active_xinput:
                if pure_trigger_only:
                    vib = XINPUT_VIBRATION(0, 0)
                    for slot in active_xinput:
                        self._xinput.XInputSetState(slot - 1, ctypes.byref(vib))
                    self.connected = True
                    self.mode = "⚠ 仅 XInput 双马达在线（请按手柄任意键激活 GameInput/WGI）"
                    return False
                else:
                    vib = XINPUT_VIBRATION(
                        int(round(lm * 65535)),
                        int(round(rm * 65535))
                    )
                    for slot in active_xinput:
                        self._xinput.XInputSetState(slot - 1, ctypes.byref(vib))
                    self.connected = True
                    self.mode = "⚠ 仅 XInput 双握把在线（请按手柄任意键唤醒四马达）"
                    return True

            self.connected = False
            self.mode = "未检测到 Xbox 手柄（请确认手柄已开启）"
            return False

    def stop(self):
        if not self.is_windows:
            return
        with self._lock:
            try:
                self._hid_bt.write(0.0, 0.0, 0.0, 0.0, force=True)
                self._write_gameinput_vibration(0.0, 0.0, 0.0, 0.0)
                self._write_wgi_vibration(0.0, 0.0, 0.0, 0.0)
                if self._xinput:
                    vib = XINPUT_VIBRATION(0, 0)
                    for user_idx in range(4):
                        self._xinput.XInputSetState(user_idx, ctypes.byref(vib))
            except Exception:
                pass

    def close(self):
        self.stop()
        with self._lock:
            if self._gi_cached_device.value:
                try:
                    rel = _com_call(self._gi_cached_device, 2, ctypes.c_ulong)
                    rel(self._gi_cached_device)
                except Exception:
                    pass
                self._gi_cached_device = ctypes.c_void_p(0)
            self._hid_bt.close()


# ==============================================================================
# 第四部分：v3.0 物理引擎（微分去重 + 三级滞回预抱死 + 降挡锁死 + ABS + 直驱三态 Re-bite）
# ==============================================================================

def clamp01(x):
    return 0.0 if x < 0.0 else (1.0 if x > 1.0 else x)


def soft_mix(a, b):
    a = clamp01(a)
    b = clamp01(b)
    return 1.0 - (1.0 - a) * (1.0 - b)


def lift_deadzone(x, floor=0.14):
    x = clamp01(x)
    if x <= 0.025:
        return 0.0
    return clamp01(floor + (1.0 - floor) * x)


class XboxHapticsEngine:
    """
    v3.0 物理力反馈引擎：
    - 物理微分去重：仅当 frame.elapsed_time 推进时更新滑移率导数/轮减速度导数/悬挂速度/侧滑角导数，
      杜绝 200Hz 循环对 100Hz 遥测重复帧求导稀释前瞻信号；
    - 模块 A：瞬态主动松刹 120ms 复位窗、350ms 降挡监控窗、前后轮独立频段 (9→26Hz vs 7.5→17Hz)、
      3 级抱死施密特滞回 (进 100% / 退 82%)、悬空轮 (<150N) 与倒车过滤、ABS 高频弹脚；
    - 模块 B：IN_CONTROL / CLIFF_TRANSITION / LOST_GRIP 三态直驱滞回状态机、非对称平滑
      (tau_drop=25ms / tau_recover=70ms)、55ms 受载外侧 Re-bite 回控脉冲、mTireLoad 真实轮荷压载、
      路肩 (surface=5) 与草地/砂石 (2/3/4) 纹理细分。
    """

    def __init__(self):
        self.prev_gear = None
        self.shift_until = 0.0
        self.downshift_watch_until = 0.0
        self.release_mute_until = 0.0

        self.prev_impact_et = 0.0
        self.impact_until = 0.0
        self.impact_strength = 0.0
        self.prev_susp = [0.0, 0.0, 0.0, 0.0]
        self.susp_vels = [0.0, 0.0, 0.0, 0.0]
        self.prev_ay = 0.0
        self.vert_comp = 0.0

        # 物理微分去重与前瞻状态量
        self.last_elapsed_time = -1.0
        self.prev_speed = 0.0
        self.prev_brake = 0.0
        self.brake_rate_ema = 0.0
        self.prev_v_wheel = [0.0, 0.0, 0.0, 0.0]
        self.prev_brake_slip = [0.0, 0.0, 0.0, 0.0]
        self.slip_rate_ema = [0.0, 0.0, 0.0, 0.0]
        self.decel_excess_ema = [0.0, 0.0, 0.0, 0.0]
        self.prev_slip_angle = 0.0
        self.slip_angle_rate_ema = 0.0

        # 3 级抱死施密特滞回锁存 + 起振加速
        self.front_full_lock_latched = False
        self.rear_full_lock_latched = False
        self.prev_pre_lock_active = False
        self.lt_kick_until = 0.0
        self.lt_pulse_phase = 0.0

        # 直驱三态状态机 + Re-bite 回控脉冲
        self.dd_state = "IN_CONTROL"  # IN_CONTROL / CLIFF_TRANSITION / LOST_GRIP
        self.grip_control_factor = 1.0
        self.rebite_until = 0.0
        self.rebite_side = 0.0  # -1=左外侧受载, +1=右外侧受载

        self.wheel_radius = [0.335, 0.335, 0.335, 0.335]
        self.radius_calibrated = [False, False, False, False]
        self.last_car_name = ""

        # 实时监控读数
        self.front_slip_pct = 0.0
        self.rear_brake_slip_pct = 0.0
        self.pred_lock_slip_pct = 0.0
        self.rear_spin_slip_pct = 0.0
        self.slip_angle_deg = 0.0
        self.pred_slip_angle_deg = 0.0
        self.lat_g = 0.0
        self.brake_stage = 0

        self.pre_lock_level = 0.0
        self.full_lock_level = 0.0
        self.rear_pre_lock_level = 0.0
        self.rear_full_lock_level = 0.0
        self.pre_spin_level = 0.0
        self.full_spin_level = 0.0
        self.oversteer_level = 0.0
        self.understeer_level = 0.0
        self.chassis_load_level = 0.0
        self.shift_level = 0.0
        self.redline_level = 0.0
        self.road_left = 0.0
        self.road_right = 0.0

        self.lt_source = "待机"
        self.rt_source = "护手安静待机"
        self.grip_source = "车身平稳"

    def _reset_radius_if_car_changed(self, frame: TelemetryFrame):
        if frame.car_name and frame.car_name != self.last_car_name:
            self.last_car_name = frame.car_name
            for i in range(4):
                r = frame.wheels[i].static_radius_m
                self.wheel_radius[i] = r if (0.24 <= r <= 0.46) else 0.335
                self.radius_calibrated[i] = False
                self.prev_brake_slip[i] = 0.0
                self.slip_rate_ema[i] = 0.0
                self.decel_excess_ema[i] = 0.0
                self.prev_v_wheel[i] = 0.0
                self.susp_vels[i] = 0.0
            self.last_elapsed_time = -1.0
            self.prev_speed = frame.speed_mps
            self.prev_brake = frame.brake
            self.prev_slip_angle = 0.0
            self.slip_angle_rate_ema = 0.0
            self.front_full_lock_latched = False
            self.rear_full_lock_latched = False
            self.dd_state = "IN_CONTROL"
            self.grip_control_factor = 1.0

    def _update_wheel_radii(self, frame: TelemetryFrame):
        """防误吸收四轮轮径自校准：直行、无刹车、非松油降挡、低纵向加减速且同轴轮速一致"""
        speed = frame.speed_mps
        if speed < 12.0 or frame.brake > 0.01 or frame.throttle < 0.05 or abs(frame.ax) > 2.0:
            return
        az_abs = abs(frame.az) if abs(frame.az) < 80.0 else 0.0
        if az_abs > 1.8:
            return
        for axle_l, axle_r in ((0, 1), (2, 3)):
            if axle_l == 2 and frame.throttle > 0.65:
                continue
            wl = abs(frame.wheels[axle_l].rotation)
            wr = abs(frame.wheels[axle_r].rotation)
            if wl > 25.0 and wr > 25.0 and abs(wl - wr) / max(wl, wr) < 0.015:
                for i, omega in ((axle_l, wl), (axle_r, wr)):
                    est_r = speed / omega
                    if 0.24 <= est_r <= 0.48:
                        if not self.radius_calibrated[i]:
                            self.wheel_radius[i] = est_r
                            self.radius_calibrated[i] = True
                        else:
                            self.wheel_radius[i] = 0.96 * self.wheel_radius[i] + 0.04 * est_r

    def compute(self, frame: TelemetryFrame, params: dict, now: float, dt: float):
        if not frame or not frame.connected or not frame.driving or frame.paused:
            self.front_slip_pct = self.rear_brake_slip_pct = self.pred_lock_slip_pct = 0.0
            self.rear_spin_slip_pct = self.slip_angle_deg = self.pred_slip_angle_deg = self.lat_g = 0.0
            self.grip_control_factor = 1.0
            self.dd_state = "IN_CONTROL"
            self.brake_stage = 0
            self.front_full_lock_latched = self.rear_full_lock_latched = False
            self.pre_lock_level = self.full_lock_level = 0.0
            self.rear_pre_lock_level = self.rear_full_lock_level = 0.0
            self.pre_spin_level = self.full_spin_level = 0.0
            self.oversteer_level = self.understeer_level = self.chassis_load_level = 0.0
            self.shift_level = self.redline_level = self.road_left = self.road_right = 0.0
            self.prev_pre_lock_active = False
            self.lt_kick_until = 0.0
            self.rebite_until = 0.0
            self.lt_source = "非驾驶状态"
            self.rt_source = "护手待机"
            self.grip_source = "非驾驶状态"
            return 0.0, 0.0, 0.0, 0.0

        self._reset_radius_if_car_changed(frame)
        self._update_wheel_radii(frame)

        safe_dt = max(0.001, min(0.05, dt))

        # 物理微分去重：仅在 elapsed_time 推进（或离线演示 elapsed_time==0）时更新物理导数
        if frame.elapsed_time > 0.0:
            if self.last_elapsed_time < 0.0 or frame.elapsed_time < self.last_elapsed_time:
                is_new_physics_frame = True
                telem_dt = safe_dt
                self.last_elapsed_time = frame.elapsed_time
            elif frame.elapsed_time > self.last_elapsed_time + 1e-6:
                is_new_physics_frame = True
                telem_dt = max(0.002, min(0.05, frame.elapsed_time - self.last_elapsed_time))
                self.last_elapsed_time = frame.elapsed_time
            else:
                is_new_physics_frame = False
                telem_dt = safe_dt
        else:
            is_new_physics_frame = True
            telem_dt = safe_dt

        speed = max(0.0, frame.speed_mps)
        brake = max(frame.brake, frame.filtered_brake) if frame.filtered_brake > 0.0 else frame.brake
        throttle = frame.throttle

        vx = frame.vx if abs(frame.vx) < 120.0 else 0.0
        vz = frame.vz if abs(frame.vz) < 140.0 else 0.0
        ax = frame.ax if abs(frame.ax) < 80.0 else 0.0
        ay = frame.ay if abs(frame.ay) < 80.0 else 0.0
        self.lat_g = abs(ax) / 9.81

        # 换挡与 350ms 降挡监控窗检测
        if self.prev_gear is not None and frame.gear != self.prev_gear:
            if frame.gear > 0:
                self.shift_until = now + 0.070
            if frame.gear >= 1 and frame.gear < self.prev_gear and speed > 6.0:
                self.downshift_watch_until = now + 0.350
        self.prev_gear = frame.gear
        self.shift_level = 1.0 if now < self.shift_until else 0.0
        in_downshift_window = (now < self.downshift_watch_until)

        # 悬空轮检测（仅在存在真实轮荷数据 max_load > 300N 时启用，避免离线仿真无轮荷被误过滤）
        loads = [max(0.0, w.tire_load) for w in frame.wheels]
        has_valid_loads = (max(loads) > 300.0)
        wheel_grounded = [(loads[i] >= 150.0) if has_valid_loads else True for i in range(4)]

        # 1. 仅在新物理帧更新刹车速率、滑移导数、轮减速度超额、侧滑角导数与悬挂速度
        v_wheels = [abs(frame.wheels[i].rotation) * self.wheel_radius[i] for i in range(4)]
        grounded_front_v = [v_wheels[i] for i in (0, 1) if wheel_grounded[i]]
        v_front_ref = max(grounded_front_v) if grounded_front_v else max(v_wheels[0], v_wheels[1])

        inst_brake_slips = [0.0, 0.0, 0.0, 0.0]
        if frame.gear >= 0 and speed > 3.5:
            for i in range(4):
                if not wheel_grounded[i]:
                    inst_brake_slips[i] = 0.0
                    continue
                slip_vs_car = max(0.0, (speed - v_wheels[i]) / speed)
                if i >= 2 and v_front_ref > 5.0:
                    slip_vs_front = max(0.0, (v_front_ref - v_wheels[i]) / v_front_ref)
                    inst_brake_slips[i] = max(slip_vs_car, slip_vs_front * 0.95)
                else:
                    inst_brake_slips[i] = slip_vs_car

        if speed > 5.0:
            self.slip_angle_deg = math.degrees(math.atan2(abs(vx), max(3.5, abs(vz))))
        else:
            self.slip_angle_deg = 0.0

        if is_new_physics_frame:
            raw_brake_rate = max(-10.0, min(10.0, (brake - self.prev_brake) / telem_dt))
            b_alpha = min(1.0, telem_dt / 0.018)
            self.brake_rate_ema = (1.0 - b_alpha) * self.brake_rate_ema + b_alpha * raw_brake_rate
            self.prev_brake = brake

            if self.brake_rate_ema < -0.55:
                self.release_mute_until = now + 0.120

            car_decel = max(0.0, (self.prev_speed - speed) / telem_dt) if self.prev_speed > 1.0 else 0.0
            self.prev_speed = speed

            ema_alpha = min(1.0, telem_dt / 0.022)
            for i in range(4):
                raw_rate = max(-4.0, min(4.0, (inst_brake_slips[i] - self.prev_brake_slip[i]) / telem_dt))
                self.slip_rate_ema[i] = (1.0 - ema_alpha) * self.slip_rate_ema[i] + ema_alpha * raw_rate
                self.prev_brake_slip[i] = inst_brake_slips[i]

                wheel_decel = max(0.0, (self.prev_v_wheel[i] - v_wheels[i]) / telem_dt) if self.prev_v_wheel[i] > 1.0 else 0.0
                self.prev_v_wheel[i] = v_wheels[i]
                raw_excess = min(50.0, max(0.0, wheel_decel - car_decel))
                self.decel_excess_ema[i] = (1.0 - ema_alpha) * self.decel_excess_ema[i] + ema_alpha * raw_excess

                if now < self.release_mute_until and raw_rate <= 0.0:
                    self.slip_rate_ema[i] = min(0.0, self.slip_rate_ema[i])
                    self.decel_excess_ema[i] = 0.0

            raw_ang_rate = max(-120.0, min(120.0, (self.slip_angle_deg - self.prev_slip_angle) / telem_dt))
            self.slip_angle_rate_ema = (1.0 - ema_alpha) * self.slip_angle_rate_ema + ema_alpha * raw_ang_rate
            self.prev_slip_angle = self.slip_angle_deg

            for i in range(4):
                cur_s = frame.wheels[i].susp_deflection
                self.susp_vels[i] = min(2.5, abs(cur_s - self.prev_susp[i]) / telem_dt)
                self.prev_susp[i] = cur_s

            ay_jerk = min(28.0, abs(ay - self.prev_ay))
            self.prev_ay = ay
            self.vert_comp = clamp01((ay_jerk - 1.0) / 9.0) if speed > 5.0 else 0.0

        # 2. 前瞻刹车滑移率计算（前轮 + 后轮降挡增益）
        lookahead_sec = max(0.0, min(0.25, params.get("lock_lookahead_ms", 110.0) / 1000.0))
        rear_pre_sens = max(0.5, params.get("rear_pre_lock_sens", 1.20))
        downshift_boost = max(1.0, params.get("downshift_lock_boost", 1.35)) if in_downshift_window else 1.0
        in_release_mute = (now < self.release_mute_until)

        pred_brake_slips = [0.0, 0.0, 0.0, 0.0]
        for i in range(4):
            slip_i = inst_brake_slips[i]
            if not wheel_grounded[i]:
                continue
            rate_pos = max(0.0, self.slip_rate_ema[i])
            if in_release_mute and rate_pos <= 0.02:
                pred_brake_slips[i] = slip_i
                continue

            if speed > 4.5 and (slip_i >= 0.015 or (i >= 2 and in_downshift_window and self.decel_excess_ema[i] > 2.5)):
                eff_look = lookahead_sec * (downshift_boost if i >= 2 else 1.0)
                decel_th = 2.5 if (i >= 2 and in_downshift_window) else 3.5
                rate_boost = rate_pos * eff_look
                decel_boost = clamp01((self.decel_excess_ema[i] - decel_th) / 20.0) * 0.08 * (1.0 if lookahead_sec > 0.01 else 0.0)
                pred_val = slip_i + rate_boost + decel_boost
                if i >= 2:
                    pred_val *= rear_pre_sens
                pred_brake_slips[i] = clamp01(pred_val)
            else:
                pred_brake_slips[i] = slip_i

        max_front_inst = max(inst_brake_slips[0], inst_brake_slips[1])
        max_front_pred = max(pred_brake_slips[0], pred_brake_slips[1])
        max_rear_inst = max(inst_brake_slips[2], inst_brake_slips[3])
        max_rear_pred = max(pred_brake_slips[2], pred_brake_slips[3])

        self.front_slip_pct = clamp01(max_front_inst)
        self.rear_brake_slip_pct = clamp01(max_rear_inst)
        self.pred_lock_slip_pct = clamp01(max(max_front_pred, max_rear_pred))

        pre_lock_start = params.get("pre_lock_threshold", 0.040)
        full_lock_start = params.get("lock_threshold", 0.150)
        if full_lock_start <= pre_lock_start + 0.03:
            full_lock_start = pre_lock_start + 0.03
        full_lock_exit = full_lock_start * 0.82  # 施密特滞回退出线

        # 2a. 前轮三级线性抱死 + 施密特滞回
        front_braking = (frame.gear >= 0) and (
            (brake > 0.03) or (frame.wheels[0].brake_pressure > 0.04) or (frame.wheels[1].brake_pressure > 0.04)
        )
        if front_braking and speed > 3.5:
            if self.front_full_lock_latched:
                if max_front_inst < full_lock_exit:
                    self.front_full_lock_latched = False
            else:
                if max_front_inst >= full_lock_start:
                    self.front_full_lock_latched = True

            if self.front_full_lock_latched:
                raw_lock = (max_front_inst - full_lock_exit) / max(0.08, 0.55 - full_lock_exit)
                self.full_lock_level = clamp01(max(0.75, raw_lock))
                self.pre_lock_level = 1.0
            elif max_front_pred >= pre_lock_start:
                self.full_lock_level = 0.0
                self.pre_lock_level = clamp01((max_front_pred - pre_lock_start) / (full_lock_start - pre_lock_start))
            else:
                self.pre_lock_level = self.full_lock_level = 0.0
        else:
            self.front_full_lock_latched = False
            self.pre_lock_level = self.full_lock_level = 0.0

        # 2b. 后轮刹车 / 降挡锁死 + 施密特滞回
        rear_pre_start = max(0.025, pre_lock_start * 0.90)
        rear_full_start = max(rear_pre_start + 0.03, full_lock_start * 0.92)
        rear_full_exit = rear_full_start * 0.82
        rear_can_lock = (frame.gear >= 0) and (
            (brake > 0.015)
            or (frame.wheels[2].brake_pressure > 0.03)
            or (frame.wheels[3].brake_pressure > 0.03)
            or in_downshift_window
            or (throttle < 0.08 and speed > 6.0)
        )
        if rear_can_lock and speed > 3.5:
            if self.rear_full_lock_latched:
                if max_rear_inst < rear_full_exit:
                    self.rear_full_lock_latched = False
            else:
                if max_rear_inst >= rear_full_start:
                    self.rear_full_lock_latched = True

            if self.rear_full_lock_latched:
                raw_rlock = (max_rear_inst - rear_full_exit) / max(0.08, 0.52 - rear_full_exit)
                self.rear_full_lock_level = clamp01(max(0.78, raw_rlock))
                self.rear_pre_lock_level = 1.0
            elif max_rear_pred >= rear_pre_start:
                self.rear_full_lock_level = 0.0
                self.rear_pre_lock_level = clamp01((max_rear_pred - rear_pre_start) / (rear_full_start - rear_pre_start))
            else:
                self.rear_pre_lock_level = self.rear_full_lock_level = 0.0
        else:
            self.rear_full_lock_latched = False
            self.rear_pre_lock_level = self.rear_full_lock_level = 0.0

        # 瞬态主动松刹静音复位（仅在滑移确实回落且未锁死时生效，绝不误杀循迹后轮锁死）
        if in_release_mute and not self.front_full_lock_latched and max_front_inst < pre_lock_start * 1.15 and max(self.slip_rate_ema[0], self.slip_rate_ema[1]) <= 0.0:
            self.pre_lock_level = 0.0
        if in_release_mute and not self.rear_full_lock_latched and max_rear_inst < rear_pre_start * 1.15 and max(self.slip_rate_ema[2], self.slip_rate_ema[3]) <= 0.0:
            self.rear_pre_lock_level = 0.0

        any_pre_lock = max(self.pre_lock_level, self.rear_pre_lock_level)
        any_full_lock = max(self.full_lock_level, self.rear_full_lock_level)
        if any_pre_lock >= 0.42 and not self.prev_pre_lock_active:
            self.lt_kick_until = now + 0.035
        self.prev_pre_lock_active = (any_pre_lock >= 0.42)
        lt_kick_active = (now < self.lt_kick_until) and (any_pre_lock > 0.01)

        # 3. 后轮油门空转打滑
        rear_spins = []
        for i in (2, 3):
            if wheel_grounded[i] and (speed > 2.0 or throttle > 0.15):
                overspeed = max(0.0, v_wheels[i] - speed)
                rear_spins.append(overspeed / max(speed, 6.0))
            else:
                rear_spins.append(0.0)

        max_rear_spin = max(rear_spins) if rear_spins else 0.0
        self.rear_spin_slip_pct = clamp01(max_rear_spin)

        pre_spin_start = params.get("pre_spin_threshold", 0.06)
        full_spin_start = params.get("spin_threshold", 0.16)
        if full_spin_start <= pre_spin_start + 0.02:
            full_spin_start = pre_spin_start + 0.02

        if throttle > 0.05:
            if max_rear_spin >= full_spin_start:
                raw_spin = (max_rear_spin - full_spin_start) / max(0.08, 0.60 - full_spin_start)
                self.full_spin_level = clamp01(max(0.60, raw_spin))
                self.pre_spin_level = 1.0
            elif max_rear_spin >= pre_spin_start:
                self.full_spin_level = 0.0
                self.pre_spin_level = clamp01((max_rear_spin - pre_spin_start) / (full_spin_start - pre_spin_start))
            else:
                self.pre_spin_level = self.full_spin_level = 0.0
        else:
            self.pre_spin_level = self.full_spin_level = 0.0

        # 4. 【模块 B】模拟直驱方向盘三态滞回状态机 + 非对称平滑 + 55ms Re-bite 回控脉冲
        front_lat_vel = max(
            abs(frame.wheels[0].lat_patch_vel) if (wheel_grounded[0] and abs(frame.wheels[0].lat_patch_vel) < 60.0) else 0.0,
            abs(frame.wheels[1].lat_patch_vel) if (wheel_grounded[1] and abs(frame.wheels[1].lat_patch_vel) < 60.0) else 0.0,
        )
        rear_lat_vel = max(
            abs(frame.wheels[2].lat_patch_vel) if (wheel_grounded[2] and abs(frame.wheels[2].lat_patch_vel) < 60.0) else 0.0,
            abs(frame.wheels[3].lat_patch_vel) if (wheel_grounded[3] and abs(frame.wheels[3].lat_patch_vel) < 60.0) else 0.0,
        )

        # 速度归一化前后轮横向侧偏角（彻底修复高速弯 250km/h 下绝对 m/s 误触发失控掏空！）
        ref_spd = max(12.0, speed)
        front_slip_ang_deg = math.degrees(math.atan2(front_lat_vel, ref_spd)) if speed > 6.0 else 0.0
        rear_slip_ang_deg = math.degrees(math.atan2(rear_lat_vel, ref_spd)) if speed > 6.0 else 0.0

        # 可选 mGripFract 低抓地辅助（雨地/冷胎时温和收紧泄力角）
        valid_grips = [frame.wheels[i].grip_fract for i in range(4) if wheel_grounded[i] and 0.05 < frame.wheels[i].grip_fract <= 1.0]
        min_grip_fract = min(valid_grips) if valid_grips else 1.0
        grip_angle_scale = 0.82 + 0.18 * clamp01(min_grip_fract)

        # 仅在侧滑角超过 4.0°（避开正常高速弯 3°~5° 侧偏角）且快速恶化时叠加上升前瞻
        if self.slip_angle_deg >= 4.0 and self.slip_angle_rate_ema > 4.0:
            self.pred_slip_angle_deg = self.slip_angle_deg + self.slip_angle_rate_ema * 0.085
        else:
            self.pred_slip_angle_deg = self.slip_angle_deg

        # 默认 dd_loss_deg = 11.5°（7.5° 开始进入快失控泄力，11.5° 彻底掏空；正常高速弯 4~6° 稳稳在控！）
        dd_loss_deg = max(8.0, params.get("dd_loss_deg", 11.5)) * grip_angle_scale
        dd_warn_deg = dd_loss_deg * 0.65
        dd_recover_deg = dd_loss_deg * 0.72

        # 失控源 1：车身真实甩尾失控（仅真正开始失控横摆才泄力）
        if speed > 6.0 and self.pred_slip_angle_deg > dd_warn_deg:
            t_ang = clamp01((self.pred_slip_angle_deg - dd_warn_deg) / max(2.0, dd_loss_deg - dd_warn_deg))
            ctrl_angle = (1.0 - t_ang) ** 2.2
        else:
            ctrl_angle = 1.0

        # 失控源 2：后轮速度归一化侧偏角失控（仅在超过 dd_warn_deg 且大于前轮侧偏角时判定为车尾失控）
        if speed > 7.0 and rear_slip_ang_deg > dd_warn_deg and rear_slip_ang_deg > front_slip_ang_deg * 1.10:
            t_rlat = clamp01((rear_slip_ang_deg - dd_warn_deg) / max(2.0, dd_loss_deg - dd_warn_deg))
            ctrl_rear_lat = (1.0 - t_rlat) ** 2.0
        else:
            ctrl_rear_lat = 1.0

        # 失控源 3：常规推头绝不触发失控掏空！仅当极端前轮彻底推直洗出 (>16°) 时温和变轻至 0.35
        if speed > 10.0 and front_slip_ang_deg > 16.0:
            ctrl_understeer = 1.0 - 0.65 * clamp01((front_slip_ang_deg - 16.0) / 8.0)
        else:
            ctrl_understeer = 1.0

        # 失控源 4 & 5：完全抱死滑冰 / 极端后轮失控空转 (>32%)
        ctrl_lockup = 0.0 if any_full_lock > 0.01 else 1.0
        ctrl_spin = (1.0 - clamp01((max_rear_spin - 0.32) / 0.25)) ** 1.8 if max_rear_spin > 0.32 else 1.0

        raw_target_ctrl = min(ctrl_angle, ctrl_rear_lat, ctrl_understeer, ctrl_lockup, ctrl_spin)
        if raw_target_ctrl < 0.06:
            raw_target_ctrl = 0.0

        # 真实轮荷重心左右偏向（-1=左侧受载重，+1=右侧受载重）
        load_l = loads[0] + loads[2]
        load_r = loads[1] + loads[3]
        if load_l + load_r > 500.0:
            load_bias = max(-1.0, min(1.0, (load_r - load_l) / (load_l + load_r) * 2.2))
        else:
            load_bias = max(-1.0, min(1.0, -ax / 15.0))

        # 三态滞回状态机
        if raw_target_ctrl <= 0.08:
            self.dd_state = "LOST_GRIP"
        elif self.dd_state == "LOST_GRIP":
            can_recover = (
                (self.slip_angle_deg <= dd_recover_deg)
                and (self.slip_angle_rate_ema <= 2.0)
                and (any_full_lock < 0.01)
                and (rear_slip_ang_deg <= dd_recover_deg)
                and (max_rear_spin < 0.32)
            )
            if can_recover:
                self.dd_state = "IN_CONTROL"
                self.rebite_until = now + 0.055
                self.rebite_side = load_bias
        else:
            self.dd_state = "CLIFF_TRANSITION" if raw_target_ctrl < 0.92 else "IN_CONTROL"

        effective_target = 0.0 if self.dd_state == "LOST_GRIP" else raw_target_ctrl

        # 非对称平滑：失控下降极快 (tau_drop=25ms)，救车回控稳健平顺 (tau_recover=70ms)
        if effective_target < self.grip_control_factor:
            alpha_ctrl = min(1.0, safe_dt / 0.025)
        else:
            alpha_ctrl = min(1.0, safe_dt / 0.070)
        self.grip_control_factor = (1.0 - alpha_ctrl) * self.grip_control_factor + alpha_ctrl * effective_target
        if self.grip_control_factor < 0.04 and effective_target == 0.0:
            self.grip_control_factor = 0.0

        # 极限前峰值咬地加成 (+12% 沉实自回正感)
        peak_bite_boost = 1.0
        if self.dd_state == "IN_CONTROL" and speed > 8.0 and (0.65 * dd_warn_deg <= self.slip_angle_deg <= dd_warn_deg):
            peak_bite_boost = 1.12

        oversteer_start = 2.8
        if speed > 6.0 and self.slip_angle_deg >= oversteer_start:
            self.oversteer_level = clamp01((self.slip_angle_deg - oversteer_start) / max(2.0, dd_loss_deg - oversteer_start))
        elif speed > 7.0 and rear_lat_vel > 1.3:
            self.oversteer_level = clamp01((rear_lat_vel - 1.3) / 2.8)
        else:
            self.oversteer_level = 0.0

        chassis_gain = params.get("chassis_gain", 1.35)
        if speed > 6.5 and self.lat_g > 0.30:
            self.chassis_load_level = clamp01((self.lat_g - 0.30) / 1.75)
        else:
            self.chassis_load_level = 0.0

        if speed > 8.5 and self.lat_g > 0.75 and self.oversteer_level < 0.35:
            self.understeer_level = clamp01((front_slip_ang_deg - 5.5) / 6.5) if front_slip_ang_deg > 5.5 else 0.0
        else:
            self.understeer_level = 0.0

        # 5. 路面纹理细分：仅 surface==5 触发 32Hz 路肩齿感，2/3/4 (草地/泥地/砂石) 为 11Hz 粗颗粒颠簸
        rpm_ratio = frame.rpm / max(1000.0, frame.max_rpm)
        self.redline_level = clamp01((rpm_ratio - 0.96) / 0.035) if rpm_ratio >= 0.96 else 0.0

        road_gain = params.get("road_gain", 1.25)
        kerb_gain = params.get("kerb_gain", 1.45)

        raw_road_l = clamp01((self.susp_vels[0] * 0.62 + self.susp_vels[2] * 0.38) * 3.8 * road_gain)
        raw_road_r = clamp01((self.susp_vels[1] * 0.62 + self.susp_vels[3] * 0.38) * 3.8 * road_gain)

        kerb_mod = 0.70 + 0.30 * (1.0 if math.sin(2.0 * math.pi * 32.0 * now) >= 0.0 else -1.0)
        offtrack_mod = 0.65 + 0.35 * math.sin(2.0 * math.pi * 11.0 * now)

        on_kerb_l = (frame.wheels[0].surface_type == 5 or frame.wheels[2].surface_type == 5) and speed > 3.0
        on_kerb_r = (frame.wheels[1].surface_type == 5 or frame.wheels[3].surface_type == 5) and speed > 3.0
        on_rough_l = (frame.wheels[0].surface_type in (2, 3, 4) or frame.wheels[2].surface_type in (2, 3, 4)) and speed > 3.0
        on_rough_r = (frame.wheels[1].surface_type in (2, 3, 4) or frame.wheels[3].surface_type in (2, 3, 4)) and speed > 3.0

        kerb_l = clamp01(0.75 * kerb_gain * kerb_mod) if on_kerb_l else 0.0
        kerb_r = clamp01(0.75 * kerb_gain * kerb_mod) if on_kerb_r else 0.0
        rough_l = clamp01(0.55 * road_gain * offtrack_mod) if on_rough_l else 0.0
        rough_r = clamp01(0.55 * road_gain * offtrack_mod) if on_rough_r else 0.0

        self.road_left = clamp01(soft_mix(soft_mix(raw_road_l, kerb_l), rough_l))
        self.road_right = clamp01(soft_mix(soft_mix(raw_road_r, kerb_r), rough_r))

        if frame.last_impact_et > self.prev_impact_et and frame.last_impact_mag > 40.0:
            self.prev_impact_et = frame.last_impact_et
            self.impact_until = now + 0.18
            self.impact_strength = clamp01(frame.last_impact_mag / 1500.0)
        impact_now = self.impact_strength if now < self.impact_until else 0.0

        # 6. 左脉冲扳机 (LT)：0→1→2→3 级线性预抱死（前/后独立频段）+ ABS 高频弹脚
        master = params.get("master_gain", 1.0)
        pre_lock_gain = params.get("pre_lock_gain", 1.05)
        lock_gain = params.get("lock_gain", 1.00)
        rear_lock_gain = params.get("rear_lock_gain", 1.15)
        abs_gain = params.get("abs_gain", 0.55)

        lt_out = 0.0
        travel_mod_front = 0.68 + 0.32 * clamp01(brake)

        if any_full_lock > 0.01 and lock_gain > 0.0:
            self.brake_stage = 3
            is_front = (self.full_lock_level >= self.rear_full_lock_level)
            if is_front:
                lt_out = clamp01(max(0.95, self.full_lock_level) * lock_gain)
                self.lt_source = "3级 · 前轮完全抱死 (100%持续震 · 握把掏空)"
            else:
                lt_out = clamp01(max(0.95, self.rear_full_lock_level) * lock_gain * rear_lock_gain)
                self.lt_source = "3级 · 后轮完全抱死 (100%持续震 · 握把掏空)"
        elif any_pre_lock > 0.01 and pre_lock_gain > 0.0:
            # v3.1 单一连续平滑函数（无分段阶跃）：对数等距 Hz + 连续占空比 + 连续谷底填充 + 平滑梯形波
            is_front = (self.pre_lock_level >= self.rear_pre_lock_level)
            p = clamp01(self.pre_lock_level if is_front else self.rear_pre_lock_level)
            axle_gain = pre_lock_gain if is_front else (pre_lock_gain * rear_lock_gain)
            t_mod = travel_mod_front if is_front else max(0.85, travel_mod_front)

            # 对数等距频率（贴合人手触觉与 Xbox 偏心马达物理带宽）：前轮 6.0 -> 22.0 Hz，后轮 5.0 -> 15.5 Hz
            freq = (6.0 * ((22.0 / 6.0) ** p)) if is_front else (5.0 * ((15.5 / 5.0) ** p))
            # 占空比从 22% 连续拉宽至 100%，与 3 级持续抱死严丝合缝无断层
            duty = 0.22 + 0.78 * (p ** 1.35)
            # 谷底底噪从 0% 平滑抬升至 85%，彻底消除“突然连成一片”的突兀感
            floor_ratio = 0.85 * (p ** 2.2)
            # 峰值振幅从 34% 连续线性爬升至 100%
            amp = clamp01((0.34 + 0.66 * (p ** 0.85)) * t_mod * axle_gain)

            self.lt_pulse_phase = (self.lt_pulse_phase + safe_dt * freq) % 1.0
            # 平滑梯形波（边缘 8% 斜坡），扫频过程丝滑无毛刺
            edge = 0.08
            ph = self.lt_pulse_phase
            if ph < edge:
                env = floor_ratio + (1.0 - floor_ratio) * (ph / edge)
            elif ph < duty:
                env = 1.0
            elif ph < min(1.0, duty + edge):
                env = 1.0 - (1.0 - floor_ratio) * ((ph - duty) / edge)
            else:
                env = floor_ratio
            lt_out = clamp01(amp * env)

            self.brake_stage = 1 if p < 0.50 else 2
            tag = "前轮" if is_front else ("降挡后轮" if in_downshift_window else "后轮")
            self.lt_source = f"线性预抱死 {int(p*100)}% · {tag} ({freq:.1f}Hz / 占空{int(duty*100)}%)"

            if lt_kick_active:
                lt_out = max(lt_out, clamp01(0.82 * axle_gain))
        elif frame.abs_active and brake > 0.05 and abs_gain > 0.01:
            # GT3 等带 ABS 车型：温和 30Hz 高频弹脚微脉冲提示
            self.brake_stage = 1
            abs_wave = 1.0 if ((now * 30.0) % 1.0) < 0.45 else 0.15
            lt_out = clamp01(0.55 * abs_gain * abs_wave)
            self.lt_source = "ABS 介入弹脚提示 (30Hz 温和微脉冲)"
        else:
            self.brake_stage = 0
            self.lt_pulse_phase = 0.0
            self.lt_source = "0级 · 抓地安全 (安静)"

        # 在 1/2 级预抱死期间如果同时触发 ABS，叠加上限保护的细微弹脚质感
        if frame.abs_active and brake > 0.05 and abs_gain > 0.01 and self.brake_stage in (1, 2):
            abs_add = 0.22 * abs_gain * (1.0 if ((now * 30.0) % 1.0) < 0.40 else 0.0)
            lt_out = clamp01(max(lt_out, lt_out + abs_add))

        # 7. 右脉冲扳机 (RT)：长耐力护手模式
        rt_cap = clamp01(params.get("rt_trigger_cap", 0.38))
        rt_out = 0.0
        if self.full_spin_level > 0.25 and rt_cap > 0.01:
            mod_14hz = 0.85 + 0.15 * math.sin(2.0 * math.pi * 14.0 * now)
            rt_out = clamp01(self.full_spin_level * rt_cap * mod_14hz)
            self.rt_source = f"护手轻提示：后轮严重空转 (上限 {int(rt_cap*100)}%)"
        else:
            self.rt_source = "护手安静（车身动态均由握把呈现）"

        # 8. 左右握把马达 (LM + RM)：轮荷重心压载 + 峰值咬地加成 + 三态直驱掏空 + 55ms Re-bite 回弹
        grip_gain = params.get("grip_gain", 1.05)
        oversteer_gain = params.get("oversteer_gain", 1.15)
        rear_spin_grip_gain = params.get("rear_spin_grip_gain", 1.10)
        shift_gain = params.get("shift_gain", 1.00)
        redline_gain = params.get("redline_gain", 0.45)
        rebite_gain = params.get("dd_rebite_gain", 0.75)

        os_lm = os_rm = 0.0
        if self.oversteer_level > 0.04 and oversteer_gain > 0.0:
            base_os = clamp01((0.28 + 0.60 * self.oversteer_level) * oversteer_gain)
            wave_l = 0.80 + 0.20 * math.sin(2.0 * math.pi * 15.0 * now)
            wave_r = 0.80 + 0.20 * math.cos(2.0 * math.pi * 15.0 * now)
            if vx > 0.2:
                os_lm = clamp01(base_os * 0.55 * wave_l)
                os_rm = clamp01(base_os * 1.00 * wave_r)
            elif vx < -0.2:
                os_lm = clamp01(base_os * 1.00 * wave_l)
                os_rm = clamp01(base_os * 0.58 * wave_r)
            else:
                os_lm = clamp01(base_os * 0.78 * wave_l)
                os_rm = clamp01(base_os * 0.82 * wave_r)

        spin_lm = spin_rm = 0.0
        if self.full_spin_level > 0.01 and rear_spin_grip_gain > 0.0:
            spin_mod = 0.82 + 0.18 * math.sin(2.0 * math.pi * 18.0 * now)
            spin_rm = clamp01(max(0.55, self.full_spin_level) * rear_spin_grip_gain * spin_mod)
            spin_lm = clamp01(self.full_spin_level * rear_spin_grip_gain * 0.45)
        elif self.pre_spin_level > 0.01 and rear_spin_grip_gain > 0.0:
            pre_s_mod = 0.80 + 0.20 * math.sin(2.0 * math.pi * 24.0 * now)
            spin_rm = clamp01((0.24 + 0.42 * self.pre_spin_level) * rear_spin_grip_gain * pre_s_mod)

        # 基于 mTireLoad 左右轮荷差（或 ax 回退）的弯道重心沉实压载 + 峰值咬地加成
        load_lm = load_rm = 0.0
        if self.chassis_load_level > 0.02 and chassis_gain > 0.0:
            load_val = clamp01(self.chassis_load_level * chassis_gain * 0.62 * peak_bite_boost)
            w_l = clamp01(0.65 - 0.45 * load_bias)
            w_r = clamp01(0.65 + 0.45 * load_bias)
            load_lm = clamp01(load_val * w_l)
            load_rm = clamp01(load_val * w_r)

        us_lm = us_rm = 0.0
        if self.understeer_level > 0.02 and chassis_gain > 0.0:
            us_mod = 0.80 + 0.20 * math.sin(2.0 * math.pi * 22.0 * now)
            us_val = clamp01(self.understeer_level * chassis_gain * 0.45 * us_mod)
            us_lm = clamp01(us_val * clamp01(0.60 - 0.35 * load_bias))
            us_rm = clamp01(us_val * clamp01(0.60 + 0.35 * load_bias))

        comp_lm = clamp01(self.vert_comp * 0.52 * road_gain)
        comp_rm = clamp01(self.vert_comp * 0.35 * road_gain)
        redline_rm = clamp01(self.redline_level * redline_gain * 0.42 * (0.75 + 0.25 * math.sin(2.0 * math.pi * 28.0 * now)))
        shift_lm = clamp01(self.shift_level * 0.85 * shift_gain)
        shift_rm = clamp01(self.shift_level * 0.65 * shift_gain)

        # 55ms 救车回控 Re-bite 受载外侧干脆回弹顿挫
        rebite_lm = rebite_rm = 0.0
        if now < self.rebite_until and rebite_gain > 0.01:
            rb_val = clamp01(0.82 * rebite_gain)
            if self.rebite_side <= -0.15:
                rebite_lm = rb_val
                rebite_rm = rb_val * 0.35
            elif self.rebite_side >= 0.15:
                rebite_lm = rb_val * 0.35
                rebite_rm = rb_val
            else:
                rebite_lm = rebite_rm = rb_val * 0.75

        raw_body_l = soft_mix(raw_road_l * grip_gain, comp_lm)
        raw_body_l = soft_mix(raw_body_l, kerb_l * grip_gain)
        raw_body_l = soft_mix(raw_body_l, rough_l * grip_gain)
        raw_body_l = soft_mix(raw_body_l, os_lm)
        raw_body_l = soft_mix(raw_body_l, spin_lm)
        raw_body_l = soft_mix(raw_body_l, load_lm + us_lm)
        raw_body_l = soft_mix(raw_body_l, shift_lm)
        body_l_lifted = lift_deadzone(raw_body_l * master, floor=0.14) if raw_body_l > 0.025 else 0.0
        grip_body_l = body_l_lifted * self.grip_control_factor

        raw_body_r = soft_mix(raw_road_r * grip_gain, comp_rm)
        raw_body_r = soft_mix(raw_body_r, kerb_r * grip_gain)
        raw_body_r = soft_mix(raw_body_r, rough_r * grip_gain)
        raw_body_r = soft_mix(raw_body_r, os_rm)
        raw_body_r = soft_mix(raw_body_r, spin_rm)
        raw_body_r = soft_mix(raw_body_r, load_rm + us_rm)
        raw_body_r = soft_mix(raw_body_r, redline_rm)
        raw_body_r = soft_mix(raw_body_r, shift_rm)
        body_r_lifted = lift_deadzone(raw_body_r * master, floor=0.14) if raw_body_r > 0.025 else 0.0
        grip_body_r = body_r_lifted * self.grip_control_factor

        kerb_leak_l = (kerb_l * 0.20 * master) if (self.grip_control_factor < 0.20 and on_kerb_l) else 0.0
        kerb_leak_r = (kerb_r * 0.20 * master) if (self.grip_control_factor < 0.20 and on_kerb_r) else 0.0

        left_motor = clamp01(soft_mix(soft_mix(soft_mix(grip_body_l, rebite_lm * master), kerb_leak_l), impact_now * master))
        right_motor = clamp01(soft_mix(soft_mix(soft_mix(grip_body_r, rebite_rm * master), kerb_leak_r), impact_now * master))

        if now < self.rebite_until and rebite_gain > 0.01:
            self.grip_source = "【Re-bite 救车咬地】受载外侧回弹顿挫 · 抓地恢复"
        elif self.dd_state == "LOST_GRIP" or self.grip_control_factor <= 0.05:
            if any_full_lock > 0.01:
                self.grip_source = "【直驱掏空】抱死滑冰 · 握把清空失重"
            elif self.pred_slip_angle_deg >= dd_loss_deg:
                self.grip_source = f"【直驱掏空】甩尾失控 ({self.slip_angle_deg:.1f}°) · 握把清空失重"
            else:
                self.grip_source = "【直驱掏空】推头/失抓 · 握把清空失重"
        elif self.dd_state == "CLIFF_TRANSITION":
            self.grip_source = f"【快失控泄力】控制度骤降至 {int(self.grip_control_factor*100)}% (预判 {self.pred_slip_angle_deg:.1f}°)"
        elif on_kerb_l and not on_kerb_r:
            self.grip_source = "在控抓地 · 左侧路肩 32Hz 齿感"
        elif on_kerb_r and not on_kerb_l:
            self.grip_source = "在控抓地 · 右侧路肩 32Hz 齿感"
        elif on_rough_l or on_rough_r:
            self.grip_source = "在控抓地 · 草地/砂石低频颠簸"
        elif self.oversteer_level > 0.10:
            dir_txt = "右甩" if vx > 0.2 else ("左甩" if vx < -0.2 else "横摆")
            self.grip_source = f"在控微甩 ({dir_txt} {self.slip_angle_deg:.1f}° · 抓地饱满)"
        elif self.chassis_load_level > 0.15:
            turn_txt = "左压" if load_bias < -0.15 else ("右压" if load_bias > 0.15 else "受载")
            self.grip_source = f"在控高G弯道 ({turn_txt} {self.lat_g:.2f}G · 轮荷压载)"
        elif self.shift_level > 0.0:
            self.grip_source = "换挡机械顿挫"
        else:
            self.grip_source = "在控抓地 · 赛道纹理在线"

        lt_final = clamp01(lt_out * master)
        rt_final = clamp01(rt_out * master)

        return left_motor, right_motor, lt_final, rt_final


# ==============================================================================
# 第五部分：线程安全 SharedState + 200Hz 精准调度 + 图形化控制面板 (v3.0)
# ==============================================================================

DEFAULT_PARAMS = {
    "master_gain": 1.00,
    "lock_lookahead_ms": 110.0,   # 重刹前瞻预判提前量 (ms)
    "pre_lock_threshold": 0.040,  # 1级点脉冲开始阈值
    "lock_threshold": 0.150,      # 3级持续抱死进入阈值 (退出滞回 82%)
    "pre_lock_gain": 1.05,        # 左扳机：1~2级线性脉冲强度
    "lock_gain": 1.00,            # 左扳机：3级持续抱死强度
    "rear_lock_gain": 1.15,       # 后轮刹车/降挡锁死强度
    "rear_pre_lock_sens": 1.20,   # 后轮预抱死灵敏度
    "downshift_lock_boost": 1.35, # 350ms 降挡窗前瞻增益
    "abs_gain": 0.55,             # ★ ABS 介入弹脚微脉冲强度 (0=关闭)
    "dd_loss_deg": 11.5,          # ★ 直驱掏空侧滑角阈值 (度)
    "dd_rebite_gain": 0.75,       # ★ 救车回控 55ms Re-bite 脉冲强度 (0=关闭)
    "chassis_gain": 1.35,         # 在控弯道沉实压载感
    "rt_trigger_cap": 0.38,       # 右扳机护手上限 (0=全关)
    "oversteer_gain": 1.15,       # 在控微甩方向感
    "rear_spin_grip_gain": 1.10,  # 后轮打滑 (握把)
    "road_gain": 1.25,            # 左右独立路面颠簸
    "kerb_gain": 1.45,            # 左右独立 32Hz 路肩
    "shift_gain": 1.00,           # 换挡顿挫 (握把)
    "grip_gain": 1.05,            # 左右握把总输出比例
    "pre_spin_threshold": 0.06,
    "spin_threshold": 0.16,
    "redline_gain": 0.45,
}


class SharedState:
    """严格隔离 UI 线程与 200Hz 后台力反馈线程的共享状态，杜绝后台调用 Tk 变量"""

    def __init__(self, initial_params):
        self._lock = threading.Lock()
        self._params = dict(initial_params)
        self.demo_lockup_mode = False
        self.trigger_live_test_mode = True
        self.test_mode = None
        self.test_started = 0.0
        self.test_until = 0.0
        self.snapshot = {
            "frame": TelemetryFrame(),
            "outputs": (0.0, 0.0, 0.0, 0.0),
            "loop_hz": 0.0,
            "loop_p95_ms": 0.0,
        }

    def get_params_copy(self):
        with self._lock:
            return dict(self._params)

    def set_param(self, key, value):
        with self._lock:
            self._params[key] = float(value)

    def reset_params(self, new_params):
        with self._lock:
            self._params = dict(new_params)

    def get_flags(self):
        with self._lock:
            return (
                self.demo_lockup_mode,
                self.trigger_live_test_mode,
                self.test_mode,
                self.test_started,
                self.test_until,
            )

    def set_demo_mode(self, val: bool):
        with self._lock:
            self.demo_lockup_mode = bool(val)

    def set_live_test_mode(self, val: bool):
        with self._lock:
            self.trigger_live_test_mode = bool(val)

    def set_test(self, mode_name, started=0.0, until=0.0):
        with self._lock:
            self.test_mode = mode_name
            self.test_started = started
            self.test_until = until

    def update_snapshot(self, frame, outputs, loop_hz, loop_p95_ms):
        with self._lock:
            self.snapshot = {
                "frame": frame,
                "outputs": outputs,
                "loop_hz": loop_hz,
                "loop_p95_ms": loop_p95_ms,
            }

    def get_snapshot(self):
        with self._lock:
            return dict(self.snapshot)


def load_v30_config():
    """加载 profile_xbox_v30.json；首次运行可仅继承旧版增益类参数，物理阈值保持 v3.0 校准默认"""
    params = dict(DEFAULT_PARAMS)
    if os.path.exists(CONFIG_PATH):
        try:
            with open(CONFIG_PATH, "r", encoding="utf-8") as f:
                params.update(json.load(f))
            return params
        except Exception:
            return params

    for legacy_name in LEGACY_CONFIG_NAMES:
        legacy_path = os.path.join(CONFIG_DIR, legacy_name)
        if os.path.exists(legacy_path):
            try:
                with open(legacy_path, "r", encoding="utf-8") as f:
                    old = json.load(f)
                for k in INHERITABLE_GAIN_KEYS:
                    if k in old and isinstance(old[k], (int, float)):
                        params[k] = float(old[k])
                break
            except Exception:
                continue
    return params


class HighResTimerGuard:
    """Windows winmm.dll 1ms 高精度定时器上下文保护，稳定 200Hz 循环调度"""

    def __init__(self):
        self._winmm = None
        self._active = False

    def __enter__(self):
        if sys.platform == "win32":
            try:
                self._winmm = ctypes.WinDLL("winmm.dll")
                self._winmm.timeBeginPeriod(1)
                self._active = True
            except Exception:
                self._active = False
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        if self._active and self._winmm:
            try:
                self._winmm.timeEndPeriod(1)
            except Exception:
                pass
            self._active = False


class LMUXboxHapticsApp:
    """《勒芒终极版》Xbox 手柄四马达力反馈主程序（v3.0 SDK 对齐 + 直驱三态 Re-bite 版）"""

    def __init__(self, root):
        self.root = root
        self.root.title("LMU Xbox Haptics v3.1 · 连续线性对数Hz预抱死 + 高速弯防误掏空直驱版")
        self.root.geometry("1080x930")
        self.root.configure(bg="#141820")

        self.params = load_v30_config()
        self.shared = SharedState(self.params)

        self.reader = LmuSharedMemoryReader()
        self.driver = XboxControllerDriver()
        self.engine = XboxHapticsEngine()

        self.running = True
        self.demo_var = tk.BooleanVar(value=False)
        self.live_test_var = tk.BooleanVar(value=True)
        self.topmost_var = tk.BooleanVar(value=False)
        self.backend_var = tk.StringVar(value="AUTO")

        self._build_ui()
        self.worker_thread = threading.Thread(target=self._feedback_loop, daemon=True)
        self.worker_thread.start()
        self._schedule_ui_refresh()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def save_config(self):
        try:
            os.makedirs(CONFIG_DIR, exist_ok=True)
            cur = self.shared.get_params_copy()
            with open(CONFIG_PATH, "w", encoding="utf-8") as f:
                json.dump(cur, f, indent=2, ensure_ascii=False)
            messagebox.showinfo("保存成功", f"v3.0 独立配置已保存至：\n{CONFIG_PATH}")
        except Exception as e:
            messagebox.showerror("保存失败", str(e))

    def _toggle_topmost(self):
        try:
            self.root.attributes("-topmost", bool(self.topmost_var.get()))
        except Exception:
            pass

    def _on_backend_change(self, _evt=None):
        self.driver.preferred_backend = self.backend_var.get()

    def _on_rescan_click(self):
        self.driver.request_rescan()

    def _build_ui(self):
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TFrame", background="#141820")
        style.configure("Card.TFrame", background="#1E2430", relief="flat")
        style.configure("TLabel", background="#1E2430", foreground="#E6EDF3", font=("Microsoft YaHei UI", 9))
        style.configure("Diag.TLabel", background="#1E2430", foreground="#F2CC60", font=("Consolas", 9))
        style.configure("Telem.TLabel", background="#1E2430", foreground="#7EE787", font=("Consolas", 9))
        style.configure("Header.TLabel", background="#141820", foreground="#58A6FF", font=("Microsoft YaHei UI", 13, "bold"))
        style.configure("Sub.TLabel", background="#141820", foreground="#8B949E", font=("Microsoft YaHei UI", 9))
        style.configure("Section.TLabel", background="#1E2430", foreground="#79C0FF", font=("Microsoft YaHei UI", 10, "bold"))
        style.configure("TButton", font=("Microsoft YaHei UI", 9, "bold"), padding=4)
        style.configure("Horizontal.TProgressbar", troughcolor="#0D1117", background="#2EA043", thickness=13)

        header_frame = ttk.Frame(self.root)
        header_frame.pack(fill="x", padx=16, pady=(10, 4))
        ttk.Label(
            header_frame,
            text="LMU Xbox Haptics v3.1 · 全连续对数线性预抱死 + 速度归一化直驱防误掏空",
            style="Header.TLabel"
        ).pack(anchor="w")
        ttk.Label(
            header_frame,
            text="只读无死锁切片读 + 物理微分去重 | 350ms 降挡后轮监控 + ABS 弹脚 + 直驱三态滞回 55ms Re-bite 回弹",
            style="Sub.TLabel"
        ).pack(anchor="w", pady=(2, 0))

        status_card = ttk.Frame(self.root, style="Card.TFrame", padding=10)
        status_card.pack(fill="x", padx=16, pady=4)
        status_card.columnconfigure(0, weight=1)

        top_status_row = ttk.Frame(status_card, style="Card.TFrame")
        top_status_row.grid(row=0, column=0, columnspan=2, sticky="ew", padx=4, pady=2)
        self.lbl_device = ttk.Label(top_status_row, text="手柄状态：正在初始化四马达引擎...")
        self.lbl_device.pack(side="left", fill="x", expand=True)

        ttk.Label(top_status_row, text="驱动通道:").pack(side="left", padx=(8, 4))
        cb_backend = ttk.Combobox(
            top_status_row,
            textvariable=self.backend_var,
            values=("AUTO", "HID", "GAMEINPUT", "WGI"),
            width=11,
            state="readonly",
        )
        cb_backend.pack(side="left", padx=(0, 6))
        cb_backend.bind("<<ComboboxSelected>>", self._on_backend_change)
        ttk.Button(top_status_row, text="重新扫描手柄", command=self._on_rescan_click).pack(side="left")

        self.lbl_diag = ttk.Label(status_card, text="底层诊断：初始化中...", style="Diag.TLabel")
        self.lbl_diag.grid(row=1, column=0, columnspan=2, sticky="w", padx=6, pady=1)

        self.lbl_raw_telem = ttk.Label(status_card, text="实时遥测：等待进赛道驾驶...", style="Telem.TLabel")
        self.lbl_raw_telem.grid(row=2, column=0, columnspan=2, sticky="w", padx=6, pady=1)

        self.lbl_game = ttk.Label(status_card, text="游戏状态：等待《勒芒终极版》运行...")
        self.lbl_game.grid(row=3, column=0, sticky="w", padx=6, pady=1)

        self.lbl_car = ttk.Label(status_card, text="当前车辆与赛道：暂无数据")
        self.lbl_car.grid(row=3, column=1, sticky="w", padx=18, pady=1)

        self.lbl_sources = ttk.Label(status_card, text="LT：待机  |  RT：护手待机  |  直驱握把：待机")
        self.lbl_sources.grid(row=4, column=0, columnspan=2, sticky="w", padx=6, pady=1)

        main_body = ttk.Frame(self.root)
        main_body.pack(fill="both", expand=True, padx=16, pady=4)
        main_body.columnconfigure(0, weight=1)
        main_body.columnconfigure(1, weight=1)

        monitor_card = ttk.Frame(main_body, style="Card.TFrame", padding=10)
        monitor_card.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        ttk.Label(monitor_card, text="四马达实时分工与直驱三态监控", style="Section.TLabel").pack(anchor="w", pady=(0, 6))

        self.bars = {}
        bar_items = [
            ("lt_out", "★ 左扳机马达 (LT · 线性预抱死 / ABS)"),
            ("rt_out", "☆ 右扳机马达 (RT · 护手减负封顶提示)"),
            ("lm_out", "★ 左握把重锤 (直驱在控沉实 · 失控清空)"),
            ("rm_out", "★ 右握把高频 (直驱在控沉实 · 失控清空)"),
            ("g_ctrl", "★ 直驱抓地控制度 G_ctrl (100%在控 / 0%掏空)"),
            ("pre_lock", "前轮【1~2级前瞻脉冲】线性进度"),
            ("full_lock", "前轮【3级完全抱死】施密特锁死度"),
            ("rear_lock", "★ 后轮【刹车/降挡锁死】度"),
            ("oversteer", "车尾侧滑度 (陡崖泄力 → 救车 Re-bite)"),
            ("chassis_load", "弯道轮荷重心沉实压载感"),
            ("road_l", "左侧独立路感 / 路肩 / 草地"),
            ("road_r", "右侧独立路感 / 路肩 / 草地"),
        ]
        for key, title in bar_items:
            row = ttk.Frame(monitor_card, style="Card.TFrame")
            row.pack(fill="x", pady=2)
            lbl = ttk.Label(row, text=f"{title}: 0%", width=38)
            lbl.pack(side="left")
            pb = ttk.Progressbar(row, orient="horizontal", mode="determinate", maximum=100, style="Horizontal.TProgressbar")
            pb.pack(side="right", fill="x", expand=True, padx=(6, 0))
            self.bars[key] = (lbl, pb, title)

        test_frame = ttk.Frame(monitor_card, style="Card.TFrame")
        test_frame.pack(fill="x", pady=(8, 2))
        ttk.Label(test_frame, text="专项自检：", style="Section.TLabel").pack(anchor="w", pady=(0, 4))

        btn_row0 = ttk.Frame(test_frame, style="Card.TFrame")
        btn_row0.pack(fill="x", pady=2)
        ttk.Button(btn_row0, text="★ 重刹线性扫频 (点→密→持续)", command=lambda: self.trigger_test("LINEAR_BRAKE_SWEEP")).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(btn_row0, text="★ 直驱掏空 + Re-bite 回控", command=lambda: self.trigger_test("DD_LOSS_TEST")).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(btn_row0, text="停止", command=lambda: self.trigger_test("OFF")).pack(side="left", fill="x", padx=2)

        btn_row1 = ttk.Frame(test_frame, style="Card.TFrame")
        btn_row1.pack(fill="x", pady=2)
        ttk.Button(btn_row1, text="后轮/降挡锁死", command=lambda: self.trigger_test("REAR_LOCK")).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(btn_row1, text="ABS 弹脚自检", command=lambda: self.trigger_test("ABS_TEST")).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(btn_row1, text="左右独立路肩", command=lambda: self.trigger_test("STEREO_KERB")).pack(side="left", expand=True, fill="x", padx=2)

        chk_live = tk.Checkbutton(
            test_frame,
            text="未开游戏时：扣动手柄 LT 体验【1级点脉冲 → 2级密脉冲 → 3级持续震 → 松刹即停】",
            variable=self.live_test_var,
            command=lambda: self.shared.set_live_test_mode(self.live_test_var.get()),
            bg="#1E2430", fg="#58A6FF", selectcolor="#0D1117",
            activebackground="#1E2430", activeforeground="#58A6FF",
            font=("Microsoft YaHei UI", 9, "bold")
        )
        chk_live.pack(anchor="w", pady=(4, 0))

        chk_demo = tk.Checkbutton(
            test_frame,
            text="开启离线虚拟赛车演示（线性重刹 → 直驱弯道沉实 → 失控掏空 → 救车 Re-bite）",
            variable=self.demo_var,
            command=lambda: self.shared.set_demo_mode(self.demo_var.get()),
            bg="#1E2430", fg="#79C0FF", selectcolor="#0D1117",
            activebackground="#1E2430", activeforeground="#79C0FF",
            font=("Microsoft YaHei UI", 9)
        )
        chk_demo.pack(anchor="w", pady=(2, 0))

        chk_top = tk.Checkbutton(
            test_frame,
            text="开启窗口置顶（仅方便观察实时遥测数值）",
            variable=self.topmost_var,
            command=self._toggle_topmost,
            bg="#1E2430", fg="#E6EDF3", selectcolor="#0D1117",
            activebackground="#1E2430", activeforeground="#E6EDF3",
            font=("Microsoft YaHei UI", 9)
        )
        chk_top.pack(anchor="w", pady=(2, 0))

        param_card = ttk.Frame(main_body, style="Card.TFrame", padding=10)
        param_card.grid(row=0, column=1, sticky="nsew", padx=(8, 0))
        ttk.Label(param_card, text="v3.0 线性防抱死、ABS 与直驱 Re-bite 调校", style="Section.TLabel").pack(anchor="w", pady=(0, 6))

        slider_defs = [
            ("master_gain", "全局总增益强度", 0.0, 2.0, "{:.2f}"),
            ("lock_lookahead_ms", "★ 重刹前瞻预判提前量 (ms)", 0.0, 220.0, "{:.0f}"),
            ("pre_lock_threshold", "★ 1级轻脉冲开始滑移阈值", 0.02, 0.10, "{:.3f}"),
            ("lock_threshold", "★ 3级持续抱死进入阈值", 0.08, 0.30, "{:.2f}"),
            ("pre_lock_gain", "左扳机 (LT)：1~2级线性脉冲强度", 0.0, 2.0, "{:.2f}"),
            ("lock_gain", "左扳机 (LT)：3级持续抱死强度", 0.0, 2.0, "{:.2f}"),
            ("rear_lock_gain", "★ 后轮刹车/降挡锁死反馈强度", 0.0, 2.0, "{:.2f}"),
            ("rear_pre_lock_sens", "★ 后轮预抱死灵敏度系数", 0.7, 1.8, "{:.2f}"),
            ("abs_gain", "★ ABS 弹脚提示强度 (0=关闭)", 0.0, 1.5, "{:.2f}"),
            ("dd_loss_deg", "★ 直驱掏空侧滑角阈值(度)", 6.5, 18.0, "{:.1f}"),
            ("dd_rebite_gain", "★ 救车回控 Re-bite 脉冲强度(0=关)", 0.0, 1.5, "{:.2f}"),
            ("chassis_gain", "直驱在控弯道沉实压载感", 0.0, 2.2, "{:.2f}"),
            ("rt_trigger_cap", "☆ 右扳机 (RT) 护手强度上限(0=关)", 0.0, 1.0, "{:.2f}"),
            ("oversteer_gain", "在控微甩方向感强度", 0.0, 2.0, "{:.2f}"),
            ("road_gain", "左右独立路面与草地颠簸", 0.0, 2.5, "{:.2f}"),
            ("kerb_gain", "左右独立 32Hz 路肩齿感", 0.0, 2.5, "{:.2f}"),
            ("shift_gain", "换挡机械顿挫强度 (握把)", 0.0, 1.8, "{:.2f}"),
            ("grip_gain", "左右握把总输出比例", 0.0, 1.5, "{:.2f}"),
        ]

        self.slider_vars = {}
        self.slider_labels = {}
        for key, label_text, min_v, max_v, fmt in slider_defs:
            row = ttk.Frame(param_card, style="Card.TFrame")
            row.pack(fill="x", pady=1)
            val = self.params.get(key, DEFAULT_PARAMS[key])
            var = tk.DoubleVar(value=val)
            self.slider_vars[key] = var

            lbl = ttk.Label(row, text=f"{label_text}: {fmt.format(val)}", width=34)
            lbl.pack(side="left")
            self.slider_labels[key] = (lbl, label_text, fmt)

            def on_change(v, k=key, l=lbl, txt=label_text, f_str=fmt):
                fv = float(v)
                self.params[k] = fv
                self.shared.set_param(k, fv)
                l.config(text=f"{txt}: {f_str.format(fv)}")

            scale = ttk.Scale(row, from_=min_v, to=max_v, variable=var, orient="horizontal", command=on_change)
            scale.pack(side="right", fill="x", expand=True, padx=(6, 0))

        action_row = ttk.Frame(param_card, style="Card.TFrame")
        action_row.pack(fill="x", pady=(8, 0))
        ttk.Button(action_row, text="保存 v3.0 独立配置", command=self.save_config).pack(side="left", expand=True, fill="x", padx=4)
        ttk.Button(action_row, text="恢复 v3.0 推荐默认参数", command=self.reset_defaults).pack(side="left", expand=True, fill="x", padx=4)

    def reset_defaults(self):
        self.params = dict(DEFAULT_PARAMS)
        self.shared.reset_params(self.params)
        for k, var in self.slider_vars.items():
            var.set(self.params[k])
            if k in self.slider_labels:
                lbl, txt, fmt = self.slider_labels[k]
                lbl.config(text=f"{txt}: {fmt.format(self.params[k])}")

    def trigger_test(self, mode_name: str):
        if mode_name == "OFF":
            self.shared.set_test(None, 0.0, 0.0)
        else:
            now = time.perf_counter()
            self.shared.set_test(mode_name, now, now + 4.0)

    def _generate_live_trigger_frame(self, hw_lt: float, hw_rt: float, params: dict) -> TelemetryFrame:
        f = TelemetryFrame()
        f.connected = True
        f.driving = True
        f.paused = False
        f.car_name = "v3.0 线性分级预抱死试震"
        f.track_name = "35~60%点脉冲 | 60~82%密脉冲 | >82%持续震"
        f.speed_mps = 72.0
        f.vz = -72.0
        f.max_rpm = 8800.0
        f.gear = 4
        f.brake = hw_lt
        f.throttle = hw_rt
        f.rpm = 4000.0 + hw_rt * 4700.0
        r = 0.335
        base_omega = f.speed_mps / r
        for i in range(4):
            f.wheels[i].rotation = base_omega
            f.wheels[i].static_radius_m = r
            f.wheels[i].tire_load = 3500.0

        pre_t = params.get("pre_lock_threshold", 0.040)
        full_t = max(pre_t + 0.03, params.get("lock_threshold", 0.150))
        if hw_lt >= 0.82:
            target_slip = full_t + (hw_lt - 0.82) / 0.18 * 0.45
            for i in (0, 1):
                f.wheels[i].rotation = base_omega * (1.0 - min(0.95, target_slip))
        elif hw_lt >= 0.35:
            ratio = (hw_lt - 0.35) / 0.47
            target_slip = pre_t + ratio * (full_t - pre_t - 0.002)
            for i in (0, 1):
                f.wheels[i].rotation = base_omega * (1.0 - target_slip)

        pre_spin_t = params.get("pre_spin_threshold", 0.06)
        full_spin_t = max(pre_spin_t + 0.02, params.get("spin_threshold", 0.16))
        if hw_rt >= 0.78:
            target_spin = full_spin_t + (hw_rt - 0.78) / 0.22 * 0.45
            for i in (2, 3):
                f.wheels[i].rotation = base_omega * (1.0 + target_spin)
        elif hw_rt >= 0.42:
            ratio = (hw_rt - 0.42) / 0.36
            target_spin = pre_spin_t + ratio * (full_spin_t - pre_spin_t - 0.005)
            for i in (2, 3):
                f.wheels[i].rotation = base_omega * (1.0 + target_spin)
        return f

    def _generate_demo_frame(self, now: float) -> TelemetryFrame:
        f = TelemetryFrame()
        f.connected = True
        f.driving = True
        f.paused = False
        f.car_name = "法拉利 499P LMH (v3.0 演示)"
        f.track_name = "勒芒萨尔特赛道 (离线模拟)"
        f.speed_mps = 75.0
        f.vz = -75.0
        f.max_rpm = 8800.0
        f.gear = 4
        r = 0.335
        base_omega = f.speed_mps / r
        for i in range(4):
            f.wheels[i].rotation = base_omega
            f.wheels[i].static_radius_m = r
            f.wheels[i].tire_load = 3500.0

        phase = now % 8.0
        if phase < 2.5:
            f.brake = 0.85
            slip = 0.04 + (phase / 2.5) * 0.18
            for i in (0, 1):
                f.wheels[i].rotation = base_omega * (1.0 - slip)
        elif phase < 5.5:
            f.ax = 19.6
            f.wheels[0].tire_load = 5200.0
            f.wheels[2].tire_load = 4800.0
            f.wheels[1].tire_load = 2100.0
            f.wheels[3].tire_load = 2200.0
            if phase < 3.6:
                f.vx = 4.5
            elif phase < 4.7:
                f.vx = 16.0  # 失控掏空
            else:
                f.vx = 3.5   # 救车 Re-bite！
        else:
            if phase < 6.7:
                f.wheels[0].surface_type = 5
            else:
                f.wheels[1].surface_type = 5
        return f

    def _feedback_loop(self):
        with HighResTimerGuard():
            self.driver.init_in_worker_thread()
            target_period = 0.005  # 200Hz 稳定节拍
            prev_time = time.perf_counter()
            next_tick = prev_time
            counter = 0
            rate_timer = prev_time
            loop_hz = 0.0
            loop_p95_ms = 0.0
            durations = []

            while self.running:
                t0 = time.perf_counter()
                dt = max(0.001, t0 - prev_time)
                prev_time = t0

                params = self.shared.get_params_copy()
                demo_on, live_test_on, test_mode, test_started, test_until = self.shared.get_flags()

                if test_mode and t0 < test_until:
                    lm = rm = lt = rt = 0.0
                    pure_trigger = False
                    elapsed = t0 - test_started
                    if test_mode == "LINEAR_BRAKE_SWEEP":
                        pure_trigger = True
                        if elapsed < 3.0:
                            p = elapsed / 3.0
                            freq = 6.0 * ((22.0 / 6.0) ** p)
                            duty = 0.22 + 0.78 * (p ** 1.35)
                            floor_ratio = 0.85 * (p ** 2.2)
                            amp = 0.34 + 0.66 * (p ** 0.85)
                            self.engine.lt_pulse_phase = (self.engine.lt_pulse_phase + dt * freq) % 1.0
                            env = 1.0 if self.engine.lt_pulse_phase < duty else floor_ratio
                            lt = clamp01(amp * env)
                            self.engine.lt_source = f"连续对数扫频 {int(p*100)}%：{freq:.1f}Hz / 占空{int(duty*100)}%"
                        else:
                            lt = 1.0
                            self.engine.lt_source = "连续扫频终点：100% 持续完全抱死"
                    elif test_mode == "DD_LOSS_TEST":
                        if elapsed < 1.6:
                            lm, rm = 0.78, 0.38
                            self.engine.grip_control_factor = 1.0
                            self.engine.grip_source = "自检：在控高G弯道（握把沉实饱满）"
                        elif elapsed < 2.8:
                            lm, rm = 0.0, 0.0
                            self.engine.grip_control_factor = 0.0
                            self.engine.grip_source = "自检：★ 超脱控制！握把瞬间抽空归零 ★"
                        elif elapsed < 2.95:
                            lm, rm = 0.92, 0.32
                            self.engine.grip_control_factor = 0.85
                            self.engine.grip_source = "自检：★ Re-bite 救车咬地 55ms 回弹顿挫 ★"
                        else:
                            lm, rm = 0.72, 0.36
                            self.engine.grip_control_factor = 1.0
                            self.engine.grip_source = "自检：已恢复在控抓地"
                    elif test_mode == "REAR_LOCK":
                        pure_trigger = True
                        if elapsed < 2.0:
                            freq = 7.5 + 9.5 * (elapsed / 2.0)
                            self.engine.lt_pulse_phase = (self.engine.lt_pulse_phase + dt * freq) % 1.0
                            lt = 0.82 if self.engine.lt_pulse_phase < 0.50 else 0.0
                            self.engine.lt_source = f"自检：后轮/降挡低频脉冲 ({freq:.0f}Hz)"
                        else:
                            lt = 0.98
                            self.engine.lt_source = "自检：后轮完全抱死 (持续震 · 握把掏空)"
                    elif test_mode == "ABS_TEST":
                        pure_trigger = True
                        abs_wave = 1.0 if ((t0 * 30.0) % 1.0) < 0.45 else 0.15
                        lt = clamp01(0.55 * params.get("abs_gain", 0.55) * abs_wave)
                        self.engine.lt_source = "自检：GT3 ABS 介入 30Hz 弹脚微脉冲"
                    elif test_mode == "STEREO_KERB":
                        kerb_mod = 0.70 + 0.30 * (1.0 if math.sin(2.0 * math.pi * 32.0 * t0) >= 0.0 else -1.0)
                        if elapsed < 2.0:
                            lm, rm = 0.80 * kerb_mod, 0.0
                            self.engine.grip_source = "自检：纯左侧路肩 32Hz"
                        else:
                            lm, rm = 0.0, 0.80 * kerb_mod
                            self.engine.grip_source = "自检：纯右侧路肩 32Hz"

                    self.driver.set_vibration(lm, rm, lt, rt, pure_trigger_only=pure_trigger, in_game_driving=False)
                    self.shared.update_snapshot(TelemetryFrame(), (lm, rm, lt, rt), loop_hz, loop_p95_ms)
                else:
                    if test_mode is not None:
                        self.shared.set_test(None, 0.0, 0.0)
                    if demo_on:
                        frame = self._generate_demo_frame(t0)
                    else:
                        frame = self.reader.read_frame(wait_ms=1)
                        if (frame is None or not frame.connected) and live_test_on:
                            if self.driver.hw_lt > 0.02 or self.driver.hw_rt > 0.02:
                                frame = self._generate_live_trigger_frame(self.driver.hw_lt, self.driver.hw_rt, params)

                    cur_frame = frame if frame is not None else TelemetryFrame()
                    lm, rm, lt, rt = self.engine.compute(cur_frame, params, t0, dt)
                    self.driver.set_vibration(lm, rm, lt, rt, in_game_driving=cur_frame.driving)
                    self.shared.update_snapshot(cur_frame, (lm, rm, lt, rt), loop_hz, loop_p95_ms)

                exec_ms = (time.perf_counter() - t0) * 1000.0
                durations.append(exec_ms)
                counter += 1
                if t0 - rate_timer >= 0.5:
                    loop_hz = counter / (t0 - rate_timer)
                    if durations:
                        durations.sort()
                        loop_p95_ms = durations[int(len(durations) * 0.95)]
                        durations.clear()
                    counter = 0
                    rate_timer = t0

                next_tick += target_period
                sleep_s = next_tick - time.perf_counter()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                else:
                    next_tick = time.perf_counter()

    def _schedule_ui_refresh(self):
        if not self.running:
            return
        snap = self.shared.get_snapshot()
        f = snap["frame"]
        lm, rm, lt, rt = snap["outputs"]
        hz = snap["loop_hz"]
        p95 = snap["loop_p95_ms"]

        self.lbl_device.config(text=f"手柄状态：{self.driver.mode} ({hz:.0f} Hz | P95:{p95:.2f}ms)")
        self.lbl_diag.config(text=f"底层诊断：{self.driver.diag_text}")

        if f.connected:
            kmh = f.speed_mps * 3.6
            abs_tag = "ABS!" if f.abs_active else "-"
            self.lbl_raw_telem.config(
                text=f"实时遥测：{kmh:5.1f}km/h | 刹{f.brake*100:3.0f}% 油{f.throttle*100:3.0f}% {abs_tag} | "
                     f"前刹{self.engine.front_slip_pct*100:4.1f}% 后刹{self.engine.rear_brake_slip_pct*100:4.1f}% | "
                     f"侧滑{self.engine.slip_angle_deg:4.1f}° | 状态:{self.engine.dd_state}({self.engine.grip_control_factor*100:3.0f}%)"
            )
            state_txt = "力反馈运行中" if f.driving else ("已暂停" if f.paused else "在维修站/菜单中")
            self.lbl_game.config(text=f"状态：{state_txt}")
            self.lbl_car.config(text=f"车辆：{f.car_name}  |  赛道：{f.track_name}")
        else:
            self.lbl_raw_telem.config(
                text=f"实时遥测：等待游戏（手柄扳机深度 LT={self.driver.hw_lt*100:.0f}% RT={self.driver.hw_rt*100:.0f}%）"
            )
            self.lbl_game.config(text="游戏状态：等待《勒芒终极版》运行（请保持游戏内震动关闭）")
            self.lbl_car.config(text="v3.0：官方 SDK 协议对齐 + 降挡后轮锁死 + ABS + 直驱 Re-bite")

        self.lbl_sources.config(
            text=f"LT：{self.engine.lt_source}  |  RT：{self.engine.rt_source}  |  直驱握把：{self.engine.grip_source}"
        )

        values = {
            "lt_out": lt,
            "rt_out": rt,
            "lm_out": lm,
            "rm_out": rm,
            "g_ctrl": self.engine.grip_control_factor,
            "pre_lock": self.engine.pre_lock_level,
            "full_lock": self.engine.full_lock_level,
            "rear_lock": max(self.engine.rear_pre_lock_level, self.engine.rear_full_lock_level),
            "oversteer": self.engine.oversteer_level,
            "chassis_load": self.engine.chassis_load_level,
            "road_l": self.engine.road_left,
            "road_r": self.engine.road_right,
        }
        for k, val in values.items():
            if k in self.bars:
                lbl, pb, title = self.bars[k]
                pct = int(round(clamp01(val) * 100))
                lbl.config(text=f"{title}: {pct}%")
                pb["value"] = pct

        self.root.after(80, self._schedule_ui_refresh)

    def on_close(self):
        self.running = False
        if self.worker_thread.is_alive():
            self.worker_thread.join(timeout=1.0)
        self.driver.close()
        self.reader.disconnect()
        self.root.destroy()


def run_cli_fallback():
    print("=== LMU Xbox Haptics v3.0 命令行模式已启动 (按 Ctrl+C 退出) ===")
    reader = LmuSharedMemoryReader()
    driver = XboxControllerDriver()
    engine = XboxHapticsEngine()
    params = load_v30_config()
    with HighResTimerGuard():
        driver.init_in_worker_thread()
        prev_time = time.perf_counter()
        try:
            while True:
                now = time.perf_counter()
                dt = max(0.001, now - prev_time)
                prev_time = now
                frame = reader.read_frame(wait_ms=2) or TelemetryFrame()
                lm, rm, lt, rt = engine.compute(frame, params, now, dt)
                driver.set_vibration(lm, rm, lt, rt, in_game_driving=frame.driving)
                time.sleep(0.003)
        except KeyboardInterrupt:
            driver.close()
            reader.disconnect()


if __name__ == "__main__":
    if HAS_TKINTER:
        root = tk.Tk()
        app = LMUXboxHapticsApp(root)
        root.mainloop()
    else:
        run_cli_fallback()
