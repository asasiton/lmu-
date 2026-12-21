#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
《勒芒终极版》Xbox 手柄专属四马达脉冲扳机力反馈与配置优化套件 (v3.3)
移植并深度改进自 zonda-xu/LMUDualSenseHaptics 开源项目，融合 F1 25 (Precision Drive™) 与极限竞速：地平线系列手柄优化机制。

v3.3 专项修复与手感重构：
1. 修复游戏关闭后仍提示“进程未结束”无法优化配置：
   - 彻底移除 is_lmu_process_running() 中的 OpenFileMappingW("LMU_Data") 共享内存误判（防止本程序/第三方遥测工具持有句柄导致假存活）；
   - 升级 find_lmu_pids() 使用 CreateToolhelp32Snapshot + OpenProcess + GetExitCodeProcess==STILL_ACTIVE(259) 精确校验；
   - 后台线程每秒校验游戏存活，退出后 1s 内自动 disconnect() 释放共享内存句柄，并自动刷新配置优化面板解除锁定。
2. 扳机震感重构（参考《极限竞速：地平线》×《F1 25》细腻指尖手感）：
   - 新增 lt_trigger_cap=0.58（避开 Xbox ~65% 扳机壳共振区），rt_trigger_cap 下调至 0.24；
   - 预抱死阈值提升至 6.5%（正常抓地刹车保持安静），移除 35ms 82% 起振猛击；
   - 全通道升级为升余弦钟形微脉冲 + p**1.55 凸曲线 + 通透谷底（ABS 18Hz / TC 18Hz / 抱死 16Hz 正弦揉胎），杜绝麻手爆震；
   - 升级 5 套力反馈预设（默认地平线细腻原生，保留“强力明显反馈”可选）。
"""

import atexit
import ctypes
from ctypes import wintypes
import glob
import json
import math
import os
import random
import re
import shutil
import signal
import struct
import sys
import threading
import time

try:
    import winreg
except ImportError:
    winreg = None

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

APP_VERSION = "v3.3"

SNAPSHOT_SIZE = 324824
VEHICLE_SIZE = 1888
WHEEL_SIZE = 260
PATHS_OFFSET = 332
PATHS_SIZE = 1300
PATH_ENTRY_SIZE = 260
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
CONFIG_PATH = os.path.join(CONFIG_DIR, "profile_xbox_v33.json")
LEGACY_CONFIG_NAMES = (
    "profile_xbox_v32.json",
    "profile_xbox_v30.json",
    "profile_xbox_v29.json",
    "profile_xbox_v28.json",
    "profile_xbox_v27.json",
    "profile_xbox_v26.json",
    "profile_xbox_v25.json",
    "profile_xbox_f125.json",
)
# v3.3 迁移时仅继承车身/握把/总增益，不继承旧版过强扳机增益与阈值，确保升级后立即获得细腻手感
INHERITABLE_GAIN_KEYS = (
    "master_gain",
    "oversteer_gain",
    "rear_spin_grip_gain",
    "chassis_gain",
    "road_gain",
    "kerb_gain",
    "shift_gain",
    "grip_gain",
    "redline_gain",
)
LEGACY_V30_EXTRA_KEYS = ()

VEHICLE_CLASS_NAMES = {
    0: "Hypercar",
    2: "LMP2 (ELMS)",
    3: "LMP2",
    4: "LMP3",
    5: "GTE",
    6: "LMGT3",
    8: "PaceCar",
}


def _safe_float(val, default=0.0):
    try:
        fv = float(val)
        return fv if math.isfinite(fv) else default
    except (TypeError, ValueError):
        return default


class WheelData:
    """单个车轮的物理遥测数据（严格对齐 rF2 / LMU TelemWheelV01 260 字节结构）"""
    __slots__ = (
        "rotation", "susp_deflection", "ride_height", "brake_pressure",
        "tire_load", "grip_fract", "lat_patch_vel", "ground_vel",
        "patch_vel", "surface_type", "static_radius_m",
        "flat", "detached", "vert_deflection", "rot_valid",
    )

    def __init__(self, rotation=0.0, susp_deflection=0.0, ride_height=0.0,
                 brake_pressure=0.0, tire_load=0.0, grip_fract=1.0,
                 lat_patch_vel=0.0, ground_vel=0.0, patch_vel=0.0,
                 surface_type=0, static_radius_m=0.335,
                 flat=False, detached=False, vert_deflection=0.0, rot_valid=True):
        self.rotation = rotation                # rad/s (offset 40)
        self.susp_deflection = susp_deflection  # m (offset 0)
        self.ride_height = ride_height          # m (offset 8)
        self.brake_pressure = brake_pressure    # 0..1 (offset 32)
        self.tire_load = tire_load              # N (offset 104)
        self.grip_fract = grip_fract            # 0..1 (offset 112)
        self.lat_patch_vel = lat_patch_vel      # m/s (offset 48)
        self.ground_vel = ground_vel            # m/s (offset 72)
        self.patch_vel = patch_vel              # m/s (offset 56)
        self.surface_type = surface_type        # uint8 (offset 176: 0=dry,1=wet,2/3/4=grass/dirt/gravel,5=rumblestrip)
        self.static_radius_m = static_radius_m  # m (offset 179, cm / 100)
        self.flat = flat                        # bool (offset 177)
        self.detached = detached                # bool (offset 178)
        self.vert_deflection = vert_deflection  # m (offset 180)
        self.rot_valid = rot_valid              # False if raw mRotation was NaN/Inf


class TelemetryFrame:
    """单帧车辆遥测状态数据（v3.2 补齐官方 SDK 车型/电驱/TC/限速/偏航/胎形变字段）"""
    def __init__(self):
        self.connected = False
        self.driving = False
        self.paused = False
        self.in_pits = False
        self.car_name = "未连接"
        self.track_name = "等待游戏运行"
        self.vehicle_class = 255        # IP_VehicleClass (v + 826)
        self.speed_mps = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.ax = 0.0
        self.ay = 0.0
        self.az = 0.0
        self.yaw_rate = 0.0             # mLocalRot.y rad/s (v + 312, +y = yaw right)
        self.steer = 0.0                # mUnfilteredSteering (v + 404)
        self.filtered_steer = 0.0       # mFilteredSteering (v + 436)
        self.throttle = 0.0             # mUnfilteredThrottle (v + 388)
        self.filtered_throttle = 0.0    # mFilteredThrottle (v + 420)
        self.brake = 0.0                # mUnfilteredBrake (v + 396)
        self.filtered_brake = 0.0       # mFilteredBrake (v + 428)
        self.clutch = 0.0               # mUnfilteredClutch (v + 412)
        self.ffb_torque = 0.0           # generic.FFBTorque (offset 68, f32)
        self.steering_shaft_torque = 0.0  # mSteeringShaftTorque (v + 452, f64)
        self.rear_brake_bias = 0.0      # mRearBrakeBias (v + 664, f64)
        self.boost_motor_state = 0      # mElectricBoostMotorState (v + 744)
        self.regen_kw = 0.0             # mRegen kW (v + 768, f32)
        self.speed_limiter_active = False  # mSpeedLimiterActive (v + 748)
        self.tc_level = 0               # mTC (v + 750)
        self.tc_max = 0                 # mTCMax (v + 751)
        self.abs_level = 0              # mABS (v + 756)
        self.abs_max = 0                # mABSMax (v + 757)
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
            "in_pits": self.in_pits,
            "car_name": self.car_name,
            "track_name": self.track_name,
            "vehicle_class": self.vehicle_class,
            "speed_mps": round(self.speed_mps, 4),
            "vx": round(self.vx, 4),
            "vy": round(self.vy, 4),
            "vz": round(self.vz, 4),
            "ax": round(self.ax, 4),
            "ay": round(self.ay, 4),
            "az": round(self.az, 4),
            "yaw_rate": round(self.yaw_rate, 5),
            "steer": round(self.steer, 4),
            "filtered_steer": round(self.filtered_steer, 4),
            "throttle": round(self.throttle, 4),
            "filtered_throttle": round(self.filtered_throttle, 4),
            "brake": round(self.brake, 4),
            "filtered_brake": round(self.filtered_brake, 4),
            "clutch": round(self.clutch, 4),
            "ffb_torque": round(self.ffb_torque, 4),
            "steering_shaft_torque": round(self.steering_shaft_torque, 4),
            "rear_brake_bias": round(self.rear_brake_bias, 4),
            "boost_motor_state": self.boost_motor_state,
            "regen_kw": round(self.regen_kw, 2),
            "speed_limiter_active": self.speed_limiter_active,
            "tc_level": self.tc_level,
            "tc_max": self.tc_max,
            "abs_level": self.abs_level,
            "abs_max": self.abs_max,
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
                    "flat": w.flat,
                    "det": w.detached,
                    "vdef": round(w.vert_deflection, 5),
                    "rval": w.rot_valid,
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
        f.in_pits = bool(d.get("in_pits", False))
        f.car_name = str(d.get("car_name", "ReplayCar"))
        f.track_name = str(d.get("track_name", "ReplayTrack"))
        f.vehicle_class = int(d.get("vehicle_class", 255))
        for attr in (
            "speed_mps", "vx", "vy", "vz", "ax", "ay", "az", "yaw_rate",
            "steer", "filtered_steer", "throttle", "filtered_throttle",
            "brake", "filtered_brake", "clutch", "ffb_torque",
            "steering_shaft_torque", "rear_brake_bias", "regen_kw",
            "rpm", "max_rpm", "last_impact_et", "last_impact_mag", "elapsed_time",
        ):
            if attr in d:
                setattr(f, attr, _safe_float(d[attr], getattr(f, attr)))
        f.boost_motor_state = int(d.get("boost_motor_state", 0))
        f.speed_limiter_active = bool(d.get("speed_limiter_active", False))
        f.tc_level = int(d.get("tc_level", 0))
        f.tc_max = int(d.get("tc_max", 0))
        f.abs_level = int(d.get("abs_level", 0))
        f.abs_max = int(d.get("abs_max", 0))
        f.gear = int(d.get("gear", 1))
        f.abs_active = bool(d.get("abs_active", False))
        f.tc_active = bool(d.get("tc_active", False))
        ws = d.get("wheels", [])
        if len(ws) == 4:
            for i, wd in enumerate(ws):
                f.wheels[i] = WheelData(
                    rotation=_safe_float(wd.get("rot", 0.0)),
                    susp_deflection=_safe_float(wd.get("susp", 0.0)),
                    ride_height=_safe_float(wd.get("ride", 0.0)),
                    brake_pressure=_safe_float(wd.get("bp", 0.0)),
                    tire_load=_safe_float(wd.get("load", 0.0)),
                    grip_fract=_safe_float(wd.get("grip", 1.0), 1.0),
                    lat_patch_vel=_safe_float(wd.get("lat_p", 0.0)),
                    ground_vel=_safe_float(wd.get("g_vel", 0.0)),
                    patch_vel=_safe_float(wd.get("p_vel", 0.0)),
                    surface_type=int(wd.get("surf", 0)),
                    static_radius_m=_safe_float(wd.get("rad", 0.335), 0.335),
                    flat=bool(wd.get("flat", False)),
                    detached=bool(wd.get("det", False)),
                    vert_deflection=_safe_float(wd.get("vdef", 0.0)),
                    rot_valid=bool(wd.get("rval", True)),
                )
        return f


# ==============================================================================
# 第二部分：无死锁一致性切片共享内存读取器（对齐 LMU_Data + LMU_Data_Event）
# ==============================================================================

class LmuSharedMemoryReader:
    """
    直接读取勒芒终极版内置共享内存 LMU_Data（v3.2 无死锁只读双复核版）：
    - MapViewOfFile(..., 0) 自动兼容 324820 (#pragma pack(4)) 与 324824；
    - 修正 LockData.busy 位于字节偏移 4（bytes 0..3 为 waiters）；
    - 读取前检查 busy==0 与 et_before，拷贝切片后复核 busy==0 且 et_before == et_mid == et_after（最多重试 6 次）。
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
        self._last_connect_attempt = -10.0

        self.detected_userdata_dir = ""
        self.detected_player_dir = ""

        # 轻量切片缓冲（总计 < 3KB，避免每帧拷贝 324KB）
        self._buf_generic = bytearray(76)
        self._buf_paths = bytearray(PATHS_SIZE)
        self._buf_scoring_hdr = bytearray(124)
        self._buf_telem_hdr = bytearray(4)
        self._buf_veh = bytearray(VEHICLE_SIZE)
        self._buf_sveh = bytearray(SCORING_VEHICLE_SIZE)
        self._buf_lock = bytearray(8)
        self._buf_et = bytearray(8)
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

    def connect(self, force: bool = False):
        if not self.is_windows:
            return False
        if self.data_ptr:
            return True
        now = time.perf_counter()
        if not force and (now - self._last_connect_attempt) < 1.0:
            return False
        self._last_connect_attempt = now
        try:
            self.data_map = self.kernel32.OpenFileMappingW(FILE_MAP_READ, False, "LMU_Data")
            if not self.data_map:
                self.disconnect()
                return False

            # 传入 0 自动映射整个共享内存段，同时兼容 324820 (#pragma pack(4)) 与 324824 字节大小
            self.data_ptr = self.kernel32.MapViewOfFile(self.data_map, FILE_MAP_READ, 0, 0, 0)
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

            # 顺便读取 SharedMemoryPathData (offset 332..1631) 自动发现 LMU 安装与玩家目录
            try:
                self._copy_slice(self._buf_paths, PATHS_OFFSET, PATHS_SIZE)
                ud = self._read_str(self._buf_paths, 0, PATH_ENTRY_SIZE)
                pp = self._read_str(self._buf_paths, 3 * PATH_ENTRY_SIZE, PATH_ENTRY_SIZE)
                if ud and os.path.isdir(ud):
                    self.detected_userdata_dir = ud
                if pp and os.path.isdir(pp):
                    self.detected_player_dir = pp
                elif ud:
                    cand = os.path.join(ud, "player")
                    if os.path.isdir(cand):
                        self.detected_player_dir = cand
            except Exception:
                pass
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
        """检查官方 LockData.busy（偏移 4..7 int32；偏移 0..3 为 waiters）"""
        if not self.lock_ptr:
            return False
        ctypes.memmove((ctypes.c_char * 8).from_buffer(self._buf_lock), self.lock_ptr, 8)
        return struct.unpack_from("<i", self._buf_lock, 4)[0] != 0

    def read_frame(self, wait_ms: int = 0):
        """无死锁一致性切片读取最新一帧遥测数据（拷贝前后双复核 busy==0 与 mElapsedTime）"""
        if not self.data_ptr and not self.connect():
            return None

        try:
            if self.update_event and wait_ms > 0:
                self.kernel32.WaitForSingleObject(self.update_event, wait_ms)

            for _attempt in range(6):
                if self._is_writer_busy():
                    self.torn_retries += 1
                    time.sleep(0)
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
                # 拷贝 _buf_veh 之前先读 et_before，杜绝 memcpy 写过 offset 12 尚未写到 mWheel 的撕裂漏洞
                self._copy_slice(self._buf_et, v_off + 12, 8)
                et_before = self._read_f64(self._buf_et, 0)

                self._copy_slice(self._buf_veh, v_off, VEHICLE_SIZE)
                et_mid = self._read_f64(self._buf_veh, 12)
                if et_mid != et_before or self._is_writer_busy():
                    self.torn_retries += 1
                    time.sleep(0)
                    continue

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
                self._copy_slice(self._buf_et, v_off + 12, 8)
                et_after = self._read_f64(self._buf_et, 0)
                if self._is_writer_busy() or et_after != et_before or et_mid != et_before:
                    self.torn_retries += 1
                    time.sleep(0)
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
        in_pits = (sveh_b[198] != 0)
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
        frame.in_pits = in_pits
        frame.car_name = model or "未知车辆"
        frame.track_name = track or "未知赛道"
        frame.vehicle_class = int(veh_b[826]) if 826 < len(veh_b) else 255
        frame.speed_mps = speed
        frame.vx, frame.vy, frame.vz = vx, vy, vz
        frame.ax = self._read_f64(veh_b, 208)
        frame.ay = self._read_f64(veh_b, 216)
        frame.az = self._read_f64(veh_b, 224)
        frame.yaw_rate = self._read_f64(veh_b, 312)  # mLocalRot.y rad/s (+y = yaw right)

        # 修复 2 & 3：精准映射 steer (v+404)、filtered_steer (v+436)、clutch (v+412)、filtered_throttle (v+420)、filtered_brake (v+428)
        frame.throttle = max(0.0, min(1.0, self._read_f64(veh_b, 388)))
        frame.brake = max(0.0, min(1.0, self._read_f64(veh_b, 396)))
        frame.steer = max(-1.0, min(1.0, self._read_f64(veh_b, 404)))
        frame.clutch = max(0.0, min(1.0, self._read_f64(veh_b, 412)))
        frame.filtered_throttle = max(0.0, min(1.0, self._read_f64(veh_b, 420)))
        frame.filtered_brake = max(0.0, min(1.0, self._read_f64(veh_b, 428)))
        frame.filtered_steer = max(-1.0, min(1.0, self._read_f64(veh_b, 436)))

        # 新增高价值物理字段：generic.FFBTorque (68, f32)、mSteeringShaftTorque (v+452)、刹车平衡/电驱/TC/ABS等级/限速
        frame.ffb_torque = self._read_f32(gen_b, 68)
        frame.steering_shaft_torque = self._read_f64(veh_b, 452)
        frame.rear_brake_bias = self._read_f64(veh_b, 664)
        frame.boost_motor_state = int(veh_b[744])
        frame.speed_limiter_active = (veh_b[748] != 0)
        frame.tc_level = int(veh_b[750])
        frame.tc_max = int(veh_b[751])
        frame.abs_level = int(veh_b[756])
        frame.abs_max = int(veh_b[757])
        frame.regen_kw = self._read_f32(veh_b, 768)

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
            raw_rot = struct.unpack_from("<d", veh_b, q + 40)[0]
            rot_valid = math.isfinite(raw_rot)
            rot = raw_rot if rot_valid else 0.0
            lat_p = self._read_f64(veh_b, q + 48)
            p_vel = self._read_f64(veh_b, q + 56)
            g_vel = self._read_f64(veh_b, q + 72)
            load = self._read_f64(veh_b, q + 104)
            grip = self._read_f64(veh_b, q + 112)
            surf = veh_b[q + 176] if (q + 176) < VEHICLE_SIZE else 0
            flat = (veh_b[q + 177] != 0) if (q + 177) < VEHICLE_SIZE else False
            detached = (veh_b[q + 178] != 0) if (q + 178) < VEHICLE_SIZE else False
            rad_cm = veh_b[q + 179] if (q + 179) < VEHICLE_SIZE else 0
            rad_m = (rad_cm / 100.0) if (22 <= rad_cm <= 48) else 0.335
            vdef = self._read_f64(veh_b, q + 180) if (q + 188) <= VEHICLE_SIZE else 0.0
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
                flat=flat,
                detached=detached,
                vert_deflection=vdef,
                rot_valid=rot_valid,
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


class XINPUT_BATTERY_INFORMATION(ctypes.Structure):
    _fields_ = [
        ("BatteryType", ctypes.c_ubyte),   # 0=disconnected,1=wired,2=alkaline,3=nimh,255=unknown
        ("BatteryLevel", ctypes.c_ubyte),  # 0=empty,1=low,2=medium,3=full
    ]


_COM_PROTO_CACHE = {}
_EMERGENCY_STOP_CALLBACKS = []
_CONSOLE_HANDLER_REF = None
_EMERGENCY_REGISTERED = False


def register_emergency_stop(fn):
    """注册进程异常退出/控制台关闭时的紧急停震回调（避免手柄长震不止）"""
    global _CONSOLE_HANDLER_REF, _EMERGENCY_REGISTERED
    if fn not in _EMERGENCY_STOP_CALLBACKS:
        _EMERGENCY_STOP_CALLBACKS.append(fn)
    if _EMERGENCY_REGISTERED:
        return
    _EMERGENCY_REGISTERED = True

    def _run_all():
        for cb in list(_EMERGENCY_STOP_CALLBACKS):
            try:
                cb()
            except Exception:
                pass

    atexit.register(_run_all)
    for sig_name in ("SIGINT", "SIGTERM"):
        sig = getattr(signal, sig_name, None)
        if sig is not None:
            try:
                prev = signal.getsignal(sig)
                def _sig_handler(signum, frame, _prev=prev):
                    _run_all()
                    if callable(_prev) and _prev not in (signal.SIG_DFL, signal.SIG_IGN):
                        _prev(signum, frame)
                    elif signum == signal.SIGINT:
                        raise KeyboardInterrupt
                    else:
                        sys.exit(0)
                signal.signal(sig, _sig_handler)
            except Exception:
                pass
    if sys.platform == "win32":
        try:
            k32 = ctypes.WinDLL("kernel32", use_last_error=True)
            HANDLER = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.DWORD)

            def _ctrl_handler(ctrl_type):
                if ctrl_type in (0, 1, 2, 5, 6):  # CTRL_C, BREAK, CLOSE, LOGOFF, SHUTDOWN
                    _run_all()
                return False

            _CONSOLE_HANDLER_REF = HANDLER(_ctrl_handler)
            k32.SetConsoleCtrlHandler(_CONSOLE_HANDLER_REF, True)
        except Exception:
            pass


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
    key = (restype, argtypes)
    proto = _COM_PROTO_CACHE.get(key)
    if proto is None:
        proto = ctypes.WINFUNCTYPE(restype, ctypes.c_void_p, *argtypes)
        _COM_PROTO_CACHE[key] = proto
    return proto(func_addr)


def _com_release(ptr_obj):
    if ptr_obj and getattr(ptr_obj, "value", 0):
        try:
            rel = _com_call(ptr_obj, 2, ctypes.c_ulong)
            rel(ptr_obj)
        except Exception:
            pass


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
                    # 严格限定 Microsoft VID 0x045E 且为游戏手柄，避免向第三方 9 字节 HID 设备误发 0x03 报文
                    if caps.OutputReportByteLength == 9 and attrs.VendorID == 0x045E and is_gamepad:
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

    def write(self, lm: float, rm: float, lt: float, rt: float, force: bool = False, allow_scan: bool = True) -> bool:
        if not self.is_windows or not self._kernel32:
            return False

        now = time.perf_counter()
        if not self._devices:
            if not allow_scan:
                return False
            if now - self._last_scan > 6.0:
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
        # 修复 Nyquist 频闪混叠：常规周期由 18ms(55.5Hz) 降至 10ms(100Hz)，突变(>0.18)/归零 8ms 优先下发
        min_interval = 0.008 if (is_zero or max_delta > 0.18) else 0.010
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
    """四通道自适应 Xbox 四马达脉冲扳机驱动器（v3.2 无泄漏 COM + 断连检测 + 低电量/Steam Input 诊断）"""

    def __init__(self):
        self.is_windows = (sys.platform == "win32")
        self.mode = "正在初始化四马达引擎..."
        self.diag_text = "等待后台驱动线程初始化..."
        self.battery_warning = ""
        self.conflict_warning = ""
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
        self._last_empty_slot_probe = -10.0
        self._last_battery_poll = -10.0
        self._xinput_only_since = None
        self._xinput = None
        self._xinput_has_battery = False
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
            register_emergency_stop(self.emergency_stop_xinput_hid)

    def emergency_stop_xinput_hid(self):
        """线程无关的安全紧急停震（供 atexit/signal/控制台关闭回调使用，不触碰 MTA COM 指针）"""
        try:
            self._hid_bt.write(0.0, 0.0, 0.0, 0.0, force=True, allow_scan=False)
        except Exception:
            pass
        if self._xinput is not None:
            try:
                vib = XINPUT_VIBRATION(0, 0)
                for user_idx in range(4):
                    self._xinput.XInputSetState(user_idx, ctypes.byref(vib))
            except Exception:
                pass

    def init_in_worker_thread(self):
        if not self.is_windows or self._worker_initialized:
            return
        self._worker_initialized = True
        self._hid_bt.scan()
        self._init_gameinput_com()
        self._init_wgi_com()
        self._refresh_diag_text()

    def set_preferred_backend(self, backend_name: str):
        with self._lock:
            self.preferred_backend = str(backend_name or "AUTO").upper()

    def get_ui_status(self):
        with self._lock:
            return (
                self.mode,
                self.diag_text,
                self.hw_lt,
                self.hw_rt,
                self.battery_warning,
                self.conflict_warning,
                self.active_backend,
                self.connected,
            )

    def request_rescan(self):
        """由 UI 线程安全置位，交由已初始化 MTA COM 的工作线程执行重扫"""
        self._rescan_requested = True

    def _run_pending_rescan(self):
        if not self._rescan_requested:
            return
        self._rescan_requested = False
        self._last_wgi_scan = 0.0
        self._hid_bt._last_scan = 0.0
        self._last_empty_slot_probe = -10.0
        if self._gi_cached_device.value:
            _com_release(self._gi_cached_device)
            self._gi_cached_device = ctypes.c_void_p(0)
        self._hid_bt.scan()
        self._scan_wgi_gamepads()
        self._refresh_diag_text()

    def _refresh_diag_text(self):
        slots = ",".join(str(s) for s in self.active_slots) if self.active_slots else "无"
        extra = ""
        if self.battery_warning:
            extra += f" | {self.battery_warning}"
        if self.conflict_warning:
            extra += f" | {self.conflict_warning}"
        self.diag_text = f"HID:{self._hid_bt.diag} | GI:{self._gi_diag} | WGI:{self._wgi_diag} | XInput:[{slots}]{extra}"

    def _init_xinput(self):
        for name in ("xinput1_4.dll", "xinput1_3.dll", "xinput9_1_0.dll"):
            try:
                dll = ctypes.WinDLL(name)
                dll.XInputSetState.argtypes = [wintypes.DWORD, ctypes.POINTER(XINPUT_VIBRATION)]
                dll.XInputSetState.restype = wintypes.DWORD
                dll.XInputGetState.argtypes = [wintypes.DWORD, ctypes.POINTER(XINPUT_STATE)]
                dll.XInputGetState.restype = wintypes.DWORD
                self._xinput = dll
                if hasattr(dll, "XInputGetBatteryInformation"):
                    dll.XInputGetBatteryInformation.argtypes = [
                        wintypes.DWORD, ctypes.c_ubyte, ctypes.POINTER(XINPUT_BATTERY_INFORMATION)
                    ]
                    dll.XInputGetBatteryInformation.restype = wintypes.DWORD
                    self._xinput_has_battery = True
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
            if hasattr(cb, "CoDecrementMTAUsage"):
                cb.CoDecrementMTAUsage.argtypes = [ctypes.c_void_p]
                cb.CoDecrementMTAUsage.restype = ctypes.c_long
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
                    self.hw_lt = max(0.0, min(1.0, float(gstate.leftTrigger)))
                    self.hw_rt = max(0.0, min(1.0, float(gstate.rightTrigger)))

                device = ctypes.c_void_p(0)
                get_dev = _com_call(reading, 6, None, ctypes.POINTER(ctypes.c_void_p))
                get_dev(reading, ctypes.byref(device))
                if device.value:
                    if self._gi_cached_device.value == device.value:
                        # 修复 200 refs/s COM 泄漏：GetDevice 每次均 AddRef，相同指针必须立即 Release！
                        _com_release(device)
                    else:
                        if self._gi_cached_device.value:
                            _com_release(self._gi_cached_device)
                        self._gi_cached_device = device
                _com_release(reading)

            if self._gi_cached_device.value:
                # 断连僵尸检测：IGameInputDevice::GetDeviceStatus (slot 4) & 0x1 (GameInputDeviceConnected)
                try:
                    get_status = _com_call(self._gi_cached_device, 4, ctypes.c_uint32)
                    dev_status = get_status(self._gi_cached_device)
                    if (dev_status & 0x1) == 0:
                        _com_release(self._gi_cached_device)
                        self._gi_cached_device = ctypes.c_void_p(0)
                        self._gi_diag = "设备已断开"
                        return False
                except Exception:
                    pass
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
        if not self._wgi_gamepads and (now - self._last_wgi_scan > 0.50):
            self._last_wgi_scan = now
            self._scan_wgi_gamepads()

        if not self._wgi_gamepads:
            return False

        vib = WGI_GamepadVibration(lm, rm, lt, rt)
        reading = WGI_GamepadReading()
        success_any = False
        valid_pads = []
        last_hr = 0
        got_reading = False
        max_lt = 0.0
        max_rt = 0.0

        for pad in self._wgi_gamepads:
            keep = False
            try:
                get_reading = _com_call(pad, 8, ctypes.c_long, ctypes.POINTER(WGI_GamepadReading))
                hr_r = get_reading(pad, ctypes.byref(reading))
                if hr_r >= 0:
                    got_reading = True
                    if reading.LeftTrigger > max_lt:
                        max_lt = reading.LeftTrigger
                    if reading.RightTrigger > max_rt:
                        max_rt = reading.RightTrigger

                put_vib = _com_call(pad, 7, ctypes.c_long, WGI_GamepadVibration)
                hr = put_vib(pad, vib)
                last_hr = hr
                if hr >= 0:
                    success_any = True
                    keep = True
                    valid_pads.append(pad)
            except Exception as e:
                self._wgi_diag = f"写入异常:{e}"
            if not keep:
                _com_release(pad)

        if got_reading:
            self.hw_lt = max(0.0, min(1.0, float(max_lt)))
            self.hw_rt = max(0.0, min(1.0, float(max_rt)))

        self._wgi_gamepads = valid_pads
        if success_any:
            self._wgi_diag = f"运行中(手柄={len(valid_pads)},需前台焦点)"
        else:
            self._wgi_diag = f"失败(0x{last_hr & 0xFFFFFFFF:08X})"
        return success_any

    def _poll_battery_warnings(self, now: float):
        if not self._xinput or not self._xinput_has_battery or not self.active_slots:
            self.battery_warning = ""
            return
        if (now - self._last_battery_poll) < 5.0:
            return
        self._last_battery_poll = now
        low_slots = []
        binfo = XINPUT_BATTERY_INFORMATION()
        for slot in self.active_slots:
            try:
                rc = self._xinput.XInputGetBatteryInformation(slot - 1, 0, ctypes.byref(binfo))
                if rc == 0 and binfo.BatteryType in (2, 3) and binfo.BatteryLevel <= 1:
                    lvl_txt = "耗尽" if binfo.BatteryLevel == 0 else "低电量"
                    low_slots.append(f"槽{slot}{lvl_txt}")
            except Exception:
                pass
        if low_slots:
            self.battery_warning = f"⚠ 手柄{','.join(low_slots)}(扳机震动可能被固件自动停用!)"
        else:
            self.battery_warning = ""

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

            now = time.perf_counter()
            # 热路径优化：已连接槽位按 200Hz/5Hz 读取，空槽位仅每 1.5s 探测一次，避免 800/s SetupAPI 开销
            poll_active = (
                (not in_game_driving)
                or (self.active_backend not in ("HID", "GI"))
                or (now - self._last_xinput_poll >= 0.20)
            )
            probe_empty = (now - self._last_empty_slot_probe >= 1.5)
            if self._xinput is not None and (poll_active or probe_empty):
                if poll_active:
                    self._last_xinput_poll = now
                if probe_empty:
                    self._last_empty_slot_probe = now
                slots_to_check = range(4) if probe_empty else [s - 1 for s in self.active_slots]
                active_xinput = []
                state = XINPUT_STATE()
                got_xi_input = False
                xi_lt = 0.0
                xi_rt = 0.0
                for user_idx in slots_to_check:
                    if self._xinput.XInputGetState(user_idx, ctypes.byref(state)) == 0:
                        active_xinput.append(user_idx + 1)
                        got_xi_input = True
                        cur_lt = state.Gamepad.bLeftTrigger / 255.0
                        cur_rt = state.Gamepad.bRightTrigger / 255.0
                        if cur_lt > xi_lt:
                            xi_lt = cur_lt
                        if cur_rt > xi_rt:
                            xi_rt = cur_rt
                if probe_empty:
                    self.active_slots = active_xinput
                else:
                    self.active_slots = active_xinput
                if got_xi_input:
                    self.hw_lt = xi_lt
                    self.hw_rt = xi_rt
                elif not active_xinput and self.active_backend not in ("GI", "WGI"):
                    self.hw_lt = 0.0
                    self.hw_rt = 0.0
            else:
                active_xinput = self.active_slots

            self._poll_battery_warnings(now)

            if self.preferred_backend == "HID":
                order = ("HID", "GI", "WGI")
            elif self.preferred_backend == "GAMEINPUT":
                order = ("GI", "HID", "WGI")
            elif self.preferred_backend == "WGI":
                order = ("WGI", "GI", "HID")
            else:
                order = ("GI", "HID", "WGI") if self.active_backend == "GI" else ("HID", "GI", "WGI")

            # 若 AUTO 模式下 GI/WGI 已正常接管且当前无已打开蓝牙 HID 句柄，严禁在 200Hz 循环中周期扫描 HID
            allow_hid_scan = not (self.preferred_backend == "AUTO" and self.active_backend in ("GI", "WGI") and not self._hid_bt._devices)

            ok_backend = None
            for ch in order:
                if ch == "HID" and self._hid_bt.write(lm, rm, lt, rt, allow_scan=allow_hid_scan):
                    ok_backend = "HID"
                    break
                elif ch == "GI" and self._write_gameinput_vibration(lm, rm, lt, rt):
                    ok_backend = "GI"
                    break
                elif ch == "WGI" and self._write_wgi_vibration(lm, rm, lt, rt):
                    ok_backend = "WGI"
                    break

            if ok_backend is not None:
                self._xinput_only_since = None
                self.conflict_warning = ""
                self.connected = True
                self.trigger_motor_active = True
                self.active_backend = ok_backend
                names = {
                    "HID": "蓝牙 HID 0x03 硬件直驱（支持全屏后台震动）",
                    "GI": "GameInput 后台四马达直驱（支持全屏后台震动）",
                    "WGI": "WGI 前台四马达（切回游戏会静音，建议用 GameInput 或蓝牙）",
                }
                self.mode = f"已激活 {names[ok_backend]}"
                self._refresh_diag_text()
                return True

            self.trigger_motor_active = False
            self.active_backend = "XINPUT" if active_xinput else "NONE"
            if active_xinput:
                if self._xinput_only_since is None:
                    self._xinput_only_since = now
                elif (now - self._xinput_only_since) > 3.0:
                    self.conflict_warning = "⚠ 仅检测到 XInput 双马达：若用 Steam 请关闭 LMU(2399420) 的 Steam Input"
            else:
                self._xinput_only_since = None
                self.conflict_warning = ""

            self._refresh_diag_text()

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
                self._hid_bt.write(0.0, 0.0, 0.0, 0.0, force=True, allow_scan=False)
                if self._gi_cached_device.value:
                    params = GameInputRumbleParams(0.0, 0.0, 0.0, 0.0)
                    set_rumble = _com_call(self._gi_cached_device, 10, None, ctypes.POINTER(GameInputRumbleParams))
                    set_rumble(self._gi_cached_device, ctypes.byref(params))
                if self._wgi_gamepads:
                    vib = WGI_GamepadVibration(0.0, 0.0, 0.0, 0.0)
                    for pad in self._wgi_gamepads:
                        put_vib = _com_call(pad, 7, ctypes.c_long, WGI_GamepadVibration)
                        put_vib(pad, vib)
                if self._xinput:
                    vib = XINPUT_VIBRATION(0, 0)
                    for user_idx in range(4):
                        self._xinput.XInputSetState(user_idx, ctypes.byref(vib))
            except Exception:
                pass

    def close(self):
        """必须在初始化 COM 的同一 MTA 工作线程内调用以安全释放所有 COM 接口"""
        self.stop()
        with self._lock:
            if self._gi_cached_device.value:
                _com_release(self._gi_cached_device)
                self._gi_cached_device = ctypes.c_void_p(0)
            if self._gameinput.value:
                _com_release(self._gameinput)
                self._gameinput = ctypes.c_void_p(0)
            for pad in self._wgi_gamepads:
                _com_release(pad)
            self._wgi_gamepads = []
            for iface_name in ("_pad_statics2", "_pad_statics", "_raw_statics"):
                ptr = getattr(self, iface_name, None)
                if ptr and getattr(ptr, "value", 0):
                    _com_release(ptr)
                    setattr(self, iface_name, ctypes.c_void_p(0))
            if self._combase and self._wgi_cookie.value:
                try:
                    if hasattr(self._combase, "CoDecrementMTAUsage"):
                        self._combase.CoDecrementMTAUsage(self._wgi_cookie)
                except Exception:
                    pass
                self._wgi_cookie = ctypes.c_void_p(0)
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
    v3.2 物理力反馈引擎（融合 F1 25 Priority Ducking + 地平线遥测直驱脉冲扳机）：
    - 200ms 遥测停滞看门狗、每车锁存四轮悬空/气顶过滤、局部接地速度/偏航角补偿滑移率；
    - 区分 LMGT3 ABS（22Hz 弹脚且不掏空握把）与 Hypercar/LMP2/GTE 无 ABS（内侧轻载轮防误锁、摩擦圆收紧）；
    - RT 激活 TC 24Hz 点射干预 + 6%→18% 渐进打滑雷达（严守长耐力护手上限）；
    - 修正左手系 (+x=左) 甩尾方向与 ax 回退符号、倒滑 (>90°) 保护、steering_shaft_torque 推头轻感与路肩避让压制。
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

        # 物理微分去重、停滞看门狗与前瞻状态量
        self.last_elapsed_time = -1.0
        self._last_et_advance_wall = None
        self._car_has_load_sensor = False
        self._peak_steer_torque = 0.0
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
        self.rt_pulse_phase = 0.0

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
        self.front_slip_ang_deg = 0.0
        self.lat_g = 0.0
        self.brake_stage = 0
        self.steer_over_amount = 0.0  # |steer - filtered_steer| 供 Mini-HUD 教练指示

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
            self._last_et_advance_wall = None
            self._car_has_load_sensor = False
            self._peak_steer_torque = 0.0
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
            self.front_slip_ang_deg = self.steer_over_amount = 0.0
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
            self._last_et_advance_wall = None
            self.lt_source = "非驾驶状态"
            self.rt_source = "护手待机"
            self.grip_source = "非驾驶状态"
            return 0.0, 0.0, 0.0, 0.0

        self._reset_radius_if_car_changed(frame)
        self._update_wheel_radii(frame)

        safe_dt = max(0.001, min(0.05, dt))

        # 物理微分去重 + 200ms 停滞看门狗（游戏卡顿/回放暂停未清共享内存时自动静音）
        if frame.elapsed_time > 0.0:
            if self.last_elapsed_time < 0.0 or frame.elapsed_time < self.last_elapsed_time:
                is_new_physics_frame = True
                telem_dt = safe_dt
                self.last_elapsed_time = frame.elapsed_time
                self._last_et_advance_wall = now
            elif frame.elapsed_time > self.last_elapsed_time + 1e-6:
                is_new_physics_frame = True
                telem_dt = max(0.002, min(0.05, frame.elapsed_time - self.last_elapsed_time))
                self.last_elapsed_time = frame.elapsed_time
                self._last_et_advance_wall = now
            else:
                is_new_physics_frame = False
                telem_dt = safe_dt
                if self._last_et_advance_wall is not None and (now - self._last_et_advance_wall) > 0.200:
                    self.pre_lock_level = self.full_lock_level = 0.0
                    self.rear_pre_lock_level = self.rear_full_lock_level = 0.0
                    self.pre_spin_level = self.full_spin_level = 0.0
                    self.oversteer_level = self.understeer_level = self.chassis_load_level = 0.0
                    self.road_left = self.road_right = 0.0
                    self.brake_stage = 0
                    self.lt_source = "遥测帧停滞保护 (静音)"
                    self.rt_source = "遥测帧停滞保护 (静音)"
                    self.grip_source = "遥测帧停滞保护 (静音)"
                    return 0.0, 0.0, 0.0, 0.0
        else:
            is_new_physics_frame = True
            telem_dt = safe_dt
            self._last_et_advance_wall = now

        speed = max(0.0, frame.speed_mps)
        brake = max(frame.brake, frame.filtered_brake) if frame.filtered_brake > 0.0 else frame.brake
        throttle = frame.throttle
        self.steer_over_amount = max(0.0, abs(frame.steer) - abs(frame.filtered_steer))

        vx = frame.vx if abs(frame.vx) < 120.0 else 0.0
        vz = frame.vz if abs(frame.vz) < 140.0 else 0.0
        ax = frame.ax if abs(frame.ax) < 80.0 else 0.0
        ay = frame.ay if abs(frame.ay) < 80.0 else 0.0
        yaw_rate = frame.yaw_rate if abs(frame.yaw_rate) < 10.0 else 0.0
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

        # 每车锁存轮荷传感器有效性（彻底修复四轮腾空/气顶换胎时 max(loads)<=300 误关闭过滤的 bug）
        loads = [max(0.0, w.tire_load) for w in frame.wheels]
        if max(loads) > 500.0:
            self._car_has_load_sensor = True
        wheel_grounded = [
            (not w.detached) and w.rot_valid and ((loads[i] >= 150.0) if self._car_has_load_sensor else True)
            for i, w in enumerate(frame.wheels)
        ]

        # 1. 局部接地参考速度 (ground_vel 优先 / 偏航角速度补偿回退) + 轮胎垂向形变动态轮径
        v_wheels = []
        v_refs = []
        has_local_gvel = []
        for i, w in enumerate(frame.wheels):
            r_eff = self.wheel_radius[i]
            if 0.0 < w.vert_deflection < 0.035:
                r_eff = max(0.22, r_eff - 0.35 * w.vert_deflection)
            v_wheels.append(abs(w.rotation) * r_eff)

            g_abs = abs(w.ground_vel)
            if speed > 3.5 and g_abs > 3.5 and (0.45 * speed <= g_abs <= 1.55 * speed):
                v_refs.append(g_abs)
                has_local_gvel.append(True)
            elif speed > 3.5 and abs(yaw_rate) > 0.02:
                # LMU 左手系 +y 右偏航：左轮(0,2)外侧更快 +0.82*yaw_rate，右轮(1,3)内侧更慢 -0.82*yaw_rate
                half_track = 0.82 if i in (0, 2) else -0.82
                v_yaw = speed + half_track * yaw_rate
                v_refs.append(max(3.5, min(speed * 1.45, max(speed * 0.55, v_yaw))))
                has_local_gvel.append(True)
            else:
                v_refs.append(speed)
                has_local_gvel.append(False)

        grounded_front_v = [v_wheels[i] for i in (0, 1) if wheel_grounded[i]]
        v_front_ref = max(grounded_front_v) if grounded_front_v else max(v_wheels[0], v_wheels[1])

        inst_brake_slips = [0.0, 0.0, 0.0, 0.0]
        if frame.gear >= 0 and speed > 3.5:
            for i in range(4):
                if not wheel_grounded[i]:
                    inst_brake_slips[i] = 0.0
                    continue
                ref_i = max(3.5, v_refs[i])
                slip_vs_ref = max(0.0, (ref_i - v_wheels[i]) / ref_i)
                if i >= 2 and not has_local_gvel[i]:
                    same_front_idx = i - 2
                    f_ref = v_wheels[same_front_idx] if wheel_grounded[same_front_idx] else v_front_ref
                    if f_ref > 5.0:
                        slip_vs_front = max(0.0, (f_ref - v_wheels[i]) / f_ref)
                        inst_brake_slips[i] = max(slip_vs_ref, slip_vs_front * 0.95)
                    else:
                        inst_brake_slips[i] = slip_vs_ref
                else:
                    inst_brake_slips[i] = slip_vs_ref

        # 车身侧滑角 + 倒滑保护（LMU 中 -z 为车头方向，vz >= -0.5 说明车身横摆/倒滑 >= 90°）
        if speed > 5.0:
            if vz >= -0.5:
                self.slip_angle_deg = 90.0 + math.degrees(math.atan2(max(0.0, vz), max(0.5, abs(vx))))
            else:
                self.slip_angle_deg = math.degrees(math.atan2(abs(vx), max(3.5, -vz)))
        else:
            self.slip_angle_deg = 0.0

        plank_bottom = 0.0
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

            # 垂向冲击按 telem_dt 归一化 + 高速底板蹭地 (plank bottoming)
            ay_jerk = min(45.0, abs(ay - self.prev_ay) / max(0.005, telem_dt) * 0.01)
            self.prev_ay = ay
            self.vert_comp = clamp01((ay_jerk - 1.0) / 9.0) if speed > 5.0 else 0.0

        if speed > 45.0:
            f_rides = [frame.wheels[i].ride_height for i in (0, 1) if wheel_grounded[i] and frame.wheels[i].ride_height > 0.0]
            if f_rides and min(f_rides) < 0.0035:
                plank_bottom = clamp01((0.0035 - min(f_rides)) / 0.0030)

        # 前后轮速度归一化侧偏角（提前计算以支持摩擦圆预抱死收紧）
        front_lat_vel = max(
            abs(frame.wheels[0].lat_patch_vel) if (wheel_grounded[0] and abs(frame.wheels[0].lat_patch_vel) < 60.0) else 0.0,
            abs(frame.wheels[1].lat_patch_vel) if (wheel_grounded[1] and abs(frame.wheels[1].lat_patch_vel) < 60.0) else 0.0,
        )
        rear_lat_vel = max(
            abs(frame.wheels[2].lat_patch_vel) if (wheel_grounded[2] and abs(frame.wheels[2].lat_patch_vel) < 60.0) else 0.0,
            abs(frame.wheels[3].lat_patch_vel) if (wheel_grounded[3] and abs(frame.wheels[3].lat_patch_vel) < 60.0) else 0.0,
        )
        ref_spd = max(12.0, speed)
        front_slip_ang_deg = math.degrees(math.atan2(front_lat_vel, ref_spd)) if speed > 6.0 else 0.0
        rear_slip_ang_deg = math.degrees(math.atan2(rear_lat_vel, ref_spd)) if speed > 6.0 else 0.0
        self.front_slip_ang_deg = front_slip_ang_deg

        # 2. 前瞻刹车滑移率计算（前轮 + 后轮降挡增益）
        lookahead_sec = max(0.0, min(0.25, params.get("lock_lookahead_ms", 65.0) / 1000.0))
        rear_pre_sens = max(0.5, params.get("rear_pre_lock_sens", 1.05))
        downshift_boost = max(1.0, params.get("downshift_lock_boost", 1.20)) if in_downshift_window else 1.0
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

        # 计算轮荷加权轴滑移（用于无 ABS 车型区分“内侧轻载轮微锁”与“整轴真抱死”）
        f_load_sum = (loads[0] if wheel_grounded[0] else 0.0) + (loads[1] if wheel_grounded[1] else 0.0)
        if self._car_has_load_sensor and f_load_sum > 300.0:
            w_fl = (loads[0] / f_load_sum) if wheel_grounded[0] else 0.0
            w_fr = (loads[1] / f_load_sum) if wheel_grounded[1] else 0.0
            front_weighted_inst = w_fl * inst_brake_slips[0] + w_fr * inst_brake_slips[1]
            dom_f_idx = 0 if inst_brake_slips[0] >= inst_brake_slips[1] else 1
            dom_f_share = w_fl if dom_f_idx == 0 else w_fr
            inside_front_unloaded_only = (dom_f_share < 0.24) and (front_weighted_inst < params.get("lock_threshold", 0.150) * 0.85)
        else:
            front_weighted_inst = max_front_inst
            inside_front_unloaded_only = False

        self.front_slip_pct = clamp01(max_front_inst)
        self.rear_brake_slip_pct = clamp01(max_rear_inst)
        self.pred_lock_slip_pct = clamp01(max(max_front_pred, max_rear_pred))

        base_pre_lock = params.get("pre_lock_threshold", 0.065)
        # 摩擦圆收紧：带转向循迹刹车时前轮侧偏角越大，预抱死阈值适度提前最多 20%
        pre_lock_start = base_pre_lock * (1.0 - 0.20 * clamp01(front_slip_ang_deg / 8.0))
        full_lock_start = params.get("lock_threshold", 0.165)
        if full_lock_start <= pre_lock_start + 0.03:
            full_lock_start = pre_lock_start + 0.03
        full_lock_exit = full_lock_start * 0.82  # 施密特滞回退出线

        # 车型 ABS 模式判定 (0=AUTO, 1=强制无ABS, 2=强制ABS)
        class_mode = int(round(params.get("class_mode", 0)))
        abs_gain = params.get("abs_gain", 0.55)
        abs_allowed_class = (class_mode != 1)
        abs_engaging = bool(abs_allowed_class and frame.abs_active and brake > 0.05 and speed > 3.5)

        # 2a. 前轮三级线性抱死 + 施密特滞回（ABS 介入期间不锁存 3 级真抱死，也不掏空握把）
        front_braking = (frame.gear >= 0) and (
            (brake > 0.03) or (frame.wheels[0].brake_pressure > 0.04) or (frame.wheels[1].brake_pressure > 0.04)
        )
        if front_braking and speed > 3.5 and not (abs_engaging and frame.vehicle_class == 6):
            if abs_engaging:
                self.front_full_lock_latched = False
                self.full_lock_level = 0.0
                self.pre_lock_level = clamp01((max_front_pred - pre_lock_start) / max(0.03, full_lock_start - pre_lock_start)) if max_front_pred >= pre_lock_start else 0.0
            elif inside_front_unloaded_only and max_front_inst >= full_lock_start:
                # 无 ABS 车型内侧轻载轮单轮微锁：保留 LT 提醒 (上限 2 级 65%)，绝不误锁 3 级或掏空方向盘
                self.front_full_lock_latched = False
                self.full_lock_level = 0.0
                self.pre_lock_level = min(0.65, max(0.35, (max_front_inst - pre_lock_start) / max(0.05, full_lock_start - pre_lock_start)))
            else:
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

        # 2b. 后轮刹车 / 降挡锁死 + 施密特滞回（移除纯松油滑行误触发，保护 Lift-and-Coast 省油技术）
        rear_pre_start = max(0.025, pre_lock_start * 0.90)
        rear_full_start = max(rear_pre_start + 0.03, full_lock_start * 0.92)
        rear_full_exit = rear_full_start * 0.82
        regen_braking = (frame.boost_motor_state == 3 and abs(frame.regen_kw) > 25.0 and brake > 0.01)
        rear_can_lock = (frame.gear >= 0) and (
            (brake > 0.015)
            or (frame.wheels[2].brake_pressure > 0.03)
            or (frame.wheels[3].brake_pressure > 0.03)
            or in_downshift_window
            or regen_braking
        )
        if rear_can_lock and speed > 3.5 and not (abs_engaging and frame.vehicle_class == 6):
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
        # v3.3 移除剧烈的 35ms 82% 起振撞击脉冲（参考地平线/F1 25 丝滑渐进触发）
        self.lt_kick_until = 0.0
        self.prev_pre_lock_active = (any_pre_lock >= 0.42)
        lt_kick_active = False

        # 3. 后轮（及 AWD LMH 前电驱轮）油门空转打滑（使用局部接地参考速度 + 湿地/路肩收紧）
        spin_indices = [2, 3]
        if frame.boost_motor_state == 2 and speed > 33.0:
            spin_indices = [0, 1, 2, 3]
        rear_spins = []
        low_grip_driven_surface = False
        for i in spin_indices:
            if wheel_grounded[i] and (speed > 2.0 or throttle > 0.15):
                ref_s = max(v_refs[i], 6.0)
                overspeed = max(0.0, v_wheels[i] - ref_s)
                rear_spins.append(overspeed / ref_s)
                if frame.wheels[i].surface_type in (1, 2, 3, 4, 5):
                    low_grip_driven_surface = True
            else:
                rear_spins.append(0.0)

        max_rear_spin = max(rear_spins) if rear_spins else 0.0
        self.rear_spin_slip_pct = clamp01(max_rear_spin)

        surf_spin_scale = 0.85 if low_grip_driven_surface else 1.0
        pre_spin_start = params.get("pre_spin_threshold", 0.06) * surf_spin_scale
        full_spin_start = params.get("spin_threshold", 0.16) * surf_spin_scale
        if full_spin_start <= pre_spin_start + 0.02:
            full_spin_start = pre_spin_start + 0.02

        if throttle > 0.05 and not frame.speed_limiter_active:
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

        # 失控源 2：后轮速度归一化侧偏角失控
        if speed > 7.0 and rear_slip_ang_deg > dd_warn_deg and rear_slip_ang_deg > front_slip_ang_deg * 1.10:
            t_rlat = clamp01((rear_slip_ang_deg - dd_warn_deg) / max(2.0, dd_loss_deg - dd_warn_deg))
            ctrl_rear_lat = (1.0 - t_rlat) ** 2.0
        else:
            ctrl_rear_lat = 1.0

        # 转向柱扭矩自回正跌落监测（仅在真实采集到 steering_shaft_torque > 2Nm 时启用）
        st_abs = abs(frame.steering_shaft_torque)
        if st_abs > self._peak_steer_torque:
            self._peak_steer_torque = st_abs
        elif speed > 10.0:
            self._peak_steer_torque = max(0.0, self._peak_steer_torque - safe_dt * 0.15)
        torque_drop = 0.0
        if self._peak_steer_torque > 2.0 and speed > 10.0 and front_slip_ang_deg > 6.5:
            ratio_t = st_abs / self._peak_steer_torque
            if ratio_t < 0.72:
                torque_drop = clamp01((0.72 - ratio_t) / 0.40)

        # 失控源 3：常规推头绝不掏空！仅当极端前轮洗出 (>16°) 或真实扭矩大幅跌落时温和变轻
        if speed > 10.0 and front_slip_ang_deg > 16.0:
            ctrl_understeer = 1.0 - 0.65 * clamp01((front_slip_ang_deg - 16.0) / 8.0)
        elif torque_drop > 0.05:
            ctrl_understeer = 1.0 - 0.30 * torque_drop
        else:
            ctrl_understeer = 1.0

        # 失控源 4 & 5：无 ABS 整轴完全抱死滑冰 / 极端后轮失控空转 (>32%)
        ctrl_lockup = 0.0 if (any_full_lock > 0.01 and not abs_engaging) else 1.0
        ctrl_spin = (1.0 - clamp01((max_rear_spin - 0.32) / 0.25)) ** 1.8 if max_rear_spin > 0.32 else 1.0

        raw_target_ctrl = min(ctrl_angle, ctrl_rear_lat, ctrl_understeer, ctrl_lockup, ctrl_spin)
        if raw_target_ctrl < 0.06:
            raw_target_ctrl = 0.0

        # 真实轮荷重心左右偏向（-1=左侧受载重，+1=右侧受载重）
        # 修正左手系 (+x=左)：右弯离心力使左侧受载 (load_bias < 0)，向心加速度向右为 ax < 0，故回退使用 +ax/15.0！
        load_l = loads[0] + loads[2]
        load_r = loads[1] + loads[3]
        if load_l + load_r > 500.0:
            load_bias = max(-1.0, min(1.0, (load_r - load_l) / (load_l + load_r) * 2.2))
        else:
            load_bias = max(-1.0, min(1.0, ax / 15.0))

        # 三态滞回状态机
        if raw_target_ctrl <= 0.08:
            self.dd_state = "LOST_GRIP"
        elif self.dd_state == "LOST_GRIP":
            can_recover = (
                (self.slip_angle_deg <= dd_recover_deg)
                and (self.slip_angle_rate_ema <= 2.0)
                and (ctrl_lockup > 0.5)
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

        # 速度归一化 oversteer_level（修复高速弯 250km/h 下 raw rear_lat_vel > 1.3 误震！）
        oversteer_start = 2.8
        if speed > 6.0 and self.slip_angle_deg >= oversteer_start:
            self.oversteer_level = clamp01((self.slip_angle_deg - oversteer_start) / max(2.0, dd_loss_deg - oversteer_start))
        elif speed > 7.0 and rear_slip_ang_deg > 3.2:
            self.oversteer_level = clamp01((rear_slip_ang_deg - 3.2) / max(2.0, dd_loss_deg - 3.2))
        else:
            self.oversteer_level = 0.0

        chassis_gain = params.get("chassis_gain", 1.35)
        if speed > 6.5 and self.lat_g > 0.30:
            self.chassis_load_level = clamp01((self.lat_g - 0.30) / 1.75)
        else:
            self.chassis_load_level = 0.0

        if speed > 8.5 and self.lat_g > 0.75 and self.oversteer_level < 0.35:
            us_raw = clamp01((front_slip_ang_deg - 5.5) / 6.5) if front_slip_ang_deg > 5.5 else 0.0
            self.understeer_level = clamp01(max(us_raw, torque_drop * 0.85))
        else:
            self.understeer_level = 0.0

        # 5. 路面纹理细分 + 死区降噪（消除直道 1.5mm 微颠簸导致 78% 持续震手）
        rpm_ratio = frame.rpm / max(1000.0, frame.max_rpm)
        self.redline_level = clamp01((rpm_ratio - 0.96) / 0.035) if rpm_ratio >= 0.96 else 0.0

        road_gain = params.get("road_gain", 1.25)
        kerb_gain = params.get("kerb_gain", 1.45)

        sv_l = max(0.0, (self.susp_vels[0] * 0.62 + self.susp_vels[2] * 0.38) - 0.035)
        sv_r = max(0.0, (self.susp_vels[1] * 0.62 + self.susp_vels[3] * 0.38) - 0.035)
        raw_road_l = min(0.42, clamp01(sv_l * 1.8 * road_gain))
        raw_road_r = min(0.42, clamp01(sv_r * 1.8 * road_gain))

        kerb_mod = 0.70 + 0.30 * (1.0 if math.sin(2.0 * math.pi * 32.0 * now) >= 0.0 else -1.0)
        offtrack_mod = 0.65 + 0.35 * math.sin(2.0 * math.pi * 11.0 * now)

        on_kerb_l = (frame.wheels[0].surface_type == 5 or frame.wheels[2].surface_type == 5) and speed > 3.0
        on_kerb_r = (frame.wheels[1].surface_type == 5 or frame.wheels[3].surface_type == 5) and speed > 3.0
        on_rough_l = (frame.wheels[0].surface_type in (2, 3, 4) or frame.wheels[2].surface_type in (2, 3, 4)) and speed > 3.0
        on_rough_r = (frame.wheels[1].surface_type in (2, 3, 4) or frame.wheels[3].surface_type in (2, 3, 4)) and speed > 3.0

        # Xbox 右握把偏心块较轻，右侧路肩补偿 1.18x 保持左右体感均衡，同时严格维持单侧立体声隔离
        kerb_l = min(0.88, clamp01(0.72 * kerb_gain * kerb_mod)) if on_kerb_l else 0.0
        kerb_r = min(0.95, clamp01(0.72 * 1.18 * kerb_gain * kerb_mod)) if on_kerb_r else 0.0
        rough_l = min(0.75, clamp01(0.52 * road_gain * offtrack_mod)) if on_rough_l else 0.0
        rough_r = min(0.75, clamp01(0.52 * road_gain * offtrack_mod)) if on_rough_r else 0.0

        self.road_left = clamp01(soft_mix(soft_mix(raw_road_l, kerb_l), rough_l))
        self.road_right = clamp01(soft_mix(soft_mix(raw_road_r, kerb_r), rough_r))

        if frame.last_impact_et > self.prev_impact_et and frame.last_impact_mag > 40.0:
            self.prev_impact_et = frame.last_impact_et
            self.impact_until = now + 0.18
            self.impact_strength = clamp01(frame.last_impact_mag / 1500.0)
        impact_now = self.impact_strength if now < self.impact_until else 0.0

        # 6. 左脉冲扳机 (LT)：地平线 × F1 25 细腻柔顺校准（升余弦微脉冲 + 凸曲线 + 共振上限封顶）
        master = params.get("master_gain", 1.0)
        lt_cap = clamp01(params.get("lt_trigger_cap", 0.58))
        pre_lock_gain = params.get("pre_lock_gain", 0.80)
        lock_gain = params.get("lock_gain", 0.88)
        rear_lock_gain = params.get("rear_lock_gain", 0.95)
        speed_fade = clamp01((speed - 3.5) / 2.0)

        lt_out = 0.0
        travel_mod_front = 0.78 + 0.22 * clamp01(brake)

        if abs_engaging:
            # GT3 ABS 优先于普通抱死：18Hz 升余弦液压弹脚，谷底彻底归零、轻盈不震手
            self.brake_stage = 1
            if abs_gain > 0.01 and lt_cap > 0.01:
                ph_abs = (now * 18.0) % 1.0
                abs_wave = (0.5 - 0.5 * math.cos(2.0 * math.pi * (ph_abs / 0.55))) if ph_abs < 0.55 else 0.0
                abs_amp = clamp01((0.52 + 0.34 * clamp01(max_front_inst / 0.18)) * abs_gain * lt_cap)
                lt_out = abs_amp * abs_wave * speed_fade
                self.lt_source = f"ABS 液压微脉冲 (18Hz 升余弦 · 滑移 {max_front_inst*100:.1f}%)"
            else:
                lt_out = 0.0
                self.lt_source = "ABS 介入 (已关闭弹脚提示)"
        elif any_full_lock > 0.01 and lock_gain > 0.0 and lt_cap > 0.01:
            self.brake_stage = 3
            is_front = (self.full_lock_level >= self.rear_full_lock_level)
            # 16Hz 正弦揉胎调制，封顶于 lt_trigger_cap，避免 100% 塑料壳共振爆音
            scrub_mod = 0.84 + 0.16 * (0.5 + 0.5 * math.sin(2.0 * math.pi * 16.0 * now))
            if is_front:
                lt_out = clamp01(scrub_mod * lock_gain * lt_cap * speed_fade)
                self.lt_source = f"3级 · 前轮完全抱死 (上限 {int(lt_cap*100)}% · 握把掏空)"
            else:
                lt_out = clamp01(scrub_mod * lock_gain * rear_lock_gain * lt_cap * speed_fade)
                self.lt_source = f"3级 · 后轮完全抱死 (上限 {int(lt_cap*100)}% · 握把掏空)"
        elif any_pre_lock > 0.01 and pre_lock_gain > 0.0 and lt_cap > 0.01:
            # F1 25 × 地平线：凸指数 p**1.55 渐进增益 + 低底噪通透谷底 + 升余弦钟形微脉冲
            is_front = (self.pre_lock_level >= self.rear_pre_lock_level)
            p = clamp01(self.pre_lock_level if is_front else self.rear_pre_lock_level)
            axle_gain = pre_lock_gain if is_front else (pre_lock_gain * rear_lock_gain)
            t_mod = travel_mod_front if is_front else max(0.88, travel_mod_front)

            freq = (8.0 * ((18.0 / 8.0) ** p)) if is_front else (6.5 * ((13.5 / 6.5) ** p))
            width = 0.42 + 0.52 * (p ** 1.25)
            floor_ratio = 0.35 * (p ** 2.0)
            amp = clamp01((0.16 + 0.68 * (p ** 1.55)) * t_mod * axle_gain)

            self.lt_pulse_phase = (self.lt_pulse_phase + safe_dt * freq) % 1.0
            ph = self.lt_pulse_phase
            if ph < width:
                bell = 0.5 - 0.5 * math.cos(2.0 * math.pi * (ph / width))
                env = floor_ratio + (1.0 - floor_ratio) * bell
            else:
                env = floor_ratio
            lt_out = clamp01(amp * env * lt_cap * speed_fade)

            self.brake_stage = 1 if p < 0.50 else 2
            tag = "前轮" if is_front else ("降挡后轮" if in_downshift_window else "后轮")
            if is_front and inside_front_unloaded_only:
                tag = "内前轻载微锁"
            self.lt_source = f"细腻预抱死 {int(p*100)}% · {tag} ({freq:.1f}Hz / 峰值≤{int(lt_cap*100)}%)"
        else:
            self.brake_stage = 0
            self.lt_pulse_phase = 0.0
            self.lt_source = "0级 · 抓地安全 (安静)"

        # 7. 右脉冲扳机 (RT)：地平线轻柔指尖微颤（TC 18Hz 升余弦 + 凸曲线渐进打滑雷达，上限默认 0.24）
        rt_cap = clamp01(params.get("rt_trigger_cap", 0.24))
        tc_gain = max(0.0, params.get("tc_gain", 0.55))
        rt_tc = 0.0
        rt_spin = 0.0
        if rt_cap > 0.01 and not frame.speed_limiter_active:
            if frame.tc_active and throttle > 0.08 and tc_gain > 0.01:
                tc_cut = clamp01(max(0.25, (throttle - frame.filtered_throttle) / 0.35))
                ph_tc = (now * 18.0) % 1.0
                tc_wave = (0.5 - 0.5 * math.cos(2.0 * math.pi * (ph_tc / 0.45))) if ph_tc < 0.45 else 0.0
                rt_tc = clamp01(rt_cap * tc_gain * (0.45 + 0.55 * tc_cut) * tc_wave)

            if self.full_spin_level > 0.01 or self.pre_spin_level > 0.05:
                ps = self.pre_spin_level if self.full_spin_level <= 0.01 else 1.0
                rt_freq = 10.0 + 7.0 * ps
                self.rt_pulse_phase = (self.rt_pulse_phase + safe_dt * rt_freq) % 1.0
                rt_bell = 0.5 - 0.5 * math.cos(2.0 * math.pi * self.rt_pulse_phase)
                rt_env = (0.35 + 0.65 * rt_bell) if self.full_spin_level > 0.01 else rt_bell
                rt_spin = clamp01(rt_cap * (0.15 + 0.85 * (ps ** 1.5)) * rt_env)
            else:
                self.rt_pulse_phase = 0.0

        rt_out = min(rt_cap, max(rt_tc, rt_spin))
        if rt_tc > 0.01 and rt_tc >= rt_spin:
            self.rt_source = f"TC 轻柔点射 18Hz (上限 {int(rt_cap*100)}%)"
        elif self.full_spin_level > 0.01:
            self.rt_source = f"护手提示：驱动轮严重空转 ({max_rear_spin*100:.0f}% · 上限 {int(rt_cap*100)}%)"
        elif rt_spin > 0.01:
            self.rt_source = f"出弯轻颤打滑预警 ({max_rear_spin*100:.1f}%)"
        else:
            self.rt_source = "护手安静（直道满抓零疲劳）"

        # 8. 左右握把马达 (LM + RM)：F1 25 Priority Ducking 反淹没 + 轮荷压载 + 三态直驱 + 55ms Re-bite
        grip_gain = params.get("grip_gain", 1.05)
        oversteer_gain = params.get("oversteer_gain", 1.15)
        rear_spin_grip_gain = params.get("rear_spin_grip_gain", 1.10)
        shift_gain = params.get("shift_gain", 1.00)
        redline_gain = params.get("redline_gain", 0.45)
        rebite_gain = params.get("dd_rebite_gain", 0.75)

        # 修正左手系 (+x=左) 甩尾声道映射：vx > 0 为车尾向左甩(左握把主导)，vx < 0 为向右甩(右握把主导)
        os_lm = os_rm = 0.0
        if self.oversteer_level > 0.04 and oversteer_gain > 0.0:
            base_os = clamp01((0.28 + 0.60 * self.oversteer_level) * oversteer_gain)
            wave_l = 0.80 + 0.20 * math.sin(2.0 * math.pi * 15.0 * now)
            wave_r = 0.80 + 0.20 * math.cos(2.0 * math.pi * 15.0 * now)
            if vx > 0.2:
                os_lm = clamp01(base_os * 1.00 * wave_l)
                os_rm = clamp01(base_os * 0.55 * wave_r)
            elif vx < -0.2:
                os_lm = clamp01(base_os * 0.55 * wave_l)
                os_rm = clamp01(base_os * 1.00 * wave_r)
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

        # 基于 mTireLoad 左右轮荷差（或 +ax 回退）的弯道重心沉实压载 + 峰值咬地加成
        load_lm = load_rm = 0.0
        if self.chassis_load_level > 0.02 and chassis_gain > 0.0:
            load_val = clamp01(self.chassis_load_level * chassis_gain * 0.62 * peak_bite_boost)
            w_l = clamp01(0.65 - 0.45 * load_bias)
            w_r = clamp01(0.65 + 0.45 * load_bias)
            load_lm = clamp01(load_val * w_l)
            load_rm = clamp01(load_val * w_r)

        us_lm = us_rm = 0.0
        if self.understeer_level > 0.02 and chassis_gain > 0.0:
            us_mod = 0.80 + 0.20 * math.sin(2.0 * math.pi * 24.0 * now)
            us_val = clamp01(self.understeer_level * chassis_gain * 0.45 * us_mod)
            us_lm = clamp01(us_val * clamp01(0.50 - 0.30 * load_bias))
            us_rm = clamp01(us_val * clamp01(0.75 + 0.25 * load_bias))

        comp_lm = clamp01(max(self.vert_comp * 0.52, plank_bottom * 0.65) * road_gain)
        comp_rm = clamp01(max(self.vert_comp * 0.35, plank_bottom * 0.40) * road_gain)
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

        # F1 25 风格 Priority Ducking：关键抓地/侧滑/换挡信号出现时自动压低背景路肩与路面纹理 45%
        grip_cue_priority = clamp01(max(self.oversteer_level, self.understeer_level, self.full_spin_level, self.shift_level))
        bg_duck = 1.0 - 0.45 * grip_cue_priority

        bg_l = soft_mix(soft_mix(raw_road_l * grip_gain, kerb_l * grip_gain), rough_l * grip_gain) * bg_duck
        raw_body_l = soft_mix(bg_l, comp_lm)
        raw_body_l = soft_mix(raw_body_l, os_lm)
        raw_body_l = soft_mix(raw_body_l, spin_lm)
        raw_body_l = soft_mix(raw_body_l, load_lm + us_lm)
        raw_body_l = soft_mix(raw_body_l, shift_lm)
        body_l_lifted = lift_deadzone(raw_body_l * master, floor=0.14) if raw_body_l > 0.025 else 0.0
        grip_body_l = body_l_lifted * self.grip_control_factor

        bg_r = soft_mix(soft_mix(raw_road_r * grip_gain, kerb_r * grip_gain), rough_r * grip_gain) * bg_duck
        raw_body_r = soft_mix(bg_r, comp_rm)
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
            if any_full_lock > 0.01 and not abs_engaging:
                self.grip_source = "【直驱掏空】抱死滑冰 · 握把清空失重"
            elif max_rear_spin >= 0.32:
                self.grip_source = f"【直驱掏空】严重空转 ({max_rear_spin*100:.0f}%) · 握把清空失重"
            elif self.pred_slip_angle_deg >= dd_loss_deg:
                self.grip_source = f"【直驱掏空】甩尾失控 ({self.slip_angle_deg:.1f}°) · 握把清空失重"
            else:
                self.grip_source = "【直驱掏空】极端失抓 · 握把清空失重"
        elif self.dd_state == "CLIFF_TRANSITION":
            self.grip_source = f"【快失控泄力】控制度骤降至 {int(self.grip_control_factor*100)}% (预判 {self.pred_slip_angle_deg:.1f}°)"
        elif on_kerb_l and not on_kerb_r:
            self.grip_source = "在控抓地 · 左侧路肩 32Hz 齿感"
        elif on_kerb_r and not on_kerb_l:
            self.grip_source = "在控抓地 · 右侧路肩 32Hz 齿感"
        elif on_rough_l or on_rough_r:
            self.grip_source = "在控抓地 · 草地/砂石低频颠簸"
        elif self.oversteer_level > 0.10:
            dir_txt = "左甩" if vx > 0.2 else ("右甩" if vx < -0.2 else "横摆")
            self.grip_source = f"在控微甩 ({dir_txt} {self.slip_angle_deg:.1f}° · 抓地饱满)"
        elif self.chassis_load_level > 0.15:
            turn_txt = "左压" if load_bias < -0.15 else ("右压" if load_bias > 0.15 else "受载")
            self.grip_source = f"在控高G弯道 ({turn_txt} {self.lat_g:.2f}G · 轮荷压载)"
        elif self.shift_level > 0.0:
            self.grip_source = "换挡机械顿挫"
        elif plank_bottom > 0.1:
            self.grip_source = "高速底板蹭地反馈"
        else:
            self.grip_source = "在控抓地 · 赛道纹理在线"

        lt_final = clamp01(lt_out * master)
        rt_final = clamp01(rt_out * master)

        return left_motor, right_motor, lt_final, rt_final


# ==============================================================================
# 第五部分：LMU 游戏手柄配置优化器 + 预设 + 线程安全峰值保持快照 + DPI 三标签页 GUI (v3.2)
# ==============================================================================

DEFAULT_PARAMS = {
    "master_gain": 1.00,
    "class_mode": 0,              # 0=AUTO按车型识别, 1=强制无ABS, 2=强制ABS
    "lt_trigger_cap": 0.58,       # ★ LT 左扳机总强度上限（避开 ~65% 扳机壳共振区，地平线细腻手感）
    "rt_trigger_cap": 0.24,       # ★ RT 右扳机护手上限（轻柔指尖微颤，长耐力不麻手，0=全关）
    "lock_lookahead_ms": 65.0,    # 重刹前瞻预判提前量 (ms，降低轻刹误触)
    "pre_lock_threshold": 0.065,  # 1级升余弦微脉冲开始滑移阈值（贴近光头胎峰值抓地）
    "lock_threshold": 0.165,      # 3级抱死进入阈值 (退出滞回 82%)
    "pre_lock_gain": 0.80,        # 左扳机：1~2级渐进脉冲增益
    "lock_gain": 0.88,            # 左扳机：3级完全抱死揉胎增益
    "rear_lock_gain": 0.95,       # 后轮刹车/降挡锁死增益
    "rear_pre_lock_sens": 1.05,   # 后轮预抱死灵敏度
    "downshift_lock_boost": 1.20, # 350ms 降挡窗前瞻增益
    "abs_gain": 0.45,             # ★ ABS 介入 18Hz 升余弦弹脚强度 (0=关闭)
    "tc_gain": 0.55,              # ★ RT 牵引力控制 18Hz 轻柔点射强度 (0=关闭)
    "dd_loss_deg": 11.5,          # ★ 直驱掏空侧滑角阈值 (度)
    "dd_rebite_gain": 0.75,       # ★ 救车回控 55ms Re-bite 脉冲强度 (0=关闭)
    "chassis_gain": 1.35,         # 在控弯道沉实压载感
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

HAPTICS_PRESETS = {
    "地平线细腻原生 (v3.3 默认推荐)": {},
    "F1 25 竞技渐进 (高抓地辨识)": {
        "class_mode": 0,
        "lt_trigger_cap": 0.62,
        "rt_trigger_cap": 0.28,
        "pre_lock_threshold": 0.060,
        "road_gain": 0.70,
        "kerb_gain": 0.95,
        "oversteer_gain": 1.35,
        "chassis_gain": 1.45,
        "tc_gain": 0.65,
        "dd_rebite_gain": 0.90,
    },
    "Hypercar·LMP2 无ABS轻柔耐力": {
        "class_mode": 1,
        "lt_trigger_cap": 0.55,
        "rt_trigger_cap": 0.22,
        "pre_lock_threshold": 0.060,
        "lock_lookahead_ms": 75.0,
        "abs_gain": 0.0,
        "tc_gain": 0.60,
        "dd_loss_deg": 11.0,
    },
    "LMGT3 ABS 护手耐力": {
        "class_mode": 2,
        "lt_trigger_cap": 0.50,
        "rt_trigger_cap": 0.20,
        "pre_lock_threshold": 0.070,
        "abs_gain": 0.55,
        "tc_gain": 0.65,
        "road_gain": 0.95,
        "dd_loss_deg": 12.0,
    },
    "强力明显反馈 (类 v3.2 风格)": {
        "class_mode": 0,
        "lt_trigger_cap": 0.92,
        "rt_trigger_cap": 0.38,
        "pre_lock_threshold": 0.045,
        "lock_threshold": 0.150,
        "lock_lookahead_ms": 100.0,
        "pre_lock_gain": 1.00,
        "lock_gain": 1.00,
        "rear_lock_gain": 1.15,
        "abs_gain": 0.55,
        "tc_gain": 0.75,
        "road_gain": 1.35,
        "kerb_gain": 1.55,
    },
}

# 模式中心元数据（保持 HAPTICS_PRESETS 键名完全兼容）
HAPTICS_PRESET_META = {
    "地平线细腻原生 (v3.3 默认推荐)": {
        "short_title": "地平线细腻原生",
        "badge": "推荐默认",
        "accent": "#38BDF8",
        "summary": "丝滑渐进、避开扳机壳共振，适合日常排位与全车型通用",
        "specs": "LT≤58% · RT≤24% · 自动识别ABS · 轻柔零疲劳",
    },
    "F1 25 竞技渐进 (高抓地辨识)": {
        "short_title": "F1 25 竞技渐进",
        "badge": "推极限",
        "accent": "#A78BFA",
        "summary": "强化侧滑方向感与弯道轮荷重心压载，弱化杂讯路感",
        "specs": "LT≤62% · RT≤28% · 强化抓地与侧滑辨识",
    },
    "Hypercar·LMP2 无ABS轻柔耐力": {
        "short_title": "Hypercar · LMP2 无ABS耐力",
        "badge": "原型车专用",
        "accent": "#FBBF24",
        "summary": "关闭ABS提示、提前75ms抱死预判，专防无ABS前轮锁死平斑",
        "specs": "LT≤55% · RT≤22% · 强制无ABS · 75ms前瞻",
    },
    "LMGT3 ABS 护手耐力": {
        "short_title": "LMGT3 ABS 护手耐力",
        "badge": "GT3 久玩护手",
        "accent": "#34D399",
        "summary": "18Hz 柔和升余弦液压弹脚 + 20%油门护手上限，长耐力赛不累手",
        "specs": "LT≤50% · RT≤20% · 强制ABS · 护手优化",
    },
    "强力明显反馈 (类 v3.2 风格)": {
        "short_title": "强力明显反馈",
        "badge": "强震动 · 类v3.2",
        "accent": "#FB7185",
        "summary": "高强度扳机反馈与丰富路肩齿感，适合偏好强劲震感的玩家",
        "specs": "LT≤92% · RT≤38% · 高强度全反馈",
    },
}

CLASS_MODE_OPTIONS = (
    (0, "自动识别 (推荐)", "按当前赛车类别自动判断：Hypercar / LMP2 关闭 ABS，LMGT3 启用 18Hz 液压弹脚"),
    (1, "强制无 ABS", "专用于无 ABS 原型车（Hypercar / LMP2），纯粹线性预抱死反馈"),
    (2, "强制 ABS", "专用于 LMGT3 车型，开启 18Hz 柔和升余弦弹脚且重刹不掏空握把"),
)

BACKEND_DESCRIPTIONS = {
    "AUTO": "AUTO：自动选择最佳四马达驱动通道（优先 HID 直连 / GameInput / WGI）",
    "HID": "HID：低延迟原生 USB/蓝牙直连协议，直控四颗独立马达",
    "GAMEINPUT": "GAMEINPUT：微软新一代后台游戏输入接口（支持无焦点震动）",
    "WGI": "WGI：Windows.Gaming.Input 系统标准接口（兼容度高）",
}

STARRY_THEME = {
    "bg_root": "#070B18",
    "bg_card": "#0E152B",
    "bg_card_alt": "#152042",
    "bg_card_sel": "#182952",
    "bg_well": "#090E20",
    "border": "#1E2D55",
    "border_glow": "#38BDF8",
    "fg_primary": "#F0F6FF",
    "fg_secondary": "#94A3C8",
    "fg_muted": "#5C6E96",
    "accent_cyan": "#38BDF8",
    "accent_violet": "#A78BFA",
    "accent_green": "#34D399",
    "accent_gold": "#FBBF24",
    "accent_red": "#FB7185",
}

LMU_GAMEPAD_PRESETS = {
    "PRECISION_DRIVE": {
        "label": "F1 25 Precision Drive 竞技预设 (Hypercar / LMP2 推荐)",
        "desc": "中心渐进线性 (0.38) + 快转向速率 (0.20) + 360° 转角 + 压抑反打甩尾 (Snap 0.55) + 消除扳机死区 (1.5%)",
        "ffb": {"Enabled": False, "Vibrotactile effects strength": 0.0},
        "axes": {
            "Left Thumb X+": {"center": 0.5, "max": 1.0, "min": 0.515},
            "Left Thumb X-": {"center": 0.5, "max": 0.0, "min": 0.485},
            "Left Trigger": {"center": 0.0, "max": 1.0, "min": 0.015},
            "Right Trigger": {"center": 0.0, "max": 1.0, "min": 0.015},
        },
        "options": {
            "Sensitivity Type": 1,
            "Combined Slip Angle Target": 4.8,
            "Steering Sensitivity": 0.38,
            "Steering Rate": 0.20,
            "Steering Return Rate Scale": 1.28,
            "Steering Snap": 0.55,
            "Steering Speed Sensitivity": 0.70,
            "Steering Wheel Maximum Rotation": 360.0,
            "Steering Wheel Maximum Rotation From Driver": False,
            "Brake Sensitivity": 0.55,
            "Throttle Sensitivity": 0.58,
        },
    },
    "HORIZON_ENDURANCE": {
        "label": "Forza Horizon 丝滑耐力预设 (LMGT3 / 长距离护手推荐)",
        "desc": "柔和中心 (0.32) + 高速稳定 (0.74) + 更强反打阻尼 (Snap 0.50) + 380° 转角 + 消除扳机死区 (1.5%)",
        "ffb": {"Enabled": False, "Vibrotactile effects strength": 0.0},
        "axes": {
            "Left Thumb X+": {"center": 0.5, "max": 1.0, "min": 0.5175},
            "Left Thumb X-": {"center": 0.5, "max": 0.0, "min": 0.4825},
            "Left Trigger": {"center": 0.0, "max": 1.0, "min": 0.015},
            "Right Trigger": {"center": 0.0, "max": 1.0, "min": 0.015},
        },
        "options": {
            "Sensitivity Type": 1,
            "Combined Slip Angle Target": 5.4,
            "Steering Sensitivity": 0.32,
            "Steering Rate": 0.17,
            "Steering Return Rate Scale": 1.24,
            "Steering Snap": 0.50,
            "Steering Speed Sensitivity": 0.74,
            "Steering Wheel Maximum Rotation": 380.0,
            "Steering Wheel Maximum Rotation From Driver": False,
            "Brake Sensitivity": 0.72,
            "Throttle Sensitivity": 0.55,
        },
    },
}


class LmuGamepadConfigOptimizer:
    """
    《勒芒终极版》Xbox 手柄游戏内配置文件只读诊断与一键优化器：
    - 默认仅只读检查 UserData/player/{gamepad.json, current controls.json, Settings.JSON}；
    - 仅在用户显式点击应用预设时执行写入，自动生成 .bak_YYYYMMDD_HHMMSS 时间戳备份并保留用户按键映射；
    - 检测 Le Mans Ultimate.exe 是否运行，防止游戏退出时覆盖回写。
    """

    @staticmethod
    def find_lmu_pids() -> list:
        """
        仅通过真实 Windows 进程快照检测 Le Mans Ultimate.exe 是否存活。
        彻底移除 OpenFileMappingW("LMU_Data") 误判（防止本程序或其他遥测工具持有的句柄在游戏退出后锁死配置优化！）。
        同时使用 OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION) + GetExitCodeProcess == STILL_ACTIVE(259) 排除僵尸进程。
        """
        if sys.platform != "win32":
            return []
        pids = []
        try:
            k32 = ctypes.WinDLL("kernel32", use_last_error=True)
            TH32CS_SNAPPROCESS = 0x00000002
            PROCESS_QUERY_LIMITED_INFORMATION = 0x1000
            STILL_ACTIVE = 259
            ERROR_ACCESS_DENIED = 5

            class PROCESSENTRY32W(ctypes.Structure):
                _fields_ = [
                    ("dwSize", wintypes.DWORD),
                    ("cntUsage", wintypes.DWORD),
                    ("th32ProcessID", wintypes.DWORD),
                    ("th32DefaultHeapID", ctypes.c_size_t),
                    ("th32ModuleID", wintypes.DWORD),
                    ("cntThreads", wintypes.DWORD),
                    ("th32ParentProcessID", wintypes.DWORD),
                    ("pcPriClassBase", ctypes.c_long),
                    ("dwFlags", wintypes.DWORD),
                    ("szExeFile", wintypes.WCHAR * 260),
                ]

            k32.CreateToolhelp32Snapshot.argtypes = [wintypes.DWORD, wintypes.DWORD]
            k32.CreateToolhelp32Snapshot.restype = wintypes.HANDLE
            k32.Process32FirstW.argtypes = [wintypes.HANDLE, ctypes.POINTER(PROCESSENTRY32W)]
            k32.Process32FirstW.restype = wintypes.BOOL
            k32.Process32NextW.argtypes = [wintypes.HANDLE, ctypes.POINTER(PROCESSENTRY32W)]
            k32.Process32NextW.restype = wintypes.BOOL
            k32.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
            k32.OpenProcess.restype = wintypes.HANDLE
            k32.GetExitCodeProcess.argtypes = [wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD)]
            k32.GetExitCodeProcess.restype = wintypes.BOOL
            k32.CloseHandle.argtypes = [wintypes.HANDLE]
            k32.CloseHandle.restype = wintypes.BOOL

            snap = k32.CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0)
            if not snap or snap == INVALID_HANDLE_VALUE:
                return []
            try:
                pe = PROCESSENTRY32W()
                pe.dwSize = ctypes.sizeof(PROCESSENTRY32W)
                ok = k32.Process32FirstW(snap, ctypes.byref(pe))
                while ok:
                    if pe.szExeFile.lower() == "le mans ultimate.exe":
                        pid = int(pe.th32ProcessID)
                        h_proc = k32.OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, False, pid)
                        if h_proc:
                            try:
                                code = wintypes.DWORD(0)
                                if k32.GetExitCodeProcess(h_proc, ctypes.byref(code)) and code.value == STILL_ACTIVE:
                                    pids.append(pid)
                            finally:
                                k32.CloseHandle(h_proc)
                        else:
                            if ctypes.get_last_error() == ERROR_ACCESS_DENIED:
                                pids.append(pid)
                    ok = k32.Process32NextW(snap, ctypes.byref(pe))
            finally:
                k32.CloseHandle(snap)
        except Exception:
            pass
        return pids

    @classmethod
    def is_lmu_process_running(cls) -> bool:
        return bool(cls.find_lmu_pids())

    @staticmethod
    def discover_player_dir(hint_dir: str = "") -> str:
        candidates = []
        if hint_dir:
            candidates.append(hint_dir)
        candidates.append(r"D:\lemans\Le.Mans.Ultimate\UserData\player")
        if winreg is not None and sys.platform == "win32":
            steam_paths = []
            for root_key, sub in (
                (winreg.HKEY_LOCAL_MACHINE, r"SOFTWARE\WOW6432Node\Valve\Steam"),
                (winreg.HKEY_LOCAL_MACHINE, r"SOFTWARE\Valve\Steam"),
                (winreg.HKEY_CURRENT_USER, r"Software\Valve\Steam"),
            ):
                try:
                    with winreg.OpenKey(root_key, sub) as k:
                        for vname in ("InstallPath", "SteamPath"):
                            try:
                                val, _ = winreg.QueryValueEx(k, vname)
                                if val:
                                    steam_paths.append(val)
                            except OSError:
                                continue
                except OSError:
                    continue
            for sp in steam_paths:
                candidates.append(os.path.join(sp, "steamapps", "common", "Le Mans Ultimate", "UserData", "player"))
                vdf = os.path.join(sp, "steamapps", "libraryfolders.vdf")
                if os.path.isfile(vdf):
                    try:
                        with open(vdf, "r", encoding="utf-8", errors="ignore") as f:
                            text = f.read()
                        for m in re.finditer(r'"path"\s+"([^"]+)"', text):
                            lib = m.group(1).replace("\\\\", "\\")
                            candidates.append(os.path.join(lib, "steamapps", "common", "Le Mans Ultimate", "UserData", "player"))
                    except OSError:
                        pass
        for cand in candidates:
            if cand and os.path.isfile(os.path.join(cand, "gamepad.json")):
                return cand
        for cand in candidates:
            if cand and os.path.isdir(cand):
                return cand
        return ""

    @staticmethod
    def _atomic_write_json(path: str, data: dict):
        tmp_path = path + ".tmp"
        with open(tmp_path, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2, ensure_ascii=False)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_path, path)

    @classmethod
    def audit(cls, player_dir: str) -> dict:
        pids = cls.find_lmu_pids()
        result = {
            "found": False,
            "player_dir": player_dir or "",
            "lmu_running": bool(pids),
            "lmu_pids": pids,
            "warnings": [],
            "ok_items": [],
            "values": {},
            "backups": [],
        }
        if not player_dir or not os.path.isdir(player_dir):
            result["warnings"].append("未找到 LMU UserData\\player 目录")
            return result

        gp_path = os.path.join(player_dir, "gamepad.json")
        cc_path = os.path.join(player_dir, "current controls.json")
        st_path = os.path.join(player_dir, "Settings.JSON")
        if not os.path.isfile(gp_path):
            result["warnings"].append(f"未找到 {gp_path}")
            return result

        result["found"] = True
        result["backups"] = sorted(glob.glob(os.path.join(player_dir, "gamepad.json.bak_*")), reverse=True)

        try:
            with open(gp_path, "r", encoding="utf-8") as f:
                gp = json.load(f)
            dev = gp.get("Device", {})
            ffb = dev.get("Force Feedback", {})
            axes = dev.get("input axis properties", {})
            opts = dev.get("options", {})

            ffb_on = bool(ffb.get("Enabled", True))
            lt_min = float(axes.get("Left Trigger", {}).get("min", 0.0))
            rt_min = float(axes.get("Right Trigger", {}).get("min", 0.0))
            lx_p = float(axes.get("Left Thumb X+", {}).get("min", 0.5)) - 0.5
            lx_n = 0.5 - float(axes.get("Left Thumb X-", {}).get("min", 0.5))
            stick_dz = max(lx_p, lx_n)
            s_type = opts.get("Sensitivity Type")
            slip_tgt = opts.get("Combined Slip Angle Target")
            steer_sens = float(opts.get("Steering Sensitivity", 0.5))
            steer_rate = float(opts.get("Steering Rate", 0.1))
            ret_scale = float(opts.get("Steering Return Rate Scale", 1.0))
            steer_snap = float(opts.get("Steering Snap", 0.5))
            speed_sens = float(opts.get("Steering Speed Sensitivity", 0.5))
            max_rot = float(opts.get("Steering Wheel Maximum Rotation", 400.0))
            brk_sens = float(opts.get("Brake Sensitivity", 0.5))
            thr_sens = float(opts.get("Throttle Sensitivity", 0.5))

            result["values"] = {
                "ffb_enabled": ffb_on,
                "lt_deadzone_pct": round(lt_min * 100.0, 2),
                "rt_deadzone_pct": round(rt_min * 100.0, 2),
                "stick_deadzone_pct": round(stick_dz * 100.0, 2),
                "sensitivity_type": s_type,
                "combined_slip_angle_target": slip_tgt,
                "steering_sensitivity": round(steer_sens, 3),
                "steering_rate": round(steer_rate, 3),
                "steering_return_rate_scale": round(ret_scale, 3),
                "steering_snap": round(steer_snap, 3),
                "steering_speed_sensitivity": round(speed_sens, 3),
                "max_rotation": round(max_rot, 1),
                "brake_sensitivity": round(brk_sens, 3),
                "throttle_sensitivity": round(thr_sens, 3),
            }

            if ffb_on:
                result["warnings"].append("gamepad.json 内置力反馈仍为开启(Enabled=true)，会每帧覆盖清零 Xbox 扳机震动！")
            else:
                result["ok_items"].append("游戏内置手柄力反馈已关闭 (不冲突)")

            if lt_min > 0.04 or rt_min > 0.04:
                result["warnings"].append(
                    f"LT/RT 扳机内死区过大 (LT={lt_min*100:.1f}%, RT={rt_min*100:.1f}%)，浪费了约 10%+ 的物理按压行程"
                )
            else:
                result["ok_items"].append(f"LT/RT 全行程已释放 (LT={lt_min*100:.1f}%, RT={rt_min*100:.1f}%)")

            if stick_dz > 0.08:
                result["warnings"].append(f"左摇杆转向死区偏大 ({stick_dz*100:.1f}%)，建议降至 3%~5%")
            if steer_sens > 0.65:
                result["warnings"].append(f"Steering Sensitivity={steer_sens:.2f} 偏高（接近线性），高速直道易神经质抖动，建议 0.32~0.42")
            if steer_rate < 0.13:
                result["warnings"].append(f"Steering Rate={steer_rate:.3f} 偏慢，连续 S 弯与救车迟钝，建议 0.17~0.22")
            if steer_snap > 0.72:
                result["warnings"].append(f"Steering Snap={steer_snap:.2f} 偏高，反打救车易出现钟摆式甩尾，建议 0.50~0.58")
            if ret_scale > 1.38:
                result["warnings"].append(f"Steering Return Rate Scale={ret_scale:.2f} 偏急，松杆回正过猛，建议 1.22~1.30")
        except Exception as e:
            result["warnings"].append(f"解析 gamepad.json 失败: {e}")

        if os.path.isfile(cc_path):
            try:
                with open(cc_path, "r", encoding="utf-8") as f:
                    cc = json.load(f)
                bypass = bool(cc.get("Bypass Filter", False))
                use_custom = bool(cc.get("Use Custom Gamepad", False))
                result["values"]["bypass_filter"] = bypass
                result["values"]["use_custom_gamepad"] = use_custom
                if bypass:
                    result["warnings"].append("current controls.json 开启了 Bypass Filter=true，会导致手柄转向滤波失效！")
                if not use_custom:
                    result["warnings"].append("current controls.json 未启用 Use Custom Gamepad=true")
            except Exception as e:
                result["warnings"].append(f"解析 current controls.json 失败: {e}")

        if os.path.isfile(st_path):
            try:
                with open(st_path, "r", encoding="utf-8") as f:
                    st = json.load(f)
                aids = st.get("DRIVING AIDS", {})
                sh = int(aids.get("Steering Help", 0))
                tc_aid = int(aids.get("Throttle Control", 0))
                result["values"]["aid_steering_help"] = sh
                result["values"]["aid_throttle_control"] = tc_aid
                if sh > 0:
                    result["warnings"].append(f"Settings.JSON 检测到 Steering Help={sh}（可能触发官方辅助增重惩罚，建议置 0）")
                if tc_aid > 0:
                    result["warnings"].append(f"Settings.JSON 检测到人工辅助 Throttle Control={tc_aid}（建议使用赛车原生 TC 并将其置 0 以免性能受限）")
            except Exception as e:
                result["warnings"].append(f"解析 Settings.JSON 失败: {e}")

        return result

    @classmethod
    def apply_preset(cls, player_dir: str, preset_key: str, allow_when_running: bool = False) -> tuple:
        if preset_key not in LMU_GAMEPAD_PRESETS:
            return False, f"未知预设: {preset_key}"
        if not allow_when_running:
            pids = cls.find_lmu_pids()
            if pids:
                return False, f"检测到 Le Mans Ultimate.exe (PID={pids}) 正在运行！请先关闭游戏再应用配置（防止游戏退出时覆盖回写）。"
        if not player_dir or not os.path.isdir(player_dir):
            return False, "未找到 LMU UserData\\player 目录。"

        gp_path = os.path.join(player_dir, "gamepad.json")
        cc_path = os.path.join(player_dir, "current controls.json")
        if not os.path.isfile(gp_path):
            return False, f"未找到 {gp_path}"

        preset = LMU_GAMEPAD_PRESETS[preset_key]
        ts = time.strftime("%Y%m%d_%H%M%S")
        backup_paths = []

        try:
            with open(gp_path, "r", encoding="utf-8") as f:
                gp = json.load(f)

            bak_gp = f"{gp_path}.bak_{ts}"
            shutil.copy2(gp_path, bak_gp)
            backup_paths.append(bak_gp)

            dev = gp.setdefault("Device", {})
            ffb = dev.setdefault("Force Feedback", {})
            for k, v in preset["ffb"].items():
                ffb[k] = v

            axes = dev.setdefault("input axis properties", {})
            for ax_name, ax_vals in preset["axes"].items():
                axes[ax_name] = dict(ax_vals)

            opts = dev.setdefault("options", {})
            for k, v in preset["options"].items():
                opts[k] = v

            # 严禁改动用户自己的 gp["Input"] 按键绑定！
            cls._atomic_write_json(gp_path, gp)

            if os.path.isfile(cc_path):
                with open(cc_path, "r", encoding="utf-8") as f:
                    cc = json.load(f)
                bak_cc = f"{cc_path}.bak_{ts}"
                shutil.copy2(cc_path, bak_cc)
                backup_paths.append(bak_cc)
                cc["Use Custom Gamepad"] = True
                cc["Bypass Filter"] = False
                cls._atomic_write_json(cc_path, cc)

            return True, f"已应用预设「{preset['label']}」\n自动备份：\n" + "\n".join(backup_paths)
        except Exception as e:
            return False, f"写入配置失败: {e}"

    @classmethod
    def restore_latest_backup(cls, player_dir: str, allow_when_running: bool = False) -> tuple:
        if not allow_when_running:
            pids = cls.find_lmu_pids()
            if pids:
                return False, f"检测到 Le Mans Ultimate.exe (PID={pids}) 正在运行！请先关闭游戏再恢复备份。"
        gp_path = os.path.join(player_dir, "gamepad.json")
        cc_path = os.path.join(player_dir, "current controls.json")
        gp_baks = sorted(glob.glob(f"{gp_path}.bak_*"), reverse=True)
        if not gp_baks:
            return False, "未找到可用的 gamepad.json 备份文件。"
        latest_gp = gp_baks[0]
        suffix = latest_gp.split(".bak_")[-1]
        try:
            shutil.copy2(latest_gp, gp_path)
            msg = f"已从 {os.path.basename(latest_gp)} 恢复 gamepad.json"
            matching_cc = f"{cc_path}.bak_{suffix}"
            if os.path.isfile(matching_cc):
                shutil.copy2(matching_cc, cc_path)
                msg += f"\n并已恢复 {os.path.basename(matching_cc)}"
            return True, msg
        except Exception as e:
            return False, f"恢复备份失败: {e}"

    @classmethod
    def format_audit_report(cls, audit_data: dict) -> str:
        lines = [f"=== LMU Xbox 手柄配置只读诊断 ({APP_VERSION}) ==="]
        lines.append(f"目录: {audit_data.get('player_dir') or '未找到'}")
        pids = audit_data.get("lmu_pids") or []
        if audit_data.get("lmu_running"):
            pid_txt = f"PID={pids}, " if pids else ""
            lines.append(f"游戏运行中: 是 ({pid_txt}写入已锁定)")
        else:
            lines.append("游戏运行中: 否 (可安全优化)")
        if audit_data.get("values"):
            v = audit_data["values"]
            lines.append(
                f"当前核心参数: FFB={v.get('ffb_enabled')} | "
                f"死区 LT={v.get('lt_deadzone_pct')}% RT={v.get('rt_deadzone_pct')}% Stick={v.get('stick_deadzone_pct')}%"
            )
            lines.append(
                f"转向曲线: Type={v.get('sensitivity_type')} SlipTarget={v.get('combined_slip_angle_target')}° "
                f"Sens={v.get('steering_sensitivity')} Rate={v.get('steering_rate')} "
                f"Snap={v.get('steering_snap')} Ret={v.get('steering_return_rate_scale')} "
                f"SpeedSens={v.get('steering_speed_sensitivity')} MaxRot={v.get('max_rotation')}°"
            )
            lines.append(
                f"踏板曲线: BrakeSens={v.get('brake_sensitivity')} ThrottleSens={v.get('throttle_sensitivity')} | "
                f"Settings辅助: SteerHelp={v.get('aid_steering_help', '-')} ThrottleCtrl={v.get('aid_throttle_control', '-')}"
            )
        if audit_data.get("ok_items"):
            lines.append("已达标项:")
            for item in audit_data["ok_items"]:
                lines.append(f"  [OK] {item}")
        if audit_data.get("warnings"):
            lines.append("发现待优化项:")
            for w in audit_data["warnings"]:
                lines.append(f"  [!] {w}")
        else:
            lines.append("  [OK] 所有检查项均已处于最佳状态！")
        baks = audit_data.get("backups") or []
        lines.append(f"历史备份数: {len(baks)}" + (f" (最新: {os.path.basename(baks[0])})" if baks else ""))
        return "\n".join(lines)


class SharedState:
    """严格隔离 UI 线程与 200Hz 后台力反馈线程的共享状态（含 30Hz 峰值保持不可变快照）"""

    def __init__(self, initial_params):
        self._lock = threading.Lock()
        self._params = dict(initial_params)
        self.demo_lockup_mode = False
        self.trigger_live_test_mode = True
        self.test_mode = None
        self.test_started = 0.0
        self.test_until = 0.0
        self._peak_bars = {}
        self.snapshot = {
            "frame": TelemetryFrame(),
            "outputs": (0.0, 0.0, 0.0, 0.0),
            "loop_hz": 0.0,
            "loop_p95_ms": 0.0,
            "engine": {},
            "driver": ("初始化中...", "初始化中...", 0.0, 0.0, "", "", "NONE", False),
            "bars_peak": {},
            "torn_retries": 0,
            "detected_player_dir": "",
            "lmu_process_alive": None,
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

    def update_snapshot(self, frame, outputs, loop_hz, loop_p95_ms,
                        engine_metrics=None, driver_status=None, torn_retries=0,
                        detected_player_dir="", lmu_process_alive=None):
        lm, rm, lt, rt = outputs
        em = engine_metrics or {}
        cur_bars = {
            "lt_out": lt,
            "rt_out": rt,
            "lm_out": lm,
            "rm_out": rm,
            "g_ctrl": em.get("grip_control_factor", 1.0),
            "pre_lock": em.get("pre_lock_level", 0.0),
            "full_lock": em.get("full_lock_level", 0.0),
            "rear_lock": max(em.get("rear_pre_lock_level", 0.0), em.get("rear_full_lock_level", 0.0)),
            "oversteer": em.get("oversteer_level", 0.0),
            "chassis_load": em.get("chassis_load_level", 0.0),
            "road_l": em.get("road_left", 0.0),
            "road_r": em.get("road_right", 0.0),
        }
        with self._lock:
            for k, v in cur_bars.items():
                if k == "g_ctrl":
                    self._peak_bars[k] = v  # 控制度显示实时值而非峰值，便于观察掏空瞬间
                elif v > self._peak_bars.get(k, 0.0):
                    self._peak_bars[k] = v
            self.snapshot = {
                "frame": frame,
                "outputs": outputs,
                "loop_hz": loop_hz,
                "loop_p95_ms": loop_p95_ms,
                "engine": dict(em),
                "driver": driver_status if driver_status is not None else self.snapshot["driver"],
                "bars_peak": dict(self._peak_bars),
                "torn_retries": torn_retries,
                "detected_player_dir": detected_player_dir,
                "lmu_process_alive": lmu_process_alive,
            }

    def get_snapshot(self, consume_peaks: bool = False):
        with self._lock:
            snap = dict(self.snapshot)
            snap["bars_peak"] = dict(self._peak_bars) if self._peak_bars else dict(snap.get("bars_peak", {}))
            if consume_peaks:
                self._peak_bars.clear()
            return snap


def load_v30_config():
    """加载 v3.3 独立配置 profile_xbox_v33.json；升级时仅继承车身/握把/总增益，扳机使用 v3.3 地平线细腻默认"""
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


load_v32_config = load_v30_config
load_v33_config = load_v30_config


def enable_windows_dpi_awareness():
    if sys.platform != "win32":
        return
    try:
        shcore = ctypes.WinDLL("shcore")
        shcore.SetProcessDpiAwareness(1)
        return
    except Exception:
        pass
    try:
        user32 = ctypes.WinDLL("user32")
        user32.SetProcessDPIAware()
    except Exception:
        pass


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


def apply_starry_window_chrome(win):
    """启用 Windows 11/10 深空暗色标题栏、边框着色与星空窗口图标（失败自动静默忽略）"""
    try:
        base_dir = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
        ico_path = os.path.join(base_dir, "lmu_starry.ico")
        if os.path.isfile(ico_path):
            win.iconbitmap(default=ico_path)
    except Exception:
        pass
    if sys.platform != "win32":
        return
    try:
        win.update_idletasks()
        hwnd = ctypes.windll.user32.GetParent(win.winfo_id()) or win.winfo_id()
        if not hwnd:
            return
        dwmapi = ctypes.windll.dwmapi
        dark_val = ctypes.c_int(1)
        dwmapi.DwmSetWindowAttribute(hwnd, 20, ctypes.byref(dark_val), ctypes.sizeof(dark_val))
        # Win11 COLORREF = 0x00BBGGRR: #070B18 -> 0x00180B07, #1E2D55 -> 0x00552D1E
        caption_color = ctypes.c_int(0x00180B07)
        dwmapi.DwmSetWindowAttribute(hwnd, 35, ctypes.byref(caption_color), ctypes.sizeof(caption_color))
        border_color = ctypes.c_int(0x00552D1E)
        dwmapi.DwmSetWindowAttribute(hwnd, 34, ctypes.byref(border_color), ctypes.sizeof(border_color))
    except Exception:
        pass


class StarryTooltip:
    """深空星光风格延迟悬停气泡提示"""

    def __init__(self, widget, text: str, delay_ms: int = 350):
        self.widget = widget
        self.text = text
        self.delay_ms = delay_ms
        self._after_id = None
        self._tip_win = None
        widget.bind("<Enter>", self._schedule, add="+")
        widget.bind("<Leave>", self._cancel, add="+")
        widget.bind("<ButtonPress>", self._cancel, add="+")
        widget.bind("<Destroy>", self._cancel, add="+")

    def set_text(self, text: str):
        self.text = text

    def _schedule(self, _evt=None):
        self._cancel()
        if not self.text:
            return
        try:
            self._after_id = self.widget.after(self.delay_ms, self._show)
        except Exception:
            self._after_id = None

    def _cancel(self, _evt=None):
        if self._after_id is not None:
            try:
                self.widget.after_cancel(self._after_id)
            except Exception:
                pass
            self._after_id = None
        if self._tip_win is not None:
            try:
                if self._tip_win.winfo_exists():
                    self._tip_win.destroy()
            except Exception:
                pass
            self._tip_win = None

    def _show(self):
        self._after_id = None
        if not self.text or not self.widget.winfo_exists():
            return
        try:
            x = self.widget.winfo_rootx() + 14
            y = self.widget.winfo_rooty() + self.widget.winfo_height() + 6
            tw = tk.Toplevel(self.widget)
            tw.overrideredirect(True)
            tw.attributes("-topmost", True)
            tw.configure(bg=STARRY_THEME["accent_cyan"], padx=1, pady=1)
            inner = tk.Frame(tw, bg="#101936", padx=8, pady=5)
            inner.pack(fill="both", expand=True)
            tk.Label(
                inner, text=self.text, justify="left", wraplength=320,
                bg="#101936", fg=STARRY_THEME["fg_primary"],
                font=("Microsoft YaHei UI", 8),
            ).pack()
            tw.geometry(f"+{x}+{y}")
            self._tip_win = tw
        except Exception:
            self._tip_win = None


class StarryButton(tk.Label):
    """商业级圆润扁平点击按钮（支持 primary / secondary / success / danger / accent / pill）"""

    _VARIANTS = {
        "primary":   ("#153A6E", "#1E5299", "#38BDF8", "#F0F6FF"),
        "secondary": ("#111A36", "#1A2850", "#2A3E73", "#D8E4FF"),
        "success":   ("#0C3B34", "#125248", "#34D399", "#ECFDF5"),
        "danger":    ("#3D1528", "#5A1E3A", "#FB7185", "#FFF1F2"),
        "accent":    ("#281D52", "#3A2B75", "#A78BFA", "#F5F3FF"),
        "inactive":  ("#090E20", "#131D3B", "#1E2D55", "#94A3C8"),
    }

    def __init__(self, parent, text: str, command=None, variant: str = "secondary",
                 font=("Microsoft YaHei UI", 9, "bold"), padx=10, pady=5, **kwargs):
        bg, _, border, fg = self._VARIANTS.get(variant, self._VARIANTS["secondary"])
        super().__init__(
            parent, text=text, bg=bg, fg=fg, font=font, padx=padx, pady=pady,
            cursor="hand2", relief="flat", highlightthickness=1,
            highlightbackground=border, highlightcolor=border, **kwargs,
        )
        self._command = command
        self._variant = variant
        self._hovered = False
        self.bind("<Enter>", self._on_enter)
        self.bind("<Leave>", self._on_leave)
        self.bind("<Button-1>", self._on_click)

    def _apply_colors(self):
        bg, hover_bg, border, fg = self._VARIANTS.get(self._variant, self._VARIANTS["secondary"])
        self.configure(
            bg=hover_bg if self._hovered else bg,
            fg=fg,
            highlightbackground=border,
            highlightcolor=border,
        )

    def _on_enter(self, _evt=None):
        self._hovered = True
        self._apply_colors()

    def _on_leave(self, _evt=None):
        self._hovered = False
        self._apply_colors()

    def _on_click(self, _evt=None):
        if callable(self._command):
            self._command()

    def set_text(self, text: str):
        self.configure(text=text)

    def set_variant(self, variant: str):
        self._variant = variant
        self._apply_colors()

    def set_active(self, active: bool, active_variant: str = "primary"):
        self.set_variant(active_variant if active else "inactive")


class StarryBar(tk.Canvas):
    """无闪烁自绘星空遥测光条（就地更新 coords/itemconfig，支持 LT/RT/握把/控制度/次级指标配色）"""

    def __init__(self, parent, height: int = 12, color_mode: str = "lt", **kwargs):
        super().__init__(
            parent, height=height, bg=STARRY_THEME["bg_well"],
            highlightthickness=1, highlightbackground=STARRY_THEME["border"],
            bd=0, **kwargs,
        )
        self._bar_h = height
        self._color_mode = color_mode
        self._pct = 0.0
        self._bar_w = 120
        self._fill_id = self.create_rectangle(0, 0, 0, height, width=0, fill="#38BDF8")
        self._gloss_id = self.create_line(0, 1, 0, 1, fill="#BFE9FF", width=1)
        self.bind("<Configure>", self._on_configure)

    def _pick_colors(self, pct: float) -> tuple:
        if self._color_mode == "lt":
            if pct >= 80:
                return "#FB7185", "#FECDD3"
            if pct >= 45:
                return "#38BDF8", "#BAE6FD"
            return "#22A3E0", "#7DD3FC"
        if self._color_mode == "rt":
            if pct >= 70:
                return "#FBBF24", "#FEF08A"
            return "#A78BFA", "#DDD6FE"
        if self._color_mode == "grip":
            return "#60A5FA", "#C4B5FD"
        if self._color_mode == "ctrl":
            if pct >= 75:
                return "#34D399", "#A7F3D0"
            if pct >= 35:
                return "#FBBF24", "#FDE68A"
            return "#FB7185", "#FECDD3"
        # "sub"
        if pct >= 80:
            return "#FB7185", "#FECDD3"
        if pct >= 50:
            return "#A78BFA", "#DDD6FE"
        return "#38BDF8", "#BAE6FD"

    def _on_configure(self, event):
        self._bar_w = max(20, int(event.width))
        self._bar_h = max(4, int(event.height))
        self._redraw()

    def _redraw(self):
        fill_w = max(0, int(round((self._bar_w) * (self._pct / 100.0))))
        body_c, gloss_c = self._pick_colors(self._pct)
        self.coords(self._fill_id, 0, 0, fill_w, self._bar_h)
        self.itemconfig(self._fill_id, fill=body_c)
        if fill_w >= 3:
            self.coords(self._gloss_id, 0, 1, fill_w, 1)
            self.itemconfig(self._gloss_id, fill=gloss_c, state="normal")
        else:
            self.itemconfig(self._gloss_id, state="hidden")

    def set_value(self, pct: float):
        clamped = max(0.0, min(100.0, float(pct)))
        if abs(clamped - self._pct) < 0.05:
            return
        self._pct = clamped
        self._redraw()


class StarryHeaderBanner(tk.Canvas):
    """深空星穹顶栏：渐变夜空 + 固定种子星野 + 星座微连线 + 徽章 + 右侧实时状态胶囊"""

    def __init__(self, parent, height: int = 74):
        super().__init__(
            parent, height=height, bg=STARRY_THEME["bg_root"],
            highlightthickness=0, bd=0,
        )
        self._h = height
        self._banner_w = 1200
        self._twinkle_idx = 0
        self._twinkle_on = False
        self._twinkle_star_ids = []
        self._ctrl_text = "手柄检测中..."
        self._ctrl_color = STARRY_THEME["accent_gold"]
        self._game_text = "LMU 未运行"
        self._game_color = STARRY_THEME["fg_secondary"]
        self._hz_text = "0 Hz"

        rng = random.Random(42)
        self._stars = [
            (rng.random(), rng.random() * 0.90 + 0.05, rng.choice((1.0, 1.2, 1.5, 2.0)),
             rng.choice(("#E0F2FE", "#C4B5FD", "#FFFFFF", "#7DD3FC", "#93C5FD")))
            for _ in range(58)
        ]
        self._sparkles = [
            (0.032, 0.24, 5, "#38BDF8"),
            (0.46, 0.22, 4, "#A78BFA"),
            (0.58, 0.72, 4, "#38BDF8"),
            (0.68, 0.20, 5, "#E0F2FE"),
        ]
        self._constellation = [
            (0.52, 0.62), (0.56, 0.34), (0.61, 0.44), (0.65, 0.22), (0.71, 0.40),
        ]
        self.bind("<Configure>", self._on_configure)
        self._render()

    def _on_configure(self, event):
        w = max(400, int(event.width))
        if abs(w - self._banner_w) >= 2:
            self._banner_w = w
            self._render()

    def _draw_rounded_pill(self, x1, y1, x2, y2, fill, outline, text, text_color, font):
        # 轻量胶囊框（圆弧两端 + 矩形中段）
        r = min((y2 - y1) // 2, 11)
        self.create_rectangle(x1 + r, y1, x2 - r, y2, fill=fill, outline=fill)
        self.create_oval(x1, y1, x1 + 2 * r, y2, fill=fill, outline=outline, width=1)
        self.create_oval(x2 - 2 * r, y1, x2, y2, fill=fill, outline=outline, width=1)
        self.create_rectangle(x1 + r, y1, x2 - r, y2, fill=fill, outline="")
        self.create_line(x1 + r, y1, x2 - r, y1, fill=outline, width=1)
        self.create_line(x1 + r, y2, x2 - r, y2, fill=outline, width=1)
        return self.create_text((x1 + x2) / 2, (y1 + y2) / 2, text=text, fill=text_color, font=font)

    def _render(self):
        self.delete("all")
        self._twinkle_star_ids = []
        w, h = self._banner_w, self._h

        # 柔和深空渐变底色（无硬边椭圆）
        bands = (
            (0.00, "#050814"),
            (0.20, "#070C1E"),
            (0.42, "#0A122B"),
            (0.66, "#0E1635"),
            (0.86, "#0B1128"),
            (1.00, "#070B18"),
        )
        for i in range(len(bands) - 1):
            y1 = int(bands[i][0] * h)
            y2 = int(bands[i + 1][0] * h) + 1
            self.create_rectangle(0, y1, w, y2, fill=bands[i][1], outline="")

        # 星座微连线
        pts = [(rx * w, ry * h) for rx, ry in self._constellation]
        for i in range(len(pts) - 1):
            self.create_line(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], fill="#1F3466", width=1)
        for px, py in pts:
            self.create_oval(px - 2, py - 2, px + 2, py + 2, fill="#7DD3FC", outline="")

        # 随机星野
        for idx, (rx, ry, sz, col) in enumerate(self._stars):
            sx, sy = rx * w, ry * h
            sid = self.create_oval(sx - sz / 2, sy - sz / 2, sx + sz / 2, sy + sz / 2, fill=col, outline="")
            if idx % 9 == 0:
                self._twinkle_star_ids.append((sid, col))

        # 四角星芒
        for rx, ry, arm, col in self._sparkles:
            sx, sy = rx * w, ry * h
            self.create_line(sx - arm, sy, sx + arm, sy, fill=col, width=1)
            self.create_line(sx, sy - arm, sx, sy + arm, fill=col, width=1)
            self.create_oval(sx - 1.2, sy - 1.2, sx + 1.2, sy + 1.2, fill="#FFFFFF", outline="")

        # 底部分割星光细线
        self.create_line(0, h - 1, w, h - 1, fill="#1E2D55", width=1)
        self.create_line(0, h - 1, int(w * 0.35), h - 1, fill="#38BDF8", width=1)
        self.create_line(int(w * 0.35), h - 1, int(w * 0.58), h - 1, fill="#A78BFA", width=1)

        # 左侧矢量徽章（轨道圆环 + 星芒核心）
        cx, cy = 40, h // 2
        self.create_oval(cx - 20, cy - 20, cx + 20, cy + 20, fill="#101B3C", outline="#38BDF8", width=2)
        self.create_oval(cx - 13, cy - 13, cx + 13, cy + 13, outline="#A78BFA", width=1)
        self.create_line(cx - 9, cy, cx + 9, cy, fill="#E0F2FE", width=2)
        self.create_line(cx, cy - 9, cx, cy + 9, fill="#E0F2FE", width=2)
        self.create_oval(cx - 3, cy - 3, cx + 3, cy + 3, fill="#38BDF8", outline="")

        # 标题 + 版本胶囊 + 副标题
        self.create_text(
            74, 24, text="LMU XBOX HAPTICS", anchor="w",
            fill="#F0F6FF", font=("Segoe UI", 14, "bold"),
        )
        self._draw_rounded_pill(
            288, 13, 346, 34, "#10284D", "#38BDF8",
            f"{APP_VERSION}", "#7DD3FC", ("Consolas", 8, "bold"),
        )
        self.create_text(
            74, 49, text="勒芒终极版 · 四马达直驱力反馈与手柄转向优化套件", anchor="w",
            fill="#94A3C8", font=("Microsoft YaHei UI", 9),
        )

        # 右侧动态状态胶囊（创建可原地更新文本与颜色的对象）
        right_x = w - 16
        hz_w = 88
        game_w = 136
        ctrl_w = 158
        gap = 8

        hx2 = right_x
        hx1 = hx2 - hz_w
        gx2 = hx1 - gap
        gx1 = gx2 - game_w
        cx2 = gx1 - gap
        cx1 = cx2 - ctrl_w

        py1, py2 = 23, 51
        self._draw_rounded_pill(cx1, py1, cx2, py2, "#090E20", "#1E2D55", "", "#FFFFFF", ("Microsoft YaHei UI", 8))
        self._ctrl_item = self.create_text(
            (cx1 + cx2) / 2, (py1 + py2) / 2, text=f"● {self._ctrl_text}",
            fill=self._ctrl_color, font=("Microsoft YaHei UI", 8, "bold"),
        )

        self._draw_rounded_pill(gx1, py1, gx2, py2, "#090E20", "#1E2D55", "", "#FFFFFF", ("Microsoft YaHei UI", 8))
        self._game_item = self.create_text(
            (gx1 + gx2) / 2, (py1 + py2) / 2, text=f"● {self._game_text}",
            fill=self._game_color, font=("Microsoft YaHei UI", 8, "bold"),
        )

        self._draw_rounded_pill(hx1, py1, hx2, py2, "#090E20", "#1E2D55", "", "#FFFFFF", ("Consolas", 8))
        self._hz_item = self.create_text(
            (hx1 + hx2) / 2, (py1 + py2) / 2, text=self._hz_text,
            fill=STARRY_THEME["accent_cyan"], font=("Consolas", 8, "bold"),
        )

    def set_status(self, ctrl_text: str, ctrl_color: str, game_text: str, game_color: str, hz_text: str):
        self._ctrl_text = ctrl_text
        self._ctrl_color = ctrl_color
        self._game_text = game_text
        self._game_color = game_color
        self._hz_text = hz_text
        if hasattr(self, "_ctrl_item"):
            self.itemconfig(self._ctrl_item, text=f"● {ctrl_text}", fill=ctrl_color)
            self.itemconfig(self._game_item, text=f"● {game_text}", fill=game_color)
            self.itemconfig(self._hz_item, text=hz_text)

    def twinkle(self):
        if not self._twinkle_star_ids:
            return
        sid, base_col = self._twinkle_star_ids[self._twinkle_idx % len(self._twinkle_star_ids)]
        self._twinkle_on = not self._twinkle_on
        self.itemconfig(sid, fill="#FFFFFF" if self._twinkle_on else "#334A7A")
        if not self._twinkle_on:
            self.itemconfig(sid, fill=base_col)
            self._twinkle_idx += 1


class ScrollableStarryFrame(tk.Frame):
    """带深空滚动条的纵向滚动容器（仅在鼠标进入时绑定滚轮，绝不抢占其他面板滚动）"""

    def __init__(self, parent, bg=None):
        bg = bg or STARRY_THEME["bg_card"]
        super().__init__(parent, bg=bg, highlightthickness=0)
        self.canvas = tk.Canvas(self, bg=bg, highlightthickness=0, bd=0)
        self.vscroll = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview, style="Vertical.TScrollbar")
        self.inner = tk.Frame(self.canvas, bg=bg)
        self._win_id = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=self.vscroll.set)

        self.canvas.pack(side="left", fill="both", expand=True)
        self.vscroll.pack(side="right", fill="y")

        self.inner.bind("<Configure>", self._on_inner_configure)
        self.canvas.bind("<Configure>", self._on_canvas_configure)
        self.bind("<Enter>", self._bind_wheel)
        self.bind("<Leave>", self._unbind_wheel)
        self.canvas.bind("<Enter>", self._bind_wheel)
        self.canvas.bind("<Leave>", self._unbind_wheel)

    def _on_inner_configure(self, _evt=None):
        self.canvas.configure(scrollregion=self.canvas.bbox("all"))

    def _on_canvas_configure(self, event):
        self.canvas.itemconfigure(self._win_id, width=max(100, event.width))

    def _on_mousewheel(self, event):
        try:
            self.canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")
        except Exception:
            pass

    def _bind_wheel(self, _evt=None):
        self.canvas.bind_all("<MouseWheel>", self._on_mousewheel)

    def _unbind_wheel(self, _evt=None):
        self.canvas.unbind_all("<MouseWheel>")


class ModeCard(tk.Frame):
    """模式中心可点击星空卡片（含左侧色带、徽章、当前启用标记、简述与参数胶囊）"""

    def __init__(self, parent, preset_key: str, meta: dict, on_select):
        super().__init__(
            parent, bg=STARRY_THEME["bg_well"], highlightthickness=1,
            highlightbackground=STARRY_THEME["border"], highlightcolor=STARRY_THEME["border"],
            cursor="hand2",
        )
        self.preset_key = preset_key
        self.meta = meta
        self._on_select = on_select
        self._selected = False
        self._hovered = False
        self._accent = meta.get("accent", STARRY_THEME["accent_cyan"])

        self.accent_bar = tk.Frame(self, width=4, bg=STARRY_THEME["border"])
        self.accent_bar.pack(side="left", fill="y")

        self.body = tk.Frame(self, bg=STARRY_THEME["bg_well"], padx=9, pady=2)
        self.body.pack(side="left", fill="both", expand=True)

        self.top_row = tk.Frame(self.body, bg=STARRY_THEME["bg_well"])
        self.top_row.pack(fill="x")

        self.lbl_title = tk.Label(
            self.top_row, text=meta["short_title"], bg=STARRY_THEME["bg_well"],
            fg=STARRY_THEME["fg_primary"], font=("Microsoft YaHei UI", 10, "bold"), anchor="w",
        )
        self.lbl_title.pack(side="left")

        self.lbl_badge = tk.Label(
            self.top_row, text=meta["badge"], bg="#101B3C", fg=self._accent,
            font=("Microsoft YaHei UI", 7, "bold"), padx=6, pady=1,
            highlightthickness=1, highlightbackground=self._accent,
        )
        self.lbl_badge.pack(side="left", padx=(8, 0))

        self.lbl_active = tk.Label(
            self.top_row, text="", bg=STARRY_THEME["bg_well"], fg=self._accent,
            font=("Microsoft YaHei UI", 8, "bold"), anchor="e",
        )
        self.lbl_active.pack(side="right")

        self.lbl_summary = tk.Label(
            self.body, text=meta["summary"], bg=STARRY_THEME["bg_well"],
            fg=STARRY_THEME["fg_secondary"], font=("Microsoft YaHei UI", 8), anchor="w",
        )
        self.lbl_summary.pack(fill="x", pady=(1, 0))

        self.lbl_specs = tk.Label(
            self.body, text=meta["specs"], bg=STARRY_THEME["bg_well"],
            fg=STARRY_THEME["fg_muted"], font=("Consolas", 8), anchor="w",
        )
        self.lbl_specs.pack(fill="x")

        self._surface_widgets = [self, self.body, self.top_row, self.lbl_title, self.lbl_active, self.lbl_summary, self.lbl_specs]
        for w in self._surface_widgets + [self.accent_bar, self.lbl_badge]:
            w.bind("<Button-1>", self._handle_click)
            w.bind("<Enter>", self._on_enter)
            w.bind("<Leave>", self._on_leave)

    def _handle_click(self, _evt=None):
        if callable(self._on_select):
            self._on_select(self.preset_key)

    def _on_enter(self, _evt=None):
        self._hovered = True
        self._refresh_style()

    def _on_leave(self, _evt=None):
        self._hovered = False
        self._refresh_style()

    def set_selected(self, selected: bool):
        self._selected = bool(selected)
        self._refresh_style()

    def _refresh_style(self):
        if self._selected:
            bg = STARRY_THEME["bg_card_sel"]
            border = self._accent
            bar_c = self._accent
            title_c = "#FFFFFF"
            active_txt = "✦ 当前启用"
            spec_c = "#B8CBEB"
        elif self._hovered:
            bg = STARRY_THEME["bg_card_alt"]
            border = "#3B5998"
            bar_c = self._accent
            title_c = STARRY_THEME["fg_primary"]
            active_txt = "点击切换 →"
            spec_c = STARRY_THEME["fg_secondary"]
        else:
            bg = STARRY_THEME["bg_well"]
            border = STARRY_THEME["border"]
            bar_c = "#243563"
            title_c = STARRY_THEME["fg_primary"]
            active_txt = ""
            spec_c = STARRY_THEME["fg_muted"]

        self.configure(bg=bg, highlightbackground=border, highlightcolor=border)
        self.accent_bar.configure(bg=bar_c)
        for w in (self.body, self.top_row, self.lbl_title, self.lbl_active, self.lbl_summary, self.lbl_specs):
            w.configure(bg=bg)
        self.lbl_title.configure(fg=title_c)
        self.lbl_active.configure(text=active_txt, fg=self._accent)
        self.lbl_specs.configure(fg=spec_c)


class MiniHudCoach:
    """紧凑无边框可拖动星空悬浮教练窗（实时展示车速/挡位/摇杆推过头警告与四马达光条）"""

    def __init__(self, master, on_close_cb=None):
        self._on_close_cb = on_close_cb
        self.win = tk.Toplevel(master)
        self.win.overrideredirect(True)
        self.win.attributes("-topmost", True)
        try:
            self.win.attributes("-alpha", 0.94)
        except Exception:
            pass
        self.win.geometry("392x168+32+32")
        self.win.configure(bg=STARRY_THEME["bg_root"], highlightthickness=1, highlightbackground=STARRY_THEME["accent_cyan"])
        self._drag_x = 0
        self._drag_y = 0

        self.win.bind("<Button-1>", self._start_drag)
        self.win.bind("<B1-Motion>", self._on_drag)

        top_bar = tk.Frame(self.win, bg=STARRY_THEME["bg_root"])
        top_bar.pack(fill="x", padx=10, pady=(7, 3))
        self.lbl_top = tk.Label(
            top_bar, text="✦ LMU Mini-HUD · 等待连接",
            bg=STARRY_THEME["bg_root"], fg=STARRY_THEME["accent_cyan"],
            font=("Consolas", 9, "bold"), anchor="w",
        )
        self.lbl_top.pack(side="left", fill="x", expand=True)
        self.lbl_top.bind("<Button-1>", self._start_drag)
        self.lbl_top.bind("<B1-Motion>", self._on_drag)

        btn_x = tk.Label(
            top_bar, text="×", bg=STARRY_THEME["bg_root"], fg=STARRY_THEME["fg_secondary"],
            font=("Segoe UI", 11, "bold"), cursor="hand2", padx=4,
        )
        btn_x.pack(side="right")
        btn_x.bind("<Button-1>", self._on_dismiss)
        btn_x.bind("<Enter>", lambda _e: btn_x.configure(fg=STARRY_THEME["accent_red"]))
        btn_x.bind("<Leave>", lambda _e: btn_x.configure(fg=STARRY_THEME["fg_secondary"]))

        coach_well = tk.Frame(
            self.win, bg=STARRY_THEME["bg_card"], highlightthickness=1,
            highlightbackground=STARRY_THEME["border"], padx=7, pady=3,
        )
        coach_well.pack(fill="x", padx=10, pady=(0, 6))
        self.lbl_coach = tk.Label(
            coach_well, text="转向教练: 待机 (按住悬浮窗任意处拖动位置)",
            bg=STARRY_THEME["bg_card"], fg=STARRY_THEME["accent_green"],
            font=("Microsoft YaHei UI", 8), anchor="w",
        )
        self.lbl_coach.pack(fill="x")
        self.lbl_coach.bind("<Button-1>", self._start_drag)
        self.lbl_coach.bind("<B1-Motion>", self._on_drag)

        self.mini_bars = {}
        for k, name, cmode in (
            ("lt_out", "LT", "lt"),
            ("rt_out", "RT", "rt"),
            ("lm_out", "LM", "grip"),
            ("rm_out", "RM", "grip"),
        ):
            r = tk.Frame(self.win, bg=STARRY_THEME["bg_root"])
            r.pack(fill="x", padx=10, pady=2)
            tk.Label(
                r, text=name, width=3, bg=STARRY_THEME["bg_root"],
                fg=STARRY_THEME["fg_primary"], font=("Consolas", 8, "bold"), anchor="w",
            ).pack(side="left")
            pct_lbl = tk.Label(
                r, text="  0%", width=4, bg=STARRY_THEME["bg_root"],
                fg=STARRY_THEME["fg_secondary"], font=("Consolas", 8, "bold"), anchor="e",
            )
            pct_lbl.pack(side="right")
            bar = StarryBar(r, height=9, color_mode=cmode)
            bar.pack(side="left", fill="x", expand=True, padx=6)
            self.mini_bars[k] = (bar, pct_lbl)

    def _on_dismiss(self, _evt=None):
        cb = self._on_close_cb
        self.destroy()
        if callable(cb):
            cb()

    def _start_drag(self, event):
        self._drag_x = event.x
        self._drag_y = event.y

    def _on_drag(self, event):
        x = self.win.winfo_x() + (event.x - self._drag_x)
        y = self.win.winfo_y() + (event.y - self._drag_y)
        self.win.geometry(f"+{x}+{y}")

    def update(self, snap: dict):
        if not self.win.winfo_exists():
            return
        f = snap["frame"]
        em = snap.get("engine") or {}
        peaks = snap.get("bars_peak") or {}
        if f.connected:
            cls_name = VEHICLE_CLASS_NAMES.get(f.vehicle_class, "CAR")
            self.lbl_top.config(text=f"✦ {f.speed_mps*3.6:5.1f} km/h | G{f.gear} | {cls_name} | 侧滑 {em.get('slip_angle_deg', 0.0):4.1f}°")
            over_steer = em.get("steer_over_amount", 0.0)
            if f.tc_active:
                self.lbl_coach.config(text="教练: TC 限制出弯扭矩 -> 尽早回正摇杆", fg=STARRY_THEME["accent_gold"])
            elif over_steer > 0.18:
                self.lbl_coach.config(text=f"教练: 摇杆推过抓地极限 ({over_steer*100:.0f}%) -> 轻收前轮", fg=STARRY_THEME["accent_red"])
            elif em.get("dd_state") == "LOST_GRIP":
                self.lbl_coach.config(text="教练: 抓地掏空失控! 收油/回正等待 Re-bite", fg=STARRY_THEME["accent_red"])
            else:
                self.lbl_coach.config(text="教练: 循迹抓地良好 · 按住窗口可拖动", fg=STARRY_THEME["accent_green"])
        else:
            self.lbl_top.config(text="✦ LMU Mini-HUD · 等待连接")
            self.lbl_coach.config(text="转向教练: 待机 (按住悬浮窗任意处拖动位置)", fg=STARRY_THEME["fg_secondary"])

        for k, (bar, pct_lbl) in self.mini_bars.items():
            pct = int(round(clamp01(peaks.get(k, 0.0)) * 100))
            bar.set_value(pct)
            pct_lbl.config(text=f"{pct:3d}%")

    def destroy(self):
        try:
            if self.win.winfo_exists():
                self.win.destroy()
        except Exception:
            pass


class LMUXboxHapticsApp:
    """《勒芒终极版》Xbox 手柄四马达力反馈与配置优化主程序（v3.3 · Starlight 星空主题）"""

    def __init__(self, root):
        self.root = root
        self.root.title(f"LMU Xbox Haptics {APP_VERSION} · F1 25 × 地平线 四马达直驱与配置优化套件")
        self.root.geometry("1240x860")
        self.root.minsize(1040, 720)
        self.root.configure(bg=STARRY_THEME["bg_root"])
        # 美化 Windows 下 Combobox 下拉弹出菜单为深空暗色
        self.root.option_add("*TCombobox*Listbox.background", STARRY_THEME["bg_card"])
        self.root.option_add("*TCombobox*Listbox.foreground", STARRY_THEME["fg_primary"])
        self.root.option_add("*TCombobox*Listbox.selectBackground", STARRY_THEME["bg_card_sel"])
        self.root.option_add("*TCombobox*Listbox.selectForeground", STARRY_THEME["accent_cyan"])
        self.root.option_add("*TCombobox*Listbox.font", ("Microsoft YaHei UI", 9))
        apply_starry_window_chrome(self.root)

        self.params = load_v33_config()
        self._dirty = False
        self.shared = SharedState(self.params)

        self.reader = LmuSharedMemoryReader()
        self.driver = XboxControllerDriver()
        self.engine = XboxHapticsEngine()
        self.player_dir = LmuGamepadConfigOptimizer.discover_player_dir()
        self.mini_hud = None
        self._last_ui_lmu_alive = None
        self._twinkle_tick = 0

        self.running = True
        self.demo_var = tk.BooleanVar(value=False)
        self.live_test_var = tk.BooleanVar(value=True)
        self.topmost_var = tk.BooleanVar(value=False)
        self.mini_hud_var = tk.BooleanVar(value=False)
        self.backend_var = tk.StringVar(value="AUTO")
        matched = self._detect_matching_preset(self.params)
        self.preset_var = tk.StringVar(value=matched or "自定义参数")

        self.mode_cards = {}
        self.class_mode_btns = {}
        self.slider_vars = {}
        self.slider_labels = {}

        self._build_ui()
        self._sync_mode_cards()
        self._sync_class_mode_ui()
        self._refresh_lmu_audit()
        self.worker_thread = threading.Thread(target=self._feedback_loop, daemon=True)
        self.worker_thread.start()
        self._schedule_ui_refresh()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    @staticmethod
    def _detect_matching_preset(params: dict) -> str:
        for name, overrides in HAPTICS_PRESETS.items():
            cand = dict(DEFAULT_PARAMS)
            cand.update(overrides)
            if all(abs(float(params.get(k, DEFAULT_PARAMS[k])) - float(cand[k])) < 1e-4 for k in cand):
                return name
        return ""

    def save_config(self):
        try:
            os.makedirs(CONFIG_DIR, exist_ok=True)
            cur = self.shared.get_params_copy()
            with open(CONFIG_PATH, "w", encoding="utf-8") as f:
                json.dump(cur, f, indent=2, ensure_ascii=False)
            self._dirty = False
            self._update_save_btn_label()
            messagebox.showinfo("保存成功", f"{APP_VERSION} 独立配置已保存至：\n{CONFIG_PATH}")
        except Exception as e:
            messagebox.showerror("保存失败", str(e))

    def _update_save_btn_label(self):
        if hasattr(self, "btn_save_cfg"):
            mark = " · 未保存 *" if self._dirty else ""
            self.btn_save_cfg.set_text(f"✦ 保存 {APP_VERSION} 独立配置{mark}")
            self.btn_save_cfg.set_variant("accent" if self._dirty else "primary")

    def _toggle_topmost(self):
        try:
            self.root.attributes("-topmost", bool(self.topmost_var.get()))
        except Exception:
            pass

    def _on_mini_hud_dismissed(self):
        self.mini_hud = None
        self.mini_hud_var.set(False)

    def _toggle_mini_hud(self):
        if self.mini_hud_var.get():
            if self.mini_hud is None:
                self.mini_hud = MiniHudCoach(self.root, on_close_cb=self._on_mini_hud_dismissed)
        else:
            if self.mini_hud is not None:
                self.mini_hud.destroy()
                self.mini_hud = None

    def _on_backend_change(self, _evt=None):
        bk = self.backend_var.get()
        self.driver.set_preferred_backend(bk)
        if hasattr(self, "backend_tooltip"):
            self.backend_tooltip.set_text(BACKEND_DESCRIPTIONS.get(bk, ""))

    def _on_rescan_click(self):
        self.driver.request_rescan()

    def _select_preset(self, name: str):
        if name not in HAPTICS_PRESETS:
            return
        self.preset_var.set(name)
        new_p = dict(DEFAULT_PARAMS)
        new_p.update(HAPTICS_PRESETS[name])
        self._apply_params_to_ui(new_p, mark_dirty=True)
        self._sync_mode_cards()

    def _on_preset_selected(self, _evt=None):
        self._select_preset(self.preset_var.get())

    def _set_class_mode(self, mode_val: int):
        self.params["class_mode"] = float(mode_val)
        self.shared.set_param("class_mode", float(mode_val))
        self._dirty = True
        self._update_save_btn_label()
        self._sync_class_mode_ui()
        matched = self._detect_matching_preset(self.params)
        self.preset_var.set(matched or "自定义参数")
        self._sync_mode_cards()

    def _sync_class_mode_ui(self):
        cur_mode = int(round(self.params.get("class_mode", 0)))
        for val, btn in self.class_mode_btns.items():
            btn.set_active(val == cur_mode, active_variant="primary")
        if hasattr(self, "lbl_class_mode_desc"):
            desc = next((d for v, _, d in CLASS_MODE_OPTIONS if v == cur_mode), CLASS_MODE_OPTIONS[0][2])
            self.lbl_class_mode_desc.configure(text=desc)

    def _sync_mode_cards(self):
        active_name = self.preset_var.get()
        for key, card in self.mode_cards.items():
            card.set_selected(key == active_name)
        if hasattr(self, "lbl_active_mode"):
            meta = HAPTICS_PRESET_META.get(active_name)
            if meta:
                self.lbl_active_mode.configure(
                    text=f"✦ 模式: {meta['short_title']}",
                    fg=meta["accent"], highlightbackground=meta["accent"],
                )
            else:
                self.lbl_active_mode.configure(
                    text="✦ 模式: 自定义调校",
                    fg=STARRY_THEME["accent_gold"], highlightbackground=STARRY_THEME["accent_gold"],
                )

    def _apply_params_to_ui(self, new_p: dict, mark_dirty: bool = False):
        self.params = dict(new_p)
        self.shared.reset_params(self.params)
        for k, var in self.slider_vars.items():
            if k in self.params:
                var.set(self.params[k])
                for lbl, txt, fmt in self.slider_labels.get(k, []):
                    lbl.configure(text=f"{txt}: {fmt.format(self.params[k])}")
        self._sync_class_mode_ui()
        self._dirty = mark_dirty
        self._update_save_btn_label()

    def _refresh_lmu_audit(self):
        snap = self.shared.get_snapshot()
        hint = snap.get("detected_player_dir") or self.player_dir
        self.player_dir = LmuGamepadConfigOptimizer.discover_player_dir(hint)
        audit = LmuGamepadConfigOptimizer.audit(self.player_dir)
        txt = LmuGamepadConfigOptimizer.format_audit_report(audit)
        if hasattr(self, "lbl_opt_lock_banner"):
            if audit.get("lmu_running"):
                pids = audit.get("lmu_pids") or []
                pid_str = f" (PID={pids})" if pids else ""
                self.lbl_opt_lock_banner.configure(
                    text=f"● 检测到 Le Mans Ultimate.exe{pid_str} 正在运行 · 为防游戏覆盖已锁定写入",
                    bg="#2D1528", fg=STARRY_THEME["accent_red"],
                    highlightbackground=STARRY_THEME["accent_red"],
                )
            else:
                self.lbl_opt_lock_banner.configure(
                    text="● LMU 未运行 · 可安全一键切换转向与死区预设（自动生成 .bak 备份并保留键位）",
                    bg="#0A2B2A", fg=STARRY_THEME["accent_green"],
                    highlightbackground=STARRY_THEME["accent_green"],
                )
        if hasattr(self, "txt_audit"):
            self.txt_audit.config(state="normal")
            self.txt_audit.delete("1.0", "end")
            for line in txt.splitlines():
                stripped = line.strip()
                tag = "norm"
                if stripped.startswith("==="):
                    tag = "hdr"
                elif "[OK]" in stripped or "可安全优化" in stripped:
                    tag = "ok"
                elif "[!]" in stripped or "发现待优化项" in stripped:
                    tag = "warn"
                elif "写入已锁定" in stripped or "失败" in stripped or "未找到" in stripped:
                    tag = "err"
                self.txt_audit.insert("end", line + "\n", tag)
            self.txt_audit.config(state="disabled")

    def _apply_lmu_preset(self, preset_key: str):
        if not self.player_dir:
            self._refresh_lmu_audit()
        ok, msg = LmuGamepadConfigOptimizer.apply_preset(self.player_dir, preset_key)
        if ok:
            messagebox.showinfo("LMU 配置优化成功", msg)
        else:
            messagebox.showwarning("无法写入 LMU 配置", msg)
        self._refresh_lmu_audit()

    def _restore_lmu_backup(self):
        ok, msg = LmuGamepadConfigOptimizer.restore_latest_backup(self.player_dir)
        if ok:
            messagebox.showinfo("恢复备份成功", msg)
        else:
            messagebox.showwarning("恢复备份失败", msg)
        self._refresh_lmu_audit()

    def _build_ui(self):
        T = STARRY_THEME
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TFrame", background=T["bg_root"])
        style.configure("Card.TFrame", background=T["bg_card"])
        style.configure("Well.TFrame", background=T["bg_well"])
        style.configure("TLabel", background=T["bg_card"], foreground=T["fg_primary"], font=("Microsoft YaHei UI", 9))
        style.configure("Muted.TLabel", background=T["bg_card"], foreground=T["fg_secondary"], font=("Microsoft YaHei UI", 8))
        style.configure("Diag.TLabel", background=T["bg_card"], foreground=T["accent_gold"], font=("Consolas", 8))
        style.configure("Telem.TLabel", background=T["bg_card"], foreground=T["accent_cyan"], font=("Consolas", 9, "bold"))
        style.configure("Section.TLabel", background=T["bg_card"], foreground=T["accent_cyan"], font=("Microsoft YaHei UI", 10, "bold"))
        style.configure("WellSection.TLabel", background=T["bg_well"], foreground=T["accent_violet"], font=("Microsoft YaHei UI", 9, "bold"))

        style.configure("TNotebook", background=T["bg_card"], borderwidth=0, tabmargins=(2, 2, 2, 0))
        style.configure(
            "TNotebook.Tab", background=T["bg_well"], foreground=T["fg_secondary"],
            padding=(12, 6), font=("Microsoft YaHei UI", 9, "bold"), borderwidth=1,
        )
        style.map(
            "TNotebook.Tab",
            background=[("selected", T["bg_card_sel"]), ("active", T["bg_card_alt"])],
            foreground=[("selected", T["accent_cyan"]), ("active", T["fg_primary"])],
            expand=[("selected", [1, 1, 1, 0])],
        )
        style.configure(
            "TCombobox", fieldbackground=T["bg_well"], background=T["bg_card_alt"],
            foreground=T["fg_primary"], arrowcolor=T["accent_cyan"],
            bordercolor=T["border"], lightcolor=T["border"], darkcolor=T["border"], padding=3,
        )
        style.map(
            "TCombobox",
            fieldbackground=[("readonly", T["bg_well"])],
            foreground=[("readonly", T["fg_primary"])],
            bordercolor=[("focus", T["accent_cyan"])],
        )
        style.configure(
            "Horizontal.TScale", background="#2A4478", troughcolor=T["bg_well"],
            bordercolor=T["accent_cyan"], lightcolor="#38BDF8", darkcolor="#182952",
            gripcount=0, sliderthickness=14,
        )
        style.configure(
            "Well.Horizontal.TScale", background="#2A4478", troughcolor="#050814",
            bordercolor=T["accent_cyan"], lightcolor="#38BDF8", darkcolor="#182952",
            gripcount=0, sliderthickness=14,
        )
        style.configure(
            "Vertical.TScrollbar", background=T["bg_card_alt"], troughcolor=T["bg_well"],
            bordercolor=T["border"], arrowcolor=T["accent_cyan"], width=10,
        )

        # 1. 星空渐变顶栏
        self.header_banner = StarryHeaderBanner(self.root, height=74)
        self.header_banner.pack(fill="x")

        # 2. 紧凑设备与遥测状态条
        status_card = tk.Frame(
            self.root, bg=T["bg_card"], highlightthickness=1,
            highlightbackground=T["border"], padx=10, pady=6,
        )
        status_card.pack(fill="x", padx=12, pady=(8, 4))

        row_dev = tk.Frame(status_card, bg=T["bg_card"])
        row_dev.pack(fill="x", pady=(0, 3))

        self.lbl_device = tk.Label(
            row_dev, text="手柄状态：正在初始化四马达引擎...", bg=T["bg_card"],
            fg=T["fg_primary"], font=("Microsoft YaHei UI", 9, "bold"), anchor="w",
        )
        self.lbl_device.pack(side="left", fill="x", expand=True)

        self.lbl_active_mode = tk.Label(
            row_dev, text="✦ 模式: 地平线细腻原生", bg="#101B3C",
            fg=T["accent_cyan"], font=("Microsoft YaHei UI", 8, "bold"),
            padx=8, pady=2, highlightthickness=1, highlightbackground=T["accent_cyan"],
        )
        self.lbl_active_mode.pack(side="left", padx=(6, 10))

        tk.Label(
            row_dev, text="驱动通道", bg=T["bg_card"], fg=T["fg_secondary"],
            font=("Microsoft YaHei UI", 8),
        ).pack(side="left", padx=(0, 4))
        cb_backend = ttk.Combobox(
            row_dev, textvariable=self.backend_var,
            values=("AUTO", "HID", "GAMEINPUT", "WGI"), width=10, state="readonly",
        )
        cb_backend.pack(side="left", padx=(0, 8))
        cb_backend.bind("<<ComboboxSelected>>", self._on_backend_change)
        self.backend_tooltip = StarryTooltip(cb_backend, BACKEND_DESCRIPTIONS["AUTO"])

        StarryButton(
            row_dev, text="⟳ 重新扫描手柄", command=self._on_rescan_click,
            variant="secondary", font=("Microsoft YaHei UI", 8, "bold"), padx=9, pady=2,
        ).pack(side="left")

        row_telem = tk.Frame(status_card, bg=T["bg_card"])
        row_telem.pack(fill="x", pady=1)
        self.lbl_raw_telem = tk.Label(
            row_telem, text="实时遥测：等待进赛道驾驶...", bg=T["bg_card"],
            fg=T["accent_cyan"], font=("Consolas", 9, "bold"), anchor="w",
        )
        self.lbl_raw_telem.pack(side="left", fill="x", expand=True)
        self.lbl_car = tk.Label(
            row_telem, text="车辆与赛道：待机", bg=T["bg_card"],
            fg=T["fg_secondary"], font=("Microsoft YaHei UI", 8), anchor="e",
        )
        self.lbl_car.pack(side="right", padx=(10, 0))

        row_src = tk.Frame(status_card, bg=T["bg_card"])
        row_src.pack(fill="x", pady=(1, 0))
        self.lbl_sources = tk.Label(
            row_src, text="LT：待机  |  RT：护手待机  |  握把：待机", bg=T["bg_card"],
            fg=T["fg_primary"], font=("Microsoft YaHei UI", 8), anchor="w",
        )
        self.lbl_sources.pack(side="left", fill="x", expand=True)
        self.lbl_diag = tk.Label(
            row_src, text="底层诊断：初始化中...", bg=T["bg_card"],
            fg=T["accent_gold"], font=("Consolas", 8), anchor="e",
        )
        self.lbl_diag.pack(side="right", padx=(10, 0))

        # 3. 双栏主工作区
        main_body = tk.Frame(self.root, bg=T["bg_root"])
        main_body.pack(fill="both", expand=True, padx=12, pady=(2, 10))
        main_body.columnconfigure(0, weight=48, uniform="cols")
        main_body.columnconfigure(1, weight=52, uniform="cols")
        main_body.rowconfigure(0, weight=1)

        # ---- 左栏：实时四马达与直驱驾驶舱 ----
        monitor_card = tk.Frame(
            main_body, bg=T["bg_card"], highlightthickness=1,
            highlightbackground=T["border"], padx=12, pady=10,
        )
        monitor_card.grid(row=0, column=0, sticky="nsew", padx=(0, 6))

        mon_hdr = tk.Frame(monitor_card, bg=T["bg_card"])
        mon_hdr.pack(fill="x", pady=(0, 8))
        tk.Label(
            mon_hdr, text="✦ 四马达实时监控与直驱三态", bg=T["bg_card"],
            fg=T["accent_cyan"], font=("Microsoft YaHei UI", 10, "bold"), anchor="w",
        ).pack(side="left")
        self.lbl_dd_pill = tk.Label(
            mon_hdr, text="● 在控抓地", bg="#0A2B2A", fg=T["accent_green"],
            font=("Microsoft YaHei UI", 8, "bold"), padx=8, pady=1,
            highlightthickness=1, highlightbackground=T["accent_green"],
        )
        self.lbl_dd_pill.pack(side="right")

        self.bars = {}

        # 4 个主马达大光条
        hero_items = [
            ("lt_out", "LT 左扳机 · 线性预抱死 / ABS", "lt"),
            ("rt_out", "RT 右扳机 · TC点射 / 打滑雷达", "rt"),
            ("lm_out", "LM 左握把重锤 · 沉实 / 掏空", "grip"),
            ("rm_out", "RM 右握把高频 · 沉实 / 掏空", "grip"),
        ]
        for key, title, cmode in hero_items:
            blk = tk.Frame(monitor_card, bg=T["bg_card"])
            blk.pack(fill="x", pady=(0, 6))
            top = tk.Frame(blk, bg=T["bg_card"])
            top.pack(fill="x", pady=(0, 2))
            tk.Label(
                top, text=title, bg=T["bg_card"], fg=T["fg_primary"],
                font=("Microsoft YaHei UI", 9, "bold"), anchor="w",
            ).pack(side="left")
            pct_lbl = tk.Label(
                top, text="0%", bg=T["bg_card"], fg=T["accent_cyan"],
                font=("Consolas", 9, "bold"), anchor="e",
            )
            pct_lbl.pack(side="right")
            bar = StarryBar(blk, height=12, color_mode=cmode)
            bar.pack(fill="x")
            self.bars[key] = (pct_lbl, bar, title)

        # 直驱控制度光条
        ctrl_blk = tk.Frame(
            monitor_card, bg=T["bg_well"], highlightthickness=1,
            highlightbackground=T["border"], padx=8, pady=6,
        )
        ctrl_blk.pack(fill="x", pady=(2, 8))
        ctrl_top = tk.Frame(ctrl_blk, bg=T["bg_well"])
        ctrl_top.pack(fill="x", pady=(0, 3))
        tk.Label(
            ctrl_top, text="直驱控制度 G_ctrl（100% 沉实在控 / 0% 失控掏空）",
            bg=T["bg_well"], fg=T["fg_primary"], font=("Microsoft YaHei UI", 8, "bold"),
        ).pack(side="left")
        ctrl_pct = tk.Label(
            ctrl_top, text="100%", bg=T["bg_well"], fg=T["accent_green"],
            font=("Consolas", 9, "bold"),
        )
        ctrl_pct.pack(side="right")
        ctrl_bar = StarryBar(ctrl_blk, height=10, color_mode="ctrl")
        ctrl_bar.set_value(100)
        ctrl_bar.pack(fill="x")
        self.bars["g_ctrl"] = (ctrl_pct, ctrl_bar, "直驱控制度")

        # 双列物理子指标小光条
        tk.Label(
            monitor_card, text="核心物理分解指标", bg=T["bg_card"],
            fg=T["fg_secondary"], font=("Microsoft YaHei UI", 8, "bold"), anchor="w",
        ).pack(fill="x", pady=(0, 4))
        sub_grid = tk.Frame(monitor_card, bg=T["bg_card"])
        sub_grid.pack(fill="x", pady=(0, 8))
        sub_grid.columnconfigure(0, weight=1, uniform="sub")
        sub_grid.columnconfigure(1, weight=1, uniform="sub")

        sub_items = [
            ("pre_lock", "前轮预抱死脉冲"),
            ("full_lock", "前轮 3级锁死度"),
            ("rear_lock", "后轮/降挡锁死度"),
            ("oversteer", "车尾侧滑度"),
            ("chassis_load", "弯道重心压载感"),
            ("road_l", "左侧路感/路肩"),
            ("road_r", "右侧路感/路肩"),
        ]
        for idx, (key, title) in enumerate(sub_items):
            r_idx, c_idx = divmod(idx, 2)
            cell = tk.Frame(sub_grid, bg=T["bg_card"])
            pad_l = 0 if c_idx == 0 else 8
            pad_r = 8 if c_idx == 0 else 0
            cell.grid(row=r_idx, column=c_idx, sticky="ew", padx=(pad_l, pad_r), pady=3)
            ct = tk.Frame(cell, bg=T["bg_card"])
            ct.pack(fill="x", pady=(0, 1))
            tk.Label(
                ct, text=title, bg=T["bg_card"], fg=T["fg_secondary"],
                font=("Microsoft YaHei UI", 8), anchor="w",
            ).pack(side="left")
            pl = tk.Label(
                ct, text="0%", bg=T["bg_card"], fg=T["fg_primary"],
                font=("Consolas", 8), anchor="e",
            )
            pl.pack(side="right")
            sb = StarryBar(cell, height=7, color_mode="sub")
            sb.pack(fill="x")
            self.bars[key] = (pl, sb, title)

        # 离线试震与专项自检 Dock
        test_card = tk.Frame(
            monitor_card, bg=T["bg_well"], highlightthickness=1,
            highlightbackground=T["border"], padx=10, pady=8,
        )
        test_card.pack(fill="x", side="bottom")
        tk.Label(
            test_card, text="✦ 离线试震与专项自检", bg=T["bg_well"],
            fg=T["accent_violet"], font=("Microsoft YaHei UI", 9, "bold"), anchor="w",
        ).pack(fill="x", pady=(0, 5))

        btn_row0 = tk.Frame(test_card, bg=T["bg_well"])
        btn_row0.pack(fill="x", pady=(0, 4))
        StarryButton(
            btn_row0, text="★ 重刹线性扫频", variant="primary",
            font=("Microsoft YaHei UI", 8, "bold"), pady=4,
            command=lambda: self.trigger_test("LINEAR_BRAKE_SWEEP"),
        ).pack(side="left", expand=True, fill="x", padx=(0, 3))
        StarryButton(
            btn_row0, text="★ 直驱掏空+Re-bite", variant="accent",
            font=("Microsoft YaHei UI", 8, "bold"), pady=4,
            command=lambda: self.trigger_test("DD_LOSS_TEST"),
        ).pack(side="left", expand=True, fill="x", padx=3)
        StarryButton(
            btn_row0, text="■ 停止", variant="danger",
            font=("Microsoft YaHei UI", 8, "bold"), padx=12, pady=4,
            command=lambda: self.trigger_test("OFF"),
        ).pack(side="left", padx=(3, 0))

        btn_row1 = tk.Frame(test_card, bg=T["bg_well"])
        btn_row1.pack(fill="x", pady=(0, 6))
        for i, (label_t, code_t) in enumerate((
            ("后轮/降挡", "REAR_LOCK"),
            ("ABS 18Hz", "ABS_TEST"),
            ("TC 18Hz", "TC_TEST"),
            ("左右路肩", "STEREO_KERB"),
        )):
            StarryButton(
                btn_row1, text=label_t, variant="secondary",
                font=("Microsoft YaHei UI", 8), padx=4, pady=3,
                command=lambda c=code_t: self.trigger_test(c),
            ).pack(side="left", expand=True, fill="x", padx=(0 if i == 0 else 2, 0 if i == 3 else 2))

        chk_grid = tk.Frame(test_card, bg=T["bg_well"])
        chk_grid.pack(fill="x")
        chk_grid.columnconfigure(0, weight=1)
        chk_grid.columnconfigure(1, weight=1)
        chk_opts = dict(
            bg=T["bg_well"], selectcolor="#050814",
            activebackground=T["bg_well"], font=("Microsoft YaHei UI", 8), anchor="w",
        )
        tk.Checkbutton(
            chk_grid, text="未开游戏扣扳机体验手感", variable=self.live_test_var,
            command=lambda: self.shared.set_live_test_mode(self.live_test_var.get()),
            fg=T["accent_cyan"], activeforeground=T["accent_cyan"], **chk_opts,
        ).grid(row=0, column=0, sticky="w", pady=1)
        tk.Checkbutton(
            chk_grid, text="离线虚拟赛车演示", variable=self.demo_var,
            command=lambda: self.shared.set_demo_mode(self.demo_var.get()),
            fg=T["accent_violet"], activeforeground=T["accent_violet"], **chk_opts,
        ).grid(row=0, column=1, sticky="w", pady=1)
        tk.Checkbutton(
            chk_grid, text="主窗口置顶", variable=self.topmost_var,
            command=self._toggle_topmost,
            fg=T["fg_secondary"], activeforeground=T["fg_primary"], **chk_opts,
        ).grid(row=1, column=0, sticky="w", pady=1)
        tk.Checkbutton(
            chk_grid, text="开启迷你悬浮教练窗 (Mini-HUD)", variable=self.mini_hud_var,
            command=self._toggle_mini_hud,
            fg=T["accent_green"], activeforeground=T["accent_green"], **chk_opts,
        ).grid(row=1, column=1, sticky="w", pady=1)

        # ---- 右栏：4 标签控制中心（先 pack 底部操作栏，确保永远不被裁剪！） ----
        right_card = tk.Frame(
            main_body, bg=T["bg_card"], highlightthickness=1,
            highlightbackground=T["border"], padx=10, pady=8,
        )
        right_card.grid(row=0, column=1, sticky="nsew", padx=(6, 0))

        action_row = tk.Frame(right_card, bg=T["bg_card"])
        action_row.pack(side="bottom", fill="x", pady=(8, 0))
        self.btn_save_cfg = StarryButton(
            action_row, text=f"✦ 保存 {APP_VERSION} 独立配置", variant="primary",
            font=("Microsoft YaHei UI", 9, "bold"), pady=6,
            command=self.save_config,
        )
        self.btn_save_cfg.pack(side="left", expand=True, fill="x", padx=(0, 4))
        StarryButton(
            action_row, text=f"↺ 恢复 {APP_VERSION} 推荐默认", variant="secondary",
            font=("Microsoft YaHei UI", 9, "bold"), pady=6,
            command=self.reset_defaults,
        ).pack(side="left", expand=True, fill="x", padx=(4, 0))

        self.notebook = ttk.Notebook(right_card)
        self.notebook.pack(fill="both", expand=True)

        tab_modes_wrap = ttk.Frame(self.notebook, style="Card.TFrame")
        tab_trig_wrap = ttk.Frame(self.notebook, style="Card.TFrame")
        tab_grip_wrap = ttk.Frame(self.notebook, style="Card.TFrame")
        tab_opt = tk.Frame(self.notebook, bg=T["bg_card"], padx=10, pady=8)

        self.notebook.add(tab_modes_wrap, text="✦ 模式中心")
        self.notebook.add(tab_trig_wrap, text="扳机精调 (LT/RT)")
        self.notebook.add(tab_grip_wrap, text="握把与路感 (LM/RM)")
        self.notebook.add(tab_opt, text="LMU 转向优化")

        # ---------- Tab 1: ✦ 模式中心 ----------
        modes_scroll = ScrollableStarryFrame(tab_modes_wrap, bg=T["bg_card"])
        modes_scroll.pack(fill="both", expand=True, padx=2, pady=2)
        tab_modes = tk.Frame(modes_scroll.inner, bg=T["bg_card"], padx=8, pady=4)
        tab_modes.pack(fill="both", expand=True)

        tk.Label(
            tab_modes, text="点击下方卡片一键切换力反馈风格，无需记参数即可获得理想手感：",
            bg=T["bg_card"], fg=T["fg_secondary"], font=("Microsoft YaHei UI", 8), anchor="w",
        ).pack(fill="x", pady=(0, 3))

        for preset_key in HAPTICS_PRESETS.keys():
            meta = HAPTICS_PRESET_META[preset_key]
            card = ModeCard(tab_modes, preset_key, meta, on_select=self._select_preset)
            card.pack(fill="x", pady=2)
            self.mode_cards[preset_key] = card

        # 车型 ABS 识别策略（分段胶囊按钮）
        abs_box = tk.Frame(
            tab_modes, bg=T["bg_well"], highlightthickness=1,
            highlightbackground=T["border"], padx=9, pady=5,
        )
        abs_box.pack(fill="x", pady=(4, 4))
        tk.Label(
            abs_box, text="车型 ABS 识别策略", bg=T["bg_well"],
            fg=T["accent_violet"], font=("Microsoft YaHei UI", 9, "bold"), anchor="w",
        ).pack(fill="x", pady=(0, 3))
        seg_row = tk.Frame(abs_box, bg=T["bg_well"])
        seg_row.pack(fill="x", pady=(0, 2))
        for i, (m_val, m_label, m_desc) in enumerate(CLASS_MODE_OPTIONS):
            btn = StarryButton(
                seg_row, text=m_label, variant="inactive",
                font=("Microsoft YaHei UI", 8, "bold"), pady=2,
                command=lambda mv=m_val: self._set_class_mode(mv),
            )
            btn.pack(side="left", expand=True, fill="x", padx=(0 if i == 0 else 3, 0 if i == 2 else 3))
            StarryTooltip(btn, m_desc)
            self.class_mode_btns[m_val] = btn
        self.lbl_class_mode_desc = tk.Label(
            abs_box, text=CLASS_MODE_OPTIONS[0][2], bg=T["bg_well"],
            fg=T["fg_secondary"], font=("Microsoft YaHei UI", 8), anchor="w", wraplength=500,
        )
        self.lbl_class_mode_desc.pack(fill="x")

        # 快速强度微调（与 Tab 2 共享 DoubleVar 实时双向同步）
        quick_box = tk.Frame(
            tab_modes, bg=T["bg_well"], highlightthickness=1,
            highlightbackground=T["border"], padx=9, pady=4,
        )
        quick_box.pack(fill="x", pady=(0, 0))
        tk.Label(
            quick_box, text="快速上手微调（与「扳机精调」实时同步）", bg=T["bg_well"],
            fg=T["accent_cyan"], font=("Microsoft YaHei UI", 9, "bold"), anchor="w",
        ).pack(fill="x", pady=(0, 2))

        def register_slider_row(parent, key, label_text, min_v, max_v, fmt, bg_color,
                                scale_style="Horizontal.TScale", tip_text="", label_w=32):
            row = tk.Frame(parent, bg=bg_color)
            row.pack(fill="x", pady=3)
            val = self.params.get(key, DEFAULT_PARAMS[key])
            if key not in self.slider_vars:
                self.slider_vars[key] = tk.DoubleVar(value=val)
            var = self.slider_vars[key]
            lbl = tk.Label(
                row, text=f"{label_text}: {fmt.format(val)}", width=label_w,
                bg=bg_color, fg=T["fg_primary"], font=("Microsoft YaHei UI", 9), anchor="w",
            )
            lbl.pack(side="left")
            self.slider_labels.setdefault(key, []).append((lbl, label_text, fmt))
            if tip_text:
                StarryTooltip(lbl, tip_text)

            def on_change(v, k=key):
                fv = float(v)
                self.params[k] = fv
                self.shared.set_param(k, fv)
                for l_w, txt_w, f_w in self.slider_labels.get(k, []):
                    l_w.configure(text=f"{txt_w}: {f_w.format(fv)}")
                matched = self._detect_matching_preset(self.params)
                self.preset_var.set(matched or "自定义参数")
                self._sync_mode_cards()
                self._dirty = True
                self._update_save_btn_label()

            sc = ttk.Scale(row, from_=min_v, to=max_v, variable=var, orient="horizontal",
                           style=scale_style, command=on_change)
            sc.pack(side="right", fill="x", expand=True, padx=(6, 0))

        def add_group_box(parent, title: str, accent: str, defs):
            box = tk.Frame(
                parent, bg=T["bg_well"], highlightthickness=1,
                highlightbackground=T["border"], padx=10, pady=8,
            )
            box.pack(fill="x", pady=(0, 8))
            tk.Label(
                box, text=title, bg=T["bg_well"], fg=accent,
                font=("Microsoft YaHei UI", 9, "bold"), anchor="w",
            ).pack(fill="x", pady=(0, 4))
            for item in defs:
                if len(item) == 6:
                    k, lt, mn, mx, fmt, tip = item
                else:
                    k, lt, mn, mx, fmt = item
                    tip = ""
                register_slider_row(box, k, lt, mn, mx, fmt, T["bg_well"], "Well.Horizontal.TScale", tip)

        register_slider_row(
            quick_box, "master_gain", "全局总震动强度", 0.0, 2.0, "{:.2f}",
            T["bg_well"], "Well.Horizontal.TScale", "等比缩放全部四马达输出强度，1.00 为官方推荐基准", label_w=24,
        )
        register_slider_row(
            quick_box, "lt_trigger_cap", "LT 刹车扳机上限", 0.0, 1.0, "{:.2f}",
            T["bg_well"], "Well.Horizontal.TScale", "推荐 0.50~0.62，可避开 Xbox 扳机外壳 ~65% 共振麻手区", label_w=24,
        )

        # ---------- Tab 2: 扳机精调 (LT/RT) ----------
        trig_scroll = ScrollableStarryFrame(tab_trig_wrap, bg=T["bg_card"])
        trig_scroll.pack(fill="both", expand=True, padx=4, pady=4)
        trig_in = tk.Frame(trig_scroll.inner, bg=T["bg_card"], padx=6, pady=4)
        trig_in.pack(fill="both", expand=True)

        add_group_box(trig_in, "✦ 基础总上限与全局增益", T["accent_cyan"], [
            ("master_gain", "全局总增益强度", 0.0, 2.0, "{:.2f}", "全局缩放全部四马达震动强度"),
            ("lt_trigger_cap", "★ LT 左扳机总上限 (地平线 0.58)", 0.0, 1.0, "{:.2f}", "避开 Xbox 扳机壳 ~65% 共振区，建议 0.50~0.62"),
            ("rt_trigger_cap", "★ RT 右扳机护手上限 (0=关)", 0.0, 1.0, "{:.2f}", "长耐力赛保护右食指不发麻，建议 0.20~0.28"),
        ])
        add_group_box(trig_in, "✦ 刹车抱死与降挡曲线", T["accent_violet"], [
            ("lock_lookahead_ms", "重刹前瞻预判提前量 (ms)", 0.0, 220.0, "{:.0f}", "根据滑移率变化速度提前提醒，建议 55~80ms"),
            ("pre_lock_threshold", "1级微脉冲开始滑移阈值", 0.02, 0.12, "{:.3f}", "越低越敏感，0.065 贴近光头胎峰值抓地可消除误震"),
            ("lock_threshold", "3级持续抱死进入阈值", 0.08, 0.30, "{:.2f}"),
            ("pre_lock_gain", "LT 1~2级升余弦脉冲增益", 0.0, 2.0, "{:.2f}"),
            ("lock_gain", "LT 3级完全抱死揉胎增益", 0.0, 2.0, "{:.2f}"),
            ("rear_lock_gain", "后轮刹车/降挡锁死增益", 0.0, 2.0, "{:.2f}"),
            ("rear_pre_lock_sens", "后轮预抱死灵敏度系数", 0.7, 1.8, "{:.2f}"),
            ("downshift_lock_boost", "降挡 350ms 监控窗增益", 1.0, 2.0, "{:.2f}"),
        ])
        add_group_box(trig_in, "✦ ABS · TC 与出弯打滑预警", T["accent_green"], [
            ("abs_gain", "ABS 18Hz 升余弦弹脚 (0=关)", 0.0, 1.5, "{:.2f}", "LMGT3 ABS 介入时的柔和弹脚脉冲强度"),
            ("tc_gain", "RT TC 18Hz 轻柔点射 (0=关)", 0.0, 1.5, "{:.2f}", "牵引力控制系统介入时的指尖微颤提醒"),
            ("pre_spin_threshold", "RT 渐进打滑预警阈值", 0.03, 0.15, "{:.3f}"),
            ("spin_threshold", "RT 严重空转判定阈值", 0.10, 0.30, "{:.2f}"),
        ])

        # ---------- Tab 3: 握把与路感 (LM/RM) ----------
        grip_scroll = ScrollableStarryFrame(tab_grip_wrap, bg=T["bg_card"])
        grip_scroll.pack(fill="both", expand=True, padx=4, pady=4)
        grip_in = tk.Frame(grip_scroll.inner, bg=T["bg_card"], padx=6, pady=4)
        grip_in.pack(fill="both", expand=True)

        add_group_box(grip_in, "✦ 直驱三态握把控制", T["accent_cyan"], [
            ("grip_gain", "左右握把总输出比例", 0.0, 1.5, "{:.2f}"),
            ("dd_loss_deg", "直驱掏空侧滑角阈值 (度)", 8.0, 18.0, "{:.1f}", "车身侧滑超过该角度时握把瞬间抽空归零"),
            ("dd_rebite_gain", "救车 Re-bite 脉冲 (0=关)", 0.0, 1.5, "{:.2f}", "救车重新咬地一瞬间的 55ms 回弹顿挫"),
        ])
        add_group_box(grip_in, "✦ 侧滑与后轮驱动感", T["accent_violet"], [
            ("chassis_gain", "弯道轮荷重心沉实压载", 0.0, 2.2, "{:.2f}"),
            ("oversteer_gain", "在控微甩方向感 (左LM/右RM)", 0.0, 2.0, "{:.2f}"),
            ("rear_spin_grip_gain", "后轮空转握把反馈", 0.0, 2.0, "{:.2f}"),
        ])
        add_group_box(grip_in, "✦ 路面 · 路肩与换挡机械感", T["accent_green"], [
            ("road_gain", "独立路面/草地颠簸", 0.0, 2.5, "{:.2f}"),
            ("kerb_gain", "独立 32Hz 路肩齿感", 0.0, 2.5, "{:.2f}"),
            ("shift_gain", "换挡机械顿挫强度", 0.0, 1.8, "{:.2f}"),
            ("redline_gain", "红线换挡提示 (RM)", 0.0, 1.5, "{:.2f}"),
        ])

        # ---------- Tab 4: LMU 转向优化 ----------
        self.lbl_opt_lock_banner = tk.Label(
            tab_opt, text="● 正在检测游戏进程状态...",
            bg="#0A2B2A", fg=T["accent_green"],
            font=("Microsoft YaHei UI", 8, "bold"), anchor="w", padx=10, pady=6,
            highlightthickness=1, highlightbackground=T["accent_green"],
        )
        self.lbl_opt_lock_banner.pack(fill="x", pady=(0, 8))

        p_grid = tk.Frame(tab_opt, bg=T["bg_card"])
        p_grid.pack(fill="x", pady=(0, 8))
        p_grid.columnconfigure(0, weight=1, uniform="opt")
        p_grid.columnconfigure(1, weight=1, uniform="opt")

        # 左侧卡片: F1 25 Precision Drive
        c_f1 = tk.Frame(
            p_grid, bg=T["bg_well"], highlightthickness=1,
            highlightbackground=T["accent_cyan"], padx=10, pady=8,
        )
        c_f1.grid(row=0, column=0, sticky="nsew", padx=(0, 5))
        tk.Label(
            c_f1, text="F1 25 Precision Drive", bg=T["bg_well"],
            fg=T["accent_cyan"], font=("Microsoft YaHei UI", 10, "bold"), anchor="w",
        ).pack(fill="x")
        tk.Label(
            c_f1, text="Hypercar / LMP2 竞技推荐", bg="#10284D", fg="#7DD3FC",
            font=("Microsoft YaHei UI", 7, "bold"), padx=6, pady=1,
        ).pack(anchor="w", pady=(3, 5))
        for btxt in (
            "• 中心渐进 0.38 · 360° 转角",
            "• 转向更快 0.20 · 抑反打 0.55",
            "• 释放 1.5% 扳机死区 · 关内置FFB",
        ):
            tk.Label(
                c_f1, text=btxt, bg=T["bg_well"], fg=T["fg_secondary"],
                font=("Microsoft YaHei UI", 8), anchor="w",
            ).pack(fill="x", pady=1)
        StarryButton(
            c_f1, text="✦ 一键应用竞技预设", variant="primary",
            font=("Microsoft YaHei UI", 8, "bold"), pady=5,
            command=lambda: self._apply_lmu_preset("PRECISION_DRIVE"),
        ).pack(fill="x", pady=(8, 0))

        # 右侧卡片: Forza Horizon 丝滑耐力
        c_fh = tk.Frame(
            p_grid, bg=T["bg_well"], highlightthickness=1,
            highlightbackground=T["accent_violet"], padx=10, pady=8,
        )
        c_fh.grid(row=0, column=1, sticky="nsew", padx=(5, 0))
        tk.Label(
            c_fh, text="Forza Horizon 丝滑耐力", bg=T["bg_well"],
            fg=T["accent_violet"], font=("Microsoft YaHei UI", 10, "bold"), anchor="w",
        ).pack(fill="x")
        tk.Label(
            c_fh, text="LMGT3 / 长距离护手推荐", bg="#281D52", fg="#DDD6FE",
            font=("Microsoft YaHei UI", 7, "bold"), padx=6, pady=1,
        ).pack(anchor="w", pady=(3, 5))
        for btxt in (
            "• 柔和中心 0.32 · 380° 转角",
            "• 高速更稳 0.74 · 强阻尼 0.50",
            "• 释放 1.5% 扳机死区 · 关内置FFB",
        ):
            tk.Label(
                c_fh, text=btxt, bg=T["bg_well"], fg=T["fg_secondary"],
                font=("Microsoft YaHei UI", 8), anchor="w",
            ).pack(fill="x", pady=1)
        StarryButton(
            c_fh, text="✦ 一键应用耐力预设", variant="accent",
            font=("Microsoft YaHei UI", 8, "bold"), pady=5,
            command=lambda: self._apply_lmu_preset("HORIZON_ENDURANCE"),
        ).pack(fill="x", pady=(8, 0))

        tk.Label(
            tab_opt, text="只读诊断报告（实时读取 gamepad.json / current controls.json / Settings.JSON）",
            bg=T["bg_card"], fg=T["fg_secondary"], font=("Microsoft YaHei UI", 8), anchor="w",
        ).pack(fill="x", pady=(0, 4))

        audit_wrap = tk.Frame(
            tab_opt, bg=T["bg_well"], highlightthickness=1, highlightbackground=T["border"],
        )
        audit_wrap.pack(fill="both", expand=True, pady=(0, 8))
        self.txt_audit = tk.Text(
            audit_wrap, height=11, bg=T["bg_well"], fg=T["fg_primary"],
            font=("Consolas", 8), relief="flat", wrap="word", state="disabled",
            padx=8, pady=6, insertbackground=T["accent_cyan"],
        )
        self.txt_audit.pack(fill="both", expand=True)
        self.txt_audit.tag_config("hdr", foreground=T["accent_cyan"], font=("Consolas", 8, "bold"))
        self.txt_audit.tag_config("ok", foreground=T["accent_green"])
        self.txt_audit.tag_config("warn", foreground=T["accent_gold"])
        self.txt_audit.tag_config("err", foreground=T["accent_red"])
        self.txt_audit.tag_config("norm", foreground=T["fg_secondary"])

        opt_btns2 = tk.Frame(tab_opt, bg=T["bg_card"])
        opt_btns2.pack(fill="x")
        StarryButton(
            opt_btns2, text="⟳ 重新扫描诊断", variant="secondary",
            font=("Microsoft YaHei UI", 8, "bold"), pady=4,
            command=self._refresh_lmu_audit,
        ).pack(side="left", expand=True, fill="x", padx=(0, 4))
        StarryButton(
            opt_btns2, text="↺ 一键恢复最新备份", variant="secondary",
            font=("Microsoft YaHei UI", 8, "bold"), pady=4,
            command=self._restore_lmu_backup,
        ).pack(side="left", expand=True, fill="x", padx=(4, 0))

    def reset_defaults(self):
        self.preset_var.set("地平线细腻原生 (v3.3 默认推荐)")
        self._apply_params_to_ui(DEFAULT_PARAMS, mark_dirty=True)
        self._sync_mode_cards()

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
        f.car_name = f"{APP_VERSION} 线性分级预抱死试震"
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

        pre_t = params.get("pre_lock_threshold", 0.065)
        full_t = max(pre_t + 0.03, params.get("lock_threshold", 0.165))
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
        f.car_name = f"法拉利 499P LMH ({APP_VERSION} 演示)"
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
            f.ax = -19.6  # 左手系右弯离心力向右为负 -> 左侧外轮受载重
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

    def _capture_engine_metrics(self) -> dict:
        e = self.engine
        return {
            "front_slip_pct": e.front_slip_pct,
            "rear_brake_slip_pct": e.rear_brake_slip_pct,
            "slip_angle_deg": e.slip_angle_deg,
            "dd_state": e.dd_state,
            "grip_control_factor": e.grip_control_factor,
            "steer_over_amount": e.steer_over_amount,
            "pre_lock_level": e.pre_lock_level,
            "full_lock_level": e.full_lock_level,
            "rear_pre_lock_level": e.rear_pre_lock_level,
            "rear_full_lock_level": e.rear_full_lock_level,
            "oversteer_level": e.oversteer_level,
            "chassis_load_level": e.chassis_load_level,
            "road_left": e.road_left,
            "road_right": e.road_right,
            "lt_source": e.lt_source,
            "rt_source": e.rt_source,
            "grip_source": e.grip_source,
        }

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
            last_valid_frame = None
            last_valid_wall = 0.0
            last_proc_check = -10.0
            lmu_alive = False

            try:
                while self.running:
                    t0 = time.perf_counter()
                    dt = max(0.001, t0 - prev_time)
                    prev_time = t0

                    # 每 1.0s 校验一次真实 Le Mans Ultimate.exe 存活状态；一旦退出立即释放共享内存句柄！
                    if (t0 - last_proc_check) >= 1.0:
                        last_proc_check = t0
                        lmu_alive = LmuGamepadConfigOptimizer.is_lmu_process_running()
                        if not lmu_alive and self.reader.data_ptr is not None:
                            self.reader.disconnect()
                            last_valid_frame = None

                    params = self.shared.get_params_copy()
                    demo_on, live_test_on, test_mode, test_started, test_until = self.shared.get_flags()
                    lt_cap = clamp01(params.get("lt_trigger_cap", 0.58))
                    rt_cap = clamp01(params.get("rt_trigger_cap", 0.24))
                    master = params.get("master_gain", 1.0)

                    if test_mode and t0 < test_until:
                        lm = rm = lt = rt = 0.0
                        pure_trigger = False
                        elapsed = t0 - test_started
                        if test_mode == "LINEAR_BRAKE_SWEEP":
                            pure_trigger = True
                            if elapsed < 3.0:
                                p = elapsed / 3.0
                                freq = 8.0 * ((18.0 / 8.0) ** p)
                                width = 0.42 + 0.52 * (p ** 1.25)
                                floor_ratio = 0.35 * (p ** 2.0)
                                amp = clamp01((0.16 + 0.68 * (p ** 1.55)) * params.get("pre_lock_gain", 0.80))
                                self.engine.lt_pulse_phase = (self.engine.lt_pulse_phase + dt * freq) % 1.0
                                ph = self.engine.lt_pulse_phase
                                if ph < width:
                                    bell = 0.5 - 0.5 * math.cos(2.0 * math.pi * (ph / width))
                                    env = floor_ratio + (1.0 - floor_ratio) * bell
                                else:
                                    env = floor_ratio
                                lt = clamp01(amp * env * lt_cap * master)
                                self.engine.lt_source = f"细腻升余弦扫频 {int(p*100)}%：{freq:.1f}Hz / 峰值≤{int(lt_cap*100)}%"
                            else:
                                scrub = 0.84 + 0.16 * (0.5 + 0.5 * math.sin(2.0 * math.pi * 16.0 * t0))
                                lt = clamp01(scrub * params.get("lock_gain", 0.88) * lt_cap * master)
                                self.engine.lt_source = f"扫频终点：3级抱死揉胎 (上限 {int(lt_cap*100)}%)"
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
                                p = elapsed / 2.0
                                freq = 6.5 * ((13.5 / 6.5) ** p)
                                self.engine.lt_pulse_phase = (self.engine.lt_pulse_phase + dt * freq) % 1.0
                                bell = 0.5 - 0.5 * math.cos(2.0 * math.pi * self.engine.lt_pulse_phase)
                                lt = clamp01((0.20 + 0.65 * (p ** 1.4)) * bell * lt_cap * master)
                                self.engine.lt_source = f"自检：后轮/降挡升余弦脉冲 ({freq:.1f}Hz)"
                            else:
                                scrub = 0.84 + 0.16 * (0.5 + 0.5 * math.sin(2.0 * math.pi * 16.0 * t0))
                                lt = clamp01(scrub * params.get("lock_gain", 0.88) * params.get("rear_lock_gain", 0.95) * lt_cap * master)
                                self.engine.lt_source = f"自检：后轮完全抱死 (上限 {int(lt_cap*100)}%)"
                        elif test_mode == "ABS_TEST":
                            pure_trigger = True
                            ph_abs = (t0 * 18.0) % 1.0
                            abs_wave = (0.5 - 0.5 * math.cos(2.0 * math.pi * (ph_abs / 0.55))) if ph_abs < 0.55 else 0.0
                            lt = clamp01(0.75 * params.get("abs_gain", 0.45) * lt_cap * abs_wave * master)
                            self.engine.lt_source = "自检：GT3 ABS 18Hz 升余弦液压微脉冲"
                        elif test_mode == "TC_TEST":
                            pure_trigger = True
                            ph_tc = (t0 * 18.0) % 1.0
                            tc_wave = (0.5 - 0.5 * math.cos(2.0 * math.pi * (ph_tc / 0.45))) if ph_tc < 0.45 else 0.0
                            rt = clamp01(rt_cap * params.get("tc_gain", 0.55) * tc_wave * master)
                            self.engine.rt_source = f"自检：TC 18Hz 轻柔升余弦点射 (上限 {int(rt_cap*100)}%)"
                        elif test_mode == "STEREO_KERB":
                            kerb_mod = 0.70 + 0.30 * (1.0 if math.sin(2.0 * math.pi * 32.0 * t0) >= 0.0 else -1.0)
                            if elapsed < 2.0:
                                lm, rm = 0.80 * kerb_mod, 0.0
                                self.engine.grip_source = "自检：纯左侧路肩 32Hz"
                            else:
                                lm, rm = 0.0, 0.90 * kerb_mod
                                self.engine.grip_source = "自检：纯右侧路肩 32Hz (已补偿)"

                        self.driver.set_vibration(lm, rm, lt, rt, pure_trigger_only=pure_trigger, in_game_driving=False)
                        self.shared.update_snapshot(
                            TelemetryFrame(), (lm, rm, lt, rt), loop_hz, loop_p95_ms,
                            engine_metrics=self._capture_engine_metrics(),
                            driver_status=self.driver.get_ui_status(),
                            torn_retries=self.reader.torn_retries,
                            detected_player_dir=self.reader.detected_player_dir,
                            lmu_process_alive=lmu_alive,
                        )
                    else:
                        if test_mode is not None:
                            self.shared.set_test(None, 0.0, 0.0)
                        if demo_on:
                            frame = self._generate_demo_frame(t0)
                        else:
                            frame = self.reader.read_frame(wait_ms=0) if lmu_alive else None
                            if frame is not None and frame.connected:
                                last_valid_frame = frame
                                last_valid_wall = t0
                            elif self.reader.data_ptr is not None and last_valid_frame is not None and (t0 - last_valid_wall) < 0.050:
                                # 瞬态撕裂重试未命中 (<50ms)：保留上一有效帧避免误清状态与断震
                                frame = last_valid_frame
                            elif not lmu_alive and live_test_on:
                                # 仅在 LMU 未运行时允许扣扳机体验细腻手感，绝不污染真实比赛！
                                _, _, hw_lt, hw_rt, _, _, _, _ = self.driver.get_ui_status()
                                if hw_lt > 0.02 or hw_rt > 0.02:
                                    frame = self._generate_live_trigger_frame(hw_lt, hw_rt, params)

                        cur_frame = frame if frame is not None else TelemetryFrame()
                        lm, rm, lt, rt = self.engine.compute(cur_frame, params, t0, dt)
                        self.driver.set_vibration(lm, rm, lt, rt, in_game_driving=cur_frame.driving)
                        self.shared.update_snapshot(
                            cur_frame, (lm, rm, lt, rt), loop_hz, loop_p95_ms,
                            engine_metrics=self._capture_engine_metrics(),
                            driver_status=self.driver.get_ui_status(),
                            torn_retries=self.reader.torn_retries,
                            detected_player_dir=self.reader.detected_player_dir,
                            lmu_process_alive=lmu_alive,
                        )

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
            finally:
                # 严格在初始化 COM 的同一 MTA 工作线程内停震并释放所有 COM 句柄！
                try:
                    self.driver.close()
                except Exception:
                    pass
                try:
                    self.reader.disconnect()
                except Exception:
                    pass

    def _schedule_ui_refresh(self):
        if not self.running:
            return
        snap = self.shared.get_snapshot(consume_peaks=True)
        f = snap["frame"]
        hz = snap["loop_hz"]
        p95 = snap["loop_p95_ms"]
        em = snap.get("engine") or {}
        peaks = snap.get("bars_peak") or {}
        drv_mode, drv_diag, hw_lt, hw_rt, _batt, _conf, _bk, drv_conn = snap.get("driver") or ("", "", 0.0, 0.0, "", "", "NONE", False)

        # 游戏进程状态变化（特别是退出游戏 True -> False）时自动刷新配置诊断面板，无需手动点击！
        cur_alive = snap.get("lmu_process_alive")
        if cur_alive is not None and cur_alive != self._last_ui_lmu_alive:
            self._last_ui_lmu_alive = cur_alive
            self._refresh_lmu_audit()

        # 更新顶栏星空状态胶囊 + 微光闪烁
        ctrl_txt = f"手柄已连接 · {_bk}" if drv_conn else "等待手柄连接"
        ctrl_col = STARRY_THEME["accent_green"] if drv_conn else STARRY_THEME["accent_gold"]
        if f.connected and f.driving:
            game_txt, game_col = "LMU 赛中运行", STARRY_THEME["accent_cyan"]
        elif cur_alive:
            game_txt, game_col = "LMU 运行中", STARRY_THEME["accent_violet"]
        else:
            game_txt, game_col = "LMU 未运行", STARRY_THEME["fg_secondary"]
        if hasattr(self, "header_banner"):
            self.header_banner.set_status(ctrl_txt, ctrl_col, game_txt, game_col, f"{hz:.0f} Hz")
            self._twinkle_tick += 1
            if self._twinkle_tick % 7 == 0:
                self.header_banner.twinkle()

        self.lbl_device.config(text=f"手柄状态：{drv_mode} ({hz:.0f} Hz | P95:{p95:.2f}ms | 撕裂重试:{snap.get('torn_retries', 0)})")
        self.lbl_diag.config(text=f"底层诊断：{drv_diag}")

        # 直驱三态胶囊
        dd_st = em.get("dd_state", "IN_CONTROL")
        if hasattr(self, "lbl_dd_pill"):
            if dd_st == "LOST_GRIP":
                self.lbl_dd_pill.configure(
                    text="● 失控掏空", bg="#2D1528", fg=STARRY_THEME["accent_red"],
                    highlightbackground=STARRY_THEME["accent_red"],
                )
            elif em.get("grip_control_factor", 1.0) < 0.96:
                self.lbl_dd_pill.configure(
                    text="✦ 抓地波动", bg="#2C2312", fg=STARRY_THEME["accent_gold"],
                    highlightbackground=STARRY_THEME["accent_gold"],
                )
            else:
                self.lbl_dd_pill.configure(
                    text="● 在控抓地", bg="#0A2B2A", fg=STARRY_THEME["accent_green"],
                    highlightbackground=STARRY_THEME["accent_green"],
                )

        if f.connected:
            kmh = f.speed_mps * 3.6
            flags = []
            if f.abs_active:
                flags.append("ABS!")
            if f.tc_active:
                flags.append("TC!")
            if f.speed_limiter_active:
                flags.append("PIT")
            flag_str = "/".join(flags) if flags else "-"
            cls_name = VEHICLE_CLASS_NAMES.get(f.vehicle_class, "?")
            self.lbl_raw_telem.config(
                text=f"遥测：{kmh:5.1f}km/h | G{f.gear} {cls_name} | 刹{f.brake*100:3.0f}% 油{f.throttle*100:3.0f}% [{flag_str}] | "
                     f"前刹{em.get('front_slip_pct',0)*100:4.1f}% 后刹{em.get('rear_brake_slip_pct',0)*100:4.1f}% | "
                     f"侧滑{em.get('slip_angle_deg',0):4.1f}°"
            )
            state_txt = "力反馈运行中" if f.driving else ("已暂停" if f.paused else ("在维修站" if f.in_pits else "在菜单中"))
            self.lbl_car.config(text=f"{state_txt} · {f.car_name} @ {f.track_name}")
        else:
            self.lbl_raw_telem.config(
                text=f"遥测：待机中（扣动扳机预览深度  LT={hw_lt*100:.0f}%  RT={hw_rt*100:.0f}%）"
            )
            self.lbl_car.config(text="请保持 LMU 游戏内手柄力反馈为关闭状态")

        self.lbl_sources.config(
            text=f"LT：{em.get('lt_source', '待机')}  |  RT：{em.get('rt_source', '待机')}  |  握把：{em.get('grip_source', '待机')}"
        )

        for k, (pct_lbl, bar, _title) in self.bars.items():
            pct = int(round(clamp01(peaks.get(k, 0.0)) * 100))
            pct_lbl.configure(text=f"{pct}%")
            bar.set_value(pct)

        if self.mini_hud is not None:
            self.mini_hud.update(snap)

        self.root.after(80, self._schedule_ui_refresh)

    def on_close(self):
        if not self.running:
            return
        self.running = False
        if self.mini_hud is not None:
            self.mini_hud.destroy()
            self.mini_hud = None
        if self.worker_thread.is_alive():
            self.worker_thread.join(timeout=1.5)
        self.root.destroy()


def run_cli_fallback():
    print(f"=== LMU Xbox Haptics {APP_VERSION} 命令行模式已启动 (按 Ctrl+C 退出) ===")
    reader = LmuSharedMemoryReader()
    driver = XboxControllerDriver()
    engine = XboxHapticsEngine()
    params = load_v33_config()
    with HighResTimerGuard():
        driver.init_in_worker_thread()
        prev_time = time.perf_counter()
        next_tick = prev_time
        try:
            while True:
                now = time.perf_counter()
                dt = max(0.001, now - prev_time)
                prev_time = now
                frame = reader.read_frame(wait_ms=0) or TelemetryFrame()
                lm, rm, lt, rt = engine.compute(frame, params, now, dt)
                driver.set_vibration(lm, rm, lt, rt, in_game_driving=frame.driving)
                next_tick += 0.005
                sleep_s = next_tick - time.perf_counter()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                else:
                    next_tick = time.perf_counter()
        except KeyboardInterrupt:
            pass
        finally:
            driver.close()
            reader.disconnect()


if __name__ == "__main__":
    if "--audit-lmu" in sys.argv:
        pdir = LmuGamepadConfigOptimizer.discover_player_dir()
        audit = LmuGamepadConfigOptimizer.audit(pdir)
        print(LmuGamepadConfigOptimizer.format_audit_report(audit))
        sys.exit(0 if audit.get("found") else 1)
    if HAS_TKINTER:
        enable_windows_dpi_awareness()
        root = tk.Tk()
        app = LMUXboxHapticsApp(root)
        root.mainloop()
    else:
        run_cli_fallback()
