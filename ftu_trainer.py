#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
FTU 培训软件 - 基于状态序列的继电保护仿真

功能：
- 保留原 MockSlave 的 IEC104 链路、总召唤、读/写定值、遥控、时钟同步
- 移除随机遥测波动与周期性故障事件上送
- 定值默认全部退出（所有保护投退类 Boolean 定值 = False）
- 内置保护仿真引擎：过流 I/II/III 段、零序过流 I/II 段、重合闸、后加速、接地
- 内置状态序列执行器：按状态依次输出模拟量，驱动保护逻辑
- 内置 HTTP 服务：提供 Web 测试界面（状态序列测试仪 GUI）
"""

import json
import os
import sys
import struct
import threading
import time
import logging
import webbrowser
from datetime import datetime
from http.server import HTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from mock_slave import MockSlave, IOA_YX_FAULT_TOTAL, IOA_YC_IA, IOA_YC_IB, IOA_YC_IC
from iec104.types import TypeID, CauseOfTransmission
from iec104.asdu import InfoObject

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    datefmt="%H:%M:%S",
)
logger = logging.getLogger("ftu_trainer")

# ============================================================
# IOA 常量（遥信）
# ============================================================
YX = {
    'SW_CLOSED':       11,   # 开关合位
    'SW_OPENED':       12,   # 开关分位
    'REMOTE':          14,   # 远方信号
    'PROT_TRIP':       15,   # 保护跳闸
    'SHORT_FAULT':     16,   # 短路事故总
    'OC_I_A':          17,   # A相过流I段
    'OC_I_B':          18,   # B相过流I段
    'OC_I_C':          19,   # C相过流I段
    'OC_II_A':         20,   # A相过流II段
    'OC_II_B':         21,   # B相过流II段
    'OC_II_C':         22,   # C相过流II段
    'GROUND_FAULT':    23,   # 接地事故总
    'OC0_I':           24,   # 零序过流I段
    'SMALL_GROUND':    25,   # 小电流接地
    'RECLOSER':        34,   # 重合闸动作
    'POST_ACCEL':      35,   # 后加速动作
    'OC_III_A':        36,   # A相过流III段
    'OC_III_B':        37,   # B相过流III段
    'OC_III_C':        38,   # C相过流III段
    'OC0_II':          39,   # 零序过流II段
}

# IOA 常量（遥测）
YC = {
    'U_AB':       16385,  # PT1 AB线电压 kV
    'U_BC':       16386,  # PT2 BC线电压 kV
    'U0':         16387,  # 零序电压 kV
    'IA':         16391,  # A相电流
    'IB':         16392,  # B相电流
    'IC':         16393,  # C相电流
    'I0':         16394,  # 零序电流
    'UA':         16404,  # A相进线电压 kV
    'UB':         16405,  # B相进线电压 kV
    'UC':         16406,  # C相进线电压
    'B_OUT':      16407,  # B相出线电压 kV
}

# 定值 IOA（保护相关）
SET = {
    # 过流 I 段
    'OC_I_ALM':      34881,   # 告警投退
    'OC_I_EN':       34882,   # 出口投退
    'OC_I_VAL':      34883,   # 定值 A
    'OC_I_TIME':     34884,   # 时间 s
    # 过流 II 段
    'OC_II_ALM':     34887,
    'OC_II_EN':      34888,
    'OC_II_VAL':     34889,
    'OC_II_TIME':    34890,
    # 过流 III 段
    'OC_III_ALM':    34893,
    'OC_III_EN':     34894,
    'OC_III_VAL':    34895,
    'OC_III_TIME':   34896,
    # 零序过流 I 段
    'OC0_ALM':       34899,
    'OC0_I_EN':      34900,
    'OC0_I_VAL':     34901,
    'OC0_I_TIME':    34902,
    # 零序过流 II 段
    'OC0_II_ALM':    34903,
    'OC0_II_EN':     34904,
    'OC0_II_VAL':    34905,
    'OC0_II_TIME':   34906,
    # 重合闸（过流）
    'RECL_EN':       34910,
    'RECL_TIME':     34911,
    # 后加速（过流）
    'POST_EN':       34913,
    'POST_VAL':      34914,
    'POST_TIME':     34915,
    # 重合闸（零序）
    'OC0_RECL_EN':   34916,
    'OC0_RECL_TIME': 34917,
    # 后加速（零序）
    'OC0_POST_EN':   34918,
    'OC0_POST_VAL':  34919,
    'OC0_POST_TIME': 34920,
}

# 相别 → (过流I段IOA, II段IOA, III段IOA)
PHASE_OC_IOA = {
    'A': (YX['OC_I_A'], YX['OC_II_A'], YX['OC_III_A']),
    'B': (YX['OC_I_B'], YX['OC_II_B'], YX['OC_III_B']),
    'C': (YX['OC_I_C'], YX['OC_II_C'], YX['OC_III_C']),
}

# 电流一次/二次变比
CT_RATIO = 600.0 / 5.0     # 120
PT_RATIO = 10000.0 / 100.0  # 100


# ============================================================
# 保护仿真引擎
# ============================================================
class ProtectionEngine:
    """保护逻辑仿真引擎，周期运行，根据模拟量和定值触发保护动作"""

    TICK = 0.05  # 50ms 一个周期

    def __init__(self, ftu):
        self.ftu = ftu
        self._running = False
        self._thread = None

        # 当前模拟量（二次值）
        self.ua = 57.7   # V 相电压
        self.ub = 57.7
        self.uc = 57.7
        self.ia = 0.0    # A
        self.ib = 0.0
        self.ic = 0.0
        self.u0 = 0.0    # V
        self.i0 = 0.0    # A
        self.freq = 50.0

        # 保护动作状态
        self.trip = False              # 保护已跳闸
        self.trip_element = None       # 跳闸元件描述
        self.reclosed = False          # 重合闸已动作
        self.post_accel = False        # 后加速已动作
        self.trip_time = 0.0           # 跳闸时刻
        self.reclose_start = 0.0      # 重合闸计时开始
        self.post_start = 0.0          # 后加速计时开始
        self.recover_start = 0.0       # 瞬时故障恢复计时开始


        # 各段过流计时起点（None 表示未启动）
        self._oc_timer = {}            # {(phase, section): start_time}
        self._oc0_timer = {}           # {section: start_time}

        self._lock = threading.Lock()

    def start(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True, name="protection")
        self._thread.start()
        logger.info("保护引擎已启动 (周期 %.0fms)", self.TICK * 1000)

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=2)

    def set_analog(self, ua, ub, uc, ia, ib, ic, u0, i0, freq=50.0):
        with self._lock:
            self.ua, self.ub, self.uc = ua, ub, uc
            self.ia, self.ib, self.ic = ia, ib, ic
            self.u0, self.i0 = u0, i0
            self.freq = freq

    def reset(self):
        """复位所有保护状态和计时"""
        with self._lock:
            self.trip = False
            self.trip_element = None
            self.reclosed = False
            self.post_accel = False
            self.trip_time = 0.0
            self.reclose_start = 0.0
            self.post_start = 0.0
            self.recover_start = 0.0
            self._oc_timer.clear()
            self._oc0_timer.clear()

    def _yt_bool(self, ioa, default=False):
        v = self.ftu._yt.get(ioa, default)
        return bool(v)

    def _yt_float(self, ioa, default=0.0):
        v = self.ftu._yt.get(ioa, default)
        try:
            return float(v)
        except (TypeError, ValueError):
            return default

    def _loop(self):
        while self._running:
            try:
                self._tick()
            except Exception as e:
                logger.exception("保护引擎异常: %s", e)
            time.sleep(self.TICK)

    def _tick(self):
        now = time.time()
        with self._lock:
            ia, ib, ic = self.ia, self.ib, self.ic
            i0 = self.i0
            u0 = self.u0

        # 开关状态
        sw_closed = bool(self.ftu._yx.get(YX['SW_CLOSED'], False))

        # ---- 已跳闸状态：处理重合闸 / 后加速（不中断故障检测）----
        if self.trip:
            self._handle_after_trip(now, sw_closed, ia, ib, ic, i0)

        # ---- 持续检测故障（只取决于定值投退，不取决于开关位置/trip状态）----
        currents = {'A': ia, 'B': ib, 'C': ic}

        # 检查各相过流 I/II/III 段（告警投退→信号，出口投退→跳闸）
        oc_sects = [
            (SET['OC_I_ALM'], SET['OC_I_EN'], SET['OC_I_VAL'], SET['OC_I_TIME']),
            (SET['OC_II_ALM'], SET['OC_II_EN'], SET['OC_II_VAL'], SET['OC_II_TIME']),
            (SET['OC_III_ALM'], SET['OC_III_EN'], SET['OC_III_VAL'], SET['OC_III_TIME']),
        ]
        for phase, cur in currents.items():
            for sec, (alm_ioa, en_ioa, val_ioa, time_ioa) in enumerate(oc_sects):
                sec_name = ['I', 'II', 'III'][sec]
                key = (phase, sec_name)
                alm_en = self._yt_bool(alm_ioa)
                trip_en = self._yt_bool(en_ioa)
                val = self._yt_float(val_ioa, 10.0)
                delay = self._yt_float(time_ioa, 1.0)
                yx_ioa = PHASE_OC_IOA[phase][sec]

                if (alm_en or trip_en) and cur > val:
                    if key not in self._oc_timer:
                        self._oc_timer[key] = now
                        logger.info("过流%s段启动: %s相 I=%.2fA > 定值%.2fA",
                                    sec_name, phase, cur, val)
                    elif now - self._oc_timer[key] >= delay:
                        # 出口投退→跳闸
                        if trip_en and not self.trip and sw_closed:
                            self._do_trip(f"过流{sec_name}段 {phase}相", yx_ioa)
                        # 告警投退→置位信号+事故总（不跳闸）
                        elif alm_en and not self.ftu._yx.get(yx_ioa, False):
                            self._set_yx(yx_ioa, True)
                            self._set_yx(YX['SHORT_FAULT'], True)
                            self.ftu._send_yx_changes()
                            logger.info("过流%s段告警动作: %s相", sec_name, phase)
                else:
                    self._oc_timer.pop(key, None)
                    # 电流恢复后自动复归告警信号
                    if self.ftu._yx.get(yx_ioa, False) and not self.trip:
                        self._set_yx(yx_ioa, False)
                        self.ftu._send_yx_changes()

        # 检查零序过流 I/II 段（告警投退→信号，出口投退→跳闸）
        for sec_name, alm_ioa, en_ioa, val_ioa, time_ioa, yx_ioa in [
            ('I',   SET['OC0_ALM'],   SET['OC0_I_EN'],  SET['OC0_I_VAL'],  SET['OC0_I_TIME'],  YX['OC0_I']),
            ('II',  SET['OC0_II_ALM'],SET['OC0_II_EN'], SET['OC0_II_VAL'], SET['OC0_II_TIME'], YX['OC0_II']),
        ]:
            alm_en = self._yt_bool(alm_ioa)
            trip_en = self._yt_bool(en_ioa)
            val = self._yt_float(val_ioa, 10.0)
            delay = self._yt_float(time_ioa, 1.0)
            key = ('0', sec_name)
            if (alm_en or trip_en) and i0 > val:
                if key not in self._oc0_timer:
                    self._oc0_timer[key] = now
                    logger.info("零序过流%s段启动: 3I0=%.2fA > 定值%.2fA", sec_name, i0, val)
                elif now - self._oc0_timer[key] >= delay:
                    if trip_en and not self.trip:
                        self._do_trip(f"零序过流{sec_name}段", yx_ioa, ground=True)
                    elif alm_en and not self.ftu._yx.get(yx_ioa, False):
                        self._set_yx(yx_ioa, True)
                        self._set_yx(YX['GROUND_FAULT'], True)
                        self.ftu._send_yx_changes()
                        logger.info("零序过流%s段告警动作", sec_name)
            else:
                self._oc0_timer.pop(key, None)
                if self.ftu._yx.get(yx_ioa, False) and not self.trip:
                    self._set_yx(yx_ioa, False)
                    self.ftu._send_yx_changes()


    def _handle_after_trip(self, now, sw_closed, ia, ib, ic, i0):
        """跳闸后处理：重合闸 → 后加速"""
        is_ground = '接地' in self.trip_element or '零序' in self.trip_element

        # 如果刚跳闸还未重合
        if not self.reclosed:
            if is_ground:
                recl_en = self._yt_bool(SET['OC0_RECL_EN'])
                recl_time = self._yt_float(SET['OC0_RECL_TIME'], 1.0)
            else:
                recl_en = self._yt_bool(SET['RECL_EN'])
                recl_time = self._yt_float(SET['RECL_TIME'], 1.0)
            # 重合闸动作遥信已合则不再重合
            if recl_en and not self.ftu._yx.get(YX['RECLOSER'], False):
                if self.reclose_start == 0:
                    self.reclose_start = now
                if now - self.reclose_start >= recl_time:
                    self._set_yx(YX['RECLOSER'], True)
                    self._set_yx(YX['SW_CLOSED'], True)
                    self._set_yx(YX['SW_OPENED'], False)
                    self.reclosed = True
                    self.post_start = 0.0
                    logger.info("重合闸动作，开关重合")
                    self.ftu._send_yx_changes()
            return

        # 已重合：检查是否后加速
        if not self.post_accel:
            if is_ground:
                post_en = self._yt_bool(SET['OC0_POST_EN'])
                post_val = self._yt_float(SET['OC0_POST_VAL'], 10.0)
                post_time = self._yt_float(SET['OC0_POST_TIME'], 0.5)
                fault_val = i0
            else:
                post_en = self._yt_bool(SET['POST_EN'])
                post_val = self._yt_float(SET['POST_VAL'], 10.0)
                post_time = self._yt_float(SET['POST_TIME'], 0.5)
                fault_val = max(ia, ib, ic)
            if post_en and fault_val > post_val:
                if self.post_start == 0:
                    self.post_start = now
                    logger.info("重合于故障，后加速启动: I=%.2fA > %.2fA", fault_val, post_val)
                elif now - self.post_start >= post_time:
                    self._set_yx(YX['POST_ACCEL'], True)
                    self._set_yx(YX['SW_CLOSED'], False)
                    self._set_yx(YX['SW_OPENED'], True)
                    self.post_accel = True
                    logger.info("后加速动作，开关再次跳闸")
                    self.ftu._send_yx_changes()
            else:
                self.post_start = 0.0
                if self.trip:
                    self.trip = False
                    logger.info("瞬时故障，保护恢复正常监测")
    def _do_trip(self, element_desc, fault_yx_ioa, ground=False):
        """执行跳闸：置位遥信、开关跳开、上送报文"""
        self.trip = True
        self.trip_element = element_desc
        self.trip_time = time.time()
        self.reclose_start = 0.0

        # 置位故障元件遥信
        self._set_yx(fault_yx_ioa, True)
        # 保护跳闸
        self._set_yx(YX['PROT_TRIP'], True)
        # 事故总
        if ground:
            self._set_yx(YX['GROUND_FAULT'], True)
        else:
            self._set_yx(YX['SHORT_FAULT'], True)
        # 开关跳开
        self._set_yx(YX['SW_CLOSED'], False)
        self._set_yx(YX['SW_OPENED'], True)

        logger.info("保护动作跳闸: %s, 开关已跳开", element_desc)
        self.ftu._send_yx_changes()
        self.ftu._send_fault_event(element_desc)

    def _set_yx(self, ioa, val):
        old = bool(self.ftu._yx.get(ioa, False))
        if old != val:
            self.ftu._yx[ioa] = val
            self.ftu._yx_changes.append((ioa, val, old))


# ============================================================
# 状态序列执行器
# ============================================================
class StateSequence:
    """状态序列执行器"""

    def __init__(self, ftu):
        self.ftu = ftu
        self.engine = ftu.engine
        self.states = []          # [{name, duration, trigger, type, analog:{...}}]
        self.running = False
        self.loop_count = 1
        self.start_index = 0
        self._thread = None
        self._stop_flag = False
        self._pause_for_manual = False
        # 运行时状态
        self.current_index = -1
        self.state_start_time = 0.0
        self.elapsed_in_state = 0.0
        self.total_elapsed = 0.0
        self._last_completed_duration = None
        self._lock = threading.Lock()

    def set_states(self, states, loop_count=1, start_index=0):
        with self._lock:
            self.states = states
            self.loop_count = loop_count
            self.start_index = start_index

    def start(self):
        if self.running:
            return
        if not self.states:
            logger.warning("状态序列为空，无法启动")
            return
        self.running = True
        self._stop_flag = False
        self._pause_for_manual = False
        self.current_index = self.start_index
        self.total_elapsed = 0.0
        self._zero_analog()
        self._thread = threading.Thread(target=self._run_loop, daemon=True, name="seq-runner")
        self._thread.start()
        logger.info("状态序列启动: %d个状态, 循环%d次", len(self.states), self.loop_count)

    def stop(self):
        self._stop_flag = True
        self.running = False
        if self._thread:
            self._thread.join(timeout=2)
        self._zero_analog()

    def _zero_analog(self):
        zero = {"ua":0,"ub":0,"uc":0,"ia":0,"ib":0,"ic":0,"u0":0,"i0":0,"freq":50}
        self.engine.set_analog(ua=0,ub=0,uc=0,ia=0,ib=0,ic=0,u0=0,i0=0)
        self.ftu._publish_analog(zero)

    def step_next(self):
        """手动触发：从暂停的手动状态继续"""
        self._pause_for_manual = False

    def reset(self):
        self.stop()
        self.current_index = -1
        self.total_elapsed = 0.0
        self.elapsed_in_state = 0.0

    def _apply_state(self, idx):
        st = self.states[idx]
        a = st.get('analog', {})
        self.engine.set_analog(
            ua=a.get('ua', 57.7), ub=a.get('ub', 57.7), uc=a.get('uc', 57.7),
            ia=a.get('ia', 0.0), ib=a.get('ib', 0.0), ic=a.get('ic', 0.0),
            u0=a.get('u0', 0.0), i0=a.get('i0', 0.0),
            freq=a.get('freq', 50.0),
        )
        self.ftu._publish_analog(a)
        self.state_start_time = time.time()
        self.elapsed_in_state = 0.0
        logger.info("状态%d [%s] 开始: Ua=%.1fV Ia=%.2fA 持续%dms",
                    idx + 1, st.get('name', ''),
                    a.get('ua', 0), a.get('ia', 0), st.get('duration', 1000))

    def _run_loop(self):
        loops_done = 0
        idx = self.start_index
        while self.running and not self._stop_flag:
            if idx >= len(self.states):
                loops_done += 1
                if loops_done >= self.loop_count:
                    break
                idx = 0
            st = self.states[idx]
            with self._lock:
                self.current_index = idx
            self._apply_state(idx)

            duration_ms = st.get('duration', 1000)
            duration_s = duration_ms / 1000.0
            trigger = st.get('trigger', 'time')

            if trigger == 'flip':
                # 翻转触发：等待开关位置变化
                from ftu_trainer import YX
                prev_sw = bool(self.ftu._yx.get(YX['SW_CLOSED'], False))
                flip_t0 = time.time()
                logger.info("状态%d 等待开关翻转...", idx + 1)
                while self.running and not self._stop_flag:
                    cur_sw = bool(self.ftu._yx.get(YX['SW_CLOSED'], False))
                    if cur_sw != prev_sw:
                        flip_ms = int((time.time() - flip_t0) * 1000)
                        st['duration'] = flip_ms
                        self._last_completed_duration = (idx, flip_ms)
                        logger.info("开关翻转: %s -> %s, 耗时%dms", prev_sw, cur_sw, flip_ms)
                        break
                    time.sleep(0.05)
            else:
                # 时间触发：等待状态持续时间
                t0 = time.time()
                while self.running and not self._stop_flag:
                    elapsed = time.time() - t0
                    self.elapsed_in_state = elapsed
                    self.total_elapsed = elapsed
                    if elapsed >= duration_s:
                        break
                    time.sleep(0.05)

            if not self.running or self._stop_flag:
                break

            # 手动触发状态：暂停等待用户
            if trigger == 'manual':
                self._pause_for_manual = True
                logger.info("状态%d 等待手动触发...", idx + 1)
                while self._pause_for_manual and self.running and not self._stop_flag:
                    time.sleep(0.1)

            idx += 1

        self.running = False
        self.current_index = -1
        self._zero_analog()
        logger.info("状态序列执行结束，模拟量已清零")


# ============================================================
# FTU 培训从站（扩展 MockSlave）
# ============================================================
class FTUTrainer(MockSlave):

    def __init__(self, host="0.0.0.0", port=2404, ca=1):
        # 先修改 point_config 默认值：短路事故总改为 False
        # （在 super().__init__ 加载点表之前）
        super().__init__(host, port, ca)

        # ---- 定值默认全部退出 ----
        self._disable_all_settings()

        # ---- 初始遥信：清除事故总 ----
        self._yx[YX['SHORT_FAULT']] = False
        self._yx[YX['GROUND_FAULT']] = False

        # ---- 保护引擎 ----
        self.remote_local = True
        self.engine = ProtectionEngine(self)
        self.engine.set_analog(ua=0,ub=0,uc=0,ia=0,ib=0,ic=0,u0=0,i0=0,freq=50)
        self._analog = {"ua":0,"ub":0,"uc":0,"ia":0,"ib":0,"ic":0,"u0":0,"i0":0,"freq":50}
        # 所有遥测清零
        for ioa in YC.values():
            self._yc[ioa] = 0.0

        # ---- 状态序列 ----
        self.seq = StateSequence(self)

        # ---- 遥信变位暂存（由保护引擎累积）----
        self._yx_changes = []
        self._yx_lock = threading.Lock()

        # ---- HTTP 服务 ----
        self._http_server = None
        self._http_thread = None
        self.http_port = 8080

        logger.info("FTU 培训软件初始化完成")

    def _disable_all_settings(self):
        """所有保护投退类 Boolean 定值默认退出"""
        count = 0
        for ioa, v in list(self._yt.items()):
            dtype = self._yt_dtype.get(ioa, '')
            if dtype == 'Boolean':
                self._yt[ioa] = False
                count += 1
        logger.info("定值默认退出: %d 个 Boolean 定值已置 False", count)

    # ================================================================
    # 重写：不启动随机上送线程
    # ================================================================
    def _handle_client(self, conn):
        self._vs = 0
        self._vr = 0
        with self._conn_lock:
            self._active_conn = conn
        # 不启动 _start_yc_fluctuation / _start_fault_event

        buffer = b""
        try:
            while self._running:
                data = conn.recv(4096)
                if not data:
                    break
                buffer += data
                while len(buffer) >= 6:
                    if buffer[0] != 0x68:
                        idx = buffer.find(0x68)
                        if idx < 0:
                            buffer = b""
                            break
                        buffer = buffer[idx:]
                        continue
                    apdu_len = buffer[1] + 2
                    if len(buffer) < apdu_len:
                        break
                    apdu = buffer[:apdu_len]
                    buffer = buffer[apdu_len:]
                    self._handle_apdu(conn, apdu)
        except ConnectionResetError:
            logger.info("主站断开连接")
        except Exception as e:
            logger.exception("处理客户端异常: %s", e)
        finally:
            with self._conn_lock:
                if self._active_conn is conn:
                    self._active_conn = None
            conn.close()
            logger.info("连接已关闭")

    # ================================================================
    def _handle_command(self, conn, asdu):
        """就地状态：遥控返回否定"""
        if not self.remote_local:
            for obj in asdu.objects:
                logger.warning("就地状态，遥控被拒绝: IOA=%d", obj.ioa)
            self._send_asdu(conn, asdu.type_id, CauseOfTransmission.ACTIVATION_CON,
                            asdu.objects, negative=True)
            return
        super()._handle_command(conn, asdu)

    # 遥控联动重写：装置复归复归所有故障遥信
    # ================================================================
    def _handle_remote_interlock(self, conn, yk_ioa, state):
        if yk_ioa == 24578 and state:  # 装置复归
            # 只复归故障类遥信，不改变开关位置，不重置保护引擎
            fault_yxs = [
                YX['PROT_TRIP'], YX['SHORT_FAULT'], YX['GROUND_FAULT'],
                YX['OC_I_A'], YX['OC_I_B'], YX['OC_I_C'],
                YX['OC_II_A'], YX['OC_II_B'], YX['OC_II_C'],
                YX['OC_III_A'], YX['OC_III_B'], YX['OC_III_C'],
                YX['OC0_I'], YX['OC0_II'],
                YX['RECLOSER'], YX['POST_ACCEL'],
            ]
            changes = []
            for ioa in fault_yxs:
                old = bool(self._yx.get(ioa, False))
                if old:
                    self._yx[ioa] = False
                    changes.append((ioa, False, old))
            if changes:
                now = datetime.now()
                cos_objs = [InfoObject(ioa=ioa, value=nv, quality=0) for ioa, nv, _ in changes]
                self._send_asdu(conn, TypeID.M_SP_NA_1, CauseOfTransmission.SPONTANEOUS, cos_objs)
                soe_objs = [InfoObject(ioa=ioa, value=nv, quality=0, timestamp=now) for ioa, nv, _ in changes]
                self._send_asdu(conn, TypeID.M_SP_TB_1, CauseOfTransmission.SPONTANEOUS, soe_objs)
                logger.info("装置复归: %d个故障遥信已复归", len(changes))
            # 重置保护引擎内部状态（trip标志等），不影响开关位置
            self.engine.reset()
        elif yk_ioa == 24579:  # 开关分/合闸控制
            # 只更新开关位置，不附带其他遥信
            closed_ioa = YX['SW_CLOSED']
            opened_ioa = YX['SW_OPENED']
            new_closed = state
            new_opened = not state
            changes = []
            old_closed = bool(self._yx.get(closed_ioa, False))
            if old_closed != new_closed:
                self._yx[closed_ioa] = new_closed
                changes.append((closed_ioa, new_closed, old_closed))
            old_opened = bool(self._yx.get(opened_ioa, False))
            if old_opened != new_opened:
                self._yx[opened_ioa] = new_opened
                changes.append((opened_ioa, new_opened, old_opened))
            if changes:
                now = datetime.now()
                cos_objs = [InfoObject(ioa=ioa, value=nv, quality=0) for ioa, nv, _ in changes]
                self._send_asdu(conn, TypeID.M_SP_NA_1, CauseOfTransmission.SPONTANEOUS, cos_objs)
                soe_objs = [InfoObject(ioa=ioa, value=nv, quality=0, timestamp=now) for ioa, nv, _ in changes]
                self._send_asdu(conn, TypeID.M_SP_TB_1, CauseOfTransmission.SPONTANEOUS, soe_objs)
                logger.info("遥控%s: 合位=%s 分位=%s", "合闸" if state else "分闸", new_closed, new_opened)
            # 合闸时重置保护引擎，恢复正常监测
            if state:
                self.engine.reset()
        else:
            super()._handle_remote_interlock(conn, yk_ioa, state)

    # ================================================================
    # 上送接口
    # ================================================================
    def _publish_analog(self, analog):
        """状态切换时上送新的模拟量（突发），应用死区/零漂"""
        self._analog = analog  # 更新保护引擎读取的当前模拟量（不过滤）
        import math
        # 二次值 → 一次值
        ua = analog.get('ua', 57.7) / 100.0 * 10.0   # kV
        ub = analog.get('ub', 57.7) / 100.0 * 10.0
        uc = analog.get('uc', 57.7) / 100.0 * 10.0
        u0 = analog.get('u0', 0.0) * 2.664
        ia = analog.get('ia', 0.0) * CT_RATIO
        ib = analog.get('ib', 0.0) * CT_RATIO
        ic = analog.get('ic', 0.0) * CT_RATIO
        i0 = analog.get('i0', 0.0) * 20.0

        # 线电压由相电压幅值+相位相量计算
        ua_mag = analog.get('ua', 57.7)
        ub_mag = analog.get('ub', 57.7)
        uc_mag = analog.get('uc', 57.7)
        ua_ph = math.radians(analog.get('ua_ph', 0))
        ub_ph = math.radians(analog.get('ub_ph', -120))
        uc_ph = math.radians(analog.get('uc_ph', 120))
        ua_c = complex(ua_mag*math.cos(ua_ph), ua_mag*math.sin(ua_ph))
        ub_c = complex(ub_mag*math.cos(ub_ph), ub_mag*math.sin(ub_ph))
        uc_c = complex(uc_mag*math.cos(uc_ph), uc_mag*math.sin(uc_ph))
        uab_sec = abs(ua_c - ub_c)
        ubc_sec = abs(ub_c - uc_c)
        u_ab = round(uab_sec / 100.0 * 10.0, 3)
        u_bc = round(ubc_sec / 100.0 * 10.0, 3)
        sw_closed = bool(self._yx.get(YX['SW_CLOSED'], False))
        b_out = round(ub, 3) if sw_closed else 0.0

        # === 死区/零漂处理 ===
        # 额定值（二次侧）：电流5A，电压57.7V
        I_NOM = 5.0
        U_NOM = 57.7
        i_dz = self._yt.get(32800, 0.02)      # 电流死区
        u_dz = self._yt.get(32801, 0.02)      # 电压死区
        i_lp = self._yt.get(32826, 0.02)      # 电流零漂
        u_lp = self._yt.get(32827, 0.02)      # 电压零漂

        # 原始二次值（用于零漂判断）
        ua_sec = analog.get('ua', 57.7)
        ub_sec = analog.get('ub', 57.7)
        uc_sec = analog.get('uc', 57.7)
        ia_sec = analog.get('ia', 0.0)
        ib_sec = analog.get('ib', 0.0)
        ic_sec = analog.get('ic', 0.0)
        i0_sec = analog.get('i0', 0.0)

        # 零漂：小于零漂阈值则上送0
        # 相电压额定57.7V，线电压额定100V，电流额定5A
        def zero_drift(val, nom, thresh):
            return 0.0 if abs(val) <= thresh * nom else val

        UA_NOM = 57.7
        UL_NOM = 100.0
        ua_sec = zero_drift(ua_sec, UA_NOM, u_lp)
        ub_sec = zero_drift(ub_sec, UA_NOM, u_lp)
        uc_sec = zero_drift(uc_sec, UA_NOM, u_lp)
        ia_sec = zero_drift(ia_sec, I_NOM, i_lp)
        ib_sec = zero_drift(ib_sec, I_NOM, i_lp)
        ic_sec = zero_drift(ic_sec, I_NOM, i_lp)
        i0_sec = zero_drift(i0_sec, I_NOM, i_lp)
        # 线电压零漂：用零漂后的相电压重新计算
        ua_c2 = complex(ua_sec*math.cos(ua_ph), ua_sec*math.sin(ua_ph))
        ub_c2 = complex(ub_sec*math.cos(ub_ph), ub_sec*math.sin(ub_ph))
        uc_c2 = complex(uc_sec*math.cos(uc_ph), uc_sec*math.sin(uc_ph))
        uab_sec = abs(ua_c2 - ub_c2)
        ubc_sec = abs(ub_c2 - uc_c2)
        u_ab = round(uab_sec / 100.0 * 10.0, 3)
        u_bc = round(ubc_sec / 100.0 * 10.0, 3)

        # 零漂后重新计算一次值
        ua_pub = ua_sec / 100.0 * 10.0
        ub_pub = ub_sec / 100.0 * 10.0
        uc_pub = uc_sec / 100.0 * 10.0
        ia_pub = ia_sec * CT_RATIO
        ib_pub = ib_sec * CT_RATIO
        ic_pub = ic_sec * CT_RATIO
        i0_pub = i0_sec * 20.0
        u0_pub = 0.0 if abs(analog.get('u0',0.0)) < u_lp*U_NOM else analog.get('u0',0.0)*2.664

        # 死区：和上次上送值比较，变化小于死区则不上送突发
        if not hasattr(self, '_last_pub'):
            self._last_pub = {}
        vals = {
            YC['U_AB']: u_ab, YC['U_BC']: u_bc,
            YC['UA']: round(ua_pub, 3), YC['UB']: round(ub_pub, 3),
            YC['UC']: round(uc_pub, 3), YC['U0']: round(u0_pub, 3),
            YC['IA']: round(ia_pub, 2), YC['IB']: round(ib_pub, 2),
            YC['IC']: round(ic_pub, 2), YC['I0']: round(i0_pub, 2),
            YC['B_OUT']: b_out,
        }
        # 更新_yc（总召能读到）
        for ioa, v in vals.items():
            self._yc[ioa] = v

        # 死区判断：哪些点需要上送突发
        dz_vals = {
            YC['IA']: i_dz*I_NOM*CT_RATIO, YC['IB']: i_dz*I_NOM*CT_RATIO,
            YC['IC']: i_dz*I_NOM*CT_RATIO, YC['I0']: i_dz*I_NOM*20.0,
            YC['UA']: u_dz*57.7/100.0*10.0, YC['UB']: u_dz*57.7/100.0*10.0,
            YC['UC']: u_dz*57.7/100.0*10.0,
            YC['U_AB']: u_dz*100/100.0*10.0, YC['U_BC']: u_dz*100/100.0*10.0,
            YC['B_OUT']: u_dz*57.7/100.0*10.0,
            YC['U0']: u_dz*100/100.0*10.0,
        }
        pub_objs = []
        for ioa, v in vals.items():
            if ioa not in self._last_pub:
                # 第一次上送：强制发送
                pub_objs.append(InfoObject(ioa=ioa, value=v, quality=0))
                self._last_pub[ioa] = v
            else:
                last = self._last_pub[ioa]
                threshold = dz_vals.get(ioa, 0)
                if abs(v - last) >= threshold:
                    pub_objs.append(InfoObject(ioa=ioa, value=v, quality=0))
                    self._last_pub[ioa] = v

        with self._conn_lock:
            conn = self._active_conn
        if conn and pub_objs:
            self._send_asdu(conn, TypeID.M_ME_NC_1,
                            CauseOfTransmission.SPONTANEOUS, pub_objs)
            logger.info("上送模拟量(%d点): Ua=%.2fkV Ia=%.1fA",
                        len(pub_objs), vals[YC['UA']], vals[YC['IA']])

    def _send_yx_changes(self):
        """把累积的遥信变位批量上送 COS + SOE"""
        with self._yx_lock:
            changes = self._yx_changes[:]
            self._yx_changes.clear()
        if not changes:
            return
        with self._conn_lock:
            conn = self._active_conn
        if not conn:
            return
        now = datetime.now()
        # COS
        cos_objs = [InfoObject(ioa=ioa, value=nv, quality=0) for ioa, nv, _ in changes]
        self._send_asdu(conn, TypeID.M_SP_NA_1, CauseOfTransmission.SPONTANEOUS, cos_objs)
        # SOE
        soe_objs = [InfoObject(ioa=ioa, value=nv, quality=0, timestamp=now)
                    for ioa, nv, _ in changes]
        self._send_asdu(conn, TypeID.M_SP_TB_1, CauseOfTransmission.SPONTANEOUS, soe_objs)
        for ioa, nv, ov in changes:
            from point_config import IOA_DESC
            logger.info("遥信变位: %s(%d) %s -> %s", IOA_DESC.get(ioa, '?'), ioa, ov, nv)

    def _send_fault_event(self, element_desc):
        """发送类型42(M_FT_NA_1)故障值信息报文"""
        with self._conn_lock:
            conn = self._active_conn
        if not conn:
            return
        try:
            if '零序' in element_desc or '接地' in element_desc:
                fault_ioa = YX['GROUND_FAULT']
            else:
                fault_ioa = YX['SHORT_FAULT']
            ia = self._yc.get(YC['IA'], 0)
            ib = self._yc.get(YC['IB'], 0)
            ic = self._yc.get(YC['IC'], 0)
            super()._send_fault_event(
                conn,
                yx_type=1,
                fault_yx_ioa=fault_ioa,
                yx_value=1,
                yx_quality=0,
                fault_time=datetime.now(),
                yc_type=13,
                yc_objects=[
                    (YC['IA'], ia, 0),
                    (YC['IB'], ib, 0),
                    (YC['IC'], ic, 0),
                ],
            )
            logger.info("故障事件已上送: %s", element_desc)
        except Exception as e:
            logger.warning("故障事件发送失败: %s", e)

    # ================================================================
    # HTTP API
    # ================================================================
    def start_http(self, port=8080):
        self.http_port = port
        handler = self._make_handler()
        self._http_server = HTTPServer(("0.0.0.0", port), handler)
        self._http_thread = threading.Thread(
            target=self._http_server.serve_forever, daemon=True, name="http")
        self._http_thread.start()
        logger.info("Web 界面已启动: http://127.0.0.1:%d", port)

    def _make_handler(self):
        ftu = self
        engine = self.engine

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def _json(self, obj, code=200):
                data = json.dumps(obj, ensure_ascii=False, default=str).encode('utf-8')
                self.send_response(code)
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Content-Length', len(data))
                self.end_headers()
                self.wfile.write(data)

            def _html(self, html):
                data = html.encode('utf-8')
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', len(data))
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                path = urlparse(self.path).path
                if path == '/' or path == '/index.html':
                    html_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                             'trainer_ui.html')
                    try:
                        with open(html_path, 'r', encoding='utf-8') as f:
                            self._html(f.read())
                    except FileNotFoundError:
                        self._html("<h1>trainer_ui.html not found</h1>")
                    return
                if path == '/api/realtime':
                    self._handle_realtime()
                    return
                if path == '/api/status':
                    self._handle_status()
                    return
                self._json({'error': 'not found'}, 404)

            def do_POST(self):
                path = urlparse(self.path).path
                length = int(self.headers.get('Content-Length', 0))
                body = self.rfile.read(length) if length else b'{}'
                try:
                    data = json.loads(body)
                except Exception:
                    data = {}

                if path == '/api/states':
                    ftu.seq.set_states(
                        data.get('states', []),
                        loop_count=data.get('loop_count', 1),
                        start_index=data.get('start_index', 0),
                    )
                    ftu.seq._last_completed_duration = None
                    self._json({'ok': True, 'count': len(data.get('states', []))})
                elif path == '/api/control':
                    cmd = data.get('cmd', '')
                    if cmd == 'start':
                        ftu.seq.start()
                    elif cmd == 'stop':
                        ftu.seq.stop()
                    elif cmd == 'step':
                        ftu.seq.step_next()
                    elif cmd == 'reset':
                        ftu.seq.reset()
                        engine.reset()
                        # 复位保护遥信
                        for ioa in [YX['PROT_TRIP'], YX['SHORT_FAULT'], YX['GROUND_FAULT'],
                                    YX['OC_I_A'], YX['OC_I_B'], YX['OC_I_C'],
                                    YX['OC_II_A'], YX['OC_II_B'], YX['OC_II_C'],
                                    YX['OC_III_A'], YX['OC_III_B'], YX['OC_III_C'],
                                    YX['OC0_I'], YX['OC0_II'],
                                    YX['RECLOSER'], YX['POST_ACCEL'], YX['SMALL_GROUND']]:
                            ftu._yx[ioa] = False
                        # 开关恢复分位
                        ftu._yx[YX['SW_CLOSED']] = False
                        ftu._yx[YX['SW_OPENED']] = True
                        ftu._send_yx_changes()
                    self._json({'ok': True, 'cmd': cmd})
                elif path == '/api/remotelocal':
                    ftu.remote_local = not ftu.remote_local
                    old_val = bool(ftu._yx.get(YX['REMOTE'], False))
                    new_val = ftu.remote_local
                    if old_val != new_val:
                        ftu._yx[YX['REMOTE']] = new_val
                        ftu._yx_changes.append((YX['REMOTE'], new_val, old_val))
                    ftu._send_yx_changes()
                    self._json({'remote': ftu.remote_local})
                elif path == '/api/switch':
                    closed = data.get('closed', True)
                    ftu._yx[YX['SW_CLOSED']] = closed
                    ftu._yx[YX['SW_OPENED']] = not closed
                    ftu._send_yx_changes()
                    self._json({'ok': True, 'closed': closed})
                elif path == '/api/analog':
                    engine.set_analog(
                        ua=data.get('ua', 57.7), ub=data.get('ub', 57.7), uc=data.get('uc', 57.7),
                        ia=data.get('ia', 0), ib=data.get('ib', 0), ic=data.get('ic', 0),
                        u0=data.get('u0', 0), i0=data.get('i0', 0),
                        freq=data.get('freq', 50.0),
                    )
                    ftu._publish_analog(data)
                    self._json({'ok': True})
                elif path == '/api/settings':
                    # 读取/修改定值
                    if 'settings' in data:
                        for item in data['settings']:
                            ioa = int(item['ioa'])
                            val = item['value']
                            if ioa in ftu._yt:
                                dtype = ftu._yt_dtype.get(ioa, 'Float')
                                if dtype == 'Boolean':
                                    ftu._yt[ioa] = bool(val)
                                elif dtype == 'Int':
                                    ftu._yt[ioa] = int(val)
                                else:
                                    ftu._yt[ioa] = float(val)
                        self._json({'ok': True, 'msg': '定值已更新'})
                    else:
                        self._json({'ok': True})
                else:
                    self._json({'error': 'not found'}, 404)

            def _handle_realtime(self):
                seq = ftu.seq
                with seq._lock:
                    cur = seq.current_index
                    elapsed = seq.elapsed_in_state * 1000
                duration = 0
                if 0 <= cur < len(seq.states):
                    duration = seq.states[cur].get('duration', 0)
                remaining = max(0, duration - elapsed)
                self._json({
                    'running': seq.running,
                    'current_index': cur + 1 if cur >= 0 else 0,
                    'elapsed_ms': int(elapsed),
                    'remaining_ms': int(remaining),
                    'duration_ms': duration,
                    'last_completed': seq._last_completed_duration,
                    'total_ms': int(seq.total_elapsed * 1000),
                    'analog': {
                        'ua': round(engine.ua, 2), 'ub': round(engine.ub, 2), 'uc': round(engine.uc, 2),
                        'ia': round(engine.ia, 3), 'ib': round(engine.ib, 3), 'ic': round(engine.ic, 3),
                        'u0': round(engine.u0, 2), 'i0': round(engine.i0, 3),
                        'freq': round(engine.freq, 2),
                    },
                    'yx': {k: bool(ftu._yx.get(v, False)) for k, v in YX.items()},
                    'trip': engine.trip,
                    'reclosed': engine.reclosed,
                    'post_accel': engine.post_accel,
                })

            def _handle_status(self):
                # 返回当前定值（保护相关）
                settings = []
                for key, ioa in SET.items():
                    if ioa in ftu._yt:
                        settings.append({
                            'ioa': ioa, 'key': key,
                            'desc': self._desc(ioa),
                            'value': ftu._yt[ioa],
                            'dtype': ftu._yt_dtype.get(ioa, 'Float'),
                        })
                # 运行参数
                runtime = {}
                for ioa in [32800, 32801, 32826, 32827]:
                    runtime[ioa] = ftu._yt.get(ioa, 0.02)
                self._json({
                    'ok': True,
                    'settings': settings,
                    'runtime': runtime,
                    'yx': {k: bool(ftu._yx.get(v, False)) for k, v in YX.items()},
                })

            def _desc(self, ioa):
                from point_config import IOA_DESC
                d = IOA_DESC.get(ioa, f'IOA=0x{ioa:04X}')
                return d.replace('L01', '').strip()

        return Handler


# ============================================================
# 主入口
# ============================================================
def main():
    ftu = FTUTrainer(host="0.0.0.0", port=2404, ca=1)
    ftu.engine.start()
    ftu.start_http(port=8080)

    # 自动打开浏览器
    threading.Timer(1.0, lambda: webbrowser.open("http://127.0.0.1:8080")).start()

    logger.info("=" * 60)
    logger.info("FTU 培训软件启动完成")
    logger.info("  IEC104 服务: 0.0.0.0:2404")
    logger.info("  Web 测试界面: http://127.0.0.1:8080")
    logger.info("=" * 60)
    try:
        ftu.start()
    except KeyboardInterrupt:
        ftu.stop()


if __name__ == "__main__":
    main()
