#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IEC 60870-5-104 模拟从站（基于2026FTU统一点表）

功能特性：
- 基于点表配置：遥信40点、遥测23点、遥控4点、遥调131点
- 遥测数据不定期波动，以"突发"(COT=3)形式上送
- 遥控联动遥信变位：软压板、开关分/合闸、装置复归
- 变位同时上送 COS(M_SP_NA_1) 和 SOE(M_SP_TB_1带时标)
- 默认遥信：开关分位=合、远方信号=合、短路事故总=合
- 支持总召唤、读命令、遥调(读取/下装/固化)、时钟同步
"""

import socket
import struct
import threading
import time
import random
import logging
import argparse
import sys
import os
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from iec104.types import (
    START_CHAR, APCI_HEADER_LEN, DEFAULT_PORT,
    SEQ_MASK, SEQ_MOD, CP56TIME2A_LEN,
    U_STARTDT_ACT, U_STARTDT_CON, U_STOPDT_ACT, U_STOPDT_CON,
    U_TESTFR_ACT, U_TESTFR_CON,
    TypeID, CauseOfTransmission, QualityFlag,
    CommandState, DoubleCommandState,
)
from iec104.asdu import (
    parse_asdu, build_asdu, InfoObject, ASDU,
    encode_cp56time2a, build_fault_event_asdu,
)
from point_config import YX_POINTS, YC_POINTS, YK_POINTS, YT_POINTS, IOA_DESC

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    datefmt="%Y-%m-%d %H:%M:%S",
)
logger = logging.getLogger("mock_slave")

# ============================================================
# 关键遥信点 IOA 定义
# ============================================================
IOA_YX_REMOTE_SOFT_PRESS = 0x0004   # 遥控软压板
IOA_YX_SWITCH_CLOSED = 0x000B        # 开关合位
IOA_YX_SWITCH_OPENED = 0x000C        # 开关分位
IOA_YX_REMOTE_SIGNAL = 0x000E        # 远方信号
IOA_YX_FAULT_TOTAL = 0x0010          # 短路事故总

# 关键遥控点 IOA
IOA_YK_SOFT_PRESS = 0x6001           # 软压板遥控
IOA_YK_RESET = 0x6002                 # 装置复归
IOA_YK_SWITCH_CTRL = 0x6003           # 开关分/合闸控制
IOA_YK_LOCAL_FA = 0x6004               # 就地FA退出控制

# 故障事件三相电流IOA
IOA_YC_IA = 0x4007                      # A相电流
IOA_YC_IB = 0x4008                      # B相电流
IOA_YC_IC = 0x4009                      # C相电流
FAULT_EVENT_INTERVAL = 20               # 故障事件发送间隔(秒)
FAULT_CURRENT_MIN = 500.0               # 故障电流最小值(A)
FAULT_CURRENT_MAX = 1000.0              # 故障电流最大值(A)

# 参数元素结构常量(用于构建参数响应报文)
PARAM_TAG_SIZE = 1       # Tag类型标识
PARAM_IOA_SIZE = 3       # 信息体地址
PARAM_LEN_SIZE = 1       # 长度字段
PARAM_FEATURE_SIZE = 1   # 特征标识(仅第一个参数有)

# IEC104协议常量
MAX_ASDU_SIZE = 200      # 单帧ASDU最大字节数
FRAME_DELAY = 0.02       # 分帧发送间隔(秒)
SHORT_DELAY = 0.05       # 短延迟(秒)


class MockSlave:
    """模拟从站（基于2026FTU点表）"""

    def __init__(self, host: str = "0.0.0.0", port: int = DEFAULT_PORT, ca: int = 1):
        self.host = host
        self.port = port
        self.ca = ca
        self._server_sock = None
        self._running = False

        # 从点表加载数据
        self._yx = {p['ioa']: p['value'] for p in YX_POINTS}
        self._yc = {p['ioa']: p['value'] for p in YC_POINTS}
        self._yk = {p['ioa']: p['value'] for p in YK_POINTS}
        self._yt = {p['ioa']: p['value'] for p in YT_POINTS}
        self._yt_dtype = {p['ioa']: p['dtype'] for p in YT_POINTS}
        self._pending_params = {}  # 写参数暂存(预置→固化)
        self._current_section = 1   # 当前定值区号
        self._pending_select = {}  # 遥控选择暂存: {ioa: state}

        # 遥信默认值已在 point_config.py 中配置

        # 当前活动连接（用于遥测波动线程发送）
        self._active_conn = None
        self._conn_lock = threading.Lock()

        # 遥测波动线程
        self._yc_fluct_thread = None
        self._yc_fluct_running = False

        # 故障事件线程
        self._fault_event_thread = None
        self._fault_event_running = False

        # 序号
        self._vs = 0
        self._vr = 0

        logger.info("点表加载完成: 遥信=%d, 遥测=%d, 遥控=%d, 遥调=%d",
                    len(self._yx), len(self._yc), len(self._yk), len(self._yt))
        logger.info("遥信默认值已从 point_config.py 加载")

    # ================================================================
    # 连接管理
    # ================================================================

    def start(self):
        self._running = True
        self._server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server_sock.bind((self.host, self.port))
        self._server_sock.listen(1)
        logger.info("模拟从站已启动，监听 %s:%d", self.host, self.port)
        try:
            while self._running:
                try:
                    conn, addr = self._server_sock.accept()
                    logger.info("主站连接来自 %s:%d", addr[0], addr[1])
                    threading.Thread(target=self._handle_client, args=(conn,), daemon=True).start()
                except Exception as e:
                    if self._running:
                        logger.error("接受连接异常: %s", e)
        except KeyboardInterrupt:
            pass
        finally:
            self.stop()

    def stop(self):
        self._running = False
        self._stop_yc_fluctuation()
        self._stop_fault_event()
        if self._server_sock:
            self._server_sock.close()
        logger.info("模拟从站已停止")

    def _handle_client(self, conn: socket.socket):
        self._vs = 0
        self._vr = 0
        with self._conn_lock:
            self._active_conn = conn
        self._start_yc_fluctuation()
        self._start_fault_event()

        buffer = b""
        try:
            while self._running:
                data = conn.recv(4096)
                if not data:
                    break
                buffer += data
                while len(buffer) >= APCI_HEADER_LEN:
                    if buffer[0] != START_CHAR:
                        idx = buffer.find(START_CHAR)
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
            self._stop_yc_fluctuation()
            self._stop_fault_event()
            conn.close()
            logger.info("连接已关闭")

    # ================================================================
    # 需求1：遥测不定期波动
    # ================================================================

    def _start_yc_fluctuation(self):
        if self._yc_fluct_running:
            return
        self._yc_fluct_running = True
        self._yc_fluct_thread = threading.Thread(
            target=self._yc_fluctuation_loop, daemon=True, name="yc-fluctuation"
        )
        self._yc_fluct_thread.start()
        logger.info("遥测波动线程已启动")

    def _stop_yc_fluctuation(self):
        self._yc_fluct_running = False
        if self._yc_fluct_thread and self._yc_fluct_thread.is_alive():
            self._yc_fluct_thread.join(timeout=2)
        self._yc_fluct_thread = None

    def _yc_fluctuation_loop(self):
        yc_ioas = list(self._yc.keys())
        while self._yc_fluct_running:
            try:
                time.sleep(20)  # 遥测突发间隔20秒
                if not self._yc_fluct_running:
                    break

                num_points = random.randint(1, min(3, len(yc_ioas)))
                selected = random.sample(yc_ioas, num_points)

                changed = []
                for ioa in selected:
                    old_val = self._yc[ioa]
                    if old_val == 0:
                        new_val = random.uniform(-0.5, 0.5)
                    else:
                        fluct_pct = random.uniform(-0.15, 0.15)
                        new_val = old_val * (1 + fluct_pct)
                    new_val = max(0, new_val)
                    new_val = round(new_val, 2)
                    if abs(new_val - old_val) > 0.01:
                        self._yc[ioa] = new_val
                        changed.append((ioa, old_val, new_val))

                if changed:
                    objs = [InfoObject(ioa=ioa, value=new_val, quality=0)
                            for ioa, _, new_val in changed]
                    with self._conn_lock:
                        conn = self._active_conn
                    if conn:
                        self._send_asdu(conn, TypeID.M_ME_NC_1,
                                        CauseOfTransmission.SPONTANEOUS, objs)
                        for ioa, old_val, new_val in changed:
                            desc = IOA_DESC.get(ioa, "未知")
                            logger.info("遥测波动(突发): IOA=0x%04x (%s) %.2f -> %.2f",
                                        ioa, desc, old_val, new_val)
            except Exception as e:
                logger.exception("遥测波动异常: %s", e)

    # ================================================================
    # 第二阶段：故障事件（类型0x2A）
    # ================================================================

    def _start_fault_event(self):
        if self._fault_event_running:
            return
        self._fault_event_running = True
        self._fault_event_thread = threading.Thread(
            target=self._fault_event_loop, daemon=True, name="fault-event"
        )
        self._fault_event_thread.start()
        logger.info("故障事件线程已启动(间隔%d秒)", FAULT_EVENT_INTERVAL)

    def _stop_fault_event(self):
        self._fault_event_running = False
        if self._fault_event_thread and self._fault_event_thread.is_alive():
            self._fault_event_thread.join(timeout=2)
        self._fault_event_thread = None

    def _fault_event_loop(self):
        """故障事件线程：每隔5秒发送一个类型42(M_FT_NA_1)故障值信息报文。
        报文为复合格式，包含：短路事故总遥信 + 故障时刻时标 + 三相电流故障值。
        不再单独发送COS/SOE报文。"""
        while self._fault_event_running:
            try:
                time.sleep(FAULT_EVENT_INTERVAL)
                if not self._fault_event_running:
                    break
                with self._conn_lock:
                    conn = self._active_conn
                if conn is None:
                    continue

                # 生成三相故障电流(500~1000A)
                ia = random.uniform(FAULT_CURRENT_MIN, FAULT_CURRENT_MAX)
                ib = random.uniform(FAULT_CURRENT_MIN, FAULT_CURRENT_MAX)
                ic = random.uniform(FAULT_CURRENT_MIN, FAULT_CURRENT_MAX)

                # 发送一个类型42故障值信息报文(复合格式)
                # 包含：遥信类型=1(单点), 故障遥信点=短路事故总, 遥信值=合,
                #       故障时刻时标, 三相电流故障值
                self._send_fault_event(
                    conn,
                    yx_type=1,                           # 单点信息 M_SP_NA_1
                    fault_yx_ioa=IOA_YX_FAULT_TOTAL,    # 短路事故总IOA(3字节)
                    yx_value=1,                          # 合
                    yx_quality=0,                        # 有效
                    fault_time=datetime.now(),
                    yc_type=13,                          # M_ME_NC_1 短浮点测量值
                    yc_objects=[                          # A/B/C相电流(带IOA和品质)
                        (IOA_YC_IA, ia, 0),
                        (IOA_YC_IB, ib, 0),
                        (IOA_YC_IC, ic, 0),
                    ],
                )
                logger.info("故障事件(类型42): Ia=%.1fA, Ib=%.1fA, Ic=%.1fA, 短路事故总=合",
                            ia, ib, ic)

            except Exception as e:
                logger.exception("故障事件异常: %s", e)

    # ================================================================
    # APDU / ASDU 处理
    # ================================================================

    def _handle_apdu(self, conn: socket.socket, apdu: bytes):
        control = struct.unpack_from("<I", apdu, 2)[0]
        if (control & 0x01) == 0:
            send_seq = (control >> 1) & SEQ_MASK
            self._vr = (send_seq + 1) % SEQ_MOD
            asdu_bytes = apdu[APCI_HEADER_LEN:]
            if asdu_bytes:
                self._handle_asdu(conn, asdu_bytes)
            self._send_s_frame(conn)
        elif (control & 0x03) == 0x01:
            pass
        else:
            func = control & 0xFF
            if func & U_STARTDT_ACT:
                logger.info("收到 STARTDT 激活，回复确认")
                self._send_u_frame(conn, U_STARTDT_CON)
                self._send_initialization_end(conn)
            elif func & U_STOPDT_ACT:
                logger.info("收到 STOPDT 激活，回复确认")
                self._send_u_frame(conn, U_STOPDT_CON)
            elif func & U_TESTFR_ACT:
                self._send_u_frame(conn, U_TESTFR_CON)

    def _send_initialization_end(self, conn: socket.socket):
        coi = 1
        self._send_asdu(conn, TypeID.M_EI_NA_1, CauseOfTransmission.INITIALIZED,
                        [InfoObject(ioa=0, value=coi)])
        logger.info("已发送初始化结束 (M_EI_NA_1, COI=%d)", coi)

    def _handle_asdu(self, conn: socket.socket, asdu_bytes: bytes):
        asdu = parse_asdu(asdu_bytes)
        if asdu is None:
            return
        tid = asdu.type_id if isinstance(asdu.type_id, TypeID) else None
        logger.info("收到 ASDU: type=%s, cot=%s, ca=%d, objs=%d",
                    tid.name if tid else tid, asdu.cot, asdu.ca, len(asdu.objects))
        if tid == TypeID.C_IC_NA_1:
            self._handle_interrogation(conn, asdu)
        elif tid == TypeID.C_RD_NA_1:
            self._handle_read(conn, asdu)
        elif tid in (TypeID.C_SC_NA_1, TypeID.C_DC_NA_1):
            self._handle_command(conn, asdu)
        elif tid in (TypeID.C_SE_NA_1, TypeID.C_SE_NB_1, TypeID.C_SE_NC_1):
            self._handle_setpoint(conn, asdu)
        elif tid == TypeID.P_AC_NA_1:
            self._handle_param_activation(conn, asdu)
        elif tid == TypeID.C_CS_NA_1:
            self._handle_clock_sync(conn, asdu)
        elif tid == TypeID.C_PS_NA_1:
            self._handle_switch_section(conn, asdu)
        elif tid == TypeID.C_RD_SECTION_NA_1:
            self._handle_read_section(conn, asdu)
        elif tid == TypeID.C_RD_PARAM_NA_1:
            self._handle_read_param(conn, asdu)
        elif tid == TypeID.C_WR_PARAM_NA_1:
            self._handle_write_param(conn, asdu)

    # ================================================================
    # 总召唤 / 读命令
    # ================================================================

    def _handle_interrogation(self, conn: socket.socket, asdu: ASDU):
        self._send_asdu(conn, TypeID.C_IC_NA_1, CauseOfTransmission.ACTIVATION_CON,
                        [InfoObject(ioa=0, value=20)])
        time.sleep(SHORT_DELAY)
        yx_ioas = sorted(self._yx.keys())
        for i in range(0, len(yx_ioas), 10):
            batch = yx_ioas[i:i+10]
            objs = [InfoObject(ioa=ioa, value=self._yx[ioa], quality=0) for ioa in batch]
            self._send_asdu(conn, TypeID.M_SP_NA_1, CauseOfTransmission.INTERROGATED_BY_STATION, objs)
            time.sleep(FRAME_DELAY)
        yc_ioas = sorted(self._yc.keys())
        for i in range(0, len(yc_ioas), 10):
            batch = yc_ioas[i:i+10]
            objs = [InfoObject(ioa=ioa, value=self._yc[ioa], quality=0) for ioa in batch]
            self._send_asdu(conn, TypeID.M_ME_NC_1, CauseOfTransmission.INTERROGATED_BY_STATION, objs)
            time.sleep(FRAME_DELAY)
        self._send_asdu(conn, TypeID.C_IC_NA_1, CauseOfTransmission.ACTIVATION_TERMINATION,
                        [InfoObject(ioa=0, value=20)])
        logger.info("总召唤完成: 遥信=%d点, 遥测=%d点", len(self._yx), len(self._yc))

    def _handle_read(self, conn: socket.socket, asdu: ASDU):
        for obj in asdu.objects:
            ioa = obj.ioa
            desc = IOA_DESC.get(ioa, "未知")
            if ioa in self._yx:
                self._send_asdu(conn, TypeID.M_SP_NA_1, CauseOfTransmission.REQUEST,
                                [InfoObject(ioa=ioa, value=self._yx[ioa], quality=0)])
                logger.info("读命令: IOA=0x%04x (%s) 遥信=%s", ioa, desc, self._yx[ioa])
            elif ioa in self._yc:
                self._send_asdu(conn, TypeID.M_ME_NC_1, CauseOfTransmission.REQUEST,
                                [InfoObject(ioa=ioa, value=self._yc[ioa], quality=0)])
                logger.info("读命令: IOA=0x%04x (%s) 遥测=%.2f", ioa, desc, self._yc[ioa])
            elif ioa in self._yk:
                self._send_asdu(conn, TypeID.M_SP_NA_1, CauseOfTransmission.REQUEST,
                                [InfoObject(ioa=ioa, value=self._yk[ioa], quality=0)])
            elif ioa in self._yt:
                dtype = self._yt_dtype[ioa]
                val = self._yt[ioa]
                if dtype == 'Float':
                    self._send_asdu(conn, TypeID.M_ME_NC_1, CauseOfTransmission.REQUEST,
                                    [InfoObject(ioa=ioa, value=float(val), quality=0)])
                elif dtype == 'Int':
                    self._send_asdu(conn, TypeID.M_ME_NB_1, CauseOfTransmission.REQUEST,
                                    [InfoObject(ioa=ioa, value=float(val), quality=0)])
                elif dtype == 'Boolean':
                    self._send_asdu(conn, TypeID.M_SP_NA_1, CauseOfTransmission.REQUEST,
                                    [InfoObject(ioa=ioa, value=bool(val), quality=0)])
                else:
                    logger.warning("读命令: IOA=0x%04x (%s) String类型不支持", ioa, desc)
                    continue
                logger.info("读命令: IOA=0x%04x (%s) 遥调(%s)=%s", ioa, desc, dtype, val)
            else:
                logger.warning("读命令: 未知 IOA=0x%04x", ioa)

    # ================================================================
    # 遥控（含联动遥信变位 + COS/SOE）
    # ================================================================

    def _handle_command(self, conn: socket.socket, asdu: ASDU):
        tid = asdu.type_id
        req_cot = asdu.cot if isinstance(asdu.cot, CauseOfTransmission) else CauseOfTransmission(asdu.cot)
        # 根据请求COT决定回复COT: 激活→激活确认, 停止激活→停止激活确认
        if req_cot == CauseOfTransmission.DEACTIVATION:
            resp_cot = CauseOfTransmission.DEACTIVATION_CON
        else:
            resp_cot = CauseOfTransmission.ACTIVATION_CON
        for obj in asdu.objects:
            ioa = obj.ioa
            desc = IOA_DESC.get(ioa, "未知")
            if tid == TypeID.C_SC_NA_1:
                is_select = bool(obj.quality & 0x40)
                state = obj.value
            else:
                is_select = bool(obj.quality & 0x20)
                state = obj.value

            if ioa not in self._yk:
                logger.warning("遥控: 未知遥控点 IOA=0x%04x, 返回否定确认", ioa)
                self._send_asdu(conn, tid, CauseOfTransmission.ACTIVATION_CON,
                                [InfoObject(ioa=ioa, value=state, quality=obj.quality)], negative=True)
                continue

            if is_select:
                # 选择命令：如果已有相同IOA的pending选择，视为撤销
                if ioa in self._pending_select:
                    old_state = self._pending_select.pop(ioa)
                    logger.info("遥控撤销: IOA=0x%04x (%s) 清除选择(state=%s)", ioa, desc, old_state)
                else:
                    self._pending_select[ioa] = state
                    logger.info("遥控选择: IOA=0x%04x (%s) state=%s", ioa, desc, state)
                self._send_asdu(conn, tid, resp_cot,
                                [InfoObject(ioa=ioa, value=state, quality=obj.quality)])
            else:
                # 执行命令：检查是否有匹配的pending选择
                if ioa not in self._pending_select:
                    logger.warning("遥控执行: IOA=0x%04x (%s) 无选择记录, 返回否定确认(步骤不匹配)", ioa, desc)
                    self._send_asdu(conn, tid, CauseOfTransmission.ACTIVATION_CON,
                                    [InfoObject(ioa=ioa, value=state, quality=obj.quality)], negative=True)
                    continue
                pending_state = self._pending_select.pop(ioa)
                if pending_state != state:
                    logger.warning("遥控执行: IOA=0x%04x (%s) 选择状态(%s)与执行状态(%s)不匹配",
                                   ioa, desc, pending_state, state)
                self._send_asdu(conn, tid, resp_cot,
                                [InfoObject(ioa=ioa, value=state, quality=obj.quality)])

                if tid == TypeID.C_SC_NA_1:
                    self._yk[ioa] = bool(state)
                else:
                    self._yk[ioa] = (state == DoubleCommandState.ON)

                logger.info("遥控执行: IOA=0x%04x (%s) -> %s", ioa, desc, self._yk[ioa])
                self._handle_remote_interlock(conn, ioa, bool(state))

                time.sleep(SHORT_DELAY)
                self._send_asdu(conn, tid, CauseOfTransmission.ACTIVATION_TERMINATION,
                                [InfoObject(ioa=ioa, value=state, quality=obj.quality)])

    def _handle_remote_interlock(self, conn: socket.socket, yk_ioa: int, state: bool):
        """遥控联动遥信变位，同时上送COS和SOE"""
        changes = []

        if yk_ioa == IOA_YK_SOFT_PRESS:
            # 需求2：软压板遥控 → 遥控软压板遥信变位
            yx_ioa = IOA_YX_REMOTE_SOFT_PRESS
            old = self._yx.get(yx_ioa, False)
            new = state
            if old != new:
                self._yx[yx_ioa] = new
                changes.append((yx_ioa, new, old))
                logger.info("联动变位: 遥控软压板 IOA=0x%04x %s->%s", yx_ioa, old, new)

        elif yk_ioa == IOA_YK_SWITCH_CTRL:
            # 需求3：开关分/合闸控制 → 合位/分位联动
            closed_ioa = IOA_YX_SWITCH_CLOSED
            opened_ioa = IOA_YX_SWITCH_OPENED
            new_closed = state
            new_opened = not state

            old_closed = self._yx.get(closed_ioa, False)
            if old_closed != new_closed:
                self._yx[closed_ioa] = new_closed
                changes.append((closed_ioa, new_closed, old_closed))
                logger.info("联动变位: 开关合位 IOA=0x%04x %s->%s", closed_ioa, old_closed, new_closed)

            old_opened = self._yx.get(opened_ioa, False)
            if old_opened != new_opened:
                self._yx[opened_ioa] = new_opened
                changes.append((opened_ioa, new_opened, old_opened))
                logger.info("联动变位: 开关分位 IOA=0x%04x %s->%s", opened_ioa, old_opened, new_opened)

        elif yk_ioa == IOA_YK_RESET:
            # 需求4：装置复归 → 短路事故总变分
            if state:
                fault_ioa = IOA_YX_FAULT_TOTAL
                old = self._yx.get(fault_ioa, False)
                new = False
                if old != new:
                    self._yx[fault_ioa] = new
                    changes.append((fault_ioa, new, old))
                    logger.info("联动变位: 短路事故总 IOA=0x%04x %s->%s (装置复归)", fault_ioa, old, new)

        if changes:
            now = datetime.now()
            # COS: M_SP_NA_1 (type=1), COT=3(突发), 不带时标
            cos_objs = [InfoObject(ioa=ioa, value=new_val, quality=0)
                        for ioa, new_val, _ in changes]
            self._send_asdu(conn, TypeID.M_SP_NA_1, CauseOfTransmission.SPONTANEOUS, cos_objs)
            logger.info("上送 COS: %d个点变位", len(changes))

            time.sleep(FRAME_DELAY)

            # SOE: M_SP_TB_1 (type=30), COT=3(突发), 带CP56Time2a时标
            soe_objs = [InfoObject(ioa=ioa, value=new_val, quality=0, timestamp=now)
                         for ioa, new_val, _ in changes]
            self._send_asdu(conn, TypeID.M_SP_TB_1, CauseOfTransmission.SPONTANEOUS, soe_objs)
            logger.info("上送 SOE: %d个点变位, 时标=%s", len(changes), now.strftime("%H:%M:%S.%f")[:-3])

    # ================================================================
    # 遥调 / 参数激活 / 时钟同步
    # ================================================================

    def _handle_setpoint(self, conn: socket.socket, asdu: ASDU):
        tid = asdu.type_id
        for obj in asdu.objects:
            ioa = obj.ioa
            desc = IOA_DESC.get(ioa, "未知")
            value = obj.value
            qos = obj.quality
            is_select = bool(qos & 0x80)
            if ioa not in self._yt:
                logger.warning("遥调: 未知遥调点 IOA=0x%04x, 返回否定确认", ioa)
                self._send_asdu(conn, tid, CauseOfTransmission.ACTIVATION_CON,
                                [InfoObject(ioa=ioa, value=value, quality=qos)], negative=True)
                continue
            dtype = self._yt_dtype[ioa]
            if dtype == 'String':
                logger.warning("遥调: IOA=0x%04x (%s) String类型不支持设值", ioa, desc)
                self._send_asdu(conn, tid, CauseOfTransmission.ACTIVATION_CON,
                                [InfoObject(ioa=ioa, value=value, quality=qos)], negative=True)
                continue
            type_ok = ((dtype == 'Float' and tid == TypeID.C_SE_NC_1) or
                       (dtype == 'Int' and tid == TypeID.C_SE_NB_1) or
                       (dtype == 'Boolean' and tid == TypeID.C_SE_NA_1))
            if not type_ok:
                logger.warning("遥调: IOA=0x%04x (%s) 类型不匹配(点表=%s, 命令=%s)", ioa, desc, dtype, tid.name)
                self._send_asdu(conn, tid, CauseOfTransmission.ACTIVATION_CON,
                                [InfoObject(ioa=ioa, value=value, quality=qos)], negative=True)
                continue
            self._send_asdu(conn, tid, CauseOfTransmission.ACTIVATION_CON,
                            [InfoObject(ioa=ioa, value=value, quality=qos)])
            if not is_select:
                if dtype == 'Boolean':
                    self._yt[ioa] = abs(float(value)) > 0.5 if isinstance(value, (int, float)) else bool(value)
                elif dtype == 'Int':
                    self._yt[ioa] = int(round(float(value)))
                else:
                    self._yt[ioa] = float(value)
                logger.info("遥调下装: IOA=0x%04x (%s) [%s] -> %s", ioa, desc, dtype, self._yt[ioa])
                time.sleep(SHORT_DELAY)
                self._send_asdu(conn, tid, CauseOfTransmission.ACTIVATION_TERMINATION,
                                [InfoObject(ioa=ioa, value=value, quality=qos)])
            else:
                logger.info("遥调选择: IOA=0x%04x (%s) [%s] value=%s", ioa, desc, dtype, value)

    def _handle_param_activation(self, conn: socket.socket, asdu: ASDU):
        for obj in asdu.objects:
            ioa = obj.ioa
            qual = obj.value
            desc = IOA_DESC.get(ioa, "全部" if ioa == 0 else "未知")
            logger.info("参数激活(固化): IOA=0x%04x (%s), qual=%s", ioa, desc, qual)
            self._send_asdu(conn, TypeID.P_AC_NA_1, CauseOfTransmission.ACTIVATION_CON,
                            [InfoObject(ioa=ioa, value=qual)])
            time.sleep(SHORT_DELAY)
            self._send_asdu(conn, TypeID.P_AC_NA_1, CauseOfTransmission.ACTIVATION_TERMINATION,
                            [InfoObject(ioa=ioa, value=qual)])

    def _handle_clock_sync(self, conn: socket.socket, asdu: ASDU):
        sync_time = datetime.now()
        if asdu.objects and asdu.objects[0].timestamp is not None:
            sync_time = asdu.objects[0].timestamp
        self._send_asdu(conn, TypeID.C_CS_NA_1, CauseOfTransmission.ACTIVATION_CON,
                        [InfoObject(ioa=0, timestamp=sync_time)])
        logger.info("时钟同步确认已发送, 时间=%s", sync_time.strftime("%Y-%m-%d %H:%M:%S"))

    # ================================================================
    # 读定值区号 / 读参数和定值（南瑞扩展 type=201/202）
    # ================================================================

    def _handle_switch_section(self, conn: socket.socket, asdu: ASDU):
        """切换定值区命令 (C_PS_NA_1, type=200)

        请求格式: TI(1)+VSQ(1)+COT(2)+CA(2)+IOA(3)+目标区号(1)
        响应: COT=7激活确认, 回显目标区号
        """
        # 从ASDU中提取目标区号
        target_section = 1
        if asdu.objects:
            target_section = getattr(asdu.objects[0], 'value', 1) or 1
        # 更新当前定值区
        old_section = self._current_section
        self._current_section = target_section
        # 构建响应: TI(1)+VSQ(1)+COT(2)+CA(2)+IOA(3)+区号(1)
        asdu_bytes = struct.pack("<BBHH", 0xC8, 0x01, 7, self.ca & 0xFFFF)
        asdu_bytes += struct.pack("<I", 0)[:3]  # IOA=0
        asdu_bytes += bytes([target_section & 0xFF])
        control = self._build_control()
        self._send_raw(conn, self._build_apdu(control, asdu_bytes))
        logger.info("切换定值区: %d -> %d, 已回复激活确认", old_section, target_section)

    def _handle_read_section(self, conn: socket.socket, asdu: ASDU):
        """读定值区号 (C_RR_NA_1, type=201)

        国标格式: 头6 + IOA3 + 当前区号SN1(2) + 最小区号SN2(2) + 最大区号SN3(2)
        """
        sn1 = self._current_section  # 当前定值区号
        sn2 = 1   # 支持的最小区号
        sn3 = 8   # 支持的最大区号
        # 手动构建ASDU: TI(1)+VSQ(1)+COT(2)+CA(2)+IOA(3)+SN1(2)+SN2(2)+SN3(2)
        asdu_bytes = struct.pack("<BBHH", 0xC9, 0x01, 7, self.ca & 0xFFFF)
        asdu_bytes += struct.pack("<I", 0)[:3]  # IOA=0
        asdu_bytes += struct.pack("<HHH", sn1, sn2, sn3)
        control = self._build_control()
        self._send_raw(conn, self._build_apdu(control, asdu_bytes))
        logger.info("读定值区号响应: 当前=%d, 最小=%d, 最大=%d (ASDU=%d字节)", sn1, sn2, sn3, len(asdu_bytes))

    def _build_param_elem(self, ioa: int, dtype: str, val, has_more: int, first: bool = False) -> bytes:
        """构建单个参数元素

        真实FTU格式: 只有每帧第一个参数有特征标识, 后续参数没有!
        first=True:  特征标识(1) + IOA(3) + Tag(1) + 长度(1) + 值(N)
        first=False: IOA(3) + Tag(1) + 长度(1) + 值(N)
        特征标识: 0x01=有后续帧, 0x00=无后续(最后一帧)
        Tag: 0x04=字符串(UTF-8以0结尾), 0x2D=无符号16位整型
        """
        ioa_bytes = struct.pack("<I", ioa & 0xFFFFFF)[:3]
        if dtype == 'Float':
            tag = 0x26; val_bytes = struct.pack("<f", float(val))
        elif dtype == 'Int':
            tag = 0x2D; v = int(val) & 0xFFFF; val_bytes = struct.pack("<H", v)
        elif dtype == 'UInt8':
            tag = 0x20; val_bytes = bytes([int(val) & 0xFF])
        elif dtype == 'UInt32':
            tag = 0x23; val_bytes = struct.pack("<I", int(val) & 0xFFFFFFFF)
        elif dtype == 'Boolean':
            tag = 0x01; val_bytes = bytes([1 if bool(val) else 0])
        else:
            tag = 0x04
            try:
                val_bytes = str(val).encode('utf-8') + b'\x00'
            except (UnicodeEncodeError, LookupError):
                val_bytes = str(val).encode('gbk') + b'\x00'
        if len(val_bytes) > 255:
            val_bytes = val_bytes[:254] + b'\x00'
        elem = ioa_bytes + bytes([tag, len(val_bytes)]) + val_bytes
        if first:
            elem = bytes([has_more & 0xFF]) + elem
        return elem

    def _handle_read_param(self, conn: socket.socket, asdu: ASDU):
        """读参数和定值 (C_RS_NA_1, type=202)

        真实FTU格式: 分帧传输, 每帧COT=7, 特征标识表示是否有后续
        格式: 头6 + 区号2 + N×(特征标识1 + IOA3 + Tag1 + 长度1 + 值N)
        """
        section = getattr(asdu, 'section', 1)
        requested_ioas = [obj.ioa for obj in asdu.objects]
        if not requested_ioas:
            # VSQ=0: 读全部参数, 按IOA排序返回所有遥调点
            requested_ioas = sorted(self._yt.keys())
            logger.info("读全部参数: 区号=%d, 共%d个点", section, len(requested_ioas))
        else:
            logger.info("读参数请求: 区号=%d, 请求%d个点", section, len(requested_ioas))

        # 构建所有参数元素, 然后分帧 (每帧ASDU不超过200字节)
        # 使用模块级MAX_ASDU_SIZE
        frames = []
        current_ioas = []
        current_size = 8  # 头6 + 区号2

        for ioa in requested_ioas:
            dtype = self._yt_dtype.get(ioa, 'String')
            val = self._yt.get(ioa, '')
            # 先估算元素大小
            if dtype == 'Float':
                elem_size = PARAM_TAG_SIZE + PARAM_IOA_SIZE + PARAM_LEN_SIZE + 4
            elif dtype in ('Int', 'Boolean'):
                elem_size = PARAM_TAG_SIZE + PARAM_IOA_SIZE + PARAM_LEN_SIZE + 2
            else:
                try:
                    s = len(str(val).encode('utf-8')) + 1
                except:
                    s = len(str(val).encode('gbk')) + 1
                elem_size = PARAM_TAG_SIZE + PARAM_IOA_SIZE + PARAM_LEN_SIZE + min(s, 255)

            if current_size + elem_size > MAX_ASDU_SIZE and current_ioas:
                frames.append(current_ioas)
                current_ioas = []
                current_size = 8
            current_ioas.append(ioa)
            current_size += elem_size

        if current_ioas:
            frames.append(current_ioas)

        total = len(requested_ioas)
        sent = 0
        for fi, frame_ioas in enumerate(frames):
            has_more = 0x01 if fi < len(frames) - 1 else 0x00
            vsq = len(frame_ioas) & 0x7F
            header = struct.pack("<BBHH", 0xCA, vsq, 7, self.ca & 0xFFFF)
            body = struct.pack("<H", section & 0xFFFF)
            for pi, ioa in enumerate(frame_ioas):
                dtype = self._yt_dtype.get(ioa, 'String')
                val = self._yt.get(ioa, '')
                body += self._build_param_elem(ioa, dtype, val, has_more, first=(pi == 0))
            asdu_bytes = header + body
            control = self._build_control()
            self._send_raw(conn, self._build_apdu(control, asdu_bytes))
            sent += len(frame_ioas)
            logger.info("读参数帧%d/%d: %d个参数 (ASDU=%d字节, has_more=%d)",
                       fi+1, len(frames), len(frame_ioas), len(asdu_bytes), has_more)
            if fi < len(frames) - 1:
                time.sleep(FRAME_DELAY)

        logger.info("读参数完成: 区号=%d, 共%d个点, %d帧", section, total, len(frames))

    def _handle_write_param(self, conn: socket.socket, asdu: ASDU):
        """写参数和定值 (C_WR_PARAM_NA_1, type=203)

        南瑞两步流程:
        1. 预置: 特征标识=0x80, 带参数值, 暂存不生效
        2. 固化: 特征标识=0x00, VSQ=0(无参数), 将暂存值写入生效
        响应: COT=7激活确认(预置/固化) 或 COT=9停止激活确认(取消预置)
        """
        req_cot = asdu.cot if isinstance(asdu.cot, CauseOfTransmission) else CauseOfTransmission(asdu.cot)
        resp_cot = CauseOfTransmission.DEACTIVATION_CON if req_cot == CauseOfTransmission.DEACTIVATION else CauseOfTransmission.ACTIVATION_CON
        section = getattr(asdu, 'section', 1)
        param_flag = getattr(asdu, 'param_flag', 0x00)
        num_objs = len(asdu.objects)

        if num_objs > 0:
            # 预置命令: 带参数值, 暂存到 _pending_params
            written = []
            for obj in asdu.objects:
                ioa = obj.ioa
                value = getattr(obj, 'value', None)
                tag = getattr(obj, 'param_tag', 0x04)
                if value is not None:
                    self._pending_params[ioa] = (value, tag)
                written.append((ioa, value))
                logger.info("写参数预置: IOA=0x%04x, 值=%s", ioa, value)

            # 构建预置确认响应 (特征标识=0x80, 回显参数值)
            # 使用模块级MAX_ASDU_SIZE
            frames = []
            current_ioas = []
            current_size = 8
            for ioa, _ in written:
                dtype = self._yt_dtype.get(ioa, 'String')
                val = self._pending_params.get(ioa, ('', 0x04))[0]
                if dtype == 'Float':
                    elem_size = PARAM_TAG_SIZE + PARAM_IOA_SIZE + PARAM_LEN_SIZE + 4
                elif dtype == 'Int':
                    elem_size = PARAM_TAG_SIZE + PARAM_IOA_SIZE + PARAM_LEN_SIZE + 2
                elif dtype == 'Boolean':
                    elem_size = PARAM_TAG_SIZE + PARAM_IOA_SIZE + PARAM_LEN_SIZE + 1
                else:
                    try:
                        s = len(str(val).encode('utf-8')) + 1
                    except:
                        s = len(str(val).encode('gbk')) + 1
                    elem_size = PARAM_TAG_SIZE + PARAM_IOA_SIZE + PARAM_LEN_SIZE + min(s, 255)
                if current_size + elem_size > MAX_ASDU_SIZE and current_ioas:
                    frames.append(current_ioas)
                    current_ioas = []
                    current_size = 8
                current_ioas.append(ioa)
                current_size += elem_size
            if current_ioas:
                frames.append(current_ioas)

            for fi, frame_ioas in enumerate(frames):
                has_more = 0x80 if fi < len(frames) - 1 else param_flag
                vsq = len(frame_ioas) & 0x7F
                header = struct.pack("<BBHH", 0xCB, vsq, resp_cot, self.ca & 0xFFFF)
                body = struct.pack("<H", section & 0xFFFF)
                for pi, ioa in enumerate(frame_ioas):
                    dtype = self._yt_dtype.get(ioa, 'String')
                    val = self._pending_params.get(ioa, ('', 0x04))[0]
                    body += self._build_param_elem(ioa, dtype, val, has_more, first=(pi == 0))
                asdu_bytes = header + body
                control = self._build_control()
                self._send_raw(conn, self._build_apdu(control, asdu_bytes))
                if fi < len(frames) - 1:
                    time.sleep(FRAME_DELAY)
            logger.info("写参数预置确认: 区号=%d, 共%d个点", section, len(written))
        else:
            # 固化命令: VSQ=0, 无参数, 将暂存值写入self._yt
            count = 0
            for ioa, (value, tag) in self._pending_params.items():
                self._yt[ioa] = value
                if tag == 0x04:
                    self._yt_dtype[ioa] = 'String'
                elif tag == 0x2D:
                    self._yt_dtype[ioa] = 'Int'
                elif tag == 0x26:
                    self._yt_dtype[ioa] = 'Float'
                count += 1
                logger.info("写参数固化: IOA=0x%04x, 值=%s", ioa, value)
            self._pending_params.clear()

            # 构建固化/取消确认响应 (VSQ=0, 特征标识回显请求的param_flag)
            header = struct.pack("<BBHH", 0xCB, 0, resp_cot, self.ca & 0xFFFF)
            body = struct.pack("<H", section & 0xFFFF) + bytes([param_flag & 0xFF])
            asdu_bytes = header + body
            control = self._build_control()
            self._send_raw(conn, self._build_apdu(control, asdu_bytes))
            logger.info("写参数固化确认: 区号=%d, 生效%d个点", section, count)

    # ================================================================
    # 发送辅助
    # ================================================================

    def _build_control(self) -> int:
        """构建I帧控制域并递增发送序号"""
        control = ((self._vs & SEQ_MASK) << 1) | ((self._vr & SEQ_MASK) << 17)
        self._vs = (self._vs + 1) % SEQ_MOD
        return control

    def _send_raw(self, conn: socket.socket, data: bytes):
        try:
            conn.sendall(data)
        except Exception as e:
            logger.error("发送失败: %s", e)

    def _build_apdu(self, control: int, asdu: bytes = b"") -> bytes:
        body = struct.pack("<I", control) + asdu
        return bytes([START_CHAR, len(body)]) + body

    def _send_u_frame(self, conn: socket.socket, func: int):
        self._send_raw(conn, self._build_apdu(0x03 | func))

    def _send_s_frame(self, conn: socket.socket):
        control = 0x01 | ((self._vr & SEQ_MASK) << 17)
        self._send_raw(conn, self._build_apdu(control))

    def _send_asdu(self, conn: socket.socket, type_id: TypeID,
                   cot: CauseOfTransmission, objects: list, negative: bool = False):
        asdu_bytes = build_asdu(type_id, cot, self.ca, objects, negative=negative)
        control = self._build_control()
        self._send_raw(conn, self._build_apdu(control, asdu_bytes))
        logger.debug("发送 ASDU: type=%s, cot=%s, objs=%d, neg=%s",
                     type_id.name, cot.name, len(objects), negative)

    def _send_fault_event(self, conn: socket.socket, yx_type: int,
                           fault_yx_ioa: int, yx_value: int, yx_quality: int,
                           fault_time: datetime, yc_type: int, yc_objects: list):
        """发送类型42(M_FT_NA_1)故障值信息报文(复合格式)"""
        asdu_bytes = build_fault_event_asdu(
            cot=CauseOfTransmission.SPONTANEOUS, ca=self.ca,
            yx_type=yx_type, fault_yx_ioa=fault_yx_ioa,
            yx_value=yx_value, yx_quality=yx_quality,
            fault_time=fault_time, yc_type=yc_type, yc_objects=yc_objects)
        control = self._build_control()
        self._send_raw(conn, self._build_apdu(control, asdu_bytes))
        logger.info("故障事件(类型42): 遥信IOA=0x%04x 值=%d, 故障遥测=%d个(类型%d)",
                    fault_yx_ioa, yx_value, len(yc_objects), yc_type)


def main():
    parser = argparse.ArgumentParser(description="IEC104 模拟从站（基于2026FTU点表）")
    parser.add_argument("--host", default="0.0.0.0", help="监听地址")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="监听端口")
    parser.add_argument("--ca", type=int, default=1, help="公共地址")
    args = parser.parse_args()
    slave = MockSlave(args.host, args.port, args.ca)
    try:
        slave.start()
    except KeyboardInterrupt:
        slave.stop()


if __name__ == "__main__":
    main()
