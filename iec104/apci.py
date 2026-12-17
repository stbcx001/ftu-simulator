"""
IEC 60870-5-104 APCI (应用规约控制信息) 层

负责 I/S/U 三种帧的构建与解析、发送/接收序号管理、滑动窗口、
心跳(TESTFR)保活、STARTDT/STOPDT 链路管理。
"""

import struct
import threading
import time
import logging
from typing import Optional, Callable

from .types import (
    START_CHAR, APCI_HEADER_LEN,
    I_FRAME_MASK, S_FRAME_MASK, U_FRAME_MASK,
    U_STARTDT_ACT, U_STARTDT_CON,
    U_STOPDT_ACT, U_STOPDT_CON,
    U_TESTFR_ACT, U_TESTFR_CON,
    T1_TIMEOUT, T2_TIMEOUT, T3_TIMEOUT,
    K_WINDOW, W_WINDOW,
)

logger = logging.getLogger("iec104.apci")


class APCI:
    """
    APCI 层状态机。

    管理发送序号 VS (模 32768)、接收序号 VR (模 32768)、
    发送窗口 K、接收窗口 W，以及 T1/T2/T3 定时器。

    使用方式：
        apci = APCI(send_raw_callback)
        apci.start()          # 发送 STARTDT
        apci.send_i(asdu_bytes)
        apci.on_data(raw)     # 从 socket 收到数据时调用
    """

    MODULO = 32768  # 序号模数 (2^15)

    def __init__(
        self,
        send_raw: Callable[[bytes], None],
        on_i_frame: Callable[[int, bytes], None],
        t1: float = T1_TIMEOUT,
        t2: float = T2_TIMEOUT,
        t3: float = T3_TIMEOUT,
        k: int = K_WINDOW,
        w: int = W_WINDOW,
    ):
        """
        Args:
            send_raw: 向对端发送原始字节的回调
            on_i_frame: 收到 I 帧时的回调 (recv_seq, asdu_bytes)
            t1: 发送/测试 APDU 超时（秒）
            t2: 无数据报文确认超时（秒，应 < t1）
            t3: 空闲发送测试帧超时（秒，应 > t2）
            k: 发送窗口
            w: 接收窗口
        """
        self._send_raw = send_raw
        self._on_i_frame = on_i_frame

        self.t1 = t1
        self.t2 = t2
        self.t3 = t3
        self.k = k
        self.w = w

        # 序号
        self._vs = 0          # 发送状态变量（下一个要分配的发送序号）
        self._vr = 0          # 接收状态变量（下一个期望的接收序号）
        self._ack_vs = 0      # 已被对端确认的发送序号 + 1
        self._last_recv_seq = 0  # 最近一次收到的 I 帧序号 + 1

        # 锁
        self._lock = threading.RLock()

        # 定时器线程
        self._timer_thread: Optional[threading.Thread] = None
        self._running = False

        # T1: 已发送未确认的最早 I 帧的发送时间
        self._t1_deadline: Optional[float] = None
        # T2: 收到 I 帧后尚未发 S 帧确认的截止时间
        self._t2_deadline: Optional[float] = None
        # T3: 空闲超时，到点发 TESTFR
        self._t3_deadline: Optional[float] = None

        # 链路状态
        self._startdt_sent = False
        self._startdt_confirmed = False
        self._stopdt_sent = False
        self._testfr_pending = False

        # 待发送队列（当窗口满时缓存）
        self._pending_queue: list[bytes] = []

        # 统计
        self.stats = {
            "i_sent": 0, "i_recv": 0,
            "s_sent": 0, "s_recv": 0,
            "u_sent": 0, "u_recv": 0,
            "t1_timeouts": 0, "testfr_sent": 0,
        }

    # ================================================================
    # 公共接口
    # ================================================================

    def start(self):
        """启动 APCI 层，发送 STARTDT 激活并启动定时器线程"""
        with self._lock:
            self._running = True
            self._reset_state()
            self._send_u_frame(U_STARTDT_ACT)
            self._startdt_sent = True
            self._reset_t3()

        if self._timer_thread is None or not self._timer_thread.is_alive():
            self._timer_thread = threading.Thread(
                target=self._timer_loop, daemon=True, name="apci-timer"
            )
            self._timer_thread.start()
        logger.info("APCI started, STARTDT sent")

    def stop(self):
        """停止 APCI 层，发送 STOPDT"""
        with self._lock:
            self._running = False
            if self._startdt_confirmed and not self._stopdt_sent:
                self._send_u_frame(U_STOPDT_ACT)
                self._stopdt_sent = True
        logger.info("APCI stopped")

    @property
    def is_ready(self) -> bool:
        """数据传输通道是否已建立（STARTDT 已确认）"""
        return self._startdt_confirmed

    def send_i(self, asdu: bytes) -> bool:
        """
        发送一个 I 帧（携带 ASDU）。

        Returns:
            True 表示已立即发送；False 表示因窗口已满被放入待发队列。
        """
        with self._lock:
            if not self._startdt_confirmed:
                logger.warning("STARTDT 未确认，缓存 I 帧")
                self._pending_queue.append(asdu)
                return False

            if self._unacked_count() >= self.k:
                logger.debug("发送窗口已满(%d)，缓存 I 帧", self.k)
                self._pending_queue.append(asdu)
                return False

            self._send_i_frame_internal(asdu)
            return True

    def on_data(self, data: bytes):
        """
        从 TCP 连接收到原始数据时调用。
        data 可能包含一个或多个 APDU，也可能是不完整的帧（由上层处理粘包）。
        这里假设传入的是完整的一个 APDU。
        """
        if len(data) < APCI_HEADER_LEN:
            logger.warning("数据长度不足 APCI 头部: %d", len(data))
            return
        if data[0] != START_CHAR:
            logger.warning("启动字符不匹配: 0x%02X", data[0])
            return

        apdu_len = data[1] + 2  # APDU 总长度 = 长度字段 + 2
        control_field = struct.unpack_from("<I", data, 2)[0]

        # 判断帧类型
        if (control_field & 0x01) == 0:
            self._handle_i_frame(control_field, data[APCI_HEADER_LEN:apdu_len])
        elif (control_field & 0x03) == 0x01:
            self._handle_s_frame(control_field)
        else:
            self._handle_u_frame(control_field)

    # ================================================================
    # 内部：帧构建
    # ================================================================

    def _build_apdu(self, control_field: int, asdu: bytes = b"") -> bytes:
        """构建完整 APDU：启动字符 + 长度 + 控制域 + ASDU"""
        body = struct.pack("<I", control_field) + asdu
        length = len(body)  # 控制域4 + ASDU
        return bytes([START_CHAR, length]) + body

    def _send_i_frame_internal(self, asdu: bytes):
        """真正发送 I 帧，分配发送序号"""
        seq = self._vs
        control = ((seq & 0x7FFF) << 1) | ((self._vr & SEQ_MASK) << 17)
        apdu = self._build_apdu(control, asdu)
        self._send_raw(apdu)

        self._vs = (self._vs + 1) % self.MODULO
        self.stats["i_sent"] += 1

        # 启动 T1（如果是第一个未确认的）
        if self._t1_deadline is None:
            self._t1_deadline = time.monotonic() + self.t1

        self._reset_t3()
        logger.debug("I帧发送 seq=%d, VS=%d, VR=%d, len=%d",
                     seq, self._vs, self._vr, len(asdu))

    def _send_s_frame(self):
        """发送 S 帧（确认接收）"""
        with self._lock:
            control = 0x01 | ((self._vr & SEQ_MASK) << 17)
            apdu = self._build_apdu(control)
            self._send_raw(apdu)
            self.stats["s_sent"] += 1
            self._t2_deadline = None
            logger.debug("S帧发送, 确认 VR=%d", self._vr)

    def _send_u_frame(self, func: int):
        """发送 U 帧"""
        control = 0x03 | func
        apdu = self._build_apdu(control)
        self._send_raw(apdu)
        self.stats["u_sent"] += 1
        if func == U_TESTFR_ACT:
            self._testfr_pending = True
            self.stats["testfr_sent"] += 1
        logger.debug("U帧发送, func=0x%02X", func)

    # ================================================================
    # 内部：帧处理
    # ================================================================

    def _handle_i_frame(self, control: int, asdu: bytes):
        """处理收到的 I 帧"""
        send_seq = (control >> 1) & 0x7FFF   # 对端的发送序号
        recv_seq = (control >> 17) & 0x7FFF  # 对端确认的我方发送序号

        with self._lock:
            # 确认我方已发送的帧
            self._acknowledge_sent(recv_seq)

            # 检查序号是否符合预期
            if send_seq != self._vr:
                logger.warning("接收序号不匹配: 期望 %d, 收到 %d",
                               self._vr, send_seq)
                # 此处可触发重连，简单起见继续处理
                self._vr = send_seq

            self._vr = (self._vr + 1) % self.MODULO
            self.stats["i_recv"] += 1
            self._reset_t3()

            # 启动/更新 T2 定时器（延迟确认）
            if self._t2_deadline is None:
                self._t2_deadline = time.monotonic() + self.t2

            # 达到接收窗口 W 时立即确认
            unacked_recv = self._unacked_recv_count()
            if unacked_recv >= self.w:
                self._send_s_frame()

        logger.debug("I帧接收 seq=%d, 对端确认=%d, VR=%d, asdu_len=%d",
                     send_seq, recv_seq, self._vr, len(asdu))

        # 回调上层处理 ASDU（在锁外执行，避免死锁）
        self._on_i_frame(send_seq, asdu)

    def _handle_s_frame(self, control: int):
        """处理收到的 S 帧"""
        recv_seq = (control >> 17) & 0x7FFF
        with self._lock:
            self._acknowledge_sent(recv_seq)
            self.stats["s_recv"] += 1
            self._reset_t3()
        logger.debug("S帧接收, 确认 VS=%d", recv_seq)

    def _handle_u_frame(self, control: int):
        """处理收到的 U 帧"""
        func = control & 0xFF
        with self._lock:
            self.stats["u_recv"] += 1
            self._reset_t3()

            if func & U_STARTDT_CON:
                self._startdt_confirmed = True
                logger.info("收到 STARTDT 确认，数据通道已建立")
                # 发送缓存的待发帧
                self._flush_pending()

            elif func & U_STOPDT_CON:
                self._startdt_confirmed = False
                logger.info("收到 STOPDT 确认")

            elif func & U_TESTFR_ACT:
                # 对端发测试，回确认
                self._send_u_frame(U_TESTFR_CON)
                logger.debug("收到 TESTFR 激活，已回复确认")

            elif func & U_TESTFR_CON:
                self._testfr_pending = False
                logger.debug("收到 TESTFR 确认")

            else:
                logger.warning("未知 U 帧功能位: 0x%02X", func)

    # ================================================================
    # 内部：序号与窗口
    # ================================================================

    def _acknowledge_sent(self, ack_seq: int):
        """对端确认了 ack_seq 之前的所有帧（ack_seq 是下一个期望的序号）"""
        # 计算已确认的数量
        if ack_seq == self._ack_vs:
            return
        diff = (ack_seq - self._ack_vs) % self.MODULO
        if diff > 0:
            self._ack_vs = ack_seq
            # 如果还有未确认的帧，重置 T1
            if self._unacked_count() > 0:
                self._t1_deadline = time.monotonic() + self.t1
            else:
                self._t1_deadline = None
            logger.debug("发送确认: ack_seq=%d, 未确认数=%d",
                         ack_seq, self._unacked_count())
            # 窗口腾出空间后发送待发队列
            self._flush_pending()

    def _unacked_count(self) -> int:
        """已发送未确认的 I 帧数量"""
        return (self._vs - self._ack_vs) % self.MODULO

    def _unacked_recv_count(self) -> int:
        """已收到未确认的 I 帧数量"""
        return (self._vr - self._last_recv_seq) % self.MODULO

    def _flush_pending(self):
        """发送待发队列中能发的帧"""
        while self._pending_queue and self._unacked_count() < self.k:
            asdu = self._pending_queue.pop(0)
            self._send_i_frame_internal(asdu)

    def _reset_state(self):
        """重置序号和状态"""
        self._vs = 0
        self._vr = 0
        self._ack_vs = 0
        self._last_recv_seq = 0
        self._t1_deadline = None
        self._t2_deadline = None
        self._startdt_sent = False
        self._startdt_confirmed = False
        self._stopdt_sent = False
        self._testfr_pending = False
        self._pending_queue.clear()

    def _reset_t3(self):
        """重置 T3 空闲定时器"""
        self._t3_deadline = time.monotonic() + self.t3

    # ================================================================
    # 内部：定时器循环
    # ================================================================

    def _timer_loop(self):
        """后台定时器线程，处理 T1/T2/T3 超时"""
        while self._running:
            try:
                time.sleep(0.1)
                now = time.monotonic()

                with self._lock:
                    # T1 超时：已发送未确认的帧超时
                    if (self._t1_deadline is not None
                            and now >= self._t1_deadline):
                        self.stats["t1_timeouts"] += 1
                        logger.error("T1 超时! 未确认帧数=%d, VS=%d, ACK=%d",
                                     self._unacked_count(), self._vs, self._ack_vs)
                        # T1 超时后应断开重连，这里标记并通知上层
                        self._t1_deadline = None
                        # 简单处理：重置发送序号（实际应重连）
                        self._ack_vs = self._vs

                    # T2 超时：延迟确认到期，发 S 帧
                    if (self._t2_deadline is not None
                            and now >= self._t2_deadline):
                        self._send_s_frame()

                    # T3 超时：空闲太久，发 TESTFR 保活
                    if (self._t3_deadline is not None
                            and now >= self._t3_deadline
                            and self._startdt_confirmed):
                        if not self._testfr_pending:
                            logger.debug("T3 空闲超时，发送 TESTFR 保活")
                            self._send_u_frame(U_TESTFR_ACT)
                            self._t3_deadline = now + self.t3
                        else:
                            # TESTFR 已发出但未收到确认，可能连接异常
                            logger.warning("TESTFR 未收到确认，连接可能异常")

            except Exception as e:
                logger.exception("定时器循环异常: %s", e)

    # ================================================================
    # 调试
    # ================================================================

    def get_state(self) -> dict:
        """获取当前 APCI 状态（用于调试）"""
        with self._lock:
            return {
                "VS": self._vs,
                "VR": self._vr,
                "ACK_VS": self._ack_vs,
                "unacked_sent": self._unacked_count(),
                "unacked_recv": self._unacked_recv_count(),
                "startdt_confirmed": self._startdt_confirmed,
                "pending_queue": len(self._pending_queue),
                "stats": dict(self.stats),
            }
