"""
IEC 60870-5-104 ASDU (应用服务数据单元) 层

负责 ASDU 的解析与构建，支持：
- 遥信：单点(M_SP_NA_1)、双点(M_DP_NA_1) 及带时标版本
- 遥测：归一化(M_ME_NA_1)、标度化(M_ME_NB_1)、短浮点(M_ME_NC_1) 及带时标版本
- 遥控：单命令(C_SC_NA_1)、双命令(C_DC_NA_1)
- 遥调：设值命令(C_SE_NA_1/NB_1/NC_1)
- 系统：总召唤(C_IC_NA_1)、读命令(C_RD_NA_1)、初始化结束(M_EI_NA_1)
- 参数：参数激活(P_AC_NA_1) 用于遥调固化
"""

import struct
import logging
from dataclasses import dataclass, field
from datetime import datetime
from typing import Optional

from .types import (
    TypeID, CauseOfTransmission, QualityFlag,
    CommandState, DoubleCommandState,
    OutputCircuitType, SetpointCommandType,
    ParameterActivationQualifier, QualifierOfInterrogation,
    build_vsq, parse_vsq, CP56TIME2A_LEN,
)

logger = logging.getLogger("iec104.asdu")


# ============================================================
# 数据结构
# ============================================================

@dataclass
class InfoObject:
    """单个信息体"""
    ioa: int                              # 信息体地址 (3字节)
    value: object = None                  # 值（状态/测量值/命令值）
    quality: int = 0                      # 品质描述词
    timestamp: Optional[datetime] = None  # CP56Time2a 时标（如有）
    raw: bytes = b""                      # 原始信息元素字节（调试用）

    def quality_str(self) -> str:
        flags = []
        q = QualityFlag(self.quality)
        if QualityFlag.IV in q:
            flags.append("IV")
        if QualityFlag.NT in q:
            flags.append("NT")
        if QualityFlag.SB in q:
            flags.append("SB")
        if QualityFlag.BL in q:
            flags.append("BL")
        if QualityFlag.SP in q:
            flags.append("SP")
        if QualityFlag.OV in q:
            flags.append("OV")
        return ",".join(flags) if flags else "OK"


@dataclass
class ASDU:
    """完整 ASDU"""
    type_id: TypeID
    cot: CauseOfTransmission
    ca: int                              # 公共地址 (2字节)
    objects: list[InfoObject] = field(default_factory=list)
    is_sequence: bool = False             # VSQ 的 SQ 位
    negative: bool = False                # COT 的 P/N 位（否定确认）
    raw: bytes = b""                      # 原始 ASDU 字节

    @property
    def type_name(self) -> str:
        return self.type_id.name

    @property
    def cot_name(self) -> str:
        return self.cot.name if isinstance(self.cot, CauseOfTransmission) else str(self.cot)

    def __repr__(self):
        return (f"ASDU(type={self.type_name}, cot={self.cot_name}, "
                f"ca={self.ca}, objs={len(self.objects)}, neg={self.negative})")


# ============================================================
# CP56Time2a 时间编解码
# ============================================================

def decode_cp56time2a(data: bytes, offset: int = 0) -> Optional[datetime]:
    """解码 CP56Time2a (7字节)"""
    if len(data) - offset < 7:
        return None
    ms = struct.unpack_from("<H", data, offset)[0]
    minute_byte = data[offset + 2]
    hour_byte = data[offset + 3]
    day_byte = data[offset + 4]
    month_byte = data[offset + 5]
    year_byte = data[offset + 6]

    # 检查无效位
    if minute_byte & 0x80 or hour_byte & 0x80:
        return None

    minute = minute_byte & 0x3F
    hour = hour_byte & 0x1F
    day = day_byte & 0x1F
    month = month_byte & 0x0F
    year = 2000 + (year_byte & 0x7F)

    try:
        return datetime(year, month, day, hour, minute, ms // 1000, ms % 1000 * 1000)
    except ValueError:
        return None


def encode_cp56time2a(dt: datetime) -> bytes:
    """编码 CP56Time2a (7字节)
    日字节: bit7-5=星期(1-7, 周一=1), bit4-0=日(1-31)
    """
    ms = dt.microsecond // 1000 + dt.second * 1000
    # 日字节: 高3位星期设为0(南瑞兼容, 不使用星期字段), 低5位=日(1-31)
    day_byte = dt.day & 0x1F
    return struct.pack("<H", ms) + bytes([
        dt.minute & 0x3F,
        dt.hour & 0x3F,
        day_byte,
        dt.month & 0x0F,
        (dt.year - 2000) & 0x7F,
    ])


# ============================================================
# ASDU 解析
# ============================================================

def parse_asdu(data: bytes) -> Optional[ASDU]:
    """
    解析一个完整 ASDU（不含 APCI 头）。
    ASDU 最小长度：类型1 + VSQ1 + COT2 + CA2 = 6字节
    """
    if len(data) < 6:
        logger.warning("ASDU 数据过短: %d", len(data))
        return None

    type_id_val = data[0]
    try:
        type_id = TypeID(type_id_val)
    except ValueError:
        type_id = type_id_val
        logger.warning("未知类型标识: %d", type_id_val)

    num_objs, is_seq = parse_vsq(data[1])
    cot_raw = struct.unpack_from("<H", data, 2)[0]
    cot_val = cot_raw & 0x7F
    negative = bool(cot_raw & 0x80)
    try:
        cot = CauseOfTransmission(cot_val)
    except ValueError:
        cot = cot_val

    ca = struct.unpack_from("<H", data, 4)[0]

    asdu = ASDU(
        type_id=type_id if isinstance(type_id, TypeID) else TypeID(1),
        cot=cot if isinstance(cot, CauseOfTransmission) else CauseOfTransmission(1),
        ca=ca,
        is_sequence=is_seq,
        negative=negative,
        raw=data,
    )
    # 保留原始 type_id / cot（可能是未知值）
    if not isinstance(type_id, TypeID):
        asdu.type_id = type_id  # type: ignore
    if not isinstance(cot, CauseOfTransmission):
        asdu.cot = cot  # type: ignore

    # 解析信息体
    offset = 6
    tid_for_check = asdu.type_id if isinstance(asdu.type_id, TypeID) else None

    # C_PS_NA_1 (type=200) 切换定值区: IOA(3) + 目标区号(1) + 品质(1)
    if tid_for_check == TypeID.C_PS_NA_1:
        for i in range(num_objs):
            if offset + 3 > len(data):
                break
            ioa = data[offset] | (data[offset + 1] << 8) | (data[offset + 2] << 16)
            offset += 3
            target_section = data[offset] if offset < len(data) else 1
            offset += 1
            if offset < len(data):
                offset += 1  # 跳过品质描述
            obj = InfoObject(ioa=ioa, value=target_section)
            asdu.objects.append(obj)
        return asdu

    # C_RD_PARAM_NA_1 (type=202) 特殊格式：区号(2字节) + N个IOA(每个3字节)，无信息元素
    if tid_for_check == TypeID.C_RD_PARAM_NA_1:
        if offset + 2 <= len(data):
            section = struct.unpack_from("<H", data, offset)[0]
            offset += 2
            asdu.section = section  # type: ignore
        for i in range(num_objs):
            if offset + 3 > len(data):
                logger.warning("读参数: IOA越界 at index %d", i)
                break
            ioa = data[offset] | (data[offset + 1] << 8) | (data[offset + 2] << 16)
            offset += 3
            obj = InfoObject(ioa=ioa)
            asdu.objects.append(obj)
        return asdu

    # C_WR_PARAM_NA_1 (type=203) 特殊格式：区号(2) + N个参数元素
    if tid_for_check == TypeID.C_WR_PARAM_NA_1:
        if offset + 2 <= len(data):
            section = struct.unpack_from("<H", data, offset)[0]
            offset += 2
            asdu.section = section
        # 保存特征标识(预置=0x80, 固化=0x00)
        asdu.param_flag = 0x00
        if offset + 1 <= len(data):
            asdu.param_flag = data[offset]
        for i in range(num_objs):
            if i == 0 and offset + 1 <= len(data):
                offset += 1
            if offset + 5 > len(data):
                break
            ioa = data[offset] | (data[offset + 1] << 8) | (data[offset + 2] << 16)
            tag = data[offset + 3]
            plen = data[offset + 4]
            offset += 5
            if offset + plen > len(data):
                break
            val_bytes = data[offset:offset + plen]
            offset += plen
            if tag == 0x04:
                value = val_bytes.rstrip(b'\x00').decode('utf-8', errors='replace')
            elif tag == 0x2D and plen == 2:
                value = struct.unpack_from("<H", val_bytes, 0)[0]
            elif tag == 0x26 and plen == 4:
                value = struct.unpack_from("<f", val_bytes, 0)[0]
            elif plen == 1:
                # Boolean / 单字节参数
                value = val_bytes[0]
            else:
                value = val_bytes.hex()
            obj = InfoObject(ioa=ioa, value=value)
            obj.param_tag = tag
            asdu.objects.append(obj)
        return asdu

    first_ioa = None
    for i in range(num_objs):
        if offset + 3 > len(data):
            logger.warning("信息体地址越界")
            break

        if is_seq and i > 0 and first_ioa is not None:
            # 连续寻址：信息体地址递增，不重复传输
            ioa = first_ioa + i
        else:
            ioa = data[offset] | (data[offset + 1] << 8) | (data[offset + 2] << 16)
            offset += 3
            if first_ioa is None:
                first_ioa = ioa

        obj = InfoObject(ioa=ioa)
        offset = _parse_info_element(asdu, obj, data, offset)
        obj.raw = data[offset - _element_size(asdu):offset] if offset > 3 else b""
        asdu.objects.append(obj)

    return asdu


def _element_size(asdu: ASDU) -> int:
    """获取单个信息元素的大小（不含IOA），用于调试"""
    tid = asdu.type_id if isinstance(asdu.type_id, TypeID) else TypeID(1)
    sizes = {
        TypeID.M_SP_NA_1: 1, TypeID.M_SP_TA_1: 4,
        TypeID.M_DP_NA_1: 1, TypeID.M_DP_TA_1: 4,
        TypeID.M_ME_NA_1: 3, TypeID.M_ME_TD_1: 10,
        TypeID.M_ME_NB_1: 3, TypeID.M_ME_TE_1: 10,
        TypeID.M_ME_NC_1: 5, TypeID.M_ME_TF_1: 12,
        TypeID.M_FAULT_EVENT: 5,  # 故障事件: 短浮点(4)+品质(1)
        TypeID.M_SP_TB_1: 8, TypeID.M_DP_TB_1: 8,
        TypeID.M_IT_NA_1: 5,
        TypeID.M_EI_NA_1: 1,
        TypeID.C_IC_NA_1: 1, TypeID.C_CI_NA_1: 1,
        TypeID.C_RD_NA_1: 0, TypeID.C_CS_NA_1: 7,
        TypeID.C_SC_NA_1: 1, TypeID.C_DC_NA_1: 1,
        TypeID.C_SE_NA_1: 3, TypeID.C_SE_NB_1: 3, TypeID.C_SE_NC_1: 5,
        TypeID.C_PS_NA_1: 2,           # 切换定值区: IOA + 区号(1)+品质(1)
        TypeID.C_RD_SECTION_NA_1: 2,  # 读定值区号: IOA + 2字节(区号+保留)
        TypeID.C_RD_PARAM_NA_1: 0,     # 读参数: 特殊格式(区号2字节 + N个IOA)
    }
    return sizes.get(tid, 0)


def _parse_info_element(asdu: ASDU, obj: InfoObject, data: bytes, offset: int) -> int:
    """根据类型标识解析单个信息元素，返回新的 offset"""
    tid = asdu.type_id if isinstance(asdu.type_id, TypeID) else None
    if tid is None:
        return offset

    try:
        if tid == TypeID.M_SP_NA_1:
            # 单点信息：SIQ (1字节)
            # bit0=SPI(状态), bit1-7=品质(IV/NT/SB/BL/SP...)
            siq = data[offset]
            obj.value = bool(siq & 0x01)
            obj.quality = (siq >> 1) & 0x7F
            offset += 1

        elif tid == TypeID.M_SP_TB_1:
            # 带CP56Time2a的单点信息
            siq = data[offset]
            obj.value = bool(siq & 0x01)
            obj.quality = (siq >> 1) & 0x7F
            offset += 1
            obj.timestamp = decode_cp56time2a(data, offset)
            offset += CP56TIME2A_LEN

        elif tid == TypeID.M_DP_NA_1:
            # 双点信息：DIQ (1字节)
            # bit0-1=DPI(状态), bit2-7=品质
            diq = data[offset]
            obj.value = DoubleCommandState(diq & 0x03)
            obj.quality = (diq >> 2) & 0x3F
            offset += 1

        elif tid == TypeID.M_DP_TB_1:
            diq = data[offset]
            obj.value = DoubleCommandState(diq & 0x03)
            obj.quality = (diq >> 2) & 0x3F
            offset += 1
            obj.timestamp = decode_cp56time2a(data, offset)
            offset += CP56TIME2A_LEN

        elif tid in (TypeID.M_ME_NA_1, TypeID.M_ME_TD_1):
            # 归一化测量值：NVA(2字节有符号) + QDS(1字节)
            nva = struct.unpack_from("<h", data, offset)[0]
            obj.value = nva / 32768.0  # 归一化到 -1.0 ~ +1.0
            obj.quality = data[offset + 2]
            offset += 3
            if tid == TypeID.M_ME_TD_1:
                obj.timestamp = decode_cp56time2a(data, offset)
                offset += CP56TIME2A_LEN

        elif tid in (TypeID.M_ME_NB_1, TypeID.M_ME_TE_1):
            # 标度化测量值：SVA(2字节有符号) + QDS(1字节)
            sva = struct.unpack_from("<h", data, offset)[0]
            obj.value = float(sva)
            obj.quality = data[offset + 2]
            offset += 3
            if tid == TypeID.M_ME_TE_1:
                obj.timestamp = decode_cp56time2a(data, offset)
                offset += CP56TIME2A_LEN

        elif tid == TypeID.M_FAULT_EVENT:
            # 故障事件：短浮点(4) + 品质(1)，同M_ME_NC_1
            obj.value = struct.unpack_from("<f", data, offset)[0]
            obj.quality = data[offset + 4]
            offset += 5

        elif tid in (TypeID.M_ME_NC_1, TypeID.M_ME_TF_1):
            # 短浮点数测量值：IEEE754 float(4字节) + QDS(1字节)
            obj.value = struct.unpack_from("<f", data, offset)[0]
            obj.quality = data[offset + 4]
            offset += 5
            if tid == TypeID.M_ME_TF_1:
                obj.timestamp = decode_cp56time2a(data, offset)
                offset += CP56TIME2A_LEN

        elif tid == TypeID.M_ME_ND_1:
            # 不带品质的归一化测量值：NVA(2字节)
            nva = struct.unpack_from("<h", data, offset)[0]
            obj.value = nva / 32768.0
            offset += 2

        elif tid == TypeID.M_IT_NA_1:
            # 累计量：BCR(5字节) = 计数值(4字节) + SQ(1字节)
            obj.value = struct.unpack_from("<I", data, offset)[0]
            obj.quality = data[offset + 4]
            offset += 5

        elif tid == TypeID.M_EI_NA_1:
            # 初始化结束：COI(1字节)
            obj.value = data[offset]
            offset += 1

        elif tid in (TypeID.C_SC_NA_1, TypeID.C_DC_NA_1,
                      TypeID.C_SE_NA_1, TypeID.C_SE_NB_1, TypeID.C_SE_NC_1,
                      TypeID.C_IC_NA_1, TypeID.C_CI_NA_1, TypeID.C_RD_NA_1,
                      TypeID.C_CS_NA_1, TypeID.C_RD_SECTION_NA_1):
            # 命令类：解析回传的命令确认
            offset = _parse_command_element(tid, obj, data, offset)

        else:
            logger.debug("暂不支持解析的类型: %s, 跳过信息元素", tid)
            # 尝试按已知大小跳过
            size = _element_size(asdu)
            offset += size

    except IndexError:
        logger.warning("解析信息元素时越界, type=%s, offset=%d", tid, offset)

    return offset


def _parse_command_element(tid: TypeID, obj: InfoObject, data: bytes, offset: int) -> int:
    """解析命令类信息元素（用于收到命令确认时）"""
    if tid in (TypeID.C_SC_NA_1,):
        sco = data[offset]
        obj.value = CommandState(sco & 0x01)
        obj.quality = (sco >> 1) & 0x7F  # QOC，含S/E位
        offset += 1
    elif tid == TypeID.C_DC_NA_1:
        dco = data[offset]
        obj.value = DoubleCommandState(dco & 0x03)
        obj.quality = (dco >> 2) & 0x3F
        offset += 1
    elif tid == TypeID.C_SE_NA_1:
        nva = struct.unpack_from("<h", data, offset)[0]
        obj.value = nva / 32768.0
        obj.quality = data[offset + 2]  # QOS
        offset += 3
    elif tid == TypeID.C_SE_NB_1:
        sva = struct.unpack_from("<h", data, offset)[0]
        obj.value = float(sva)
        obj.quality = data[offset + 2]
        offset += 3
    elif tid == TypeID.C_SE_NC_1:
        obj.value = struct.unpack_from("<f", data, offset)[0]
        obj.quality = data[offset + 4]
        offset += 5
    elif tid in (TypeID.C_IC_NA_1, TypeID.C_CI_NA_1):
        obj.value = data[offset]  # QOI / QCC
        offset += 1
    elif tid == TypeID.C_RD_NA_1:
        pass  # 读命令无信息元素
    elif tid == TypeID.C_RD_SECTION_NA_1:
        # 读定值区号：2字节(区号+保留)
        if offset + 1 < len(data):
            obj.value = data[offset]
            offset += 2
        elif offset < len(data):
            obj.value = data[offset]
            offset += 1
    elif tid == TypeID.C_CS_NA_1:
        # 时钟同步：IOA(3) + CP56Time2a(7)
        obj.timestamp = decode_cp56time2a(data, offset)
        offset += CP56TIME2A_LEN
    return offset


# ============================================================
# ASDU 构建
# ============================================================


def build_fault_event_asdu(cot: int, ca: int, yx_type: int,
                            fault_yx_ioa: int, yx_value: int, yx_quality: int,
                            fault_time: datetime, yc_type: int,
                            yc_objects: list) -> bytes:
    """
    构建类型42(M_FT_NA_1)故障值信息ASDU。

    DL/T634.5104-2009实施细则 7.5节定义的复合格式（南瑞兼容）：
      TI(1)=42 + VSQ(1)=N(故障遥测对象个数) + COT(2) + CA(2)
      + 带时标遥信个数(1) + 遥信类型(1)
      + 故障遥信IOA(3) + 遥信值(1) + 品质(1) + 故障时刻时标CP56Time2a(7)
      + 遥测类型标识(1)
      + N个故障遥测对象(格式由遥测类型决定, 如类型13=IOA3+短浮点4+品质1)

    Args:
        cot: 传送原因(通常=3突发)
        ca: 公共地址
        yx_type: 遥信类型标识(1=单点信息M_SP_NA_1)
        fault_yx_ioa: 故障遥信信息体地址(3字节)
        yx_value: 遥信值(0/1)
        yx_quality: 遥信品质描述词(通常=0有效)
        fault_time: 故障时刻(datetime)
        yc_type: 故障遥测类型标识(13=M_ME_NC_1短浮点测量值)
        yc_objects: 故障遥测对象列表, 每个元素为(ioa, value, quality)
    """
    ti = 42
    n = len(yc_objects) & 0x7F  # 故障遥测对象个数
    # ASDU头: TI(1) + VSQ(1) + COT(2) + CA(2)
    asdu = struct.pack("<BBHH", ti, n, cot, ca)
    # 带时标遥信个数(1) + 遥信类型(1)
    asdu += struct.pack("<BB", 1, yx_type)
    # 故障遥信IOA(3字节小端) + 遥信值(1) + 故障时刻时标 CP56Time2a(7) + 品质(1)
    # 注意: 类型42品质描述词在时标之后(南瑞兼容)
    asdu += struct.pack("<I", fault_yx_ioa & 0xFFFFFF)[:3]
    asdu += bytes([yx_value & 0xFF])
    asdu += encode_cp56time2a(fault_time)
    # 故障遥测对象个数(1)
    asdu += bytes([n & 0xFF])
    # 遥测类型标识(1)
    asdu += bytes([yc_type & 0xFF])
    # N个故障遥测对象: IOA(3) + 值(4, IEEE短浮点) = 7字节(无品质)
    for ioa, value, _quality in yc_objects:
        asdu += struct.pack("<I", ioa & 0xFFFFFF)[:3]
        asdu += struct.pack("<f", float(value))
    return asdu


def build_asdu(
    type_id: TypeID,
    cot: CauseOfTransmission,
    ca: int,
    info_objects: list[InfoObject],
    is_sequence: bool = False,
    negative: bool = False,
) -> bytes:
    """
    构建 ASDU 字节流。

    Args:
        type_id: 类型标识
        cot: 传送原因
        ca: 公共地址
        info_objects: 信息体列表
        is_sequence: 是否连续寻址（SQ=1）
        negative: 是否否定确认（COT 的 P/N 位）
    """
    if not info_objects:
        raise ValueError("信息体列表不能为空")

    num = len(info_objects)
    vsq = build_vsq(num, is_sequence)
    cot_val = int(cot) | (0x80 if negative else 0x00)

    header = struct.pack("<BBHH", int(type_id), vsq, cot_val, ca & 0xFFFF)

    # C_RD_PARAM_NA_1 (type=202) 特殊格式：区号(2字节) + N个IOA(每个3字节)
    if type_id == TypeID.C_RD_PARAM_NA_1:
        section = int(info_objects[0].value) if info_objects[0].value is not None else 1
        body = struct.pack("<H", section)
        for obj in info_objects:
            body += struct.pack("<I", obj.ioa & 0xFFFFFF)[:3]
        return header + body

    body = b""
    for i, obj in enumerate(info_objects):
        if is_sequence and i > 0:
            # 连续寻址：不重复写 IOA
            pass
        else:
            body += struct.pack("<I", obj.ioa & 0xFFFFFF)[:3]

        body += _build_info_element(type_id, obj)

    return header + body


def _build_info_element(type_id: TypeID, obj: InfoObject) -> bytes:
    """构建单个信息元素（不含IOA）"""
    if type_id == TypeID.M_SP_NA_1:
        # SIQ: bit0=状态, bit1-7=品质(左移1位对齐)
        siq = (0x01 if obj.value else 0x00) | ((obj.quality & 0x7F) << 1)
        return bytes([siq])

    elif type_id == TypeID.M_SP_TB_1:
        # 带CP56Time2a的单点信息(SOE): SIQ(1) + CP56Time2a(7)
        from datetime import datetime
        siq = (0x01 if obj.value else 0x00) | ((obj.quality & 0x7F) << 1)
        ts = obj.timestamp if obj.timestamp is not None else datetime.now()
        return bytes([siq]) + encode_cp56time2a(ts)

    elif type_id == TypeID.M_DP_NA_1:
        # DIQ: bit0-1=状态, bit2-7=品质(左移2位对齐)
        state = int(obj.value) if isinstance(obj.value, DoubleCommandState) else int(obj.value)
        diq = (state & 0x03) | ((obj.quality & 0x3F) << 2)
        return bytes([diq])

    elif type_id == TypeID.M_ME_NA_1:
        nva = int(round(float(obj.value) * 32768))
        nva = max(-32768, min(32767, nva))
        return struct.pack("<h", nva) + bytes([obj.quality & 0xFF])

    elif type_id == TypeID.M_ME_NB_1:
        sva = int(round(float(obj.value)))
        sva = max(-32768, min(32767, sva))
        return struct.pack("<h", sva) + bytes([obj.quality & 0xFF])

    elif type_id == TypeID.M_FAULT_EVENT:
        return struct.pack("<f", float(obj.value)) + bytes([obj.quality & 0xFF])

    elif type_id == TypeID.M_ME_NC_1:
        return struct.pack("<f", float(obj.value)) + bytes([obj.quality & 0xFF])

    elif type_id == TypeID.C_SC_NA_1:
        # 单命令：SCO = (QOC << 1) | state
        # QOC bit7 = S/E (选择/执行), bit0-2 = 输出电路类型
        state = int(obj.value) if isinstance(obj.value, CommandState) else int(obj.value)
        qoc = obj.quality & 0xFF  # 调用方应设置好 QOC（含 S/E 位）
        sco = ((qoc & 0x7F) << 1) | (state & 0x01)
        return bytes([sco])

    elif type_id == TypeID.C_DC_NA_1:
        # 双命令：DCO = (QOC << 2) | state
        state = int(obj.value) if isinstance(obj.value, DoubleCommandState) else int(obj.value)
        qoc = obj.quality & 0xFF
        dco = ((qoc & 0x3F) << 2) | (state & 0x03)
        return bytes([dco])

    elif type_id == TypeID.C_SE_NA_1:
        # 设值命令归一化：NVA(2) + QOS(1)
        nva = int(round(float(obj.value) * 32768))
        nva = max(-32768, min(32767, nva))
        qos = obj.quality & 0xFF  # 调用方设置 QOS（含 S/E 位在 bit7）
        return struct.pack("<h", nva) + bytes([qos])

    elif type_id == TypeID.C_SE_NB_1:
        sva = int(round(float(obj.value)))
        sva = max(-32768, min(32767, sva))
        qos = obj.quality & 0xFF
        return struct.pack("<h", sva) + bytes([qos])

    elif type_id == TypeID.C_SE_NC_1:
        qos = obj.quality & 0xFF
        return struct.pack("<f", float(obj.value)) + bytes([qos])

    elif type_id == TypeID.C_IC_NA_1:
        # 总召唤：QOI(1字节)
        return bytes([int(obj.value) if obj.value is not None else 20])

    elif type_id == TypeID.C_CI_NA_1:
        # 电能脉冲召唤：QCC(1字节)
        return bytes([int(obj.value) if obj.value is not None else 0])

    elif type_id == TypeID.C_RD_NA_1:
        # 读命令：无信息元素
        return b""

    elif type_id == TypeID.C_RD_SECTION_NA_1:
        # 读定值区号：2字节(区号+保留0)
        section = int(obj.value) if obj.value is not None else 1
        return bytes([section & 0xFF, 0x00])

    elif type_id == TypeID.M_EI_NA_1:
        # 初始化结束：COI(1字节)
        return bytes([int(obj.value) if obj.value is not None else 0])

    elif type_id == TypeID.C_CS_NA_1:
        # 时钟同步：CP56Time2a(7字节)
        if obj.timestamp is not None:
            return encode_cp56time2a(obj.timestamp)
        else:
            from datetime import datetime
            return encode_cp56time2a(datetime.now())

    elif type_id == TypeID.P_AC_NA_1:
        # 参数激活：QPA(1字节)
        return bytes([int(obj.value) if obj.value is not None else 0])

    else:
        logger.warning("暂不支持构建的类型: %s", type_id)
        return b""


# ============================================================
# 便捷构建函数
# ============================================================

def build_interrogation_cmd(ca: int, qoi: QualifierOfInterrogation = QualifierOfInterrogation.STATION) -> bytes:
    """构建总召唤命令 (C_IC_NA_1)"""
    obj = InfoObject(ioa=0, value=int(qoi))
    return build_asdu(TypeID.C_IC_NA_1, CauseOfTransmission.ACTIVATION, ca, [obj])


def build_read_cmd(ca: int, ioa: int) -> bytes:
    """构建读命令 (C_RD_NA_1)，用于读取指定信息体地址的当前值"""
    obj = InfoObject(ioa=ioa)
    return build_asdu(TypeID.C_RD_NA_1, CauseOfTransmission.REQUEST, ca, [obj])


def build_single_command(
    ca: int, ioa: int, state: CommandState,
    select: bool = False,
    output_type: OutputCircuitType = OutputCircuitType.PERSISTENT_OUTPUT,
) -> bytes:
    """
    构建单命令 (C_SC_NA_1)。

    Args:
        ca: 公共地址
        ioa: 信息体地址
        state: 命令状态 ON/OFF
        select: True=选择(预置), False=执行
        output_type: 输出电路类型
    """
    # QOC(7位): bit6 = S/E, bit0-2 = 输出电路类型
    # SCO = (QOC << 1) | SCS，S/E 最终在 SCO bit7
    qoc = (0x40 if select else 0x00) | (int(output_type) & 0x07)
    obj = InfoObject(ioa=ioa, value=state, quality=qoc)
    cot = CauseOfTransmission.ACTIVATION
    return build_asdu(TypeID.C_SC_NA_1, cot, ca, [obj])


def build_double_command(
    ca: int, ioa: int, state: DoubleCommandState,
    select: bool = False,
    output_type: OutputCircuitType = OutputCircuitType.PERSISTENT_OUTPUT,
) -> bytes:
    """构建双命令 (C_DC_NA_1)"""
    # QOC(6位): bit5 = S/E, bit0-2 = 输出电路类型
    # DCO = (QOC << 2) | DCS，S/E 最终在 DCO bit7
    qoc = (0x20 if select else 0x00) | (int(output_type) & 0x07)
    obj = InfoObject(ioa=ioa, value=state, quality=qoc)
    return build_asdu(TypeID.C_DC_NA_1, CauseOfTransmission.ACTIVATION, ca, [obj])


def build_setpoint_command(
    ca: int, ioa: int, value: float,
    value_type: TypeID = TypeID.C_SE_NC_1,
    select: bool = False,
    cmd_type: SetpointCommandType = SetpointCommandType.PRESET,
) -> bytes:
    """
    构建设值命令（遥调）(C_SE_NA_1 / C_SE_NB_1 / C_SE_NC_1)。

    Args:
        ca: 公共地址
        ioa: 信息体地址
        value: 设定值
        value_type: 归一化/标度化/短浮点
        select: True=选择(预置), False=执行(下装)
        cmd_type: 设值命令类型（预置/摆动）
    """
    if value_type not in (TypeID.C_SE_NA_1, TypeID.C_SE_NB_1, TypeID.C_SE_NC_1):
        raise ValueError(f"无效的设值命令类型: {value_type}")
    # QOS: bit7 = S/E, bit0-1 = 设值类型
    qos = (0x80 if select else 0x00) | (int(cmd_type) & 0x03)
    obj = InfoObject(ioa=ioa, value=value, quality=qos)
    return build_asdu(value_type, CauseOfTransmission.ACTIVATION, ca, [obj])


def build_parameter_activation(
    ca: int, ioa: int,
    qual: ParameterActivationQualifier = ParameterActivationQualifier.ACTIVATE_OBJECT,
) -> bytes:
    """
    构建参数激活命令 (P_AC_NA_1)，用于遥调参数的固化/激活。

    Args:
        ca: 公共地址
        ioa: 信息体地址（0=所有对象）
        qual: 激活限定词
    """
    obj = InfoObject(ioa=ioa, value=int(qual))
    return build_asdu(TypeID.P_AC_NA_1, CauseOfTransmission.ACTIVATION, ca, [obj])
