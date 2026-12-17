"""
IEC 60870-5-104 协议常量与枚举定义
"""

from enum import IntEnum, IntFlag


# ============================================================
# 链路层 / APCI 常量
# ============================================================

START_CHAR = 0x68          # 启动字符
APCI_HEADER_LEN = 6        # APCI 头部长度 (启动1 + 长度1 + 控制域4)
DEFAULT_PORT = 2404        # IEC104 默认端口
SEQ_MASK = 0x7FFF          # 序号掩码(15位)
SEQ_MOD = 32768            # 序号模值(2^15)
CP56TIME2A_LEN = 7         # CP56Time2a时标长度(字节)

# 控制域格式掩码
I_FRAME_MASK = 0x01        # I帧: bit0 = 0
S_FRAME_MASK = 0x03        # S帧: bit0=1, bit1=0 → 0x01
U_FRAME_MASK = 0x03        # U帧: bit0=1, bit1=1 → 0x03

# U帧功能位
U_STARTDT_ACT = 0x04       # 启动数据传输 激活
U_STARTDT_CON = 0x08       # 启动数据传输 确认
U_STOPDT_ACT = 0x10        # 停止数据传输 激活
U_STOPDT_CON = 0x20        # 停止数据传输 确认
U_TESTFR_ACT = 0x40        # 测试帧 激活
U_TESTFR_CON = 0x80        # 测试帧 确认

# 超时参数（秒）
T0_TIMEOUT = 30             # 连接建立超时
T1_TIMEOUT = 15             # 发送或测试APDU超时
T2_TIMEOUT = 10             # 无数据报文确认超时（应 < T1）
T3_TIMEOUT = 20             # 长期空闲状态发送测试帧超时（应 > T2）

# 窗口大小
K_WINDOW = 12               # 发送窗口（I帧未确认数量上限）
W_WINDOW = 8                # 接收窗口（收到W个I帧后必须确认）


# ============================================================
# ASDU 类型标识 (Type Identification)
# ============================================================

class TypeID(IntEnum):
    # --- 过程信息（监视方向）---
    M_SP_NA_1 = 1          # 单点信息
    M_SP_TA_1 = 2          # 带CP24Time2a的单点信息
    M_DP_NA_1 = 3          # 双点信息
    M_DP_TA_1 = 4          # 带CP24Time2a的双点信息
    M_ST_NA_1 = 5          # 步位置信息
    M_ST_TA_1 = 6          # 带CP24Time2a的步位置信息
    M_BO_NA_1 = 7          # 32位比特串
    M_BO_TA_1 = 8          # 带CP24Time2a的32位比特串
    M_ME_NA_1 = 9          # 归一化测量值
    M_ME_TA_1 = 10         # 带CP24Time2a的归一化测量值
    M_ME_NB_1 = 11         # 标度化测量值
    M_ME_TB_1 = 12         # 带CP24Time2a的标度化测量值
    M_ME_NC_1 = 13         # 短浮点数测量值
    M_ME_TC_1 = 14         # 带CP24Time2a的短浮点数测量值
    M_IT_NA_1 = 15         # 累计量（电能脉冲）
    M_IT_TA_1 = 16         # 带CP24Time2a的累计量
    M_EP_TA_1 = 17         # 保护设备事件
    M_EP_TB_1 = 18         # 保护设备通信报文
    M_EP_TC_1 = 19         # 带CP56Time2a的保护设备通信报文
    M_PS_NA_1 = 20         # 带状态变位检测的归一化测量值
    M_ME_ND_1 = 21         # 不带品质描述的归一化测量值
    M_SP_TB_1 = 30         # 带CP56Time2a的单点信息
    M_DP_TB_1 = 31         # 带CP56Time2a的双点信息
    M_ST_TB_1 = 32         # 带CP56Time2a的步位置信息
    M_BO_TB_1 = 33         # 带CP56Time2a的32位比特串
    M_ME_TD_1 = 34         # 带CP56Time2a的归一化测量值
    M_ME_TE_1 = 35         # 带CP56Time2a的标度化测量值
    M_ME_TF_1 = 36         # 带CP56Time2a的短浮点数测量值
    M_IT_TB_1 = 37         # 带CP56Time2a的累计量
    M_EP_TD_1 = 38         # 带CP56Time2a的保护设备事件
    M_EP_TE_1 = 39         # 带CP56Time2a的保护设备通信报文
    M_EP_TF_1 = 40         # 带CP56Time2a的保护设备通信报文
    M_FAULT_EVENT = 42       # 故障事件（厂商扩展，含故障时刻三相电流）

    # --- 控制信息（控制方向）---
    C_SC_NA_1 = 45         # 单命令
    C_DC_NA_1 = 46         # 双命令
    C_RC_NA_1 = 47         # 步调节命令
    C_SE_NA_1 = 48         # 设值命令，归一化
    C_SE_NB_1 = 49         # 设值命令，标度化
    C_SE_NC_1 = 50         # 设值命令，短浮点数
    C_BO_NA_1 = 51         # 比特串命令
    C_SC_TA_1 = 58         # 带CP56Time2a的单命令
    C_DC_TA_1 = 59         # 带CP56Time2a的双命令
    C_RC_TA_1 = 60         # 带CP56Time2a的步调节命令
    C_SE_TA_1 = 61         # 带CP56Time2a的设值命令，归一化
    C_SE_TB_1 = 62         # 带CP56Time2a的设值命令，标度化
    C_SE_TC_1 = 63         # 带CP56Time2a的设值命令，短浮点数
    C_BO_TA_1 = 64         # 带CP56Time2a的比特串命令

    # --- 系统信息 ---
    M_EI_NA_1 = 70         # 初始化结束
    C_IC_NA_1 = 100        # 总召唤命令
    C_CI_NA_1 = 101        # 电能脉冲召唤命令
    C_RD_NA_1 = 102        # 读命令
    C_CS_NA_1 = 103        # 时钟同步命令
    C_TS_NA_1 = 104        # 测试命令
    C_RP_NA_1 = 105        # 复位进程命令
    C_CD_NA_1 = 106        # 延时获取命令
    C_TS_TA_1 = 107        # 带CP56Time2a的测试命令

    # --- 参数 ---
    P_ME_NA_1 = 110        # 参数，归一化
    P_ME_NB_1 = 111        # 参数，标度化
    P_ME_NC_1 = 112        # 参数，短浮点数
    P_AC_NA_1 = 113        # 参数激活

    # --- 文件传输 ---
    F_FR_NA_1 = 120        # 文件已准备好
    F_SR_NA_1 = 121        # 节已准备好
    F_SC_NA_1 = 122        # 召唤目录/选择文件/召唤文件
    F_LS_NA_1 = 123        # 最后节/确认
    F_AF_NA_1 = 124        # 确认文件
    F_SG_NA_1 = 125        # 段
    F_DR_TA_1 = 126        # 目录

    # --- 厂商扩展（南瑞）---
    C_PS_NA_1 = 200           # 切换定值区命令
    C_RD_SECTION_NA_1 = 201  # 读定值区号
    C_RD_PARAM_NA_1 = 202    # 读参数和定值
    C_WR_PARAM_NA_1 = 203    # 写参数和定值


# ============================================================
# 传送原因 (Cause Of Transmission)
# ============================================================

class CauseOfTransmission(IntEnum):
    PERIODIC = 1                # 周期/循环
    BACKGROUND_SCAN = 2         # 背景扫描
    SPONTANEOUS = 3             # 突发（自发）
    INITIALIZED = 4             # 初始化完成
    REQUEST = 5                 # 请求/被请求
    ACTIVATION = 6              # 激活
    ACTIVATION_CON = 7          # 激活确认
    DEACTIVATION = 8            # 停止激活
    DEACTIVATION_CON = 9        # 停止激活确认
    ACTIVATION_TERMINATION = 10  # 激活终止
    REMOTE_LOCAL = 11           # 远程命令引起的本地命令
    LINK_LOCAL = 12              # 远动链路引起的本地命令
    FILE_TRANSFER = 13           # 文件传输
    INTERROGATED_BY_STATION = 20  # 响应站召唤（总召唤）
    INTERROGATED_BY_GROUP_1 = 21
    INTERROGATED_BY_GROUP_2 = 22
    INTERROGATED_BY_GROUP_3 = 23
    INTERROGATED_BY_GROUP_4 = 24
    INTERROGATED_BY_GROUP_5 = 25
    INTERROGATED_BY_GROUP_6 = 26
    INTERROGATED_BY_GROUP_7 = 27
    INTERROGATED_BY_GROUP_8 = 28
    INTERROGATED_BY_GROUP_9 = 29
    INTERROGATED_BY_GROUP_10 = 30
    INTERROGATED_BY_GROUP_11 = 31
    INTERROGATED_BY_GROUP_12 = 32
    INTERROGATED_BY_GROUP_13 = 33
    INTERROGATED_BY_GROUP_14 = 34
    INTERROGATED_BY_GROUP_15 = 35
    REQUESTED_BY_GENERAL_COUNTER = 36   # 响应计数量召唤（站）
    REQUESTED_BY_GROUP_1_COUNTER = 37
    REQUESTED_BY_GROUP_2_COUNTER = 38
    REQUESTED_BY_GROUP_3_COUNTER = 39
    REQUESTED_BY_GROUP_4_COUNTER = 40
    UNKNOWN_TYPE_ID = 44        # 未知类型标识
    UNKNOWN_COT = 45            # 未知传送原因
    UNKNOWN_CA = 46             # 未知公共地址
    UNKNOWN_IOA = 47            # 未知信息体地址


# ============================================================
# 总召唤限定词 (Qualifier Of Interrogation)
# ============================================================

class QualifierOfInterrogation(IntEnum):
    NOT_USED = 0
    STATION = 20                # 总召唤（站）
    GROUP_1 = 21
    GROUP_2 = 22
    GROUP_3 = 23
    GROUP_4 = 24
    GROUP_5 = 25
    GROUP_6 = 26
    GROUP_7 = 27
    GROUP_8 = 28
    GROUP_9 = 29
    GROUP_10 = 30
    GROUP_11 = 31
    GROUP_12 = 32
    GROUP_13 = 33
    GROUP_14 = 34
    GROUP_15 = 35


# ============================================================
# 品质描述词 (Quality Descriptor) - 标志位
# ============================================================

class QualityFlag(IntFlag):
    IV = 0x01       # 无效 (Invalid)
    NT = 0x02       # 非当前值 (Not topical)
    SB = 0x04       # 被取代 (Substituted)
    BL = 0x08       # 被封锁 (Blocked)
    SP = 0x10       # 非有效 (Spontaneous)
    IV2 = 0x20      # 非有效（第二含义）
    OV = 0x40       # 溢出 (Overflow)


# ============================================================
# 单命令 / 双命令 状态
# ============================================================

class CommandState(IntEnum):
    """单命令 SCO 状态"""
    OFF = 0
    ON = 1


class DoubleCommandState(IntEnum):
    """双命令 DCO 状态"""
    INDETERMINATE_0 = 0
    OFF = 1
    ON = 2
    INDETERMINATE_3 = 3


# ============================================================
# 命令限定词 (Qualifier Of Command) - 输出电路类型
# ============================================================

class OutputCircuitType(IntEnum):
    NOT_PERMITTED = 0
    SHORT_PULSE = 1         # 短脉冲持续时间
    LONG_PULSE = 2          # 长脉冲持续时间
    PERSISTENT_OUTPUT = 3   # 持续输出


# ============================================================
# 设值命令类型 (Qualifier Of Setpoint)
# ============================================================

class SetpointCommandType(IntEnum):
    NOT_PERMITTED = 0
    PRESET = 1              # 预置（默认）
    SWING = 2               # 摆动（仅步调节命令）


# ============================================================
# 参数激活限定词 (Qualifier Of Parameter Activation)
# ============================================================

class ParameterActivationQualifier(IntEnum):
    NOT_USED = 0
    DEACTIVATE_OBJECT = 1   # 停用对象
    ACTIVATE_OBJECT = 2     # 激活对象
    DEACTIVATE_GROUP = 3    # 停用组
    ACTIVATE_GROUP = 4      # 激活组
    DEACTIVATE_ALL = 5      # 全部停用
    ACTIVATE_ALL = 6        # 全部激活


# ============================================================
# 复位进程限定词
# ============================================================

class ResetProcessQualifier(IntEnum):
    NOT_USED = 0
    GENERAL_RESET = 1       # 总复位
    RESET_AFTER_TIMEOUT = 2  # 超时后复位


# ============================================================
# 可变结构限定词 (VSQ) 相关
# ============================================================

def build_vsq(num_ioa: int, is_sequence: bool = False) -> int:
    """构建可变结构限定词
    bit7: SQ (0=顺序寻址, 1=连续寻址/单个信息体)
    bit0-6: 信息体数量
    """
    if num_ioa < 1 or num_ioa > 127:
        raise ValueError(f"信息体数量必须在1~127之间，当前: {num_ioa}")
    sq = 0x80 if is_sequence else 0x00
    return sq | (num_ioa & 0x7F)


def parse_vsq(vsq: int) -> tuple:
    """解析可变结构限定词，返回 (数量, 是否连续寻址)"""
    num = vsq & 0x7F
    is_seq = bool(vsq & 0x80)
    return num, is_seq
