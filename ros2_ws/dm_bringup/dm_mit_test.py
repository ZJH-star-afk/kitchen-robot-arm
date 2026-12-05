#!/usr/bin/env python3
# dm_mit_test.py
# 达妙 DM4310 MIT 模式小角度测试（RDK X5 板载 CAN / SocketCAN）
# 协议实现已与达妙官方仓库核对：
#   gitee.com/kit-miao/damiao → SDK/电机控制SDK/V1（motor-control-routine 的
#   damiao_socketcan.py 与 motor-sdk 的 C++ 例程逐字节一致）
#
# 前置：电机已接 8 号 CAN FD 端子，且
#   sudo ip link set can0 up type can bitrate 1000000
#
# 用法：
#   python3 dm_mit_test.py          # 默认转过 +0.5 rad（约 28.6°）
#   python3 dm_mit_test.py -0.3     # 转过 -0.3 rad
# 中断：Ctrl+C 会自动失能电机

import sys
import time
import can

# ===== 参数（与达妙调试助手里的电机配置保持一致）=====
MOTOR_ID    = 0x01      # 电机 CAN ID
FEEDBACK_ID = 0x00      # Master ID，反馈帧的 ID（配的是 0x00 所以显示 000）
P_MAX, V_MAX, T_MAX = 12.5, 30.0, 10.0
KP_MAX, KD_MAX      = 500.0, 5.0

KP     = 10.0    # 位置环增益，先小后大
KD     = 0.5     # 速度阻尼
MOVE   = float(sys.argv[1]) if len(sys.argv) > 1 else 0.5  # 目标偏移 rad
DT     = 0.01          # 100Hz 控制周期（CAN timeout 200ms，必须持续发指令）
RAMP_T = 2.0           # 用 2 秒缓慢走到目标
HOLD_T = 1.0           # 在目标位置保持 1 秒


def float_to_uint(x, xmin, xmax, bits):
    x = max(xmin, min(xmax, x))
    span = xmax - xmin
    return int((x - xmin) * ((1 << bits) - 1) / span)


def uint_to_float(x, xmin, xmax, bits):
    return x * (xmax - xmin) / ((1 << bits) - 1) + xmin


def pack_mit(pos, vel, kp, kd, tau):
    """CAN 2.0 MIT 控制帧（官方格式）：
    D0   = POS[15:8]      D1 = POS[7:0]          位置 16bit
    D2   = VEL[11:4]      D3高4位 = VEL[3:0]     速度 12bit
    D3低4位 = KP[11:8]    D4 = KP[7:0]           位置增益 12bit
    D5   = KD[11:4]       D6高4位 = KD[3:0]      速度增益 12bit
    D6低4位 = T[11:8]     D7 = T[7:0]            前馈扭矩 12bit
    """
    p   = float_to_uint(pos, -P_MAX, P_MAX, 16)
    v   = float_to_uint(vel, -V_MAX, V_MAX, 12)
    kpi = float_to_uint(kp,  0.0,    KP_MAX, 12)
    kdi = float_to_uint(kd,  0.0,    KD_MAX, 12)
    t   = float_to_uint(tau, -T_MAX, T_MAX, 12)
    return bytes([
        (p >> 8) & 0xFF,
        p & 0xFF,
        (v >> 4) & 0xFF,
        ((v & 0x0F) << 4) | ((kpi >> 8) & 0x0F),
        kpi & 0xFF,
        (kdi >> 4) & 0xFF,
        ((kdi & 0x0F) << 4) | ((t >> 8) & 0x0F),
        t & 0xFF,
    ])


def parse_feedback(msg):
    """反馈帧（官方格式，帧 ID = Master ID）：
    D0 = ID | ERR<<4  （ERR: 0=失能 1=使能 其余=故障码）
    D1..D2   位置 16bit   D3+D4高4位 速度 12bit   D4低4位+D5 扭矩 12bit
    D6 = MOS 温度(℃) 有符号   D7 = 转子温度(℃) 有符号
    """
    d = msg.data
    err    = d[0] >> 4
    pos    = uint_to_float((d[1] << 8) | d[2], -P_MAX, P_MAX, 16)
    vel    = uint_to_float((d[3] << 4) | (d[4] >> 4), -V_MAX, V_MAX, 12)
    tau    = uint_to_float(((d[4] & 0x0F) << 8) | d[5], -T_MAX, T_MAX, 12)
    t_mos  = d[6] if d[6] < 128 else d[6] - 256
    t_rot  = d[7] if d[7] < 128 else d[7] - 256
    return pos, vel, tau, err, t_mos, t_rot


def send_cmd(bus, data):
    bus.send(can.Message(arbitration_id=MOTOR_ID, data=data, is_extended_id=False))


def wait_feedback(bus, timeout=0.5):
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = bus.recv(0.1)
        if msg and msg.arbitration_id == FEEDBACK_ID and len(msg.data) == 8:
            return parse_feedback(msg)
    return None


def main():
    bus = can.interface.Bus(channel="can0", bustype="socketcan")
    print("总线已打开，使能电机...")
    try:
        send_cmd(bus, bytes([0xFF] * 7 + [0xFC]))  # 使能
        fb = wait_feedback(bus)
        if fb is None:
            print("!! 没有收到反馈帧，检查接线、电机供电和 can0 是否 up")
            return
        pos0, _, _, err, t_mos, t_rot = fb
        print(f"当前位置 {pos0:+.3f} rad，目标 {pos0 + MOVE:+.3f} rad，"
              f"状态 ERR={err}，MOS {t_mos}℃，转子 {t_rot}℃，开始运动")

        # smoothstep 平滑 ramp：起步和停步都柔和
        t0 = time.time()
        next_tick = time.time()
        n = 0
        while True:
            t = time.time() - t0
            if t > RAMP_T + HOLD_T:
                break
            k = min(1.0, t / RAMP_T)
            k = k * k * (3 - 2 * k)
            target = pos0 + MOVE * k
            v_ff = (MOVE / RAMP_T) * 6 * k * (1 - k)  # smoothstep 的速度前馈
            send_cmd(bus, pack_mit(target, v_ff, KP, KD, 0.0))

            msg = bus.recv(0)  # 非阻塞收反馈
            if msg and msg.arbitration_id == FEEDBACK_ID and n % 20 == 0:
                pos, vel, tau, err, t_mos, t_rot = parse_feedback(msg)
                print(f"  目标 {target:+.3f}  实际 {pos:+.3f}  速度 {vel:+.2f}  "
                      f"扭矩 {tau:+.2f}  MOS {t_mos}℃  转子 {t_rot}℃  ERR={err}")
            n += 1
            next_tick += DT
            time.sleep(max(0.0, next_tick - time.time()))
        print("运动完成")
    finally:
        send_cmd(bus, bytes([0xFF] * 7 + [0xFD]))  # 失能
        bus.shutdown()
        print("电机已失能")


if __name__ == "__main__":
    main()