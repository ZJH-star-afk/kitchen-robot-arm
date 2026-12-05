#!/usr/bin/env python3
# dm_control.py
# 达妙 DM4310 两种旋转模式（RDK X5 板载 CAN / SocketCAN）
# 协议与官方仓库核对一致（gitee.com/kit-miao/damiao，SDK V1）：
#   VEL_MODE = 0x200：控制帧 ID = 电机ID+0x200，数据 = float32 速度（小端）
#   MIT_MODE = 0x000：位置 16bit + 速度/kp/kd/扭矩 各 12bit，高字节在前
#   模式切换：向 0x7FF 写寄存器 CTRL_MODE(RID=10)，code: MIT=1 VEL=3（易失，不写Flash）
#
# 前置：
#   sudo ip link set can0 up type can bitrate 1000000
#
# 用法：
#   python3 dm_control.py vel 2.0              # 以 +2.0 rad/s 一直转，Ctrl+C 停
#   python3 dm_control.py vel -1.0 --dur 5     # -1.0 rad/s 转 5 秒后自动停
#   python3 dm_control.py pos 1.0              # 从当前位置转 +1.0 rad（平滑加速减速）
#   python3 dm_control.py pos -0.5 --ramp 3 --kp 15 --kd 0.8
# 中断：Ctrl+C 会自动失能电机；紧急情况直接拔电池

import argparse
import struct
import sys
import time
import can

# ===== 参数（2026-12-05 用 `read` 子命令从电机寄存器实测）=====
# 注意：说明书警告"命令与设定值不一致会等比例缩放"——以下四个值必须与电机 Flash 一致！
MOTOR_ID    = 0x01
FEEDBACK_ID = 0x00      # Master ID，反馈帧的 ID
P_MAX, V_MAX, T_MAX = 12.5, 10.0, 20.0   # 实测: PMAX=12.5 VMAX=10 TMAX=20
KP_MAX, KD_MAX      = 500.0, 5.0         # 协议固定 [0,500] / [0,5]，不随电机变

MIT_MODE_ID = MOTOR_ID + 0x000   # 0x001
VEL_MODE_ID = MOTOR_ID + 0x200   # 0x201
CTRL_MODE_RID = 10               # CTRL_MODE 寄存器
MODE_CODE = {"mit": 1, "vel": 3} # 官方 Control_Mode_Code

DT     = 0.01      # 100Hz 指令周期（CAN timeout 200ms，必须持续发）
VEL_CAP = 5.0      # 速度上限保护 rad/s，配合 --fast 可解除


def float_to_uint(x, xmin, xmax, bits):
    x = max(xmin, min(xmax, x))
    span = xmax - xmin
    return int((x - xmin) * ((1 << bits) - 1) / span)


def uint_to_float(x, xmin, xmax, bits):
    return x * (xmax - xmin) / ((1 << bits) - 1) + xmin


def pack_mit(pos, vel, kp, kd, tau):
    """CAN 2.0 MIT 控制帧（官方格式，高字节在前）：
    D0=POS[15:8] D1=POS[7:0] | D2=VEL[11:4] D3高=VEL[3:0]
    D3低=KP[11:8] D4=KP[7:0] | D5=KD[11:4] D6高=KD[3:0] | D6低=T[11:8] D7=T[7:0]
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
    """反馈帧（帧 ID = Master ID）：D0=ID|ERR<<4，D1..D2=POS，D3+D4高=VEL，
    D4低+D5=T，D6=MOS温度，D7=转子温度。ERR: 0=失能 1=使能 其余=故障码"""
    d = msg.data
    err   = d[0] >> 4
    pos   = uint_to_float((d[1] << 8) | d[2], -P_MAX, P_MAX, 16)
    vel   = uint_to_float((d[3] << 4) | (d[4] >> 4), -V_MAX, V_MAX, 12)
    tau   = uint_to_float(((d[4] & 0x0F) << 8) | d[5], -T_MAX, T_MAX, 12)
    t_mos = d[6] if d[6] < 128 else d[6] - 256
    t_rot = d[7] if d[7] < 128 else d[7] - 256
    return pos, vel, tau, err, t_mos, t_rot


def is_feedback(msg):
    """真正的反馈帧：帧 ID = Master ID、8 字节，且 D2 不是寄存器应答标记
    （0x33/0x55/0xAA 是读/写/保存参数的应答帧，ID 也是 Master ID，必须过滤，
    否则会把应答帧误解析成位置/速度/扭矩——官方例程同样按此过滤）"""
    return (msg is not None
            and msg.arbitration_id == FEEDBACK_ID
            and len(msg.data) == 8
            and msg.data[2] not in (0x33, 0x55, 0xAA))


class MotorBus:
    def __init__(self):
        self.bus = can.interface.Bus(channel="can0", bustype="socketcan")
        self.active_mode_id = None   # 当前使能所用的模式 ID，退出时按它失能

    def send(self, can_id, data):
        self.bus.send(can.Message(arbitration_id=can_id, data=data, is_extended_id=False))

    def switch_ctrl_mode(self, code):
        """向 0x7FF 写 CTRL_MODE 寄存器（官方 write_motor_param 格式）"""
        frame = bytes([MOTOR_ID & 0xFF, (MOTOR_ID >> 8) & 0xFF, 0x55, CTRL_MODE_RID]) \
            + int(code).to_bytes(4, "little")
        self.send(0x7FF, frame)

    def control_cmd(self, mode_id, cmd):
        self.send(mode_id, bytes([0xFF] * 7 + [cmd]))

    def enable(self, mode_id):
        for _ in range(5):               # 官方例程连发 5 次
            self.control_cmd(mode_id, 0xFC)
            time.sleep(0.002)
        self.active_mode_id = mode_id

    def disable(self):
        if self.active_mode_id is not None:
            self.control_cmd(self.active_mode_id, 0xFD)
            self.active_mode_id = None

    def drain(self):
        """丢弃接收缓冲区里所有残留帧（模式切换的应答帧等）"""
        while self.bus.recv(0) is not None:
            pass

    def wait_feedback(self, timeout=0.5):
        t0 = time.time()
        while time.time() - t0 < timeout:
            msg = self.bus.recv(0.1)
            if is_feedback(msg):
                return parse_feedback(msg)
        return None

    def print_status(self, prefix, fb):
        pos, vel, tau, err, t_mos, t_rot = fb
        print(f"{prefix} 位置 {pos:+.3f}  速度 {vel:+.2f}  扭矩 {tau:+.2f}  "
              f"MOS {t_mos}℃  转子 {t_rot}℃  ERR={err}", flush=True)

    def close(self):
        self.disable()
        self.bus.shutdown()


def run_vel(m, vel, dur):
    print(f"切换到速度模式 (VEL_MODE)，目标速度 {vel:+.2f} rad/s"
          + (f"，持续 {dur} 秒" if dur else "，Ctrl+C 停止") + "...")
    m.switch_ctrl_mode(MODE_CODE["vel"])
    time.sleep(0.05)
    m.drain()          # 丢弃写寄存器的应答帧，防止被当成反馈
    m.enable(VEL_MODE_ID)
    fb = m.wait_feedback()
    if fb is None:
        print("!! 使能后没有反馈帧，检查接线和供电")
        return
    m.print_status("使能成功：", fb)

    t0 = time.time()
    next_tick = time.time()
    n = 0
    try:
        while True:
            t = time.time() - t0
            if dur and t > dur:
                break
            m.send(VEL_MODE_ID, struct.pack("<f", vel))
            msg = m.bus.recv(0)
            if is_feedback(msg) and n % 25 == 0:
                m.print_status(f"[{t:5.1f}s]", parse_feedback(msg))
            n += 1
            next_tick += DT
            time.sleep(max(0.0, next_tick - time.time()))
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C")
    print("停止发送指令，电机失能")


def run_pos(m, move, ramp, kp, kd):
    print(f"切换到位置模式 (MIT_MODE)，从当前位置转 {move:+.3f} rad，ramp {ramp}s...")
    m.switch_ctrl_mode(MODE_CODE["mit"])
    time.sleep(0.05)
    m.drain()          # 丢弃写寄存器的应答帧，防止被当成反馈
    m.enable(MIT_MODE_ID)
    fb = m.wait_feedback()
    if fb is None:
        print("!! 使能后没有反馈帧，检查接线和供电")
        return
    pos0 = fb[0]
    m.print_status("使能成功：", fb)
    if abs(pos0) > 11.0 or abs(pos0 + move) > 11.0:
        print(f"!! 警告：起始/目标位置接近 ±{P_MAX} rad 回绕边界，"
              "长距离移动请先断电重上电把位置归零附近，或改用 vel 模式")
    print(f"当前 {pos0:+.3f} rad → 目标 {pos0 + move:+.3f} rad，开始运动")

    hold_t = 1.0
    t0 = time.time()
    next_tick = time.time()
    n = 0
    try:
        while True:
            t = time.time() - t0
            if t > ramp + hold_t:
                break
            k = min(1.0, t / ramp)
            k = k * k * (3 - 2 * k)                     # smoothstep
            target = pos0 + move * k
            v_ff = (move / ramp) * 6 * k * (1 - k)      # 速度前馈
            m.send(MIT_MODE_ID, pack_mit(target, v_ff, kp, kd, 0.0))
            msg = m.bus.recv(0)
            if is_feedback(msg) and n % 25 == 0:
                fb = parse_feedback(msg)
                print(f"[{t:4.1f}s] 目标 {target:+.3f}  实际 {fb[0]:+.3f}  "
                      f"速度 {fb[1]:+.2f}  扭矩 {fb[2]:+.2f}  ERR={fb[3]}")
            n += 1
            next_tick += DT
            time.sleep(max(0.0, next_tick - time.time()))
        print("运动完成")
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C")


def run_read(m):
    """读取电机关键参数：MAX_SPD(6) PMAX(21) VMAX(22) TMAX(23)，均为 float"""
    names = {6: "MAX_SPD 最大速度", 21: "PMAX 位置满量程",
             22: "VMAX 速度满量程", 23: "TMAX 扭矩满量程"}
    for rid, name in names.items():
        m.send(0x7FF, bytes([MOTOR_ID & 0xFF, (MOTOR_ID >> 8) & 0xFF, 0x33, rid, 0, 0, 0, 0]))
        t0, val = time.time(), None
        while time.time() - t0 < 0.5:
            msg = m.bus.recv(0.1)
            if msg and len(msg.data) == 8 and msg.data[2] == 0x33 and msg.data[3] == rid:
                val = struct.unpack("<f", bytes(msg.data[4:8]))[0]   # 官方协议: 这几个 RID 都是 float
                break
        print(f"  RID {rid:2d} {name:18s} = {val if val is not None else '读取超时'}")
    print("对照: 脚本解析用 P_MAX=12.5 V_MAX=30 T_MAX=10（等比例缩放不一致会导致反馈偏差的倍数关系）")


def main():
    ap = argparse.ArgumentParser(
        description="达妙 DM4310 旋转控制：vel=固定角速度旋转 / pos=转到指定相对位置")
    sub = ap.add_subparsers(dest="mode", required=True)

    ap_vel = sub.add_parser("vel", help="以固定角速度持续旋转")
    ap_vel.add_argument("vel", type=float, help="角速度 rad/s，正反转由符号决定")
    ap_vel.add_argument("--dur", type=float, default=None,
                        help="持续秒数，默认一直转到 Ctrl+C")
    ap_vel.add_argument("--fast", action="store_true", help=f"解除 {VEL_CAP} rad/s 速度保护")

    ap_pos = sub.add_parser("pos", help="平滑旋转到相对当前位置的目标角度")
    ap_pos.add_argument("move", type=float, help="相对偏移 rad，如 1.0 或 -0.5")
    ap_pos.add_argument("--ramp", type=float, default=2.0, help="加速到目标的时间秒数（默认 2s）")
    ap_pos.add_argument("--kp", type=float, default=10.0, help="位置增益（默认 10）")
    ap_pos.add_argument("--kd", type=float, default=0.5, help="速度阻尼（默认 0.5）")

    sub.add_parser("read", help="读取电机参数（MAX_SPD/PMAX/VMAX/TMAX），电机无需使能")

    args = ap.parse_args()
    if args.mode == "vel" and not args.fast:
        if abs(args.vel) > VEL_CAP:
            ap.error(f"|vel| 超过保护上限 {VEL_CAP} rad/s，确认真需要请加 --fast")

    m = MotorBus()
    print("总线已打开")
    try:
        if args.mode == "vel":
            run_vel(m, args.vel, args.dur)
        elif args.mode == "read":
            run_read(m)
        else:
            run_pos(m, args.move, args.ramp, args.kp, args.kd)
    finally:
        m.close()
        print("电机已失能，总线已关闭")


if __name__ == "__main__":
    main()