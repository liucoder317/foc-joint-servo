#!/usr/bin/env python3
"""G431 单位置闭环裸轴验收。仅 monitor 不发帧，运动前确认轴可自由转动。"""

import argparse
import ctypes
import math
import struct
import time


PCAN_USBBUS1 = 0x51
PCAN_BAUD_500K = 0x001C
PCAN_MESSAGE_STANDARD = 0x00
QRCVEMPTY = 0x20
BUSOFF = 0x10
BUS_ERRORS = 0x04 | 0x08 | BUSOFF | 0x40000  # LIGHT / HEAVY / OFF / PASSIVE
TX_FULL = 0x01 | 0x80

ESTOP, SAFE_DISABLE = b'\x01\x00', b'\x02\x00'
ENABLE, DISABLE, QUICK_STOP, FAULT_RESET, SET_MODE = 1, 2, 3, 4, 6
IDLE, ENABLED, STOPPING, LATCHED = 1, 3, 4, 5
STATES = ('INIT', 'IDLE', 'HOMING', 'OP_ENABLED', 'QUICK_STOP', 'FAULT_LATCHED')
LINK_FAULTS = (0x0C, 0x0E)
POS_PERIOD = 0.005
HB_PERIOD = 0.100
BAND_MRAD = 15
SPREAD_MRAD = 10
STILL_RAD_S = 5 * math.tau / 60


def control(cmd):
    if cmd not in (ENABLE, DISABLE, QUICK_STOP, FAULT_RESET, SET_MODE):
        raise ValueError('非法管理命令')
    return struct.pack('<BBI2x', cmd, 5 if cmd == SET_MODE else 0, 0)


def position(seq, mrad, crad_s):
    if abs(mrad) > 1000000 or (crad_s != 0 and not 10 <= crad_s <= 20944):
        raise ValueError('0x401 位置或速度越界')
    return struct.pack('<BBiH', seq, 0x10, mrad, crad_s)


def valid_fault(code):
    return 0 <= code <= 0x0F or code == 0xFF


class Feedback:
    """保持协议整数单位，避免在验收门限处引入浮点舍入误差。"""

    def __init__(self, data):
        if len(data) != 8:
            raise ValueError(f'0x181 DLC 错误 {data.hex()}')
        head, self.fault, self.pos, self.vel, self.iq = struct.unpack('<BBhhh', data)
        self.seq, self.state = head >> 4, head & 15
        if self.state >= len(STATES) or not valid_fault(self.fault):
            raise ValueError(f'0x181 状态或故障码错误 {data.hex()}')

    def __str__(self):
        return (f'seq={self.seq:2d} state={self.state}({STATES[self.state]}) '
                f'fault=0x{self.fault:02X} pos={self.pos/1000:+.3f} rad '
                f'vel={self.vel/100:+.2f} rad/s Iq={self.iq/1000:+.3f} A')


def emcy(data):
    if len(data) != 4:
        raise ValueError(f'EMCY DLC 错误 {data.hex()}')
    code, severity, aux = struct.unpack('<BBH', data)
    if not code or not valid_fault(code) or severity != (1 if code == 9 else 2):
        raise ValueError(f'EMCY 故障码或等级错误 {data.hex()}')
    print(f'EMCY 0x081 fault=0x{code:02X} severity={severity} aux=0x{aux:04X}', flush=True)
    return code


class Message(ctypes.Structure):
    _fields_ = [('ID', ctypes.c_uint32), ('MSGTYPE', ctypes.c_uint8),
                ('LEN', ctypes.c_uint8), ('DATA', ctypes.c_uint8 * 8)]


class Timestamp(ctypes.Structure):
    _fields_ = [('millis', ctypes.c_uint32), ('overflow', ctypes.c_uint16),
                ('micros', ctypes.c_uint16)]

    def us(self):
        return ((self.overflow << 32) + self.millis) * 1000 + self.micros


class Pcan:
    def __init__(self):
        try:
            dll = ctypes.windll.LoadLibrary('PCANBasic.dll')
        except (AttributeError, OSError) as exc:
            raise RuntimeError('无法加载 PCANBasic.dll，请检查 Windows 驱动及 DLL 与 Python 位数') from exc
        self.dll = dll
        byte, word, dword = ctypes.c_uint8, ctypes.c_uint16, ctypes.c_uint32
        msg = ctypes.POINTER(Message)
        dll.CAN_Initialize.argtypes = [word, word, byte, dword, word]
        dll.CAN_Uninitialize.argtypes = [word]
        dll.CAN_Read.argtypes = [word, msg, ctypes.POINTER(Timestamp)]
        dll.CAN_Write.argtypes = [word, msg]
        dll.CAN_GetErrorText.argtypes = [dword, word, ctypes.c_char_p]
        for fn in (dll.CAN_Initialize, dll.CAN_Uninitialize, dll.CAN_Read,
                   dll.CAN_Write, dll.CAN_GetErrorText):
            fn.restype = dword
        self.opened = False
        self.disconnect_test = False
        self.tx_blocked = False
        self.recover_at = None

    def check(self, status, action):
        if status:
            buf = ctypes.create_string_buffer(256)
            self.dll.CAN_GetErrorText(status, 0x09, buf)
            raise RuntimeError(f'{action} (PCAN 0x{status:08X}) {buf.value.decode("ascii", "replace")}')

    def open(self):
        rc = self.dll.CAN_Initialize(PCAN_USBBUS1, PCAN_BAUD_500K, 0, 0, 0)
        self.check(rc, '打开 USBBUS1 500 kbit/s 失败，请先断开或关闭 PCAN-View，检查 USB 和驱动')
        self.opened = True

    def close(self):
        rc = self.dll.CAN_Uninitialize(PCAN_USBBUS1)
        self.opened = False
        self.check(rc, '释放 PCAN 失败')

    def write(self, can_id, data):
        msg = Message(can_id, PCAN_MESSAGE_STANDARD, len(data))
        msg.DATA[:len(data)] = data
        rc = self.dll.CAN_Write(PCAN_USBBUS1, ctypes.byref(msg))
        if rc and self.disconnect_test and not rc & ~(BUS_ERRORS | TX_FULL):
            self.tx_blocked = True  # 断线时不可继续向驱动积压位置指令
            return
        self.check(rc, f'发送 0x{can_id:03X} 失败')

    def recover_adapter(self):
        # 仅在停止发送后恢复 PCAN 适配器，绝不向 G431 发 FAULT_RESET 或重新使能。
        if self.recover_at is not None and time.perf_counter() >= self.recover_at:
            self.close()
            self.open()
            self.recover_at = None

    def read(self):
        msg, stamp = Message(), Timestamp()
        rc = self.dll.CAN_Read(PCAN_USBBUS1, ctypes.byref(msg), ctypes.byref(stamp))
        if rc == QRCVEMPTY:
            return None
        if rc and self.disconnect_test and not rc & ~(BUS_ERRORS | QRCVEMPTY):
            self.tx_blocked = True
            if rc & BUSOFF and self.recover_at is None:
                self.recover_at = time.perf_counter() + 0.2
            return None
        self.check(rc, '读取 PCAN 失败')
        if msg.MSGTYPE != PCAN_MESSAGE_STANDARD or msg.ID not in (0x181, 0x081):
            return ()
        if msg.LEN > 8:
            raise ValueError(f'0x{msg.ID:03X} 非法 DLC={msg.LEN}')
        return msg.ID, bytes(msg.DATA[:msg.LEN]), stamp.us()


class Bench:
    def __init__(self, bus, vel):
        self.bus = bus
        self.vel = round(vel * 100)
        self.seq = self.hb = self.peak = 0
        self.next_pos = self.next_hb = self.last_pos = 0.0
        self.last_rx = time.perf_counter()
        self.last = None
        self.stamp = None
        self.gaps = 0
        self.reconnect_seen_latch = False
        self.reconnect_stale = 0
        self.reconnect_first_ts = None

    def receive(self, mode='motion'):
        """每次发送前先处理队列内所有反馈。拔线后的观察阶段只读。"""
        for _ in range(512):
            frame = self.bus.read()
            if frame is None:
                return
            if not frame:
                continue
            can_id, data, stamp = frame
            if can_id == 0x081:
                code = emcy(data)
                if mode == 'monitor' or (mode == 'reconnect' and code in LINK_FAULTS):
                    continue
                raise RuntimeError('收到 EMCY，终止运动')
            fb = Feedback(data)
            self.last_rx = time.perf_counter()
            if mode == 'reconnect':
                if not self.reconnect_seen_latch:
                    if self.reconnect_first_ts is None:
                        self.reconnect_first_ts = stamp
                    # STM32G4 FDCAN 3 槽硬件 TX FIFO 开启自动重传，拔线前滞留的旧 0x181 可能在重连首 50 ms 内先吐出。
                    if (fb.state != LATCHED or fb.fault not in LINK_FAULTS):
                        if self.reconnect_stale < 3 and (stamp - self.reconnect_first_ts) <= 50000:
                            self.reconnect_stale += 1
                            print(f'跳过重连首窗硬件 TX FIFO 滞留旧帧 ({self.reconnect_stale}/3) {fb}', flush=True)
                            self.last, self.stamp = fb, stamp
                            continue
                        raise RuntimeError(f'重连后未进入故障锁存 {fb}')
                    self.reconnect_seen_latch = True
                if self.last is None or self.last.state != LATCHED or self.last.fault != fb.fault:
                    print(f'重连故障反馈 {fb}', flush=True)
                if fb.state != LATCHED or fb.fault not in LINK_FAULTS:
                    raise RuntimeError(f'重连后未持续锁存 {fb}')
            elif mode != 'monitor':
                if fb.state == LATCHED or fb.fault:
                    raise RuntimeError(f'故障，停止运动 {fb}')
                if fb.pos in (-32768, 32767):
                    raise RuntimeError(f'位置反馈可能饱和 {fb}')
            if self.last and fb.seq != (self.last.seq + 1) % 16:
                self.gaps += 1
            self.last, self.stamp = fb, stamp
            self.peak = max(self.peak, abs(fb.iq))
            yield fb
        raise RuntimeError('接收队列持续拥塞')

    def wait_state(self, expected, allowed=()):
        deadline = time.perf_counter() + 0.5
        while time.perf_counter() < deadline:
            seen = False
            for fb in self.receive():
                if fb.state != expected and fb.state not in allowed:
                    raise RuntimeError(f'状态异常 {fb}')
                seen = fb.state == expected
            if seen:
                return self.last
            time.sleep(0.001)
        raise RuntimeError(f'等待 {STATES[expected]} 超时，最后反馈 {self.last}')

    def enable(self):
        self.wait_state(IDLE)
        self.bus.write(0x301, control(SET_MODE))
        self.wait_state(IDLE)  # 等待冷启动播种后的反馈
        self.bus.write(0x301, control(ENABLE))
        return self.wait_state(ENABLED, (IDLE,))

    def send_due(self, target):
        now = time.perf_counter()
        if self.bus.tx_blocked:
            return
        if target is not None and now >= self.next_pos:
            if self.last_pos and now - self.last_pos >= 0.050:
                raise RuntimeError('主机位置发送中断达到 50 ms，禁止追发')
            self.bus.write(0x401, position(self.seq, target, self.vel))
            self.last_pos = time.perf_counter()
            self.seq = (self.seq + 1) % 256
            self.next_pos += POS_PERIOD
            if self.next_pos <= now:  # 跳过错过的周期，禁止成串补发
                self.next_pos = now + POS_PERIOD
        if now >= self.next_hb and not self.bus.tx_blocked:
            self.bus.write(0x700, bytes((ENABLED, self.hb)))
            self.hb = (self.hb + 1) % 256
            self.next_hb += HB_PERIOD
            if self.next_hb <= now:
                self.next_hb = now + HB_PERIOD

    def drive(self, target, duration=None, log=None):
        # 先排空上一个目标的反馈，稳定窗从新指令发出后开始。
        start = time.perf_counter()
        limit = duration or (4.0 + abs(target - self.last.pos) / (10 * self.vel))
        first = self.last_pos
        stable = previous = None
        gaps = self.gaps
        while True:
            for fb in self.receive():
                if fb.state != ENABLED:
                    raise RuntimeError(f'意外退出位置闭环 {fb}')
                if self.last_pos == first:
                    continue
                if log is not None:
                    log.append((self.last_rx, target, fb))
                if duration is None:
                    # 使用 PCAN 接收时间戳，主机暂停或批量出队不能冒充持续到位。
                    if (previous is None or self.gaps != gaps or
                            not 0 < self.stamp - previous <= 10000):
                        stable = None
                    previous, gaps = self.stamp, self.gaps
                    if abs(fb.pos - target) > BAND_MRAD or abs(fb.vel) / 100 >= STILL_RAD_S:
                        stable = None
                    elif stable is None:
                        stable = self.stamp
                    elif self.stamp - stable >= 100000:
                        return fb.pos
            now = time.perf_counter()
            if now - self.last_rx > 0.050:
                raise RuntimeError('运动中超过 50 ms 无反馈')
            if now - start >= limit:
                if duration is not None and self.last_pos != first:
                    return self.last.pos
                raise RuntimeError(f'目标 {target/1000:.3f} rad 未按期稳定，最后反馈 {self.last}')
            self.send_due(target)
            time.sleep(0.0005)

    def monitor(self):
        start = time.perf_counter()
        count = 0
        while time.perf_counter() - start < 2:
            for fb in self.receive('monitor'):
                print(fb)
                count += 1
            time.sleep(0.001)
        print(f'0x181 共 {count} 帧，实测 {count/(time.perf_counter()-start):.2f} Hz')
        if not count:
            raise RuntimeError('未收到 0x181，请检查接线、波特率及从站供电')

    def step1(self):
        log = []
        start = time.perf_counter()
        for target in (0, 1000):
            self.drive(target, 1.5, log)
        self.disable()
        for stamp, target, fb in log:
            print(f'{stamp-start:.3f} s target={target/1000:.3f} rad '
                  f'err={(fb.pos-target)/1000:+.3f} rad {fb}')
        print(f'峰值 |Iq|={self.peak/1000:.3f} A，封波反馈 {self.last}')

    def disable(self):
        self.bus.write(0x301, control(DISABLE))
        self.wait_state(IDLE, (ENABLED, STOPPING))

    def repeat(self, target, cycles):
        self.drive(0)  # 预定位不计入回程样本
        far, home = [], []
        for i in range(cycles):
            far.append(self.drive(target))
            home.append(self.drive(0))
            print(f'第 {i+1}/{cycles} 轮 目标端 {far[-1]/1000:+.3f} rad '
                  f'误差 {(far[-1]-target)/1000:+.3f} rad，零端 {home[-1]/1000:+.3f} rad '
                  f'误差 {home[-1]/1000:+.3f} rad', flush=True)
        self.disable()
        error = max(max(abs(p-target) for p in far), max(map(abs, home)))
        spans = [max(points) - min(points) for points in (far, home)]
        print(f'最大稳态绝对误差 {error/1000:.3f} rad (<=0.015)，目标端/零端极差 '
              f'{spans[0]/1000:.3f}/{spans[1]/1000:.3f} rad (均 <=0.010)，'
              f'峰值 |Iq|={self.peak/1000:.3f} A，反馈滚码不连续 {self.gaps} 次')
        if error > BAND_MRAD or max(spans) > SPREAD_MRAD or self.gaps:
            raise RuntimeError('位置精度、重复性或反馈连续性未通过')
        if cycles == 10 and target == 12566:
            print('10 轮反馈侧精度通过')
        else:
            print('自定义工况完成，不计作标准 10 轮验收')

    def timeout(self):
        self.drive(self.last.pos)
        start = self.last_pos
        stop = idle = None
        while time.perf_counter() - start < 1.0:
            for fb in self.receive():
                elapsed = (self.last_rx - start) * 1000
                if fb.state == STOPPING and idle is None:
                    if stop is None:
                        stop = elapsed
                        print(f'QUICK_STOP {stop:.2f} ms')
                elif fb.state == IDLE and stop is not None:
                    if idle is None:
                        idle = elapsed
                        print(f'IDLE {idle:.2f} ms')
                elif fb.state != ENABLED or stop is not None:
                    raise RuntimeError(f'超时状态顺序异常 {fb}')
            if time.perf_counter() - self.last_rx > 0.050:
                raise RuntimeError('超时验收期间反馈断流')
            self.send_due(None)
            time.sleep(0.001)
        if idle is None:
            raise RuntimeError('1 s 内未观察到 QUICK_STOP -> IDLE')
        self.disable()
        print('心跳保活通过，1 s 内 fault=0x00，未锁存')

    def unplug(self):
        self.drive(0)
        print('已稳在 0 rad，请拔掉 CAN 线，保留 PCAN-USB 连接和从站供电。', flush=True)
        self.bus.disconnect_test = True
        deadline = time.perf_counter() + 60
        while time.perf_counter() - self.last_rx <= 0.150:
            for fb in self.receive():
                if fb.state != ENABLED:
                    raise RuntimeError(f'拔线前意外退出闭环 {fb}')
            now = time.perf_counter()
            if now > deadline:
                raise RuntimeError('等待拔线超时')
            if now - self.last_rx <= 0.050:
                self.send_due(0)
            time.sleep(0.0005)
        print('超过 150 ms 无反馈，保持断开至满 0.5 s 后请插回 CAN 线。', flush=True)
        deadline = time.perf_counter() + 60
        first = previous = None
        while True:
            if first is None:
                if time.perf_counter() > deadline:
                    raise RuntimeError('等待插回 CAN 线超时')
                self.bus.recover_adapter()
            for fb in self.receive('reconnect'):
                if first is None:
                    first = self.stamp
                    print('开始连续观察 2 s', flush=True)
                elif not 0 < self.stamp - previous <= 50000:
                    raise RuntimeError('重连后反馈时间戳异常或间隔超过 50 ms')
                previous = self.stamp
                if self.stamp - first >= 2000000:
                    print(f'锁存保持通过，未自动重启 {fb}')
                    return
            if first is not None and time.perf_counter() - self.last_rx > 0.050:
                raise RuntimeError('重连后反馈再次中断')
            time.sleep(0.001)


def run(args):
    bus = Pcan()
    bench = Bench(bus, args.vel)
    complete = False
    try:
        bus.open()
        if args.command == 'monitor':
            bench.monitor()
        else:
            bench.enable()
            if args.command == 'repeat':
                bench.repeat(round(args.target * 1000), args.cycles)
            else:
                getattr(bench, args.command)()
        complete = True
    finally:
        if bus.opened:
            try:
                if args.command != 'monitor' and not complete:
                    bus.disconnect_test = False
                    for can_id, data in ((0x301, control(DISABLE)), (0x000, SAFE_DISABLE)):
                        try:
                            bus.write(can_id, data)
                        except (Exception, KeyboardInterrupt) as exc:
                            print(f'警告：0x{can_id:03X} 封波发送失败，请立即确认硬件安全。{exc}')
            finally:
                try:
                    bus.close()
                except Exception as exc:
                    if complete:
                        raise
                    print(f'警告：通道释放失败 {exc}')


def main():
    parser = argparse.ArgumentParser(description='G431 裸轴 CAN 验收，PCAN-USB 1，500 kbit/s。仅 monitor 不发帧。',
                                     epilog='位置为上电基准下的绝对值。运动前确认行程和急停，异常时尝试广播安全封波。')
    parser.set_defaults(vel=5.0)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('monitor', help='只读监听 2 s')
    step = commands.add_parser('step1', help='首动 0 -> +1 rad，各 1.5 s')
    repeat = commands.add_parser('repeat', help='往返定位精度与重复性')
    for sub, default in ((step, 5.0), (repeat, 15.0)):
        sub.add_argument('--vel', type=float, default=default, help=f'限速 rad/s，默认 {default}')
    repeat.add_argument('--target', type=float, default=12.566, help='非零目标 rad，默认 +12.566')
    repeat.add_argument('--cycles', type=int, default=10, help='往返次数，默认 10')
    commands.add_parser('timeout', help='保持当前位置，停发位置帧，心跳保活 1 s')
    commands.add_parser('unplug', help='定位到 0 rad 后人工拔插 CAN 线，观察锁存 2 s')
    args = parser.parse_args()
    if not 0.10 <= args.vel <= 209.44:
        parser.error('--vel 应在 0.10..209.44 rad/s')
    if args.command == 'repeat':
        if args.cycles < 1:
            parser.error('--cycles 必须为正整数')
        if not 0.001 <= abs(args.target) <= 32.766:
            parser.error('--target 幅值应在 0.001..32.766 rad，避免反馈饱和')
    try:
        run(args)
    except KeyboardInterrupt:
        print('用户中止，请确认硬件已封波。')
        return 130
    except (RuntimeError, ValueError, OSError, AttributeError) as exc:
        print(f'失败：{exc}')
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
