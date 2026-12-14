"""Feed the v22 telemetry to VOFA+ over UDP (FireWater, 10 float32 + inf tail).

Channel order sent to VOFA+:
  I0 angle_deg            摆杆角度
  I1 target_deg           平衡目标角
  I2 angle_error_deg      杆误差
  I3 velocity_deg_s       摆杆角速度  <- 固件里的"速度"
  I4 arm_relative_deg     转臂相对位置
  I5 arm_speed_deg_s      转臂角速度  <- 由图 I4 差分算出来（固件那个字段恒 0）
  I6 duty_percent         实际占空比
  I7 reference_deg        参考臂位（梯形/正弦整形后的目标，DIR 模式恒 0）
  I8 requested_percent    请求占空比
  I9 velocity_lp_deg_s    I3 的 5 Hz 低通版（看趋势用，抖动仍在真实信号里）

    python tools/vofa_feed.py COM18
"""
from __future__ import annotations
import socket, struct, sys, time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ai_protocol as a
from winserial import WindowsSerial

TAIL = b'\x00\x00\x80\x7f'          # +inf: frame terminator for FireWater
N = 10


class ArmSpeed:
    """Differentiate the arm position; the firmware's arm-velocity word is ~0."""

    def __init__(self) -> None:
        self.t = None
        self.pos = None
        self.v = 0.0

    def update(self, t_ms: int, pos_deg: float) -> float:
        if self.t is not None and self.pos is not None:
            dt = (t_ms - self.t) / 1000.0
            if 1e-4 < dt < 0.2:
                raw = (pos_deg - self.pos) / dt
                self.v += 0.25 * (raw - self.v)          # ~2 ms low pass at 65 Hz
        self.t, self.pos = t_ms, pos_deg
        return self.v


arm = ArmSpeed()


class LowPass:
    def __init__(self, a=0.08):
        self.a, self.y = a, 0.0

    def update(self, x: float) -> float:
        self.y += self.a * (x - self.y)
        return self.y


vel_lp = LowPass()


def channels(r):
    return (
        float(r.get('angle_deg', 0)),
        float(r.get('target_deg', 0)),
        float(r.get('angle_error_deg', 0)),
        float(r.get('velocity_deg_s', 0)),
        float(r.get('arm_relative_deg', 0)),
        arm.update(int(r.get('time_ms', 0)), float(r.get('arm_relative_deg', 0))),
        float(r.get('duty_percent', 0)),
        float(r.get('speed_reference_cdeg_s', 0)) / 100.0,   # = ref_shaped in this build
        float(r.get('requested_percent', 0)),
        vel_lp.update(float(r.get('velocity_deg_s', 0))),
    )


def main() -> None:
    port = sys.argv[1] if len(sys.argv) > 1 else 'COM18'
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dec = a.Decoder()
    n = 0
    ser = None
    try:
        while True:
            if ser is None:
                try:
                    ser = WindowsSerial(port)
                    dec = a.Decoder()
                    arm.reset()
                    vel_lp.reset()
                    print(f'{time.strftime("%H:%M:%S")} {port} 已连接，开始推送', flush=True)
                except OSError:
                    time.sleep(1.0)
                    continue
            try:
                chunk = ser.read()
            except OSError:
                print(f'{time.strftime("%H:%M:%S")} 串口断开（可能在烧写/复位），1 s 后重连', flush=True)
                try:
                    ser.close()
                except OSError:
                    pass
                ser = None
                time.sleep(1.0)
                continue
            if not chunk:
                continue
            for item in dec.feed(chunk):
                sock.sendto(struct.pack('<' + 'f' * N, *channels(item)) + TAIL, ('127.0.0.1', 1347))
                n += 1
    except KeyboardInterrupt:
        pass
    finally:
        if ser is not None:
            ser.close()
        sock.close()
        print(f'{n} frames -> VOFA+ 1347')


if __name__ == '__main__':
    main()
