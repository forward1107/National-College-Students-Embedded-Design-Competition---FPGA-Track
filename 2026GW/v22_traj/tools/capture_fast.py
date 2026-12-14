"""Fast v22/v22-traj telemetry recorder: WindowsSerial + Decoder, ~65 Hz, no drops.

station.Link's pump() dropped most frames on this build (3 frames/s), while a
direct Decoder feed reads 65 frames/s with zero CRC errors, so the recorder
talks to the serial port itself.

    python tools/capture_fast.py COM18 data/run.jsonl 25
"""
from __future__ import annotations
import json, sys, time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ai_protocol as a
from winserial import WindowsSerial

KEYS = ('time_ms', 'phase', 'running', 'calibrated', 'fresh', 'angle_deg', 'target_deg',
        'angle_error_deg', 'velocity_deg_s', 'arm_relative_deg', 'arm_velocity_deg_s',
        'energy_percent', 'duty_percent', 'requested_percent', 'speed_reference_cdeg_s',
        'inner_integral_permille', 'warnings_current', 'warnings_latched', 'adc',
        'position_error_cdeg', 'position_term_cdeg')


def main() -> None:
    port = sys.argv[1] if len(sys.argv) > 1 else 'COM18'
    out = Path(sys.argv[2] if len(sys.argv) > 2 else 'data/run.jsonl')
    seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 25.0
    out.parent.mkdir(parents=True, exist_ok=True)
    ser = WindowsSerial(port)
    dec = a.Decoder()
    end = time.monotonic() + seconds
    n = 0
    try:
        with out.open('w', encoding='utf-8') as fh:
            while time.monotonic() < end:
                chunk = ser.read()
                if not chunk:
                    continue
                for item in dec.feed(chunk):
                    fh.write(json.dumps({k: item.get(k) for k in KEYS}) + '\n')
                    n += 1
                fh.flush()
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        print(f'{n} frames -> {out}  (crc_errors {dec.crc_errors})')


if __name__ == '__main__':
    main()
