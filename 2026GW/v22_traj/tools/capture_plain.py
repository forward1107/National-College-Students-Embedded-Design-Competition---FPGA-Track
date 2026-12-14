"""Plain v22 telemetry capture (no model-guard, no writes).

Reads the 80 Hz telemetry and appends one JSON object per frame, so the swing
can be analysed afterwards. The station's --tune path refuses this board's
user-tuned gains (the inherited model screen gives radius 1.0046), which is a
property of the model, not of the machine, so this recorder skips it.
"""
from __future__ import annotations
import io, json, sys, time
from pathlib import Path

sys.path.insert(0, r'E:\wujunjie\Desktop\test_lqr_AI_v22_encoder\tools')
from station import Link

KEYS = ('time_ms', 'phase', 'running', 'calibrated', 'fresh', 'angle_deg', 'target_deg',
        'angle_error_deg', 'velocity_deg_s', 'arm_relative_deg', 'arm_velocity_deg_s',
        'energy_percent', 'duty_percent', 'requested_percent', 'inner_integral_permille',
        'warnings_current', 'warnings_latched', 'adc')


def main() -> None:
    port = sys.argv[1] if len(sys.argv) > 1 else 'COM18'
    out = Path(sys.argv[2] if len(sys.argv) > 2 else 'captures/v22_swing/run.jsonl')
    seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 120.0
    out.parent.mkdir(parents=True, exist_ok=True)
    link = Link(port, io.StringIO())
    end = time.monotonic() + seconds
    n = 0
    try:
        with out.open('w', encoding='utf-8') as fh:
            while time.monotonic() < end:
                link.pump()
                r = link.latest
                if not r:
                    time.sleep(0.002)
                    continue
                fh.write(json.dumps({k: r.get(k) for k in KEYS}) + '\n')
                fh.flush()
                n += 1
                time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
        print(f'{n} frames -> {out}')


if __name__ == '__main__':
    main()
