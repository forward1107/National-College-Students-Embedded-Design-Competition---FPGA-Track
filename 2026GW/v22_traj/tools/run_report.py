"""RUN-block report for an L20 capture. No plotting, no serial, numpy only.

Usage:
  python tools/run_report.py --capture captures/v20_tune_A
  python tools/run_report.py --capture captures/v19_tune_A/telemetry.csv --window 20

Prints, per RUN block: phase timeline, SWING energy peak, CATCH entry
condition and outcome, BALANCE duration and 20s window metrics from
station.metrics. Screening numbers only: 80Hz telemetry is not an
absolute angle-accuracy measurement.
"""
from __future__ import annotations
import argparse, csv, json
from pathlib import Path
from collections import Counter
import numpy as np
from station import metrics

PHASE = {0: 'IDLE', 1: 'ARMED', 2: 'SWING', 3: 'BALANCE', 4: 'CATCH', 5: 'FAULT'}
NUM = ('time_ms', 'angle_error_deg', 'arm_relative_deg', 'duty_percent', 'inner_integral_percent',
       'velocity_deg_s', 'arm_velocity_deg_s', 'energy_percent', 'requested_percent')
FLAG = ('running', 'fresh', 'saturated', 'sensor_gap', 'prediction_only')


def _conv(row):
    for n in NUM:
        if row.get(n) not in (None, ''):
            row[n] = float(row[n])
    for n in FLAG:
        if n in row:
            row[n] = row[n] in (True, 'True', '1', 1)
    if row.get('phase') not in (None, ''):
        row['phase'] = int(float(row['phase']))
    return row


def load(path: Path):
    rows = []
    if path.is_dir():
        src = path / 'telemetry.jsonl'
        with src.open(encoding='utf-8') as f:
            for line in f:
                try:
                    r = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if r.get('type') == 'telemetry':
                    rows.append(_conv(r))
    else:
        with path.open(encoding='utf-8-sig') as f:
            for r in csv.DictReader(f):
                if r.get('type') not in (None, '', 'telemetry'):
                    continue
                rows.append(_conv(r))
    rows.sort(key=lambda r: r['time_ms'])
    return rows


def blocks(rows):
    out, cur, last = [], [], None
    for r in rows:
        if not r.get('running') or (last is not None and r['time_ms'] < last):
            if cur:
                out.append(cur)
            cur, last = [], None
            continue
        cur.append(r)
        last = r['time_ms']
    if cur:
        out.append(cur)
    return out


def segments(block):
    seg, cur, ph = [], [], block[0].get('phase', 0)
    for r in block:
        p = r.get('phase', 0)
        if p != ph:
            seg.append((ph, cur))
            cur, ph = [], p
        cur.append(r)
    if cur:
        seg.append((ph, cur))
    return seg


def settle_estimate(rows, seta=2.0, setv=15.0, setw=30.0, setp=10.0, fc=0.6):
    """Reproduce the optional low-passed convergence test from telemetry.

    The shipped flag compares 1ms speeds, which this rig can never hold for
    SETMS because of a real ~11Hz rod vibration. This mirrors the alternative
    rule: 0.6Hz IIR on the speeds, then the same thresholds. Screening only.
    """
    if len(rows) < 50:
        return None
    t = np.array([r['time_ms'] for r in rows], float) / 1000.0
    dt = float(np.median(np.diff(t)))
    if dt <= 0:
        return None
    a = 1 - np.exp(-2 * np.pi * fc * dt)
    vs = ws = 0.0
    ok = []
    for r in rows:
        vs += a * (r.get('velocity_deg_s', 0) - vs)
        ws += a * (r.get('arm_velocity_deg_s', 0) - ws)
        ok.append(abs(r.get('angle_error_deg', 0)) <= seta and abs(vs) <= setv
                  and abs(ws) <= setw and abs(r.get('position_error_deg', 0)) <= setp
                  and not r.get('saturated') and not r.get('lqr_position_limited'))
    best = run = 0
    for x in ok:
        run = run + 1 if x else 0
        best = max(best, run)
    return dict(firmware_pct=100 * np.mean([1 if r.get('converged') else 0 for r in rows]),
                filtered_pct=100 * float(np.mean(ok)), longest_ms=best * dt * 1000)


def report(block, index, window):
    t0, t1 = block[0]['time_ms'], block[-1]['time_ms']
    print(f'\n=== RUN block {index}: {t0}..{t1} ms  ({(t1 - t0) / 1000:.2f} s, {len(block)} frames) ===')
    seg = segments(block)
    print('phase timeline:')
    for ph, rows in seg:
        dt = (rows[-1]['time_ms'] - rows[0]['time_ms']) / 1000
        print(f'  {PHASE.get(ph, ph):8s} {dt:7.2f} s  frames={len(rows):5d} '
              f'|err|max={max(abs(r.get("angle_error_deg", 0)) for r in rows):7.2f} deg')

    for ph, rows in seg:
        if ph == 2:
            e = [r.get('energy_percent', 0) for r in rows]
            sat = np.mean([1 if r.get('saturated') else 0 for r in rows])
            print(f'  SWING energy: peak={max(e):.0f}% last={e[-1]:.0f}% saturated={sat * 100:.0f}%')
        elif ph == 4:
            a, b = rows[0], rows[-1]
            ok = next((True for r in rows if r.get('phase') == 4), False)
            print(f'  CATCH entry: err={a.get("angle_error_deg", 0):+.2f}deg '
                  f'rod_v={a.get("velocity_deg_s", 0):+.1f}deg/s '
                  f'arm_v={a.get("arm_velocity_deg_s", 0):+.1f}deg/s')
            print(f'  CATCH exit : err={b.get("angle_error_deg", 0):+.2f}deg '
                  f'rod_v={b.get("velocity_deg_s", 0):+.1f}deg/s')
        elif ph == 3:
            e = [abs(r.get('angle_error_deg', 0)) for r in rows]
            arm = [r.get('arm_relative_deg', 0) for r in rows]
            sat = np.mean([1 if r.get('saturated') else 0 for r in rows])
            print(f'  BALANCE: duration={(rows[-1]["time_ms"] - rows[0]["time_ms"]) / 1000:.2f} s '
                  f'|err|max={max(e):.2f}deg arm_span={max(arm) - min(arm):.1f}deg '
                  f'saturated={sat * 100:.0f}%')
            s = settle_estimate(rows)
            if s:
                print(f'  settle: firmware converged={s["firmware_pct"]:.1f}% of frames; '
                      f'low-passed criterion (0.6Hz, SETA 2.0 SETV 15 SETW 30 SETP 10) '
                      f'={s["filtered_pct"]:.1f}%, longest run={s["longest_ms"]:.0f} ms')

    bal = [r for r in block if r.get('phase') == 3]
    if len(bal) >= 20:
        start, wins = bal[0]['time_ms'], []
        while start + window * 1000 <= bal[-1]['time_ms']:
            part = [r for r in bal if start <= r['time_ms'] < start + window * 1000]
            if len(part) >= 20:
                m = metrics(part)
                wins.append(m)
                print(f'  win {start - bal[0]["time_ms"]:>6.0f} ms valid={int(m["valid"])} '
                      f'std={m["angle_std_deg"]:.2f} peak={m["angle_peak_deg"]:.2f} '
                      f'arm_span={m["arm_span_deg"]:.1f} drift={m["arm_drift_deg_s"]:+.2f} '
                      f'pwm_step={m["pwm_step_rms_percent"]:.2f} score={m["score"]:.2f}')
            start += window * 1000
        if wins:
            good = [w for w in wins if w['valid']]
            if good:
                print(f'  -> {len(good)}/{len(wins)} valid windows, '
                      f'mean score={np.mean([w["score"] for w in good]):.2f}, '
                      f'mean arm_span={np.mean([w["arm_span_deg"] for w in good]):.1f}deg')
    else:
        print(f'  BALANCE too short for a {window:.0f}s window ({len(bal)} frames)')

    warn = Counter(r.get('warnings_current', 0) for r in block)
    nz = {k: v for k, v in warn.items() if k}
    gaps = sum(1 for r in block if r.get('sensor_gap'))
    print(f'  warnings: {nz if nz else "none"}  sensor_gap frames={gaps}  '
          f'fresh=0 frames={sum(1 for r in block if not r.get("fresh", True))}')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture', required=True)
    p.add_argument('--window', type=float, default=20.0)
    p.add_argument('--min-frames', type=int, default=40)
    p.add_argument('--top', type=int, default=5)
    a = p.parse_args()
    rows = load(Path(a.capture))
    if not rows:
        raise SystemExit('no telemetry rows found')
    bl = blocks(rows)
    keep = [b for b in bl if len(b) >= a.min_frames]
    print(f'rows={len(rows)} run_blocks={len(bl)} kept(>={a.min_frames}f)={len(keep)} '
          f'span={(rows[-1]["time_ms"] - rows[0]["time_ms"]) / 1000:.1f} s')
    if not keep:
        print('no usable RUN block yet (D11 not pressed, or runs shorter than --min-frames)')
        raise SystemExit(0)
    keep.sort(key=len, reverse=True)
    for i, b in enumerate(keep[:a.top], 1):
        report(b, i, a.window)


if __name__ == '__main__':
    main()
