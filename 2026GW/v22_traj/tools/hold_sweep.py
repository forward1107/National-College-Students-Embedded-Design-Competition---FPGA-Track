"""Static-hold sway sweep for the position loop (LKP / POSR / LPWM).

Goal: keep the arm parked at one spot, with the residual motion *fast and small*
instead of a slow 0.5-0.7 Hz wander. Each candidate is applied, measured for
SECONDS, and scored; runs that fall below MIN_BALANCE are reported as invalid so
a fall cannot masquerade as "less sway".

    python tools/hold_sweep.py COM18
"""
from __future__ import annotations
import json, math, subprocess, sys
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
ROOT = TOOLS.parent
OUT = ROOT.parent.parent / 'data' / 'hold_sweep'
SECONDS = 25.0
MIN_BALANCE = 0.95

BASE = {'LKP': 4000, 'POSR': 2, 'LPWM': 35, 'KV': 2700, 'EBSHIFT': 8}
CANDIDATES = [
    ('base',        {}),
    ('lkp6000_p8',  {'LKP': 6000, 'POSR': 8}),
    ('lkp8000_p8',  {'LKP': 8000, 'POSR': 8}),
    ('lkp6000_p8_l20', {'LKP': 6000, 'POSR': 8, 'LPWM': 20}),
    ('lkp4000_p16', {'POSR': 16}),
    ('lkp8000_p16_l20', {'LKP': 8000, 'POSR': 16, 'LPWM': 20}),
]


def py(*args) -> None:
    subprocess.run([sys.executable, *map(str, args)], cwd=ROOT, check=False,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def apply(cfg: dict) -> None:
    full = {**BASE, **cfg}
    cmd = [TOOLS / 'tune.py', '--port', PORT]
    for k, v in full.items():
        cmd += ['--set', k, str(v)]
    py(*cmd)


def measure(name: str, cfg: dict):
    path = OUT / f'{name}.jsonl'
    py(TOOLS / 'capture_fast.py', PORT, path, SECONDS)
    if not path.exists() or path.stat().st_size == 0:
        return None
    rows = [json.loads(l) for l in path.read_text(encoding='utf-8').splitlines() if l.strip()]
    if not rows:
        return None
    bal = [r for r in rows if r['phase'] == 3]
    frac = len(bal) / len(rows)
    if not bal:
        return dict(name=name, cfg=cfg, valid=False, balance=frac)
    arm = [r['arm_relative_deg'] for r in bal]
    ms = [r['time_ms'] for r in bal]
    duty = [r['duty_percent'] for r in bal]
    rod = [r['angle_error_deg'] for r in bal]
    n = len(arm)
    w = max(5, n // 20)
    ma = [sum(arm[max(0, i - w):i + w + 1]) / len(arm[max(0, i - w):i + w + 1]) for i in range(n)]
    det = [a - b for a, b in zip(arm, ma)]
    sd = math.sqrt(sum(x * x for x in det) / n)
    zc = sum(1 for a, b in zip(det, det[1:]) if (a > 0) != (b > 0))
    span = (ms[-1] - ms[0]) / 1000 or 1
    v = [(arm[i] - arm[i - 2]) / ((ms[i] - ms[i - 2]) / 1000) for i in range(2, n) if ms[i] > ms[i - 2]]
    stuck = 100 * sum(1 for x in v if abs(x) < 2) / max(1, len(v))

    def s(x):
        m = sum(x) / len(x)
        return math.sqrt(sum((t - m) ** 2 for t in x) / len(x))

    return dict(name=name, cfg=cfg, valid=frac >= MIN_BALANCE, balance=frac,
                mean=sum(arm) / n, std=sd, p2p=max(det) - min(det), hz=zc / 2 / span,
                duty_sd=s(duty), rod_sd=s(rod), rod_max=max(abs(x) for x in rod), stuck=stuck)


def main() -> None:
    global PORT
    PORT = sys.argv[1] if len(sys.argv) > 1 else 'COM18'
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for name, cfg in CANDIDATES:
        apply(cfg)
        r = measure(name, cfg)
        if r is None:
            print(f'{name:18s} 采集失败')
            continue
        r['cfg'] = cfg
        rows.append(r)
        if not r['valid']:
            print(f'{name:18s} 无效（平衡帧 {r["balance"]*100:.0f}%%）')
        else:
            print(f'{name:18s} 臂 {r["mean"]:+6.1f}  摆std {r["std"]:5.2f}  p2p {r["p2p"]:6.2f}  '
                  f'{r["hz"]:5.2f}Hz  duty_sd {r["duty_sd"]:5.2f}  杆sd {r["rod_sd"]:4.2f}/max {r["rod_max"]:4.2f}  '
                  f'卡住 {r["stuck"]:4.1f}%%')
    apply({})
    print('\n已恢复默认 LKP4000/POSR2/LPWM35/KV2700/EBSHIFT8')
    good = [r for r in rows if r['valid'] and r['stuck'] < 90]
    if good:
        fast_small = min(good, key=lambda r: (r['p2p'] / max(r['hz'], 0.01)))
        print(f"又快又小：{fast_small['name']}  p2p {fast_small['p2p']:.2f}  {fast_small['hz']:.2f}Hz  {fast_small['cfg']}")


if __name__ == '__main__':
    main()
