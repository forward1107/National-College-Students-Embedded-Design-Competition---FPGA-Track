"""Controlled sway sweep: one small parameter step at a time, with validity checks.

Each candidate is applied over serial, measured for SECONDS, then scored. A run
only counts when at least MIN_BALANCE of its frames are in BALANCE, so a fall can
no longer be mistaken for "less sway".

    python tools/sway_sweep.py COM18
"""
from __future__ import annotations
import json, math, subprocess, sys
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
ROOT = TOOLS.parent
OUT = ROOT.parent.parent / 'data' / 'sway_sweep'
SECONDS = 25.0
MIN_BALANCE = 0.95

CANDIDATES = [
    ('base',           {}),
    ('kv2800',         {'KV': 2800}),
    ('kv2900',         {'KV': 2900}),
    ('eb9',            {'EBSHIFT': 9}),
    ('kv2800_eb9',     {'KV': 2800, 'EBSHIFT': 9}),
    ('posr4',          {'POSR': 4}),
]
DEFAULT = {'KV': 2700, 'EBSHIFT': 8, 'LKP': 4000, 'POSR': 2, 'LPAD': 0}


def py(*args: str) -> None:
    subprocess.run([sys.executable, *args], cwd=ROOT, check=False,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def apply(params: dict) -> None:
    cmd = [str(TOOLS / 'tune.py'), '--port', PORT]
    for k, v in params.items():
        cmd += ['--set', k, str(v)]
    if len(cmd) > 4:
        py(*cmd)


def measure(name: str, params: dict) -> dict | None:
    path = OUT / f'{name}.jsonl'
    py(str(TOOLS / 'capture_fast.py'), PORT, str(path), str(SECONDS))
    if not path.exists() or path.stat().st_size == 0:
        return None
    rows = [json.loads(l) for l in path.read_text(encoding='utf-8').splitlines() if l.strip()]
    if not rows:
        return None
    bal = [r for r in rows if r['phase'] == 3]
    frac = len(bal) / len(rows)
    if not bal:
        return dict(name=name, params=params, valid=False, balance=frac)
    arm = [r['arm_relative_deg'] for r in bal]
    ms = [r['time_ms'] for r in bal]
    n = len(arm)
    w = max(5, n // 20)
    ma = [sum(arm[max(0, i - w):i + w + 1]) / len(arm[max(0, i - w):i + w + 1]) for i in range(n)]
    det = [a - b for a, b in zip(arm, ma)]
    sd = math.sqrt(sum(x * x for x in det) / n)
    zc = sum(1 for a, b in zip(det, det[1:]) if (a > 0) != (b > 0))
    span = (ms[-1] - ms[0]) / 1000 or 1
    duty = [r['duty_percent'] for r in bal]
    dm = sum(duty) / len(duty)
    rod = [r['angle_error_deg'] for r in bal]
    rm = sum(rod) / len(rod)
    return dict(
        name=name, params=params, valid=frac >= MIN_BALANCE, balance=frac,
        mean=sum(arm) / n, std=sd, p2p=max(det) - min(det), hz=zc / 2 / span,
        duty_sd=math.sqrt(sum((d - dm) ** 2 for d in duty) / len(duty)),
        rod_sd=math.sqrt(sum((x - rm) ** 2 for x in rod) / len(rod)),
    )


def main() -> None:
    global PORT
    PORT = sys.argv[1] if len(sys.argv) > 1 else 'COM18'
    OUT.mkdir(parents=True, exist_ok=True)
    results = []
    for name, params in CANDIDATES:
        apply({**DEFAULT, **params} if name != 'base' else DEFAULT)
        r = measure(name, params)
        if r is None:
            print(f'{name:12s} 采集失败')
            continue
        results.append(r)
        if not r['valid']:
            print(f'{name:12s} 无效（平衡帧 {r["balance"]*100:.0f}%% < 95%%）')
        else:
            print(f'{name:12s} 臂均值 {r["mean"]:+7.1f}  摆 std {r["std"]:5.2f}  p2p {r["p2p"]:6.2f}  '
                  f'{r["hz"]:5.2f} Hz  duty sd {r["duty_sd"]:5.2f}  杆 sd {r["rod_sd"]:5.2f}')
    apply(DEFAULT)
    print('\n已恢复默认：KV 2700 / EBSHIFT 8 / LKP 4000 / POSR 2')
    good = [r for r in results if r['valid']]
    if good:
        best = min(good, key=lambda r: (r['p2p'], r['duty_sd']))
        print(f"最佳：{best['name']}  p2p {best['p2p']:.2f}  duty sd {best['duty_sd']:.2f}  "
              f"{best['hz']:.2f} Hz  参数 {best['params']}")


if __name__ == '__main__':
    main()
