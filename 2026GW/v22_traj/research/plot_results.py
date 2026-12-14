"""Plot separate launch and moving-recovery windows from actual RTL traces."""
from pathlib import Path
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

R = Path(__file__).resolve().parents[1]
fig, axes = plt.subplots(3, 4, figsize=(16, 8), sharex=True)
signals = [('angle_cdeg', 100, 'Rod error (deg)'),
           ('rod_cdeg_s', 100, 'Rod speed (deg/s)'),
           ('duty_pm', 10, 'PWM request (%)')]
for scenario, (name, label) in enumerate([
    ('positive', '+180 deg, 12 V'), ('negative', '-175 deg, 12 V, 3% deadband')]):
    with (R / f'sim/build/sampled_{name}.csv').open() as f:
        data = list(csv.DictReader(f))
    for window, (offset, title) in enumerate([(0, 'First launch'), (15000, 'Moving fall recovery')]):
        col = scenario * 2 + window
        rows = [r for r in data if 0 <= int(r['ms'])-offset < 2500]
        t = [(int(r['ms'])-offset)/1000 for r in rows]
        # A fall starts while the supervisor still labels the frame BALANCE.
        # Recapture is the first BALANCE after the actual exit, not that label.
        exit_index = next(i for i, r in enumerate(rows) if r['phase']!='3')
        capture = next(t[i] for i in range(exit_index, len(rows)) if rows[i]['phase']=='3')
        for line, (key, scale, ylabel) in enumerate(signals):
            ax = axes[line, col]
            ax.plot(t, [float(r[key])/scale for r in rows], lw=1.15, color='#126782')
            # Shade every actual CATCH/BALANCE segment separately.
            start = 0
            for end in range(1, len(rows)+1):
                if end==len(rows) or rows[end]['phase']!=rows[start]['phase']:
                    phase = rows[start]['phase']
                    if phase in ('3', '4'):
                        ax.axvspan(t[start], t[end-1]+.001,
                                   color='#2a9d8f' if phase=='3' else '#f4a261', alpha=.15)
                    start = end
            ax.axhline(0, color='.5', lw=.6)
            ax.grid(alpha=.18)
            ax.set_xlim(0, 2.5)
            if col==0:
                ax.set_ylabel(ylabel)
        axes[0, col].set_title(f'{label}\n{title}; capture {capture:.3f} s', fontsize=10)
        axes[2, col].set_xlabel('Time from launch / fall (s)')
fig.suptitle('V20 fixed-point RTL with inherited nominal nonlinear plant — simulation only\n'
             '860 SPS angle (wrapped +/-180 deg), encoder/filter, 1 ms delay; orange=CATCH, green=BALANCE', fontsize=12)
fig.tight_layout(rect=(0, 0, 1, .92))
fig.savefig(R/'docs/V20_nominal_swing.png', dpi=150)
plt.close(fig)
