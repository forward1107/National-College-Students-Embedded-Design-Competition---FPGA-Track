"""Extend the V18 capture bridge for swing-up tuning.

1. Adds phase / mode / energy_percent to the CSV so the swing-up energy ramp is
   measurable (the energy proxy is the single most useful swing diagnostic).
2. Scopes the "bounded envelope" write gate to the LQR balance phase only.
   During swing the rod error is by design far larger than 8 degrees, so the old
   gate would have refused every swing-up parameter write exactly when it is
   needed. LQR writes remain guarded.
"""
from __future__ import annotations

import pathlib
import sys

P = pathlib.Path(__file__).resolve().parents[1] / 'tools/bridge.py'

OLD_FIELDS = "              'warnings_current', 'cfg_revision', 'position_error_deg')"
NEW_FIELDS = ("              'warnings_current', 'cfg_revision', 'position_error_deg',\n"
              "              'phase', 'mode', 'energy_percent')")

OLD_GATE = ("        if r['running'] and (not r['fresh'] or abs(r['angle_error_deg']) > 8 "
            "or abs(r['arm_relative_deg']) > 120):")
NEW_GATE = ("        # Swing-up parameters must stay writable while the rod is still swinging,\n"
            "        # so the bounded envelope only guards the LQR balance phase (phase 3).\n"
            "        in_balance = r.get('phase') == 3\n"
            "        if r['running'] and in_balance and (not r['fresh'] "
            "or abs(r['angle_error_deg']) > 8 or abs(r['arm_relative_deg']) > 120):")


def main() -> None:
    text = P.read_text(encoding='utf-8')
    if 'energy_percent' not in text.split('CSV_FIELDS')[1].split(')')[0]:
        if OLD_FIELDS not in text:
            sys.exit('CSV field anchor not found')
        text = text.replace(OLD_FIELDS, NEW_FIELDS)
        print('bridge: added phase/mode/energy_percent to CSV')
    else:
        print('bridge: CSV fields already extended')
    if 'in_balance' not in text:
        if OLD_GATE not in text:
            sys.exit('write-gate anchor not found')
        text = text.replace(OLD_GATE, NEW_GATE)
        print('bridge: write gate scoped to the LQR phase')
    else:
        print('bridge: write gate already scoped')
    P.write_text(text, encoding='utf-8')
    import ast
    ast.parse(P.read_text(encoding='utf-8'))
    print('bridge.py syntax OK')


if __name__ == '__main__':
    main()
