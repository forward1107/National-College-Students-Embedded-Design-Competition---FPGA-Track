"""Explicit stopped-only direction commissioning. Never starts/stops/resets a motor.

The online tuning registry deliberately excludes MDIR/EDIR. This separate tool
requires the V20 identity, an observed stopped frame, ACK and signed readback.
Nothing opens a COM port on import. A reset restores firmware defaults.
"""
import argparse,json,time
from pathlib import Path
from station import Link
from ai_protocol import FIRMWARE_ID

def direction_command(name,value):
    if name not in {'MDIR','EDIR'} or type(value) is not int or value not in {-1,1}:
        raise ValueError('Direction requires MDIR/EDIR and exactly -1 or +1')
    return f'{name} {value}',8 if name=='MDIR' else 7

def configure(link,mdir=None,edir=None):
    if link.request('PING')!=FIRMWARE_ID:
        raise RuntimeError('Not V20; no direction written')
    before={name:link.request(f'READ {index}',index) for name,index in [('MDIR',8),('EDIR',7)]}
    if not all(v in {-1,1} for v in before.values()):raise RuntimeError('Invalid direction readback')
    writes=[direction_command(n,v) for n,v in [('MDIR',mdir),('EDIR',edir)] if v is not None]
    if writes:
        deadline=time.monotonic()+2;observed=None
        while observed is None and time.monotonic()<deadline:
            for item in link.pump():
                if item['type']=='telemetry':observed=item
        if observed is None:raise RuntimeError('No fresh state frame; no direction written')
        if observed['running'] or observed['motor_enable']:raise RuntimeError('Motor running; no direction written')
    after=dict(before)
    for text,index in writes:
        link.request(text,index) # Firmware rechecks RUN at write acceptance.
        actual=link.request(f'READ {index}',index)
        if actual!=int(text.split()[1]):raise RuntimeError('Direction readback mismatch')
        after[text.split()[0]]=actual
    return dict(firmware='LQ20',before=before,after=after,motor_commands_sent=False,
                persistent=False,note='Physical direction is not inferred by this tool')

def main():
    p=argparse.ArgumentParser();p.add_argument('--port',required=True);p.add_argument('--out',required=True)
    p.add_argument('--mdir',type=int,choices=[-1,1]);p.add_argument('--edir',type=int,choices=[-1,1]);args=p.parse_args()
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    with (out/'telemetry.jsonl').open('a',encoding='utf-8') as log,(out/'uart.bin').open('ab') as raw:
        link=Link(args.port,log,raw_log=raw)
        try:result=configure(link,args.mdir,args.edir)
        finally:link.close()
    (out/'direction.json').write_text(json.dumps(result,indent=2),encoding='utf-8');print(json.dumps(result,indent=2))
if __name__=='__main__':main()
