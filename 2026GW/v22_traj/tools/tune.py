"""Explicit-port V20 tuning CLI, with ACK and stored-value readback.
Never starts/stops the motor. Run --list without any hardware connection.
"""
import argparse,io,json
from station import Link,PARAMS,command
from ai_protocol import FIRMWARE_ID

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port');p.add_argument('--list',action='store_true')
    p.add_argument('--set',nargs=2,action='append',default=[],metavar=('NAME','VALUE'))
    p.add_argument('--read',nargs='*',default=[])
    a=p.parse_args()
    if a.list:
        print(json.dumps(PARAMS,ensure_ascii=False,indent=2));return
    if not a.port:p.error('--port is required; --list is offline')
    writes=[command(f'{name} {value}') for name,value in a.set]
    names=[n.upper() for n in a.read]
    if any(n not in PARAMS for n in names):p.error('Unknown parameter')
    link=Link(a.port,io.StringIO())
    try:
        if link.request('PING')!=FIRMWARE_ID:raise RuntimeError('V20 identity required; no writes sent')
        # Match the firmware capture/exit hysteresis rule before any mutation.
        values={name:link.request(f'READ {PARAMS[name]["index"]}',PARAMS[name]['index']) for name in ('CAPA','EXIT','BRAKEA')}
        for name,value,info in writes:
            candidate={**values,name:value*info['scale']}
            if candidate['CAPA']+200>=min(candidate['EXIT'],candidate['BRAKEA']):
                raise ValueError('Require EXIT and BRAKEA > CAPA + 2 degrees; widen both first')
            values=candidate
        for name,value,_ in writes:
            link.set(name,value);print(f'ACK + READ {name}={value}')
        for name in names:
            info=PARAMS[name];value=link.request(f'READ {info["index"]}',info['index'])
            print(f'{name}={value/info["scale"]:g} (stored={value}, READ {info["index"]})')
    finally:link.close()
if __name__=='__main__':main()
