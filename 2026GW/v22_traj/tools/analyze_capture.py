"""Read capture files and plot the latest RUN block. Never opens serial."""
from pathlib import Path
import argparse,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from station import metrics

def analyze(capture,output,seconds=60,window=20):
    capture=Path(capture);output=Path(output);output.parent.mkdir(parents=True,exist_ok=True)
    rr=[]
    with (capture/'telemetry.jsonl').open(encoding='utf-8') as f:
        for line in f:
            try:r=json.loads(line)
            except json.JSONDecodeError:continue
            if r.get('type')=='telemetry':rr.append(r)
    active=[r for r in rr if r['running']]
    if not active:raise RuntimeError('No RUN=true data; no control score produced')
    end=active[-1]['time_ms'];revision=active[-1]['cfg_revision'];block=[]
    for r in reversed(rr):
        if r['time_ms']>end:continue
        if not r['running'] or r['cfg_revision']!=revision or r['time_ms']<end-seconds*1000:break
        if block and r['time_ms']>=block[-1]['time_ms']:break
        block.append(r)
    block.reverse()
    if len(block)<20:raise RuntimeError('Insufficient same-revision contiguous RUN data')
    def score(rows):
        m=metrics(rows);t=np.array([r['time_ms'] for r in rows])/1000
        e=np.array([r['angle_error_deg'] for r in rows]);fs=1/np.median(np.diff(t))
        freq=np.fft.rfftfreq(len(e),1/fs);ft=np.fft.rfft(e-e.mean())
        for lo,hi,label in [(.1,5,'low_0p1_5Hz'),(5,35,'high_5_35Hz')]:
            z=ft.copy();z[(freq<lo)|(freq>=hi)]=0
            m[label+'_rms_deg']=float(np.sqrt(np.mean(np.fft.irfft(z,n=len(e))**2)))
        m.update(start_ms=rows[0]['time_ms'],end_ms=rows[-1]['time_ms'])
        return m
    windows=[];start=block[0]['time_ms']
    while start+window*1000<=end:
        part=[r for r in block if start<=r['time_ms']<start+window*1000]
        if len(part)>=20:windows.append(score(part))
        start+=window*1000
    result=dict(cfg_revision=revision,aggregate=score(block),windows=windows,
                last_10s=score([r for r in block if r['time_ms']>=end-10000]),
                excluded_stopped_samples=True,
                acceptance='Screening only; disturbance recovery requires a marked test, not a quiet slice.',
                scope='80Hz telemetry; fluctuation is not absolute accuracy, no inter-frame spike guarantee')
    output.with_suffix('.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    def v(key):return np.array([r[key] for r in block],float)
    t=(v('time_ms')-block[0]['time_ms'])/1000
    fig,axes=plt.subplots(6,1,figsize=(14,12),sharex=True,layout='constrained')
    axes[0].plot(t,v('raw_angle_deg')-v('target_deg'),color='.65',lw=.5,label='Raw - target')
    axes[0].plot(t,v('angle_error_deg'),lw=.7,label='Kalman - target');axes[0].set_ylabel('Rod error (deg)')
    axes[1].plot(t,v('velocity_deg_s'),lw=.6,label='Rod speed')
    axes[1].plot(t,v('arm_velocity_deg_s'),lw=.6,label='Arm speed');axes[1].set_ylabel('Speed (deg/s)')
    axes[2].plot(t,v('arm_relative_deg'),lw=.8,label='Arm from D11 start');axes[2].axhline(0,color='k',lw=.5);axes[2].set_ylabel('Arm (deg)')
    axes[3].plot(t,v('duty_percent'),lw=.6,label='Controller duty')
    axes[3].plot(t,v('speed_offset_cdeg')/10,lw=.5,alpha=.6,label='Unclamped request');axes[3].set_ylabel('PWM (%)')
    axes[4].plot(t,v('inner_integral_percent'),lw=.7,label='Integral');axes[4].set_ylabel('Integral (%)')
    axes[5].step(t,v('fresh'),lw=.6,label='Fresh')
    axes[5].step(t,v('saturated'),lw=.6,label='Output clamp');axes[5].set_ylabel('Flags');axes[5].set_xlabel('Time within RUN-only block (s)')
    for ax in axes:ax.grid(alpha=.25);ax.legend(loc='upper right',fontsize=8)
    fig.suptitle(f'Measured waveform | cfg={revision} | {block[0]["time_ms"]}..{end}ms | stopped samples excluded')
    fig.savefig(output.with_suffix('.png'),dpi=130);plt.close(fig)
    print(json.dumps(result,ensure_ascii=False,indent=2));return result

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--capture',required=True);p.add_argument('--out',required=True)
    p.add_argument('--seconds',type=float,default=60);p.add_argument('--window',type=float,default=20)
    a=p.parse_args();analyze(a.capture,a.out,a.seconds,a.window)
