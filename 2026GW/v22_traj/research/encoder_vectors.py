"""Independent integer reference and deterministic input vectors for RTL."""
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1]
def shift(v,n):return (1 if v>=0 else -1)*((abs(v)+(1<<(n-1)))>>n)
def step(delta,residual,velocity,mode,a,b,clear):
 if clear or abs(delta)>64:return 0,0,0
 error=residual+delta*65536-velocity
 innovation=shift(error,2) if mode==2 and abs(error)<=32768 else error-(1 if error>=0 else -1)*24576 if mode==2 else error
 residual=error-shift(innovation,a)
 velocity=max(-4194304,min(4194304,velocity+shift(innovation,b)))
 return residual,velocity,shift(velocity,8)
def main():
 rng=np.random.default_rng(202020);rows=[];residual=velocity=0
 for mode in [1,2]:
  for a,b in [(1,2),(2,5),(3,5),(3,6),(6,10)]:
   position=prev=0.
   for t in range(1800):
    speed=0 if t<300 else .04 if t<600 else 1.3 if t<900 else -.7 if t<1200 else 0
    position+=speed
    count=int(np.floor(position+.5));delta=count-int(prev);prev=count
    if t==1300:delta=65
    if t==1350:delta=-65
    if t>=1500:delta=int(rng.integers(-2,3))
    clear=int(t==0 or t==1400)
    residual,velocity,out=step(delta,residual,velocity,mode,a,b,clear)
    rows.append(f'{clear} {mode} {a} {b} {delta} {out}\n')
 (R/'sim/encoder_vectors.txt').write_text(''.join(rows),'ascii')
 print('Generated',len(rows),'independent count-domain RTL vectors')
if __name__=='__main__':main()
