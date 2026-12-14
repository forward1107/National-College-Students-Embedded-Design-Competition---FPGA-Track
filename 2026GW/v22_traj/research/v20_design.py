"""Machine-specific LQR/filter co-design. No internet, serial or hardware use.

Uncertainty searches compare the same plant sets, never independent ideal-state
gains against delayed/quantized baselines. A finite screen is not a certificate
for the physical mechanism or the continuum between tested parameters.
"""
from pathlib import Path
from dataclasses import replace
from functools import lru_cache
from math import gcd
import hashlib,json,itertools
import numpy as np
from model_math import Plant,continuous,discretize,dare_doubling
R=Path(__file__).resolve().parents[1]
FACTOR=np.pi/180*1000/12*1024
BASE=dict(KP=32911,KD=2433,KV=1619,LKP=2050,ABALPHA=207,ABBETA=23,
          VSHIFT=3,DZPWM=1,EFILT=0,EASHIFT=2,EBSHIFT=5)

@lru_cache(None)
def plant_matrix(inertia,motor):
 p=Plant();p=replace(p,arm_inertia=p.arm_inertia*inertia,torque_constant=p.torque_constant*motor)
 return discretize(*continuous(p),.001)

def cycle_matrix(params,inertia=1.,motor=1.,rate=860,delay=1,supply=12.,
                 local_gain=1.,encoder_slope=1.,lag_ms=0.,phase=0):
 ad,bd=plant_matrix(inertia,motor)
 history=max(1,delay);size=11+history;eye=np.eye(size)
 k=np.array([-params['LKP'],-params['KV'],params['KP'],params['KD']])/FACTOR
 alpha=params['ABALPHA']/1024;beta=params['ABBETA']/1024
 def step(s,fresh):
  # Columns are independent basis vectors, keeping model construction exact.
  x=s[:4];phat,vhat,ahat,w,prev,old,va=s[4:11];hist=s[11:]
  pp=phat+vhat*.001
  e=(x[2] if delay==0 else hist[delay-1])-pp
  phat=pp+alpha*e if fresh else pp
  vhat=vhat+beta*1000*e if fresh else vhat
  if params['EFILT']==0:
   w=w+((x[0]-prev)*1000-w)/2**params['VSHIFT'];ahat=x[0]
  else:
   predicted=ahat+.001*w;e=(x[0]-predicted)*encoder_slope
   ahat=predicted+e/2**params['EASHIFT'];w=w+e*1000/2**params['EBSHIFT']
  u=local_gain*(-k@np.vstack([x[0],w,phat,vhat]))*supply/12
  va=old if lag_ms==0 else va+(old-va)*(1-np.exp(-1/lag_ms))
  return np.vstack([ad@x+bd@va[None,:],phat,vhat,ahat,w,x[0],u,va,x[2],hist[:-1]])
 af=step(eye,True);ap=step(eye,False)
 period=1000//gcd(rate,1000);matrix=eye;acc=phase
 for _ in range(period):
  acc+=rate;fresh=acc>=1000
  if fresh:acc-=1000
  matrix=(af if fresh else ap)@matrix
 return matrix,period

def radius(params,**kw):
 a,n=cycle_matrix(params,**kw)
 return float(max(abs(np.linalg.eigvals(a)))**(1/n))

def cases(wide=False):
 if not wide:
  return [dict(inertia=i,motor=m,delay=d,local_gain=g,encoder_slope=s)
          for i,m,d,g,s in itertools.product([.5,1.,2.],[.7,1.3],[0,2],[1.,1.2],[.25,1.])]
 return [dict(inertia=i,motor=m,delay=d,rate=rate,supply=v,local_gain=g,encoder_slope=s,lag_ms=lag)
         for i,m,d,rate,v,g,s,lag in itertools.product(
             [.5,1.,2.],[.7,1.,1.3],[0,1,2,3],[770,860,950],[10.,12.,14.],[1.,1.2],[.25,1.],[0.,2.])]

def valid(p):
 return 10000<=p['KP']<=60000 and 512<=p['KD']<=6000 and 512<=p['KV']<=6000 and 256<=p['LKP']<=6000

def make_gains(q,r,model=(1.,1.)):
 ad,bd=plant_matrix(*model)
 p,k,_=dare_doubling(ad,bd,np.diag(q),np.array([[r]]))
 gains=np.rint(k[0]*FACTOR).astype(int)
 return dict(LKP=-int(gains[0]),KV=-int(gains[1]),KP=int(gains[2]),KD=int(gains[3]))

def search():
 grid=cases();rng=np.random.default_rng(20261022)
 # Three synthesis families: original tuned baseline, nominal DARE, and
 # uncertainty-weighted Q/R search including design models away from nominal.
 candidates=[dict(name='V19_original',family='V19_reference',parameters=BASE.copy(),Q=None,R=None)]
 definitions=[([4.,.5,50.,.1],4.,(1.,1.)),([1.,1.,70.,.5],4.,(1.,1.))]
 for _ in range(72):
  definitions.append(([10**rng.uniform(-.8,1.2),10**rng.uniform(-1.5,.9),
                       10**rng.uniform(1.2,2.5),10**rng.uniform(-1.7,.4)],
                      float(10**rng.uniform(.1,.9)),[(1.,1.),(2.,.7),(.5,1.3)][int(rng.integers(3))]))
 filters=[dict(EFILT=0,VSHIFT=v) for v in (2,3,4)]
 filters += [dict(EFILT=mode,EASHIFT=a,EBSHIFT=b) for mode in (1,2) for a,b in [(1,3),(2,4),(2,5),(3,5),(3,6)]]
 filters=[dict(f,ABALPHA=a,ABBETA=b) for f in filters for a,b in [(160,12),(207,23),(256,32),(320,48)]]
 for n,(q,r,model) in enumerate(definitions):
  gains=make_gains(q,r,model)
  if not valid(gains):continue
  for f in filters:
   p=dict(BASE,**gains);p.update(f)
   candidates.append(dict(name=f'D{n:02d}_F{p["EFILT"]}_{p["VSHIFT"]}_{p["EASHIFT"]}_{p["EBSHIFT"]}_AB{p["ABALPHA"]}_{p["ABBETA"]}',
                          family='nominal_DARE' if n<2 else 'uncertainty_QR_search',Q=q,R=r,design_model=model,parameters=p))
 # A fast nominal gate avoids spending the wide grid on obviously bad choices.
 survivors=[]
 for c in candidates:
  p=c['parameters'];c['nominal_radius']=radius(p,encoder_slope=.25 if p['EFILT']==2 else 1.)
  if c['nominal_radius']<1:
   values=[radius(p,**dict(t,encoder_slope=t['encoder_slope'] if p['EFILT']==2 else 1.)) for t in grid]
   c.update(worst_radius=max(values),unstable=sum(v>=1 for v in values),screen_cases=len(grid))
   survivors.append(c)
 survivors.sort(key=lambda c:(c['unstable'],c['worst_radius']))
 # Preserve family/filter competitors for fair nonlinear and precision checks.
 finalists=[candidates[0]]
 for mode in (0,1,2):
  finalists.extend([c for c in survivors if c['parameters']['EFILT']==mode][:3])
 for family in ('nominal_DARE',):
  finalists.extend([c for c in survivors if c['family']==family][:2])
 finalists=list({c['name']:c for c in finalists}.values())
 report=dict(seed=20261022,method='Independent DARE synthesis, fixed-point gain rounding, finite minimax plant/filter co-design',
             hardware_tested=False,all_generated=len(candidates),nominal_survivors=len(survivors),
             screen=grid,candidates=survivors,finalists=finalists,
             limitations=['The finite grid does not prove a continuous uncertainty guarantee.',
                          'Inherited geometry/motor constants require physical identification.',
                          'Encoder quantization, saturation and fault logic require separate nonlinear/RTL tests.'])
 (R/'docs/lqr_filter_search.json').write_text(json.dumps(report,indent=2)+'\n','utf-8')
 for c in finalists:print(c['name'],c['family'],c['parameters'],'worst',c.get('worst_radius'),'unstable',c.get('unstable'),flush=True)
 print('SEARCH DONE',len(candidates),'candidates;',len(finalists),'finalists',flush=True)

if __name__=='__main__':search()
