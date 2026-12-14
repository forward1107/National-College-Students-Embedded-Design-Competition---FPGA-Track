"""Machine-specific linear feasibility screen for future hot tuning.
Reject a nominally unstable proposed gain/filter combination before UART writes.
This finite uncertainty screen is not a physical robust-stability certificate.
"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'research'))
from model_math import Plant,continuous,discretize
from dataclasses import replace

FACTOR=np.pi/180*1000/12*1024
def radius(params,inertia=1.,motor=1.,delay=True):
 from ads_sampled_model import lifted_radius
 return max(lifted_radius(params,inertia,motor,rate=860,measurement_delay_ms=1,output_delay=delay,local_gain=g)
            for g in [1.,1.+params.get('DZPWM',0)/5.])

def check(params):
 import json,itertools
 from v20_design import radius
 defaults=json.loads((Path(__file__).resolve().parent/'default_tuning.json').read_text('utf-8'))
 p=dict(defaults);p.update(params)
 if p['ABBETA']*2>p['ABALPHA']:raise ValueError('Observer coefficient pair is inconsistent')
 if p.get('LKI',0)!=0:raise ValueError('V20 has no integral path; LKI must be zero')
 if p['EBSHIFT']<p['EASHIFT']+1:raise ValueError('Encoder beta shift must exceed alpha shift')
 values=[radius(p,inertia=i,motor=m,delay=d,rate=rate,supply=v,local_gain=g,lag_ms=lag,
         encoder_slope=.25 if p['EFILT']==2 else 1.) for i,m,d,rate,v,g,lag in
         itertools.product([.5,2.],[.7,1.3],[0,3],[770,950],[10.,14.],[1.,1.+p['DZPWM']/5.],[0.,2.])]
 worst=max(values)
 if worst>=1:raise ValueError(f'Proposed gain/filter combination fails finite model screen: radius {worst:.8f}')
 return worst
if __name__=='__main__':
 import json
 base=json.loads((Path(__file__).resolve().parent/'default_tuning.json').read_text('utf-8'))
 from station import Experiment
 exp=Experiment(base);out=[]
 for n in range(5):
  group=dict(base,**exp.advance())
  try:out.append(dict(candidate=group,max_radius=check(group),accepted=True))
  except ValueError as error:out.append(dict(candidate=group,accepted=False,reason=str(error)))
 # User-selected physical defaults are retained even when this inherited
 # model rejects them. Do not bypass check() in the live tuning path.
 bad=dict(base,ABALPHA=64,ABBETA=1,VSHIFT=5)
 try:check(bad)
 except ValueError:out.append(dict(negative_control='slow observer',correctly_rejected=True))
 else:raise AssertionError('unstable negative control was not rejected')
 path=Path(__file__).resolve().parents[1]/'research/tuning_model_screen.json'
 path.write_text(json.dumps(out,indent=2),encoding='utf-8')
 print('Diagnostic: five candidates, 128 inherited-model extremes each; default accepted:',out[0]['accepted'])
