"""Frozen-design, fresh-seed validation and controlled estimator ablations."""
import csv,json,hashlib
import numpy as np
from v20_design import R,BASE
from v20_nonlinear import corpus,simulate,filter_step

def precision(p):
 # Known trajectories include rest, low-speed count sparsity, acceleration,
 # reversal and a speed step. All filters receive identical quantized counts.
 count=12000;t=np.arange(count)/1000
 speed=np.where(t<1,0,np.where(t<4,1.25,np.where(t<7,90.,np.where(t<10,-30.,0.))))
 position=np.cumsum(speed)/1000;encoder=np.rint(position/360*1040).astype(np.int64)
 delta=np.diff(encoder,prepend=encoder[0]);residual=velocity=0;w=0.;estimate=[]
 for d in delta:
  if p['EFILT']==0:w+=(d*360000/1040-w)/2**p['VSHIFT']
  else:
   rr,vv=filter_step(np.array([d]),np.array([residual]),np.array([velocity]),p)
   residual,velocity=int(rr[0]),int(vv[0]);q8=np.sign(velocity)*((abs(velocity)+128)>>8)
   w=np.trunc(q8*140625/1040)/100
  estimate.append(w)
 estimate=np.array(estimate)
 # Exclude the first 100ms after each discontinuity for steady-state noise.
 steady=((t>1.1)&(t<3.9))|((t>4.1)&(t<6.9))|((t>7.1)&(t<9.9))
 settle=next((i for i in range(1000) if np.all(np.abs(estimate[4000+i:4000+i+30]-90)<9)),None)
 return dict(rmse_deg_s=float(np.sqrt(np.mean((estimate[steady]-speed[steady])**2))),
  low_speed_rmse_deg_s=float(np.sqrt(np.mean((estimate[1100:3900]-1.25)**2))),
  step_90deg_s_settling_ms=settle,rest_tail_peak_deg_s=float(max(abs(estimate[11500:])))),np.column_stack([t,speed,estimate])

def main():
 selected=json.loads((R/'research/selected_v20.json').read_text('utf-8'));p=selected['parameters']
 # Fresh seed chosen after the design was frozen; never fed back to selection.
 c=corpus(512,202022);variants={
  'V19_baseline':BASE,'V20_selected':p,
  'V19_with_V20_encoder':dict(BASE,EFILT=p['EFILT'],EASHIFT=p['EASHIFT'],EBSHIFT=p['EBSHIFT']),
  'V20_with_V19_encoder':dict(p,EFILT=0,VSHIFT=3),
  'V20_quantization_cell_alternative':dict(p,EFILT=2)}
 metrics={}
 for name,params in variants.items():
  metrics[name],rows=simulate(params,c,seed=202023,trace=name=='V20_selected')
  print(name,metrics[name],flush=True)
  if rows:
   with (R/'docs/frozen_validation_trace.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['ms','arm_rad','arm_rad_s','rod_rad','rod_rad_s','duty_pm','encoder_est_rad_s']);w.writerows(rows)
 filters={};traces=[]
 for name,params in [('difference_IIR',dict(p,EFILT=0)),('joint_predictor',dict(p,EFILT=1)),('quantization_cell',dict(p,EFILT=2))]:
  filters[name],trace=precision(params);traces.append(trace)
 with (R/'docs/encoder_comparison.csv').open('w',newline='') as f:
  w=csv.writer(f);w.writerow(['time_s','true_deg_s','IIR_deg_s','joint_deg_s','cell_deg_s'])
  w.writerows(np.column_stack([traces[0][:,:2],*[a[:,2] for a in traces]])[::2])
 out=dict(frozen_name=selected['name'],seed=202022,cases=512,metrics=metrics,
  filter_precision=filters,hardware_tested=False,selection_uses_these_results=False,
  input_sha256={f'research/{n}':hashlib.sha256((R/'research'/n).read_bytes()).hexdigest() for n in ['selected_v20.json','v20_design.py','v20_nonlinear.py','v20_validation.py']},
  limitations=['Synthetic profile accuracy is not physical encoder accuracy.',
               'Ablations are evaluated after freezing; they do not change the selected design.',
               'The entire finite corpus does not guarantee unbounded physical disturbance rejection.'])
 (R/'docs/frozen_validation.json').write_text(json.dumps(out,indent=2)+'\n','utf-8')
 assert metrics['V20_selected']['failures']==0,'Frozen validation failed: report retained for diagnosis'
 print('FROZEN VALIDATION PASSED',flush=True)
if __name__=='__main__':main()
