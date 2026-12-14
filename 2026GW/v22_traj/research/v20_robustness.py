"""Wide fixed-parameter stability screen and nominal Lyapunov certificate."""
import json,hashlib
import numpy as np
from v20_design import R,cases,radius,cycle_matrix,plant_matrix,make_gains
from model_math import design
def main():
 comparison=json.loads((R/'docs/nonlinear_comparison.json').read_text('utf-8'))
 wide=cases(True);results=[]
 for c in comparison['results']:
  p=c['parameters'];values=[];unique=[];seen=set()
  for case in wide:
   kw=dict(case)
   if p['EFILT']!=2:kw['encoder_slope']=1.
   key=tuple(sorted(kw.items()))
   if key in seen:continue
   seen.add(key);unique.append(kw)
   values.append(radius(p,**kw))
  record=dict(name=c['name'],count=len(values),unstable=sum(v>=1 for v in values),worst_radius=max(values),worst_case=unique[int(np.argmax(values))])
  results.append(record);print(record,flush=True)
 # Wide-grid stability is a mandatory gate before training performance.
 # Held-out metrics never enter this decision.
 stable={c['name'] for c in results if c['unstable']==0}
 eligible=[c for c in comparison['results'] if c['name'] in stable and c['training']['failures']==0]
 assert eligible, 'No candidate meets the requested modeled stability gate'
 chosen=min(eligible,key=lambda c:c['training']['angle_rms_deg']+.02*c['training']['pwm_variation_percent_ms']+.002*c['training']['arm_mean_abs_deg'])
 comparison['selected']=chosen
 comparison['selection']='Mandatory zero unstable cases on wide fixed-parameter grid and zero training failures, then training angle/PWM/position score. Held-out results do not select gains.'
 (R/'docs/nonlinear_comparison.json').write_text(json.dumps(comparison,indent=2)+'\n','utf-8')
 (R/'research/selected_v20.json').write_text(json.dumps(chosen,indent=2)+'\n','utf-8')
 p=chosen['parameters'];certificates=[]
 selected_result=next(x for x in results if x['name']==chosen['name'])
 for gain in [1.,1.2]:
  a,period=cycle_matrix(p,local_gain=gain)
  ident=np.eye(len(a));P=np.linalg.solve(np.eye(len(a)**2)-np.kron(a.T,a.T),ident.flatten(order='F')).reshape(a.shape,order='F')
  P=(P+P.T)/2;residual=a.T@P@a-P
  eigen=np.linalg.eigvalsh(P);decrease=np.linalg.eigvalsh(-residual)
  assert eigen.min()>0 and decrease.min()>0
  certificates.append(dict(scope='Nominal unsaturated linear periodic balance dynamics only',period_ms=period,
       local_output_gain=gain,P=P.tolist(),P_min_eigenvalue=float(min(eigen)),
       decrease_min_eigenvalue=float(min(decrease)),residual_norm=float(np.linalg.norm(residual+ident,np.inf)),
       per_ms_radius=float(max(abs(np.linalg.eigvals(a)))**(1/period))))
 ad,bd=plant_matrix(*chosen['design_model']);k,detail=design(ad,bd,np.diag(chosen['Q']),np.array([[chosen['R']]]))
 recomputed=make_gains(chosen['Q'],chosen['R'],tuple(chosen['design_model']))
 assert all(p[n]==v for n,v in recomputed.items())
 out=dict(selected=chosen['name'],selected_parameters=p,wide_screen=results,
          selected_screen_all_stable=selected_result['unstable']==0,
          nominal_lyapunov=certificates,independent_DARE=detail,
          hardware_tested=False,continuous_uncertainty_certificate=False,global_nonlinear_certificate=False,
          uncertainty_ranges=dict(inertia_factor=[.5,2.],motor_factor=[.7,1.3],supply_v=[10,14],measurement_delay_ms=[0,3],adc_rate_sps=[770,950],motor_lag_ms=[0,2]),
          limitations=['Each wide case fixes its parameters; arbitrary switching and intermediate values are not certified.',
           'The positive Lyapunov decrease proves only the stated nominal linear periodic models without saturation.',
           'No finite model suite guarantees stability for unmeasured real hardware or unbounded disturbance.'],
          input_sha256={f'research/{n}':hashlib.sha256((R/'research'/n).read_bytes()).hexdigest() for n in ['v20_design.py','v20_nonlinear.py','v20_robustness.py','model_math.py']})
 (R/'docs/robustness.json').write_text(json.dumps(out,indent=2)+'\n','utf-8')
 print('SELECTED WIDE',selected_result,flush=True)
if __name__=='__main__':main()
