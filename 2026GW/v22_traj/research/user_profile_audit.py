"""Exact user-default persistence audit; model diagnostics do not retune the profile."""
from pathlib import Path
import hashlib,json,re
import numpy as np
from v20_design import R,FACTOR,plant_matrix,radius,cases,cycle_matrix

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def main():
 profile=json.loads((R/'tools/user_tuned_parameters.json').read_text('utf-8'))
 registry=json.loads((R/'tools/parameters.json').read_text('utf-8'))
 params=profile['full_parameter_set'];assert set(params)==set(registry)
 defaults={int(i):int(v) for i,v in re.findall(r'^\s*(\d+):cfg_default=(-?\d+);',(R/'src/rotary_parameters.vh').read_text('utf-8'),re.M)}
 original=R/'backup/v20_before_user_parameters'
 old_registry=json.loads((original/'tools/parameters.json').read_text('utf-8'))
 assert {n:[old_registry[n]['default'],v] for n,v in params.items() if old_registry[n]['default']!=v}==profile['changed_from_v20_source_default']
 assert all(defaults[q['index']]==params[n]*q['scale'] and q['default']==params[n] and q['minimum']<=params[n]<=q['maximum'] for n,q in registry.items())
 tuning=json.loads((R/'tools/default_tuning.json').read_text('utf-8'));assert all(v==params[n] for n,v in tuning.items())
 old_manifest=json.loads((original/'manifest.sha256.json').read_text('utf-8'))
 assert all(sha(R/n)==h for n,h in old_manifest.items() if n.startswith('src/') and n!='src/rotary_parameters.vh'),'Controller logic changed during a defaults-only task'
 old_defaults={int(i):int(v) for i,v in re.findall(r'^\s*(\d+):cfg_default=(-?\d+);',(original/'src/rotary_parameters.vh').read_text('utf-8'),re.M)}
 assert {i for i in defaults if defaults[i]!=old_defaults[i]}=={12,26,51,55,59,60}
 assert params['EBSHIFT']>=params['EASHIFT']+1 and params['ABALPHA']>=2*params['ABBETA']
 ad,bd=plant_matrix(1.,1.);k=np.array([-params['LKP'],-params['KV'],params['KP'],params['KD']])/FACTOR
 ideal=float(max(abs(np.linalg.eigvals(ad-bd@k[None,:]))))
 nominal=[dict(local_output_gain=g,radius=radius(params,local_gain=g)) for g in [1.,1.2]]
 seen=set();values=[]
 for c in cases(True):
  c=dict(c);c['encoder_slope']=1.;key=tuple(sorted(c.items()))
  if key in seen:continue
  seen.add(key);values.append((radius(params,**c),c))
 worst=max(values,key=lambda a:a[0]);screen=dict(count=len(values),unstable=sum(v>=1 for v,c in values),worst_radius=worst[0],worst_case=worst[1])
 certificates=[]
 for g in [1.,1.2]:
  a,period=cycle_matrix(params,local_gain=g);ident=np.eye(len(a))
  P=np.linalg.solve(np.eye(len(a)**2)-np.kron(a.T,a.T),ident.flatten(order='F')).reshape(a.shape,order='F');P=(P+P.T)/2
  residual=a.T@P@a-P
  certificates.append(dict(local_output_gain=g,period_ms=period,P_min_eigenvalue=float(min(np.linalg.eigvalsh(P))),decrease_min_eigenvalue=float(min(np.linalg.eigvalsh(-residual)))))
 nominal_proven=all(c['P_min_eigenvalue']>0 and c['decrease_min_eigenvalue']>0 for c in certificates)
 launch=json.loads((R/'docs/launch_comparison.json').read_text('utf-8'))
 assert launch['parameter_profile']=='original_model_reference'
 assert launch['final_regression']['log_sha256']==sha(R/'sim/build/tb_l20_sampled.log')
 failures=['docs/user_defaults_inherited_model_tb_l20_plant.log','docs/user_defaults_inherited_model_tb_l20_sampled.log']
 assert all('** Fatal:' in (R/n).read_text('utf-8-sig') for n in failures)
 limitations=[
  'User supplied real-machine tuning results; this task has not independently reproduced them on hardware.',
  'Only six defaults changed; no integral or drift-correction algorithm was added.',
  'Current defaults fail the inherited plant launch scenario and have unstable extreme linear grid cases; the assumed plant is not identified to this machine.',
  'Original 512-case performance and original zero-unstable grid results apply only to the original defaults, not this user profile.',
  'The two plant regressions use explicit original-model reference parameters, not the released user defaults.',
  'The user-reported long-run drift and arm offset have not been fixed by making parameters persistent.'
 ]
 paths=list((R/'src').glob('*'))+[R/n for n in ['tools/parameters.json','tools/default_tuning.json','tools/user_tuned_parameters.json','docs/release_profile.json','research/user_profile_audit.py','research/control_audit.py','research/v20_design.py','research/model_math.py','docs/launch_comparison.json',*failures,'sim/tb_l20_user_profile.sv']]
 out=dict(project='test_lqr_AI_v22',based_on='V19',release_profile='user_tuned_defaults',hardware_tested=False,robust_certificate=False,
  validation_scope='Exact requested defaults, unchanged control logic, boot/reset/UART persistence and FPGA implementation',
  nominal_linear_lyapunov_certificate=nominal_proven,nominal_linear_certificates=certificates,
  defaults=params,ideal_radius=ideal,nominal_sampled=nominal,wide_screen=screen,
  historical_results_apply_to_release=False,current_defaults_model_launch_passed=False,
  user_reported_measurements={n:profile[n] for n in ['measured_after_KP','measured_after_restore','measured_best_window']},
  user_reported_drift=profile['time_drift_finding'],user_reported_arm_offset=profile['arm_offset_finding'],
  integral=dict(connected=False,output_fixed_zero=True),deadzone=dict(soft_output_compensation_percent=params['DZPWM'],angle_deadband=False),
  convergence=dict(angle_deg=defaults[34]/100,rod_deg_s=defaults[36]/100,arm_deg_s=defaults[37]/100,position_deg=defaults[38]/100,dwell_ms=defaults[52],requires_no_saturation=True,control_stays_active=True),
  automatic_recovery=dict(first_start='D11',fall_recovery='immediate without stationary wait',local_arm_anchor=True,D11_cancels=True),
  parameter_count=len(params),unique_storage_slots=len({q['index'] for q in registry.values()}),
  control_logic_unchanged=True,changed_storage_slots=[12,26,51,55,59,60],limitations=limitations,
  input_sha256={p.relative_to(R).as_posix():sha(p) for p in paths if p.is_file()})
 (R/'docs/control_audit.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n','utf-8')
 print('PASS exact user-default audit; unchanged controller; model diagnostic (not a release claim):',screen)

if __name__=='__main__':main()

