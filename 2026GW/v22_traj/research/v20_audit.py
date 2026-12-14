"""Audit V20 defaults, hardware arithmetic, and all model evidence hashes."""
from pathlib import Path
import hashlib,json,re
import numpy as np
from v20_design import R,FACTOR,plant_matrix,radius
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 registry=json.loads((R/'tools/parameters.json').read_text('utf-8'))
 defaults={int(i):int(v) for i,v in re.findall(r'^\s*(\d+):cfg_default=(-?\d+);',(R/'src/rotary_parameters.vh').read_text('utf-8'),re.M)}
 assert all(defaults[v['index']]==v['default']*v['scale'] for v in registry.values())
 params={n:p['default'] for n,p in registry.items()}
 selected=json.loads((R/'research/selected_v20.json').read_text('utf-8'))
 assert all(params[n]==v for n,v in selected['parameters'].items())
 robust=json.loads((R/'docs/robustness.json').read_text('utf-8'))
 frozen=json.loads((R/'docs/frozen_validation.json').read_text('utf-8'))
 for name in ['lqr_filter_search','nonlinear_comparison','robustness','frozen_validation','model_consistency']:
  report=json.loads((R/f'docs/{name}.json').read_text('utf-8'))
  assert all(sha(R/n)==h for n,h in report.get('input_sha256',{}).items()),'Stale research evidence: '+name
 launch=json.loads((R/'docs/launch_comparison.json').read_text('utf-8'))
 assert all(launch['selected'][n]==params[n] for n in ['KICKMS','CKP','CKD'])
 assert launch['final_regression']['log_sha256']==sha(R/'sim/build/tb_l20_sampled.log')
 assert all(sha(R/n)==h for n,h in launch['final_regression']['input_sha256'].items()),'Stale final launch evidence'
 assert robust['selected_screen_all_stable'] and frozen['metrics']['V20_selected']['failures']==0
 ad,bd=plant_matrix(1.,1.);k=np.array([-params['LKP'],-params['KV'],params['KP'],params['KD']])/FACTOR
 ideal=float(max(abs(np.linalg.eigvals(ad-bd@k[None,:]))));assert ideal<1
 nominal=[dict(local_output_gain=g,radius=radius(params,local_gain=g)) for g in [1.,1.2]]
 assert all(v['radius']<1 for v in nominal)
 current=next(x for x in robust['wide_screen'] if x['name']==selected['name'])
 out=dict(project='test_lqr_AI_v22',based_on='V19',hardware_tested=False,robust_certificate=False,
  nominal_linear_lyapunov_certificate=True,global_or_continuous_physical_certificate=False,
  defaults=params,ideal_radius=ideal,nominal_sampled=nominal,
  rtl_equation='u_pm=trunc((KP*rod_error+KD*rod_speed+KV*arm_speed-LKP*position_error)/102400)',
  encoder_estimator='Count-domain joint position/velocity predictor; Q16 internal, Q8 counts/ms conversion, symmetric rounding, ADC-independent 1kHz updates',
  sensor_observer=dict(alpha_q10=params['ABALPHA'],beta_q10=params['ABBETA'],fresh_measurement_only=True),
  integral=dict(connected=False,output_fixed_zero=True),deadzone=dict(soft_output_compensation_percent=params['DZPWM'],angle_deadband=False),
  convergence=dict(angle_deg=defaults[34]/100,rod_deg_s=defaults[36]/100,arm_deg_s=defaults[37]/100,position_deg=defaults[38]/100,dwell_ms=defaults[52],requires_no_saturation=True,control_stays_active=True),
  automatic_recovery=dict(first_start='D11',fall_recovery='immediate without stationary wait',local_arm_anchor=True,D11_cancels=True),
  wide_screen=current,frozen_validation=frozen['metrics'],
  limitations=robust['limitations']+frozen['limitations']+['New bitstream has not been physically downloaded or tested; 1second remains a tuning objective.'],
  input_sha256={p.relative_to(R).as_posix():sha(p) for p in list((R/'src').glob('*'))+list((R/'research').glob('v20_*.py'))+
       [R/'research/encoder_vectors.py',R/'research/model_math.py',R/'research/ads_sampled_model.py',R/'research/control_audit.py',R/'research/selected_v20.json',R/'docs/robustness.json',R/'docs/nonlinear_comparison.json',R/'docs/frozen_validation.json',R/'docs/model_consistency.json',R/'docs/launch_comparison.json',R/'tools/parameters.json'] if p.is_file()})
 (R/'docs/control_audit.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n','utf-8')
 print('PASS V20 source/model audit',current,'nominal',nominal)
if __name__=='__main__':main()

