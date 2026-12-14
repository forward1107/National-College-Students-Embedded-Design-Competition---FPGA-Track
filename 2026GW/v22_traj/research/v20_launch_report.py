"""Bind final default launch parameters to the actual 30-second RTL regression."""
import hashlib,json,re
from v20_design import R

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def main():
 log=R/'sim/build/tb_l20_sampled.log';s=log.read_text('utf-8-sig')
 assert 'PASS tb_l20_sampled' in s and 'Errors: 0' in s and '** Fatal:' not in s
 rows=re.findall(r'RTL PLANT full=(\d) initial=([-\d.]+) capture_ms=\s*(-?\d+) recovery_ms=\s*(-?\d+) stable_tail_ms=\s*(\d+)',s)
 assert len(rows)==7
 conditions=[(12,0,True),(12,3,True),(12,3,True),(10,3,True),(10,3,False),(12,3,True),(12,3,True)]
 cases=[]
 for (full,initial,capture,recovery,tail),(volts,deadband,success) in zip(rows,conditions):
  capture,recovery,tail=map(int,[capture,recovery,tail])
  assert (capture>=0)==success
  if success:
   assert tail==4999
   if volts==12:assert capture<=1000
  cases.append(dict(full_model=bool(int(full)),initial_deg=float(initial),supply_v=volts,
    deadband_percent=deadband,effective_drive_factor=1 if success else .01,
    expected_success=success,capture_ms=capture if success else None,
    recovery_ms=recovery if success else None,stable_tail_ms=tail))
 defaults=json.loads((R/'tools/default_tuning.json').read_text('utf-8'))
 selected={n:defaults[n] for n in ['KICKMS','CKP','CKD']}
 assert selected==dict(KICKMS=150,CKP=40000,CKD=2200)
 p=R/'docs/launch_comparison.json';d=json.loads(p.read_text('utf-8'))
 if 'previous_exploratory_selection' not in d:d['previous_exploratory_selection']=d['selected']
 reference=json.loads((R/'backup/v20_before_user_parameters/tools/default_tuning.json').read_text('utf-8'))
 d.update(scope='Original-model reference regression only; current user-tuned defaults do not inherit these launch results',
   parameter_profile='original_model_reference',reference_parameters=reference,
   selected=dict(selected,cases=cases),hardware_tested=False,
   final_regression=dict(duration_ms_per_case=30000,fall_at_ms=15000,fall_angle_deg=40,
     fall_rod_speed_rad_s=3,first_timer_starts='SWING entry; calibration and D11 gesture delay excluded',
     recovery_timer_starts='moving fall injection; includes loss confirmation',
     log_sha256=sha(log),input_sha256={p.relative_to(R).as_posix():sha(p) for p in
       [R/'src/rotary_parameters.vh',R/'src/ph_control.v',R/'src/ph_encoder_velocity.v',R/'src/ph_lqr_balance.v',R/'sim/tb_l20_sampled.sv',R/'tools/default_tuning.json']},
     limitations=['Inherited plant parameters are not physically identified.',
       '10V stress launch exceeds 1second; 1percent drive times out.',
       'These seven finite scenarios are not a physical or global stability certificate.']))
 p.write_text(json.dumps(d,indent=2)+'\n','utf-8')
 print('PASS final launch report',selected,'seven RTL cases bound to current source and log')

if __name__=='__main__':main()
