"""Verify V22 inputs, fresh RTL logs, implemented pins and timing.

Inherited V20 research files are historical evidence only.
"""
from pathlib import Path
from datetime import datetime, timezone
from html import unescape
import argparse, hashlib, json, re, shutil, stat, subprocess, sys
import xml.etree.ElementTree as ET
from record_build_inputs import digests

R=Path(__file__).resolve().parents[1]
NAME='test_lqr_AI_v22'
PINS={'sys_clk':'T7','sys_rst_n':'F10','key_toggle_n':'D11','enc_a':'G14','enc_b':'G15',
 'motor_in1':'G16','motor_in2':'H15','adc_scl':'F16','adc_sda':'H11','adc_addr':'F15',
 'adc_alrt':'D15','oled_sclk':'P15','oled_sdin':'R16','oled_res':'N16','oled_dc':'N14',
 'uart_rx':'A11','uart_tx':'C9','led_fault_n':'R9','led_run_n':'R7',
 'ui_enc_a':'J13','ui_enc_b':'F14','ui_enc_d':'E16'}
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def text(p): return p.read_text(encoding='utf-8-sig',errors='replace')
def require(ok,msg):
 if not ok:raise RuntimeError(msg)
def tables(s):
 return [[[' '.join(unescape(re.sub('<[^>]*>','',c)).split()) for c in re.findall(r'<t[dh]\b[^>]*>(.*?)</t[dh]>',row,re.S|re.I)] for row in re.findall(r'<tr\b[^>]*>(.*?)</tr>',tab,re.S|re.I)] for tab in re.findall(r'<table\b[^>]*>(.*?)</table>',s,re.S|re.I)]
def check_log(name,newest):
 p=R/'sim/build'/(name+'.log')
 require(p.is_file() and p.stat().st_mtime>=newest,'missing/stale RTL log '+name)
 s=text(p)
 require('PASS '+name in s and 'Errors: 0' in s and not re.search(r'\*\* (Fatal|Error):',s),'failed RTL '+name)
 return sha(p)

def main(export=False):
 project=ET.parse(R/(NAME+'.gprj')).getroot()
 require(project.find('Device').get('pn')=='GW2A-LV18PG256C8/I7','wrong device')
 rtl=[R/x.get('path') for x in project.iter('File') if x.get('enable')=='1' and x.get('type')=='file.verilog']
 require(len(set(rtl))==len(rtl) and set(rtl)==set((R/'src').glob('*.v'))-{R/'src/ph_lqr_integral.v'},'RTL registration mismatch')
 require(rtl[-1]==R/'src'/(NAME+'.v'),'wrong top order')
 for n in (NAME+'_process_config.json','project_process_config.json'):
  config=json.loads(text(R/'impl'/n))
  require(config['TopModule']==NAME and str(config['Route_Maxfan'])=='100','wrong project setting '+n)
 require(dict(re.findall(r'IO_LOC\s+"([^"]+)"\s+(\w+)\s*;',text(R/'src'/(NAME+'.cst'))))==PINS,'source pins changed')
 params=json.loads(text(R/'tools/parameters.json'))
 defaults={int(i):int(v) for i,v in re.findall(r'^\s*(\d+):cfg_default=(-?\d+);',text(R/'src/rotary_parameters.vh'),re.M)}
 require(all(defaults[p['index']]==p['default']*p.get('scale',1) for p in params.values()),'registry defaults mismatch')
 profile=json.loads(text(R/'tools/user_tuned_parameters.json'))
 require(all(n in params and params[n]['default']==v for n,v in profile['full_parameter_set'].items()),'user defaults changed')
 require(defaults[15]==2700 and defaults[51]==-3 and defaults[14]==0 and defaults[10]==600,'latest user defaults missing')
 hostprofile=json.loads(text(R/'tools/default_tuning.json'))
 require(all(n in params and params[n]['default']==v for n,v in hostprofile.items()),'host profile mismatch')
 top=text(R/'src'/(NAME+'.v'));control=text(R/'src/ph_control.v');balance=text(R/'src/ph_lqr_balance.v')
 require('.target_offset(arm_target_offset)' in top and '.arm_position(arm_relative)' in top,'target/measurement paths missing')
 require('assign position_reference_enable=running;' in control and 'reanchor_bias' not in top,'balance origin may change on a fall')
 require('swing_position_anchor-arm_position' in control,'swing must use measured local displacement')
 require('.start(start_key)' in top and '.stop((stop_cmd&&!running)||key_stop)' in top,'D11 authority changed')
 require('assign integral=0' in balance and not re.search(r'ph_lqr_integral\s+\w+\s*\(',balance),'unexpected integral')
 require('&& !balance_sat && !lqr_position_limited' in control,'convergence checks absent')
 for name,val in [('ENC_TRIM_STEP_CDEG',500),('ENC_TRIM_LIMIT_CDEG',0),('ENC_REVERSE',1)]:
  require(re.search(name+r'\s*=\s*'+str(val)+r'\b',top),'wrong EC11 setting '+name)
 names=re.findall(r"'([^']+)'",re.search(r'\$Tests=@\((.*?)\)',text(R/'scripts/simulate.ps1'),re.S).group(1))
 require(len(names)==len(set(names))==28 and 'tb_v22_position_hold' in names,'wrong regression list')
 # A standalone bench edit does not invalidate unrelated test executions.
 # All RTL, shared simulation models, vectors and runner changes do.
 siminputs=rtl+list((R/'src').glob('*.vh'))+list((R/'sim').glob('*vectors.txt'))+[R/'sim/ads1115_model.sv',R/'sim/v16_lqi_reference.sv',R/'scripts/simulate.ps1',R/'scripts/run_sim.do']
 newest=max(p.stat().st_mtime for p in siminputs)
 def bench_time(n):
  p=R/'sim'/(('tb_at8236_bridge' if n=='tb_bridge' else n)+'.sv')
  return max(newest,p.stat().st_mtime)
 logs={n:check_log(n,bench_time(n)) for n in names}
 plant_hash=check_log('tb_l20_plant',bench_time('tb_l20_plant'))
 plant=text(R/'sim/build/tb_l20_plant.log')
 plant_cases=[dict(initial_deg=float(a),capture_ms=int(c),recovery_ms=int(r),stable_tail_ms=int(s)) for a,c,r,s in re.findall(r'RTL PLANT initial=([-\d.]+) capture_ms=\s*(\d+) recovery_ms=\s*(\d+) stable_tail_ms=\s*(\d+)',plant)]
 require(len(plant_cases)==2,'missing nonlinear model cases')
 positions={float(a):int(e) for a,e in re.findall(r'RTL PLANT POSITION initial=([-\d.]+) tail_max_error_cdeg=(\d+)',plant)}
 require(len(positions)==2 and max(positions.values())<=200,'model did not return near the original arm target')
 for case in plant_cases:case['tail_max_arm_error_cdeg']=positions[case['initial_deg']]
 host=subprocess.run([sys.executable,str(R/'tools/test_station.py')],cwd=R,text=True,capture_output=True)
 require(host.returncode==0 and 'Ran 16 tests' in host.stderr,'host regressions failed: '+host.stdout+host.stderr)
 inputs=digests();record=json.loads(text(R/'docs/build_inputs.json'))
 require(record['sha256']==inputs,'build inputs changed since implementation')
 bit=R/'impl/pnr'/(NAME+'.fs')
 require(bit.is_file() and bit.stat().st_size>100000 and bit.stat().st_mtime>=max((R/n).stat().st_mtime for n in inputs),'stale/missing bitstream')
 build=text(R/'impl/build.log')
 require('Bitstream generation completed' in build and not re.search(r'PA2024|^ERROR',build,re.M),'build failed')
 warns=re.findall(r'^WARN.*$',build,re.M);widths=[s for s in warns if '(EX3791)' in s]
 require(len(widths)==6 and all('ph_lqr_balance.v' in s for s in widths),'unexpected gain-width warnings')
 require(all('(NL0002)' in s or s in widths for s in warns),'unreviewed build warning')
 for n,w in [('KP',17),('CKP',17),('KD',14),('CKD',14),('KV',14),('LKP',14),('DZPWM',6)]:
  require(0<=params[n]['minimum'] and params[n]['maximum']*params[n]['scale']<2**(w-1),'gain width overflow '+n)
 timing=tables(text(R/'impl/pnr'/(NAME+'_tr_content.html')))
 labels={r[0]:r[1] for tab in timing for r in tab if len(r)==2}
 setup=int(labels['Numbers of Setup Violated Endpoints']);hold=int(labels['Numbers of Hold Violated Endpoints'])
 ftab=next(t for t in timing if t and 'Actual Fmax' in t[0]);fmax=float(ftab[1][3].split('(')[0])
 slacks=[float(r[1]) for tab in timing if tab and 'Path Slack' in tab[0] for r in tab[1:] if len(r)>1 and r[0].isdigit()]
 require(setup==hold==0 and fmax>=50 and slacks and min(slacks)>=0,'50MHz timing failed')
 pins=next(t[1:] for t in tables(text(R/'impl/pnr'/(NAME+'.pin.html'))) if t and t[0][0]=='Port Name')
 require({r[0]:r[2].split('/')[0] for r in pins}==PINS,'implemented pin map mismatch')
 require(all(r[3]=='Y' and r[7]=='LVCMOS33' and r[-1]=='3.3' for r in pins),'pin voltage/constraint mismatch')
 rpt=text(R/'impl/pnr'/(NAME+'.rpt.txt'));require(re.search(r'Latch\s*\|\s*0/',rpt),'latch inferred')
 resource={}
 for n in ('Logic','Register','CLS','DSP','BSRAM','IO'):
  m=re.search(r'^\s*'+n+r'\s*\|\s*([^|]+)\|\s*([^\r\n]+)',rpt,re.M)
  if m:resource[n]=dict(usage=m[1].strip(),utilization=m[2].strip())
 report=dict(project=NAME+'_encoder',firmware='LQ20',generated_utc=datetime.now(timezone.utc).isoformat(),passed=True,
  hardware_tested=False,hardware_downloaded=False,serial_connected=False,pins=PINS,resource=resource,
  timing=dict(clock_mhz=50,fmax_mhz=fmax,setup_violations=setup,hold_violations=hold,min_slack_ns=min(slacks)),
  rtl_tests=names,rtl_log_sha256=logs,host_tests=host.stdout+host.stderr,source_sha256=inputs,
  bitstream_sha256=sha(bit),bitstream_bytes=bit.stat().st_size,warnings=warns,
  defaults={k:profile['full_parameter_set'][k] for k in ('KP','KD','KV','LKP','DZPWM','PWM','UPTRIM')},
  ec11=dict(A='J13',B='F14',D='E16',step_cdeg=500,limit_cdeg=0,reverse=1),
  target_retention=dict(origin='fixed throughout one D11 session',swing='separate measured local position anchor',
   integration_test='12 moving falls; zero and +/-10-turn targets; sensor fault; knob during swing; manual restart',passed=True),
  model=dict(test='tb_l20_plant',log_sha256=plant_hash,cases=plant_cases,
   scope='Nominal inherited nonlinear plant with fixed original-model reference gains; not the user-tuned release defaults.'),
  limitations=['No physical download or mechanical validation.',
   'Inherited model is not identified for the machine; its times do not guarantee a sub-second physical launch.',
   'Fixed target coordinates do not eliminate static-friction tracking error or encoder pulse loss.'],
  validation_note='Current RTL and implementation verified; historical V20 research is not a V22 robustness certificate.')
 if export:
  dest=R/(NAME+'.fs')
  if dest.exists():dest.chmod(stat.S_IWRITE|stat.S_IREAD)
  shutil.copy2(bit,dest);require(sha(dest)==sha(bit),'export mismatch')
  (R/(NAME+'.fs.sha256')).write_text(sha(dest)+'  '+dest.name+'\n',encoding='ascii')
 if (R/(NAME+'.fs')).is_file() and sha(R/(NAME+'.fs'))==sha(bit):report['exported_file']=NAME+'.fs'
 for n in ('validation.json','validation_encoder.json'):
  (R/'docs'/n).write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
 print('PASS V22 verification:',len(names),'RTL tests + nonlinear reference model + 16 host tests;',report['timing'])
 return report

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--export',action='store_true');main(p.parse_args().export)
