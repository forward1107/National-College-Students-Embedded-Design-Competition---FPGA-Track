"""L20 serial owner / VOFA forwarder / bounded online experiment coordinator.
Import/replay/test never opens a serial port. Live access needs explicit --port.
Motor start/stop/reset/calibration/mode commands are absent from this program.
"""
from __future__ import annotations
import argparse,csv,json,math,socket,struct,time,sys
from pathlib import Path
from collections import deque
import ai_protocol as wire

ROOT=Path(__file__).resolve().parents[1]
PARAMS=json.loads((ROOT/'tools/parameters.json').read_text('utf-8'))
CHANNELS=('angle_deg','target_deg','angle_error_deg','velocity_deg_s','arm_relative_deg',
          'arm_velocity_deg_s','duty_percent','inner_integral_percent','requested_percent','fresh_number')
def command(text):
 parts=text.strip().upper().split()
 if len(parts)!=2 or parts[0] not in PARAMS:raise ValueError('Only L20 tuning parameters are accepted')
 name,value=parts
 if not value.lstrip('+-').isascii() or not value.lstrip('+-').isdigit():raise ValueError('ASCII integer required')
 value=int(value);p=PARAMS[name]
 if not p.get('writable',True):raise ValueError('V20 legacy integral parameter is read-only')
 if not p['minimum']<=value<=p['maximum']:raise ValueError('Parameter out of range')
 if 'choices' in p and value not in p['choices']:raise ValueError('Unsupported parameter choice')
 return name,value,p
def metrics(rows):
 if len(rows)<20:return dict(valid=False,reason='insufficient data')
 def mean(x):return sum(x)/len(x)
 e=[x['angle_error_deg'] for x in rows];pos=[x['arm_relative_deg'] for x in rows]
 u=[x['duty_percent'] for x in rows];integ=[x['inner_integral_percent'] for x in rows]
 std=math.sqrt(mean([(x-mean(e))**2 for x in e]))
 duration=(rows[-1]['time_ms']-rows[0]['time_ms'])/1000
 du=[u[i]-u[i-1] for i in range(1,len(u))]
 gaps=sum(not x['fresh'] for x in rows);missing_run=longest_missing=0
 for x in rows:
  missing_run=0 if x['fresh'] else missing_run+1
  longest_missing=max(longest_missing,missing_run)
 max_gap=max(rows[i]['time_ms']-rows[i-1]['time_ms'] for i in range(1,len(rows)))
 revisions={x.get('cfg_revision',0) for x in rows}
 pwm_step=math.sqrt(mean([v*v for v in du]));arm_mean=mean(pos)
 return dict(valid=duration>0 and gaps/len(rows)<=.01 and longest_missing<=1 and max_gap<30
             and len(revisions)==1 and all(x['running'] and x.get('phase',3)==3 for x in rows),
  duration_s=duration,angle_mean_deg=mean(e),angle_std_deg=std,angle_peak_deg=max(map(abs,e)),
  arm_span_deg=max(pos)-min(pos),arm_peak_deg=max(map(abs,pos)),arm_drift_deg_s=(pos[-1]-pos[0])/max(duration,.001),
  arm_mean_deg=arm_mean,frame_miss_fraction=gaps/len(rows),longest_missing_frames=longest_missing,
  pwm_step_rms_percent=pwm_step,integral_mean_percent=mean(integ),
  output_limit_fraction=mean([int(x['saturated']) for x in rows]),
  score=std+.2*abs(mean(e))+.02*(max(pos)-min(pos))+.03*abs(arm_mean)+.1*pwm_step,
  note='Telemetry tracking metrics; do not represent true physical angle accuracy or disturbance recovery.')
def healthy(m):
 return m['valid'] and m['angle_peak_deg']<10 and m['arm_peak_deg']<150 and abs(m['arm_drift_deg_s'])<8 and m['output_limit_fraction']<.01

class Experiment:
 """3x20s windows per candidate; reject trading position for quiet angle.
 Small coordinated Q/R-like gain scale trials; no target jumps/grid search.
 Candidate generation is local. Every changed gain remains firmware-ramped.
 """
 def __init__(self,baseline):
  self.baseline=dict(baseline);self.best=dict(baseline);self.best_metrics=None
  self.index=-1;self.windows=[];self.candidate=dict(baseline);self.done=False
  self.factors=[(1,1,1,1),(1,.98,1.02,1),(1,1.02,1.02,1),
                (1,1.02,1.04,1),(1,1.02,1.02,.98),(.99,1.02,1.02,1),(1.01,1.02,1.02,1)]
 def advance(self):
  self.index+=1;self.windows=[]
  if self.index>=len(self.factors):self.done=True;return {n:self.best[n] for n in ['KP','KD','KV','LKP']}
  self.candidate=dict(self.baseline)
  for n,f in zip(['KP','KD','KV','LKP'],self.factors[self.index]):self.candidate[n]=round(self.baseline[n]*f)
  return {n:self.candidate[n] for n in ['KP','KD','KV','LKP']}
 def observe(self,m):
  if not healthy(m):self.done=True;return 'veto',{n:self.best[n] for n in ['KP','KD','KV','LKP']}
  self.windows.append(m)
  if len(self.windows)<3:return 'collect',None
  aggregate={k:sum(x[k] for x in self.windows)/3 for k in ['score','angle_std_deg','arm_span_deg','pwm_step_rms_percent']}
  aggregate['arm_bias_abs_deg']=sum(abs(x['arm_mean_deg']) for x in self.windows)/3
  # Pareto-style guard: no >5% regression in any primary metric.
  if self.best_metrics is None or (aggregate['score']<self.best_metrics['score']*.98 and all(aggregate[k]<=self.best_metrics[k]*1.05+.01 for k in aggregate if k!='score')):
   self.best_metrics=aggregate;self.best=dict(self.candidate)
  return 'next',self.advance()

class Link:
 def __init__(self,port,log,serial_factory=None,udp_factory=None,raw_log=None):
  if serial_factory is None:
   from winserial import WindowsSerial
   serial_factory=WindowsSerial
  self.serial=serial_factory(port) # Only explicit live mode instantiates it.
  self.decoder=wire.Decoder();self.log=log;self.raw_log=raw_log;self.pending_rows=deque();self.latest=None
  self.udp=udp_factory() if udp_factory else socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
 def pump(self):
  raw=self.serial.read()
  if raw and self.raw_log:self.raw_log.write(raw);self.raw_log.flush()
  if not raw:time.sleep(.003)
  items=self.decoder.feed(raw)
  for item in items:
   self.log.write(json.dumps(dict(host_monotonic=time.monotonic(),**item))+'\n');self.log.flush()
   if item['type']=='telemetry':
    self.latest=item
    item['requested_percent']=item['speed_offset_cdeg']/10
    item['fresh_number']=float(item['fresh']);self.pending_rows.append(item)
    values=[float(item[n]) for n in CHANNELS]
    self.udp.sendto(struct.pack('<'+'f'*len(values),*values)+b'\x00\x00\x80\x7f',('127.0.0.1',1347))
  return items
 def request(self,text,index=None):
  expected_command=1 if text=='PING' else 3 if text.startswith('READ ') else 18
  self.serial.write((text+'\r\n').encode('ascii'));deadline=time.monotonic()+2
  while time.monotonic()<deadline:
   for x in self.pump():
    if x['type']=='reply' and x['command']==expected_command and (index is None or x['index']==index):
     if x['error']:raise RuntimeError(f'Firmware rejected {text}: {x}')
     return x['value']
  raise TimeoutError(text)
 def set(self,name,value):
  _,value,p=command(f'{name} {value}')
  self.request(f'{name} {value}',p['index'])
  actual=self.request(f'READ {p["index"]}',p['index'])
  if actual!=value*p['scale']:raise RuntimeError('readback mismatch')
 def close(self):self.serial.close();self.udp.close()

def live(args):
 out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
 with (out/'telemetry.jsonl').open('a',encoding='utf-8') as log, (out/'uart.bin').open('ab') as raw_log:
  link=Link(args.port,log,raw_log=raw_log)
  try:
   if link.request('PING')!=0x4c513230:raise RuntimeError('Only LQ20 firmware is accepted; no parameters written')
   baseline={}
   for n,p in PARAMS.items():
    stored=link.request(f'READ {p["index"]}',p['index']);baseline[n]=int(stored/p['scale'])
   (out/'parameters_before.json').write_text(json.dumps(baseline,indent=2),encoding='utf-8')
   if args.tune:
    from model_guard import check
    check(baseline)
   exp=Experiment(baseline) if args.tune else None
   candidate=dict(baseline)
   if exp:exp.advance() # Baseline candidate uses current values; no UART write.
   # Manual queue is a .json file containing {"parameter": integer}; renamed on success.
   window=[];last_time=None;settle_until=time.monotonic()+5;short=deque();last_bias=0;biased_since=None;was_running=False;suspended=False;stale_count=0
   def apply(group):
    nonlocal settle_until
    from model_guard import check
    r=link.latest
    swing_only=all(PARAMS[n].get('group')=='swing' for n in group)
    if r is None or (r['running'] and (not r['fresh'] or (not swing_only and (r.get('phase',3)!=3 or abs(r['angle_error_deg'])>8 or abs(r['arm_relative_deg'])>120)))):
     raise ValueError('Outside bounded, fresh telemetry envelope; no tuning write')
    if not swing_only:check(dict(candidate,**group))
    start=dict(candidate);event=dict(before=start,requested=group,time_ms=link.latest['time_ms'] if link.latest else None)
    ramp_ms=max([abs(v-candidate.get(n,v))*(10 if n=='UPTRIM' else 1)/(16 if n=='KP' else 2 if n in ['KD','KV','LKP'] else 1) for n,v in group.items()]+[0])
    for n,v in group.items():
     if v!=candidate.get(n):link.set(n,v);candidate[n]=v
    settle_until=time.monotonic()+5+ramp_ms/1000
    event.update(after=candidate.copy(),ack_readback_confirmed=True,ramp_wait_s=5+ramp_ms/1000,motor_commands_sent=False)
    with (out/'online_events.jsonl').open('a',encoding='utf-8') as f:f.write(json.dumps(event)+'\n')
   status_at=0
   while True:
    link.pump()
    if link.latest and time.monotonic()-status_at>.1:
     status=dict(last_row=link.latest,parameters=candidate.copy(),host_monotonic=time.monotonic(),
       decoder_crc_errors=link.decoder.crc_errors,decoder_header_errors=link.decoder.header_errors,
       tuning_active=bool(exp and not exp.done))
     temporary=out/'latest.tmp'
     try:
      temporary.write_text(json.dumps(status),encoding='utf-8');temporary.replace(out/'latest.json')
     except PermissionError:pass # A reader may briefly lock the snapshot; capture continues.
     status_at=time.monotonic()
    while link.pending_rows:
     row=link.pending_rows.popleft();now=time.monotonic()
     if last_time is not None and row['time_ms']<last_time:raise RuntimeError('Board reset detected; tuning suspended; no old parameters restored')
     last_time=row['time_ms']
     if not row['running']:window=[];short.clear();was_running=False;suspended=False;stale_count=0;continue
     if row.get('phase',3)!=3:
      window=[];short.clear();was_running=False;continue
     if not was_running:settle_until=now+5;was_running=True
     short.append(row)
     while len(short)>240:short.popleft()
     # Safety veto never sends motor commands. Operator retains D11 authority.
     stale_count=stale_count+1 if not row['fresh'] else 0
     if abs(row['arm_relative_deg'])>=180 or abs(row['angle_error_deg'])>=20 or stale_count>=2:
      if exp:exp.done=True
      if not suspended:print('TUNING SUSPENDED: D11 remains under operator control',flush=True)
      suspended=True;continue
     if suspended:continue
     # Re-center persistent small-signal bias through the live reference, only
     # in a well-conditioned bounded-motion segment. Never reset/erase I.
     # Board units: error offset = -I*102400/KP cdeg. Max 0.05deg/s trim.
     m=metrics(list(short)) if len(short)>160 else {'valid':False}
     if args.bias_governor and healthy(m) and abs(m['integral_mean_percent'])>.45*candidate['ILIM']:
      biased_since=biased_since or now
      if now-biased_since>5 and now-last_bias>1 and abs(m['arm_drift_deg_s'])<2:
       trim=candidate['UPTRIM']+(-5 if m['integral_mean_percent']>0 else 5)
       trim=max(-1500,min(1500,trim));link.set('UPTRIM',trim);candidate['UPTRIM']=trim;last_bias=now
       window=[];settle_until=now+8 # Exclude target transition from gain ranking.
       if exp:exp.windows=[];exp.best_metrics=None
     else:biased_since=None
     if exp and not exp.done and now>=settle_until:
      window.append(row)
      if (window[-1]['time_ms']-window[0]['time_ms'])>=20000:
       m=metrics(window);window=[]
       # Integral headroom is a condition, not a score reward.
       if abs(m['integral_mean_percent'])>.8*candidate['ILIM']:m['valid']=False
       action,group=exp.observe(m)
       with (out/'windows.jsonl').open('a',encoding='utf-8') as f:f.write(json.dumps(dict(candidate=candidate.copy(),action=action,metrics=m))+'\n')
       print(action,m,flush=True)
       if group:
        try:apply(group)
        except ValueError as err:exp.done=True;print('MODEL VETO',err,flush=True)
    queue=out/'commands.json'
    if queue.exists():
     group=json.loads(queue.read_text('utf-8'));[command(f'{n} {v}') for n,v in group.items()]
     try:
      apply(group);queue.replace(out/f'commands_applied_{time.time_ns()}.json');window=[]
      if exp:exp.done=True # Explicit manual tuning supersedes automatic gain trials.
     except ValueError as err:
      queue.replace(out/f'commands_rejected_{time.time_ns()}.json');print('MODEL VETO',err,flush=True)
  finally:link.close()

def replay(path,out):
 rows=[]
 if str(path).lower().endswith('.csv'):
  for row in csv.DictReader(Path(path).open(encoding='utf-8-sig')):
   if row.get('type')!='telemetry':continue
   for n in ['time_ms','angle_error_deg','arm_relative_deg','duty_percent','inner_integral_percent']:row[n]=float(row[n])
   for n in ['running','fresh','saturated']:row[n]=row[n] in ['True','1']
   rows.append(row)
 else:
  for line in Path(path).open(encoding='utf-8-sig'):
   x=json.loads(line)
   if x.get('type')=='telemetry':rows.append(x)
 windows=[];current=[]
 for row in rows:
  if not row['running'] or (current and row['time_ms']<current[-1]['time_ms']):current=[];continue
  current.append(row)
  if current[-1]['time_ms']-current[0]['time_ms']>=20000:windows.append(metrics(current));current=[]
 Path(out).write_text(json.dumps(windows,indent=2),encoding='utf-8');print('Offline windows',len(windows))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--port');p.add_argument('--tune',action='store_true');p.add_argument('--bias-governor',action='store_true');p.add_argument('--replay');p.add_argument('--out',default=str(ROOT/'captures/v20_session'))
 a=p.parse_args()
 if a.replay:replay(a.replay,a.out)
 elif a.port:live(a)
 else:p.error('Use --replay for offline work, or an explicit --port for future hardware access')
