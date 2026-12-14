import unittest,json,math,struct,io
from station import command,metrics,healthy,Experiment,PARAMS,Link
from ai_protocol import Decoder,frame

def rows(offset=0):
 return [dict(time_ms=i*13,angle_error_deg=.2*math.sin(i*.02),arm_relative_deg=offset+2*math.sin(i*.003),
  duty_percent=math.sin(i*.01),inner_integral_percent=.1,running=True,fresh=True,saturated=False) for i in range(1600)]
class Tests(unittest.TestCase):
 def test_direction_commissioning(self):
  from direction_config import configure,direction_command
  for n in ['MDIR','EDIR']:
   for v in [-1,1]:self.assertEqual(direction_command(n,v)[0],f'{n} {v}')
   for v in [0,2,-2,True,1.0]:
    with self.assertRaises(ValueError):direction_command(n,v)
  class Mock:
   def __init__(self,running=False,identity=0x4c513230):self.running=running;self.identity=identity;self.values={7:-1,8:-1};self.commands=[]
   def request(self,s,index=None):
    self.commands.append(s)
    if s=='PING':return self.identity
    if s.startswith('READ '):return self.values[int(s.split()[1])]
    n,v=s.split();self.values[8 if n=='MDIR' else 7]=int(v);return int(v)
   def pump(self):return [dict(type='telemetry',running=self.running,motor_enable=self.running)]
  m=Mock();r=configure(m,1,-1);self.assertEqual(r['after'],dict(MDIR=1,EDIR=-1))
  self.assertEqual(m.commands,['PING','READ 8','READ 7','MDIR 1','READ 8','EDIR -1','READ 7'])
  for m in [Mock(True),Mock(identity=0x4c513133)]:
   with self.assertRaises(RuntimeError):configure(m,1,1)
   self.assertFalse(any(x.startswith(('MDIR ','EDIR ')) for x in m.commands))
 def test_commands(self):
  for n,p in PARAMS.items():
   if not p.get('writable',True):continue
   for v in [p['minimum'],p['maximum']]:self.assertEqual(command(f'{n} {v}')[1],v)
   for v in [p['minimum']-1,p['maximum']+1]:
    with self.assertRaises(ValueError):command(f'{n} {v}')
 def test_authority(self):
  for s in ['RUN 1','STOP 0','MODE 2','CALIB 1','MDIR 1','EST 2','KP 32000\nSTOP','KP 3.2']:
   with self.assertRaises(ValueError):command(s)
 def test_health(self):
  x=rows();self.assertTrue(healthy(metrics(x)))
  x[500]['fresh']=False;self.assertTrue(healthy(metrics(x)))
  x[501]['fresh']=False;self.assertFalse(healthy(metrics(x)))
  self.assertFalse(healthy(metrics(rows(190))))
 def test_center_and_revision(self):
  self.assertGreater(metrics(rows(15))['score'],metrics(rows(0))['score'])
  x=rows()
  for i,r in enumerate(x):r['cfg_revision']=1 if i<800 else 2
  self.assertFalse(metrics(x)['valid'])
 def test_swing_excluded_from_balance_metrics(self):
  x=rows();x[500]['phase']=2
  self.assertFalse(metrics(x)['valid'])
 def test_swing_registry(self):
  swing={n:p for n,p in PARAMS.items() if p.get('group')=='swing'}
  self.assertEqual(len(swing),27)
  for n,p in swing.items():self.assertEqual(command(f'{n} {p["default"]}')[1],p['default'])
 def test_v20_defaults_and_deadband(self):
  with self.assertRaises(ValueError):command('AWDB 1')
  from pathlib import Path
  import re
  p=Path(__file__).resolve().parents[1]/'src/rotary_parameters.vh'
  d={int(a):int(b) for a,b in re.findall(r'^\s*(\d+):cfg_default=(-?\d+);',p.read_text('utf-8'),re.M)}
  self.assertEqual((d[8],d[7],d[60]),(-1,1,8))
 def test_continuity(self):
  x=rows()
  for r in x[500:]:r['time_ms']+=1000
  self.assertFalse(metrics(x)['valid'])
 def test_windows(self):
  base={n:max(p['minimum'],0) for n,p in PARAMS.items()};base.update(KP=32911,KD=2433,KV=1619,LKP=1459)
  e=Experiment(base);e.advance();m=metrics(rows())
  for _ in range(2):self.assertEqual(e.observe(m),('collect',None))
  self.assertEqual(e.observe(m)[0],'next');self.assertEqual(e.best,base)
  bad=metrics(rows(200));self.assertEqual(e.observe(bad)[0],'veto');self.assertTrue(e.done)
 def test_experiment_preserves_live_reference(self):
  base={n:max(p['minimum'],0) for n,p in PARAMS.items()};base.update(KP=32911,KD=2433,KV=1619,LKP=1459,UPTRIM=-650,ITRACK=20)
  e=Experiment(base)
  for _ in range(6):
   group=e.advance()
   self.assertEqual(set(group),{'KP','KD','KV','LKP'})
   self.assertNotIn('UPTRIM',group);self.assertNotIn('ITRACK',group)
 def test_crc_corruption(self):
  raw=frame(1,list(range(28)));bad=bytearray(raw);bad[50]^=1
  d=Decoder();out=d.feed(bytes(bad)+raw);self.assertEqual(len(out),1);self.assertGreater(d.crc_errors,0)
 def test_ads16_and_prediction_marker(self):
  words=[0]*28;words[6]=65535;words[3]=1<<26;words[9]=12345;words[10]=-7500
  out=Decoder().feed(frame(1,words))[0]
  self.assertEqual(out['adc'],65535)
  self.assertEqual(out['arm_velocity_deg_s'],-75)
  self.assertEqual(out['arm_rpm'],-12.5)
  self.assertAlmostEqual(out['rod_rpm'],20.575)
  self.assertTrue(out['prediction_only'])
  self.assertFalse(out['running'])
 def test_fragmentation(self):
  raw=frame(2,[1,0,0x4c513230,0]);d=Decoder();out=[]
  for b in raw:out+=d.feed(bytes([b]))
  self.assertEqual(out[0]['value'],0x4c513230)
 def test_mock_serial_transaction(self):
  class Mock:
   def __init__(self,port):self.data=b'';self.values={};self.commands=[]
   def read(self):x=self.data;self.data=b'';return x
   def write(self,b):
    s=b.decode().strip();self.commands.append(s)
    if s=='PING':reply=[1,0,0x4c513230,0]
    elif s.startswith('READ '):i=int(s.split()[1]);reply=[3,i,self.values[i],0]
    else:
     n,v,p=command(s);self.values[p['index']]=v*p['scale'];reply=[18,p['index'],v,0]
    self.data+=frame(2,reply)
   def close(self):pass
  class UDP:
   def sendto(self,*a):pass
   def close(self):pass
  link=Link('MOCK',io.StringIO(),Mock,UDP)
  self.assertEqual(link.request('PING'),0x4c513230)
  link.set('UPTRIM',-650);link.set('DZPWM',2);link.set('SETVC',125)
  self.assertEqual(link.serial.commands,['PING','UPTRIM -650','READ 51','DZPWM 2','READ 14','SETVC 125','READ 36']);link.close()
 def test_model_guard(self):
  from model_guard import check
  current={n:p['default'] for n,p in PARAMS.items()}
  # The user selected this real-machine profile; the inherited model guard
  # must still reject its extreme cases rather than silently waive the gate.
  with self.assertRaises(ValueError):check(current)
  # A fixed original-model fixture must restore all changed gains, including
  # the later KV/DZPWM/PWM updates, rather than inherit release defaults.
  good=dict(current,KP=32167,KV=1821,LKP=3002,UPTRIM=-110,DZPWM=1,PWM=50,ECOEF=150000,ABBETA=32,EBSHIFT=6)
  self.assertLess(check(good),1)
  with self.assertRaises(ValueError):check(dict(good,ABBETA=64,ABALPHA=64))
  with self.assertRaises(ValueError):check(dict(good,LKI=128))
if __name__=='__main__':unittest.main()
