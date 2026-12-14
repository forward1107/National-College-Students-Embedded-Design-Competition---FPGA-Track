"""Paired nonlinear balance/disturbance and quantization trials for finalists.
Both simplified inherited and angle-dependent-inertia Furuta equations are used.
No claim that these assumed uncertainties identify the user's real apparatus.
"""
from pathlib import Path
import json,hashlib
import numpy as np
from v20_design import R,BASE

def filter_step(delta,residual,velocity,p):
 raw=residual+delta.astype(np.int64)*65536-velocity
 innovation=raw.copy()
 if p['EFILT']==2:
  mag=np.abs(raw);innovation=np.sign(raw)*np.where(mag<=32768,(mag+2)//4,mag-24576)
 # Symmetric nearest shift avoids a signed truncation DC bias at rest.
 def shift(v,n):return np.sign(v)*((np.abs(v)+(1<<(n-1)))>>n)
 residual=raw-shift(innovation,p['EASHIFT'])
 velocity=np.clip(velocity+shift(innovation,p['EBSHIFT']),-64*65536,64*65536)
 return residual,velocity

def corpus(count,seed):
 rng=np.random.default_rng(seed)
 return dict(inertia=rng.choice([.5,.7,1.,1.5,2.],count),motor=rng.uniform(.7,1.3,count),
  supply=rng.uniform(10,14,count),delay=rng.integers(0,4,count),lag=rng.choice([0.,1.,2.],count),
  rate=rng.choice([770,860,950],count),noise=rng.choice([.03,.1,.25],count),
  deadband=rng.uniform(0,30,count),impulse=rng.choice([.5,1.,1.5],count)*rng.choice([-1.,1.],count),
  arm_load=rng.uniform(-.003,.003,count),rod_load=rng.uniform(-.0015,.0015,count),
  full=rng.choice([False,True],count),initial=rng.uniform(-6,6,count),offset=rng.uniform(-.5,.5,count))

def simulate(p,c,seed=20,steps=10000,trace=False):
 n=len(c['inertia']);rng=np.random.default_rng(seed);dt=.001
 m=.14;l=.0675;r=.156;j=.14*(l*l+.018**2)/3
 j2=j+m*l*l;j1=(j+m*l*l)*c['inertia']+m*r*r
 x=np.zeros((n,4));x[:,2]=np.deg2rad(c['initial']);x[:,0]=c['offset']*2*np.pi/1040
 rod=x[:,2].copy();rv=np.zeros(n);ah=x[:,0].copy();wv=np.zeros(n)
 enc_prev=np.rint(x[:,0]/(2*np.pi)*1040).astype(np.int64)
 residual=np.zeros(n,dtype=np.int64);vc=np.zeros(n,dtype=np.int64)
 hist=np.tile(x[:,2],(4,1));adc_acc=np.zeros(n,dtype=int);measurement=x[:,2].copy()
 old=np.zeros(n);va=np.zeros(n);command=np.zeros(n);failed=np.zeros(n,dtype=bool)
 phase_acc=np.zeros(n,dtype=int);max_angle=np.zeros(n);max_arm=np.zeros(n)
 sq_angle=np.zeros(n);sq_pwm=np.zeros(n);variation=np.zeros(n);tail_bias=np.zeros(n)
 speed_error=np.zeros(n);tail_count=0;rows=[];old_duty=np.zeros(n)
 def rhs(v,u,t):
  si=np.sin(v[:,2]);co=np.cos(v[:,2]);s2=np.sin(2*v[:,2]);full=c['full']
  a11=j1+np.where(full,j2*si*si,0);cross=-m*r*l*co;den=a11*j2-cross*cross
  f1=.1797*c['motor']/4.286*(u-.2087*v[:,1])-m*r*l*v[:,3]**2*si
  f1-=np.where(full,j2*s2*v[:,1]*v[:,3],0)
  if 5000<=t<5400:f1+=c['arm_load']
  f2=m*9.8*l*si+np.where(full,.5*j2*s2*v[:,1]**2,0)
  if 6500<=t<6650:f2+=c['rod_load']
  return np.column_stack([v[:,1],(j2*f1-cross*f2)/den,v[:,3],(a11*f2-cross*f1)/den])
 for t in range(steps):
  if t==2000:x[:,3]+=c['impulse']
  if t==7500:x[:,1]+=.6*np.sign(c['impulse'])
  hist[1:]=hist[:-1].copy();hist[0]=x[:,2]
  adc_acc+=c['rate'];fresh=adc_acc>=1000;adc_acc[fresh]-=1000
  if 4000<=t<4004:fresh[:]=False
  z=hist[c['delay'],np.arange(n)]+np.deg2rad(rng.normal(size=n)*c['noise'])
  if t==3000:z+=np.deg2rad(2.)
  z=np.rint(z/np.deg2rad(345/26400))*np.deg2rad(345/26400)
  pred=rod+rv*dt;error=z-pred
  # Same two-frame influence cap as the ADC observer, then persistent motion.
  large=np.abs(error)>np.deg2rad(.5)
  phase_acc=np.where(fresh&large,phase_acc+1,0)
  error=np.where((phase_acc<3)&large,np.clip(error,-np.deg2rad(.5),np.deg2rad(.5)),error)
  rod=pred+fresh*p['ABALPHA']/1024*error
  rv+=fresh*p['ABBETA']/1024/dt*error
  enc=np.rint(x[:,0]/(2*np.pi)*1040).astype(np.int64);delta=enc-enc_prev;enc_prev=enc
  if p['EFILT']==0:wv+=((delta*2*np.pi/1040/dt)-wv)/2**p['VSHIFT']
  else:
   residual,vc=filter_step(delta,residual,vc,p)
   q8=np.sign(vc)*((np.abs(vc)+128)>>8);wv=q8/256*2*np.pi/1040/dt
  # Board-error coordinate conversion, integer cdeg and permille calculation.
  ang=np.rint(-np.rad2deg(rod)*100);vel=np.rint(-np.rad2deg(rv)*100)
  armv=np.trunc(np.rad2deg(wv)*100);pos=-np.trunc(enc*36000/1040)
  base=np.trunc((p['KP']*ang+p['KD']*vel+p['KV']*armv-p['LKP']*pos)/102400)
  duty=base+np.trunc(np.clip(base,-50,50)*p['DZPWM']*10/50)
  duty=np.clip(duty,-500,500);duty=np.clip(duty,old_duty-100,old_duty+100)
  command=duty*c['supply']/1000
  factor=np.where(c['lag']==0,1,1-np.exp(-1/np.maximum(c['lag'],.001)))
  va+=(old-va)*factor;old=command.copy()
  volts=np.sign(va)*np.maximum(np.abs(va)-c['deadband']*c['supply']/1000,0)
  a=rhs(x,volts,t);b=rhs(x+dt*a/2,volts,t);cc=rhs(x+dt*b/2,volts,t);d=rhs(x+dt*cc,volts,t)
  x+=dt*(a+2*b+2*cc+d)/6
  deg=np.abs(np.rad2deg(x[:,2]));failed|=(deg>25)|~np.all(np.isfinite(x),axis=1)
  max_angle=np.maximum(max_angle,deg);max_arm=np.maximum(max_arm,np.abs(np.rad2deg(x[:,0])))
  # Failed cases cannot overflow and contaminate surviving cases.
  x[failed]=0;rod[failed]=0;rv[failed]=0;vc[failed]=0;residual[failed]=0
  if t>=8000:
   sq_angle+=deg**2;sq_pwm+=(duty/10)**2;variation+=np.abs(duty-old_duty)/10
   tail_bias+=np.rad2deg(x[:,0]);speed_error+=(np.rad2deg(wv-x[:,1]))**2;tail_count+=1
  if trace and t%5==0:rows.append([t,*x[0],duty[0],wv[0]])
  old_duty=duty
 metrics=dict(cases=n,failures=int(sum(failed)),max_angle_deg=float(max(max_angle)),
  angle_rms_deg=float(np.sqrt(np.mean(sq_angle/tail_count))),
  pwm_rms_percent=float(np.sqrt(np.mean(sq_pwm/tail_count))),
  pwm_variation_percent_ms=float(np.mean(variation/tail_count)),
  encoder_speed_rmse_deg_s=float(np.sqrt(np.mean(speed_error/tail_count))),
  arm_mean_abs_deg=float(np.mean(np.abs(tail_bias/tail_count))),max_arm_excursion_deg=float(max(max_arm)))
 return metrics,rows

def main():
 report=json.loads((R/'docs/lqr_filter_search.json').read_text('utf-8'))
 train=corpus(96,2201);valid=corpus(192,2202);results=[]
 for candidate in report['finalists']:
  p=candidate['parameters'];train_result,_=simulate(p,train,seed=2203)
  result=dict(name=candidate['name'],family=candidate['family'],parameters=p,training=train_result,
              worst_linear_radius=candidate.get('worst_radius',99),Q=candidate.get('Q'),R=candidate.get('R'),design_model=candidate.get('design_model'))
  results.append(result);print(result['name'],train_result,flush=True)
 # Selection is made on the training set. Held-out results are reported without
 # silently retuning on failed held-out samples.
 results.sort(key=lambda a:(a['training']['failures'],a['training']['angle_rms_deg']+
                           .02*a['training']['pwm_variation_percent_ms']+.002*a['training']['arm_mean_abs_deg']))
 selected=results[0]
 for result in results:
  result['held_out'],_=simulate(result['parameters'],valid,seed=2204)
  print('HELD_OUT',result['name'],result['held_out'],flush=True)
 out=dict(training_seed=2201,held_out_seed=2202,training_cases=96,held_out_cases=192,
          selected=selected,results=results,hardware_tested=False,
          selection='Training failures first, then angle RMS + 0.02*PWM variation + 0.002*arm mean error; held-out set never used to retune.',
          input_sha256={f'research/{n}':hashlib.sha256((R/'research'/n).read_bytes()).hexdigest() for n in ['v20_design.py','v20_nonlinear.py','model_math.py']},
          limitations=['Balance trials only; swing/capture, sensor faults and pin timing are separate RTL tests.',
                       'Finite synthetic disturbance cases do not prove global or physical robust stability.',
                       'Plant inertia, motor, friction and supply ranges are explicit assumptions, not identification data.'])
 (R/'docs/nonlinear_comparison.json').write_text(json.dumps(out,indent=2)+'\n','utf-8')
 (R/'research/selected_v20.json').write_text(json.dumps(selected,indent=2)+'\n','utf-8')
 print('SELECTED',selected['name'],selected['parameters'],flush=True)
if __name__=='__main__':main()
