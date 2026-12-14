"""Physical consistency: positive inertia, energy/work and linearization."""
import json,hashlib
from dataclasses import asdict
import numpy as np
from model_math import Plant,continuous
from v20_design import R
def rhs(x,u,p):
 _,w,a,v=x;m,l,r=p.mass,p.length_com,p.arm_radius
 j=p.pendulum_inertia_com+m*l*l
 a11=p.arm_inertia+m*r*r+j*np.sin(a)**2;cross=-m*r*l*np.cos(a)
 tau=p.torque_constant/p.resistance*(u-p.back_emf*w)
 f1=tau-j*np.sin(2*a)*w*v-m*r*l*np.sin(a)*v*v
 f2=m*p.gravity*l*np.sin(a)+.5*j*np.sin(2*a)*w*w
 det=a11*j-cross*cross
 return np.array([w,(j*f1-cross*f2)/det,v,(a11*f2-cross*f1)/det])
def main():
 p=Plant();a,b=continuous(p);eps=1e-20
 jac=np.column_stack([np.imag(rhs(np.eye(4,dtype=complex)[i]*eps*1j,0,p))/eps for i in range(4)])
 bj=np.imag(rhs(np.zeros(4),eps*1j,p))/eps
 assert np.max(abs(jac-a))<1e-10 and np.max(abs(bj-b[:,0]))<1e-10
 rng=np.random.default_rng(202020);worst=0.;minimum=1.;j=p.pendulum_inertia_com+p.mass*p.length_com**2
 for _ in range(2000):
  x=rng.uniform([-np.pi,-15,-np.pi,-25],[np.pi,15,np.pi,25]);u=rng.uniform(-6,6)
  _,w,angle,v=x;m,l,r=p.mass,p.length_com,p.arm_radius
  a11=p.arm_inertia+m*r*r+j*np.sin(angle)**2;cross=-m*r*l*np.cos(angle)
  minimum=min(minimum,float(np.linalg.eigvalsh([[a11,cross],[cross,j]]).min()))
  grad=np.array([0,a11*w+cross*v,.5*j*np.sin(2*angle)*w*w+m*r*l*np.sin(angle)*w*v-m*p.gravity*l*np.sin(angle),cross*w+j*v])
  tau=p.torque_constant/p.resistance*(u-p.back_emf*w)
  worst=max(worst,float(abs(grad@rhs(x,u,p)-tau*w)))
 assert minimum>0 and worst<1e-10
 report=dict(plant=asdict(p),random_states=2000,inertia_min_eigenvalue=minimum,
   max_energy_work_residual_w=worst,linearization_A_error=float(np.max(abs(jac-a))),linearization_B_error=float(np.max(abs(bj-b[:,0]))),
   equations=dict(M11='J_arm + m*r^2 + (J_com + m*l^2)*sin(alpha)^2',M12='-m*r*l*cos(alpha)',M22='J_com + m*l^2',
    kinetic_energy='0.5*M11*omega^2 + M12*omega*alpha_dot + 0.5*M22*alpha_dot^2',potential_energy='m*g*l*cos(alpha)',work='d(T+V)/dt = motor_torque*omega'),
   physical_identification=False,limitations=['Consistency checks cannot identify actual inertia, friction, backlash or electrical constants.'],
   input_sha256={f'research/{n}':hashlib.sha256((R/'research'/n).read_bytes()).hexdigest() for n in ['v20_model_check.py','model_math.py']})
 (R/'docs/model_consistency.json').write_text(json.dumps(report,indent=2)+'\n','utf-8')
 print('PASS physical model checks',minimum,worst)
if __name__=='__main__':main()
