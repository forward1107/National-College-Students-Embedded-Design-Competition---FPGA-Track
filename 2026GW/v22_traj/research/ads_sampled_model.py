"""Shared V20 sampled model for audit and host tuning feasibility checks."""
from v20_design import FACTOR,radius,BASE
def lifted_radius(params,inertia=1.,motor=1.,rate=860,measurement_delay_ms=1,phase=0,output_delay=True,local_gain=1.):
 if not output_delay:raise ValueError('V20 validates the real one-frame output delay')
 p=dict(BASE);p.update(params)
 return radius(p,inertia=inertia,motor=motor,rate=rate,delay=measurement_delay_ms,phase=phase,local_gain=local_gain,encoder_slope=.25 if p['EFILT']==2 else 1.)
