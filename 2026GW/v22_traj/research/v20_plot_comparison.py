"""Scientific figures from frozen model evidence; no hardware claim."""
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from v20_design import R

def main():
 d=json.loads((R/'docs/frozen_validation.json').read_text('utf-8'))['metrics']
 robust=json.loads((R/'docs/robustness.json').read_text('utf-8'))
 keys=[('encoder_speed_rmse_deg_s','Encoder speed RMSE (deg/s)'),
       ('pwm_rms_percent','PWM RMS (%)'),('angle_rms_deg','Rod angle RMS (deg)'),
       ('arm_mean_abs_deg','Mean absolute arm bias (deg)'),
       ('max_angle_deg','Peak rod error (deg)'),
       ('pwm_variation_percent_ms','PWM absolute variation (%/ms)')]
 fig,axes=plt.subplots(2,3,figsize=(12,7))
 for ax,(key,label) in zip(axes.flat,keys):
  values=[d[n][key] for n in ['V19_baseline','V20_selected']]
  bars=ax.bar(['V19','V20'],values,color=['#9da9b5','#167c80'],width=.58)
  ax.set_title(label,fontsize=11);ax.set_ylim(0,max(values)*1.24);ax.spines[['top','right']].set_visible(False)
  ax.bar_label(bars,fmt='%.3f',padding=3,fontsize=10);ax.grid(axis='y',alpha=.15);ax.set_axisbelow(True)
 fig.suptitle('V20 frozen comparison: 512 paired nonlinear balance/disturbance cases\n'
  'Simulation only; no hardware test. Lower is better; V20 does not improve every metric.',fontsize=12)
 fig.text(.5,.015,'Separate fixed-parameter linear grid: V19 111/1296 unstable; V20 0/1296. Finite model coverage only.',ha='center',fontsize=10)
 fig.tight_layout(rect=(0,.045,1,.91));fig.savefig(R/'docs/V20_comparison.png',dpi=160);plt.close(fig)
 print('Wrote docs/V20_comparison.png')

if __name__=='__main__':main()
