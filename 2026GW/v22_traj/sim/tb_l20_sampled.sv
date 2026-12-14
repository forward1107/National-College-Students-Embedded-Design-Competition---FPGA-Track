`timescale 1ns/1ps
`include "rotary_defs.vh"
// Actual RTL feedback around V16's nominal simplified nonlinear Furuta plant.
// 860SPS quantized delayed angle, actual RTL observer, quantized encoder/IIR,
// finite blind arc prediction, 1ms motor delay and configurable motor deadband.
module tb_l20_sampled;
 reg clk=0;always #10 clk=~clk;
 reg rst_n=0,tick=0,start=0,stop=0,cycle_mode=0,mode_write=0,ready=1,fresh=1,pid_changed=0,clear_warnings=0;
 reg[2:0]mode_value=1;reg[`CFG_BITS-1:0]cfg;`include "rotary_parameters.vh"
 reg sample_valid=0,drive_negative=0,energy_overrun=0;
 reg signed[31:0]applied_feedback=0,position_error=0,angle=18000,velocity=0,arm_velocity=0,deficit=0;
 wire signed[31:0]start_error=angle,start_velocity=velocity;
 wire running,motor_enable,saturated,observe_speed_active,position_reference_enable,lqr_position_limited;
 wire[2:0]selected,phase;wire signed[31:0]duty,observe_speed_ref,observe_offset,observe_inner,observe_integral,observe_position_term;
 wire[31:0]warnings,energy_percent;wire[7:0]start_denied;
 wire converged,position_reanchor;
 wire signed[31:0]arm_position=-position_error;
 wire signed[31:0] ref_velocity=32'sd0;   // 速度前馈输入：回归里置 0
 ph_control dut(.*);
 reg obs_sample=0,obs_fresh=1;reg signed[31:0]obs_angle=18000;
 wire signed[31:0]obs_position,obs_velocity;wire obs_valid;
 ph_alpha_beta #(.ASYNC_ADC(1)) observer(.clk(clk),.rst_n(rst_n),.clear(1'b0),.sample_valid(obs_sample),
 .measurement_fresh(obs_fresh),.robust_enable(1'b1),.angle_cdeg(obs_angle),.elapsed_ms(32'd1),
 .alpha_q10(cfg[`P_ABALPHA*32+:32]),.beta_q10(cfg[`P_ABBETA*32+:32]),.gate_cdeg(cfg[`P_KE*32+:32]),
 .velocity_cdeg_s(obs_velocity),.measurement_cdeg(obs_position),.result_valid(obs_valid));
 reg enc_sample=0;reg signed[31:0]enc_delta=0;wire signed[31:0]enc_velocity_q8;
 ph_encoder_velocity encoder_filter(.clk(clk),.rst_n(rst_n),.clear(1'b0),.sample_valid(enc_sample),
 .delta_count(enc_delta),.mode(cfg[`P_EFILT*32+:2]),.alpha_shift(cfg[`P_EASHIFT*32+:3]),
 .beta_shift(cfg[`P_EBSHIFT*32+:4]),.velocity_counts_q8(enc_velocity_q8),.result_valid());
 reg full_model=0;
 integer adc_acc,z_previous,enc_previous,enc_current,enc_origin,blind_age,max_blind;
 real wf,voltage,friction,u_previous;
 typedef real vector[4];
 vector x,a,b,c,d,temp;
 real origin,err,rad=5729.577951308232,pi=3.141592653589793;
 real m=0.140,l=0.0675,r=0.156,jcom=0.000227745;
 real j1,j2,u;
 integer n,i,captures,stable,first_capture,recovered,first_catch,fd,waits,drop_seen;
 function automatic vector rhs(input vector v,input real volts);
  vector z;real coupling,den,p1,p2,a11;
  begin
   a11=j1+(full_model?j2*$sin(v[2])*$sin(v[2]):0);
   coupling=-m*r*l*$cos(v[2]);den=a11*j2-coupling*coupling;
   p1=0.1797/4.286*(volts-0.2087*v[1])-m*r*l*v[3]*v[3]*$sin(v[2]);
   p2=m*9.8*l*$sin(v[2]);
   if(full_model)begin p1-=j2*$sin(2*v[2])*v[1]*v[3];p2+=0.5*j2*$sin(2*v[2])*v[1]*v[1];end
   z[0]=v[1];z[1]=(j2*p1-coupling*p2)/den;z[2]=v[3];z[3]=(a11*p2-coupling*p1)/den;return z;
  end
 endfunction
 task cycles(input integer count);repeat(count)@(negedge clk);endtask
 task plant_step;begin
  u=u_previous;u_previous=$itor(duty)*voltage/1000.0;
  if(u>friction*voltage/1000.0)u-=friction*voltage/1000.0;
  else if(u< -friction*voltage/1000.0)u+=friction*voltage/1000.0;
  else u=0;
  a=rhs(x,u);for(i=0;i<4;i++)temp[i]=x[i]+0.0005*a[i];
  b=rhs(temp,u);for(i=0;i<4;i++)temp[i]=x[i]+0.0005*b[i];
  c=rhs(temp,u);for(i=0;i<4;i++)temp[i]=x[i]+0.001*c[i];
  d=rhs(temp,u);for(i=0;i<4;i++)x[i]=x[i]+0.001*(a[i]+2*b[i]+2*c[i]+d[i])/6;
 end endtask
 task run_case(input real initial_deg,input real supply,input real deadband,input integer success_expected);begin
  rst_n=0;cycles(4);rst_n=1;cycles(4);angle=$rtoi(initial_deg*100);velocity=0;arm_velocity=0;
  x[0]=0;x[1]=0;x[2]=-initial_deg*pi/180;x[3]=0;origin=0;
  fd=$fopen(full_model?(initial_deg>0?"sim/build/sampled_full_positive.csv":"sim/build/sampled_full_negative.csv"):!success_expected?"sim/build/sampled_stalled.csv":supply<11?"sim/build/sampled_low_voltage.csv":(initial_deg>0?(deadband>0?"sim/build/sampled_positive_friction.csv":"sim/build/sampled_positive.csv"):"sim/build/sampled_negative.csv"),"w");
  $fwrite(fd,"ms,angle_cdeg,rod_cdeg_s,arm_cdeg_s,duty_pm,phase,warnings,arm_relative_cdeg\n");
  first_catch=-1;waits=0;drop_seen=0;adc_acc=0;z_previous=$rtoi(initial_deg*100);enc_previous=0;enc_origin=0;wf=0;
  u_previous=0;voltage=supply;friction=deadband;blind_age=0;max_blind=0;
  position_error=0;cycles(4);start=1;cycles(1);start=0;captures=0;stable=0;first_capture=-1;recovered=-1;
  for(n=0;n<30000;n++)begin
   if(n==15000 && success_expected)begin x[2]=-40*pi/180;x[3]=-3;end
   err=-x[2]*rad;while(err>18000)err=err-36000;while(err< -18000)err=err+36000;
   // Quantization equivalent to the 345deg ADC span / 26400 codes.
   obs_angle=z_previous;z_previous=$rtoi($floor(err*26400.0/34500.0+0.5)*34500.0/26400.0);
   adc_acc+=860;obs_fresh=adc_acc>=1000;if(obs_fresh)adc_acc-=1000;
   // The supplied sensor's target is near raw +90deg; gap is raw +/-172.5deg.
   if((err>8250 && err<9750))begin obs_fresh=0;blind_age++;end else blind_age=0;
   if(blind_age>max_blind)max_blind=blind_age;
   obs_sample=1;cycles(1);obs_sample=0;cycles(80);
   angle=obs_position;velocity=obs_velocity;
   enc_current=$rtoi($floor(x[0]/(2*pi)*1040+0.5));
   enc_delta=enc_current-enc_previous;enc_sample=1;cycles(1);enc_sample=0;cycles(8);
   if(cfg[`P_EFILT*32+:2]==0)begin
    wf=wf+((enc_current-enc_previous)*36000000.0/1040.0-wf)/(2.0**cfg[`P_VSHIFT*32+:3]);arm_velocity=$rtoi(wf);
   end else arm_velocity=$rtoi($itor(enc_velocity_q8)*140625.0/1040.0);
   enc_previous=enc_current;
   if(!position_reference_enable)enc_origin=enc_current;
   position_error=(enc_origin-enc_current)*36000/1040;applied_feedback=duty;
   tick=1;sample_valid=1;cycles(1);tick=0;sample_valid=0;cycles(200);
   if(n<2500 || (n>=14990 && n<17500))$fwrite(fd,"%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d\n",n,angle,velocity,arm_velocity,duty,phase,warnings,-position_error);
   if(phase==4 && first_catch<0)first_catch=n;
   if(phase==1 && n<15000)waits++;
   if(phase==3 && first_capture<0)first_capture=n;
   if(n>15000 && phase!=3)drop_seen=1;
   if(drop_seen && phase==3 && recovered<0)recovered=n;
   if(n>25000 && phase==3 && angle<500 && angle> -500)stable++;
   plant_step;
  end
  if(success_expected && (max_blind>40 || waits!=0 || first_capture<0 || first_capture>10000 || recovered<0 || recovered>25000 || stable<4500))
   $fatal(1,"nonlinear RTL feedback initial=%f capture=%d recovery=%d stable=%d phase=%d",initial_deg,first_capture,recovered,stable,phase);
  if(success_expected && supply>=12 && (first_capture>1000 || recovered-15000>1000))
   $fatal(1,"nominal 12V fast-start objective exceeded 1second");
  if(!success_expected && (first_capture!=-1 || running || motor_enable || duty!=0 || !warnings[19]))
   $fatal(1,"low voltage must end failed timed swing without further drive");
  $fclose(fd);$display("FIRST CATCH %d wait_steps %d",first_catch,waits);$display("SAMPLED voltage %f deadband_pm %f max_blind_ms %d",voltage,friction,max_blind);
  $display("RTL PLANT full=%0d initial=%f capture_ms=%d recovery_ms=%d stable_tail_ms=%d",full_model,initial_deg,first_capture,recovered-15000,stable);
 end endtask
 initial begin
  // Values are copied from the inherited model, not fitted to this RTL test.
  jcom=m*(l*l+0.018*0.018)/3;j1=jcom+m*l*l+m*r*r;j2=jcom+m*l*l;
  for(i=0;i<64;i++)cfg[i*32+:32]=cfg_default(i);
  // Original-model reference fixture only; this is NOT the user-tuned release profile.
  cfg[`P_KA*32+:32]=32167;
  cfg[`P_LKP*32+:32]=3002;
  cfg[`P_UPTRIM*32+:32]=-110;
  cfg[`P_ECOEF*32+:32]=150000;
  cfg[`P_ABBETA*32+:32]=32;
  cfg[`P_EBSHIFT*32+:32]=6;

  // Original reference profile: AUTO=1 allows recovery even with RETRIES=0.
  run_case(180.0,12.0,0.0,1);run_case(-175.0,12.0,30.0,1);run_case(180.0,12.0,30.0,1);
  // Low supply stresses the fast-start objective without assuming success <1s.
  run_case(180.0,10.0,30.0,1);
  // Deliberately insufficient torque: verify the finite SWMS budget stops it.
  cfg[`P_MAXPWM*32+:32]=10;cfg[`P_SWPWM*32+:32]=10;cfg[`P_KICK*32+:32]=0;cfg[`P_SWGAIN*32+:32]=10;
  run_case(180.0,10.0,30.0,0);
  for(i=0;i<64;i++)cfg[i*32+:32]=cfg_default(i);
  // Original-model reference fixture only; this is NOT the user-tuned release profile.
  cfg[`P_KA*32+:32]=32167;
  cfg[`P_LKP*32+:32]=3002;
  cfg[`P_UPTRIM*32+:32]=-110;
  cfg[`P_ECOEF*32+:32]=150000;
  cfg[`P_ABBETA*32+:32]=32;
  cfg[`P_EBSHIFT*32+:32]=6;

  full_model=1;run_case(180.0,12.0,30.0,1);run_case(-175.0,12.0,30.0,1);
  $display("PASS tb_l20_sampled (actual fixed-point RTL, nominal nonlinear swing/capture, 15s drop, recapture and stable tail)");$finish;
 end
endmodule
