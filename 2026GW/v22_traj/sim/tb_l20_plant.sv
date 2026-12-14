`timescale 1ns/1ps
`include "rotary_defs.vh"
// Actual RTL feedback around V16's nominal simplified nonlinear Furuta plant.
// Ideal sensors, 12V supply; does not model ADC blind arc, wiring or friction.
module tb_l20_plant;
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
 typedef real vector[4];
 vector x,a,b,c,d,temp;
 real origin,err,rad=5729.577951308232,pi=3.141592653589793;
 real m=0.140,l=0.0675,r=0.156,jcom=0.000227745;
 real j1,j2,u;
 integer n,i,captures,stable,first_capture,recovered,first_catch,fd,waits,drop_seen,tail_position_max;
 function automatic vector rhs(input vector v,input real volts);
  vector z;real coupling,den,p1,p2;
  begin
   coupling=-m*r*l*$cos(v[2]);den=j1*j2-coupling*coupling;
   p1=0.1797/4.286*(volts-0.2087*v[1])-m*r*l*v[3]*v[3]*$sin(v[2]);
   p2=m*9.8*l*$sin(v[2]);
   z[0]=v[1];z[1]=(j2*p1-coupling*p2)/den;z[2]=v[3];z[3]=(j1*p2-coupling*p1)/den;return z;
  end
 endfunction
 task cycles(input integer count);repeat(count)@(negedge clk);endtask
 task plant_step;begin
  u=$itor(duty)*0.012;
  a=rhs(x,u);for(i=0;i<4;i++)temp[i]=x[i]+0.0005*a[i];
  b=rhs(temp,u);for(i=0;i<4;i++)temp[i]=x[i]+0.0005*b[i];
  c=rhs(temp,u);for(i=0;i<4;i++)temp[i]=x[i]+0.001*c[i];
  d=rhs(temp,u);for(i=0;i<4;i++)x[i]=x[i]+0.001*(a[i]+2*b[i]+2*c[i]+d[i])/6;
 end endtask
 task run_case(input real initial_deg);begin
  rst_n=0;cycles(4);rst_n=1;cycles(4);angle=$rtoi(initial_deg*100);velocity=0;arm_velocity=0;
  x[0]=0;x[1]=0;x[2]=-initial_deg*pi/180;x[3]=0;origin=0;
  fd=$fopen(initial_deg>0?"sim/build/plant_positive.csv":"sim/build/plant_negative.csv","w");
  $fwrite(fd,"ms,angle_cdeg,rod_cdeg_s,arm_cdeg_s,duty_pm,phase,warnings,arm_relative_cdeg\n");
  first_catch=-1;waits=0;drop_seen=0;tail_position_max=0;position_error=0;cycles(4);start=1;cycles(1);start=0;captures=0;stable=0;first_capture=-1;recovered=-1;
  for(n=0;n<30000;n++)begin
   if(n==15000)begin x[2]=-40*pi/180;x[3]=-3;end
   err=-x[2]*rad;while(err>18000)err=err-36000;while(err< -18000)err=err+36000;
   angle=$rtoi(err);velocity=$rtoi(-x[3]*rad);arm_velocity=$rtoi(x[1]*rad);
   if(!position_reference_enable)origin=x[0];
   position_error=$rtoi((origin-x[0])*rad);applied_feedback=duty;
   tick=1;sample_valid=1;cycles(1);tick=0;sample_valid=0;cycles(200);
   if(n<2500 || (n>=14990 && n<17500) || n>25000)$fwrite(fd,"%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d\n",n,angle,velocity,arm_velocity,duty,phase,warnings,-position_error);
   if(phase==4 && first_catch<0)first_catch=n;
   if(phase==1 && n<15000)waits++;
   if(phase==3 && first_capture<0)first_capture=n;
   if(n>15000 && phase!=3)drop_seen=1;
   if(drop_seen && phase==3 && recovered<0)recovered=n;
   if(n>25000 && phase==3 && angle<500 && angle> -500)stable++;
   if(n>25000 && (position_error<0?-position_error:position_error)>tail_position_max)
    tail_position_max=position_error<0?-position_error:position_error;
   plant_step;
  end
  if(waits!=0 || first_capture<0 || first_capture>10000 || recovered<0 || recovered>25000 || stable<4500 || tail_position_max>200)
   $fatal(1,"nonlinear RTL feedback initial=%f capture=%d recovery=%d stable=%d phase=%d",initial_deg,first_capture,recovered,stable,phase);
  $fclose(fd);$display("FIRST CATCH %d wait_steps %d",first_catch,waits);
  $display("RTL PLANT initial=%f capture_ms=%d recovery_ms=%d stable_tail_ms=%d",initial_deg,first_capture,recovered-15000,stable);
  $display("RTL PLANT POSITION initial=%f tail_max_error_cdeg=%0d",initial_deg,tail_position_max);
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

  // Original reference defaults; retained as an implementation regression.
  run_case(180.0);run_case(-175.0);
  $display("PASS tb_l20_plant (actual fixed-point RTL, nominal nonlinear swing/capture, 15s drop, recapture and stable tail)");$finish;
 end
endmodule
