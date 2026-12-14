`timescale 1ns/1ps
`include "rotary_defs.vh"
// A distant retained arm anchor must enter gradually after CATCH, not step.
module tb_l20_capture;
 reg clk=0;always #10 clk=~clk;
 reg rst_n=0,start=0,stop=0,catching=1,cycle_mode=0,mode_write=0,ready=1,fresh=1,pid_changed=0,clear_warnings=0;
 reg[2:0]mode_value=1;reg[`CFG_BITS-1:0]cfg;`include "rotary_parameters.vh"
 reg sample_valid=0,drive_negative=0,energy_overrun=0;
 reg signed[31:0]initial_duty=0,applied_feedback=0,angle=0,velocity=0,arm_velocity=0,position_error=-10000,deficit=0,start_error=0,start_velocity=0;
 wire running,motor_enable,saturated,observe_speed_active,position_reference_enable,lqr_position_limited;
 wire[2:0]selected,phase;wire signed[31:0]duty,observe_speed_ref,observe_offset,observe_inner,observe_integral,observe_position_term;
 wire[31:0]warnings;wire[7:0]start_denied;
 wire signed[31:0] ref_velocity=32'sd0;
 ph_lqr_balance dut(.*);
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task step;begin sample_valid=1;cycles(1);sample_valid=0;cycles(210);end endtask
 integer i,last;
 initial begin
  for(i=0;i<64;i++)cfg[i*32+:32]=cfg_default(i);
  cfg[`P_KT*32+:32]=0;cfg[`P_POSR*32+:32]=2;
  cfg[`P_CKP*32+:32]=28000;cfg[`P_CKD*32+:32]=2700;cfg[`P_LKP*32+:32]=2050; // Fixed authority-ramp fixture, separate from release tuning.
  cycles(4);rst_n=1;cycles(5);start=1;cycles(1);start=0;cycles(5);
  angle=100;velocity=1000;step;if(duty!=53)$fatal(1,"catch must use independent CKP/CKD");
  angle=-100;velocity=-1000;step;step;if(duty!=-53)$fatal(1,"negative catch feedback sign");
  angle=0;velocity=0;
  repeat(5)step;if(duty || observe_position_term)$fatal(1,"catch leaked local arm position");
  catching=0;last=0;
  repeat(80)begin
   step;if(duty<last || duty-last>2 || observe_position_term!=duty)$fatal(1,"position authority step at catch/balance");
   last=duty;
  end
  if(!lqr_position_limited || duty!=160)$fatal(1,"position ramp evidence");
  repeat(100)step;
  if(lqr_position_limited || duty!=200)$fatal(1,"full LQR position feedback never restored");
  // A second catch clears the admission cap; changing POSR remains effective.
  catching=1;repeat(5)step;position_error=10000;cfg[`P_POSR*32+:32]=1;catching=0;
  step;if(duty!=-1 || observe_position_term!=-1)$fatal(1,"negative position ramp / live POSR");
  stop=1;#1;if(motor_enable)$fatal(1,"stop must override position ramp");cycles(1);
  if(duty || running)$fatal(1,"stop latch");
  $display("PASS tb_l20_capture (distant local anchor, no catch position, 2permille/ms admission, full position restoration, negative/live ramp, stop)");$finish;
 end
endmodule
