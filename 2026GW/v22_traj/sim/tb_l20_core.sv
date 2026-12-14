`timescale 1ns/1ps
`include "rotary_defs.vh"
module tb_l20_core;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,start=0,stop=0,cycle_mode=0,mode_write=0,ready=1,fresh=1,pid_changed=0,clear_warnings=0;
 reg[2:0]mode_value=1;reg[`CFG_BITS-1:0]cfg;`include "rotary_parameters.vh"
 reg sample_valid=0,drive_negative=0,energy_overrun=0;
 reg signed[31:0]applied_feedback=0,angle=0,velocity=0,arm_velocity=0,position_error=0,deficit=0,start_error=0,start_velocity=0;
 wire running,motor_enable,saturated,observe_speed_active;wire[2:0]selected,phase;
 wire signed[31:0]duty,observe_speed_ref,observe_offset,observe_inner,observe_integral,observe_position_term;
 wire[31:0]warnings;wire[7:0]start_denied;wire position_reference_enable,lqr_position_limited;
 wire signed[31:0] ref_velocity=32'sd0;
 ph_lqr_balance dut(.catching(1'b0),.initial_duty(32'sd0),.ref_velocity(ref_velocity),.*);
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task frame;begin sample_valid=1;cycles(1);sample_valid=0;cycles(200);end endtask
 task expectd(input integer v);if(duty!==v)$fatal(1,"duty actual=%d expected=%d state=%d",duty,v,dut.state);endtask
 integer i;
 initial begin
  for(i=0;i<64;i++)cfg[i*32+:32]=cfg_default(i);
  cfg[`P_KT*32+:32]=0;cfg[`P_MAXPWM*32+:32]=350;cfg[`P_LPWM*32+:32]=350;cfg[`P_KA*32+:32]=35000;cfg[`P_KD*32+:32]=1600;cfg[`P_KV*32+:32]=1750;cfg[`P_LKP*32+:32]=1459;cfg[`P_KI*32+:32]=0;cfg[`P_DC*32+:32]=0;cfg[`P_SLEW*32+:32]=800;
  cfg[`P_POSR*32+:32]=20; // Full authority for arithmetic unit fixtures.
  cycles(4);rst_n=1;cycles(5);if(running||duty||motor_enable)$fatal(1,"auto-start");
  start=1;cycles(1);start=0;cycles(4);if(!running||phase!=3||selected!=1)$fatal(1,"physical launch");
  angle=100;frame;expectd(34);angle=-100;frame;expectd(-34);
  angle=0;velocity=1000;frame;expectd(15);velocity=-1000;frame;expectd(-15);
  velocity=0;arm_velocity=1000;frame;expectd(17);arm_velocity=0;
  position_error=-1000;frame;expectd(14);if(observe_position_term!=14)$fatal(1,"position diagnostics");
  position_error=1000;frame;expectd(-14);
  position_error=0;angle=100;velocity=1000;arm_velocity=1000;frame;expectd(66);
  cfg[`P_KT*32+:32]=10;frame;expectd(76);
  // Soft deadzone compensation must remain odd and active below 5% output.
  angle=10;velocity=0;arm_velocity=0;position_error=0;frame;expectd(3);
  angle=-10;frame;expectd(-3);angle=20;frame;expectd(7);angle=-20;frame;expectd(-7);
  angle=0;frame;expectd(0);if(observe_integral!=0)$fatal(1,"pure LQR accumulated integral");
  cfg[`P_KT*32+:32]=0;angle=0;velocity=0;arm_velocity=0;position_error=0;repeat(3)frame;
  position_error=-200000;frame;
  expectd(350);if(!lqr_position_limited)$fatal(1,"position limit");
  position_error=0;angle=18000;frame;expectd(350);if(!saturated)$fatal(1,"total clamp");
  angle=0;frame;expectd(0);cfg[`P_SLEW*32+:32]=10;angle=1000;frame;expectd(10);frame;expectd(20);
  fresh=0;cycles(1000);expectd(20);if(!running)$fatal(1,"fault stole motor authority");
  stop=1;cycles(1);stop=0;cycles(5);expectd(0);if(running||motor_enable)$fatal(1,"D11 stop");
  $display("PASS tb_l20_core (four-state signs, units, full position, clamp, slew, D11 authority)");$finish;
 end
endmodule
