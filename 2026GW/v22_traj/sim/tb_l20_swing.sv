`timescale 1ns/1ps
`include "rotary_defs.vh"
module tb_l20_swing;
 reg clk=0;always #10 clk=~clk;
 reg rst_n=0,enable=0,sample_valid=0,kick_active=0,kick_negative=0;
 reg[`CFG_BITS-1:0]cfg;`include "rotary_parameters.vh"
 reg signed[31:0]angle=18000,velocity=0,arm_velocity=0,position_error=0;
 wire signed[31:0]duty;wire[31:0]energy_percent;wire result_valid,overrun,saturated;
 ph_swing dut(.*);
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task step;begin sample_valid=1;cycles(1);sample_valid=0;cycles(250);if(dut.state!=0)$fatal(1,"swing deadline");end endtask
 integer i;reg signed[31:0]old;
 initial begin
  for(i=0;i<64;i++)cfg[i*32+:32]=cfg_default(i);
  cfg[`P_KICK*32+:32]=200;cfg[`P_SWGAIN*32+:32]=350;cfg[`P_SWPWM*32+:32]=350;cfg[`P_MAXPWM*32+:32]=350;cfg[`P_SLEW*32+:32]=400;cfg[`P_SWDAMP*32+:32]=0;cfg[`P_ECOEF*32+:32]=26700;
  cycles(4);rst_n=1;enable=1;kick_active=1;step;
  if(duty!=200 || energy_percent!=0)$fatal(1,"hanging kick/energy %d %d",duty,energy_percent);
  kick_negative=1;step;if(duty!=-200)$fatal(1,"opposite retry kick");
  kick_active=0;velocity=10000;step;if(duty<=0 || energy_percent>1)$fatal(1,"down energy pumping sign: duty=%d E=%d",duty,energy_percent);
  velocity=-10000;step;if(duty>=0)$fatal(1,"reverse down pumping sign");
  angle=0;velocity=10000;step;if(duty<=0)$fatal(1,"excess energy must brake at top");
  velocity=0;step;if(duty!=0 || energy_percent!=100)$fatal(1,"upright energy target");
  angle=18000;velocity=160000;step;if(duty>=0 || energy_percent<=100)$fatal(1,"overspeed must remove energy");
  velocity=10000;cfg[`P_SWPWM*32+:32]=50;step;if(duty>50 || duty<0)$fatal(1,"live swing PWM cap");
  cfg[`P_MAXPWM*32+:32]=30;step;if(duty>30)$fatal(1,"global cap must dominate");
  cfg[`P_MAXPWM*32+:32]=350;cfg[`P_SWPWM*32+:32]=350;cfg[`P_SWGAIN*32+:32]=50;step;
  if(duty<45 || duty>50)$fatal(1,"live energy gain");
  cfg[`P_TARGET*32+:32]=80;angle=0;velocity=0;step;if(duty<=0)$fatal(1,"live energy target");
  cfg[`P_SWDAMP*32+:32]=1024;arm_velocity=1000;step;if(duty<0 || duty>1)$fatal(1,"arm damping");
  angle=18000;velocity=10000;arm_velocity=0;cfg[`P_SLEW*32+:32]=10;old=duty;step;
  if(duty-old>10 || old-duty>10)$fatal(1,"swing slew");
  // Mid-step writes cannot partially alter a captured command.
  enable=0;cycles(3);enable=1;cfg[`P_TARGET*32+:32]=100;cfg[`P_KICK*32+:32]=200;cfg[`P_SWGAIN*32+:32]=350;cfg[`P_SWPWM*32+:32]=350;cfg[`P_MAXPWM*32+:32]=350;cfg[`P_SLEW*32+:32]=400;cfg[`P_SWGAIN*32+:32]=50;
  sample_valid=1;cycles(1);sample_valid=0;cfg[`P_SWGAIN*32+:32]=350;cycles(250);
  if(duty<45 || duty>50)$fatal(1,"parameter snapshot violated");step;if(duty<250)$fatal(1,"next sample live gain");
  sample_valid=1;cycles(1);sample_valid=0;cycles(4);enable=0;cycles(1);
  if(duty!=0)$fatal(1,"abort must zero pending swing output");
  if(overrun)$fatal(1,"unexpected energy overrun");
  // With exactly upright target energy, only the local arm restoring term acts.
  enable=1;angle=0;velocity=0;arm_velocity=0;cfg[`P_TARGET*32+:32]=100;
  cfg[`P_SWPOS*32+:32]=1024;cfg[`P_SWLIM*32+:32]=100;cfg[`P_SLEW*32+:32]=400;
  position_error=1000;step;if(duty!=10)$fatal(1,"swing local restoring sign duty=%d E=%d candidate=%d posgain=%d quotient=%d",duty,energy_percent,dut.candidate,dut.position_gain,dut.quotient);
  position_error=-1000;step;if(duty!=-10)$fatal(1,"negative swing local restoring sign");
  position_error=200000;step;if(duty!=100)$fatal(1,"swing local correction cap");
  $display("PASS tb_l20_swing (energy signs, excess energy braking, kick, live gain/target/caps, slew, snapshots, abort)");$finish;
 end
endmodule
