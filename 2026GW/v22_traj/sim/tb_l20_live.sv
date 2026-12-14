`timescale 1ns/1ps
`include "rotary_defs.vh"
module tb_l20_live;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,running=0,sample_tick=0;
 reg[`CFG_BITS-1:0]cfg;wire[`CFG_BITS-1:0]effective_cfg;
 `include "rotary_parameters.vh"
 ph_live_config dut(.*);
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task tick;begin sample_tick=1;cycles(1);sample_tick=0;cycles(70);end endtask
 integer i,oldkp,oldt;
 initial begin
  for(i=0;i<64;i++)cfg[i*32+:32]=cfg_default(i);
  cfg[`P_UPTRIM*32+:32]=-100; // fixed ramp-rate fixture, independent of release defaults
  cycles(4);rst_n=1;cycles(5);running=1;
  cfg[`P_KA*32+:32]=60000;cfg[`P_UPTRIM*32+:32]=-1500;
  cfg[`P_KD*32+:32]=6000;
  repeat(1900)begin
   oldkp=effective_cfg[`P_KA*32+:32];oldt=$signed(effective_cfg[`P_UPTRIM*32+:32]);tick;
   if(effective_cfg[`P_KA*32+:32]-oldkp>16)$fatal(1,"gain step");
   if(oldt-$signed(effective_cfg[`P_UPTRIM*32+:32])>1)$fatal(1,"reference step");
   if(effective_cfg[`P_DOWN*32+:32]!=cfg[`P_DOWN*32+:32])$fatal(1,"DOWN altered");
  end
  if(effective_cfg[`P_KA*32+:32]!=60000 || effective_cfg[`P_KD*32+:32]!=6000)$fatal(1,"live extrema convergence");
  if($signed(effective_cfg[`P_UPTRIM*32+:32])!=-290)$fatal(1,"trim rate %d",$signed(effective_cfg[`P_UPTRIM*32+:32]));
  cfg[`P_UPTRIM*32+:32]=1500;repeat(100)tick;
  if($signed(effective_cfg[`P_UPTRIM*32+:32])!=-280)$fatal(1,"signed reverse trim");
  running=0;cycles(3);if($signed(effective_cfg[`P_UPTRIM*32+:32])!=1500)$fatal(1,"stopped apply");
  $display("PASS tb_l20_live (all shared ramp lanes, signed extrema, reference rate, fixed DOWN)");$finish;
 end
endmodule
