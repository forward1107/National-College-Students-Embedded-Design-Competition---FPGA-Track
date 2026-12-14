`timescale 1ns/1ps
module tb_l20_predict;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,clear=0,sample_valid=0,measurement_fresh=1;
 reg signed[31:0]angle_cdeg=0;reg[31:0]elapsed_ms=1;
 wire signed[31:0]velocity_cdeg_s,measurement_cdeg;wire result_valid;
 ph_alpha_beta #(.ASYNC_ADC(1)) dut(.robust_enable(1'b1),.alpha_q10(32'd248),.beta_q10(32'd34),.gate_cdeg(32'd500),.*);
 task frame;begin @(negedge clk);sample_valid=1;@(negedge clk);sample_valid=0;wait(result_valid);@(negedge clk);end endtask
 integer p,v,delta;
 initial begin
  #100;rst_n=1;frame;angle_cdeg=100;frame;p=measurement_cdeg;v=velocity_cdeg_s;
  if(v<=0)$fatal(1,"test requires moving CV state");
  measurement_fresh=0;angle_cdeg=-17000;elapsed_ms=3;frame;
  delta=measurement_cdeg-p;
  if(velocity_cdeg_s!=v || delta<v*3/1000-1 || delta>v*3/1000+1)$fatal(1,"3ms prediction injected stale measurement");
  p=measurement_cdeg;elapsed_ms=1;angle_cdeg=17000;frame;
  delta=measurement_cdeg-p;
  if(velocity_cdeg_s!=v || delta<v/1000-1 || delta>v/1000+1)$fatal(1,"1ms prediction changed velocity");
  $display("PASS tb_l20_predict (CV extrapolation uses elapsed time, ignores held measurement, preserves velocity)");$finish;
 end
 initial begin #100000;$fatal(1,"prediction timeout");end
endmodule
