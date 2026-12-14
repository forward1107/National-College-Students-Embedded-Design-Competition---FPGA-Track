`timescale 1ns/1ps
`include "rotary_defs.vh"
module tb_l20_async;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,tick=0,cfg_changed=0,enable=1,nack=0;
 reg[`CFG_BITS-1:0]cfg;
 `include "rotary_parameters.vh"
 reg[15:0]sample=13200;tri1 adc_scl,adc_sda;wire adc_addr,adc_alrt;
 wire[287:0]sensor_diagnostic;wire measurement_new,prediction_only,data_valid,sample_accepted;
 wire[31:0]sequence_number;wire[15:0]adc_raw;wire signed[31:0]alpha,alpha_velocity,arm_velocity,raw_angle,encoder_position,encoder_delta;
 wire[7:0]faults;wire ready,gap;integer counter=0,measured=0,predicted=0,accepted=0;
 ph_sensor dut(.allow_blind(1'b0),.swing_active(1'b0),.enc_a(1'b0),.enc_b(1'b0),.*);
 ads1115_model adc(adc_scl,adc_sda,rst_n,enable,nack,sample,adc_alrt);
 always @(negedge clk)if(rst_n)begin tick=counter==49999;counter=tick?0:counter+1;end
 always @(posedge clk)if(sample_accepted)begin
  accepted++;if(measurement_new)measured++;else predicted++;
  if(prediction_only===measurement_new)$fatal(1,"fresh/prediction marker");
 end
 integer m0,p0,a0;reg signed[31:0]old_angle;
 initial begin
  for(integer i=0;i<64;i++)cfg[i*32+:32]=cfg_default(i);
  #100;rst_n=1;wait(ready);#5000000;m0=measured;p0=predicted;a0=accepted;
  #50000000;
  if(accepted-a0!=50 || measured-m0<42 || measured-m0>44 || predicted-p0<6 || predicted-p0>8)
   $fatal(1,"1kHz vs 860Hz counters measured=%d predicted=%d total=%d",measured-m0,predicted-p0,accepted-a0);
  old_angle=raw_angle;sample=13201;#5000000;
  if(adc_raw!=13201 || raw_angle-old_angle<1 || raw_angle-old_angle>2)$fatal(1,"16-bit adjacent ADC codes lost");
  enable=0;#10000000;if(!faults[0] || ready)$fatal(1,"stale ADC must fault");
  a0=accepted;#3000000;if(accepted!=a0)$fatal(1,"stale correction");
  enable=1;wait(ready);#3000000;if(faults || measured<=m0)$fatal(1,"4-fresh-sample recovery");
  sample=16'hffff;#5000000;if(!faults[1])$fatal(1,"negative single-ended ADC code not rejected");
  sample=13200;wait(ready);#2000000;
  $display("PASS tb_l20_async (1kHz control, 860Hz unique samples, prediction, adjacent-code precision, stale/rail recovery)");$finish;
 end
 initial begin #130000000;$fatal(1,"async sensor timeout");end
endmodule
