`timescale 1ns/1ps
`include "rotary_defs.vh"
module tb_l20_blind;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,tick=0,cfg_changed=0,allow_blind=1,swing_active=1,enable=1,nack=0;
 reg[`CFG_BITS-1:0]cfg;`include "rotary_parameters.vh"
 reg[15:0]sample=24000;tri1 adc_scl,adc_sda;wire adc_addr,adc_alrt;
 wire[287:0]sensor_diagnostic;wire measurement_new,prediction_only,data_valid,sample_accepted;
 wire[31:0]sequence_number;wire[15:0]adc_raw;wire signed[31:0]alpha,alpha_velocity,arm_velocity,raw_angle,encoder_position,encoder_delta;
 wire[7:0]faults;wire ready,gap;integer counter=0,n,blind_accepted=0,checked=0;
 reg checking=0;
 ph_sensor dut(.enc_a(1'b0),.enc_b(1'b0),.*);
 ads1115_model adc(adc_scl,adc_sda,rst_n,enable,nack,sample,adc_alrt);
 always @(negedge clk)if(rst_n)begin tick=counter==49999;counter=tick?0:counter+1;end else counter=0;
 always @(posedge clk)if(checking && data_valid)begin
  checked++;
  if(!sample_accepted || faults || !ready)$fatal(1,"expected rail prediction rejected raw=%d angle=%d v=%d blind=%d faults=%h",adc_raw,alpha,alpha_velocity,dut.blind_ms,faults);
  if(gap && prediction_only && !measurement_new)blind_accepted++;
 end
 task ms;repeat(50000)@(negedge clk);endtask
 task reset_sensor;begin rst_n=0;repeat(4)@(negedge clk);rst_n=1;wait(ready);repeat(10)ms;end endtask
 task approach;begin
  sample=24000;reset_sensor;
  for(n=24000;n<=26320;n+=40)begin sample=n;ms;end
  if(alpha_velocity<40000)$fatal(1,"external ramp did not establish outward motion");
 end endtask
 initial begin
  for(n=0;n<64;n++)cfg[n*32+:32]=cfg_default(n);
  approach;checking=1;sample=0;repeat(27)ms;
  // Nominal 15deg blind arc at approximately 523deg/s, circular rejoin.
  sample=120;ms;sample=160;ms;sample=200;ms;sample=240;ms;checking=0;
  if(blind_accepted<20 || checked<25 || !ready)$fatal(1,"rail traversal coverage");
  if(alpha_velocity<10000)$fatal(1,"blind traversal reset rod velocity");
  // Above 1000deg/s, conversion intervals span 1/2 control ticks.
  // A fresh-conversion step must use raw age, not the last prediction tick.
  sample=14000;reset_sensor;checking=1;
  for(n=14000;n<=22000;n+=1000)begin sample=n;ms;end
  repeat(3)ms;checking=0;
  if(alpha_velocity<60000 || !ready)$fatal(1,"high-speed real conversion sequence rejected");
  // A long rail must trip within BLINDMS even with valid I2C conversions.
  approach;sample=0;repeat(50)ms;if(ready||!faults[1])$fatal(1,"long rail did not stop");
  // CATCH/BALANCE (allow_blind=0) never accept rail prediction.
  approach;allow_blind=0;sample=0;repeat(5)ms;if(ready||!faults[1])$fatal(1,"non-swing rail masked");
  allow_blind=1;sample=13200;reset_sensor;sample=0;repeat(5)ms;
  if(ready||!faults[1])$fatal(1,"arbitrary or low-speed rail masked");
  approach;sample=0;repeat(4)ms;nack=1;repeat(5)ms;
  if(ready||!faults[3])$fatal(1,"I2C fault masked by rail prediction");
  $display("PASS tb_l20_blind (external I2C ramp, bounded prediction/rejoin, preserved velocity, long/non-swing/arbitrary/I2C vetoes)");$finish;
 end
 initial begin #700000000;$fatal(1,"blind test timeout");end
endmodule
