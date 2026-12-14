`timescale 1ns/1ps
module tb_ads1115;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,enable=1,nack=0;
 tri1 scl,sda;wire addr,alrt;reg[15:0]sample=16'h3390;
 wire[15:0]raw;wire valid,bus_fault;wire[31:0]sample_count,error_count,alert_count;
 ads1115_a0 #(.GPIO_SETTLE_MS(1)) dut(.*);
 ads1115_model adc(scl,sda,rst_n,enable,nack,sample,alrt);
 time previous_fall=0;always @(negedge scl)previous_fall=$time;
 time previous_rise=0;integer valid_seen=0,old_count,old_alert,old_errors;
 always @(posedge scl)begin
  if(previous_fall!=0 && $time-previous_fall<1300)$fatal(1,"I2C tLOW below Fast-mode 1.3us");
  if(previous_rise!=0 && $time-previous_rise<2500)$fatal(1,"I2C exceeds 400kHz");
  previous_rise=$time;
 end
 always @(posedge clk)if(valid)begin
  valid_seen++;if(raw!==sample)$fatal(1,"16-bit read got %h expected %h",raw,sample);
  if(sample_count>adc.conversions)$fatal(1,"duplicate sample publication");
 end
 task wait_samples(input integer n);begin wait(sample_count>=n);@(negedge clk);end endtask
 initial begin
  #100;rst_n=1;wait_samples(2);if(addr!==0 || bus_fault)$fatal(1,"ADDR or fault");
  @(negedge alrt);#150000;sample=0;wait_samples(4);
  @(negedge alrt);#150000;sample=26400;wait_samples(6);
  @(negedge alrt);#150000;sample=16'hffff;wait_samples(8);
  @(negedge alrt);#150000;sample=13201;wait_samples(10);
  @(posedge alrt);#150000;enable=0;#2000000;old_count=sample_count;old_alert=alert_count;
  #5000000;if(sample_count!=old_count || alert_count!=old_alert)$fatal(1,"ALRT missing: fake sample");
  enable=1;wait_samples(old_count+3);
  old_count=sample_count;old_errors=error_count;nack=1;wait(bus_fault);#100000;
  if(sample_count!=old_count || error_count<=old_errors)$fatal(1,"NACK published data");
  nack=0;wait_samples(old_count+3);if(bus_fault || adc.configs<2)$fatal(1,"reinitialize after NACK");
  old_count=sample_count;#50000000;
  if(sample_count-old_count<42 || sample_count-old_count>44)$fatal(1,"not nominal 860SPS: %d",sample_count-old_count);
  if(sample_count!=valid_seen)$fatal(1,"valid/count mismatch");
  $display("PASS tb_ads1115 (C2E0, thresholds, 16bits, ACK/NACK, 860SPS, RDY uniqueness, fault/recovery)");$finish;
 end
 initial begin #120000000;$fatal(1,"ADS timeout");end
endmodule
