`timescale 1ns/1ps
module tb_ads_i2c_fault;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,start=0,hold_clock=0;
 tri1 scl,sda;assign scl=hold_clock?1'b0:1'bz;
 wire busy,done,error;wire[15:0]rx_data;
 ads1115_i2c dut(.clk(clk),.rst_n(rst_n),.start(start),.tx_data(32'h90000000),
 .tx_length(3'd1),.rx_length(2'd0),.scl(scl),.sda(sda),.busy(busy),.done(done),.error(error),.rx_data(rx_data));
 task launch;begin @(negedge clk);start=1;@(negedge clk);start=0;end endtask
 initial begin
  #100;rst_n=1;launch;wait(done);if(!error)$fatal(1,"missing slave must NACK");
  hold_clock=1;launch;#2100000;
  if(busy || !error || sda!==1'b1)$fatal(1,"bus stuck timeout/release");
  hold_clock=0;#10000;
  fork
   begin launch;end
   begin @(negedge scl);hold_clock=1;#15000;
    if(!busy || done)$fatal(1,"stretch not respected");hold_clock=0;
   end
  join
  wait(done);if(!error || busy)$fatal(1,"stretch followed by NACK did not finish");
  $display("PASS tb_ads_i2c_fault (NACK, stretching, stuck-bus timeout and release)");$finish;
 end
 initial begin #5000000;$fatal(1,"I2C fault test timeout");end
endmodule
