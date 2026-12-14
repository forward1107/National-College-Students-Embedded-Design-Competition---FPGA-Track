`timescale 1ns/1ps
module tb_l20_mul;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,start=0;reg signed[17:0]a=0,b=0;
 wire signed[35:0]product;wire done,busy;reg signed[35:0]expected;integer i;
 ph_swing_mul dut(.*);
 task check(input integer x,y);begin
  @(negedge clk);a=x;b=y;expected=$signed(a)*$signed(b);start=1;
  @(negedge clk);start=0;repeat(20)@(negedge clk);
  if(busy || product!==expected)$fatal(1,"serial multiplier %d * %d got %d expected %d",a,b,product,expected);
 end endtask
 initial begin
  repeat(4)@(negedge clk);rst_n=1;
  check(-131072,-131072);check(-131072,131071);check(131071,131071);check(-65536,600);check(-120000,4096);check(40000,40000);
  for(i=0;i<100;i++)check($random,$random);
  $display("PASS tb_l20_mul (signed boundaries, square, damping, random bit-exact products)");$finish;
 end
endmodule
