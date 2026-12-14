`timescale 1ns/1ps
module tb_l20_encoder_filter;
 reg clk=0;always #10 clk=~clk;
 reg rst_n=0,clear=0,sample_valid=0;
 reg signed[31:0]delta_count=0;
 reg[1:0]mode=1;reg[2:0]alpha_shift=3;reg[3:0]beta_shift=5;
 wire signed[31:0]velocity_counts_q8;wire result_valid;
 ph_encoder_velocity dut(.*);
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 integer fd,got,c,m,a,b,delta,expected,count=0;
 initial begin
  cycles(4);rst_n=1;cycles(4);
  fd=$fopen("sim/encoder_vectors.txt","r");if(!fd)$fatal(1,"missing encoder reference");
  while(!$feof(fd))begin
   got=$fscanf(fd,"%d %d %d %d %d %d\n",c,m,a,b,delta,expected);
   if(got!=6)$fatal(1,"bad encoder vector");
   clear=c;mode=m;alpha_shift=a;beta_shift=b;delta_count=delta;sample_valid=!c;
   cycles(1);clear=0;sample_valid=0;cycles(7);
   if(velocity_counts_q8!==expected)$fatal(1,"encoder vector %0d mode=%0d a/b=%0d/%0d delta=%0d actual=%0d expected=%0d",count,m,a,b,delta,velocity_counts_q8,expected);
   count++;
  end
  if(count!=18000)$fatal(1,"incomplete vectors");
  $fclose(fd);$display("PASS tb_l20_encoder_filter (18000 independent vectors, low-speed quantization, reversals, rest, bounds, hot coefficients, clear)");$finish;
 end
 initial begin #10000000;$fatal(1,"encoder test timeout");end
endmodule
