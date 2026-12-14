`timescale 1ns/1ps
module tb_l20_observer;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,clear=0,sample_valid=0,robust_enable=1;
 reg signed[31:0]angle_cdeg=0;reg[31:0]elapsed_ms=1,alpha_q10=207,beta_q10=23,gate_cdeg=200;
 wire signed[31:0]velocity_cdeg_s,measurement_cdeg;wire result_valid;
 wire measurement_fresh=1'b1;ph_alpha_beta dut(.*);
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 integer f,n,p,v,count=0,t;
 initial begin cycles(4);rst_n=1;cycles(3);f=$fopen("sim/observer_vectors.txt","r");
  if(!f)$fatal(1,"oracle missing");
  while(!$feof(f))begin
   n=$fscanf(f,"%d %d %d %d %d %d %d\n",angle_cdeg,elapsed_ms,alpha_q10,beta_q10,gate_cdeg,p,v);
   if(n!=7)$fatal(1,"vector parse");sample_valid=1;cycles(1);sample_valid=0;t=0;
   while(!result_valid && t<100)begin cycles(1);t++;end
   if(!result_valid || measurement_cdeg!==p || velocity_cdeg_s!==v)
    $fatal(1,"oracle n=%d p=%d/%d v=%d/%d",count,measurement_cdeg,p,velocity_cdeg_s,v);
   count++;cycles(3);
  end
  $fclose(f);if(count!=1600)$fatal(1,"count");
  $display("PASS tb_l20_observer (1600 exact fixed-point vectors, gaps, spikes, hot gains, signs)");$finish;
 end
endmodule
