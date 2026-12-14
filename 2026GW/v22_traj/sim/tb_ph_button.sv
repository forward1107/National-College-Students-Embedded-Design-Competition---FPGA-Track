`timescale 1ns/1ps
module tb_ph_button;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,key_n=0,running=0,cancel=0;
 wire start_pulse,cycle_pulse,stop_fast;integer starts=0,modes=0,stops=0;
 ph_button #(.DEBOUNCE_CYCLES(8),.DOUBLE_CYCLES(80)) dut(.*);
 always @(posedge clk)begin
  if(start_pulse)begin starts++;running<=1;end
  if(stop_fast)begin stops++;running<=0;end
  if(cycle_pulse)modes++;
 end
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task click;begin key_n=0;cycles(20);key_n=1;cycles(20);end endtask
 initial begin
  cycles(4);rst_n=1;cycles(200);if(starts||modes)$fatal(1,"held reset key starts");
  key_n=1;cycles(30);key_n=0;cycles(2);key_n=1;cycles(200);if(starts)$fatal(1,"bounce starts");
  click;cycles(20);if(starts)$fatal(1,"start didn't wait for double-click exclusion");
  cycles(100);if(starts!=1||!running)$fatal(1,"single-click start");
  key_n=0;cycles(6);if(running||stops!=1)$fatal(1,"fast manual stop");cycles(20);key_n=1;cycles(150);
  if(starts!=1)$fatal(1,"stop release re-starts");
  click;cycles(10);click;cycles(150);if(modes!=1||starts!=1||running)$fatal(1,"double click wrongly starts");
  click;cycles(100);if(!running||starts!=2)$fatal(1,"second start");
  click;cycles(10);click;cycles(150);if(modes!=2||running||starts!=2)$fatal(1,"RUN double click must stop then switch");
  key_n=0;cycles(100);if(running)$fatal(1,"long hold starts before release");cancel=1;cycles(2);cancel=0;key_n=1;cycles(150);
  if(starts!=2)$fatal(1,"cancelled gesture resumes");
  $display("PASS tb_ph_button");$finish;
 end
 initial begin #1000000;$fatal(1,"button timeout");end
endmodule
