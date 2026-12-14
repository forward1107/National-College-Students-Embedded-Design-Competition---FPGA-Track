`timescale 1ns/1ps
module tb_motion_reference;
 reg clk=0;always #10 clk=~clk;
 reg rst_n=0,sample_valid=0,enable=0,saturated=0,clear_warnings=0,target_commit=0,reverse_direction=1;
 reg signed[31:0]encoder_position=10000,reference=0,target_offset=0;
 reg[31:0]counts_per_turn=1040;
 wire signed[31:0]origin,relative_position,reference_position,position_error;
 wire result_valid,overrun;
 ph_motion_reference dut(.*);
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task frame;begin sample_valid=1;cycles(1);sample_valid=0;cycles(80);end endtask
 task check(input bit b,input string why);if(!b)$fatal(1,"motion: %s relative=%d ref=%d err=%d",why,relative_position,reference_position,position_error);endtask
 initial begin
  cycles(4);rst_n=1;cycles(2);frame;
  enable=1;frame;check(origin==10000 && position_error==0,"capture existing position, no boot-origin return");
  encoder_position=9896;frame;check(relative_position==3600 && position_error==-3600,"36 degrees, EDIR -1");
  saturated=1;encoder_position=9792;frame;check(position_error==-7200,"saturation must not erase measured drift");
  encoder_position=10000;frame;check(position_error==0,"return to captured origin");saturated=0;
  target_offset=1800;target_commit=1;cycles(1);target_commit=0;frame;check(reference_position==1800 && position_error==1800,"user arm target offset");
  target_offset=-900;target_commit=1;cycles(1);target_commit=0;frame;check(reference_position==-900 && position_error==-900,"negative user arm target offset");
  // No accepted angle samples or filtered speed are needed to retain the anchor.
  target_offset=0; cycles(500);check(origin==10000,"anchor survives arbitrary control pause");
  enable=0;cycles(2);encoder_position=-1000;enable=1;frame;check(origin==-1000 && position_error==0,"restart recaptures new physical location");
  reference=1234;repeat(1000)frame;check(reference_position==1234,"fractional command integrates exact 12.34 degrees per second");
  saturated=1;repeat(100)frame;check(reference_position==1234,"commanded path freezes during PWM saturation");
  saturated=0;reference=-1234;repeat(1000)frame;check(reference_position==0,"negative command and fractional remainder");
  // Capture after an auto-swing; all earlier rotation must be excluded.
  enable=0;cycles(2);encoder_position=32'sh7ffffff0;cycles(3);enable=1;reference=0;reverse_direction=0;frame;
  encoder_position=32'sh8000000a;frame;check(relative_position==900 && position_error==-900,"32-bit encoder wrap is +26 counts, not a huge reverse jump");
  enable=0;cycles(2);encoder_position=32'sh8000000a;enable=1;frame;
  encoder_position=32'sh7ffffff0;frame;check(relative_position==-900 && position_error==900,"reverse rollover");
  check(!overrun,"no scheduler overrun");
  $display("PASS tb_motion_reference");$finish;
 end
 initial begin #10000000;$fatal(1,"motion timeout");end
endmodule
