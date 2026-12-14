`timescale 1ns/1ps
module tb_l20_integral;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,sample_valid=0,enable=1,freeze=0,clear_warnings=0;
 reg signed[31:0]position_error=-2000,gain_q10=1024,applied_pwm=0,requested_pwm=0,track_target=0;
 reg[31:0]integral_limit=70,max_pwm=350,aw_rate=10,integral_mode=0,aw_deadband=0;
 wire signed[31:0]integral_pwm;wire result_valid,overrun,at_limit;
 ph_lqr_integral dut(.*);
 wire signed[31:0]reference_integral;wire reference_valid,reference_overrun,reference_limit;
 ph_lqr_integral_v16_reference reference(.clk(clk),.rst_n(rst_n),.sample_valid(sample_valid),.enable(enable),.freeze(freeze),.clear_warnings(clear_warnings),
  .position_error(position_error),.gain_q10(gain_q10),.applied_pwm(applied_pwm),.requested_pwm(requested_pwm),.track_target(track_target),
  .integral_limit(integral_limit),.max_pwm(max_pwm),.aw_rate(aw_rate),.integral_mode(integral_mode),.aw_deadband(aw_deadband),
  .integral_pwm(reference_integral),.result_valid(reference_valid),.overrun(reference_overrun),.at_limit(reference_limit));
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task frame;begin sample_valid=1;cycles(1);sample_valid=0;cycles(70);
  if(integral_pwm!==reference_integral || at_limit!==reference_limit || overrun!==reference_overrun)
   $fatal(1,"V16 integral bit-exact mismatch: new=%d old=%d",integral_pwm,reference_integral);
 end endtask
 integer beforev;
 initial begin
  cycles(4);rst_n=1;cycles(3);repeat(5000)frame;
  if(integral_pwm!=70||!at_limit)$fatal(1,"integral learn/limit %d",integral_pwm);
  freeze=1;applied_pwm=50;requested_pwm=100;repeat(200)frame;
  if(integral_pwm>=0)$fatal(1,"actuator AW failed %d",integral_pwm);
  applied_pwm=0;requested_pwm=0;integral_mode=2;track_target=20;repeat(3000)frame;
  if(integral_pwm<19||integral_pwm>20)$fatal(1,"host tracking %d",integral_pwm);
  integral_mode=1;beforev=integral_pwm;gain_q10=0;repeat(20)frame;
  if(integral_pwm!=beforev)$fatal(1,"gain change deleted stored output state");
  integral_limit=5;frame;if(beforev-integral_pwm>2)$fatal(1,"hot limit jump");repeat(500)frame;
  if(integral_pwm>5||integral_pwm<4)$fatal(1,"hot limit convergence %d",integral_pwm);
  if(overrun)$fatal(1,"integral overrun");
  enable=0;cycles(3);enable=1;integral_limit=70;integral_mode=0;freeze=1;gain_q10=0;
  aw_rate=3;aw_deadband=1;applied_pwm=19;requested_pwm=20;
  repeat(2000)frame;if(integral_pwm!=0)$fatal(1,"negative quantization accumulated %d",integral_pwm);
  applied_pwm=21;repeat(2000)frame;if(integral_pwm!=0)$fatal(1,"positive quantization accumulated %d",integral_pwm);
  aw_deadband=0;repeat(1000)frame;
  if(integral_pwm<2 || integral_pwm>3)$fatal(1,"AWDB=0 diagnostic did not integrate %d",integral_pwm);
  enable=0;cycles(3);enable=1;aw_deadband=1;freeze=0;gain_q10=128;position_error=969;
  repeat(5000)frame;
  if(integral_pwm< -7 || integral_pwm> -5)$fatal(1,"position learning cancelled %d",integral_pwm);
  freeze=1;applied_pwm=0;requested_pwm=100;repeat(100)frame;
  if(integral_pwm>=-20)$fatal(1,"large-gap antiwindup suppressed %d",integral_pwm);
  enable=0;cycles(3);if(integral_pwm)$fatal(1,"physical stop clear");
  $display("PASS tb_l20_integral (saturation unwind, host tracking, hot limits, signed quantization immunity, live AWDB, preserved position learning)");$finish;
 end
endmodule
