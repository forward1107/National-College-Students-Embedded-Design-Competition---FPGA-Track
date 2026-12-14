`timescale 1ns/1ps
`include "rotary_defs.vh"
module tb_l20_auto;
 reg clk=0;always #10 clk=~clk;
 reg rst_n=0,tick=0,start=0,stop=0,cycle_mode=0,mode_write=0,ready=1,fresh=1,pid_changed=0,clear_warnings=0;
 reg[2:0]mode_value=1;reg[`CFG_BITS-1:0]cfg;`include "rotary_parameters.vh"
 reg sample_valid=0,drive_negative=0,energy_overrun=0;
 reg signed[31:0]applied_feedback=0,position_error=0,angle=18000,velocity=0,arm_velocity=0,deficit=0;
 wire signed[31:0]start_error=angle,start_velocity=velocity;
 wire running,motor_enable,saturated,observe_speed_active,position_reference_enable,lqr_position_limited,converged,position_reanchor;
 wire[2:0]selected,phase;wire signed[31:0]duty,observe_speed_ref,observe_offset,observe_inner,observe_integral,observe_position_term;
 wire[31:0]warnings,energy_percent;wire[7:0]start_denied;
 wire signed[31:0] ref_velocity=32'sd0;
 ph_control dut(.*);
 reg signed[31:0]encoder_position=1000;
 reg target_commit=0;
 reg signed[31:0]target_offset=0;
 wire signed[31:0]origin,relative_position,reference_position,motion_error;wire mrvalid,mrover;
 wire signed[31:0]arm_position=relative_position;
 ph_motion_reference motion(.clk(clk),.rst_n(rst_n),.sample_valid(tick),.enable(position_reference_enable),
  .saturated(saturated),.clear_warnings(clear_warnings),.target_commit(target_commit),.encoder_position(encoder_position),.reference(32'sd0),
  .target_offset(target_offset),
  .counts_per_turn(32'd1040),.reverse_direction(1'b0),.origin(origin),.relative_position(relative_position),
  .reference_position(reference_position),.position_error(motion_error),.result_valid(mrvalid),.overrun(mrover));
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task step;begin tick=1;sample_valid=1;cycles(1);tick=0;sample_valid=0;cycles(210);end endtask
 task launch;begin start=1;cycles(1);start=0;cycles(5);end endtask
 integer i,old_duty,reanchors=0;
 always @(posedge clk)if(position_reanchor)reanchors++;
 initial begin
  for(i=0;i<64;i++)cfg[i*32+:32]=cfg_default(i);
  cfg[`P_CAPMS*32+:32]=5; // Five-sample unit fixture; full model uses release defaults.
  cfg[`P_RETRIES*32+:32]=5;cfg[`P_RETRYMS*32+:32]=100;cfg[`P_SWMS*32+:32]=1000;cfg[`P_SETMS*32+:32]=100;
  cycles(4);rst_n=1;cycles(4);if(running||motor_enable)$fatal(1,"cold auto-start");
  ready=0;launch;if(running||start_denied!=2)$fatal(1,"calibration guard");
  ready=1;launch;step;if(!running||phase!=2||duty<=0)$fatal(1,"D11 launch pulse");
  if(origin!=1000)$fatal(1,"manual launch local anchor");
  // A large EC11 target must not make the swing-up arm chase the target.
  // Position authority is restored by the balance LQR after capture.
  position_error=200000;step;
  if($signed(dut.swing.position_action)>$signed(cfg[`P_SWLIM*32+:32]) || $signed(dut.swing.position_action)<-$signed(cfg[`P_SWLIM*32+:32]))$fatal(1,"swing-up position correction exceeded local cap");
  position_error=0;
  velocity=20000;step;if(duty<=100)$fatal(1,"launch cut short by old low-speed gate");
  angle=3000;velocity=90000;step;if(phase!=2)$fatal(1,"catch overspeed guard");
  velocity=20000;step;if(phase!=2)$fatal(1,"must approach upright for early catch");
  velocity=-20000;old_duty=duty;step;
  if(phase!=4 || !dut.balance_running || !position_reference_enable)$fatal(1,"early catch retains local anchor");
  if(duty!=old_duty)$fatal(1,"catch must seed previous duty without reset");
  position_error=-50000;step;if(observe_position_term!=0||observe_integral!=0)$fatal(1,"catch must exclude anchor/integral");
  position_error=0;angle=500;velocity=0;arm_velocity=30000;repeat(8)step;
  if(phase!=4)$fatal(1,"fast arm cannot confirm balance");
  arm_velocity=0;repeat(4)step;if(phase!=4)$fatal(1,"capture dwell");
  angle=1000;step;angle=500;repeat(4)step;if(phase!=4)$fatal(1,"capture must be consecutive");
  step;if(phase!=3 || !position_reference_enable)$fatal(1,"confirmed capture");
  angle=0;repeat(99)step;if(converged)$fatal(1,"premature convergence");
  step;if(!converged)$fatal(1,"convergence dwell");
  velocity=600;step;if(converged)$fatal(1,"convergence must clear on disturbance");velocity=0;
  // Use a non-zero operator target and a 12-degree fall displacement.  The
  // recovery must preserve the target error, rather than making the fall
  // location the new balance point.
  target_offset=7200;target_commit=1;step;target_commit=0;position_error=6000;
  cfg[`P_RETRIES*32+:32]=0;angle=3000;velocity=25000;arm_velocity=5000;encoder_position=1100;
  repeat(9)step;if(phase!=3)$fatal(1,"fall dwell");step;
  if(phase!=2||!running||!motor_enable||reanchors!=1||dut.kick_active||converged)
   $fatal(1,"moving fall must recover immediately without RETRYMS or RETRIES");
  step;if(duty==0)$fatal(1,"moving recovery did not drive on next control sample");
  if(origin!=1000 || reference_position!=7200 || motion_error!=3739)$fatal(1,"fall changed the D11 balance origin or target");
  encoder_position=1110;step;if(origin!=1000 || motion_error>=3739)$fatal(1,"swing anchor must not follow arm drift");
  angle=18000;velocity=0;arm_velocity=0;
  // Multiple reversals/top crossings are now allowed inside the swing budget.
  velocity=20000;step;velocity=-20000;step;velocity=20000;step;
  angle=-300;velocity=100000;step;angle=100;step;
  if(phase!=2 || warnings[21] || warnings[22])$fatal(1,"multi-swing mode stopped at a reversal/top crossing");
  // Repeat the same check with the operator target at the origin.  A fall
  // must preserve the zero target too; re-anchoring the encoder may not turn
  // the instantaneous fall location into a new balance point.
  angle=0;velocity=0;arm_velocity=0;position_error=0;target_offset=0;target_commit=1;step;target_commit=0;repeat(12)step;
  if(phase!=3)$fatal(1,"zero target did not recapture balance");
  encoder_position=1200;position_error=-6000;angle=3000;velocity=25000;arm_velocity=5000;
  repeat(9)step;if(phase!=3)$fatal(1,"zero target fall dwell");step;
  repeat(2)step;
  if(phase!=2||reanchors!=2||origin!=1000||reference_position!=0||motion_error!=-6923)begin
   $fatal(1,"zero target fall changed the absolute balance position");
  end
  angle=18000;velocity=0;
  fresh=0;cycles(2);if(motor_enable||duty!=0||phase!=5||!running)$fatal(1,"fault veto and intent");
  fresh=1;repeat(19)step;if(phase!=5)$fatal(1,"fault confirmation");
  step;if(phase!=2)$fatal(1,"fault recovery must not wait at rest");
  repeat(1005)step;if(phase!=1||!warnings[19])$fatal(1,"swing timeout");
  stop=1;#1;if(motor_enable)$fatal(1,"D11 fast gate");cycles(1);stop=0;repeat(120)step;
  if(running||phase!=0||duty!=0)$fatal(1,"stop cancels retry");
  angle=0;launch;repeat(8)step;if(phase!=3)$fatal(1,"direct upright capture");
  stop=1;cycles(1);stop=0;repeat(5)step;if(running||duty!=0)$fatal(1,"stop balance");
  cfg[`P_AUTO*32+:32]=0;cfg[`P_CATCHMS*32+:32]=100;angle=3000;velocity=-20000;launch;step;repeat(102)step;
  if(phase!=1||!warnings[20])$fatal(1,"catch timeout");
  stop=1;cycles(1);stop=0;angle=-300;velocity=100000;launch;step;
  if(phase!=2 || duty<=0)$fatal(1,"upright overspeed must brake in velocity sign");
  angle=100;step;if(phase!=2 || !motor_enable)$fatal(1,"missed upright must keep energy braking/reversing");
  angle=18000;velocity=0;repeat(1005)step;repeat(105)step;
  if(running || motor_enable || phase!=0)$fatal(1,"swing time budget must stop stalled recovery");
  cfg[`P_AUTO*32+:32]=1;angle=0;launch;repeat(8)step;if(phase!=3)$fatal(1,"second balance");
  angle=-4000;velocity=-40000;repeat(10)step;if(phase!=2||dut.kick_active)$fatal(1,"negative moving fall recovery");
  stop=1;sample_valid=1;tick=1;cycles(1);stop=0;sample_valid=0;tick=0;repeat(120)step;
  if(running||motor_enable||duty!=0)$fatal(1,"D11 cancellation must latch until a new start");
  rst_n=0;cycles(2);rst_n=1;repeat(5)step;if(running)$fatal(1,"reset cancels session");
  $display("PASS tb_l20_auto (D11 first start, immediate moving fall recovery, local reanchor, multi-swing, no moving kick, catch, convergence, fault veto, stop/reset)");$finish;
 end
endmodule
