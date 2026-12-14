// 积分补偿模块；当前工程文件列表禁用该模块。
// Output-state integral, units: permille * 102400000.
// Conditional position integration + actuator tracking back-calculation.
// IMODE 0=learn, 1=hold learning, 2=track ITRACK (permille, 2/s).
// AW uses bridge duty in controller coordinates. Soft deadband removes the
// <=1 permille digital conversion residue; larger constraints still unwind.
// This changes neither the commanded PWM resolution nor the sample frequency.
// Lowering ILIM unwinds smoothly at 20/s; it does not delete the learned state.
module ph_lqr_integral(input wire clk,rst_n,sample_valid,enable,freeze,clear_warnings,
 input wire signed[31:0]position_error,gain_q10,applied_pwm,requested_pwm,track_target,
 input wire[31:0]integral_limit,max_pwm,aw_rate,integral_mode,aw_deadband,
 output reg signed[31:0]integral_pwm,output reg result_valid,overrun,
 output wire at_limit);
 localparam signed[47:0]SCALE=48'sd102400000;
 reg[3:0]state;reg signed[47:0]acc,weighted,back,tracking,bound,limited_acc;
 reg signed[48:0]proposed;
 // Pipeline only; identical 49-bit arithmetic before the existing clamp.
 reg signed[48:0]learn_sum,scaled_back,tracking_sum;
 // V18: split hot-limit subtraction/shift/subtraction across two clocks.
 // Same 48-bit rounding and priority; result still finishes within this 1ms step.
 reg signed[47:0]negative_bound,excess_high,excess_low;
 reg above_bound,below_bound,proposed_above,proposed_below;
 reg signed[13:0]error_snap;reg signed[11:0]gain_snap;
 reg signed[11:0]gap_snap,track_snap;reg[5:0]aw_snap;
 reg[8:0]limit_snap;reg signed[31:0]limit_registered;
 reg[47:0]dividend,quotient;reg[27:0]remainder;reg[5:0]left;reg negative;
 wire[31:0]capacity=max_pwm>>1;
 wire[31:0]limit=integral_limit<capacity?integral_limit:capacity;
 wire signed[31:0]bounded_error=position_error>2000?-32'sd2000:(position_error< -2000?32'sd2000:-position_error);
 wire signed[31:0]actuator_gap=applied_pwm-requested_pwm;
 wire signed[31:0]gap_deadband=$signed({28'd0,aw_deadband[3:0]});
 wire signed[31:0]effective_gap=actuator_gap>gap_deadband?actuator_gap-gap_deadband:
                               actuator_gap< -gap_deadband?actuator_gap+gap_deadband:32'sd0;
 wire signed[31:0]track_difference=track_target-integral_pwm;
 wire outward=(integral_pwm>=limit_registered && bounded_error>0) ||
               (integral_pwm<=-limit_registered && bounded_error<0);
 assign at_limit=limit_registered!=0 && (integral_pwm>=limit_registered || integral_pwm<=-limit_registered);
 wire[28:0]trial={remainder,dividend[47]};wire take=trial>=29'd102400000;
 wire[28:0]reduced=take?trial-29'd102400000:trial;
 wire[47:0]next_q={quotient[46:0],take};
 always @(posedge clk or negedge rst_n)
 if(!rst_n)begin state<=0;acc<=0;weighted<=0;back<=0;tracking<=0;bound<=0;proposed<=0;
  error_snap<=0;gain_snap<=0;gap_snap<=0;track_snap<=0;aw_snap<=0;limit_snap<=0;limit_registered<=0;
  dividend<=0;quotient<=0;remainder<=0;left<=0;negative<=0;integral_pwm<=0;
   result_valid<=0;overrun<=0;limited_acc<=0;learn_sum<=0;scaled_back<=0;tracking_sum<=0;
   negative_bound<=0;excess_high<=0;excess_low<=0;above_bound<=0;below_bound<=0;proposed_above<=0;proposed_below<=0;
 end else begin
  result_valid<=0;if(clear_warnings)overrun<=0;
  if(!enable)begin state<=0;acc<=0;integral_pwm<=0;end
  else begin
   if(sample_valid && state!=0)overrun<=1;
   case(state)
   0:if(sample_valid)begin
    error_snap<=freeze || outward || integral_mode!=0?14'sd0:bounded_error[13:0];
    gain_snap<=gain_q10[11:0];aw_snap<=aw_rate[5:0];
    gap_snap<=effective_gap>1200?12'sd1200:(effective_gap< -1200?-12'sd1200:effective_gap[11:0]);
    // Validated target +/-150 and stored output <=300 give |difference|<=450.
    track_snap<=integral_mode==2?track_difference[11:0]:12'sd0;
    limit_snap<=limit[8:0];limit_registered<=limit;state<=1;
   end
   1:begin weighted<=$signed(error_snap)*$signed(gain_snap);
    back<=$signed(gap_snap)*$signed({1'b0,aw_snap});
    tracking<=$signed(track_snap)*48'sd204800;bound<=$signed({1'b0,limit_snap})*SCALE;state<=2;end
   2:begin learn_sum<=$signed(acc)+$signed(weighted);scaled_back<=$signed(back)*49'sd102400;negative_bound<=-bound;state<=7;end
   7:begin tracking_sum<=scaled_back+$signed(tracking);state<=8;end
   8:begin proposed<=learn_sum+tracking_sum;state<=3;end
   3:begin
    // Only a hot limit reduction may leave acc outside the new bound.
    // Approach the new envelope without a discontinuity or gain rescaling.
    above_bound<=acc>bound;below_bound<=acc<negative_bound;
    excess_high<=acc-bound;excess_low<=negative_bound-acc;state<=9;
   end
   9:begin
    if(above_bound)limited_acc<=acc-(excess_high>>>5);
    else if(below_bound)limited_acc<=acc+(excess_low>>>5);
    else limited_acc<=acc;
    proposed_above<=proposed>bound;proposed_below<=proposed<negative_bound;
    state<=4;
   end
   4:begin
    if(above_bound || below_bound)acc<=limited_acc;
    else if(proposed_above)acc<=bound;
    else if(proposed_below)acc<=negative_bound;
    else acc<=proposed[47:0];
    state<=5;
   end
   5:begin dividend<=acc[47]?-acc:acc;negative<=acc[47];quotient<=0;remainder<=0;left<=48;state<=6;end
   6:begin dividend<={dividend[46:0],1'b0};quotient<=next_q;remainder<=reduced[27:0];left<=left-1'b1;
    if(left==1)begin integral_pwm<=negative?-$signed(next_q[31:0]):$signed(next_q[31:0]);result_valid<=1;state<=0;end
   end
   default:begin state<=0;overrun<=1;end
   endcase
  end
 end
endmodule
