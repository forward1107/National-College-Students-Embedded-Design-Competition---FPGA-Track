// 记录本次运行的平衡原点，生成位置参考和相对位置误差。
// 1kHz encoder position reference, independent of filtered speed and PID clears.
// V22 enables at D11 launch and retains this origin until D11 stop/reset.
// Falls and sensor interruptions must never redefine the balance position.
// MODE2/3 reference=0. MODE4/5 integrate commanded speed with an exact /1000
// remainder; PWM saturation freezes only commanded advance, never measured motion.
// Signed modular count subtraction handles the encoder's 32-bit rollover.
module ph_motion_reference(
 input wire clk,rst_n,sample_valid,enable,saturated,clear_warnings,target_commit,
 input wire signed[31:0]encoder_position,reference,target_offset,
 input wire[31:0]counts_per_turn,
 input wire reverse_direction,
 output reg signed[31:0]origin,relative_position,reference_position,position_error,
 output reg result_valid,overrun
);
 reg anchored;reg[2:0]state;
 reg signed[31:0]count_delta,desired,desired_snap,target_snap;
 reg signed[12:0]fraction;
 reg signed[13:0]fraction_sum;
 reg signed[3:0]carry;
 reg direction;reg negative;
 reg signed[48:0]numerator_signed;
 reg[47:0]dividend,quotient;
 reg[16:0]remainder;
 reg[15:0]denominator;
 reg[5:0]left;
 reg signed[31:0]relative_work;
 wire signed[13:0]fraction_next=fraction_sum-$signed(carry)*14'sd1000;
 wire signed[48:0]absolute_numerator=numerator_signed[48]?-numerator_signed:numerator_signed;
 wire[17:0]shifted={remainder,dividend[47]};
 wire take=shifted>={2'd0,denominator};
 wire[17:0]reduced=take?shifted-{2'd0,denominator}:shifted;
 wire[47:0]next_q={quotient[46:0],take};
 wire signed[32:0]error_work=$signed({target_snap[31],target_snap})-$signed({relative_work[31],relative_work});
 // Valid command range +/-3600 cdeg/s and fraction +/-999: carry is +/-4.
 always @*begin
  fraction_sum=$signed(fraction)+(saturated?14'sd0:$signed(reference[12:0]));
  if(fraction_sum>=4000)carry=4;
  else if(fraction_sum>=3000)carry=3;
  else if(fraction_sum>=2000)carry=2;
  else if(fraction_sum>=1000)carry=1;
  else if(fraction_sum<=-4000)carry=-4;
  else if(fraction_sum<=-3000)carry=-3;
  else if(fraction_sum<=-2000)carry=-2;
  else if(fraction_sum<=-1000)carry=-1;
  else carry=0;
 end
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin
   anchored<=0;state<=0;origin<=0;relative_position<=0;reference_position<=0;position_error<=0;
   count_delta<=0;desired<=0;desired_snap<=0;target_snap<=0;fraction<=0;direction<=0;negative<=0;
   numerator_signed<=0;dividend<=0;quotient<=0;remainder<=0;denominator<=1;left<=0;relative_work<=0;
   result_valid<=0;overrun<=0;
  end else begin
   result_valid<=0;
   if(clear_warnings)overrun<=0;
   if(!enable)begin
    anchored<=0;state<=0;origin<=encoder_position;desired<=0;desired_snap<=target_offset;target_snap<=0;fraction<=0;
    relative_position<=0;reference_position<=0;position_error<=0;
   end else if(target_commit)begin
    // target_offset is the pending EC11 value. Reuse desired_snap as the
    // committed target register so no extra top-level 32-bit register is
    // needed. The new target is consumed on the next 1 kHz sample.
    desired_snap<=target_offset;
  end else if(sample_valid && !anchored)begin
    origin<=encoder_position;anchored<=1;desired<=0;target_snap<=desired_snap;fraction<=0;state<=0;
    // The caller may hold an absolute target across an automatic re-anchor.
    // Publish that target immediately with the new local origin; otherwise a
    // one-frame zero error would inject a false swing position correction and
    // the post-fall LQR could park at the wrong point.
    relative_position<=0;reference_position<=desired_snap;position_error<=desired_snap;result_valid<=1;
   end else begin
    if(sample_valid && state!=0)overrun<=1;
    case(state)
     0:if(sample_valid)begin
      count_delta<=encoder_position-origin;direction<=reverse_direction;
      denominator<=counts_per_turn[15:0]==0?16'd1:counts_per_turn[15:0];
      desired<=desired+$signed(carry);
      // desired_snap is the committed user target. The pending knob value
      // remains isolated until target_commit is asserted.
      target_snap<=desired+$signed(carry)+desired_snap;
      fraction<=fraction_next[12:0];state<=1;
     end
     1:begin numerator_signed<=$signed(count_delta)*49'sd36000;state<=2;end
     2:begin
      negative<=numerator_signed[48]^direction;
      dividend<=absolute_numerator[47:0];
      quotient<=0;remainder<=0;left<=48;state<=3;
     end
     3:begin
      dividend<={dividend[46:0],1'b0};quotient<=next_q;remainder<=reduced[16:0];left<=left-1'b1;
      if(left==1)state<=4;
     end
     4:begin
      if(quotient>48'd2147483647)relative_work<=negative?-32'sh7fffffff:32'sh7fffffff;
      else relative_work<=negative?-$signed(quotient[31:0]):$signed(quotient[31:0]);
      state<=5;
     end
     5:begin
      relative_position<=relative_work;reference_position<=target_snap;
      if(error_work>33'sd2147483647)position_error<=32'sh7fffffff;
      else if(error_work< -33'sd2147483647)position_error<=-32'sh7fffffff;
      else position_error<=error_work[31:0];
      result_valid<=1;state<=0;
     end
     default:begin state<=0;overrun<=1;end
    endcase
   end
  end
 end
endmodule
