// 对摆杆角度做预测和测量修正，采样间隔变化时使用实际经过时间。
// L20 constant-velocity prediction/correction observer, Q15 posterior angle.
// Alpha/beta are selected jointly with LQR in the delayed uncertainty model.
// Accepted measurements after2..5ms gaps predict with the actual elapsed time
// and divide the velocity correction by that interval. Only >=6ms reseeds.
// Rejected measurements never enter this module. No RUN/motor control here.
module ph_alpha_beta #(parameter integer ASYNC_ADC=0)(
 input wire clk,rst_n,clear,sample_valid,robust_enable,measurement_fresh,
 input wire signed[31:0]angle_cdeg,
 input wire[31:0]elapsed_ms,alpha_q10,beta_q10,gate_cdeg,
 output reg signed[31:0]velocity_cdeg_s,
 output reg result_valid,
 output reg signed[31:0]measurement_cdeg
);
 function signed[31:0]wrapq;input signed[31:0]v;begin
  wrapq=v>589824000?v-1179648000:(v< -589824000?v+1179648000:v);
 end endfunction
 reg seeded;reg[3:0]state;reg[10:0]ka,kb;
 // Tunable innovation influence bound, bypass on the third
 // consecutive same-sign large innovation. No additional healthy sample lag.
 reg[1:0]large_streak;reg large_sign,robust_snap,measurement_limited;
 reg signed[31:0]angle_snapshot;
 reg signed[31:0]position_q,velocity_q,predicted,measured,innovation;
 wire signed[31:0]full_innovation=wrapq(measured-predicted);
 wire signed[31:0]gate_q=$signed(gate_cdeg<<<15);
 wire large_innovation=full_innovation>gate_q || full_innovation< -gate_q;
 wire persistent_innovation=large_streak>=2 && large_sign==full_innovation[31];
 wire signed[31:0]guarded_measurement_q=wrapq(predicted+innovation);
 // Signed nearest rounding avoids introducing a permanent negative offset.
 wire signed[31:0]measurement_rounded=guarded_measurement_q+(guarded_measurement_q[31]?32'sd16383:32'sd16384);
 reg signed[43:0]correction_p,correction_v;
 // Exact signed32 x unsigned11 product in two 16-bit partials. No truncation
 // or extra sample delay: one additional 20ns stage within the same 1ms tick.
 reg signed[28:0]p_low,v_low;reg signed[27:0]p_high,v_high;
 reg signed[31:0]next_velocity;
 reg signed[41:0]velocity_scaled;
 wire signed[41:0]rounded_velocity=velocity_scaled+(velocity_scaled[41]?42'sd16383:42'sd16384);
 wire signed[43:0]rounded_p=correction_p+(correction_p[43]?44'sd511:44'sd512);
 wire signed[43:0]rounded_v=correction_v+(correction_v[43]?44'sd511:44'sd512);
 wire signed[31:0]p_correction=$signed(rounded_p[41:10]);
 wire signed[31:0]v_correction=$signed(rounded_v[41:10]);
 reg[2:0]gap_dt,gap_remainder;
 reg signed[31:0]gap_advance;
 reg[43:0]gap_magnitude,gap_rounded;
 reg[31:0]gap_shift,gap_quotient;
 reg[4:0]gap_count;
 reg gap_negative;
 wire[3:0]gap_trial={gap_remainder,gap_shift[31]};
 wire gap_subtract=gap_trial>={1'b0,gap_dt};
 wire[3:0]gap_next_remainder=gap_subtract?gap_trial-{1'b0,gap_dt}:gap_trial;
 wire[31:0]gap_next_quotient={gap_quotient[30:0],gap_subtract};
 // Round abs(product)/(1024*dt) once, nearest/ties away from zero:
 // floor(floor((abs(product)+512*dt)/1024)/dt). Division is32 small steps.
 wire[43:0]gap_rounding={32'd0,gap_dt,9'd0};
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin
   seeded<=0;state<=0;ka<=0;kb<=0;position_q<=0;velocity_q<=0;predicted<=0;measured<=0;
   large_streak<=0;large_sign<=0;robust_snap<=0;measurement_limited<=0;angle_snapshot<=0;measurement_cdeg<=0;
   innovation<=0;correction_p<=0;correction_v<=0;next_velocity<=0;velocity_scaled<=0;
   p_low<=0;v_low<=0;p_high<=0;v_high<=0;
   velocity_cdeg_s<=0;result_valid<=0;gap_dt<=1;gap_remainder<=0;gap_advance<=0;
   gap_magnitude<=0;gap_rounded<=0;gap_shift<=0;gap_quotient<=0;gap_count<=0;gap_negative<=0;
  end else begin
   result_valid<=0;
   if(clear)begin seeded<=0;state<=0;velocity_q<=0;velocity_cdeg_s<=0;gap_dt<=1;large_streak<=0;measurement_limited<=0;end
   else case(state)
    0:if(sample_valid)begin
     if(ASYNC_ADC && !measurement_fresh && seeded && elapsed_ms>0 && elapsed_ms<6)begin
      // No measurement correction. Include all elapsed control steps after a rejection.
      case(elapsed_ms[2:0])
       2:gap_advance<=velocity_q<<<1;
       3:gap_advance<=velocity_q+(velocity_q<<<1);
       4:gap_advance<=velocity_q<<<2;
       5:gap_advance<=velocity_q+(velocity_q<<<2);
       default:gap_advance<=velocity_q;
      endcase
      state<=12;
     end else if(!seeded || elapsed_ms==0 || elapsed_ms>=6)begin
      position_q<=angle_cdeg<<<15;velocity_q<=0;velocity_cdeg_s<=0;seeded<=1;result_valid<=1;gap_dt<=1;
      measurement_cdeg<=angle_cdeg;large_streak<=0;measurement_limited<=0;
     end else begin
      ka<=alpha_q10[10:0];kb<=beta_q10>alpha_q10/2?(alpha_q10[10:0]>>1):beta_q10[10:0];measured<=angle_cdeg<<<15;gap_dt<=elapsed_ms[2:0];
      robust_snap<=robust_enable;angle_snapshot<=angle_cdeg;
      if(elapsed_ms==1)begin predicted<=wrapq(position_q+velocity_q);state<=1;end
      else begin
       case(elapsed_ms[2:0])
        2:gap_advance<=velocity_q<<<1;
        3:gap_advance<=velocity_q+(velocity_q<<<1);
        4:gap_advance<=velocity_q<<<2;
        5:gap_advance<=velocity_q+(velocity_q<<<2);
        default:gap_advance<=velocity_q;
       endcase
       state<=6;
      end
     end
    end
    12:begin predicted<=wrapq(position_q+gap_advance);state<=11;end
    11:begin position_q<=predicted;measurement_cdeg<=($signed(predicted+(predicted[31]?32'sd16383:32'sd16384))>>>15);result_valid<=1;state<=0;end
    6:begin predicted<=wrapq(position_q+gap_advance);state<=1;end
    1:begin
     measurement_limited<=robust_snap && large_innovation && !persistent_innovation;
     innovation<=robust_snap && large_innovation && !persistent_innovation?
                 (full_innovation[31]?-gate_q:gate_q):full_innovation;
     if(robust_snap && large_innovation)begin
      large_sign<=full_innovation[31];
      if(large_streak==0 || large_sign!=full_innovation[31])large_streak<=1;
      else if(large_streak<3)large_streak<=large_streak+1'b1;
     end else large_streak<=0;
     state<=2;
    end
    2:begin
     p_low<=$signed({1'b0,innovation[15:0]})*$signed({1'b0,ka});
     v_low<=$signed({1'b0,innovation[15:0]})*$signed({1'b0,kb});
     p_high<=$signed(innovation[31:16])*$signed({1'b0,ka});
     v_high<=$signed(innovation[31:16])*$signed({1'b0,kb});state<=10;
    end
    10:begin
     correction_p<=($signed({{16{p_high[27]}},p_high})<<<16)+$signed({{15{p_low[28]}},p_low});
     correction_v<=($signed({{16{v_high[27]}},v_high})<<<16)+$signed({{15{v_low[28]}},v_low});
     // Posterior position is published with velocity at state5.
     state<=3;end
    3:begin
     position_q<=wrapq(predicted+p_correction);
     if(gap_dt==1)begin next_velocity<=velocity_q+v_correction;state<=4;end
     else begin
      gap_negative<=correction_v[43];gap_magnitude<=correction_v[43]?-correction_v:correction_v;state<=8;
     end
    end
    8:begin gap_rounded<=gap_magnitude+gap_rounding;state<=9;end
    9:begin gap_shift<=gap_rounded[41:10];gap_quotient<=0;gap_remainder<=0;gap_count<=0;state<=7;end
    7:begin
     gap_shift<={gap_shift[30:0],1'b0};gap_quotient<=gap_next_quotient;gap_remainder<=gap_next_remainder[2:0];
     if(gap_count==31)begin
      if(gap_negative)next_velocity<=velocity_q-$signed(gap_next_quotient);
      else next_velocity<=velocity_q+$signed(gap_next_quotient);
      state<=4;
     end else gap_count<=gap_count+1'b1;
    end
    4:begin velocity_q<=next_velocity;velocity_scaled<=next_velocity*42'sd1000;state<=5;end
    5:begin measurement_cdeg<=($signed(position_q+(position_q[31]?32'sd16383:32'sd16384))>>>15);velocity_cdeg_s<=($signed(rounded_velocity)>>>15);result_valid<=1;state<=0;end
    default:state<=0;
   endcase
  end
 end
endmodule
