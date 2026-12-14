// 按摆杆能量与运动方向计算起摆驱动力，受输出限制约束。
`include "rotary_defs.vh"
// Energy proxy above hanging, Q14: 1+cos(theta)+(abs(speed)/4)^2/ECOEF.
// ECOEF weights the kinetic term; it is tunable for motor/arm coupling.
// Positive V16 duty opposes theta acceleration near upright: pump with
// -sign(theta_dot*cos(theta))*(target-energy), then subtract arm damping.
// One serial 18x18 MAC and one divider; completes in <200 clocks/1ms.
module ph_swing(
 input wire clk,rst_n,enable,sample_valid,kick_active,kick_negative,
 input wire[`CFG_BITS-1:0]cfg,
 input wire signed[31:0]angle,velocity,arm_velocity,position_error,
 output reg signed[31:0]duty,
 output reg[31:0]energy_percent,output reg result_valid,overrun,saturated);
 `include "swing_cosine.vh"
 `include "swing_target.vh"
 function[31:0]mag;input signed[31:0]v;begin mag=v[31]?-v:v;end endfunction
 wire[31:0]speed_magnitude=mag(velocity);
 // The selected unclamped branch is <=160000, so bits[17:2] fit 16 exactly.
 wire[15:0]bounded_speed4=speed_magnitude>160000?16'd40000:speed_magnitude[17:2];
 reg[4:0]state;reg[7:0]degree;
 reg signed[31:0]cosine,gap,energy,amplitude,damping,candidate,limited;
 reg[31:0]energy_times5,energy_times25;
 reg signed[17:0]ma,mb,arm_snap;wire signed[35:0]product;wire multiply_done;
 reg signed[17:0]position_snap;reg[12:0]position_gain;reg[7:0]position_limit;
 reg[31:0]numerator,denominator;
 reg[17:0]coef;reg[12:0]damp_gain;
 reg[9:0]gain,cap,kick;reg[8:0]slew;reg[6:0]target;reg[15:0]speed4;
 reg negative,pump_negative,kick_now,kick_sign,top_brake,velocity_negative;
 wire[31:0]quotient;wire done;
 wire signed[31:0]signed_quotient=negative?-$signed(quotient):$signed(quotient);
 wire signed[17:0]bounded_gap=gap>65536?18'sd65536:(gap< -65536?-18'sd65536:gap[17:0]);
 wire signed[31:0]cap_signed=$signed({22'd0,cap}),slew_signed=$signed({23'd0,slew});
 wire signed[31:0]position_cap=$signed({24'd0,position_limit});
 wire signed[31:0]position_action=signed_quotient>position_cap?position_cap:
                              (signed_quotient< -position_cap?-position_cap:signed_quotient);
 wire signed[31:0]clamped=candidate>cap_signed?cap_signed:(candidate< -cap_signed?-cap_signed:candidate);
 wire signed[31:0]slewed=limited>duty+slew_signed?duty+slew_signed:
                             (limited<duty-slew_signed?duty-slew_signed:limited);
 wire signed[31:0]mac_shift={{11{product[35]}},product[35:15]};
 // Abort both arithmetic lanes with the supervisor. Otherwise a quick re-entry
 // can mistake the previous division's done pulse for the new angle result.
 wire lane_rst_n=rst_n && enable;
 adc_unsigned_divider divider(.clk(clk),.rst_n(lane_rst_n),.start(state==1 || state==5 || state==11 || state==15),
  .numerator(numerator),.denominator(denominator),.quotient(quotient),.busy(),.done(done),.divide_by_zero());
 ph_swing_mul multiplier(.clk(clk),.rst_n(lane_rst_n),.start(state==3 || state==5 || state==9 || state==11),
  .a(ma),.b(mb),.product(product),.done(multiply_done),.busy());
 always @(posedge clk or negedge rst_n)
 if(!rst_n)begin
  state<=0;degree<=0;cosine<=0;gap<=0;energy<=0;amplitude<=0;damping<=0;candidate<=0;limited<=0;energy_times5<=0;energy_times25<=0;
  ma<=0;mb<=0;arm_snap<=0;position_snap<=0;position_gain<=0;position_limit<=0;numerator<=0;denominator<=1;coef<=1;gain<=0;damp_gain<=0;cap<=0;slew<=0;target<=0;kick<=0;
  speed4<=0;negative<=0;pump_negative<=0;kick_now<=0;kick_sign<=0;top_brake<=0;velocity_negative<=0;
  duty<=0;energy_percent<=0;result_valid<=0;overrun<=0;saturated<=0;
 end else if(!enable)begin state<=0;duty<=0;result_valid<=0;saturated<=0;overrun<=0;end
 else begin
  result_valid<=0;
  if(sample_valid)begin
   if(state!=0)overrun<=1;
   else begin
    numerator<=mag(angle)+32'd50;denominator<=100;
    speed4<=bounded_speed4;
    arm_snap<=arm_velocity>120000?18'sd120000:(arm_velocity< -120000?-18'sd120000:arm_velocity[17:0]);
    position_snap<=position_error>120000?18'sd120000:(position_error< -120000?-18'sd120000:position_error[17:0]);
    position_gain<=cfg[`P_SWPOS*32+:13];position_limit<=cfg[`P_SWLIM*32+:8];
    pump_negative<=!velocity[31];
    // An excessive kinetic proxy must never cause another powered revolution.
    // Near upright, positive controller duty opposes positive rod velocity.
    top_brake<=mag(angle)<=cfg[`P_BRAKEA*32+:32] && mag(velocity)>cfg[`P_BRAKEV*32+:32];
    velocity_negative<=velocity[31];
    coef<=cfg[`P_ECOEF*32+:18];gain<=cfg[`P_SWGAIN*32+:10];damp_gain<=cfg[`P_SWDAMP*32+:13];
    cap<=cfg[`P_SWPWM*32+:10]<cfg[`P_MAXPWM*32+:10]?cfg[`P_SWPWM*32+:10]:cfg[`P_MAXPWM*32+:10];
    slew<=cfg[`P_SLEW*32+:9];target<=cfg[`P_TARGET*32+:7];kick<=cfg[`P_KICK*32+:10];
    kick_now<=kick_active;kick_sign<=kick_negative;state<=1;
   end
  end
  case(state)
   0:begin end
   1:state<=2;
   2:if(done)begin degree<=quotient[7:0];ma<=$signed({2'd0,speed4});mb<=$signed({2'd0,speed4});state<=3;end
   3:begin cosine<=cosine_q14(degree);state<=4;end
   4:if(multiply_done)begin
    numerator<=product[31:0];denominator<={14'd0,coef};pump_negative<=pump_negative^cosine[31];
    ma<=arm_snap;mb<=$signed({5'd0,damp_gain});state<=5;
   end
   5:state<=6;
   6:if(done)begin energy<=32'sd16384+cosine+$signed(quotient);damping<=product[31:0];state<=7;end
   7:begin gap<=$signed({16'd0,target_energy(target)})-energy;
     energy_times5<=energy+(energy<<2);state<=8;end
   8:begin ma<=bounded_gap;mb<=$signed({8'd0,gain});energy_times25<=energy_times5+(energy_times5<<2);state<=9;end
   9:begin energy_percent<=energy_times25>>13;state<=10;end
   10:if(multiply_done)begin
    amplitude<=pump_negative?-mac_shift:mac_shift;
    ma<=position_snap;mb<=$signed({5'd0,position_gain});
    numerator<=damping[31]?-$signed(damping):damping;denominator<=102400;negative<=damping[31];state<=11;
   end
   11:state<=12;
   12:if(done)begin
    candidate<=top_brake?(velocity_negative?-cap_signed:cap_signed):
              (kick_now?(kick_sign?-$signed({22'd0,kick}):$signed({22'd0,kick})):amplitude)-signed_quotient;
    // Arm restoring torque has the physical PD sign during swing. Balance
    // retains its separately verified nonminimum-phase LQR position sign.
    numerator<=product[35]?-$signed(product[31:0]):product[31:0];
    denominator<=102400;negative<=product[35];state<=15;
   end
   15:state<=16;
   16:if(done)begin candidate<=candidate+position_action;state<=13;end
   13:begin limited<=clamped;saturated<=candidate!=clamped;state<=14;end
   14:begin duty<=slewed;result_valid<=1;state<=0;end
   default:begin state<=0;overrun<=1;end
  endcase
 end
endmodule
