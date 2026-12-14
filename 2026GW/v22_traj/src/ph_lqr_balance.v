// 四状态 LQR 平衡控制，输入角度、角速度和转臂位置误差。
`include "rotary_defs.vh"
// V20 pure four-state LQR. The supervisor owns swing/catch sequencing.
// u=(KP*rod_error+KD*rod_speed+KV*arm_speed-LKP*position_error)/102400.
// position_error=reference-measurement. Gains are Q10; angles cdeg, duty permille.
// D11 arms/stops the session; the supervisor owns automatic recovery.
module ph_lqr_balance(
 input wire catching,
 input wire signed[31:0]initial_duty,
 input wire clk,rst_n,start,stop,cycle_mode,mode_write,ready,fresh,pid_changed,clear_warnings,
 input wire[2:0]mode_value,input wire[`CFG_BITS-1:0]cfg,
 input wire sample_valid,drive_negative,energy_overrun,
 input wire signed[31:0]applied_feedback,position_error,
 input wire signed[31:0]angle,velocity,arm_velocity,deficit,start_error,start_velocity,
 output reg running,output wire[2:0]selected,phase,
 output reg signed[31:0]duty,output wire motor_enable,
 output wire signed[31:0]observe_speed_ref,observe_offset,observe_inner,observe_integral,observe_position_term,
 output wire observe_speed_active,output reg saturated,output wire[31:0]warnings,output reg[7:0]start_denied,
 output wire position_reference_enable,output reg lqr_position_limited);
 function[31:0]mag;input signed[31:0]v;begin mag=v[31]?-v:v;end endfunction
 assign selected=3'd1;assign phase=running?`M_BALANCE:`M_IDLE;
 assign motor_enable=rst_n && running && !stop;
 assign position_reference_enable=running;
 assign observe_speed_ref=0;assign observe_inner=angle;assign observe_speed_active=running;
 reg[5:0]state;reg[31:0]warn;reg start_near;
 reg signed[31:0]a,v,w,p,ma,candidate,limited,request_previous;
 // Validated gain bounds: KP<=60000, KD/KV/LKP<=6000, DZPWM<=30.
 reg signed[16:0]gp,mb;reg signed[13:0]gd,gv,gl;reg signed[5:0]dz;
 reg signed[48:0]product;reg signed[63:0]total;reg signed[31:0]position_product,position_pm;
 // Validated LPWM<=600 and bounded p<=200000, LKP<=6000 prove
 // abs(position_product)<=1.2e9. Register bound -> compare -> commit separately.
 reg signed[26:0]position_bound,position_negative_bound;
 // Catch excludes arm position. Admit it gradually after capture so a distant
 // local arm reference cannot inject the full position correction in one tick.
 reg[9:0]position_cap;
 wire[10:0]position_cap_next={1'b0,position_cap}+{1'b0,cfg[`P_POSR*32+:10]};
 reg position_clip,position_sign;
 wire signed[31:0]position_magnitude=position_product[31]?-position_product:position_product;
 always @(posedge clk or negedge rst_n)
 if(!rst_n)begin position_bound<=0;position_negative_bound<=0;position_cap<=0;end
 else begin
  if(!running || catching || stop)position_cap<=0;
  else if(sample_valid)position_cap<=position_cap_next>={1'b0,cfg[`P_LPWM*32+:10]}?
                                      cfg[`P_LPWM*32+:10]:position_cap_next[9:0];
  position_bound<=$signed({1'b0,position_cap<cfg[`P_LPWM*32+:10]?position_cap:cfg[`P_LPWM*32+:10]})*27'sd102400;
  position_negative_bound<=-position_bound;
 end
 reg signed[31:0]base;reg[31:0]divide_abs;reg negative;
 wire[31:0]quotient;wire divide_done;
 wire integral_overrun,integral_valid,integral_limit;wire signed[31:0]integral;
 assign observe_integral=integral;assign observe_offset=request_previous;assign observe_position_term=position_pm;
 assign warnings=warn|(integral_overrun?32'h8000:0)|(integral_limit?32'h20000:0);
 always @(posedge clk or negedge rst_n)
 if(!rst_n)start_near<=0;else start_near<=mag(start_error)<=cfg[`P_CAPA*32+:32] && mag(start_velocity)<=cfg[`P_CAPV*32+:32];
 // Pure LQR in V20: no position-integral accumulation or AW learned bias.
 assign integral=0;assign integral_valid=0;assign integral_overrun=0;assign integral_limit=0;
 // Shared MAC and divider; no DSP replication for the four feedback terms.
 always @(posedge clk or negedge rst_n)if(!rst_n)product<=0;else product<=$signed(ma)*$signed(mb);
 adc_unsigned_divider divider(.clk(clk),.rst_n(rst_n),.start(state==12 || state==20 || state==24),
 .numerator(divide_abs),.denominator(state==20?32'd50:32'd102400),
 .quotient(quotient),.busy(),.done(divide_done),.divide_by_zero());
 wire[63:0]magnitude=total[63]?-total:total;
 wire signed[31:0]feedback=negative?-$signed(quotient):$signed(quotient);
 wire clipping=mag(candidate)>cfg[`P_MAXPWM*32+:32];
 wire signed[31:0]clamped=clipping?(candidate[31]?-$signed(cfg[`P_MAXPWM*32+:32]):$signed(cfg[`P_MAXPWM*32+:32])):candidate;
 wire signed[31:0]slewed=limited>duty+$signed(cfg[`P_SLEW*32+:32])?duty+$signed(cfg[`P_SLEW*32+:32]):
                      limited<duty-$signed(cfg[`P_SLEW*32+:32])?duty-$signed(cfg[`P_SLEW*32+:32]):limited;
 always @(posedge clk or negedge rst_n)
 if(!rst_n)begin running<=0;duty<=0;saturated<=0;warn<=0;start_denied<=0;state<=0;
  a<=0;v<=0;w<=0;p<=0;gp<=0;gd<=0;gv<=0;gl<=0;dz<=0;ma<=0;mb<=0;
  candidate<=0;limited<=0;request_previous<=0;total<=0;position_product<=0;position_pm<=0;
  base<=0;divide_abs<=0;negative<=0;lqr_position_limited<=0;position_clip<=0;position_sign<=0;
 end else if(stop)begin running<=0;duty<=0;state<=0;saturated<=0;request_previous<=0;start_denied<=0;end
 else begin
  if(clear_warnings)warn<=0;
  if(start && !running)begin
   if(!ready)start_denied<=2;else if(!start_near && !catching)start_denied<=1;
   else begin running<=1;duty<=initial_duty;state<=0;start_denied<=0;request_previous<=0;end
  end
  if(sample_valid && running)begin
   if(state!=0)warn[14]<=1;
   else begin
    a<=angle;v<=velocity;w<=arm_velocity;
    p<=catching?32'sd0:(position_error>200000?32'sd200000:(position_error< -200000?-32'sd200000:position_error));
    gp<=catching?cfg[`P_CKP*32+:32]:cfg[`P_KA*32+:32];gd<=catching?cfg[`P_CKD*32+:32]:cfg[`P_KD*32+:32];gv<=cfg[`P_KV*32+:32];gl<=cfg[`P_LKP*32+:32];dz<=cfg[`P_KT*32+:32];
    ma<=angle;mb<=catching?cfg[`P_CKP*32+:32]:cfg[`P_KA*32+:32];state<=1;
   end
  end
  case(state)
   0:begin end
   1:state<=2;
   2:begin total<=product;ma<=v;mb<=gd;state<=3;end
   3:state<=4;
   4:begin total<=total+product;ma<=w;mb<=gv;state<=5;end
   5:state<=6;
   6:begin total<=total+product;ma<=-p;mb<=gl;state<=7;end
   7:state<=8;
   8:begin position_product<=product[31:0];state<=9;end
   9:begin
    position_clip<=position_product>position_bound || position_product<position_negative_bound;
    position_sign<=position_product[31];state<=26;
   end
   26:begin
    if(position_clip)total<=total+(position_sign?position_negative_bound:position_bound);
    else total<=total+position_product;
    lqr_position_limited<=position_clip;negative<=position_sign;
    divide_abs<=position_clip?{5'd0,position_bound}:position_magnitude;
    state<=24;
   end
   24:state<=25;
   25:if(divide_done)begin position_pm<=feedback;state<=10;end
   10:begin divide_abs<=magnitude>64'd2147483647 ? 32'd2147483647 : magnitude[31:0];negative<=total[63];state<=11;end
   11:state<=12;
   12:state<=13;
   13:if(divide_done)begin base<=feedback+integral;candidate<=feedback+integral;state<=14;end
   14:begin ma<=base>50?32'sd50:(base< -50?-32'sd50:base);mb<=dz;state<=15;end
   15:state<=16;
   16:begin divide_abs<=product[48]?-$signed(product[31:0]):product[31:0];negative<=product[48];state<=19;end
   19:state<=20;
   20:state<=21;
   21:if(divide_done)begin candidate<=base+feedback;state<=22;end
   22:begin limited<=clamped;saturated<=clipping;request_previous<=candidate;state<=23;end
   23:begin duty<=slewed;state<=0;end
   default:begin state<=0;warn[14]<=1;end
  endcase
 end
endmodule
