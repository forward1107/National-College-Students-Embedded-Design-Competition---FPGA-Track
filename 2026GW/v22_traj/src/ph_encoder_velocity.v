// 由编码器计数估计转臂位置和速度；采样周期为 1 ms。
// V20 count-domain position/velocity estimator. Sample period is exactly 1ms.
// Mode1: joint predictor. Mode2: continuous quantization-cell influence (1/4
// slope inside +/-0.5count, slope1 outside). Absolute position remains the
// original encoder count: this filter cannot hide arm position drift.
// Q16 count prediction residual and velocity; symmetric nearest rounding.
// No multiplier/divider/DSP, no dependency on ADC arrivals or motor commands.
module ph_encoder_velocity(
 input wire clk,rst_n,clear,sample_valid,
 input wire signed[31:0]delta_count,
 input wire[1:0]mode,input wire[2:0]alpha_shift,input wire[3:0]beta_shift,
 output reg signed[31:0]velocity_counts_q8,output reg result_valid
);
 function signed[31:0]round_shift;
  input signed[31:0]v;input[3:0]amount;reg signed[31:0]floor_value;reg round_up;
  begin
   // Signed floor plus a rounding bit is exactly symmetric nearest rounding.
   // Avoid abs -> add -> barrel shift -> negate on the same 50MHz path.
   floor_value=v>>>amount;
   case(amount)
    1:round_up=v[0] && !v[31];
    2:round_up=v[1] && (!v[31] || |v[0:0]);
    3:round_up=v[2] && (!v[31] || |v[1:0]);
    4:round_up=v[3] && (!v[31] || |v[2:0]);
    5:round_up=v[4] && (!v[31] || |v[3:0]);
    6:round_up=v[5] && (!v[31] || |v[4:0]);
    7:round_up=v[6] && (!v[31] || |v[5:0]);
    8:round_up=v[7] && (!v[31] || |v[6:0]);
    9:round_up=v[8] && (!v[31] || |v[7:0]);
    10:round_up=v[9] && (!v[31] || |v[8:0]);
    11:round_up=v[10] && (!v[31] || |v[9:0]);
    12:round_up=v[11] && (!v[31] || |v[10:0]);
    13:round_up=v[12] && (!v[31] || |v[11:0]);
    14:round_up=v[13] && (!v[31] || |v[12:0]);
    15:round_up=v[14] && (!v[31] || |v[13:0]);
    default:round_up=0;
   endcase
   round_shift=floor_value+$signed({31'd0,round_up});
  end
 endfunction
 reg[2:0]state;reg[1:0]mode_snap;reg[2:0]ashift;reg[3:0]bshift;
 reg[3:0]shift_amount;
 reg signed[31:0]residual,velocity,raw_error,innovation,shifted_q,next_velocity;
 wire signed[31:0]shifted=round_shift(innovation,shift_amount);
 wire[31:0]error_abs=raw_error[31]?-raw_error:raw_error;
 wire signed[31:0]bounded_velocity=next_velocity>4194304?32'sd4194304:
                                     next_velocity< -4194304?-32'sd4194304:next_velocity;
 always @(posedge clk or negedge rst_n)
 if(!rst_n)begin state<=0;mode_snap<=0;ashift<=2;bshift<=5;shift_amount<=2;residual<=0;velocity<=0;
  raw_error<=0;innovation<=0;shifted_q<=0;next_velocity<=0;velocity_counts_q8<=0;result_valid<=0;end
 else begin
  result_valid<=0;
  if(clear)begin state<=0;residual<=0;velocity<=0;velocity_counts_q8<=0;end
  else case(state)
   0:if(sample_valid)begin
    if(delta_count>64 || delta_count< -64)begin residual<=0;velocity<=0;velocity_counts_q8<=0;result_valid<=1;end
    else begin
     raw_error<=residual+(delta_count<<<16)-velocity;mode_snap<=mode;
     ashift<=alpha_shift;bshift<=beta_shift;state<=1;
    end
   end
   1:begin
    if(mode_snap==2)begin
     if(error_abs<=32768)innovation<=round_shift(raw_error,4'd2);
     else innovation<=raw_error+(raw_error[31]?32'sd24576:-32'sd24576);
    end else innovation<=raw_error;
    shift_amount<={1'b0,ashift};state<=2;
   end
   2:begin
    shifted_q<=shifted;shift_amount<=bshift;state<=3;
   end
   3:begin residual<=raw_error-shifted_q;shifted_q<=shifted;state<=4;end
   4:begin next_velocity<=velocity+shifted_q;state<=5;end
   5:begin velocity<=bounded_velocity;velocity_counts_q8<=round_shift(bounded_velocity,4'd8);result_valid<=1;state<=0;end
   default:state<=0;
  endcase
 end
endmodule
