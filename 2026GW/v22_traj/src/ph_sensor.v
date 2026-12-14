// 合并 ADC 角度和编码器数据，输出观测状态及故障标志。
`include "rotary_defs.vh"
// L20 ADS1115 16-bit measurements; same CV observer and 1kHz control path.
// 编码器速度使用本次delta/CPR，不使用臂位置，所以转臂跨圈不报位置故障。
// Supervisor vetoes the bridge on sensor faults; no blind prediction in balance.
// 速度差分除以实际距上次有效采样的ms。>=6ms断档后先确认4帧连续、一致的角度，
// 再重置滤波/微分；单个帧头碰巧合法的错码不能直接重置控制状态。
module ph_sensor #(parameter integer CLK_HZ=50000000)(
 input wire clk,rst_n,tick,cfg_changed,allow_blind,swing_active,input wire[`CFG_BITS-1:0]cfg,
 input wire enc_a,enc_b,adc_alrt,inout wire adc_scl,adc_sda,output wire adc_addr,
 output wire [287:0] sensor_diagnostic,output reg measurement_new,prediction_only,
 output reg data_valid,sample_accepted,output reg[31:0]sequence_number,
 output reg[15:0]adc_raw,output reg signed[31:0]alpha,alpha_velocity,arm_velocity,raw_angle,
 output wire signed[31:0]encoder_position,encoder_delta,
 output wire[7:0]faults,output wire ready,output reg gap);
 function[31:0]mag;input signed[31:0]v;begin mag=v[31]?-v:v;end endfunction
 function signed[31:0]wrap;input signed[31:0]v;begin wrap=v>18000?v-36000:(v< -18000?v+36000:v);end endfunction
 
 wire adc_valid,adc_error;wire[15:0]adc_data;wire[31:0]adc_samples,adc_errors,adc_alerts;
 ads1115_a0 #(.CLK_HZ(CLK_HZ)) adc(.clk(clk),.rst_n(rst_n),.scl(adc_scl),.sda(adc_sda),
  .addr(adc_addr),.alrt(adc_alrt),.raw(adc_data),.valid(adc_valid),.bus_fault(adc_error),
  .sample_count(adc_samples),.error_count(adc_errors),.alert_count(adc_alerts));
 reg[15:0]code;reg have_code,measurement_dirty,measurement_snap;
 reg[31:0]adc_age,predicted_steps,measured_steps;reg[3:0]tick_delay;
 wire probe_tick=tick_delay==8;
 wire observation_tick=probe_tick && have_code;
 wire[31:0]illegal;wire enc_valid;
 wire adc_stale=adc_age>=CLK_HZ/1000*6;
 // Delay the sensor launch 160ns so this tick's encoder delta is available.
 // A conversion is consumed once; repeated control ticks are prediction only.
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin code<=0;have_code<=0;measurement_dirty<=0;adc_age<=32'hffffffff;tick_delay<=0;end
  else begin
   if(tick)tick_delay<=4'd1;else if(tick_delay==4'd8)tick_delay<=4'd0;else if(tick_delay!=0)tick_delay<=tick_delay+4'd1;
   if(adc_age!=32'hffffffff)adc_age<=adc_age+1'b1;
   if(probe_tick)measurement_dirty<=0;
   if(adc_valid)begin code<=adc_data;have_code<=1;measurement_dirty<=1;adc_age<=0;end
  end
 end
 reg[3:0]warm;
 reg[6:0]blind_ms;reg blind_step;
 // Predict ONLY a geometrically expected rail crossing while SWING is active.
 // Real missing conversions/I2C/encoder faults, low-speed rails, a long blind
 // interval and all CATCH/BALANCE rails still fail closed.
 wire outward_rail=(alpha>16000 && alpha_velocity>10000) || (alpha< -16000 && alpha_velocity< -10000);
 wire expected_rail=allow_blind && warm>=4 && cfg[`P_BLINDMS*32+:32]!=0 &&
      blind_ms<cfg[`P_BLINDMS*32+:32] && mag(alpha)>15500 && mag(alpha_velocity)>=10000 &&
      (blind_ms!=0 || outward_rail);
 wire signed[31:0]rejoin_error=wrap(p_angle-alpha);
 assign sensor_diagnostic={{25'd0,blind_ms},measured_steps,predicted_steps,adc_age,adc_alerts,
                           adc_errors,adc_samples,{16'd0,code},32'h41445316};
 quadrature_encoder enc(.clk(clk),.rst_n(rst_n),.enc_a(enc_a),.enc_b(enc_b),.sample_tick(tick),
 .position(encoder_position),.delta_count(encoder_delta),.sample_valid(enc_valid),.invalid_count(illegal),.invalid_pulse());
 // Count-domain prediction runs at every encoder tick, even between ADC frames.
 wire signed[31:0]encoder_velocity_q8;
 ph_encoder_velocity encoder_filter(.clk(clk),.rst_n(rst_n),.clear(cfg_changed),
 .sample_valid(enc_valid),.delta_count(encoder_delta),.mode(cfg[`P_EFILT*32+:2]),
 .alpha_shift(cfg[`P_EASHIFT*32+:3]),.beta_shift(cfg[`P_EBSHIFT*32+:4]),
 .velocity_counts_q8(encoder_velocity_q8),.result_valid());
 reg[4:0]state;reg[7:0]frame_fault,last_fault;
 localparam integer PROBE_TIMEOUT=CLK_HZ/1000*3;
 reg[31:0]probe_age;
 reg probe_contiguous;
 reg[2:0]recovery_count;
 reg signed[31:0]recovery_prev,recovery_step;
 reg[31:0]age_cycles,elapsed_ms,dt,illegal_prev,numerator,denominator;
 reg div_start,aneg,wneg;wire[31:0]quotient;wire done,dzero;
 adc_unsigned_divider div(.clk(clk),.rst_n(rst_n),.start(div_start),.numerator(numerator),.denominator(denominator),.quotient(quotient),.busy(),.done(done),.divide_by_zero(dzero));
 reg[15:0]raw_snap;reg signed[31:0]delta_snap,raw_prev,p_angle,w_q,step,diff_q,w_raw,w_next;
 // ADC geometry is fixed by the supplied ADS1115 range. Keep all 16 raw bits.
 wire[15:0]amin=cfg[`P_AMIN*32+:16],amax=cfg[`P_AMAX*32+:16];
 wire[15:0]clamped=code[15] || code<amin?amin:(code>amax?amax:code);
 wire[31:0]delta_magnitude=mag(delta_snap);
 reg[14:0]w_magnitude;reg signed[31:0]encoder_v_snap;
 wire[31:0]encoder_v_abs=encoder_v_snap[31]?-encoder_v_snap:encoder_v_snap;
 reg[15:0]clamped_snap;reg signed[17:0]adc_diff;reg[16:0]adc_magnitude;reg[15:0]span_snap;
 wire[17:0]adc_abs=adc_diff[17]?-adc_diff:adc_diff;
 wire signed[31:0]observer_velocity,observer_measurement;wire observer_valid;
 // dt is captured dozens of clocks before the step check. Register its fixed
 // scale here; state4 sees the identical value without a multiply->compare CE.
 reg[31:0]step_allow;reg[3:0]raw_age_ms;
 // Raw-angle steps span ADC conversions, including prediction-only ticks.
 always @(posedge clk or negedge rst_n)
  if(!rst_n)raw_age_ms<=1;
  else if(cfg_changed || (state==20 && frame_fault==0 && observer_valid && measurement_snap))raw_age_ms<=0;
  else if(tick && raw_age_ms<15)raw_age_ms<=raw_age_ms+1'b1;
 always @(posedge clk or negedge rst_n)
  if(!rst_n)step_allow<=1000;else step_allow<=(raw_age_ms==0?32'd1:{28'd0,raw_age_ms})*(swing_active?2000:1000);
 wire reseed=warm==0 || dt>=6;
 // Predict the next age comparison, including both existing counter resets.
 // This is cycle-exact to age_cycles>=threshold, not an extra timeout delay.
 reg aged_out;
 always @(posedge clk or negedge rst_n)
  if(!rst_n)aged_out<=0;
  else if(cfg_changed || (state==20 && frame_fault==0 && observer_valid))aged_out<=0;
  else aged_out<=age_cycles>=CLK_HZ/1000*6-1;
 assign faults=last_fault | ((aged_out || adc_stale)?8'h01:8'h00) | (adc_error?8'h08:8'h00);
 assign ready=warm>=4 && faults==0;
 ph_alpha_beta #(.ASYNC_ADC(1)) observer(.clk(clk),.rst_n(rst_n),.clear(cfg_changed),
  .measurement_fresh(measurement_snap),.robust_enable(1'b1),.measurement_cdeg(observer_measurement),
  .sample_valid(state==16 && frame_fault==0),.angle_cdeg(p_angle),.elapsed_ms(dt),
  .alpha_q10(cfg[`P_ABALPHA*32+:32]),.beta_q10(cfg[`P_ABBETA*32+:32]),.gate_cdeg(cfg[`P_KE*32+:32]),
  .velocity_cdeg_s(observer_velocity),.result_valid(observer_valid));
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin state<=0;frame_fault<=0;last_fault<=0;warm<=0;age_cycles<=0;elapsed_ms<=0;dt<=1;illegal_prev<=0;
   probe_age<=PROBE_TIMEOUT;probe_contiguous<=0;recovery_count<=0;recovery_prev<=0;recovery_step<=0;
   numerator<=0;denominator<=1;div_start<=0;aneg<=0;wneg<=0;raw_snap<=0;delta_snap<=0;
   raw_prev<=0;p_angle<=0;w_q<=0;step<=0;diff_q<=0;w_raw<=0;w_next<=0;
   w_magnitude<=0;encoder_v_snap<=0;clamped_snap<=0;adc_diff<=0;adc_magnitude<=0;span_snap<=0;
   measurement_new<=0;prediction_only<=0;measurement_snap<=0;predicted_steps<=0;measured_steps<=0;data_valid<=0;sample_accepted<=0;sequence_number<=0;adc_raw<=0;alpha<=0;alpha_velocity<=0;arm_velocity<=0;raw_angle<=0;gap<=0;blind_ms<=0;blind_step<=0;
  end else begin
   data_valid<=0;sample_accepted<=0;div_start<=0;
   if(age_cycles<32'hffffffff)age_cycles<=age_cycles+1'b1;
   if(probe_age<PROBE_TIMEOUT)probe_age<=probe_age+1'b1;
   if(tick && elapsed_ms<1000)elapsed_ms<=elapsed_ms+1'b1;
   if(cfg_changed)begin state<=0;warm<=0;elapsed_ms<=0;age_cycles<=0;last_fault<=0;
    probe_age<=PROBE_TIMEOUT;probe_contiguous<=0;recovery_count<=0;blind_ms<=0;end
   else begin
    if(observation_tick && state!=0)frame_fault[4]<=1;
    case(state)
     0:if(observation_tick)begin
      blind_step<=0;
      measurement_snap<=measurement_dirty;
      if(measurement_dirty)begin probe_contiguous<=probe_age<PROBE_TIMEOUT;probe_age<=0;end
      frame_fault<=((code[15] || {1'b0,code}<={1'b0,amin}+17'd52 || {1'b0,code}+17'd52>={1'b0,amax})?8'h02:0) | (adc_stale?8'h01:0) | (adc_error?8'h08:0) |
         ((illegal-illegal_prev)>cfg[`P_ENCERR*32+:32]?8'h20:0) | (mag(encoder_delta)>64?8'h80:0);
      raw_snap<=code;gap<=code[15] || code<=amin+52 || {16'd0,code}+52>=amax;illegal_prev<=illegal;delta_snap<=encoder_delta;
      encoder_v_snap<=encoder_velocity_q8;
      dt<=elapsed_ms==0?1:elapsed_ms;clamped_snap<=clamped;span_snap<=cfg[`P_SPAN*32+:16];
      denominator<={16'd0,amax}-{16'd0,amin};state<=17;
     end
     // 17..19拆开原来的配置比较->减法->绝对值->乘法24ns长路径。
     17:begin adc_diff<=$signed({2'b0,clamped_snap})-$signed({2'b0,cfg[`P_ZERO*32+:16]});state<=18;end
     18:begin adc_magnitude<=adc_abs[16:0];aneg<=adc_diff[17]^cfg[`P_ADIR*32+31];state<=19;end
     19:begin numerator<=adc_magnitude*span_snap;state<=1;end
     1:begin div_start<=1;state<=2;end
     2:if(done)begin p_angle<=wrap(aneg?-$signed(quotient):$signed(quotient));if(dzero)frame_fault[3]<=1;state<=3;end
     3:begin step<=wrap(p_angle-raw_prev);recovery_step<=wrap(p_angle-recovery_prev);state<=4;end
     4:begin
      if(frame_fault==8'h02 && expected_rail && dt<6)begin
       frame_fault<=0;measurement_snap<=0;blind_step<=1;
      end else if(blind_ms!=0 && frame_fault==0 && measurement_snap && dt<6)begin
       // Rejoin near the predicted circular angle, not the stale pre-gap raw.
       if(mag(rejoin_error)>500)frame_fault[2]<=1;
      end else if(warm!=0 && dt>=6)begin
       // Quarantine cannot update raw_prev, angle_q, observer, or control.
       // A missing conversion, illegal header/rail/encoder, or a >10deg raw
       // inter-frame jump restarts the streak. Arithmetic uses circular angles.
       if(!measurement_snap)frame_fault[2]<=1;
       else if(frame_fault!=0)recovery_count<=0;
       else begin
        recovery_prev<=p_angle;
        if(recovery_count==0 || !probe_contiguous || mag(recovery_step)>1000)begin
         recovery_count<=1;frame_fault[2]<=1;
        end else if(recovery_count<3)begin recovery_count<=recovery_count+1'b1;frame_fault[2]<=1;end
        else recovery_count<=0;
       end
      end else begin
       recovery_count<=0;
       if(measurement_snap && warm!=0 && mag(step)>step_allow)frame_fault[2]<=1;
      end
      state<=5;
     end
     5:begin
      if(cfg[`P_EFILT*32+:2]==0)w_magnitude<=delta_magnitude>64?15'd16384:{delta_magnitude[6:0],8'd0};
      else w_magnitude<=encoder_v_abs>16384?15'd16384:encoder_v_abs[14:0];
      state<=11;
     end
     11:begin numerator<=w_magnitude*32'd140625;
      denominator<=cfg[`P_CPR*32+:32];
      wneg<=(cfg[`P_EFILT*32+:2]==0?delta_snap[31]:encoder_v_snap[31])^cfg[`P_EDIR*32+31];state<=12;end
     12:begin div_start<=1;state<=13;end
     13:if(done)begin w_raw<=wneg?-$signed(quotient):$signed(quotient);if(dzero)frame_fault[3]<=1;state<=14;end
     14:begin
      if(mag(w_raw)>cfg[`P_ARV*32+:32])frame_fault[7]<=1;
      diff_q<=(w_raw<<<8)-w_q;state<=15;
     end
     15:begin w_next<=reseed?0:(cfg[`P_EFILT*32+:2]==0?w_q+(diff_q>>>cfg[`P_VSHIFT*32+:3]):w_raw<<<8);state<=16;end
     16:state<=20;
     20:if(frame_fault!=0 || observer_valid)begin
      // Do not count a candidate that fails a later divider/velocity check.
      if((frame_fault & 8'hfb)!=0)recovery_count<=0;
      measurement_new<=measurement_snap;prediction_only<=!measurement_snap;last_fault<=frame_fault;adc_raw<=raw_snap;raw_angle<=p_angle;data_valid<=1;sequence_number<=sequence_number+1'b1;
      if(frame_fault==0)begin
       if(blind_step)begin if(blind_ms<127)blind_ms<=blind_ms+1'b1;end
       else if(measurement_snap)blind_ms<=0;
       alpha<=observer_measurement;alpha_velocity<=observer_velocity;arm_velocity<=w_next>>>8;w_q<=w_next;
       if(measurement_snap)raw_prev<=p_angle;age_cycles<=0;elapsed_ms<=0;
       if(measurement_snap)begin if(warm<15)warm<=warm+1'b1;measured_steps<=measured_steps+1'b1;end
       else predicted_steps<=predicted_steps+1'b1;sample_accepted<=1;
      end
      state<=0;
     end
     default:begin state<=0;last_fault<=8'h10;end
    endcase
   end
  end
 end
endmodule
