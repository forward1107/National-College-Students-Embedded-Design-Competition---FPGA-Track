`include "rotary_defs.vh"
// 顶层：连接传感器、上电标定、起摆与平衡控制、轨迹整形及显示通信。
// D11 首次按下启动；进入平衡后再次按下切换轨迹，再次按下返回位置保持。
// F10 短按请求停止，长按重新启动内部上电复位计数器。
// 传感器故障会关闭电机输出；串口丢失不会改变运行状态。
// 上电先采集 4096 个静止下垂样本，完成标定后等待按键启动。
// RTL 仿真验证逻辑时序，实机平衡效果以实际调试结果为准。
module test_lqr_AI_v22 #(
 parameter integer CLK_HZ=50000000,POR_CYCLES=65536,
 OLED_RST_LOW_MS=100,OLED_RST_HIGH_MS=10,STATIC_LOG2=12,
 KEY_DEBOUNCE_CYCLES=CLK_HZ/50,KEY_DOUBLE_CYCLES=CLK_HZ*3/10,
 MOTOR_REVERSAL_CYCLES=CLK_HZ/20000,MOTOR_WAKE_CYCLES=CLK_HZ/500,
 // EC11 每圈 20 格，每格对应 18.00°；方向由 ENC_REVERSE 指定。
 // ENC_TRIM_LIMIT_CDEG 保留接口兼容，当前目标累加器不做行程限幅。
 ENC_TRIM_STEP_CDEG=1800,ENC_TRIM_LIMIT_CDEG=0,
 ENC_DETENT_EDGES=4,ENC_REVERSE=1
)(
 input wire sys_clk,sys_rst_n,key_toggle_n,enc_a,enc_b,adc_alrt,uart_rx,
 inout wire adc_scl,adc_sda,output wire adc_addr,
 output wire uart_tx,oled_sclk,oled_sdin,oled_res,oled_dc,
 motor_in1,motor_in2,led_fault_n,led_run_n,
 input wire ui_enc_a,ui_enc_b,ui_enc_d
);
 // synthesis translate_off
 initial if(CLK_HZ!=50000000)$fatal(1,"LQ20 requires the real board 50MHz clock");
 // synthesis translate_on
 // 上电计数器显式初始化；F10 长按重新启动内部复位序列。
 reg[31:0]por=0;reg[2:0]release_reset=0;
 wire key_stop_pulse,key_reset_pulse;
 // F10 是板上 KEY1；长按产生单拍复位请求，重新启动上电计数器。
 ph_key_mode #(.CLK_HZ(CLK_HZ)) key1(.clk(sys_clk),.rst_n(1'b1),.key_n(sys_rst_n),
  .stop_pulse(key_stop_pulse),.reset_pulse(key_reset_pulse));
 always @(posedge sys_clk)
  if(key_reset_pulse)begin por<=0;release_reset<=0;end
  else if(por<POR_CYCLES)begin por<=por+1'b1;release_reset<=0;end
  else release_reset<={release_reset[1:0],1'b1};
 wire rst_n=release_reset[2];
 reg[31:0]tick_counter;wire tick=tick_counter==CLK_HZ/1000-1;
 always @(posedge sys_clk or negedge rst_n)
  if(!rst_n)tick_counter<=0;else tick_counter<=tick?0:tick_counter+1'b1;
 // 1 ms 节拍分别寄存到传感器、参考与控制等模块，降低单根节拍线的扇出。
 reg tick_sensor,tick_motion,tick_live,tick_control,tick_time;
 always @(posedge sys_clk or negedge rst_n)
  if(!rst_n)begin
   tick_sensor<=0;tick_motion<=0;tick_live<=0;tick_control<=0;tick_time<=0;
  end else begin
   tick_sensor<=tick;tick_motion<=tick;tick_live<=tick;
   tick_control<=tick;tick_time<=tick;
  end
 wire[`CFG_BITS-1:0]cfg,live_cfg;wire cfg_changed,pid_changed,stop_cmd,clear_warnings,mode_write;
 wire[2:0]mode_value,selected;wire[2:0]phase;wire running,motor_enable;
 wire start_key,cycle_key,key_stop;
 ph_button #(.DEBOUNCE_CYCLES(KEY_DEBOUNCE_CYCLES),.DOUBLE_CYCLES(KEY_DOUBLE_CYCLES)) button(
 .clk(sys_clk),.rst_n(rst_n),.key_n(key_toggle_n),.running(running),.cancel(stop_cmd),
 .start_pulse(start_key),.cycle_pulse(cycle_key),.stop_fast(key_stop));
 wire signed[31:0]target,error;
 wire converged;
 wire frame_valid,accepted,sensor_ready,gap,measurement_new,prediction_only;wire[7:0]sensor_faults;
 wire[31:0]seq;wire[15:0]adc_raw;wire[287:0]sensor_diagnostic;
 wire signed[31:0]alpha,av,armv,raw_angle,enc_position,enc_delta;
 wire ui_next,ui_prev,ui_press;
 wire user_start;
 wire signed[31:0]arm_target_offset;
 ec11_input #(.CLK_FREQ(CLK_HZ),.ROTARY_FILTER_US(400),.BUTTON_FILTER_US(1000),
  .DETENT_EDGES(ENC_DETENT_EDGES),.REVERSE(ENC_REVERSE)) user_encoder(
  .clk(sys_clk),.rst_n(rst_n),.a(ui_enc_a),.b(ui_enc_b),.d(ui_enc_d),
  .next_pulse(ui_next),.prev_pulse(ui_prev),.press_pulse(ui_press));
 // 停止时按 EC11 启动；平衡时按下才提交目标，单独旋转不会改变当前目标。
 assign user_start=ui_press;
 balance_position_trim #(.STEP_CDEG(ENC_TRIM_STEP_CDEG),.LIMIT_CDEG(ENC_TRIM_LIMIT_CDEG)) user_position(
 .clk(sys_clk),.rst_n(rst_n),.next_pulse(ui_next),.prev_pulse(ui_prev),.press_pulse(ui_press),
 .trim_cdeg(arm_target_offset));
 ph_sensor #(.CLK_HZ(CLK_HZ)) sensor(.clk(sys_clk),.rst_n(rst_n),.tick(tick_sensor),.cfg_changed(cfg_changed),.cfg(live_cfg),
 .swing_active(running && phase==`M_SWING),.allow_blind(running && phase==`M_SWING && (error>4500 || error< -4500)),
 .adc_scl(adc_scl),.adc_sda(adc_sda),.adc_addr(adc_addr),.adc_alrt(adc_alrt),.enc_a(enc_a),.enc_b(enc_b),
 .measurement_new(measurement_new),.prediction_only(prediction_only),
 .sensor_diagnostic(sensor_diagnostic),.data_valid(frame_valid),.sample_accepted(accepted),.sequence_number(seq),.adc_raw(adc_raw),
 .alpha(alpha),.alpha_velocity(av),.arm_velocity(armv),.raw_angle(raw_angle),
 .encoder_position(enc_position),.encoder_delta(enc_delta),.faults(sensor_faults),.ready(sensor_ready),.gap(gap));
 wire startup_pending,startup_ready,startup_restart,startup_ack;wire signed[31:0]startup_down;
 wire[351:0]startup_status;
 rotary_startup_calibration #(.STATIC_LOG2(STATIC_LOG2)) calibration(
 .clk(sys_clk),.rst_n(rst_n),.restart(startup_restart),.sample_valid(accepted&&measurement_new),.sensor_ready(sensor_ready),
 .gap(gap),.mode(running?phase:3'd0),.fault({24'd0,sensor_faults}),.calibration_enabled(cfg[`P_CAL*32]!=0),
 .max_span_cdeg(cfg[`P_CALSPAN*32+:32]),.raw_angle(raw_angle),.encoder_position(enc_position),.expected_down($signed(cfg[`P_DOWN*32+:32])),
 .apply_ack(startup_ack),.result_pending(startup_pending),.calibration_ready(startup_ready),
 .calibrated_down(startup_down),.status(startup_status));
wire reference_ready,upright_safe;
 rotary_reference reference(.clk(sys_clk),.rst_n(rst_n),.cfg_changed(cfg_changed),.cfg(live_cfg),
 .measured_angle(alpha),.target_angle(target),.angle_error(error),.upright_safe(upright_safe),.reference_ready(reference_ready));
 // upright_safe仅几何诊断，不是自动停车条件。CAL未完成或当前坏数据不能新启动。
 wire calibrated=startup_ready && cfg[`P_CAL*32] && reference_ready;
 wire fresh=sensor_ready && sensor_faults==0;
 wire good_sample=accepted && fresh && calibrated;
 wire energy_valid,energy_overrun,drive_negative;wire[31:0]energy_percent;
 wire signed[31:0]absolute_energy,energy_q14,deficit,a_snap,v_snap,t_snap,w_snap,d_snap;
 assign energy_valid=good_sample;assign energy_overrun=0;assign drive_negative=0;
 assign a_snap=error;assign v_snap=av;assign w_snap=armv;assign deficit=0;
 wire signed[31:0]applied_pwm;
 wire saturated,position_reference_enable,position_reanchor,lqr_position_limited;
 wire signed[31:0]position_origin,arm_relative,arm_reference,position_error,position_term;
 wire position_result,position_overrun;
 // 位置参考控制信号增加一级寄存；停车请求仍直接送到控制器和电机桥。
 reg motion_enable;reg signed[31:0]motion_speed_ref;
 // 每次 D11 启动固定一个平衡原点；倒下、捕获失败或传感器中断均不重置它。
 // 起摆使用独立的当前位置锚点，EC11 目标始终相对本次平衡原点。
 always @(posedge sys_clk or negedge rst_n)
  if(!rst_n)begin motion_enable<=0;motion_speed_ref<=0;end
  else begin
   motion_enable<=running && position_reference_enable;
   motion_speed_ref<=32'sd0;
  end
 ph_motion_reference motion_reference(.clk(sys_clk),.rst_n(rst_n),.sample_valid(tick_motion),
  .enable(motion_enable),.saturated(saturated),.clear_warnings(clear_warnings),
  .encoder_position(enc_position),.reference(motion_speed_ref),
  .target_offset(arm_target_offset),.target_commit(ui_press && running && phase==`M_BALANCE),
  .counts_per_turn(cfg[`P_CPR*32+:32]),.reverse_direction(cfg[`P_EDIR*32+31]),
  .origin(position_origin),.relative_position(arm_relative),.reference_position(arm_reference),
  .position_error(position_error),.result_valid(position_result),.overrun(position_overrun));
 // 由位置误差和当前相对位置还原已提交目标：target = error + arm_relative。
 wire signed[31:0] target_committed = position_error + arm_relative;
 // D11 首次按下启动；平衡后再按切换轨迹；尚未平衡时按下请求停车。
 reg  [1:0] demo_stage;      // 0 停止，1 位置保持，2 周期轨迹
 wire signed[31:0] ref_shaped;
 wire signed[31:0] ref_vel_obs;
 wire traj_busy;
 // stop_fast 是按住期间持续有效的电平；只取上升沿，避免一次按下多次切换。
 reg key_stop_d;
 always @(posedge sys_clk or negedge rst_n)
  if(!rst_n) key_stop_d <= 1'b0;
  else       key_stop_d <= key_stop;
 wire advance_req = key_stop && running && (phase==`M_BALANCE);
 wire advance     = advance_req && !key_stop_d;

 always @(posedge sys_clk or negedge rst_n)
  if(!rst_n)          demo_stage <= 2'd0;
  else if(!running)   demo_stage <= 2'd0;
  else if(advance)    demo_stage <= (demo_stage==2'd2) ? 2'd1 : 2'd2;
 wire [1:0] traj_mode = (demo_stage==2'd2) ? 2'd2 : 2'd1;
 ph_traj_ref traj(.clk(sys_clk),.rst_n(rst_n),.tick(tick_motion),
  .enable(running && phase==`M_BALANCE),
  .mode(traj_mode),
  .relock(ui_press && running && phase==`M_BALANCE),
  .target(target_committed),
  .ref_out(ref_shaped),.ref_vel(ref_vel_obs),.busy(traj_busy));
 // DIR 模式直接使用原位置误差；其他模式使用整形后的参考位置。
 wire signed[31:0] position_error_used = (traj_mode==2'd0) ? position_error
                                                           : (ref_shaped - arm_relative);
 wire signed[31:0]observe_speed_ref,observe_offset,observe_inner,observe_integral;wire observe_speed_active;
 wire signed[31:0]duty;wire[31:0]control_warnings;wire[7:0]start_denied;
 // 参数直通：串口写入后立即生效，不经过原先的渐变参数存储区。
 assign live_cfg = cfg;
 ph_control controller(.clk(sys_clk),.rst_n(rst_n),.tick(tick_control),.start(start_key|user_start),.stop((stop_cmd&&!running)||key_stop_pulse||(key_stop&&!advance_req)),
 .cycle_mode(cycle_key),.mode_write(mode_write&&!running),.mode_value(mode_value),.ready(calibrated&&fresh),.fresh(fresh),
 .pid_changed(pid_changed),.clear_warnings(clear_warnings),.cfg(live_cfg),.sample_valid(energy_valid&&fresh&&calibrated),
 .applied_feedback(cfg[`P_MDIR*32+31]?-applied_pwm:applied_pwm),.drive_negative(drive_negative),.energy_overrun(energy_overrun),.angle(a_snap),.velocity(v_snap),
 .arm_velocity(w_snap),.position_error(position_error_used),.arm_position(arm_relative),.deficit(deficit),.start_error(error),.start_velocity(av),.running(running),
 .converged(converged),.selected(selected),.phase(phase),.energy_percent(energy_percent),.duty(duty),.motor_enable(motor_enable),.saturated(saturated),
 .warnings(control_warnings),.start_denied(start_denied),
 .position_reference_enable(position_reference_enable),.position_reanchor(position_reanchor),.lqr_position_limited(lqr_position_limited),
 .observe_speed_ref(observe_speed_ref),.observe_offset(observe_offset),.observe_inner(observe_inner),
 .observe_integral(observe_integral),.observe_position_term(position_term),.observe_speed_active(observe_speed_active));
 // 告警只显示。CLEAR只清历史；当前仍异常时W不会被隐藏。第一帧前的等待不锁历史。
 reg[31:0]warning_history;reg seen;
 wire[31:0]current_warnings={24'd0,sensor_faults}|control_warnings|(position_overrun?32'h10000:32'd0);
 wire[31:0]warnings=current_warnings|warning_history;
 always @(posedge sys_clk or negedge rst_n)
  if(!rst_n)begin warning_history<=0;seen<=0;end else begin
   if(frame_valid)seen<=1;
   if(clear_warnings)warning_history<={24'd0,sensor_faults};
   else if(seen||frame_valid)warning_history<=warning_history|current_warnings;
  end
 wire blanking;
 wire[7:0]pwm_percent;wire[31:0]drop_count;// 遥测定时取样，与传感器接收及运行状态独立。
 reg[31:0]time_ms,accepted_count;
 always @(posedge sys_clk or negedge rst_n)
  if(!rst_n)begin time_ms<=0;accepted_count<=0;end else begin
   if(tick_time)time_ms<=time_ms+1'b1;if(accepted&&measurement_new)accepted_count<=accepted_count+1'b1;
  end
 wire[2:0]mode_number=selected+3'd1;
 wire[31:0]telemetry_status={4'd0,converged,prediction_only,lqr_position_limited,(cfg[`P_LQR*32] && phase==`M_BALANCE && position_reference_enable),start_denied,2'd0,phase,mode_number,blanking,gap,motor_enable,observe_speed_active,saturated,fresh,calibrated,running};
 wire[607:0]telemetry_data={energy_percent,applied_pwm,duty,observe_integral,observe_inner,observe_offset,ref_shaped, // 借用速度参考槽传输整形后的位置参考
  enc_position,armv,av,target,alpha,{16'd0,adc_raw},warnings,current_warnings,telemetry_status,accepted_count,seq,time_ms};
 ph_link #(.CLK_HZ(CLK_HZ)) link(.clk(sys_clk),.rst_n(rst_n),.uart_rx(uart_rx),.uart_tx(uart_tx),
 .effective_cfg(live_cfg),.diagnostic_data({position_origin,raw_angle,arm_reference,arm_relative,position_term,position_error}),
 .sensor_diagnostic(sensor_diagnostic),.telemetry_data(telemetry_data),.running(running),
 .startup_ready(startup_ready),.startup_pending(startup_pending),.startup_down(startup_down),.startup_status(startup_status),
 .startup_restart(startup_restart),.startup_apply_ack(startup_ack),.cfg(cfg),.cfg_changed(cfg_changed),.pid_changed(pid_changed),
 .stop(stop_cmd),.clear(clear_warnings),.mode_write(mode_write),.mode_value(mode_value),.pwm_percent(pwm_percent),.drop_count(drop_count));
 // 20kHz桥：千分比duty -> 2500计数/周期；绝对值、软件即时限幅、乘常数分拍。
 // 软件占空比上限立即生效；硬件限幅 80%，唤醒 2 ms，换向先制动。
 // 控制周期为 1 ms，PWM 周期为 2500 个时钟（20 kHz）。
 localparam integer PWM_PERIOD=CLK_HZ/20000;
 reg[31:0]duty_abs,limited_abs;reg duty_neg,limited_neg;reg signed[15:0]bridge_cmd;
 always @(posedge sys_clk or negedge rst_n)
  if(!rst_n)begin duty_abs<=0;limited_abs<=0;duty_neg<=0;limited_neg<=0;bridge_cmd<=0;end else begin
   duty_abs<=duty[31]?-duty:duty;duty_neg<=duty[31]^cfg[`P_MDIR*32+31];
   limited_abs<=duty_abs>cfg[`P_MAXPWM*32+:32]?cfg[`P_MAXPWM*32+:32]:duty_abs;limited_neg<=duty_neg;
   bridge_cmd<=limited_neg?-$signed((limited_abs[9:0]*16'd5)>>1):$signed((limited_abs[9:0]*16'd5)>>1);
  end
 wire b1,b2;wire signed[15:0]applied_counts;
 at8236_bridge #(.CLK_HZ(CLK_HZ),.PWM_HZ(20000),.MAX_DUTY(PWM_PERIOD*8/10),
 .WAKE_CYCLES(MOTOR_WAKE_CYCLES),.REVERSAL_CYCLES(MOTOR_REVERSAL_CYCLES)) bridge(
 .clk(sys_clk),.rst_n(rst_n),.enable(motor_enable),.duty_cmd(bridge_cmd),
 .in1(b1),.in2(b2),.applied_duty(applied_counts),.blanking(blanking));
 reg[15:0]feedback_abs,feedback_pm;reg feedback_neg,feedback_neg_d;reg signed[31:0]feedback_signed;
 always @(posedge sys_clk or negedge rst_n)
  if(!rst_n)begin feedback_abs<=0;feedback_pm<=0;feedback_neg<=0;feedback_neg_d<=0;feedback_signed<=0;end else begin
   feedback_abs<=applied_counts[15]?-applied_counts:applied_counts;feedback_neg<=applied_counts[15];feedback_neg_d<=feedback_neg;
   feedback_pm<=(feedback_abs*16'd2)/16'd5;
   feedback_signed<=feedback_neg_d?-$signed({16'd0,feedback_pm}):$signed({16'd0,feedback_pm});
  end
 assign applied_pwm=feedback_signed;
 // 电机引脚许可寄存一拍，缩短按键停车请求到输出寄存器的组合路径。
 // F10 长按复位内部控制逻辑；PWM 两路输出共同增加一拍延迟。
 reg motor_pad1,motor_pad2;
 always @(posedge sys_clk or negedge rst_n)
  if(!rst_n)begin motor_pad1<=0;motor_pad2<=0;end
  else begin motor_pad1<=motor_enable&&b1;motor_pad2<=motor_enable&&b2;end
 assign motor_in1=motor_pad1;
 assign motor_in2=motor_pad2;
 reg led_warn,led_run;
 always @(posedge sys_clk or negedge rst_n)
  if(!rst_n)begin led_warn<=1;led_run<=1;end else begin led_warn<=warnings==0;led_run<=!running;end
 assign led_fault_n=led_warn;assign led_run_n=led_run;
 ph_oled #(.CLK_HZ(CLK_HZ),.RST_LOW_MS(OLED_RST_LOW_MS),.RST_HIGH_MS(OLED_RST_HIGH_MS)) oled(
 .motor_reverse(cfg[`P_MDIR*32+31]),.encoder_reverse(cfg[`P_EDIR*32+31]),
 .clk(sys_clk),.rst_n(rst_n),.running(running),.calibrated(calibrated),.fresh(fresh),.lqr_enabled(cfg[`P_LQR*32]),.selected(selected),.phase(phase),
 .start_denied(start_denied),.warnings(warnings[15:0]),.energy_percent(energy_percent),.energy_target(cfg[`P_TARGET*32+:32]),
 .target_offset(arm_target_offset),
 .pwm_percent(pwm_percent),.alpha(alpha),.applied_pwm(applied_pwm),.oled_sclk(oled_sclk),.oled_sdin(oled_sdin),.oled_res(oled_res),.oled_dc(oled_dc));
endmodule


