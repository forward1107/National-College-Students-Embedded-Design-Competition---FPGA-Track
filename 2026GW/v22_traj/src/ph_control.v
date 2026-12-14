// 负责起摆、捕获和平衡状态切换，并决定电机使能与控制输出。
`include "rotary_defs.vh"
// V22: bidirectional local energy swing -> LQR catch -> fixed-origin LQR.
// First RUN requires D11. AUTO recovers from a fall without a rest/RETRYMS wait.
// Catch and balance share one controller; confirming capture never resets duty.
module ph_control(
 input wire clk,rst_n,tick,start,stop,cycle_mode,mode_write,ready,fresh,pid_changed,clear_warnings,
 input wire[2:0]mode_value,input wire[`CFG_BITS-1:0]cfg,
 input wire sample_valid,drive_negative,energy_overrun,
 input wire signed[31:0]applied_feedback,position_error,arm_position,
 input wire signed[31:0]angle,velocity,arm_velocity,deficit,start_error,start_velocity,
 output reg running,output wire[2:0]selected,output reg[2:0]phase,
 output wire signed[31:0]duty,output wire motor_enable,
 output wire signed[31:0]observe_speed_ref,observe_offset,observe_inner,observe_integral,observe_position_term,
 output wire observe_speed_active,output wire saturated,output wire[31:0]warnings,output reg[7:0]start_denied,
 output wire position_reference_enable,output reg position_reanchor,output wire lqr_position_limited,
 output wire[31:0]energy_percent,output reg converged);
 function[31:0]mag;input signed[31:0]v;begin mag=v[31]?-v:v;end endfunction
 // Register magnitudes before supervisor comparisons. This splits the
 // sensor wrap/subtract -> abs -> compare -> state path at 50MHz.
 // Delay only supervisor sample acceptance by two 20ns clocks; LQR keeps its
 // original 1ms sample timing. Inputs remain coherent until the next frame.
 reg supervisor_pending,supervisor_sample;reg[31:0]angle_mag,velocity_mag,arm_v_mag,position_mag,start_mag,start_v_mag;
 always @(posedge clk or negedge rst_n)
 if(!rst_n)begin supervisor_pending<=0;supervisor_sample<=0;angle_mag<=0;velocity_mag<=0;arm_v_mag<=0;position_mag<=0;start_mag<=0;start_v_mag<=0;end
 else begin supervisor_pending<=sample_valid;supervisor_sample<=supervisor_pending;angle_mag<=mag(angle);velocity_mag<=mag(velocity);arm_v_mag<=mag(arm_velocity);
  position_mag<=mag(position_error);start_mag<=mag(start_error);start_v_mag<=mag(start_velocity);end
 reg[2:0]retry_count;reg kick_allowed;
 reg[15:0]phase_ms,settle_ms;reg[5:0]capture_count;reg[6:0]fall_count;reg[4:0]recovery_count;
 reg kick_negative,balance_start;reg[31:0]supervisor_warn;
 reg drive_gate,balance_stop,balance_start_d,balance_sample;
 reg signed[31:0]handoff_duty;
 wire near_up_next=start_mag<=cfg[`P_CAPA*32+:32] && start_v_mag<=cfg[`P_CAPV*32+:32]
              && arm_v_mag<=cfg[`P_CAPW*32+:32];
 wire near_catch_next=start_mag<=cfg[`P_BRAKEA*32+:32] && start_v_mag<=cfg[`P_BRAKEV*32+:32]
                && (near_up_next || start_error[31]!=start_velocity[31]);
 reg near_up,near_catch,catch_outside,balance_outside,settled;
 wire balance_running,balance_enable,balance_sat,balance_active;
 wire signed[31:0]balance_duty,swing_duty,balance_offset,balance_inner;
 wire[31:0]balance_warn;wire[7:0]balance_denied;
 wire swing_done,swing_overrun,swing_sat;
 // The EC11 target is a balance-position command.  During energy swing-up it
 // must not become a multi-turn arm servo. Keep a measured-position anchor
 // at the beginning of every swing attempt instead: only arm drift generated
 // during that attempt is corrected.  The full absolute position error is
 // admitted again in CATCH/BALANCE, where the LQR position term returns the
 // arm to the operator-selected target.
 reg signed[31:0]swing_position_anchor;
 // arm_position is bounded by ph_motion_reference;
 // the swing actuator applies its own ±120000 cdeg clamp before the gain MAC.
 // Keeping this local difference at 32 bits avoids a wide comparator on the
 // high-rate swing path while retaining the physically relevant range.
 wire signed[31:0]swing_position_local=swing_position_anchor-arm_position;
 wire signed[31:0]swing_position_error=(phase==`M_SWING)?swing_position_local:position_error;
 wire swinging=running && phase==`M_SWING && ready && fresh && !stop;
 wire lqr_phase=phase==`M_CATCH || phase==`M_BALANCE;
 wire balancing=running && lqr_phase && ready && fresh && !stop;
 // Kick only a slow hanging launch; moving recovery uses its measured energy.
 wire slow_hanging=angle_mag>=15000 && velocity_mag<=3000 && arm_v_mag<=3000;
 wire kick_active=kick_allowed && phase_ms<cfg[`P_KICKMS*32+:32] && angle_mag>9000;
 wire settled_next=angle_mag<=cfg[`P_SETA*32+:32] && velocity_mag<=cfg[`P_SETV*32+:32]
           && arm_v_mag<=cfg[`P_SETW*32+:32] && position_mag<=cfg[`P_SETP*32+:32]
           && !balance_sat && !lqr_position_limited;
 // Split configuration comparison from counter/state updates. These flags
 // align with supervisor_sample and do not add a control-frame delay.
 always @(posedge clk or negedge rst_n)
 if(!rst_n)begin near_up<=0;near_catch<=0;catch_outside<=0;balance_outside<=0;settled<=0;end
 else begin
  near_up<=near_up_next;near_catch<=near_catch_next;settled<=settled_next;
  catch_outside<=angle_mag>cfg[`P_BRAKEA*32+:32]+1500;
  balance_outside<=angle_mag>cfg[`P_EXIT*32+:32];
 end
 assign selected=3'd0;
 always @(posedge clk or negedge rst_n)
 if(!rst_n)begin drive_gate<=0;balance_stop<=1;balance_start_d<=0;balance_sample<=0;end
 else begin
  // Register the complete internal bridge permit, keeping high-fanout RUN
  // out of the pad path. Sample stop here too so its release cannot cause
  // a one-clock re-enable after D11 clears RUN. The direct stop gate remains.
  drive_gate<=running && !stop && ready && fresh && (phase==`M_SWING || lqr_phase);balance_stop<=!balancing;
  balance_start_d<=balance_start;balance_sample<=sample_valid && balancing;
 end
 assign motor_enable=rst_n && !stop && drive_gate;
 assign duty=motor_enable?(lqr_phase?balance_duty:swing_duty):32'sd0;
 // Keep the D11 encoder origin for the entire session. A fall only captures
 // swing_position_anchor; it must never redefine the balance origin.
 assign position_reference_enable=running;
 assign observe_speed_ref=0;assign observe_speed_active=balancing && balance_active;
 assign observe_offset=balancing?balance_offset:swing_duty;assign observe_inner=angle;
 assign saturated=lqr_phase?balance_sat:swing_sat;
 assign warnings=balance_warn|supervisor_warn|(swing_overrun?32'h40000:32'd0);
 ph_swing swing(.clk(clk),.rst_n(rst_n),.enable(swinging),.sample_valid(sample_valid),
  .kick_active(kick_active),.kick_negative(kick_negative),.cfg(cfg),.angle(angle),.velocity(velocity),.arm_velocity(arm_velocity),.position_error(swing_position_error),
  .duty(swing_duty),.energy_percent(energy_percent),.result_valid(swing_done),.overrun(swing_overrun),.saturated(swing_sat));
 ph_lqr_balance balance(.clk(clk),.rst_n(rst_n),.start(balance_start_d),.stop(balance_stop),
  .catching(phase==`M_CATCH),.initial_duty(handoff_duty),
  .cycle_mode(1'b0),.mode_write(1'b0),.mode_value(3'd1),.ready(ready),.fresh(fresh),.pid_changed(pid_changed),.clear_warnings(clear_warnings),
  .cfg(cfg),.sample_valid(balance_sample),.drive_negative(1'b0),.energy_overrun(1'b0),
  .applied_feedback(applied_feedback),.position_error(position_error),.angle(angle),.velocity(velocity),.arm_velocity(arm_velocity),
  .deficit(32'sd0),.start_error(start_error),.start_velocity(start_velocity),.running(balance_running),.selected(),.phase(),
  .duty(balance_duty),.motor_enable(balance_enable),.observe_speed_ref(),.observe_offset(balance_offset),.observe_inner(balance_inner),
  .observe_integral(observe_integral),.observe_position_term(observe_position_term),.observe_speed_active(balance_active),
  .saturated(balance_sat),.warnings(balance_warn),.start_denied(balance_denied),.position_reference_enable(),.lqr_position_limited(lqr_position_limited));
 always @(posedge clk or negedge rst_n)
 if(!rst_n)begin
  running<=0;phase<=`M_IDLE;phase_ms<=0;capture_count<=0;fall_count<=0;recovery_count<=0;
  kick_negative<=0;kick_allowed<=0;position_reanchor<=0;balance_start<=0;supervisor_warn<=0;start_denied<=0;handoff_duty<=0;settle_ms<=0;converged<=0;retry_count<=0;
  swing_position_anchor<=0;
 end else if(stop)begin
  running<=0;phase<=`M_IDLE;phase_ms<=0;capture_count<=0;fall_count<=0;recovery_count<=0;balance_start<=0;start_denied<=0;
  settle_ms<=0;converged<=0;kick_allowed<=0;position_reanchor<=0;
  swing_position_anchor<=0;
 end else begin
  balance_start<=0;position_reanchor<=0;
  if(clear_warnings)supervisor_warn<=0;
  if(start && !running)begin
   if(!ready || !fresh)start_denied<=2;
   else begin
    running<=1;phase<=`M_SWING;phase_ms<=0;capture_count<=0;fall_count<=0;recovery_count<=0;
    retry_count<=0;kick_allowed<=slow_hanging;kick_negative<=cfg[`P_KICKDIR*32+:32]==0?start_error[31]:cfg[`P_KICKDIR*32+31];start_denied<=0;settle_ms<=0;converged<=0;
    // Use measured arm position alone: EC11 changes must not enter the
    // energy-swing position feedback, even on the first frame after D11.
    swing_position_anchor<=arm_position;
   end
  end
  if(running)begin
   if(tick && phase_ms<16'd65535)phase_ms<=phase_ms+1'b1;
   if(phase!=`M_BALANCE || !ready || !fresh)begin settle_ms<=0;converged<=0;end
   else if(supervisor_sample)begin
    if(!settled)begin settle_ms<=0;converged<=0;end
    else if(settle_ms>=cfg[`P_SETMS*32+:32]-1)converged<=1;
    else settle_ms<=settle_ms+1'b1;
   end
   if(!ready || !fresh)begin
    if(phase==`M_BALANCE)position_reanchor<=1;
    if(phase!=`M_FAULT)kick_negative<=!kick_negative;
    phase<=`M_FAULT;phase_ms<=0;capture_count<=0;fall_count<=0;recovery_count<=0;
   end else case(phase)
    `M_SWING:begin
     if(supervisor_sample && near_catch)begin
      phase<=`M_CATCH;balance_start<=1;handoff_duty<=swing_duty;phase_ms<=0;capture_count<=0;fall_count<=0;
     end else if(tick && phase_ms>=cfg[`P_SWMS*32+:32])begin
      phase<=`M_ARMED;phase_ms<=0;kick_negative<=!kick_negative;supervisor_warn[19]<=1;
     end
    end
    `M_CATCH:begin
     if(supervisor_sample && balance_running)begin
      if(near_up)begin
       if(capture_count+1>=cfg[`P_CAPMS*32+:32])begin
        phase<=`M_BALANCE;phase_ms<=0;capture_count<=0;fall_count<=0;
       end else capture_count<=capture_count+1'b1;
      end else capture_count<=0;
      if(catch_outside)begin
       if(fall_count>=9)begin phase<=cfg[`P_AUTO*32]?`M_SWING:`M_ARMED;phase_ms<=0;capture_count<=0;fall_count<=0;kick_allowed<=0;
        if(cfg[`P_AUTO*32])swing_position_anchor<=arm_position;
       end
       else fall_count<=fall_count+1'b1;
      end else fall_count<=0;
     end
     if(tick && phase_ms>=cfg[`P_CATCHMS*32+:32])begin
      phase<=cfg[`P_AUTO*32]?`M_SWING:`M_ARMED;phase_ms<=0;capture_count<=0;fall_count<=0;kick_allowed<=0;supervisor_warn[20]<=1;
      if(cfg[`P_AUTO*32])swing_position_anchor<=arm_position;
     end
    end
    `M_BALANCE:if(supervisor_sample)begin
     if(balance_outside)begin
      if(fall_count+1>=cfg[`P_EXITMS*32+:32])begin
       phase<=cfg[`P_AUTO*32]?`M_SWING:`M_ARMED;phase_ms<=0;capture_count<=0;fall_count<=0;
       kick_allowed<=slow_hanging;kick_negative<=cfg[`P_KICKDIR*32+:32]==0?angle[31]:cfg[`P_KICKDIR*32+31];
       position_reanchor<=1;retry_count<=0;settle_ms<=0;converged<=0;
       if(cfg[`P_AUTO*32])swing_position_anchor<=arm_position;
      end else fall_count<=fall_count+1'b1;
     end else fall_count<=0;
    end
    `M_ARMED:if(tick && phase_ms>=cfg[`P_RETRYMS*32+:32])begin
     if(retry_count<cfg[`P_RETRIES*32+:32])begin
      retry_count<=retry_count+1'b1;kick_allowed<=slow_hanging;phase<=`M_SWING;phase_ms<=0;capture_count<=0;fall_count<=0;
      swing_position_anchor<=arm_position;
     end else begin running<=0;phase<=`M_IDLE;phase_ms<=0;end
    end
    `M_FAULT:if(supervisor_sample)begin
     if(recovery_count>=19)begin phase<=cfg[`P_AUTO*32]?`M_SWING:`M_ARMED;phase_ms<=0;recovery_count<=0;kick_allowed<=slow_hanging;
      if(cfg[`P_AUTO*32])swing_position_anchor<=arm_position;
     end
     else recovery_count<=recovery_count+1'b1;
    end
    default:begin phase<=`M_ARMED;phase_ms<=0;end
   endcase
  end
 end
endmodule
