`timescale 1ns/1ps
`include "rotary_defs.vh"
// Board-top integration with scripted sensor kinematics, not a plant model.
// Do not duplicate the target/origin logic in the fixture: check the real top,
// motion reference, EC11 accumulator, supervisor and LQR signal connections.
module tb_v22_position_hold;
 reg clk=0;always #10 clk=~clk;
 reg rst=0,t=0,sv=0,start=0,stop=0,next=0,prev=0,press=0,fresh=1;
 reg signed[31:0]enc=1000,a=0,v=0,w=0;
 tri1 scl,sda;wire addr,tx,os,oi,orr,od,m1,m2,lf,lr;
 test_lqr_AI_v22 #(.POR_CYCLES(4),.KEY_DEBOUNCE_CYCLES(8),.STATIC_LOG2(3)) dut(
 .sys_clk(clk),.sys_rst_n(rst),.key_toggle_n(1'b1),.enc_a(1'b0),.enc_b(1'b0),
 .adc_alrt(1'b1),.uart_rx(1'b1),.adc_scl(scl),.adc_sda(sda),.adc_addr(addr),.uart_tx(tx),
 .oled_sclk(os),.oled_sdin(oi),.oled_res(orr),.oled_dc(od),.motor_in1(m1),.motor_in2(m2),
 .led_fault_n(lf),.led_run_n(lr),.ui_enc_a(1'b1),.ui_enc_b(1'b1),.ui_enc_d(1'b1));
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task frame;begin
  t=1;cycles(1);t=0;cycles(100);sv=1;cycles(1);sv=0;cycles(250);
 end endtask
 task detents(input integer n);begin
  repeat(n<0?-n:n)begin next=n>0;prev=n<0;cycles(1);next=0;prev=0;cycles(1);end
 end endtask
 task fall_recover;begin
  a=3500;v=25000;w=5000;repeat(12)frame;
  if(dut.phase!=`M_SWING||!dut.running)$fatal(1,"fall did not immediately swing");
  if(dut.position_origin!=1000)$fatal(1,"fall changed the session origin");
  if(dut.controller.swing_position_local!=0)$fatal(1,"new swing is not locally anchored");
  // Knob commands during SWING must not create a position shove.
  detents(1);frame;
  if(dut.controller.swing_position_local!=0)$fatal(1,"knob leaked into energy-swing feedback");
  detents(-1);a=0;v=0;w=0;repeat(24)frame;
  if(dut.phase!=`M_BALANCE)$fatal(1,"recapture failed");
 end endtask
 integer i,expected;
 initial begin
  cycles(5);rst=1;cycles(30);
  force dut.tick=t;force dut.energy_valid=sv;
  force dut.calibrated=1'b1;force dut.fresh=fresh;
  force dut.start_key=start;force dut.key_stop=stop;
  force dut.error=a;force dut.av=v;force dut.armv=w;force dut.enc_position=enc;
 force dut.ui_next=next;force dut.ui_prev=prev;force dut.ui_press=press;
  start=1;cycles(1);start=0;repeat(24)frame;
  if(dut.phase!=`M_BALANCE||dut.position_origin!=1000)$fatal(1,"D11 launch/origin failed");
  // In BALANCE, the knob edits a pending target only. The arm must remain
  // still until the EC11 push switch commits that target.
  detents(1);repeat(3)frame;
  if(dut.arm_target_offset!=1800||dut.arm_reference!=0||dut.position_error!=0)
   $fatal(1,"balanced knob moved before commit trim=%0d ref=%0d err=%0d",dut.arm_target_offset,dut.arm_reference,dut.position_error);
  press=1;cycles(1);press=0;repeat(4)frame;
  if(dut.arm_reference!=1800||dut.position_error!=1800)
   $fatal(1,"balanced EC11 commit failed trim=%0d ref=%0d err=%0d",dut.arm_target_offset,dut.arm_reference,dut.position_error);
  detents(-1);repeat(3)frame;
  if(dut.arm_target_offset!=0||dut.arm_reference!=1800||dut.position_error!=1800)
   $fatal(1,"post-commit knob changed active target trim=%0d ref=%0d err=%0d",dut.arm_target_offset,dut.arm_reference,dut.position_error);
  press=1;cycles(1);press=0;repeat(4)frame;
  if(dut.arm_reference!=0||dut.position_error!=0)
   $fatal(1,"second EC11 commit failed ref=%0d err=%0d",dut.arm_reference,dut.position_error);
  // Repeated nonzero fall displacement, no EC11 command: the origin target
  // must never migrate, including motion between sensor/reference samples.
  for(i=0;i<12;i++)begin
   enc=1000+(i%2?210:-170);fall_recover;
   expected=-(enc-1000)*36000/1040;
   if(dut.arm_reference!=0||dut.position_error!=expected)
    $fatal(1,"zero target drifted after fall %0d ref=%0d err=%0d expected=%0d",i,dut.arm_reference,dut.position_error,expected);
   enc=1000;repeat(3)frame;
   if(dut.position_error!=0)$fatal(1,"original physical origin no longer has zero error");
  end
  enc=1800;frame;fresh=0;cycles(4);
  if(dut.phase!=`M_FAULT||dut.motor_enable)$fatal(1,"sensor fault veto failed");
  enc=1813;frame;fresh=1;repeat(48)frame;
  expected=-(enc-1000)*36000/1040;
  if(dut.phase!=`M_BALANCE||dut.position_origin!=1000||dut.arm_reference!=0||dut.position_error!=expected)
   $fatal(1,"sensor interruption changed the original balance target");
  // A ten-turn command remains exact through repeated falls; no modulo-
  // turn replacement and no new origin may silently erase the requested turns.
  detents(200);repeat(2)frame;
  if(dut.arm_target_offset!=360000||dut.arm_reference!=0)
   $fatal(1,"multi-turn target pending accumulation trim=%0d ref=%0d",dut.arm_target_offset,dut.arm_reference);
  press=1;cycles(1);press=0;repeat(4)frame;
  if(dut.arm_reference!=360000)$fatal(1,"multi-turn target commit");
  enc=11400;repeat(3)frame;
  if(dut.position_error!=0)$fatal(1,"ten-turn physical target mismatch");
  enc=11530;fall_recover;
  if(dut.arm_reference!=360000||dut.position_origin!=1000||dut.position_error!=-4500)
   $fatal(1,"multi-turn target moved on recovery");
  detents(-400);repeat(2)frame;
  if(dut.arm_target_offset!=-360000||dut.arm_reference!=360000)
   $fatal(1,"reverse target pending accumulation trim=%0d ref=%0d",dut.arm_target_offset,dut.arm_reference);
  press=1;cycles(1);press=0;repeat(4)frame;
  if(dut.arm_reference!=-360000)$fatal(1,"continuous reverse target commit");
  enc=-9400;repeat(3)frame;
  if(dut.position_error!=0)$fatal(1,"negative multi-turn physical target mismatch");
  // Pressing the EC11 starts motion and keeps the selected target.
  stop=1;cycles(2);stop=0;repeat(2)frame;
  press=1;cycles(1);press=0;repeat(4)frame;
  if(dut.arm_reference!=-360000||!dut.running)
   $fatal(1,"EC11 press did not start/retain target ref=%0d err=%0d running=%0d",dut.arm_reference,dut.position_error,dut.running);
  stop=1;cycles(2);stop=0;repeat(2)frame;
  if(dut.running||dut.motor_enable)$fatal(1,"D11 stop failed");
  // A target retained in the knob before a fresh D11 launch must not enter
  // even the first energy-swing position sample.
  detents(200);a=18000;enc=4321;start=1;cycles(1);start=0;repeat(4)frame;
  if(dut.phase!=`M_SWING||dut.controller.swing_position_local!=0||dut.arm_reference!=0)
   $fatal(1,"preselected target leaked into initial swing phase=%0d local=%0d ref=%0d trim=%0d running=%0d",dut.phase,dut.controller.swing_position_local,dut.arm_reference,dut.arm_target_offset,dut.running);
  stop=1;cycles(2);stop=0;repeat(2)frame;a=0;
  // A deliberate new D11 session captures its new start position.
  enc=4321;start=1;cycles(1);start=0;repeat(24)frame;
  if(dut.position_origin!=4321||dut.position_error!=0)$fatal(1,"new manual session did not capture its own origin");
  $display("PASS tb_v22_position_hold (12 moving falls, exact original zero, positive/negative ten-turn targets, knob during swing, press, new D11 session)");
  $finish;
 end
 initial begin #10000000;$fatal(1,"position hold timeout");end
endmodule
