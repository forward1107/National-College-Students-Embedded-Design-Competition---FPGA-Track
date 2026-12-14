`timescale 1ns/1ps
`include "rotary_defs.vh"
// Independent external ADC/encoder/UART/key stimulus. No forced internal duty/config.
// AT8236 pp2/5: G16=IN1, H15=IN2; 10 => OUT1 high; 01 => OUT2 high.
// Mechanical motor-to-pendulum and motor-to-encoder signs remain physical unknowns.
module tb_l20_direction;
 reg clk=0;always #10 clk=~clk;
 reg rst=0,key_n=1,rx=1,enc_a=0,enc_b=0;reg[15:0]raw=6400;
 tri1 scl,sda;wire addr,alrt;wire tx,os,oi,or_n,od,in1,in2,lf,lr;
 test_lqr_AI_v22 #(.POR_CYCLES(4),.KEY_DEBOUNCE_CYCLES(16),.KEY_DOUBLE_CYCLES(128),.STATIC_LOG2(3),
 .OLED_RST_LOW_MS(1),.OLED_RST_HIGH_MS(1)) dut(.sys_clk(clk),.sys_rst_n(rst),.key_toggle_n(key_n),
 .enc_a(enc_a),.enc_b(enc_b),.adc_scl(scl),.adc_sda(sda),.adc_addr(addr),.adc_alrt(alrt),.uart_rx(rx),.uart_tx(tx),
 .oled_sclk(os),.oled_sdin(oi),.oled_res(or_n),.oled_dc(od),.motor_in1(in1),.motor_in2(in2),.led_fault_n(lf),.led_run_n(lr),.ui_enc_a(1'b1),.ui_enc_b(1'b1),.ui_enc_d(1'b1));
 ads1115_model adc(scl,sda,rst,1'b1,1'b0,raw,alrt);
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task single;begin key_n=0;cycles(40);key_n=1;cycles(250);end endtask
 task byte_send(input[7:0]b);begin rx=0;cycles(434);for(integer j=0;j<8;j++)begin rx=b[j];cycles(434);end rx=1;cycles(500);end endtask
 task line(input string s);begin for(integer j=0;j<s.len();j++)byte_send(s[j]);byte_send(13);byte_send(10);cycles(600);end endtask
 task settle(input integer code);integer streak;begin
  raw=code;streak=0;
  for(integer k=0;k<250 && streak<10;k++)begin
   cycles(50000);
   if(dut.fresh && dut.av<100 && dut.av> -100 && dut.alpha-dut.raw_angle<15 && dut.alpha-dut.raw_angle> -15)streak++;
   else streak=0;
  end
  if(streak<10)$fatal(1,"scripted ADC did not settle");
 end endtask
 integer fd,positive,negative,brake,magnitude;
 reg signed[31:0]expected_feedback;
 task action(input integer mdir,input integer angle_sign);begin
  settle(angle_sign>0?20330:19870);single;cycles(600000);
  if(!dut.running)$fatal(1,"D11 launch denied");
  // Final output registers delay both PWM edges by exactly one clock.
  wait(dut.bridge.phase==1);#1;
  if((angle_sign>0 && (dut.error<=0 || dut.duty<=0)) ||
     (angle_sign<0 && (dut.error>=0 || dut.duty>=0)))$fatal(1,"scripted ADC action sign");
  magnitude=dut.applied_counts<0?-dut.applied_counts:dut.applied_counts;
  if(dut.applied_counts*mdir*angle_sign<=0)$fatal(1,"direction not applied exactly once");
  if({in1,in2}!==(mdir*angle_sign>0?2'b10:2'b01))$fatal(1,"external pads reversed");
  expected_feedback=(magnitude*2/5)*angle_sign;
  if($signed(dut.controller.applied_feedback)!==expected_feedback)$fatal(1,"antiwindup feedback coordinate");
  $fwrite(fd,"%0d,%0d,%0d,%0d,%0d,%0d,%b%b,%0d\n",mdir,angle_sign,dut.error,dut.duty,dut.applied_counts,magnitude,in1,in2,$signed(dut.controller.applied_feedback));
  // Count all 2500 real-clock slots. Brake is not reverse voltage.
  positive=0;negative=0;brake=0;
  repeat(2500)begin
   case({in1,in2})2'b10:positive++;2'b01:negative++;2'b11:brake++;default:$fatal(1,"coast during active frame");endcase
   @(posedge clk);#1;
  end
  if((mdir*angle_sign>0 && (positive!=magnitude || negative!=0)) ||
     (mdir*angle_sign<0 && (negative!=magnitude || positive!=0)) || brake!=2500-magnitude)
    $fatal(1,"external pad signed duty count");
  // UART must not change direction during active balance.
  line(mdir>0?"MDIR -1":"MDIR 1");line("EDIR 1");
  if($signed(dut.cfg[`P_MDIR*32+:32])!=mdir || $signed(dut.cfg[`P_EDIR*32+:32])!=-1)$fatal(1,"live direction write accepted");
  single;cycles(100);if(dut.running || in1 || in2)$fatal(1,"D11 did not stop");
 end endtask
 task ab(input[1:0]v);begin {enc_a,enc_b}=v;cycles(50000);end endtask
 initial begin
  fd=$fopen("sim/build/l18_direction_matrix.csv","w");
  $fwrite(fd,"mdir,adc_error_sign,error_cdeg,controller_pm,bridge_counts,drive_count,G16_H15,controller_feedback_pm\n");
  cycles(5);rst=1;wait(dut.calibrated && dut.fresh);cycles(100);
  if($signed(dut.cfg[`P_MDIR*32+:32])!=-1 || $signed(dut.cfg[`P_EDIR*32+:32])!=1)
   $fatal(1,"verified MDIR=-1 / EDIR=+1 defaults were not preserved");
  // Commission -1 while stopped solely to test both directions independently.
  line("EDIR -1");
  action(-1,1);action(-1,-1);
  line("MDIR 1");if($signed(dut.cfg[`P_MDIR*32+:32])!=1)$fatal(1,"stopped direction write failed");
  action(1,1);action(1,-1);
  // Same raw encoder transitions must reverse BOTH position and speed under EDIR.
  line("MDIR -1");settle(20200);single;cycles(600000);
  repeat(4)begin ab(1);ab(3);ab(2);ab(0);end
  cycles(5000);
  if(dut.enc_position!=16 || dut.armv>=0 || dut.arm_relative>=0 || dut.position_error<=0)$fatal(1,"EDIR-1 speed/position disagree");
  single;line("EDIR 1");cycles(400000);single;cycles(600000);
  repeat(4)begin ab(1);ab(3);ab(2);ab(0);end
  cycles(5000);
  if(dut.enc_position!=32 || dut.armv<=0 || dut.arm_relative<=0 || dut.position_error>=0)$fatal(1,"EDIR+1 speed/position disagree");
  single;line("EDIR -1");
  // Inspect the live OLED character selector for both identity and actual signs.
  wait(dut.oled.frame_start);cycles(2);
  force dut.oled.page=0;force dut.oled.col=16;#1;
  if(dut.oled.ascii!="0")$fatal(1,"OLED version is not L20");
  force dut.oled.page=2;force dut.oled.col=104;#1;
  if(dut.oled.ascii!="-")$fatal(1,"OLED MDIR actual sign");
  force dut.oled.col=120;#1;
  if(dut.oled.ascii!="-")$fatal(1,"OLED EDIR actual sign");
  release dut.oled.page;release dut.oled.col;
  $fclose(fd);$display("PASS tb_l20_direction (4 ADC-to-pad sign cases, exact pulses, feedback, stopped-only writes, EDIR position/speed, OLED)");$finish;
 end
 initial begin #2000000000;$fatal(1,"direction test timeout");end
endmodule

