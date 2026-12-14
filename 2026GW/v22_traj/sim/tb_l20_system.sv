`timescale 1ns/1ps
`include "rotary_defs.vh"
// Pin-level digital integration only. ADC input is scripted, not physical dynamics.
module tb_l20_system;
 reg clk=0;always #10 clk=~clk;reg rst=0,key_n=1,corrupt=0,rx=1,enc_a=0,enc_b=0,ui_enc_a=1,ui_enc_b=1,ui_enc_d=1;reg[15:0]raw=6400;
 tri1 scl,sda;wire addr,alrt;wire tx,os,oi,or_n,od,in1,in2,lf,lr;
 test_lqr_AI_v22 #(.POR_CYCLES(4),.KEY_DEBOUNCE_CYCLES(16),.KEY_DOUBLE_CYCLES(128),.STATIC_LOG2(3),
 .OLED_RST_LOW_MS(1),.OLED_RST_HIGH_MS(1)) dut(.sys_clk(clk),.sys_rst_n(rst),.key_toggle_n(key_n),
 .enc_a(enc_a),.enc_b(enc_b),.adc_scl(scl),.adc_sda(sda),.adc_addr(addr),.adc_alrt(alrt),.uart_rx(rx),.uart_tx(tx),
 .oled_sclk(os),.oled_sdin(oi),.oled_res(or_n),.oled_dc(od),.motor_in1(in1),.motor_in2(in2),.led_fault_n(lf),.led_run_n(lr),
 .ui_enc_a(ui_enc_a),.ui_enc_b(ui_enc_b),.ui_enc_d(ui_enc_d));
 ads1115_model adc(scl,sda,rst,1'b1,corrupt,raw,alrt);
 // Independent period assertion: driver migration must not divide the 1kHz loop.
 integer ticks_checked=0,cycles_since_tick=0;
 // Check the final pad register every cycle, including wake/blank/stop.
 reg expected_in1=0,expected_in2=0;
 always @(posedge clk or negedge rst)
  if(!rst)begin expected_in1<=0;expected_in2<=0;end
  else begin expected_in1<=dut.motor_enable&&dut.b1;expected_in2<=dut.motor_enable&&dut.b2;end
 always @(negedge clk)if(rst && (in1!==expected_in1 || in2!==expected_in2))
  $fatal(1,"motor pad pipeline mismatch");
 always @(posedge clk)begin
  if(!dut.rst_n)begin ticks_checked<=0;cycles_since_tick<=0;end
  else if(dut.tick)begin
   if(ticks_checked>0&&cycles_since_tick!=49999)$fatal(1,"1kHz control period changed");
   cycles_since_tick<=0;ticks_checked<=ticks_checked+1;
  end else cycles_since_tick<=cycles_since_tick+1;
 end
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task single;begin key_n=0;cycles(40);key_n=1;cycles(250);end endtask
 task byte_send(input[7:0]b);begin rx=0;cycles(434);for(integer j=0;j<8;j++)begin rx=b[j];cycles(434);end rx=1;cycles(500);end endtask
 task line(input string s);begin for(integer j=0;j<s.len();j++)byte_send(s[j]);byte_send(13);byte_send(10);cycles(300);end endtask
 task off;begin if(in1||in2)$fatal(1,"AT8236 motor pads not 00");end endtask
 reg signed[31:0]down,held;integer i,settled;
 initial begin
  cycles(5);rst=1;cycles(100);off;wait(dut.calibrated && dut.fresh);cycles(100);
  // Calibration refines DOWN to -8886 on this scripted ADC pose; UPTRIM=-3
  // therefore produces an upright target of 9111 cdeg.
  down=dut.cfg[`P_DOWN*32+:32];if(down!=-8886 || dut.selected!=0 || dut.target!=9111)$fatal(1,"calibration/default mode down=%0d selected=%0d target=%0d cfg_up=%0d",down,dut.selected,dut.target,$signed(dut.cfg[`P_UPTRIM*32+:32]));
  line("RUN");off;single;cycles(100000);
  if(!dut.running || dut.phase!=2 || !dut.motor_enable)$fatal(1,"hanging D11 must swing");
  key_n=0;cycles(8);off;cycles(50);key_n=1;cycles(300);
  if(dut.running)$fatal(1,"stop during swing");
  // Script the ADC pose through real I2C; mechanics are covered separately.
  for(i=6400;i<20000;i+=650)begin raw=i;cycles(50000);end raw=20200;cycles(1000000);
  // Require bounded recovery and ten consecutive settled 1ms observations.
  // This represents waiting for low pendulum velocity before pressing D11.
  settled=0;
  for(i=0;i<150 && settled<10;i=i+1)begin
   cycles(50000);
   if(dut.fresh && dut.av<100 && dut.av>-100 &&
      dut.alpha-dut.raw_angle<15 && dut.alpha-dut.raw_angle>-15)settled=settled+1;
   else settled=0;
  end
  if(settled<10)$fatal(1,"observer did not recover after scripted lift: angle=%0d raw=%0d velocity=%0d",dut.alpha,dut.raw_angle,dut.av);
  single;cycles(1000000);
  if(!dut.running||dut.phase!=3||dut.bridge.state!=dut.bridge.ACTIVE)$fatal(1,"settled D11 launch/wake");
  // The existing board error convention gives positive action for this ADC pose.
  // V16 default -1 maps positive controller action to G16/H15 = 01.
  // This is a pad assertion, not evidence of a mechanical feedback sign.
  if($signed(dut.cfg[`P_MDIR*32+:32])!=-1 || $signed(dut.cfg[`P_EDIR*32+:32])!=1)
   $fatal(1,"V16 default direction mismatch");
  wait(dut.bridge.phase==1);#1;
  if(dut.error<=0 || dut.duty<=0 || dut.applied_counts>=0 || in1 || !in2 ||
     $signed(dut.controller.applied_feedback)<=0)
   $fatal(1,"positive angle correction: error=%0d duty=%0d counts=%0d pads=%b%b feedback=%0d blank=%b",dut.error,dut.duty,dut.applied_counts,in1,in2,$signed(dut.controller.applied_feedback),dut.blanking);
  line("UPTRIM -400");line("ABALPHA 220");line("ABBETA 25");
  cycles(700000);
  if(!dut.running || !dut.calibrated || dut.cfg[`P_DOWN*32+:32]!=down || $signed(dut.cfg[`P_UPTRIM*32+:32])!=-400)
   $fatal(1,"hot tuning reset/recalibrated controller");
  line("STOP");line("MODE 1");line("CALIB");if(!dut.running)$fatal(1,"serial motor authority");
  corrupt=1;wait(dut.sensor_faults[3]);cycles(1000);held=dut.duty;cycles(150000);
  if(dut.duty!=0||!dut.running||dut.motor_enable)$fatal(1,"sensor fault must pause automatic session");off;
  key_n=0;cycles(8);off;cycles(50);key_n=1;cycles(300);if(dut.running)$fatal(1,"D11 stop");
  rst=0;#1;off;cycles(20);rst=1;cycles(300);off;if(dut.running)$fatal(1,"reset auto-start");
  $display("PASS tb_l20_system (ADC pins, calibration, live tuning, UART authority, D11 pads, 1kHz control, MDIR-1 pad/feedback polarity)");$finish;
 end
 initial begin #1000000000;$fatal(1,"system timeout");end
endmodule

