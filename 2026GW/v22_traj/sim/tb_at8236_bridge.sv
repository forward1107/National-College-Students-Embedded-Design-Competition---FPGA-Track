`timescale 1ns/1ps
module tb_bridge;
 reg clk=0;always #10 clk=~clk;
 reg rst_n=0,enable=0;reg signed[15:0]cmd=0;
 wire in1,in2,blanking;wire signed[15:0]applied;
 at8236_bridge #(.CLK_HZ(1_000_000),.PWM_HZ(10_000),.MAX_DUTY(50),.WAKE_CYCLES(20),.REVERSAL_CYCLES(50)) dut(
  .clk(clk),.rst_n(rst_n),.enable(enable),.duty_cmd(cmd),.in1(in1),.in2(in2),.applied_duty(applied),.blanking(blanking));
 task check(input bit ok,input string msg);if(!ok)$fatal(1,"AT8236: %s",msg);endtask
 task clocks(input integer n);repeat(n)begin @(posedge clk);#1;end endtask
 task frame_counts(output integer positive,negative,brake);
  wait(dut.phase==0);#1;positive=0;negative=0;brake=0;
  repeat(100)begin
   case({in1,in2})2'b10:positive++;2'b01:negative++;2'b11:brake++;default:$fatal(1,"active PWM entered coast/sleep");endcase
   @(posedge clk);#1;
  end
 endtask
 always @(negedge clk)if(rst_n&&enable&&dut.state!=dut.DISABLED)begin
  check(in1||in2,"enabled slow-decay mode must not enter sleep");
  if(blanking)check(in1&&in2&&applied==0,"wake/reversal uses brake with zero differential command");
 end
 // Real 50MHz/20kHz, default 2ms wake, exact 100% PWM capability.
 reg default_enable=0,default_done=0;reg signed[15:0]default_cmd=1000;
 wire a1,a2,b1,b2;wire signed[15:0]ad,bd;
 at8236_bridge real_default(.clk(clk),.rst_n(rst_n),.enable(default_enable),.duty_cmd(default_cmd),.in1(a1),.in2(a2),.applied_duty(ad),.blanking());
 at8236_bridge #(.MAX_DUTY(2500)) full_range(.clk(clk),.rst_n(rst_n),.enable(default_enable),.duty_cmd(16'sd2500),.in1(b1),.in2(b2),.applied_duty(bd),.blanking());
 integer wake_n,real_n,full_n;
 initial begin
  wait(rst_n);@(negedge clk);default_enable=1;wake_n=0;
  while(real_default.state!=real_default.ACTIVE)begin
   clocks(1);wake_n++;
   if(real_default.state!=real_default.ACTIVE)check(ad==0&&a1==a2,"no differential drive before wake completion");
  end
  check(wake_n>=100000,"real default wake at least 2ms");
  wait(real_default.phase==0);#1;real_n=0;full_n=0;
  repeat(2500)begin if(a1&&!a2)real_n++;if(b1&&!b2)full_n++;@(posedge clk);#1;end
  check(real_n==1000&&full_n==2500,"20kHz exact duty and full-range support");
  default_cmd=32767;clocks(2501);wait(real_default.phase==0);#1;real_n=0;
  repeat(2500)begin if(a1&&!a2)real_n++;@(posedge clk);#1;end
  check(real_n==1250,"standalone default duty cap");default_done=1;
 end
 integer p,n,b,wait_n;
 initial begin
  clocks(3);rst_n=1;clocks(3);check(!in1&&!in2&&applied==0,"reset/disabled coast");
  enable=1;cmd=23;clocks(1);check(blanking&&in1&&in2,"wake uses 11 brake");
  clocks(15);check(applied==0,"wake delay enforced");wait(dut.state==dut.ACTIVE);#1;
  frame_counts(p,n,b);check(p==23&&n==0&&b==77,"forward 23 drive + 77 brake clocks");
  wait(dut.phase==10);#1;cmd=47;check(applied==23,"mid-frame command preserves active count");
  wait(dut.phase==0);#1;check(applied==47,"boundary duty commit");frame_counts(p,n,b);check(p==47&&b==53,"updated exact duty");
  cmd=0;clocks(110);check(in1&&in2&&applied==0&&!blanking,"enabled zero stays awake in brake");
  cmd=30;clocks(110);@(negedge clk);cmd=-30;clocks(1);check(blanking&&in1&&in2&&applied==0,"reversal immediately brakes");
  wait_n=0;while(blanking)begin clocks(1);wait_n++;end
  check(wait_n>=50,"configured reversal blank duration");frame_counts(p,n,b);check(n==30&&p==0&&b==70,"reverse truth table");
  cmd=-32768;clocks(110);check(applied==-50,"signed minimum safely capped");frame_counts(p,n,b);check(n==50&&b==50,"reverse cap count");
  cmd=0;clocks(110);cmd=20;clocks(1);check(blanking,"zero crossing retains last direction");
  clocks(20);cmd=-20;clocks(1);check(blanking,"direction re-change restarts blanking");
  clocks(40);check(blanking,"restarted full interval enforced");
  wait(dut.state==dut.ACTIVE);#1;enable=0;#1;check(!in1&&!in2&&applied==0,"asynchronous disable gates both pads");
  clocks(3);enable=1;clocks(1);check(blanking,"re-enable always wakes");
  wait(dut.state==dut.ACTIVE);#1;wait(default_done);rst_n=0;#1;check(!in1&&!in2&&applied==0,"asynchronous reset gates both pads");
  $display("PASS tb_bridge (AT8236 truth table, slow decay, 2ms wake, reversal, exact PWM, async stop/reset)");$finish;
 end
 initial begin #10000000;$fatal(1,"AT8236 bridge timeout");end
endmodule
