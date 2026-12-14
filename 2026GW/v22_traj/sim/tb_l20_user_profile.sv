`timescale 1ns/1ps
`include "rotary_defs.vh"
// Expected values are the user's supplied profile, independent of cfg_default.
// Check boot, actual UART READ, RAM changes, F10-style reset, and power-up reset.
module tb_l20_user_profile;
 reg clk=0;always #10 clk=~clk;
 reg rst_n=0,uart_rx=1,running=0,sample_tick=0;
 reg[607:0]telemetry_data=0;reg[191:0]diagnostic_data=0;
 reg[287:0]sensor_diagnostic=0;reg startup_ready=0,startup_pending=0;
 reg signed[31:0]startup_down=0;reg[351:0]startup_status=0;
 wire uart_tx,startup_restart,startup_apply_ack,cfg_changed,pid_changed,stop,clear,mode_write;
 wire[2:0]mode_value;wire[`CFG_BITS-1:0]cfg,effective_cfg;wire[7:0]pwm_percent;wire[31:0]drop_count;
 ph_link #(.CLK_HZ(1000000),.BAUD(100000)) dut(.*);
 ph_live_config live_cfg(.clk(clk),.rst_n(rst_n),.running(running),.sample_tick(sample_tick),.cfg(cfg),.effective_cfg(effective_cfg));
 wire[7:0]tx_byte;wire tx_valid,tx_error;
 uart_rx #(.CLK_HZ(1000000),.BAUD(100000)) monitor(.clk(clk),.rst_n(rst_n),.rx(uart_tx),.data(tx_byte),.valid(tx_valid),.frame_error(tx_error));
 function signed[31:0]expected(input integer index);begin case(index)
  9:expected=1;
  10:expected=600;
  11:expected=100;
  12:expected=46000;
  13:expected=2441;
  14:expected=30;  // DZPWM 3.0% (raw = 3 x scale10)
  15:expected=2400;   // KV 实机调参 2026-10-31
  16:expected=1;
  17:expected=50;
  18:expected=2048;
  19:expected=2;
  20:expected=600;
  21:expected=8000;
  22:expected=2500;
  23:expected=600;   // SWGAIN 实机起摆调参 2026-10-27
  24:expected=24;    // SWDAMP 实机起摆调参 2026-10-27
  26:expected=50000;
  27:expected=500;
  28:expected=150;
  29:expected=3000;
  30:expected=600;
  31:expected=10;
  32:expected=600;   // SWPWM 实机起摆调参 2026-10-27
  33:expected=3;
  34:expected=50;
  35:expected=40;
  36:expected=500;
  37:expected=300;
  38:expected=200;
  41:expected=40000;
  42:expected=2200;
  43:expected=3;
  44:expected=100;
  45:expected=10;
  46:expected=3000;
  47:expected=80000;
  48:expected=2000;
  49:expected=100;
  50:expected=0;
  51:expected=-3;
  52:expected=1000;
  54:expected=256;
  55:expected=24;
  56:expected=12000;
  57:expected=0;
  59:expected=4000;
  60:expected=8;
  63:expected=350;
  default:expected=32'sh7fffffff;endcase end endfunction
 function[15:0]crc_byte(input[15:0]c,input[7:0]b);reg[15:0]v;begin
  v=c^{b,8'd0};repeat(8)v=v[15]?(v<<1)^16'h1021:v<<1;crc_byte=v;end endfunction
 reg[7:0]bytes[0:119];integer offset=0,length=0,replies=0;
 reg[31:0]reply_index,reply_value,reply_error;reg[15:0]crc;
 function[31:0]word_at(input integer i);word_at={bytes[i+3],bytes[i+2],bytes[i+1],bytes[i]};endfunction
 always @(posedge clk)begin
  if(!rst_n)begin offset=0;length=0;end
  else if(tx_valid)begin
   if(tx_error)$fatal(1,"UART framing");bytes[offset]=tx_byte;
   if(offset==0 && tx_byte!=8'ha5)$fatal(1,"header");
   if(offset==1 && tx_byte!=8'h5a)$fatal(1,"header2");
   if(offset==5)length={bytes[5],bytes[4]};
   if(offset>=7 && offset==length+7)begin
    crc=16'hffff;for(integer j=2;j<length+6;j++)crc=crc_byte(crc,bytes[j]);
    if(crc!={bytes[offset],bytes[offset-1]})$fatal(1,"CRC");
    if(bytes[3]==2)begin replies++;reply_index=word_at(10);reply_value=word_at(14);reply_error=word_at(18);end
    offset=0;length=0;
   end else offset++;
  end
 end
 task cycles(input integer n);repeat(n)@(negedge clk);endtask
 task byte_send(input[7:0]b);begin uart_rx=0;cycles(10);for(integer j=0;j<8;j++)begin uart_rx=b[j];cycles(10);end uart_rx=1;cycles(15);end endtask
 task request(input string text);integer previous;begin
  previous=replies;for(integer j=0;j<text.len();j++)byte_send(text[j]);byte_send(13);byte_send(10);
  for(integer j=0;j<100000 && replies==previous;j++)cycles(1);
  if(replies!=previous+1 || reply_error!=0)$fatal(1,"request %s failed",text);
 end endtask
 task check_bank;begin
  for(integer i=0;i<64;i++)if(expected(i)!=32'sh7fffffff)begin
   if($signed(cfg[i*32+:32])!==expected(i))$fatal(1,"boot cfg slot %d actual=%d expected=%d",i,$signed(cfg[i*32+:32]),expected(i));
   if($signed(effective_cfg[i*32+:32])!==expected(i))$fatal(1,"effective cfg slot %d",i);
  end
 end endtask
 task check_uart;begin
  for(integer i=0;i<64;i++)if(expected(i)!=32'sh7fffffff)begin
   request($sformatf("READ %0d",i));if(reply_index!=i || $signed(reply_value)!=expected(i))$fatal(1,"READ stored slot %d",i);
   request($sformatf("READ %0d",128+i));if(reply_index!=128+i || $signed(reply_value)!=expected(i))$fatal(1,"READ effective slot %d",i);
  end
 end endtask
 initial begin
  cycles(4);rst_n=1;cycles(6);check_bank;check_uart;
  request("KP 37000");request("LKP 3002");request("UPTRIM -110");
  request("ECOEF 70000");request("ABBETA 32");request("EBSHIFT 6");
  if(cfg[12*32+:32]!=37000 || cfg[59*32+:32]!=3002 || $signed(cfg[51*32+:32])!=-110 ||
     cfg[26*32+:32]!=70000 || cfg[55*32+:32]!=32 || cfg[60*32+:32]!=6)$fatal(1,"RAM mutation fixture");
  // Same asynchronous reset network as F10; no tuning writes after reset.
  rst_n=0;cycles(1);rst_n=1;cycles(6);check_bank;check_uart;
  rst_n=0;cycles(30);rst_n=1;cycles(6);check_bank;check_uart;
  if(cfg[7*32+:32]!=1 || $signed(cfg[8*32+:32])!=-1 || cfg[58*32+:32]!=1)$fatal(1,"direction/LQR changed");
  if(running || stop || mode_write || startup_restart)$fatal(1,"unexpected motor authority");
  $display("PASS tb_l20_user_profile (53 user parameters / 48 unique slots, real UART stored/effective READ, RAM changes, F10/power reset restore)");$finish;
 end
 initial begin #200000000;$fatal(1,"profile test timeout");end
endmodule

