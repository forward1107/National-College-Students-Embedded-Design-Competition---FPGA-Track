`timescale 1ns/1ps
module tb_ai_packet;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,start=0,reply=0,tx_ready=0;
 reg[895:0]payload;wire busy,tx_valid;wire[7:0]tx_data;
 ph_packet_tx dut(.*);
 reg[7:0]got[0:119];integer n=0;reg[15:0]crc;
 function[15:0]cb(input[15:0]c,input[7:0]b);reg[15:0]v;begin v=c^{b,8'd0};repeat(8)v=v[15]?(v<<1)^16'h1021:v<<1;cb=v;end endfunction
 always @(posedge clk)if(tx_valid&&tx_ready)begin got[n]=tx_data;n++;end
 task cycles(input integer k);repeat(k)@(negedge clk);endtask
 reg[7:0]held;
 initial begin
  for(integer j=0;j<112;j++)payload[j*8+:8]=j;
  cycles(3);rst_n=1;start=1;cycles(1);start=0;payload='1;
  while(busy)begin
   wait(tx_valid);
   held=tx_data;cycles(3);if(!tx_valid || tx_data!==held)$fatal(1,"backpressure mutated byte");
   tx_ready=1;cycles(1);tx_ready=0;
  end
  if(n!=120||got[0]!=8'ha5||got[1]!=8'h5a||got[2]!=2||got[3]!=1||got[4]!=112||got[5]!=0)$fatal(1,"frame header");
  crc=16'hffff;for(integer j=2;j<118;j++)crc=cb(crc,got[j]);
  for(integer j=0;j<112;j++)if(got[j+6]!=j)$fatal(1,"snapshot changed");
  if({got[119],got[118]}!=crc)$fatal(1,"CRC");
  n=0;reply=1;for(integer j=0;j<112;j++)payload[j*8+:8]=255-j;start=1;cycles(1);start=0;tx_ready=1;wait(!busy);cycles(2);
  if(n!=24||got[3]!=2||got[4]!=16)$fatal(1,"reply length");
  crc=16'hffff;for(integer j=2;j<22;j++)crc=cb(crc,got[j]);
  if({got[23],got[22]}!=crc)$fatal(1,"always-ready reply CRC");
  for(integer j=0;j<16;j++)if(got[j+6]!=255-j)$fatal(1,"reply payload shift ordering");
  $display("PASS tb_ai_packet");$finish;
 end
 initial begin #100000;$fatal(1,"packet timeout");end
endmodule
