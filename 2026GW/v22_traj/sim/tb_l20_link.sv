`timescale 1ns/1ps
`include "rotary_defs.vh"
module tb_l20_link;
 reg clk=0;always #10 clk=~clk;reg rst_n=0,uart_rx=1,running=0;
 reg[607:0]telemetry_data=0;reg[191:0]diagnostic_data=0;
 reg[287:0]sensor_diagnostic=0;reg startup_ready=0,startup_pending=0;reg signed[31:0]startup_down=-8793;reg[351:0]startup_status=0;
 wire uart_tx,startup_restart,startup_apply_ack,cfg_changed,pid_changed,stop,clear,mode_write;wire[2:0]mode_value;
 wire[`CFG_BITS-1:0]cfg;wire[7:0]pwm_percent;wire[31:0]drop_count;
 wire[`CFG_BITS-1:0]effective_cfg=cfg;
 ph_link #(.CLK_HZ(1000000),.BAUD(100000)) dut(.*);
 wire[7:0]tx_byte;wire tx_valid,tx_error;
 uart_rx #(.CLK_HZ(1000000),.BAUD(100000)) monitor(.clk(clk),.rst_n(rst_n),.rx(uart_tx),.data(tx_byte),.valid(tx_valid),.frame_error(tx_error));
 integer stops=0,restarts=0,pids=0,modes=0,acks=0,replies=0,frames=0,changes=0;
 integer fd,n=0,expect_len=0;reg[7:0]bytes[0:119];reg[15:0]crc;
 reg[31:0]last_cmd,last_index,last_value,last_error;
 function[15:0]crc_byte(input[15:0]c,input[7:0]b);reg[15:0]v;begin
  v=c^{b,8'd0};repeat(8)v=v[15]?(v<<1)^16'h1021:v<<1;crc_byte=v;end endfunction
 function[31:0]word_at(input integer i);word_at={bytes[i+3],bytes[i+2],bytes[i+1],bytes[i]};endfunction
 always @(posedge clk)begin
  if(stop)begin stops++;if(running)$fatal(1,"serial live stop");end
  if(startup_restart)begin restarts++;startup_ready<=0;end
  if(pid_changed)pids++;if(mode_write)modes++;if(startup_apply_ack)acks++;
  if(cfg_changed)changes++;
  if(tx_error)$fatal(1,"UART framing");
  if(tx_valid)begin
   $fwrite(fd,"%c",tx_byte);bytes[n]=tx_byte;
   if(n==0 && tx_byte!=8'ha5)$fatal(1,"header/interleaved frame");
   if(n==1 && tx_byte!=8'h5a)$fatal(1,"header2");
   if(n==2 && tx_byte!=2)$fatal(1,"version");
   if(n==5)begin
    expect_len={bytes[5],bytes[4]};
    if(!((bytes[3]==1 && expect_len==112)||(bytes[3]==2 && expect_len==16)))$fatal(1,"type/length");
   end
   if(n>=7 && n==expect_len+7)begin
    crc=16'hffff;for(integer j=2;j<expect_len+6;j++)crc=crc_byte(crc,bytes[j]);
    if(crc!={bytes[n],bytes[n-1]})$fatal(1,"CRC %h %h",crc,{bytes[n],bytes[n-1]});
    if(bytes[3]==2)begin replies++;last_cmd=word_at(6);last_index=word_at(10);last_value=word_at(14);last_error=word_at(18);end
    else begin
     frames++;if(word_at(6)!=123||$signed(word_at(34))!=-8850||word_at(78)!=75)$fatal(1,"telemetry mapping/coherence");
     if($signed(word_at(94))!=-3600||$signed(word_at(98))!=-29||word_at(102)!=3600||word_at(106)!=0||word_at(110)!=9025||$signed(word_at(114))!=-10000)$fatal(1,"LQ20 diagnostic telemetry ordering");
    end
    n=0;expect_len=0;
   end else n++;
  end
 end
 task cycles(input integer k);repeat(k)@(negedge clk);endtask
 task byte_send(input[7:0]b);begin uart_rx=0;cycles(10);for(integer j=0;j<8;j++)begin uart_rx=b[j];cycles(10);end uart_rx=1;cycles(15);end endtask
 task line(input string s);begin for(integer j=0;j<s.len();j++)byte_send(s[j]);byte_send(13);byte_send(10);cycles(20);end endtask
 task request(input string s,input integer error_code);integer old;begin
  old=replies;line(s);for(integer j=0;j<100000 && replies==old;j++)cycles(1);
  if(replies!=old+1||last_error!=error_code)$fatal(1,"request %s error=%d expected=%d replies=%d",s,last_error,error_code,replies-old);
 end endtask
 integer oldstops,oldframes,oldpids,oldchanges,oldrestarts,shift;
 initial begin
  fd=$fopen("sim/build/ai_uart.bin","wb");if(!fd)$fatal(1,"raw capture open");
  telemetry_data[31:0]=123;telemetry_data[7*32+:32]=-8850;telemetry_data[8*32+:32]=9150;
  telemetry_data[9*32+:32]=-1234;telemetry_data[10*32+:32]=2345;telemetry_data[18*32+:32]=75;
  diagnostic_data={-32'sd10000,32'sd9025,32'sd0,32'sd3600,-32'sd29,-32'sd3600};
  startup_status[95:64]=4096;cycles(4);rst_n=1;cycles(27000);if(frames<1||pwm_percent!=50)$fatal(1,"periodic boot telemetry");
  startup_pending=1;wait(startup_apply_ack);cycles(1);startup_pending=0;startup_ready=1;cycles(5);
  if(cfg[`P_DOWN*32+:32]!= -8793||cfg[`P_CAL*32+:32]!=1||acks!=1)$fatal(1,"calibration handshake");
  request("PING",0);if(last_value!=32'h4c513230)$fatal(1,"identity");
  request("READ 8",0);if($signed(last_value)!=-1)$fatal(1,"MDIR default");
  request("READ 7",0);if(last_value!=1)$fatal(1,"verified EDIR default");
  request("AWDB -1",8);request("AWDB 11",8);request("AWDB 2",8);
  request("READ 60",0);if(last_value!=8)$fatal(1,"user-tuned EBSHIFT default");
  request("EFILT 3",8);request("EFILT 2",0);request("READ 9",0);if(last_value!=2)$fatal(1,"EFILT readback");
  request("EASHIFT 1",0);request("EBSHIFT 2",0);request("EASHIFT 2",8);
  request("EBSHIFT 10",0);request("EASHIFT 6",0);request("EBSHIFT 6",8);
  request("EASHIFT 3",0);request("EBSHIFT 5",0);request("EFILT 1",0);
  request("MDIR 0",8);request("EDIR 2",8);
  request("MDIR 1",0);request("EDIR 1",0);
  request("READ 8",0);if(last_value!=1)$fatal(1,"stopped MDIR readback");
  request("READ 7",0);if(last_value!=1)$fatal(1,"stopped EDIR readback");
  request("MDIR -1",0);request("EDIR -1",0);
  running=1;oldstops=stops;oldpids=pids;oldchanges=changes;oldrestarts=restarts;
  request("EFILT 0",9);request("EFILT 2",9);
  request("KP 34000",0);request("KD 2000",0);request("KV 1800",0);request("LKP 1800",0);
  request("LKI 256",8);request("ILIM 8",8);request("IZONE 5",8);request("DZPWM 1",0);
  request("LPWM 35",0);request("PWM 40",0);request("SLEW 8",0);
  request("UPTRIM -650",0);request("ABALPHA 220",0);request("ABBETA 25",0);
  request("GATE 200",0);request("AW 15",8);request("ITRACK -30",8);request("IMODE 2",8);request("VSHIFT 3",0);
  request("READ 51",0);if($signed(last_value)!=-650)$fatal(1,"live trim");
  request("READ 179",0);if($signed(last_value)!=-650)$fatal(1,"effective config read");
  request("IMODE 3",8);request("GATE 0",8);request("ABALPHA 40",8);request("ABBETA 65",8);
  request("ILIM 16",8);request("ITRACK -151",8);request("PWM 0",8);
  request("RUN",1);request("START",1);request("STOP",11);request("MODE 2",11);request("CALIB",11);
  request("AWDB 1",8);request("READ 60",0);if(last_value!=5)$fatal(1,"AWDB live readback");
  // V18 swing knobs travel through the real UART parser, CRC replies and bank.
  request("RETRIES 0",0);request("RETRIES 6",8);request("BRAKEA 15",0);request("BRAKEA 46",8);request("BRAKEA 35",0);
  request("BRAKEV 800",0);request("READ 47",0);if(last_value!=80000)$fatal(1,"BRAKEV scale/width");
  request("CAPW 180",0);request("READ 56",0);if(last_value!=18000)$fatal(1,"CAPW scale");
  request("BLINDMS 61",8);request("BLINDMS 40",0);request("CATCHMS 2000",0);
  request("KICKDIR 0",0);request("KICKDIR 2",8);request("KICKDIR -1",0);request("READ 50",0);if($signed(last_value)!=-1)$fatal(1,"KICKDIR sign");
  request("SETA 50",0);request("SETV 5",0);request("SETW 3",0);request("SETP 2",0);request("SETMS 1000",0);request("HOLDMS 500",8);
  request("CKP 28000",0);request("CKP 7999",8);request("CKP 60001",8);
  request("CKD 2700",0);request("CKD 511",8);request("CKD 6001",8);
  request("READ 41",0);if(last_value!=28000)$fatal(1,"CKP readback");
  request("READ 42",0);if(last_value!=2700)$fatal(1,"CKD readback");
  request("AUTO 0",0);request("READ 16",0);if(last_value!=0)$fatal(1,"AUTO zero write did not commit");
  request("AUTO 2",8);request("AUTO 1",0);request("READ 16",0);if(last_value!=1)$fatal(1,"AUTO readback");
  request("SWPOS 256",0);request("SWPOS 4097",8);request("SWLIM 5",0);request("SWLIM 21",8);
  request("READ 18",0);if(last_value!=256)$fatal(1,"SWPOS non-default write");
  request("READ 49",0);if(last_value!=50)$fatal(1,"SWLIM non-default write");
  request("POSR 7",0);request("READ 19",0);if(last_value!=7)$fatal(1,"POSR non-default write");
  request("CKP 37000",0);request("READ 41",0);if(last_value!=37000)$fatal(1,"CKP non-default write");
  request("CKD 3100",0);request("READ 42",0);if(last_value!=3100)$fatal(1,"CKD non-default write");
  request("POSR 2",0);request("POSR 0",8);request("POSR 21",8);request("READ 19",0);if(last_value!=2)$fatal(1,"POSR readback");
  request("SETVC 125",0);request("READ 36",0);if(last_value!=125)$fatal(1,"fine SETV 1.25 deg/s");
  request("SETWC 235",0);request("READ 37",0);if(last_value!=235)$fatal(1,"fine SETW 2.35 deg/s");
  request("CAPVC 8550",0);request("READ 21",0);if(last_value!=8550)$fatal(1,"fine CAPV scale");
  request("CAPWC 12345",0);request("READ 56",0);if(last_value!=12345)$fatal(1,"fine CAPW scale");
  request("BRAKEVC 76543",0);request("READ 47",0);if(last_value!=76543)$fatal(1,"fine BRAKEV width");
  request("SETVC 99",8);request("SETWC 3001",8);request("CAPVC 999",8);request("CAPWC 72001",8);request("BRAKEVC 100001",8);
  request("SWGAIN 0",8);request("SWGAIN 61",8);request("SWGAIN 25",0);
  request("READ 23",0);if(last_value!=250)$fatal(1,"live SWGAIN scale");
  request("SWPWM 30",0);request("READ 32",0);if(last_value!=300)$fatal(1,"live SWPWM scale");
  request("SWDAMP 700",0);request("ECOEF 30000",0);request("ECOEF 999",8);
  request("KICK 18",0);request("KICKMS 200",0);request("SWMS 12000",0);
  request("RETRYMS 500",0);request("EXITMS 8",0);request("TARGET 102",0);request("CAPMS 4",0);
  request("CAPA 2",0);request("EXIT 12",0);request("CAPA 12",8);
  request("EXIT 25",0);request("CAPA 12",0);request("CAPV 140",0);
  request("READ 20",0);if(last_value!=1200)$fatal(1,"CAPA degrees");
  request("READ 21",0);if(last_value!=14000)$fatal(1,"CAPV deg/s");
  request("READ 160",0);if(last_value!=300)$fatal(1,"effective swing knob readback");
  request("SWGAIN 999999999999999",6);request("SWPWM -1",8);request("CAPMS 0",8);
  request("EST 1",1);request("MDIR 1",9);request("EDIR 1",9);request("ASAMPLE 1",1);
  if($signed(cfg[`P_MDIR*32+:32])!=-1 || $signed(cfg[`P_EDIR*32+:32])!=-1)$fatal(1,"live direction changed");
  if(stops!=oldstops || pids!=oldpids || changes!=oldchanges || restarts!=oldrestarts || modes!=0)
   $fatal(1,"online tuning reset state or motor authority");
  force dut.tx_busy=1;for(integer j=0;j<8;j++)line("PING");
  if(dut.count!=8)$fatal(1,"queue not full");line("KP 40000");line("UPTRIM 0");
  if(cfg[`P_KA*32+:32]!=34000 || $signed(cfg[`P_UPTRIM*32+:32])!=-650)$fatal(1,"queue full mutation");
  release dut.tx_busy;cycles(120000);request("PING",0);
  if(drop_count!=2 || dut.count!=0)$fatal(1,"queue recovery");
  cycles(20000);$fclose(fd);$display("PASS tb_l20_link");$finish;
 end
 initial begin #100000000;$fatal(1,"link timeout");end
endmodule
