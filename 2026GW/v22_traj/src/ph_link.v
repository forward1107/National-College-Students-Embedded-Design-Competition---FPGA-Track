// 处理串口调参命令与带 CRC 的周期遥测；运行权限由实体按键控制。
`include "rotary_defs.vh"
`include "ph_defs.vh"
// LQ20: 80Hz CRC16 telemetry; ASCII tuning commands; physical-button-only RUN control.
// Tuning knobs are live. MDIR/EDIR are explicit stopped-only commissioning writes.
// Writes require reply space; serial motor/mode/calibration commands are rejected.
module ph_link #(parameter integer CLK_HZ=50000000,BAUD=115200)(
 input wire clk,rst_n,uart_rx,output wire uart_tx,input wire running,
 input wire[`CFG_BITS-1:0]effective_cfg,
 input wire[607:0]telemetry_data,input wire[191:0]diagnostic_data,input wire[287:0]sensor_diagnostic,
 input wire startup_ready,startup_pending,input wire signed[31:0]startup_down,input wire[351:0]startup_status,
 output reg startup_restart,startup_apply_ack,output reg[`CFG_BITS-1:0]cfg,
 output reg cfg_changed,pid_changed,stop,clear,mode_write,output reg[2:0]mode_value,
 output reg[7:0]pwm_percent,output reg[31:0]drop_count);
 `include "rotary_parameters.vh"
 wire[7:0]rx_data;wire rx_valid,rx_error,request;wire[4:0]cmd;wire signed[31:0]a1,a2;wire[7:0]parse_error;
 uart_rx #(.CLK_HZ(CLK_HZ),.BAUD(BAUD)) rx(.clk(clk),.rst_n(rst_n),.rx(uart_rx),.data(rx_data),.valid(rx_valid),.frame_error(rx_error));
 ph_parser #(.CLK_HZ(CLK_HZ)) parser(.clk(clk),.rst_n(rst_n),.data(rx_data),.valid(rx_valid),.frame_error(rx_error),.request_valid(request),.command(cmd),.arg1(a1),.arg2(a2),.error(parse_error));
 reg[31:0]scale_value;reg range_ok,geometry,pid_param,restricted;
 always @*begin scale_value=a1;range_ok=0;geometry=0;pid_param=0;restricted=0;
  case(a2[5:0])
   46:begin scale_value=a1*100;range_ok=a1>=15 && a1<=45 && a1*100>$signed(cfg[`P_CAPA*32+:32])+200;end
   47:begin scale_value=a1*100;range_ok=a1>=100 && a1<=1000;end
   48:begin scale_value=a1*1;range_ok=a1>=100 && a1<=5000;end
   49:begin scale_value=a1*10;range_ok=a1>=0 && a1<=20;end
   50:begin scale_value=a1*1;range_ok=a1>=-1 && a1<=1;end
   35:begin scale_value=a1*1;range_ok=a1>=0 && a1<=60;end
   34:begin scale_value=a1*1;range_ok=a1>=10 && a1<=200;end
   36:begin scale_value=a1*100;range_ok=a1>=1 && a1<=30;end
   37:begin scale_value=a1*100;range_ok=a1>=1 && a1<=30;end
   38:begin scale_value=a1*100;range_ok=a1>=1 && a1<=10;end
   52:begin scale_value=a1*1;range_ok=a1>=100 && a1<=5000;end
   56:begin scale_value=a1*100;range_ok=a1>=10 && a1<=720;end
   57:begin scale_value=a1;range_ok=a1>=0 && a1<=5;end
   7,8:begin range_ok=a1==1 || a1== -1;restricted=1;end
   10:begin scale_value=a1*10;range_ok=a1>=1 && a1<=60;end
   11:begin scale_value=a1*10;range_ok=a1>=1 && a1<=40;end
   12:begin scale_value=a1*1;range_ok=a1>=10000 && a1<=60000;end
   13:begin scale_value=a1*1;range_ok=a1>=512 && a1<=6000;end
   15:begin scale_value=a1*1;range_ok=a1>=512 && a1<=6000;end
   59:begin scale_value=a1*1;range_ok=a1>=256 && a1<=6000;end
   41:begin scale_value=a1;range_ok=a1>=8000 && a1<=60000;end
   42:begin scale_value=a1;range_ok=a1>=512 && a1<=6000;end
   43:begin range_ok=a1>=1 && a1<=6 && a1+1<=$signed(cfg[`P_EBSHIFT*32+:32]);end
   14:begin scale_value=a1*10;case(a1)
   4'd0,4'd1,4'd2,4'd3,4'd4,4'd5,4'd6,4'd7,4'd8,4'd9,4'd10:range_ok=1;
   default:range_ok=0;endcase end
   63:begin scale_value=a1*10;range_ok=a1>=10 && a1<=60;end
   51:begin scale_value=a1*1;range_ok=a1>=-1500 && a1<=1500;end
   54:begin scale_value=a1*1;range_ok=a1>=64 && a1<=512 && a1>=$signed(cfg[`P_ABBETA*32+:32])*2;end
   55:begin scale_value=a1*1;range_ok=a1>=1 && a1<=64 && a1*2<=$signed(cfg[`P_ABALPHA*32+:32]);end
   33:begin scale_value=a1*1;range_ok=a1>=1 && a1<=5;end
   17:begin scale_value=a1*1;range_ok=a1>=50 && a1<=500;end
   19:begin scale_value=a1;range_ok=a1>=1 && a1<=20;end // POSR permille/ms
   60:begin range_ok=a1>=2 && a1<=10 && a1>=$signed(cfg[`P_EASHIFT*32+:32])+1;end
   9:begin range_ok=a1>=0 && a1<=2;restricted=1;end
   61:begin range_ok=0;end // Legacy integral aliases remain rejected
   16:begin scale_value=a1;range_ok=a1==0 || a1==1;end
   18:begin scale_value=a1;range_ok=a1>=0 && a1<=4096;end
   20:begin scale_value=a1*100;range_ok=a1>=2 && a1<=20 && a1*100+200<$signed(cfg[`P_EXIT*32+:32]) && a1*100+200<$signed(cfg[`P_BRAKEA*32+:32]);end
   21:begin scale_value=a1*100;range_ok=a1>=10 && a1<=400;end
   22:begin scale_value=a1*100;range_ok=a1>=12 && a1<=60 && a1*100>$signed(cfg[`P_CAPA*32+:32])+200;end
   23:begin scale_value=a1*10;range_ok=a1>=1 && a1<=60;end
   24:begin scale_value=a1*1;range_ok=a1>=0 && a1<=4096;end
   26:begin scale_value=a1*1;range_ok=a1>=1000 && a1<=200000;end
   27:begin scale_value=a1*10;range_ok=a1>=0 && a1<=60;end
   28:begin scale_value=a1*1;range_ok=a1>=10 && a1<=1000;end
   29:begin scale_value=a1*1;range_ok=a1>=1000 && a1<=60000;end
   30:begin scale_value=a1*1;range_ok=a1>=100 && a1<=5000;end
   31:begin scale_value=a1*1;range_ok=a1>=1 && a1<=100;end
   32:begin scale_value=a1*10;range_ok=a1>=1 && a1<=60;end
   44:begin scale_value=a1*1;range_ok=a1>=80 && a1<=110;end
   45:begin scale_value=a1*1;range_ok=a1>=1 && a1<=50;end
  endcase
  // C-suffixed speed knobs write the same slots in exact 0.01deg/s units.
  if(a2[6])begin
   scale_value=a1;range_ok=0;
   case(a2[5:0])
    21:range_ok=a1>=1000 && a1<=40000;
    56:range_ok=a1>=1000 && a1<=72000;
    47:range_ok=a1>=10000 && a1<=100000;
    36,37:range_ok=a1>=100 && a1<=3000;
   endcase
  end
 end

 // Separate validation/read selection from reply and write acceptance.
 // This changes UART response latency by 20ns, not any control-period arithmetic.
 reg [287:0]sensor_snapshot;reg [351:0]calibration_snapshot;
 reg sensor_snapshot_valid,calibration_snapshot_valid;
 reg input_pending;reg[4:0]input_command;reg[5:0]input_id;
 reg signed[31:0]input_value;reg[31:0]input_scale,read_value_snap;
 reg input_range,input_geo,input_pi,input_restricted;
 reg[7:0]input_parse_error,read_error_snap;
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin
   input_pending<=0;input_command<=0;input_id<=0;input_value<=0;input_scale<=0;
   input_range<=0;input_geo<=0;input_pi<=0;input_restricted<=0;input_parse_error<=0;
   read_value_snap<=0;read_error_snap<=0;
   sensor_snapshot<=0;calibration_snapshot<=0;sensor_snapshot_valid<=0;calibration_snapshot_valid<=0;
  end else begin
   input_pending<=request;input_command<=cmd;input_id<=a2[5:0];input_value<=a1;
   input_scale<=scale_value;input_range<=range_ok;input_geo<=geometry;
   input_pi<=pid_param;input_restricted<=restricted;input_parse_error<=parse_error;
   read_value_snap<=0;read_error_snap<=0;
   if(request && cmd==`H_READ)begin
    if(a1>=0 && a1<`CFG_COUNT)read_value_snap<=cfg[a1[5:0]*32+:32];
    else if(a1>=128 && a1<192)read_value_snap<=effective_cfg[(a1-128)*32+:32];
    else case(a1)
     64:begin sensor_snapshot<=sensor_diagnostic;sensor_snapshot_valid<=1;read_value_snap<=sensor_diagnostic[31:0];end
     65,66,67,68,69,70,71,72:if(sensor_snapshot_valid)read_value_snap<=sensor_snapshot[a1[3:0]*32+:32];else read_error_snap<=8;
     80:begin calibration_snapshot<=startup_status;calibration_snapshot_valid<=1;read_value_snap<=startup_status[31:0];end
     81,82,83,84,85,86,87,88,89,90:if(calibration_snapshot_valid)read_value_snap<=calibration_snapshot[a1[3:0]*32+:32];else read_error_snap<=8;
     default:read_error_snap<=8;
    endcase
   end
  end
 end
 reg req;reg[4:0]command;reg[5:0]id;reg signed[31:0]value;reg[31:0]write_value,reply_value,reply_index;reg[7:0]reject;reg geo,pi,restrict_write;
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin req<=0;command<=0;id<=0;value<=0;write_value<=0;reply_value<=0;reply_index<=0;reject<=0;geo<=0;pi<=0;restrict_write<=0;end
  else begin
   req<=input_pending;command<=input_command;id<=input_id;value<=input_value;
   write_value<=input_scale;reply_value<=0;reply_index<=0;reject<=0;
   geo<=input_geo;pi<=input_pi;restrict_write<=input_restricted;
   if(input_pending)case(input_command)
    `H_BAD:reject<=input_parse_error;
    `H_WRITE:begin reply_index<={26'd0,input_id};reply_value<=input_value;if(!input_range)reject<=8;else if((input_geo || input_restricted) && running)reject<=9;end
    `H_MODE:reject<=11;
    `H_READ:begin reply_index<=input_value;reply_value<=read_value_snap;reject<=read_error_snap;end
    `H_CALIB:reject<=11;
    `H_PING:reply_value<=32'h4c513230;
    `H_STOP:reject<=11;
    `H_CLEAR,`H_GET,`H_HELP:begin end
    default:reject<=1;
   endcase
  end
 end
 // Binary replies and telemetry share one whole-frame transmitter. Replies win.
 reg[31:0]q_cmd[0:7],q_index[0:7],q_value[0:7],q_error[0:7];
 reg[2:0]rp,wp;reg[3:0]count;reg busy_pending;
 reg[31:0]cfg_revision,telemetry_drop,timer;reg pending;reg[895:0]latest;
 wire[7:0]effective_reject=reject!=0?reject:
  ((running && ((command==`H_WRITE && (geo || restrict_write)) || command==`H_MODE || command==`H_CALIB))?8'd9:8'd0);
 wire tx_busy,byte_valid,byte_ready;wire[7:0]byte_data;
 wire pop=!tx_busy && count!=0,room=count<8 || pop;
 wire bp=busy_pending && !req && room,push=(req && room) || bp;
 wire stream_start=!tx_busy && count==0 && !busy_pending && pending;
 wire capture=timer==CLK_HZ/80-1;
 reg busy_reply;reg[127:0]reply_snapshot;
 wire[127:0]reply_head={q_error[rp],q_value[rp],q_index[rp],q_cmd[rp]};
 wire[895:0]packet_payload=pop?{768'd0,reply_head}:(busy_reply?{768'd0,reply_snapshot}:latest);
 always @(posedge clk or negedge rst_n)
  if(!rst_n)begin busy_reply<=0;reply_snapshot<=0;end
  else if(pop || stream_start)begin busy_reply<=pop;if(pop)reply_snapshot<=reply_head;end
 ph_packet_tx #(.EXTERNAL_STABLE(1)) packet(.clk(clk),.rst_n(rst_n),.start(pop||stream_start),.reply(pop),.payload(packet_payload),
  .busy(tx_busy),.tx_valid(byte_valid),.tx_data(byte_data),.tx_ready(byte_ready));
 uart_tx #(.CLK_HZ(CLK_HZ),.BAUD(BAUD)) tx(.clk(clk),.rst_n(rst_n),.valid(byte_valid),.data(byte_data),.ready(byte_ready),.tx(uart_tx));
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin timer<=0;pending<=0;latest<=0;telemetry_drop<=0;end
  else begin
   timer<=capture?0:timer+1'b1;
   if(capture && (!tx_busy || busy_reply))begin
    latest<={diagnostic_data,telemetry_drop,drop_count,cfg_revision,telemetry_data};pending<=1;
    if(pending && !stream_start)telemetry_drop<=telemetry_drop+1'b1;
   end else begin
    if(capture)telemetry_drop<=telemetry_drop+1'b1;
    if(stream_start)pending<=0;
   end
  end
 end
 integer i;
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin
   for(i=0;i<`CFG_COUNT;i=i+1)cfg[i*32+:32]<=cfg_default(i);
   for(i=0;i<8;i=i+1)begin q_cmd[i]<=0;q_index[i]<=0;q_value[i]<=0;q_error[i]<=0;end
   rp<=0;wp<=0;count<=0;busy_pending<=0;drop_count<=0;cfg_revision<=0;
   cfg_changed<=0;pid_changed<=0;stop<=0;clear<=0;mode_write<=0;mode_value<=0;pwm_percent<=50;startup_restart<=0;startup_apply_ack<=0;
  end else begin
   cfg_changed<=0;pid_changed<=0;stop<=0;clear<=0;mode_write<=0;startup_restart<=0;startup_apply_ack<=0;
   if(startup_pending && !startup_apply_ack && !running && !req)begin
    cfg[`P_DOWN*32+:32]<=startup_down;cfg[`P_CAL*32+:32]<=0;cfg_changed<=1;startup_apply_ack<=1;cfg_revision<=cfg_revision+1'b1;
   end
   if(startup_ready && cfg[`P_CAL*32+:32]==0 && !running && !req && !startup_restart)begin cfg[`P_CAL*32+:32]<=1;cfg_revision<=cfg_revision+1'b1;end
   // Serial has no authority to change a running motor's RUN bit.
   // Cancellation pulses only while already stopped discard pending key gestures.
   if(req && room && effective_reject==0)case(command)
    `H_WRITE:begin
     case(id)
      16:cfg[16*32+:32]<={31'd0,write_value[0]};
      18:cfg[18*32+:32]<={19'd0,write_value[12:0]};
      19:cfg[19*32+:32]<={27'd0,write_value[4:0]};
      41:cfg[41*32+:32]<={16'd0,write_value[15:0]};
      42:cfg[42*32+:32]<={19'd0,write_value[12:0]};
      49:cfg[49*32+:32]<={24'd0,write_value[7:0]};
      46:cfg[46*32+:32]<={19'd0,write_value[12:0]};
      47:cfg[47*32+:32]<={15'd0,write_value[16:0]};
      48:cfg[48*32+:32]<={19'd0,write_value[12:0]};
      50:cfg[50*32+:32]<={{30{write_value[1]}},write_value[1:0]};
      35:cfg[35*32+:32]<={26'd0,write_value[5:0]};
      34:cfg[34*32+:32]<={24'd0,write_value[7:0]};
      36:cfg[36*32+:32]<={20'd0,write_value[11:0]};
      37:cfg[37*32+:32]<={20'd0,write_value[11:0]};
      38:cfg[38*32+:32]<={22'd0,write_value[9:0]};
      52:cfg[52*32+:32]<={19'd0,write_value[12:0]};
      56:cfg[56*32+:32]<={15'd0,write_value[16:0]};
      57:cfg[57*32+:32]<={29'd0,write_value[2:0]};
      9:cfg[9*32+:32]<={30'd0,write_value[1:0]};
      43:cfg[43*32+:32]<={29'd0,write_value[2:0]};
      60:cfg[60*32+:32]<={28'd0,write_value[3:0]};
      7:begin cfg[7*32+:32]<=write_value;cfg_changed<=1;end
      8:cfg[8*32+:32]<=write_value;
      10:cfg[10*32+:32]<={22'd0,write_value[9:0]};
      11:cfg[11*32+:32]<={23'd0,write_value[8:0]};
      12:cfg[12*32+:32]<={16'd0,write_value[15:0]};
      13:cfg[13*32+:32]<={19'd0,write_value[12:0]};
      14:cfg[14*32+:32]<={27'd0,write_value[4:0]};
      15:cfg[15*32+:32]<={19'd0,write_value[12:0]};
      17:cfg[17*32+:32]<={23'd0,write_value[8:0]};
      33:cfg[33*32+:32]<={29'd0,write_value[2:0]};
      51:cfg[51*32+:32]<={{20{write_value[11]}},write_value[11:0]};
      54:cfg[54*32+:32]<={22'd0,write_value[9:0]};
      55:cfg[55*32+:32]<={25'd0,write_value[6:0]};
      59:cfg[59*32+:32]<={19'd0,write_value[12:0]};
      63:cfg[63*32+:32]<={22'd0,write_value[9:0]};
      20:cfg[20*32+:32]<={21'd0,write_value[10:0]};
      21:cfg[21*32+:32]<={16'd0,write_value[15:0]};
      22:cfg[22*32+:32]<={19'd0,write_value[12:0]};
      23:cfg[23*32+:32]<={22'd0,write_value[9:0]};
      24:cfg[24*32+:32]<={19'd0,write_value[12:0]};
      26:cfg[26*32+:32]<={14'd0,write_value[17:0]};
      27:cfg[27*32+:32]<={22'd0,write_value[9:0]};
      28:cfg[28*32+:32]<={22'd0,write_value[9:0]};
      29:cfg[29*32+:32]<={16'd0,write_value[15:0]};
      30:cfg[30*32+:32]<={19'd0,write_value[12:0]};
      31:cfg[31*32+:32]<={25'd0,write_value[6:0]};
      32:cfg[32*32+:32]<={22'd0,write_value[9:0]};
      44:cfg[44*32+:32]<={25'd0,write_value[6:0]};
      45:cfg[45*32+:32]<={26'd0,write_value[5:0]};
      default:begin end
     endcase
     cfg_revision<=cfg_revision+1'b1;
     if(id==`P_MAXPWM)pwm_percent<=value[7:0];
    end
    `H_CLEAR:clear<=1;

   endcase
   if(req && !room)begin drop_count<=drop_count+1'b1;busy_pending<=1;end
   if(pop)rp<=rp+1'b1;
   if(push)begin
    wp<=wp+1'b1;
    if(bp)begin q_cmd[wp]<=0;q_index[wp]<=0;q_value[wp]<=0;q_error[wp]<=10;busy_pending<=0;end
    else begin q_cmd[wp]<={27'd0,command};q_index[wp]<=reply_index;q_value[wp]<=reply_value;q_error[wp]<={24'd0,effective_reject};end
   end
   case({push,pop})2'b10:count<=count+1'b1;2'b01:count<=count-1'b1;default:begin end endcase
  end
 end
endmodule
