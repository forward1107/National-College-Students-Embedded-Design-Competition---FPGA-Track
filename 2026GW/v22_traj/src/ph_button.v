// 识别 D11 单击、双击及运行时的快速停车请求。
// D11：单击启停，双击切换三种模式；完整点击需低/高各稳定20ms。
// 启动在首击释放后等300ms排除双击；RUN中按下立即停车，不等双击判定。
// 双击只发cycle脉冲，不发start；RUN中双击先停再切换，保持STOP。
// STOP/CALIB/MODE显式取消未完成手势；长按/复位时按住都不会启动。
module ph_button #(parameter integer DEBOUNCE_CYCLES=1000000,DOUBLE_CYCLES=15000000)(
 input wire clk,rst_n,key_n,running,cancel,output reg start_pulse,cycle_pulse,output wire stop_fast);
 (* ASYNC_REG="TRUE" *)reg meta,sync;
 localparam BOOT=0,IDLE=1,P1=2,R1=3,WAIT2=4,P2=5,R2=6;
 reg[2:0]state;reg[31:0]count,window;reg was_stop;
 assign stop_fast=running&&!sync;
 always @(posedge clk or negedge rst_n)if(!rst_n)begin meta<=1;sync<=1;end else begin meta<=key_n;sync<=meta;end
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin state<=BOOT;count<=0;window<=0;was_stop<=0;start_pulse<=0;cycle_pulse<=0;end
  else if(cancel)begin state<=BOOT;count<=0;window<=0;was_stop<=0;start_pulse<=0;cycle_pulse<=0;end
  else begin
   start_pulse<=0;cycle_pulse<=0;
   case(state)
    BOOT:if(!sync)count<=0;else if(count>=DEBOUNCE_CYCLES-1)begin state<=IDLE;count<=0;end else count<=count+1'b1;
    IDLE:if(!sync)begin state<=P1;count<=0;was_stop<=running;end
    P1:if(sync)begin state<=BOOT;count<=0;end else if(count>=DEBOUNCE_CYCLES-1)begin state<=R1;count<=0;end else count<=count+1'b1;
    R1:if(!sync)count<=0;else if(count>=DEBOUNCE_CYCLES-1)begin state<=WAIT2;count<=0;window<=0;end else count<=count+1'b1;
    WAIT2:if(!sync)begin state<=P2;count<=0;end else if(window>=DOUBLE_CYCLES-1)begin start_pulse<=!was_stop;state<=IDLE;window<=0;end else window<=window+1'b1;
    P2:if(sync)begin state<=BOOT;count<=0;end else if(count>=DEBOUNCE_CYCLES-1)begin state<=R2;count<=0;end else count<=count+1'b1;
    R2:if(!sync)count<=0;else if(count>=DEBOUNCE_CYCLES-1)begin cycle_pulse<=1;state<=IDLE;count<=0;end else count<=count+1'b1;
    default:state<=BOOT;
   endcase
  end
 end
endmodule
