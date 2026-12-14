// 配置 ADS1115 的 AIN0 输入、连续采样和 ALERT/RDY 引脚。
// Adapted from user D:/OLED/OLED/src/ads1115_a0.v; original in backup.
// AIN0-GND, ADDR=0 (0x48), +/-4.096V. C2E0: continuous 860SPS.
// LO=0000, HI=8000, COMP_QUE=00 enables required ALERT/RDY input.
// One successful read per ready edge. 1kHz LQR is a separate scheduler.
module ads1115_a0 #(parameter integer CLK_HZ=50000000,I2C_HZ=400000,GPIO_SETTLE_MS=10)(
 input wire clk,rst_n,inout wire scl,sda,output wire addr,input wire alrt,
 output reg[15:0]raw,output reg valid,bus_fault,
 output reg[31:0]sample_count,error_count,alert_count);
 assign addr=1'b0;
 localparam integer POWER_CYCLES=CLK_HZ/1000*GPIO_SETTLE_MS;
 localparam POWER=0,LAUNCH=1,TRANSACTION=2,WAIT_READY=3,RETRY=4;
 reg[2:0]state,initialization;reg[31:0]wait_count;reg ready_pending;
 reg[2:0]alert_sync;reg reading,start;reg[31:0]tx_data;reg[2:0]tx_length;reg[1:0]rx_length;
 wire busy,done,error;wire[15:0]received;wire ready_edge=alert_sync[2] && !alert_sync[1];
 ads1115_i2c #(.CLK_HZ(CLK_HZ),.I2C_HZ(I2C_HZ)) bus(
  .clk(clk),.rst_n(rst_n),.start(start),.tx_data(tx_data),.tx_length(tx_length),.rx_length(rx_length),
  .scl(scl),.sda(sda),.busy(busy),.done(done),.error(error),.rx_data(received));
 always @(posedge clk or negedge rst_n)
  if(!rst_n)alert_sync<=7;else alert_sync<={alert_sync[1:0],alrt};
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin state<=POWER;initialization<=0;wait_count<=0;ready_pending<=0;reading<=0;start<=0;
   tx_data<=0;tx_length<=0;rx_length<=0;raw<=0;valid<=0;bus_fault<=0;sample_count<=0;error_count<=0;alert_count<=0;
  end else begin
   valid<=0;start<=0;if(ready_edge)begin ready_pending<=1;alert_count<=alert_count+1'b1;end
   case(state)
    POWER:if(wait_count>=POWER_CYCLES-1)begin wait_count<=0;state<=LAUNCH;end else wait_count<=wait_count+1'b1;
    LAUNCH:if(!busy)begin
     case(initialization)
      0:begin tx_data<=32'h90020000;tx_length<=4;rx_length<=0;end
      1:begin tx_data<=32'h90038000;tx_length<=4;rx_length<=0;end
      2:begin tx_data<=32'h9001c2e0;tx_length<=4;rx_length<=0;end
      3:begin tx_data<=32'h90000000;tx_length<=2;rx_length<=0;end
      default:begin tx_data<=32'h91000000;tx_length<=1;rx_length<=2;end
     endcase
     reading<=initialization==4;start<=1;state<=TRANSACTION;
     if(initialization==4)ready_pending<=ready_edge;
    end
    TRANSACTION:if(done)begin
     if(error)begin bus_fault<=1;error_count<=error_count+1'b1;initialization<=0;ready_pending<=0;wait_count<=0;state<=RETRY;end
     else if(reading)begin raw<=received;valid<=1;sample_count<=sample_count+1'b1;bus_fault<=0;state<=WAIT_READY;end
     else if(initialization==3)begin initialization<=4;state<=WAIT_READY;end
     else begin initialization<=initialization+1'b1;state<=LAUNCH;end
    end
    WAIT_READY:if(ready_pending || ready_edge)state<=LAUNCH;
    RETRY:if(wait_count>=CLK_HZ/1000-1)begin wait_count<=0;state<=LAUNCH;end else wait_count<=wait_count+1'b1;
    default:begin state<=POWER;wait_count<=0;initialization<=0;bus_fault<=1;end
   endcase
  end
 end
endmodule
