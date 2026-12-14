// ADS1115 的开漏 I²C 事务时序；时钟低电平满足快速模式要求。
// Open-drain ADS1115 transaction engine, four phases/bit, <=400kHz.
module ads1115_i2c #(parameter integer CLK_HZ=50000000,I2C_HZ=400000,TIMEOUT_US=2000)(
 input wire clk,rst_n,start,input wire[31:0]tx_data,input wire[2:0]tx_length,
 input wire[1:0]rx_length,inout wire scl,sda,
 output reg busy,done,error,output reg[15:0]rx_data);
 // Fast-mode requires tLOW>=1.3us as well as frequency<=400kHz.
 localparam integer RATE_Q=(CLK_HZ+I2C_HZ*4-1)/(I2C_HZ*4);
 localparam integer LOW_Q=(CLK_HZ*13+19999999)/20000000;
 localparam integer Q=RATE_Q>LOW_Q?RATE_Q:LOW_Q,TIMEOUT=(CLK_HZ/1000000)*TIMEOUT_US;
 localparam IDLE=0,FREE=1,START_HOLD=2,START_LOW=3,BIT=4,ACK=5,STOP_LOW=6,STOP_HIGH=7,STOP_RELEASE=8;
 reg[3:0]state;reg[1:0]phase;reg[2:0]bit_index,tx_left;reg[1:0]rx_left;
 reg[31:0]shift,timeout_count;reg[15:0]quarter_count;reg[7:0]received;
 reg reading;reg[1:0]scl_sync,sda_sync;wire tick=quarter_count==Q-1;
 wire clock_low=state==START_LOW || state==STOP_LOW || ((state==BIT || state==ACK) && (phase==0 || phase==3));
 wire data_low=state==START_HOLD || state==START_LOW || state==STOP_LOW || state==STOP_HIGH ||
  (state==BIT && !reading && !shift[24+bit_index]) || (state==ACK && reading && rx_left>1);
 assign scl=clock_low?1'b0:1'bz;assign sda=data_low?1'b0:1'bz;
 always @(posedge clk or negedge rst_n)
  if(!rst_n)begin scl_sync<=3;sda_sync<=3;end
  else begin scl_sync<={scl_sync[0],scl};sda_sync<={sda_sync[0],sda};end
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin state<=IDLE;phase<=0;bit_index<=7;tx_left<=0;rx_left<=0;shift<=0;
   timeout_count<=0;quarter_count<=0;received<=0;reading<=0;busy<=0;done<=0;error<=0;rx_data<=0;
  end else begin
   done<=0;if(tick)quarter_count<=0;else quarter_count<=quarter_count+1'b1;
   if(busy)timeout_count<=timeout_count+1'b1;else timeout_count<=0;
   if(busy && timeout_count>=TIMEOUT-1)begin state<=IDLE;busy<=0;done<=1;error<=1;end
   else case(state)
    IDLE:if(start)begin shift<=tx_data;tx_left<=tx_length;rx_left<=rx_length;reading<=0;received<=0;
     rx_data<=0;error<=0;busy<=1;timeout_count<=0;quarter_count<=0;state<=FREE;end
    FREE:if(tick && scl_sync[1] && sda_sync[1])state<=START_HOLD;
    START_HOLD:if(tick)state<=START_LOW;
    START_LOW:if(tick)begin state<=BIT;phase<=0;bit_index<=7;end
    BIT:if(tick)begin
     if(phase==1 && !scl_sync[1])phase<=1;
     else if(phase==2)begin if(reading)received<={received[6:0],sda_sync[1]};phase<=3;end
     else if(phase==3)begin phase<=0;if(bit_index==0)state<=ACK;else bit_index<=bit_index-1'b1;end
     else phase<=phase+1'b1;
    end
    ACK:if(tick)begin
     if(phase==1 && !scl_sync[1])phase<=1;
     else if(phase==2)begin if(!reading && sda_sync[1])error<=1;phase<=3;end
     else if(phase==3)begin
      phase<=0;bit_index<=7;received<=0;
      if(error)state<=STOP_LOW;
      else if(reading)begin rx_data<={rx_data[7:0],received};rx_left<=rx_left-1'b1;state<=rx_left==1?STOP_LOW:BIT;end
      else if(tx_left>1)begin tx_left<=tx_left-1'b1;shift<={shift[23:0],8'd0};state<=BIT;end
      else if(rx_left!=0)begin reading<=1;state<=BIT;end
      else state<=STOP_LOW;
     end else phase<=phase+1'b1;
    end
    STOP_LOW:if(tick)state<=STOP_HIGH;
    STOP_HIGH:if(tick && scl_sync[1])state<=STOP_RELEASE;
    STOP_RELEASE:if(tick)begin state<=IDLE;busy<=0;done<=1;end
    default:begin state<=IDLE;busy<=0;error<=1;done<=1;end
   endcase
  end
 end
endmodule
