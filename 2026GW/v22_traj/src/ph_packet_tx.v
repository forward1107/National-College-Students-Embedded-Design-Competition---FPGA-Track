// 打包串口二进制帧并逐字节计算 CRC16 校验值。
// LQ20 binary framing: A5 5A 02 TYPE LEN_LE16 PAYLOAD CRC_LE16.
// CRC16/CCITT-FALSE (poly1021/initFFFF) covers version through payload.
// Byte preparation is registered separately from CRC update. Payload shifts
// by one byte only on a payload handshake; no index-driven 896-bit mux -> CRC.
module ph_packet_tx #(parameter integer EXTERNAL_STABLE=0)(
 input wire clk,rst_n,start,reply,input wire[895:0]payload,
 output reg busy,output wire tx_valid,output reg[7:0]tx_data,input wire tx_ready
);
 reg[6:0]index,length;reg is_reply,byte_ready;reg[15:0]crc;
 wire[7:0]payload_byte;
 generate if(EXTERNAL_STABLE)begin:external_buffer
  // ph_link freezes its coherent telemetry bank until this frame completes.
  // Reuse that bank rather than duplicating 896 flip-flops on a nearly full FPGA.
  wire[6:0]payload_index=index-7'd6;
  assign payload_byte=payload[payload_index*8+:8];
 end else begin:internal_buffer
  reg[895:0]snapshot;
  assign payload_byte=snapshot[7:0];
  always @(posedge clk or negedge rst_n)
   if(!rst_n)snapshot<=0;
   else if(!busy && start)snapshot<=payload;
   else if(busy && byte_ready && tx_ready && index>=6 && index<length+6)snapshot<=snapshot>>8;
 end endgenerate
 function[15:0]crc_byte;input[15:0]c;input[7:0]b;reg[15:0]v;integer j;begin
  v=c^{b,8'd0};for(j=0;j<8;j=j+1)v=v[15]?(v<<1)^16'h1021:v<<1;crc_byte=v;
 end endfunction
 assign tx_valid=busy && byte_ready;
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin busy<=0;byte_ready<=0;tx_data<=0;index<=0;length<=0;is_reply<=0;crc<=16'hffff;end
  else if(!busy)begin
   if(start)begin
    busy<=1;byte_ready<=1;tx_data<=8'ha5;index<=0;
    length<=reply?16:112;is_reply<=reply;crc<=16'hffff;
   end
  end else if(!byte_ready)begin
   case(index)
    0:tx_data<=8'ha5;1:tx_data<=8'h5a;2:tx_data<=2;3:tx_data<=is_reply?2:1;
    4:tx_data<={1'b0,length};5:tx_data<=0;
    default:tx_data<=index==length+6?crc[7:0]:(index==length+7?crc[15:8]:payload_byte);
   endcase
   byte_ready<=1;
  end else if(tx_ready)begin
   if(index>=2 && index<length+6)crc<=crc_byte(crc,tx_data);
   byte_ready<=0;
   if(index==length+7)busy<=0;else index<=index+1'b1;
  end
 end
endmodule
