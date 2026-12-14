`timescale 1ns/1ps
// Independent external I2C model, not an assertion of the analog silicon.
module ads1115_model(inout wire scl,sda,input wire rst_n,enable,nack,
 input wire[15:0]sample,output reg alrt=1);
 reg slave_low=0;assign sda=slave_low?1'b0:1'bz;
 reg configured=0;reg[15:0]conversion=0,lo=16'hffff,hi=16'h7fff,config_word=0;
 integer conversions=0,reads=0,configs=0;reg[7:0]address,pointer,msb,lsb;
 task automatic start_seen;begin
  forever begin @(negedge sda);#1;if(scl===1'b1)break;end
 end endtask
 task automatic receive_byte(output reg[7:0]value,input bit ack);
  for(integer i=7;i>=0;i--)begin @(posedge scl);#1;value[i]=sda;end
  @(negedge scl);slave_low=ack;@(posedge scl);@(negedge scl);slave_low=0;
 endtask
 task automatic send_byte(input[7:0]value,input bit expect_ack);
  for(integer i=7;i>=0;i--)begin slave_low=~value[i];@(posedge scl);@(negedge scl);end
  slave_low=0;@(posedge scl);#1;if(sda!==!expect_ack)$fatal(1,"ADS master ACK/NACK");
  @(negedge scl);
 endtask
 task automatic stop_seen;begin
  forever begin @(posedge sda);#1;if(scl===1'b1)break;end
 end endtask
 initial forever begin
  start_seen();receive_byte(address,!nack);
  if(nack)stop_seen();
  else begin
   case(address)
    8'h90:begin
     receive_byte(pointer,1);
     if(pointer!=0)begin
      receive_byte(msb,1);receive_byte(lsb,1);
      case(pointer)
       2:begin lo={msb,lsb};if(lo!=0)$fatal(1,"LO_THRESH");end
       3:begin hi={msb,lsb};if(hi!=16'h8000)$fatal(1,"HI_THRESH");end
       1:begin config_word={msb,lsb};
        if(config_word!=16'hc2e0 || lo!=0 || hi!=16'h8000)$fatal(1,"860SPS continuous RDY configuration");
        configured=1;configs++;
       end
       default:$fatal(1,"unexpected register");
      endcase
     end
    end
    8'h91:begin
     if(pointer!=0 || !configured)$fatal(1,"conversion pointer/configuration");
     {msb,lsb}=conversion;send_byte(msb,1);send_byte(lsb,0);reads++;
    end
    default:$fatal(1,"wrong ADS address %h",address);
   endcase
   stop_seen();
  end
 end
 initial forever begin
  wait(rst_n && configured && enable);#1162791;
  if(rst_n && configured && enable)begin conversion=sample;conversions++;alrt=0;#8000;alrt=1;end
  while(rst_n && configured && enable)begin
   #1154791;if(enable)begin conversion=sample;conversions++;alrt=0;#8000;alrt=1;end
  end
 end
 always @(negedge rst_n)begin configured=0;slave_low=0;alrt=1;end
endmodule
