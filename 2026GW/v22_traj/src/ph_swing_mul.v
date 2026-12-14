// 用多拍串行乘法完成起摆运算，减少 DSP 资源占用。
// Signed 18x18 multiply in 18 clocks, without consuming a DSP block.
// Only swing-up uses this lane; the inherited 1kHz LQR stays unchanged.
module ph_swing_mul(input wire clk,rst_n,start,input wire signed[17:0]a,b,
 output reg signed[35:0]product,output reg done,busy);
 reg[35:0]accumulator,multiplicand;reg[17:0]multiplier;
 reg[4:0]count;reg negative;
 wire[17:0]abs_a=a[17]?-a:a,abs_b=b[17]?-b:b;
 wire[35:0]next_acc=accumulator+(multiplier[0]?multiplicand:36'd0);
 always @(posedge clk or negedge rst_n)
 if(!rst_n)begin product<=0;done<=0;busy<=0;accumulator<=0;multiplicand<=0;multiplier<=0;count<=0;negative<=0;end
 else begin
  done<=0;
  if(start && !busy)begin
   accumulator<=0;multiplicand<={18'd0,abs_a};multiplier<=abs_b;negative<=a[17]^b[17];count<=0;busy<=1;
  end else if(busy)begin
   accumulator<=next_acc;multiplicand<=multiplicand<<1;multiplier<=multiplier>>1;
   if(count==17)begin product<=negative?-$signed(next_acc):$signed(next_acc);done<=1;busy<=0;end
   else count<=count+1'b1;
  end
 end
endmodule
