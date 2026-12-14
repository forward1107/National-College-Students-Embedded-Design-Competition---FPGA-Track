// 逐位完成 32 位无符号除法，供角度标定换算使用；done 为单拍有效信号。
// 32 位无符号逐位恢复除法：32 拍完成，没有一拍内的大型组合除法器。
// 仅用于角度的标定比例换算；分母为校准后的 ADC 跨度。
// start 时锁存输入，busy 期间输入可变化；done 为一拍脉冲。
module adc_unsigned_divider(
    input wire clk,input wire rst_n,input wire start,
    input wire [31:0] numerator,denominator,
    output reg [31:0] quotient,output reg busy,done,divide_by_zero
);
    reg [31:0] shift, divisor, q;
    reg [32:0] remainder;
    reg [5:0] count;
    wire [32:0] trial={remainder[31:0],shift[31]};
    wire subtract_ok=trial>={1'b0,divisor};
    wire [32:0] next_remainder=subtract_ok ? trial-{1'b0,divisor}:trial;
    wire [31:0] next_q={q[30:0],subtract_ok};
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n)begin shift<=0;divisor<=0;q<=0;remainder<=0;count<=0;
            quotient<=0;busy<=0;done<=0;divide_by_zero<=0;end
        else begin
            done<=0;
            if(start && !busy)begin
                divide_by_zero<=denominator==0;
                if(denominator==0)begin quotient<=32'hffffffff;done<=1;end
                else begin shift<=numerator;divisor<=denominator;q<=0;
                    remainder<=0;count<=0;busy<=1;end
            end else if(busy)begin
                remainder<=next_remainder;shift<={shift[30:0],1'b0};q<=next_q;
                if(count==31)begin quotient<=next_q;busy<=0;done<=1;end
                else count<=count+1'b1;
            end
        end
    end
endmodule
